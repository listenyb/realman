import cv2
import pyrealsense2 as rs
import time
import numpy as np
import math, json,threading
from ultralytics import YOLO
from scipy.spatial.transform import Rotation as R
from Robotic_Arm.rm_robot_interface import *

# --- 1. 初始化和配置 ---

# 加载 YOLOv8 模型
model = YOLO("zsd_yb-0.0.3-fp16.pt")

# 配置 RealSense D435
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 848, 480, rs.format.bgr8, 30)
pipeline.start(config)
align_to = rs.stream.color
align = rs.align(align_to)

# 状态标志，用于控制机械臂的移动
is_moving = False

# 相机坐标系到机械臂末端坐标系的旋转矩阵和平移向量（手眼标定得到）
rotation_matrix = np.array([[ 0.00806336, 0.99990557, 0.0111283 ],
                            [-0.99994987, 0.00812879, -0.00584715],
                            [-0.00593706, -0.0110806,  0.99992098]])
translation_vector = np.array([-0.08413557,0.04124547,0.00996316])

# 初始化 RealMan 机械臂
arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
handle = arm.rm_create_robot_arm("192.168.123.18", 8080)
print("机械臂ID: ", handle.id)
arm.rm_set_arm_run_mode(1) # 设置为工作模式


def get_aligned_images():
    """获取对齐后的彩色图、深度图和相机内参"""
    frames = pipeline.wait_for_frames()
    aligned_frames = align.process(frames)
    aligned_depth_frame = aligned_frames.get_depth_frame()
    color_frame = aligned_frames.get_color_frame()


    intr = color_frame.profile.as_video_stream_profile().intrinsics
    depth_intrin = aligned_depth_frame.profile.as_video_stream_profile().intrinsics
    color_image = np.asanyarray(color_frame.get_data())
    depth_image = np.asanyarray(aligned_depth_frame.get_data())


    return intr, depth_intrin, color_image, depth_image, aligned_depth_frame


def get_3d_camera_coordinate(depth_pixel, aligned_depth_frame, depth_intrin):
    """
    根据像素坐标获取相机坐标系下的三维坐标
    :param depth_pixel: 像素坐标，格式为 [x, y]
    :return: 深度值（单位：米）和相机坐标（X, Y, Z）
    """
    x, y = depth_pixel
    dis = aligned_depth_frame.get_distance(x, y)
    if dis == 0:
        print("没有获取图片的深度信息")
        return None, None
    camera_coordinate = rs.rs2_deproject_pixel_to_point(depth_intrin, depth_pixel, dis)
    return dis, camera_coordinate


def convert_camera_to_base(obj_camera_coordinates, end_effector_pose):
    """
    将物体从相机坐标系转换到机械臂基坐标系
    :param obj_camera_coordinates: 物体在相机坐标系下的三维坐标 [x, y, z]
    :param end_effector_pose: 机械臂末端的位姿 [x1, y1, z1, rx, ry, rz]
    :return: 物体在机械臂基坐标系下的三维坐标
    """
    obj_camera_coordinates = np.array([obj_camera_coordinates[0],obj_camera_coordinates[1],obj_camera_coordinates[2]])
    end_effector_pose = np.array([end_effector_pose[0],end_effector_pose[1],end_effector_pose[2],end_effector_pose[3],end_effector_pose[4],end_effector_pose[5]])
    # 将旋转矩阵和平移向量转换为齐次变换矩阵
    T_camera_to_end_effector = np.eye(4)
    T_camera_to_end_effector[:3, :3] = rotation_matrix
    T_camera_to_end_effector[:3, 3] = translation_vector

    # 机械臂末端的位姿转换为齐次变换矩阵
    position = end_effector_pose[:3]
    orientation = R.from_euler('xyz', end_effector_pose[3:], degrees=False).as_matrix()
    T_base_to_end_effector = np.eye(4)
    T_base_to_end_effector[:3, :3] = orientation
    T_base_to_end_effector[:3, 3] = position

    # 计算物体相对于机械臂基座的位姿
    obj_camera_coordinates_homo = np.append(obj_camera_coordinates, [1])
    obj_end_effector_coordinates_homo = T_camera_to_end_effector.dot(obj_camera_coordinates_homo)
    obj_base_coordinates_homo = T_base_to_end_effector.dot(obj_end_effector_coordinates_homo)
    #obj_base_coordinates = [float(coord) for coord in obj_base_coordinates_homo[:3]]
    return list(obj_base_coordinates_homo[:3])


def move_arm_to_object(obj_base_coordinates, current_end_effector_pose):
    """执行机械臂移动"""
    target_pose = [
        obj_base_coordinates[0],
        obj_base_coordinates[1],
        obj_base_coordinates[2]+0.05,
        current_end_effector_pose[3],
        current_end_effector_pose[4],
        current_end_effector_pose[5]
    ]
    print(f"机械臂线程正在移动到: {target_pose}")
    res_status = arm.rm_movej_p(target_pose, 20, 0, 0, 1)
    if res_status == 0:
        print("机械臂到达目标位置")
        time.sleep(3)
        # 机械臂回到起始点
        arm.rm_movej_p(current_end_effector_pose, 20, 0, 0, 1)
        return False
    else:
        print("机械臂没有到达目标位置！！！")
        return True


def event_func(data: rm_event_push_data_t) -> None:
        """事件回调函数，当机械臂运动完成后调用"""
        global is_moving
        if data.event_type == 1 and data.trajectory_state == 0:
            print("机械臂已成功移动到目标位置。")
            is_moving = False  # 运动完成后，重置状态标志




# --- 主循环 ---
try:
    # 获取机械臂当前位姿
    res = arm.rm_get_current_arm_state()
    current_end_effector_pose = res[1]["pose"]
    print("机械臂当前的位姿为: ", current_end_effector_pose)
    
    #event_callback = rm_event_callback_ptr(event_func)
    #arm.rm_get_arm_event_call_back(event_callback)

    while True:
        intr, depth_intrin, color_image, depth_image, aligned_depth_frame = get_aligned_images()
        if  color_image is None:
            print("warning!!!!! no color image")
            continue

        results = model.predict(color_image, conf=0.5, verbose=False)
        names = results[0].names
        class_indices = results[0].boxes.cls
        annotated_frame = results[0].plot()
        detected_boxes = results[0].boxes.xyxy

        for i, box in enumerate(detected_boxes):
            class_index = int(class_indices[i])
            label_name = names[class_index]
            box = detected_boxes[0]
            x1, y1, x2, y2 = map(int, box)
            ux = int((x1 + x2) / 2)
            #uy = int((y1 + y2) / 2)
            uy = int(y1) 
            dis, camera_coordinate = get_3d_camera_coordinate([ux, uy], aligned_depth_frame, depth_intrin)
            if camera_coordinate and label_name=="kgg_ybf":
                # 获取物体在机械臂基坐标系下的坐标
                print("物体在相机坐标系下的坐标", camera_coordinate)
                # 绘制相关文字和图形
                formatted_camera_coordinate = f"({camera_coordinate[0]:.2f}, {camera_coordinate[1]:.2f}, {camera_coordinate[2]:.2f})"
                cv2.circle(annotated_frame, (ux, uy), 4, (255, 255, 255), 5)
                cv2.putText(annotated_frame, formatted_camera_coordinate, (ux + 20, uy + 10), 0, 1,
                            [225, 255, 255], thickness=1, lineType=cv2.LINE_AA)

                # 坐标转换以及移动机械臂到目标物体位置
                obj_base_coordinates = convert_camera_to_base(camera_coordinate, current_end_effector_pose)
                if obj_base_coordinates[2] < 0:
                    print("z坐标小于0, 机械臂无法到达！！！")
                   #obj_base_coordinates[2] = abs(obj_base_coordinates[2])
                else:
                    print(f"物体在机械臂基坐标系下的坐标: X={obj_base_coordinates[0]:.4f}, Y={obj_base_coordinates[1]:.4f}, Z={obj_base_coordinates[2]:.4f}")
                    is_moving = move_arm_to_object(obj_base_coordinates,current_end_effector_pose)
            else:
                print("no camera_coordinate or label name incorrect")

        cv2.imshow('YOLOv8-RealSense', annotated_frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    pipeline.stop()
    arm.rm_delete_robot_arm()
    cv2.destroyAllWindows()
