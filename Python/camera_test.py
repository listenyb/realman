#!/usr/bin/env python
# coding=utf-8
#拍照
import logging
import numpy as np
import cv2,time
import pyrealsense2 as rs
logger_ = logging.getLogger(__name__)





from Robotic_Arm.rm_robot_interface import *
# 初始化为三线程模式
arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
# 创建机械臂连接，打印连接id
handle = arm.rm_create_robot_arm("192.168.123.18", 8080)
print("机械臂ID: ", handle.id)

cam0_path = "/home/jx/yb/RM_API2/Python/"
def callback(frame):
    # define picture to_down' coefficient of ratio
    scaling_factor = 2.0
    global count
    count = 0
    cv_img = cv2.resize(frame, None, fx=scaling_factor, fy=scaling_factor, interpolation=cv2.INTER_AREA)
    cv2.imshow("Capture_Video", cv_img)# 窗口显示，显示名为 Capture_Video
    #time.sleep(5)
    #cv2.imwrite("bottle.jpg",cv_img)
    k = cv2.waitKey(30) & 0xFF  # 每帧数据延时 1ms，延时不能为 0，否则读取的结果会是静态帧
    if k == ord('s'):  # 若检测到按键 ‘s’，打印字符串
        #joint, pose_, error_code = arm.rm_get_current_arm_state()  # 获取当前机械臂状态
        status = arm.rm_get_current_arm_state()  # 获取当前机械臂状态
        error_code = status[0]
        pose_ = status[1]["pose"]
        logger_.info(f'获取状态：{"成功" if error_code == 0 else "失败"}，{f"当前位姿为{pose_}" if error_code == 0 else None} ')
        if error_code == 0:
            with open('images/poses.txt', 'a+') as f:
                # 将列表中的元素用空格连接成一行
                pose_ = [str(i) for i in pose_]
                new_line = f'{",".join(pose_)}\n'
                # 将新行附加到文件的末尾
                f.write(new_line)

            cv2.imwrite(cam0_path + str(count) + '.jpg', cv_img)
  # 保存；

        count += 1

    else:
        pass


def displayD435():

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    pipeline.start(config) 

    global count

    try:
        while True:
            frames = pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            #获取相机内参
            intrinsics = color_frame.profile.as_video_stream_profile().intrinsics
            print("neican fx fy ppx ppy ",intrinsics.fx,intrinsics.fy,intrinsics.ppx,intrinsics.ppy)
            if not color_frame:
                continue

            color_image = np.asanyarray(color_frame.get_data())
            callback(color_image)

    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':

    displayD435()
