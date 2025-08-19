
import numpy as np
from scipy.spatial.transform import Rotation as R

# 相机坐标系到机械臂末端坐标系的旋转矩阵和平移向量（手眼标定得到）
#rotation_matrix = np.array([[-0.0065349 , 0.99974006 ,-0.02184295],
 #                           [-0.99891899, -0.00552109, 0.04615581],
  #                          [0.04602322, 0.02212097, 0.99869541]])
#translation_vector = np.array([-0.0898271, 0.04684217, 0.009])
rotation_matrix = np.array([[ 0.00806336, 0.99990557, 0.0111283 ],
                            [-0.99994987, 0.00812879, -0.00584715],
                            [-0.00593706, -0.0110806,  0.99992098]])
translation_vector = np.array([-0.08413557,0.04124547,0.00996316])

def convert(x ,y ,z ,x1 ,y1 ,z1 ,rx ,ry ,rz):
    """
    我们需要将手眼标定得到旋转向量和平移向量转换为齐次变换矩阵，然后使用深度相机识别到的物体坐标（x, y, z）和
    机械臂末端的位姿（x1,y1,z1,rx,ry,rz）来计算物体相对于机械臂基座的位姿（x, y, z）

    """

    # 深度相机识别物体返回的坐标
    obj_camera_coordinates = np.array([x, y, z])

    # 机械臂末端的位姿，单位为弧度
    end_effector_pose = np.array([x1, y1, z1,
                                  rx, ry, rz])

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
    obj_camera_coordinates_homo = np.append(obj_camera_coordinates, [1])  # 将物体坐标转换为齐次坐标

    obj_end_effector_coordinates_homo = T_camera_to_end_effector.dot(obj_camera_coordinates_homo)

    obj_base_coordinates_homo = T_base_to_end_effector.dot(obj_end_effector_coordinates_homo)

    obj_base_coordinates = list(obj_base_coordinates_homo[:3])  # 从齐次坐标中提取物体的x, y, z坐标
    
    print("物体相对机械臂基座的位姿: ",obj_base_coordinates)
    #return obj_base_coordinates
#x = 0.12771037220954895
#y = 0.1036461740732193
#z = 0.6940000057220459 
x = 0.15
y = 0.06
z = 0.51
x1 = -0.182278 
y1 = 0.018159
z1 = 0.452164
rx = 2.981
ry = 0.571
rz = -0.27
convert(x,y,z,x1,y1,z1,rx,ry,rz)
