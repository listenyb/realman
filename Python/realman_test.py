from Robotic_Arm.rm_robot_interface import *
import time

def event_func(data:rm_event_push_data_t) -> None:
    print("The motion is complete, the arm is in place.")
    # 判断接口类型
    if data.event_type == 1:  # 轨迹规划完成
        print("运动结果:", data.trajectory_state)
        #print("当前设备:", data.device)
        #print("是否连接下一条轨迹:", data.trajectory_connect)
    elif data.codeKey == 2:  # 在线编程文件运行完成
        print("在线编程文件结束id:", data.program_id)


# 初始化为三线程模式
arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)

# 创建机械臂连接，打印连接id
handle = arm.rm_create_robot_arm("192.168.123.18", 8080)
print("机械臂ID: ", handle.id)

#获取机械臂当前的状态信息，主要获取当前的位姿信息
res = arm.rm_get_current_arm_state()
print("机械臂当前的位姿为: ",res[1]["pose"])


# 设置机械臂当前运行模式为工作模式
print("机械臂当前的运行模式: ",arm.rm_set_arm_run_mode(1))

#模糊查询路点
get_points_list = arm.rm_get_global_waypoints_list(1,10,"a")[1]["points_list"]
#print("所有点位: ",res)

all_points_dict = {}
for point in get_points_list:
    pose = point["pose"]
    name = point["point_name"]
    for i in range(len(pose)):
        pose[i] =  round(pose[i], 3)
    all_points_dict[name] = pose


print("所有关节位姿: ", all_points_dict)

event_callback = rm_event_callback_ptr(event_func)
arm.rm_get_arm_event_call_back(event_callback)

#temp
#temp_points = [-0.291098,0.030798,0.420837,2.981,0.571,-0.27]
#ret_temp = arm.rm_movej_p(temp_points, 20, 0, 0, 1)
# 非阻塞关节运动
for key in reversed(list(all_points_dict.keys())):
    ret = arm.rm_movej_p(all_points_dict[key], 20, 0, 0, 1)
    print(f"已经运动至点 {key}: {all_points_dict[key]}")

#获取机械臂当前的状态信息，主要获取当前的位姿信息
res = arm.rm_get_current_arm_state()
print("机械臂当前的位姿为: ",res[1]["pose"])

#temp
#temp_points = [-0.500,0.056,0.087,2.981,0.571,-0.27]
#temp_points = [-0.5341294748816222,0.09091232706469975,0.1582075853956687,res[1]["pose"][3],res[1]["pose"][4],res[1]["pose"][5]]
#temp_points = [-0.4648951081194921, 0.1243088866569067, 0.01600231715345407,res[1]["pose"][3],res[1]["pose"][4],res[1]["pose"][5]]
#ret_temp = arm.rm_movej_p(temp_points, 20, 0, 0, 1)
# 等待打印数据
time.sleep(3)

# 结束机械臂控制，删除指定机械臂对象
arm.rm_delete_robot_arm()
