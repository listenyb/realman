from fastapi import FastAPI, BackgroundTasks
from Robotic_Arm.rm_robot_interface import *
import time
import threading

app = FastAPI()

robot_arm = None

def event_func(data: rm_event_push_data_t) -> None:
    print("The motion is complete, the arm is in place.")
    if data.event_type == 1:  # 轨迹规划完成
        print("运动结果:", data.trajectory_state)
    elif data.codeKey == 2:  # 在线编程文件运行完成
        print("在线编程文件结束id:", data.program_id)

# 初始化机械臂
def init_robot_arm():
    global robot_arm
    if robot_arm is None:
        robot_arm = RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)
        handle = robot_arm.rm_create_robot_arm("192.168.123.18", 8080)
        print("机械臂ID: ", handle.id)
        arm_run_mode = robot_arm.rm_set_arm_run_mode(1)
        print("机械臂当前的运行模式:", arm_run_mode, "其中1:仿真模式,0:真实模式")
        if arm_run_mode == 1:
            print("机械臂处于仿真模式，请检查状态。。。")

# 获取机械臂的路径点
def get_all_points():
    get_points_list = robot_arm.rm_get_global_waypoints_list(1, 10, "a")[1]["points_list"]
    all_points_dict = {}
    for point in get_points_list:
        pose = point["pose"]
        name = point["point_name"]
        for i in range(len(pose)):
            pose[i] = round(pose[i], 3)
        all_points_dict[name] = pose
    return all_points_dict

# 控制机械臂运动的后台任务
def move_robot_background():
    all_points_dict = get_all_points()
    event_callback = rm_event_callback_ptr(event_func)
    robot_arm.rm_get_arm_event_call_back(event_callback)

    for key in reversed(list(all_points_dict.keys())):
        ret = robot_arm.rm_movej_p(all_points_dict[key], 20, 0, 0, 1)
        print(f"已经运动至点 {key}: {all_points_dict[key]}")
    print("全部点位执行完毕。。。")
    time.sleep(1)

@app.on_event("startup")
def startup():
    # 机械臂的初始化
    init_robot_arm()

@app.post("/api/v1/realman/start-movement/")
def start_movement(background_tasks: BackgroundTasks):
    """Start moving the robot arm"""
    background_tasks.add_task(move_robot_background)
    return {"code": 200,"message": "Movement started in the background."}

@app.post("/api/v1/realman/stop-movement/")
def stop_movement():
    """Stop the movement of the robot arm"""
    if robot_arm:
        robot_arm.rm_delete_robot_arm()
        return {"code":200,"message": "Robot arm stopped and deleted."}
    else:
        return {"code":201,"message": "Robot arm is not initialized."}


