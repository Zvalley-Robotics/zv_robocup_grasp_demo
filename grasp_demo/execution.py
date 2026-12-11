"""通过运控和灵巧手执行起手、抓取、持物收臂。"""

import time

import numpy as np

from catch_lib.catch_base import Config, HOME_JOINT

from .errors import GraspRetry


def prepare_arm(robot, name):
    robot._check_grasp_progress()
    robot._pause_for_tracked_hand()
    robot.require_hand_feedback()
    if not robot.upper_body_subscriber_count():
        raise GraspRetry(f"上肢控制 DDS 通道 {Config.SDK_UPPER_BODY_TOPIC} 没有匹配的订阅者")
    if not robot.hand_client_ready():
        raise GraspRetry("灵巧手 SDK Revo2Client 尚未初始化")
    if np.max(np.abs(robot.realtime_joint - HOME_JOINT)) > Config.MOVE_ARRIVE_JOINT_TOL:
        raise GraspRetry("右臂未在标定 HOME，请按现场流程复位后再启动")

    robot._resolve_object_config(name)
    print("[执行] 张手，按标定航点起手")
    if robot.reset_hand(name) != 0:
        raise GraspRetry("张手指令下发失败")
    if not robot.raise_sequence():
        raise GraspRetry("起手未完成")
    robot.at_preparation_pose = True


def execute_grasp(robot, hover):
    robot._check_grasp_progress()
    robot._pause_for_tracked_hand()
    robot.require_hand_feedback()
    robot.at_preparation_pose = False
    print("[执行] 接近 → 下降 → 闭手 → 抬回 → 确认握持 → 收臂前抬升")
    code = robot._begin_approach(hover)
    if code != 0:
        raise GraspRetry(f"接近指令下发失败（返回码 {code}）")
    while not robot.return_waypoint_reached:
        robot._check_grasp_progress()
        robot._advance_catch_phase()
        time.sleep(Config.MAIN_LOOP_INTERVAL)


def retract_with_object(robot):
    robot._check_grasp_progress()
    robot.require_hand_feedback()
    if robot._hand_in_frozen_box():
        raise GraspRetry("人手进入抓取区域，暂停收臂")
    print("[收臂] 保持闭手，沿起手航点反序回到 HOME")
    robot.retracting = True
    if not robot._return_after_grasp():
        raise GraspRetry("持物收臂未到达 HOME")
    robot.moved = False  # 已完成归位，关节点时不再回放。
    robot.require_hand_feedback()
    if robot._empty_by_angles(robot.realtime_hand_angle) is not False:
        raise GraspRetry("已回 HOME，但手指回读未确认持物")
