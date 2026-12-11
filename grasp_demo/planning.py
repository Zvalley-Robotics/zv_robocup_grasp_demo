"""在 torso_link 中生成右手抓取姿态，并调用 zv_robot_sdk IK 校验。"""

from catch_lib.catch_base import Config

from .errors import GraspRetry


OBJECT_MAX_Y = 0.10  # torso_link 中右臂抓取的物品 y 上限（米）


def plan_grasp(robot, name, target):
    """返回 HR 的接近位姿。下降和抬升的逆解用执行时的关节反馈。"""
    print(f"[规划/IK] 根据 {name} 位姿和肩肘 TF 生成俯抓姿态，校验 {Config.IK_SERVICE}")
    pos = target["pos"]
    y = float(pos[1])
    if y > OBJECT_MAX_Y:
        raise GraspRetry(f"物品 y={y:.3f} 大于上限 {OBJECT_MAX_Y:.3f}（右臂，torso_link 系），不可达")
    if robot._yaw_reference_xy() is None:
        raise GraspRetry(f"肩系无 TF（{Config.BASE_FRAME}->{Config.YAW_REF_FRAME}），不可达")
    hover = robot.get_catch_pose_adjust(name, pos, target["quat"])
    if hover is None:
        raise GraspRetry("悬停点不可达")
    return hover
