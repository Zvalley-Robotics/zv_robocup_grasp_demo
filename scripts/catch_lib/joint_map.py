"""右臂的控制关节顺序、反馈别名及 HOME 关节角。"""

# 上肢指令右臂部分的顺序。
RIGHT_ARM_JOINTS = (
    "right_shoulder_pitch",
    "right_shoulder_roll",
    "right_shoulder_yaw",
    "right_elbow",
    "right_wrist_yaw",
    "right_wrist_pitch",
    "right_wrist_roll",
)

HOME_JOINT_POS = {
    "right_shoulder_pitch": 0.35,
    "right_shoulder_roll": -0.18,
    "right_shoulder_yaw": 0.0,
    "right_elbow": -0.7,
    "right_wrist_yaw": 0.0,
    "right_wrist_pitch": 0.0,
    "right_wrist_roll": 0.0,
}


URDF_TO_SEMANTIC_JOINT = {
    "J_arm_r_01": "right_shoulder_pitch",
    "J_arm_r_02": "right_shoulder_roll",
    "J_arm_r_03": "right_shoulder_yaw",
    "J_arm_r_04": "right_elbow",
    "J_arm_r_05": "right_wrist_yaw",
    "J_arm_r_06": "right_wrist_pitch",
    "J_arm_r_07": "right_wrist_roll",
}


def semantic_joint_name(name):
    return URDF_TO_SEMANTIC_JOINT.get(name, name)
