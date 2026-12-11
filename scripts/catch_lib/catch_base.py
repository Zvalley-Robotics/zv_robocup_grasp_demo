"""右臂运动、真机反馈、IK 校验及一次抓取的状态机。"""

from __future__ import annotations

import math
import os
import re
import threading
import time
from enum import Enum

import numpy as np
from scipy.spatial.transform import Rotation

from .joint_map import HOME_JOINT_POS, RIGHT_ARM_JOINTS, semantic_joint_name
from .arm_command import UpperBodyCommandMixin
from .sdk_bridge import init_channel_factory, is_real_sdk_active, load_sdk, pin_native_objects

class Config:
    """现场标定的运动、抓取和接口参数。"""

    MODEL_ID = "Z01_std_fixed_head"  # 兼容原右臂补偿缓存标识
    MOTION_CONFIRM_ENV = "ALLOW_UNVALIDATED_MOTION"

    # ═══════════ 1. 控制接口（zv_robot_sdk IK/TF + upper_body_target）═══════════
    # 逆解服务：zv_robot_sdk HandSkillClient.Solve（底层对接 /rpc/hand/{request,response}），
    # 只返回右臂 7 关节。
    # 服务必须以「一次返回完整解」方式运行：ARM_IK_TRAJECTORY_STEP 需大于最大
    # 关节行程（systemd 单元设为 10.0），否则服务返回的是分步轨迹的第一个点。
    IK_SERVICE = "zv_robot_sdk:HandSkillClient.Solve"
    IK_CALL_TIMEOUT = 1.5         # 单次请求等待返回（秒）
    DETECT_RPC_TIMEOUT = 1.5      # 单次检测 RPC 等待返回（秒）
    # 目标位姿的表达坐标系与任务帧：frame_id 必须是 URDF 根 torso_link，任务帧用右手抓取中心 HR
    BASE_FRAME = "torso_link"
    IK_FRAME = "torso_link"
    IK_LINK = "HR"                # URDF link 名（也可写别名 right_hand）
    HAND_FRAME = "HR"             # TF 量测抓取中心位姿用
    # 基准 yaw 的连线起点：right_shoulder_roll_link（右肩）原点指向物品，
    # 在 torso_link xOy 上的方位即基准 yaw。只从 TF 读该帧原点，不写死坐标
    YAW_REF_FRAME = "right_shoulder_roll_link"
    # 右臂 yaw 分段参考：肩参考算出的基准 yaw>0 时，改用肘参考帧原点→目标连线重算一次
    # （yaw≤0 仍用肩参考）。见 _yaw_from_refs。
    YAW_REF_ELBOW_FRAME = "right_elbow_link"

    # 上肢目标：rt/robot/t4_balance/upper_body_target（std_msgs::msg::dds_::Float64MultiArray_，
    # 14 维 = 左臂 7 + 右臂 7，各自 shoulder_pitch/roll/yaw、elbow、wrist_yaw/pitch/roll 顺序）
    # 只把右臂 7 关节给 t4_balance 维稳策略，左臂恒发 LEFT_ARM_HOME，腰/腿/平衡由策略自己管。
    # 每条指令一次性下发即可，adapter 内部对每个新目标做
    # 100 帧@50Hz（≈2s）线性插值——本地不做斜升、不周期重发（重发不同目标会重启插值）。
    SDK_UPPER_BODY_TOPIC = "rt/robot/t4_balance/upper_body_target"
    UPPER_BODY_TOPIC = SDK_UPPER_BODY_TOPIC
    LEFT_ARM_HOME = [0.35, 0.18, 0.0, -0.7, 0.0, 0.0, 0.0]   # 左臂 7 关节 HOME（rad），随每条指令固定下发
    UPPER_INTERP_SEC = 2.0            # adapter 插值窗口（100 帧 / 50Hz），到位判据据此判运动是否结束
    # 阻塞式运动（起手 / 归位 / 抬升）的到位判据：非阻塞阶段另有 CATCH_* 超时
    MOVE_WAIT_TIMEOUT = 12.0          # 阻塞运动单轮等待窗口上限（秒）：实际窗口取
                                      # min(该值, UPPER_INTERP_SEC+SETTLE_SEC)，窗口满仍超差
                                      # 就 trim 重发再等，最多 TRIM_ITERS 轮

    # 运行期反馈断流判定（秒）：关节反馈 / TF 量测超过该时长未刷新即暂停状态机并走重连。
    # 两路刷新都在独立线程/回调里，主线程阻塞（逆解、等到位）不会误判。
    # 断流后不再下发新指令，在途运动走完最后一个目标；不用过期实测做主动冻结
    FEEDBACK_STALE_TIMEOUT = 1.0
    HAND_STATE_STALE_TIMEOUT = 3.0      # [待实测] 手指回读断流判定（秒）：超过即按无效处理，
                                        # 掉落判定不用过期回读（取决于驱动回读发布频率）
    SEED_WAIT_TIMEOUT = 10.0            # 启动等待关节反馈覆盖全部 7 个右臂关节（秒）

    # ═══════════ 2. 起手与复位/放置位姿航点（torso_link 系 HR=右手抓取中心 位姿）═══════════
    # 注意：以下航点、HOME、阈值和抓取参数来自历史 Z01 记录，与默认 Z01_std_fixed_head 的
    # 几何一致，但尚未在 Z01 实机上重新标定。自动运动前必须逐项实测并做低速路径验证。
    # 位姿用 7 维 [x, y, z, qx, qy, qz, qw]（ROS 四元数顺序）在 torso_link 系下表达，
    # 参考点就是抓取中心本身（不再有法兰/TCP 偏移）。
    # 起手/收尾航点的历史来源：2026-11-14 的右臂关节态 sp1/sp2，基于历史 Z01 模型正解；
    # 不能视为 Z01_std_fixed_head 的实机实测结果。
    # 放置位姿沿用历史 Z01 记录的 PLACE_JOINT（见第 7 节），不复用 WP2。
    # 抓取流程内的目标姿态一律由 _target_quat() 生成（HR x 朝正下方）；这几个航点是
    # 手位姿态，沿用历史 Z01 实测的全位姿（位置+姿态），需实机重测。
    WP1 = [-0.0025930347294438865, -0.5544531745298432, -0.019677114100671994,
           0.011159036072811775, 0.02590663343160251, -0.39144288650279263,
           0.9197699651894098]    # sp1 正解：抬手点（手在体侧）
    WP2 = [0.43322305815436357, -0.18639046087229627, 0.17551238234080357,
           -0.6560990693821707, 0.21444354870635746, 0.20920401770943162,
           0.6926627278468978]    # sp2 正解：起手终点（手在身前）

    # ─── 起手三段（暂时只走右手）───
    # 第一段（抬手点）：缺省使用历史 Z01 记录的 INIT_STAGE1_MEASURED_POSE（=WP1，sp1 正解），
    # 只做就地可达性校验、不回退；模型可达不代表实机可达。
    # 仅当 --stage1 显式给定位置目标时才走旧回退路径：沿「right_shoulder_roll_link -> 该点」连线由远及近找
    # 第一个可达点，姿态整条线恒定 INIT_STAGE1_ZY_DEG（见下）。
    INIT_STAGE1_MEASURED_POSE = list(WP1)   # 历史 Z01 抬手点，需实机重测；置 None 则退回 INIT_STAGE1_XYZ
    INIT_STAGE1_XYZ = [0.0, -0.5, 0.0]      # 回退路径目标点（torso_link 系抓取中心，仅 --stage1 用）
    INIT_STAGE1_Z_MIN = 0.0                 # 回退线上抓取中心 z 的下限（不低于 torso_link 高度）
    INIT_STAGE1_PULLBACK_STEP = 0.05        # 沿连线往肩膀方向回退的步长（米）
    INIT_STAGE1_ORIENT_TOL_DEG = 90.0       # 第一段的姿态放宽上限（度）
    # 回退路径第一段姿态：先绕 torso_link z 转 -45°，再绕 torso_link y 转 90°。两次都绕固定的 torso_link 轴
    # （外旋），所以 R = Ry(90°)·Rz(-45°)，不是抓取那套 Rz(yaw)·Ry(90°)。差别是 HR x
    # 不再竖直朝下，而是朝右下方 45° (0,-0.707,-0.707)，且不随连线方位变化。
    # 历史 Z01 实测：该姿态下 p1 就地可达，位置误差 0.2 mm、姿态误差 0.0°、CoM 偏移 1 mm；需实机重测。
    INIT_STAGE1_ZY_DEG = (-45.0, 90.0)
    # 第一段分两拍下发（只动关节角，不做笛卡尔插值）：先动下面这两个肩关节并等到位，
    # 再动其余关节。这两个关节即 right_shoulder_roll（肩滚转）、right_shoulder_yaw（肩偏航）。
    # 收尾走同一位姿时用逆序（先其余关节，再这两个），即起手的时间反演。
    INIT_STAGE1_LEAD_JOINTS = ("right_shoulder_roll", "right_shoulder_yaw")
    # 中间航点（抬手点与终点之间）：沿用 2026-11-16 在 Z01 上读取 torso_link -> HR 得到的常量，
    # 尚未实机重测（[x,y,z,qx,qy,qz,qw]，torso_link 系）。
    INIT_STAGE2_POSE = [0.141203, -0.525963, 0.340818,
                        -0.40866, -0.197023, -0.194788, 0.869618]
    # 第三段（终点，也是退出反向序列的起点）。
    INIT_STAGE3_POSE = list(WP2)     # 历史 Z01 的 sp2 正解，需实机重测
    # ─── 关节航点（起手 / 收手默认走这条）：直接给右臂 7 关节角，不求逆解 ───
    # 顺序同 upper_body_target：right_shoulder_pitch/roll/yaw、right_elbow、
    # right_wrist_yaw/pitch/roll（rad）。2026-11-16 现场把右臂依次摆到四个手位，
    # 每次从 /joint_states 采集一组。起手按 WP1 -> WP2 -> WP3 -> WP4 顺序执行，
    # 收手反序回放，最后关节空间回 HOME_JOINT。
    # 置空列表（或 --stage1 显式给位置目标）则退回上面的笛卡尔位姿航点。
    WP1_JOINT = [-0.018095, -0.055123, -1.604677, -0.203136, -0.118830, 0.005531, 0.051690]
    WP2_JOINT = [-0.046324, -0.117685, -1.536011, -1.322003, 0.020027, -0.119211, 0.028420]
    WP3_JOINT = [-0.530035, -0.352293, -0.720417, -1.614214, 0.855459, -0.638399, -0.343519]
    WP4_JOINT = [-1.319034, -0.265698, -0.349241, -0.725757, 1.490234, 0.028038, 0.036049]
    INIT_JOINT_WAYPOINTS = [WP1_JOINT, WP2_JOINT, WP3_JOINT, WP4_JOINT]
    # 退出：反序走完后，关节空间回到 HOME_JOINT（静止种子位）
    # 到位判据只有一条：实测关节落进目标关节角 ±MOVE_ARRIVE_JOINT_TOL 才算到达、才允许
    # 执行下一步。稳态误差靠 trim 补偿消掉，不靠放大容差，也不再用笛卡尔残差是否还在
    # 改善来判「到位」（那种判法会把 100 mm 级的差当成到位）。
    MOVE_ARRIVE_JOINT_TOL = 0.05      # 关节到位容差（弧度）：位姿段/分拍/回 HOME 共用
    # 起手/收手的过程段可跳过判据：按 HR 在 torso_link 系下的 z 判定当前手位高低。
    # 起手时 z > 阈值（手已经抬高）→ 跳过中间航点，直接下发最后一段；
    # 收手时 z < 阈值（手已经放低）→ 跳过反序回放，直接关节空间回 HOME。
    HR_Z_SKIP_THRESHOLD = -0.05
    # ─── 消残差：trim 参考侧补偿 ───
    # 本体由 RL 策略做 PD 跟踪，重力方向不同稳态误差就不同，直接按 IK 解下发往往差
    # 0.1 rad 量级，永远进不了 0.05。做法是把残余误差按增益加到参考上重发，让实测落到
    # 目标关节角上（判据仍是 0.05，不放大）。
    SETTLE_SEC = 1.0                  # adapter 插值结束后再多等这么久仍超差就 trim
    TRIM_ENABLED = True              # 残差补偿开关（APPROACH/下降/放置/阻塞运动共用）
    TRIM_GAIN = 1.0                   # 误差 -> 参考补偿的增益
    TRIM_MAX = 0.5                    # 单关节累计补偿限幅（rad），防止发散
    TRIM_ITERS = 6                    # 最多补偿几次
    # trim 停滞保护：补偿是「推参考让实测跟上」，若上一轮推了 Δcomp 而残差几乎没减小
    # （减小量 < TRIM_STALL_RATIO×Δcomp），说明手臂被接触/饱和顶住、推力没转成位移，
    # 继续加补偿只会越压越紧。连续 TRIM_STALL_COUNT 轮不转化即判停滞，提前失败并撤补偿，
    # 不再顶着接触加力到 TRIM_MAX，也不把这段坏补偿写进前馈
    TRIM_STALL_RATIO = 0.3            # 残差减小量 / 上轮补偿量 低于此值视为「推而不动」
    TRIM_STALL_COUNT = 2              # 连续多少轮不转化判停滞
    TRIM_STALL_MIN_DELTA = 0.01       # 上轮补偿量小于此值（rad）不参与停滞判定，避免噪声
    # 前馈总开关：具体策略（查表/MLP）由变体实现，首次执行阶段仍按原逻辑 trim。
    TRIM_FF_ENABLED = True
    # 右臂补偿缓存路径沿用现场历史数据。
    TRIM_FF_FILE = os.environ.get(
        "TEST_CATCH_TRIM_FF_FILE",
        os.path.expanduser("~/.cache/hand_ws/z01_trim_ff.json"))
    # 指尖高度保护的下限（torso_link 系，米，见 MIDDLE_TIP_HR / THUMB_TIP_HR）：
    # 任一指尖低于该值时抬高指令 z，防撞桌。抓取姿态下 HR 的 x 轴朝 torso_link 正下方
    # （R = Rz(yaw)·Ry(90°)），指尖在 HR 下方 0.02 m，故等价于抓取中心 z 下限 ≈ -0.03。
    # [待实测] 2026-11-18 下降触桌实测：HR z≈-0.045 时指尖(≈-0.065)压桌，桌面约 -0.06；
    # 原 -0.1 低于桌面、保护失效，现抬到桌面上方约 1.5cm 裕量处，需按实际桌面复核
    SAFE_Z_THRESHOLD = -0.05
    # 抓取目标的 y 下限（torso_link 系，米）：物品 y 小于该值时直接丢弃，不参与抓取
    OBJECT_MIN_Y = -0.3

    # 大范围移动保护：目标与当前 HR 在 xOy 平面的投影距离超过 MOVE_SAFE_XY_DIST 时，
    # 强制走「先抬到 MOVE_SAFE_Z → 平移到目标 xOy 上方 MOVE_SAFE_Z → 再带姿态落到目标」
    # 三段；前两段只要求位置到，姿态为「HR 绕自身 z 转 -45° 的指向标严格对准 right_shoulder_roll_link->HR」
    # （见 _move_high_blocking），避免手臂在低位横扫桌面/物品
    MOVE_SAFE_XY_DIST = 0.1        # 触发三段移动的 xOy 投影距离（米）
    MOVE_SAFE_Z = 0.3             # 抬升与高处平移的 HR z（torso_link 系，米）
    HIGH_ARRIVE_JOINT_TOL = 0.15   # 高处航点到点容差（rad）：只是过路航点，只要求大致到位，
                                   # 不做残差/前馈修正，避免 trim 迭代拖慢行程
    # 高处航点姿态：R = A·Rz(该角度)·Spin，A 把 HR x 轴最小旋转到 right_shoulder_roll_link->HR 三维单位向量，
    # 于是指向标 (Rz(-45°)·x) 与 right_shoulder_roll_link->HR 零残差；该角度即指向标相对 HR x 轴的偏置；
    # 最后再绕指向标自身自转 -MOVE_SAFE_SPIN_DEG（常量为正 90°，负号在代码里取；
    # 自转不改变指向，只定手掌滚转）
    MOVE_SAFE_YAW_OFFSET_DEG = 45.0
    MOVE_SAFE_SPIN_DEG = 90.0

    # ═══════════ 3. 灵巧手指尖几何 ═══════════
    # 指尖在 **HR（右手抓取中心系）** 下的位置（米，沿用历史 Z01 标定，需实机重测）。抓取过程中 HR 的 x 轴恒朝
    # torso_link 正下方，只有 x 分量影响高度；y 分量是两指向闭合方向一侧的张开量，z 为 0。
    # 用途：由抓取中心位姿解算两个指尖高度，任一指尖低于 SAFE_Z_THRESHOLD 时抬高指令 z，
    # 同时打印日志并用于抓空判定的几何校核。
    MIDDLE_TIP_HR = np.array([0.02, -0.03, 0.0])   # 历史 Z01 中指指尖，需实机重测（HR 系，米）
    THUMB_TIP_HR = np.array([0.02, 0.03, 0.0])     # 历史 Z01 拇指指尖，需实机重测（HR 系，米）

    # ═══════════ 4. 灵巧手抓取动作（ToolCmd.tar_pos，按物品名）═══════════
    # Revo2 走 /robot/tool_control/tool_cmd：6 通道 tar_pos，0=全开、1000=全闭，
    # 顺序 [THUMB, THUMB_AUX, INDEX, MIDDLE, RING, PINKY]
    HAND_CH_THUMB = 0
    HAND_CH_INDEX = 2
    HAND_CH_MIDDLE = 3
    HAND_DOF_COUNT = 6
    HAND_POS_CLOSED = 1000   # tar_pos/actpos 上限：完全闭合
    # 灵巧手指令只在期望 tar_pos 变化时下发一次，不做周期重发（抓空探测的重复值用 force 强制下发）

    # 出厂已知预设（brainco_hand_skills/skills/catch/__init__.py），非本任务标定值
    HAND_PRESET_OPEN = [0, 1000, 0, 0, 0, 0]                     # 张手（拇侧摆到位=闭合向）
    HAND_PRESET_GRASP = [500, 1000, 500, 500, 500, 500]       # 五指包络
    HAND_PRESET_OPEN_3 = [0, 1000, 0, 0, 1000, 1000]       # 三指放开
    HAND_PRESET_PINCH = [500, 1000, 500, 500, 1000, 1000]       # 三指捏取

    # 灵巧手默认张开角度：物品名 -> 张开 tar_pos 一一映射（抓取前对准、释放后回位）
    # [待实测] 目前所有物品都填同一张手预设
    DEFAULT_HAND_ANGLE = {
        "controller": list(HAND_PRESET_OPEN_3),
        "pipe": list(HAND_PRESET_OPEN),
        "orange": list(HAND_PRESET_OPEN),
        "avocado": list(HAND_PRESET_OPEN),
        "bottle": list(HAND_PRESET_OPEN),
        "bottle_vertical": list(HAND_PRESET_OPEN),
        "cable": list(HAND_PRESET_OPEN),
        "wrist_part": list(HAND_PRESET_OPEN_3),
    }
    # 未在 DEFAULT_HAND_ANGLE 中定义的物品名（含未发布名字）统一使用的张开 tar_pos
    DEFAULT_CATCH_HAND_ANGLE = list(HAND_PRESET_OPEN)

    # 预设灵巧手抓取动作：物品名 -> 闭合 tar_pos 一一映射，一条指令控制 5 指 6 自由度；
    # 位置指令持续有效，手指保持抓取状态直至放置释放
    # [待实测] controller / wrist_part 是三指捏取、其余五指包络
    CATCH_HAND_SEQUENCE = {
        "controller": list(HAND_PRESET_PINCH),
        "pipe": list(HAND_PRESET_GRASP),
        "orange": list(HAND_PRESET_GRASP),
        "avocado": list(HAND_PRESET_GRASP),
        "bottle": list(HAND_PRESET_GRASP),
        "bottle_vertical": list(HAND_PRESET_GRASP),
        "cable": list(HAND_PRESET_GRASP),
        "wrist_part": list(HAND_PRESET_PINCH),
    }
    # 未在 CATCH_HAND_SEQUENCE 中定义的物品名（含未发布名字）统一执行的默认动作
    DEFAULT_CATCH_SEQUENCE = list(HAND_PRESET_GRASP)

    # ═══════════ 5. 抓取流程（张手 → 接近 → 下降 → 闭合 → 抬回）═══════════
    CATCH_ARRIVE_DISTANCE = 0.02   # 到位距离容差（米）：APPROACH 比 xOy 偏差（另需关节残差
                                   # ≤APPROACH_ARRIVE_JOINT_TOL）；下降/抬回比三维位置偏差
    # APPROACH 残差补偿/前馈：接近目标每次都不同，前馈策略由变体实现；
    # 每次修正无论是否到位都记录（查表记点位 / MLP 记训练样本）
    APPROACH_FF_INIT_GAIN = 1.0    # 未触发 trim 就到位时，用到位瞬间关节残差×该增益继续学习
    # 接近点查表缓存（trim_table.TrimTableMixin 用；查表版作前馈主来源，MLP 版同步写入）
    APPROACH_FF_MERGE_DIST = 0.03  # 小于该距离视为同一个接近点：覆盖而不是新增
    APPROACH_FF_MAX_ITEMS = 500    # 接近点缓存上限，超出丢弃最旧
    APPROACH_TRIM_JOINT_TOL = 0.015 # APPROACH 补偿停止门限（rad）：必须严于
                                    # APPROACH_ARRIVE_JOINT_TOL，否则残差停在两者之间
                                    # 时 trims 不再修正、到位判据又永远达不到（死等超时）
    APPROACH_TRIM_INTERVAL = 3.0   # APPROACH 补偿间隔（秒）：等 adapter 插值 2s + 静置 1s
    APPROACH_ARRIVE_JOINT_TOL = 0.05  # 到位要求右臂关节残差（rad，约 1cm 末端）
    APPROACH_ARRIVE_STABLE = 0.5      # 到位条件需连续保持的时间（秒），避免冻在运动中途
    APPROACH_ARRIVE_MAX_SPEED = 0.05  # 到位要求右臂关节最大速度（rad/s），
                                      # 过滤"插值途中穿过目标点"的假到位
    # CATCH 下降：在 APPROACH 冻结的前馈补偿基础上，把抓取目标从悬停点下降到
    # 「物品抓取点 z + CATCH_Z」，到位后做小幅残差修正并保存前馈，再闭合灵巧手并准备收臂
    CATCH_TRIM_INTERVAL = 3.0      # 下降段残差修正间隔（秒）：等 adapter 插值 + 静置
    CATCH_TRIM_JOINT_TOL = 0.025    # 下降段残差修正停止门限（rad）
    CATCH_APPROACH_TIMEOUT = 15.0  # 接近阶段超时（秒），超时停止运动并转入 DETECTION 结束本轮
    # [调试] 只测 APPROACH：到位/超时后暂停并保持当前位置，不进入 CATCH
    # （下降、闭合、抬回都不执行）。恢复完整抓取流程时改为 False
    TEST_APPROACH_ONLY = False
    # [调试] TEST_APPROACH_ONLY 时给接近目标额外抬高（米），避免指尖蹭桌；
    # 只在 TEST_APPROACH_ONLY=True 时生效，完整抓取流程不受影响
    APPROACH_TEST_LIFT_Z = 0.10
    # [调试] TEST_APPROACH_ONLY 时的接近超时（秒），给足观察时间
    APPROACH_TEST_TIMEOUT = 100.0
    # 非 TEST_APPROACH_ONLY（完整抓取流程）时，接近目标相对检测点的固定悬停偏移
    # （米，抓取偏航系：dx 沿抓取方向、dy 沿其左侧；dz 仍为 torso_link z。
    #  加到接近目标前 dx/dy 先绕 torso_link z 旋转本轮采用的 yaw——yaw=0 时就是 torso_link +x/+y）。
    # 只影响接近/抬回的悬停点；下降段以偏移前的抓取点高度为基准（catch_object_z）
    CATCH_TARGET_OFFSET = (-0.02, 0.04, 0.07)
    # CATCH 抓取动作：手已在 DETECTION/APPROACH 张开；保持 x,y 与姿态不变，
    # 下降点 z = 物品抓取点高度 + CATCH_Z（接近目标的 dz 悬停偏移不参与下降基准），
    # 低于总下限 DESCEND_Z_MIN 时直接采用下限，闭合灵巧手后抬回接近目标高度。
    # CATCH_Z 为正：HR 原点在两指尖连线中点向掌心偏 0.02m 处（指尖在 HR 下方 0.02m），
    # 要让手指兜住物品，HR 须停在物品抓取点上方约 2~3cm，而非降到物品点本身
    CATCH_Z = 0.04                 # 相对物品抓取点高度的掌心偏置（米）；+0.02 复现旧版可抓深度
    # 物品专属偏置（米）：未列出的物品用 CATCH_Z。controller 是矮件，浅抓即可（再高 1cm）
    CATCH_Z_BY_OBJECT = {"controller": 0.03}
    # CATCH 各段非阻塞：下降下发后每拍用 TF 实测位姿比距离；抬回只设置新的参考目标，
    # 由放置目标自然衔接（上肢指令是「只有最后一个目标生效」的连续跟踪）。
    # 下降进入 CATCH_ARRIVE_DISTANCE 容差后还需连续停稳 CATCH_DESCEND_STABLE 秒才下发闭合
    # 超过 CATCH_DESCEND_TIMEOUT 未到位则冻结参考并结束本轮。
    # （下降段每次残差修正都会重启 adapter 插值，超时必须覆盖插值+修正的时间）
    CATCH_DESCEND_STABLE = 0.5
    CATCH_DESCEND_TIMEOUT = 15.0
    # 抬回段同样是非阻塞的：上肢指令只有最后一个目标会生效，必须等抬回完成才能下发
    # 放置，否则物品会被贴着桌面拖到放置位。完成判据（_catch_lift_wait）：
    # 三维残差进 CATCH_ARRIVE_DISTANCE；或残差连续 CATCH_LIFT_STABLE 秒不再改善
    # 且 z 已到达抬回目标附近（高度没到的平台期不算完成，继续等超时兜底）；
    # 都不满足且超过 CATCH_LIFT_TIMEOUT 则冻结参考、结束本轮（回放置位张手后开下一轮）。
    CATCH_LIFT_TIMEOUT = 8.0
    # 抬回残差连续该时长不再改善且达到高度时，视为抬回完成。
    CATCH_LIFT_STABLE = 1.0
    # [待实测] 下降点 z 总下限（米，torso_link 系抓取中心 HR z）：物品抓取点高度 + CATCH_Z
    # 低于该值时直接采用该下限。2026-11-18 触桌实测 HR z≈-0.045 即压桌，下限取其上方
    # 约 2.5cm 裕量处；原 -0.10 低于桌面、保护失效。需按实际桌面复核
    DESCEND_Z_MIN = -0.02
    # 抓空/掉落判定（actpos 0~1000，数值越大越闭合）：拇指 / 食指 / 中指的 actpos 都达到
    # 「本轮闭合指令 tar_pos - GRASP_EMPTY_MARGIN」，即三指无阻挡闭到指令位 => 指间没有
    # 物品；被物品挡住则停在更小的值上。相对指令值判定，换闭合预设不用重标阈值
    # （旧绝对阈值 900 高于预设 tar_pos 500，空抓也闭不到，判定永远不会触发）。
    GRASP_EMPTY_MARGIN = 30           # 抓空裕量。设空抓回读差 g_empty=tar-actpos(空)、
                                      # 握持回读差 g_hold=tar-actpos(握持)，须 g_empty ≤ 裕量 < g_hold：
                                      # 不小于空抓差才能判出空抓，小于握持差才不会把握持误判成空抓。
                                      # 实测 orange：空抓三指≈500(差≈0)、握持≈276~306(差≈194~227)，
                                      # 30 落在区间内且偏保守，换更大/更小物品再复核

    # ─── 人手入侵保护（FROZEN）───
    # 视觉侧发布的人手 TF 帧（挂在 camera_real_link 下，无手时可能停发）。任一帧原点
    # 落在 FROZEN_BOX 内即判「有人在操作」：状态机切 FROZEN，冻结手臂并暂停一切手部动作。
    # 离开判定：连续 FROZEN_EXIT_ABSENCE_SEC 没有「新鲜且在范围内」的手帧（移出范围或
    # 停发都算离开），随后结束本轮抓取。
    FROZEN_BOX_MIN = (0.0, -0.3, -0.1)   # 保护范围下限（torso_link 系，米）
    FROZEN_BOX_MAX = (0.6, 0.3, 0.5)     # 保护范围上限（torso_link 系，米）
    FROZEN_HAND_FRAMES = ("hand", "hand_2")  # 追踪的人手 TF 帧名
    FROZEN_HAND_STALE_TIMEOUT = 1.0      # 手帧超过该时长未刷新按「手不在」处理（秒）
    FROZEN_EXIT_ABSENCE_SEC = 0.5        # 范围内连续无手多久才退出 FROZEN（消抖，秒）

    # 重发相同的闭合指令并等待新的手指回读确认夹持。
    EMPTY_PROBE_CLOSE_SETTLE = 1.0

    # ═══════════ 6. 抓取目标计算（抓取中心即 HR，姿态只留 yaw）═══════════
    # 话题 position 就是抓取中心的目标位置：本体没有法兰/TCP 偏移的概念，URDF 的 HR
    # 本身就是右手抓取中心，目标位置 = 物品抓取点位置，不做任何平移。
    # 姿态只有一个约定：整个抓取过程中 HR 的 x 轴恒朝 torso_link 正下方，即
    #     R_target = Rz(yaw) · Ry(90°)
    # x 朝下后其余两轴都落在水平面内：HR z 指向 yaw 方位、HR y 指向 yaw+90° 方位，
    # 于是唯一要定的就是 yaw。按实测的手几何，四指与拇指的连线（也是闭合线）就是 y 轴线，
    # 所以基准 yaw 的作用是让「四指那一侧（-y）」转向 right_shoulder_roll_link->物品连线方向。
    GRASP_DOWN_QUAT = list(Rotation.from_euler("Y", 90.0, degrees=True).as_quat())
    # HR 系里「应对准 right_shoulder_roll_link->物品连线」的轴 与「拇指->四指闭合方向」的轴。
    # 写成带符号的轴号：1=y、2=z，负号取该轴的相反半轴；绝对值只能是 1 或 2（0=x 已固定用于朝下）。
    # 实测（四指沿 +x/-y 的 45°、拇指沿 +x/+y 的 45°）：x 朝下时四指的水平投影是 -y，
    # 拇指->四指的闭合方向也是 -y，两者落在同一条 y 轴线上，所以都填 -1。
    # 闭合轴比较时带 ±180° 翻转，符号不影响结果；指向轴的符号会影响 orange 等直接取
    # 基准 yaw 的物品，实测发现手背对物品就把它改成 1。
    HAND_POINTING_AXIS = -1
    HAND_CLOSING_AXIS = -1
    # GraspNet 抓取参考系轴约定：x=接近方向(approach)，y=夹爪开合方向(binormal，闭合轴)
    GRASP_CLOSING_AXIS = 1
    # 灵巧手允许的偏航范围（相对基准 yaw，单位度，作为偏移上下界）。
    # 基准 yaw = torso_link xOy 平面内「YAW_REF_FRAME(right_shoulder_roll_link) 原点 -> 物品」连线的方位角，
    # 该原点每轮从 TF 现读。
    # 话题姿态算出的偏航（或其翻转 180°）落在 [基准+MIN, 基准+MAX] 内则直接抓；
    # 两个朝向都越界时，取离范围更近的朝向并夹到最近的边界，仍按该边界姿态尝试抓取
    HAND_YAW_MIN_DEG = -20.0
    HAND_YAW_MAX_DEG = 20.0
    # pipe 专用偏航（度）：以话题姿态角度为基准取 ±PIPE_YAW_OFFSET_DEG 两个角度及其
    # 180° 翻转共四个候选，选第一个落在合法范围（基准 + HAND_YAW_MIN/MAX）内的；
    # 都不在范围内则取距离最近的候选并夹到最近的边界
    PIPE_YAW_OFFSET_DEG = 10.0
    # 位置优先：位置必须到位，姿态允许偏差。标称姿态无解时，在下列范围内绕 torso_link x/y 轴
    # 逐步偏转姿态重试，采用第一个位置能到位的姿态（姿态偏差最小者）
    ORIENT_TOLERANCE_DEG = 45.0    # 允许的姿态偏转上限（度）
    ORIENT_SEARCH_STEP_DEG = 15.0  # 姿态偏转搜索步长（度）

    # ═══════════ SDK 纯 DDS 与 RPC 接口 ═══════════
    SDK_JOINT_STATE_TOPIC = "rt/robot/driver/joint_states"       # 关节反馈（DDS）
    SDK_TOOL_STATE_TOPIC = "rt/robot/tool_control/tool_states"   # 灵巧手回读（DDS）
    SDK_DDS_QUEUE_LEN = 5
    SDK_DDS_RELIABLE = False
    JOINT_STATE_TOPIC = SDK_JOINT_STATE_TOPIC
    TOOL_STATE_TOPIC = SDK_TOOL_STATE_TOPIC
    HAND_CMD_DESC = "zv_robot_sdk:Revo2Client"
    HAND_DISCOVERY_RETRY_SEC = 0.5             # Revo2Client.SetPositions 偶发无订阅者时的短时发现重试上限（秒）
    # 回读侧不同版本桥接可能上报 "Right Tool" 或 "Right"，两者均兼容
    HAND_STATE_NAME = "Right Tool"
    HAND_STATE_NAMES = ("Right Tool", "Right")
    DETECT_SERVICE = "zv_robot_sdk:HandSkillClient.DetectObjects"
    TF_SOURCE_DESC = "zv_robot_sdk:HandTransformClient (rt/hand_tf/tf, rt/hand_tf/tf_static)"

    # ═══════════ 10. 循环节拍 ═══════════
    STATE_READ_INTERVAL = 0.05  # 状态采集线程周期（20Hz：TF 末端位姿量测）
    MAIN_LOOP_INTERVAL = 0.05   # 主循环周期（20Hz）

def quat_to_matrix(quat):
    return Rotation.from_quat(np.asarray(quat, dtype=float)).as_matrix()


def matrix_to_quat(matrix):
    return Rotation.from_matrix(matrix).as_quat()   # (x, y, z, w)


def _signal_to_keyboard_interrupt(signum, _frame):
    """SIGTERM/SIGHUP 默认直接终止进程、不走 finally，收臂就没了。转成 KeyboardInterrupt
    让主线程沿 Ctrl+C 的同一条路径收尾。SIGKILL 与断电拦不住，本体保持最后一个上肢目标。"""
    raise KeyboardInterrupt(f"收到信号 {signum}")


# 内部关节状态、目标和补偿统一使用 upper_body_target 的右臂 7 关节顺序。
JOINT_COUNT = len(RIGHT_ARM_JOINTS)
JOINT_INDEX = {name: i for i, name in enumerate(RIGHT_ARM_JOINTS)}
HOME_JOINT = np.array([HOME_JOINT_POS[name] for name in RIGHT_ARM_JOINTS], dtype=float)
# 分拍的先导关节（7 维向量里的下标, 打印标签）：起手第一段先一起动肩滚转+肩偏航；
# 收尾 p3->p1 只先动肩偏航，到位后再动其余关节。
STAGE1_LEAD_IDX = np.array([JOINT_INDEX[n] for n in Config.INIT_STAGE1_LEAD_JOINTS],
                           dtype=int)
RAISE_LEAD = (STAGE1_LEAD_IDX, "肩滚转+肩偏航")
RETRACT_LEAD = (np.array([JOINT_INDEX["right_shoulder_yaw"]], dtype=int), "肩偏航")
# p1 姿态四元数 (x,y,z,w)：外旋 zy，即 R = Ry(90°)·Rz(-45°)
STAGE1_QUAT = [float(v) for v in Rotation.from_euler(
    "zy", Config.INIT_STAGE1_ZY_DEG, degrees=True).as_quat()]


# ─────────────────────── 状态机定义 ───────────────────────

class CatchPhase(Enum):
    DETECTION = 1
    APPROACH = 2
    CATCH = 3
    FROZEN = 5


# ─────────────────────── 核心控制器 ───────────────────────

class TrimStallGuard:
    """trim 停滞判据：跟踪「上一轮补偿是否把残差推下去」。自由空间里补多少残差就消多少
    （转化率≈1）；顶着接触/饱和时推了补偿残差几乎不动（转化率≈0）。连续多轮不转化即判
    停滞，调用方据此提前失败、停止加力。每个阶段开始时新建一个实例。"""
    def __init__(self):
        self.last_err = None      # 上一轮推补偿前的最大残差
        self.last_delta = 0.0     # 上一轮推下的补偿量（rad）
        self.stall = 0            # 连续不转化轮数

    def stalled(self, cur_err):
        """本轮测得残差 cur_err，按上一轮补偿的转化情况更新停滞计数，返回是否已停滞。
        须在推本轮补偿之前调用；首次（无上一轮）不判停滞。"""
        if self.last_err is not None and self.last_delta > Config.TRIM_STALL_MIN_DELTA:
            reduction = self.last_err - cur_err
            if reduction < Config.TRIM_STALL_RATIO * self.last_delta:
                self.stall += 1
            else:
                self.stall = 0
        return self.stall >= Config.TRIM_STALL_COUNT

    def pushed(self, cur_err, delta):
        """本轮已推下补偿 delta（推前残差 cur_err），记录供下一轮判转化。"""
        self.last_err = cur_err
        self.last_delta = float(delta)


class BaseActionController(UpperBodyCommandMixin):
    """从后台线程采集反馈，为右臂下发经过检查的运动目标。"""

    dry_run = False
    pause = False
    no_home = False
    open_hand_at_home = False

    def __init__(
        self,
        *,
        sdk_dir: str | None = None,
        domain_id: int | None = None,
        dds_uri: str | None = None,
        network_interface: str | None = None,
    ):
        if os.environ.get(Config.MOTION_CONFIRM_ENV) != "1":
            raise RuntimeError(
                "Z01 航点、HOME 与安全阈值尚未完成实机标定；已禁止自动运动。"
                f"完成标定和低速验证后，显式设置 {Config.MOTION_CONFIRM_ENV}=1 才能运行。")

        self._sdk_dir = sdk_dir
        self._domain_id = domain_id
        self._dds_uri = dds_uri
        self._network_interface = network_interface
        self.zv = None
        self.hand_skill_client = None
        self.tf_client = None
        self.joint_sub = None
        self.revo2_client = None
        self.tool_sub = None
        self._sdk_closed = False

        # 全身反馈实时状态（TF 读 torso_link -> HR 末端位姿，/joint_states 读右臂关节位置）
        self.realtime_ee_pose = [0.0] * 7     # torso_link 系 HR 位姿 [x,y,z,qx,qy,qz,qw]
        self.ee_pose_stamp = 0.0              # 最近一次 TF 量测成功时刻（运行期断流判定）
        self.realtime_joint = HOME_JOINT.copy()   # 右臂 7 关节实测位置（rad）
        self.joint_stamp = 0.0                # 最近一次关节反馈刷新时刻（运行期断流判定）
        self.joint_speed = 0.0                # 右臂关节最大速度（rad/s，最近两帧差分）
        self._joint_prev = None               # 上一帧关节位置（用于估速）
        self._joint_prev_stamp = 0.0
        self.joint_ready = False              # /joint_states 是否已覆盖全部 7 个右臂关节

        # 灵巧手实时状态（ToolStates 回读，actpos 0~1000：0=全开 1000=全闭）
        self.realtime_hand_angle = [0] * Config.HAND_DOF_COUNT
        self.hand_state_valid = False         # 最近一次 ToolStates 是否有效
        self.hand_state_stamp = 0.0           # 最近一次有效手指回读时刻（断流判定）
        # 灵巧手指令只在期望 tar_pos 变化时下发一次（不周期重发）；hand_cmd 记录当前期望状态
        self.hand_cmd = None                  # 期望 tar_pos（0~1000），None = 尚未下发过
        self.hand_cmd_tag = ""                # 该指令来源标签（失败时用于提示）
        self.last_hand_cmd_time = 0.0         # 最近一次发布尝试时刻

        # 人手入侵保护（FROZEN）
        self.frozen_prev_phase = None         # 进入 FROZEN 前的子阶段（退出时按它分流恢复）
        self.frozen_no_hand_since = 0.0       # 范围内连续无手的起始时刻（0=当前有手）

        self.ros_lock = threading.Lock()  # 保护最新检测消息
        self._init_ff()
        self.catch_target_joint = None  # APPROACH 的逆解关节目标（补偿基准）
        self.approach_comp = None       # APPROACH 当前累计关节补偿
        self.catch_arm_comp = None      # APPROACH 到位时冻结下来的补偿：CATCH 期间每次下发都要叠加
        self.approach_ok_since = 0.0    # APPROACH 到位条件首次满足的时刻（0 = 未满足）
        self.approach_trim_count = 0    # APPROACH 已补偿次数
        self.approach_next_trim_time = 0.0  # 下一次允许补偿的时刻
        self.approach_stall_guard = TrimStallGuard()  # APPROACH 补偿停滞判据

        # 抓取流程状态
        self.catch_phase = CatchPhase.DETECTION
        self.catch_target_pose = None   # 抓取目标 [x,y,z,qx,qy,qz,qw]（torso_link 系 HR）
        self.catch_object_z = None      # 物品抓取点原始高度（torso_link z，接近偏移施加前）：
                                        # 下降段以它为基准，接近偏移只影响接近/抬回高度
        self.catch_start_time = 0.0     # 进入 APPROACH 时刻（超时判断）
        self.catch_grasp_done = False   # 闭合指令已下发且尚未确认张手（可能握持物品）；
                                        # 张手指令成功下发（reset_hand）才清，失败路径保留
        self.catch_descend_target = None  # 本轮下降目标位姿（下降轮询判到位用）
        self.catch_descend_start = 0.0    # 下降指令下发时刻（下降超时判断）
        self.catch_descend_stable_since = 0.0  # 下降进入到位容差的起始时刻（0=未进入）
        self.catch_descend_joint = None   # 下降点逆解（不含补偿，残差修正的基准）
        self.catch_descend_comp = None    # 下降段累计关节补偿（命令 = 下降点逆解 + 补偿）
        self.catch_descend_trim_count = 0     # 下降段已修正次数
        self.catch_descend_next_trim_time = 0.0  # 下一次允许下降段修正的时刻
        self.catch_descend_stall_guard = TrimStallGuard()  # 下降段补偿停滞判据
        self.catch_lift_target = None     # 本轮抬回目标位姿（闭合后抬回最初高度）
        self.catch_lift_start = 0.0       # 抬回指令下发时刻（抬回超时判断）
        self.catch_lift_best = float("inf")   # 抬回残差历史最好值（判"不再修正"）
        self.catch_lift_stable_since = 0.0    # 抬回残差不再改善的起始时刻（0=未开始）
        self.catch_hand_action = None   # 本轮抓取动作期望 tar_pos（start_catch 按物品名选取）
        self.round_object_name = ""     # 本轮抓取物品名快照（用于选取抓取动作/张开角度）

        # ─── 上肢目标：q_target 由单臂逆解得到，右臂 7 关节一次性发给 upper_body_target，
        #     接口内部做 100 帧@50Hz（≈UPPER_INTERP_SEC）插值，本地不再斜升/周期重发 ───
        self._init_upper_body_command(Config, JOINT_COUNT)

        # ─── 起手/收尾：每段只解一次逆解，收尾原样反向回放 ───
        self.stage_cache = {}                 # 段标签 -> {q, resolved, reason, nominal, cmd}
        self.stage1_xyz = list(Config.INIT_STAGE1_XYZ)  # 回退路径目标点（--stage1 显式给定时用）
        self.stage1_measured_pose = (list(Config.INIT_STAGE1_MEASURED_POSE)
                                     if Config.INIT_STAGE1_MEASURED_POSE else None)
        self.stage1_pose = None               # 抬手点（回退后的最近可达位姿），收尾兜底用
        self.moved = False                    # 是否真的下发过运动（没动过就不必收臂）

        # 反馈回读的中间缓存（回调线程写、主线程读，均为整体替换，不加锁）
        self._joint_cache = {}             # URDF 关节名 -> 最近一次实测位置
        self.joint_missing_reported = False  # 关节名映射不全的提示只打一次
        self.last_hand_state_desc = ""     # 上次打印过的手状态描述（避免刷屏）

        # 后台线程控制
        self.state_reading_thread = None
        self.state_reading_running = False

        # 连接管理：arm_disconnected 表示控制链路/反馈不可用，由初始化/重连的就绪检查
        # （_wait_robot_ready）与运行期断流检查（_feedback_stale_reason）判定，
        # 单次指令失败不触发
        self.arm_connected = False
        self.arm_disconnected = False
        self.disconnect_reason = ""
        self.last_op_warn_time = 0.0    # 指令失败提示节流
        self.last_hand_warn_time = 0.0  # 灵巧手发布失败提示节流
        self.last_ik_ms = 0.0
        self.last_target_skip_print = 0.0  # 抓取目标被丢弃提示的节流时刻

        self.abort_requests = False     # 置位后在途等待立刻返回，只在收尾运动做完后置位

        self.init_sdk()
        self.init_robot()

        try:
            self.start_state_reading_thread()
        except BaseException:
            self.shutdown()
            raise

    def _mark_disconnected(self, reason):
        """首次发现控制链路或反馈不可用时记录原因。由就绪检查与运行期
        断流检查判定：逆解服务不可用、关节反馈未覆盖全部关节或断流、TF 查不到末端
        或断流、upper_body_target 被别的节点占住、当前位姿逆解自检未通过。"""
        if not self.arm_disconnected:
            self.arm_disconnected = True
            self.disconnect_reason = reason
            print(f"[Robot] 反馈/接口不可用（{reason}），停止下发本轮新目标")

    def _note_op_error(self, context, message):
        """记录单次指令/请求失败（连接正常）：只节流打印，不判定链路故障"""
        now = time.monotonic()
        if now - self.last_op_warn_time >= 2.0:
            self.last_op_warn_time = now
            print(f"[Robot] {context} 失败：{message}；反馈正常，按单次指令失败处理")

    def _feedback_stale_reason(self):
        """运行期反馈断流检查：关节反馈或 TF 量测超过 FEEDBACK_STALE_TIMEOUT 未刷新
        即返回原因，否则 None。初始化就绪后两路时间戳必然已刷新，不会起步误判。"""
        now = time.monotonic()
        stale = []
        if now - self.joint_stamp > Config.FEEDBACK_STALE_TIMEOUT:
            stale.append(f"关节反馈超过 {Config.FEEDBACK_STALE_TIMEOUT:.1f}s 未刷新")
        if now - self.ee_pose_stamp > Config.FEEDBACK_STALE_TIMEOUT:
            stale.append(f"TF 末端量测超过 {Config.FEEDBACK_STALE_TIMEOUT:.1f}s 未刷新")
        return "、".join(stale) if stale else None

    def comm_ok(self) -> bool:
        """检查 SDK/DDS 通信与任务运行状态是否可用。"""
        return not self._sdk_closed and not self.abort_requests and self.zv is not None

    def init_robot(self):
        """等三路就绪才允许运动（fail-closed）：
          1. SDK 关节反馈（rt/robot/driver/joint_states）覆盖全部 7 个右臂关节；
          2. SDK TF（HandTransformClient）能查到 torso_link -> HR（末端实测位姿）；
          3. SDK 逆解（HandSkillClient.Solve）当前位姿自解可达。
        任一项在初始化超时前未满足即置 arm_disconnected。"""
        print("[Robot] 内置航点和阈值来自历史记录，自动运动前须完成实机标定和低速路径验证。")
        deadline = time.monotonic() + Config.SEED_WAIT_TIMEOUT
        while self.comm_ok():
            if self._wait_robot_ready():
                break
            if time.monotonic() >= deadline:
                break
        if self.arm_connected:
            print(f"[Robot] 就绪：逆解 {Config.IK_SERVICE}，任务帧 {Config.BASE_FRAME} -> "
                  f"{Config.IK_LINK}，上肢目标 {Config.SDK_UPPER_BODY_TOPIC}"
                  f"（每条指令一次性下发，adapter 内部插值≈{Config.UPPER_INTERP_SEC:.1f}s）")
            return
        self._mark_disconnected(self.disconnect_reason or "初始化超时")
        print(f"[Robot] 初始化未完成（{self.disconnect_reason}）")

    def _wait_robot_ready(self):
        """轮询式就绪检查，返回是否已全部就绪"""
        time.sleep(0.1)

        if self.hand_skill_client is None or self.tf_client is None or self.ref_pub is None:
            self.disconnect_reason = "zv_robot_sdk 或 upper_body_target DDS 客户端尚未初始化"
            self.arm_connected = False
            return False
        if not self.joint_ready:
            self.disconnect_reason = (f"{Config.JOINT_STATE_TOPIC} 未覆盖全部 "
                                      f"{JOINT_COUNT} 个右臂关节")
            self.arm_connected = False
            return False
        pose = self._measure_ee_pose()
        if pose is None:
            self.disconnect_reason = (f"TF {Config.BASE_FRAME} -> {Config.HAND_FRAME} "
                                      f"查询失败")
            self.arm_connected = False
            return False
        # 自检：用当前实测位姿调一次 SDK 逆解，同时验证 SDK IK RPC 在线且误差在闸门内
        ok, _q, reason, _pos_err = self._solve_pose(pose)
        if not ok:
            self.disconnect_reason = f"当前位姿逆解自检未通过（{reason}）"
            self.arm_connected = False
            return False
        self.arm_disconnected = False
        self.disconnect_reason = ""
        self.arm_connected = True
        return True

    def _solve_pose(self, target):
        """单臂逆解 + fail-closed 闸门，返回 (是否可用, 右臂 7 关节解, 说明, 位置误差米)。

        通过 zv_robot_sdk HandSkillClient.Solve 返回右臂 7 关节解，位置/姿态容差由服务端 FK 复检。
        拒绝条件：请求中止/SDK 未就绪/关节反馈未覆盖/RPC 失败/服务判定不可达。"""
        if not self.comm_ok():
            return False, None, "任务已中止或 SDK 通道已关闭", float("inf")
        if self.hand_skill_client is None or self.zv is None:
            return False, None, f"逆解客户端 {Config.IK_SERVICE} 不可用", float("inf")
        if not self.joint_ready:
            return (False, None,
                    f"{Config.JOINT_STATE_TOPIC} 未覆盖全部 {JOINT_COUNT} 个右臂关节",
                    float("inf"))
        return self._solve_pose_sdk(target)

    def _solve_pose_sdk(self, target):
        """zv_robot_sdk HandSkillClient.Solve 单臂逆解：返回右臂 7 关节目标。
        位置/姿态容差由服务端内部 FK 复检（5 mm / 5 mrad），所以这里只看 reachable，
        pos_err 记 0。返回 (是否可用, 右臂 7 关节解, 说明, 位置误差米)。"""
        start = time.monotonic()
        try:
            hp = self.zv.HandPose()
            hp.position = [float(v) for v in target[:3]]
            hp.orientation = [float(v) for v in target[3:7]]
            result = self.hand_skill_client.Solve(
                self.zv.HandSide.Right, hp, Config.IK_FRAME, Config.IK_CALL_TIMEOUT)
        except Exception as exc:
            self._note_op_error("SDK 逆解请求", str(exc))
            return False, None, f"SDK 逆解请求失败：{exc}", float("inf")

        self.last_ik_ms = (time.monotonic() - start) * 1e3
        error_code = getattr(result, "error_code", 0)
        message = getattr(result, "message", "") or ""
        if error_code == 2:
            return False, None, f"逆解请求被拒绝：{message}", float("inf")
        if not getattr(result, "reachable", False):
            return False, None, f"SDK 判定不可达：{message}", float("inf")
        # 服务默认 trajectory_step 会把解拆成多步，只返回第一个点；必须一次返回完整解
        match = re.search(r"step \d+/(\d+)", message)
        if match and int(match.group(1)) > 1:
            return (False, None,
                    f"SDK 逆解返回分步轨迹（{message}），请把服务 "
                    f"ARM_IK_TRAJECTORY_STEP 设为大于最大关节行程（如 10.0）",
                    float("inf"))
        q = self._merge_sdk_solution(
            getattr(result, "joint_names", []),
            getattr(result, "positions", []),
        )
        if q is None:
            return False, None, "SDK 逆解返回的关节序列为空或关节名无法映射", float("inf")
        return True, q, f"SDK 逆解成功（{self.last_ik_ms:.0f} ms）", 0.0

    def _merge_sdk_solution(self, names, positions):
        """按关节名把 SDK 逆解结果重排为固定的右臂 7 关节顺序。
        序列为空、关节名/长度不符或数值无效时返回 None（fail-closed）。"""
        positions = list(positions or ())
        names = list(names or ())
        if not names and len(positions) == JOINT_COUNT:
            names = list(RIGHT_ARM_JOINTS)
        if len(names) != JOINT_COUNT or len(positions) != JOINT_COUNT:
            return None
        q = np.full(JOINT_COUNT, np.nan, dtype=float)
        for name, value in zip(names, positions):
            index = JOINT_INDEX.get(semantic_joint_name(name))
            if index is None or not math.isfinite(value):
                return None
            q[index] = float(value)
        if np.any(np.isnan(q)):
            return None
        return q

    def _plan_pose(self, target, orient_tol=None):
        """位置优先的规划：返回 (是否可用, 右臂 7 关节解, 实际下发位姿, 说明)。

        moveit 服务内部已做 FK 复检（5 mm / 5 mrad），不可达直接返回 reachable=false。
        标称姿态解不出时，按 orient_tol（缺省 Config.ORIENT_TOLERANCE_DEG）绕 torso_link 的
        x/y 轴偏转姿态重试，位置到位就接受并返回偏转后的位姿。
        与睿尔曼版的差别：目标本身就在 torso_link 系下，不需要再标定控制器系与模型系的关系。"""
        values = [float(v) for v in target]
        quat = np.asarray(values[3:], dtype=float)
        norm = float(np.linalg.norm(quat))
        if norm < 1e-9:
            return False, None, None, "目标姿态四元数为零，无法下发"
        nominal = values[:3] + list(quat / norm)
        R_nom = quat_to_matrix(nominal[3:])
        best_err = float("inf")
        last_reason = ""
        for dev, axis, sign in self._orientation_candidates(orient_tol):
            cand = nominal
            if dev > 0.0:
                rot = Rotation.from_rotvec(
                    np.eye(3)[axis] * (np.radians(dev) * sign)).as_matrix()
                cand = nominal[:3] + list(matrix_to_quat(rot @ R_nom))
            ok, q, reason, pos_err = self._solve_pose(cand)
            best_err = min(best_err, pos_err)
            last_reason = reason
            if not ok:
                continue
            if dev == 0.0:
                return True, q, nominal, reason
            return True, q, cand, (f"{reason}；姿态允许偏差：绕 torso_link "
                                   f"{'xy'[axis]} 轴 {sign * dev:+.0f}°")
        if not np.isfinite(best_err):
            return False, None, None, last_reason or "位置不可达"
        return (False, None, None,
                last_reason or f"位置不可达（最近位置误差 {best_err * 1000:.0f} mm）")

    def check_reachable(self, target):
        """可达性判定（位置优先规划）：返回 (是否可达, 说明, 实际下发的目标位姿)"""
        ok, _q, adjusted, reason = self._plan_pose(target)
        return ok, reason, adjusted

    @staticmethod
    def _orientation_candidates(tol_deg=None):
        """姿态偏转候选：先标称姿态(0°)，再按偏转角从小到大绕 torso_link x/y 轴正负偏转。

        tol_deg 缺省用抓取流程的 Config.ORIENT_TOLERANCE_DEG；起手第一段放宽到
        Config.INIT_STAGE1_ORIENT_TOL_DEG，那一段只关心手位到没到，另外两个角随意。"""
        yield 0.0, 0, 1.0
        tol = Config.ORIENT_TOLERANCE_DEG if tol_deg is None else float(tol_deg)
        dev = Config.ORIENT_SEARCH_STEP_DEG
        while dev <= tol + 1e-6:
            for axis in (0, 1):
                for sign in (1.0, -1.0):
                    yield dev, axis, sign
            dev += Config.ORIENT_SEARCH_STEP_DEG

    def lookup_transform(self, target_frame: str, source_frame: str, max_age_ms: int | None = None):
        """通过 zv_robot_sdk HandTransformClient 查询 TF（底层 DDS 订阅 /hand_tf/tf*）。"""
        if self.tf_client is None:
            raise RuntimeError("HandTransformClient 未初始化")
        age_ms = (int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000))
                  if max_age_ms is None else int(max_age_ms))
        pose = self.tf_client.LookupTransform(target_frame, source_frame, age_ms)
        pos = [float(v) for v in pose.position]
        quat = [float(v) for v in pose.orientation]
        if len(pos) != 3 or len(quat) != 4:
            raise RuntimeError(f"TF 返回维度无效: pos={len(pos)}, quat={len(quat)}")
        if not (all(math.isfinite(v) for v in pos) and all(math.isfinite(v) for v in quat)):
            raise RuntimeError("TF 返回非有限数值")
        return pos, quat

    def detect_objects(self, timeout: float | None = None):
        """通过 zv_robot_sdk HandSkillClient.DetectObjects 执行单次物体检测。"""
        if self.hand_skill_client is None:
            raise RuntimeError("HandSkillClient 未初始化")
        req_timeout = Config.DETECT_RPC_TIMEOUT if timeout is None else float(timeout)
        return self.hand_skill_client.DetectObjects(req_timeout)

    def hand_client_ready(self) -> bool:
        """返回灵巧手 SDK Revo2Client 是否已就绪且通道未关闭。"""
        return self.revo2_client is not None and not self._sdk_closed

    def _measure_ee_pose(self):
        """TF 量测 torso_link -> HR 末端位姿，返回 [x,y,z,qx,qy,qz,qw]，失败返回 None。

        成功时刷新 realtime_ee_pose / ee_pose_stamp（后者供运行期断流判定）。"""
        try:
            pos, quat = self.lookup_transform(
                Config.BASE_FRAME, Config.HAND_FRAME,
                max_age_ms=int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000)))
        except Exception as e:
            self._note_op_error(f"TF {Config.BASE_FRAME} -> {Config.HAND_FRAME}", str(e))
            return None
        pose = pos + quat
        self.realtime_ee_pose = pose
        self.ee_pose_stamp = time.monotonic()
        return pose

    def _move_pose(self, target, tag, arm_comp=None):
        """笛卡尔运动（非阻塞）：大范围移动前置段 -> 指尖高度兜底 -> 逆解闸门 ->
        一次性下发右臂目标。
        arm_comp 是当前阶段生效的关节补偿（右臂 7 关节数组）：
        逆解给的是理想运动学解，本体存在稳态跟踪误差，必须把补偿叠加上去，
        否则抓取/下降/抬回会整体偏向「目标-补偿」的位置（动作变形）。
        返回 0 表示已接受（不代表已到位），非 0 表示该指令未下发。"""
        if not self._stage_high_xy_move(target, tag):
            self._print_target_skip(f"{tag}：大范围移动的高处前置段未完成，该指令未下发")
            return 4
        target = self._clamp_fingertip_z([float(v) for v in target], tag)
        ok, q, _adjusted, reason = self._plan_pose(target)
        if not ok:
            self._print_target_skip(f"{tag}：目标不可达（{reason}），该指令未下发")
            return 3
        if arm_comp is not None:
            q = np.asarray(q, dtype=float) + np.asarray(arm_comp, dtype=float)
        return self._set_joint_target(q, tag)

    def _stage_high_xy_move(self, target, tag):
        """大范围移动保护：目标与当前 HR 的 xOy 投影距离超过 MOVE_SAFE_XY_DIST 时，
        先阻塞抬到 MOVE_SAFE_Z（x,y 不动），再阻塞平移到目标 xOy 上方 MOVE_SAFE_Z，
        之后由调用方带着目标姿态落到目标点。前两段姿态按 _move_high_blocking 的
        「指向标对准 right_shoulder_roll_link->航点」构造生成，不是抓取那套 x 朝下姿态。
        返回 True 表示前置段已完成或不需要；False 表示前置段没走完，调用方应放弃本次目标。
        返回时手臂（若触发了分段）停在目标 xOy 上方 MOVE_SAFE_Z。"""
        if self.arm_disconnected:
            return True   # 链路不可用交给后续指令下发统一报错
        pose = self._measure_ee_pose()
        if pose is None:
            print(f"{tag} 读不到当前 HR 位姿，跳过大范围抬升保护")
            return True
        dx = float(target[0]) - float(pose[0])
        dy = float(target[1]) - float(pose[1])
        dist = float(np.hypot(dx, dy))
        if dist <= Config.MOVE_SAFE_XY_DIST:
            return True
        high_z = max(Config.MOVE_SAFE_Z, float(pose[2]))   # 已高于安全高度就不再下压
        print(f"[Move] {tag}：xOy 距离 {dist:.3f}m > {Config.MOVE_SAFE_XY_DIST:.2f}m，"
              f"分三段移动（指向标对准 right_shoulder_roll_link→HR 抬到 z={high_z:.2f} "
              f"→ 目标上方 → 带姿态落点）")
        if abs(float(pose[2]) - high_z) > 0.01:
            if not self._move_high_blocking(pose[0], pose[1], high_z, f"{tag} 抬升"):
                return False
        if not self._move_high_blocking(target[0], target[1], high_z, f"{tag} 高处平移"):
            return False
        return True

    def _wait_arrive_joint(self, q, tag, cand=None):
        """关节侧到位判据：实测进 ±MOVE_ARRIVE_JOINT_TOL 才算到达。
        到不了就返回 False（不执行下一步），并打印实测位姿与指尖高度便于排查。"""
        arrived, dev = self._wait_joint_arrive(q, Config.MOVE_ARRIVE_JOINT_TOL,
                                               Config.MOVE_WAIT_TIMEOUT, cand, key=tag)
        self.report_measured(tag)
        if not arrived:
            print(f"{tag} 未到位：最大关节偏差 {dev:.3f} rad > "
                  f"{Config.MOVE_ARRIVE_JOINT_TOL:.3f}，不执行下一步")
            return False
        print(f"{tag} 完成：最大关节偏差 {dev:.3f} rad")
        return True

    def maybe_pause(self, tag):
        if self.pause:
            input(f"[Stage] {tag} 之前暂停，回车继续（Ctrl+C 转收尾）...")

    def report_measured(self, tag):
        """打印 TF 实测位姿（7 维，可直接回填 Config 航点）与两个指尖高度"""
        pose = self._measure_ee_pose()
        if pose is None:
            print(f"{tag} 读不到 TF 实测位姿")
            return
        zs = self._fingertip_zs(pose)
        tip = (f"  指尖 z 中指 {zs['中指']:.3f} 拇指 {zs['拇指']:.3f}" if zs else "")
        print(f"{tag} 实测位姿 [{', '.join(f'{v:.4f}' for v in pose)}]{tip}")

    def plan_stage(self, target, tag):
        """一段只解一次逆解，把关节解与实际下发位姿缓存起来供收尾回放。

        单臂逆解仍是冗余的（右臂 7 关节解 6 维位姿，非右臂关节被高静息权重钉在 seed），
        seed 取当前实测关节，同一个笛卡尔位姿从不同姿态出发会落到不同解支；收尾若重解，
        关节终点就和起手不一样，而关节指令由 adapter 插值推进、没有笛卡尔插值，终点不同
        轨迹就完全不同。所以这里解一次、存下来，收尾照抄。
        必须紧挨着执行前解：seed 要是本段出发时的实测姿态。不可达返回 None。"""
        step_tag = f"[Stage] {tag}"
        target = [float(v) for v in target]
        print(f"\n{step_tag} 目标位置 {np.round(target[:3], 3).tolist()} "
              f"quat {np.round(target[3:], 3).tolist()}")
        clamped = self._clamp_fingertip_z(target, step_tag)
        ok, q, resolved, reason = self._plan_pose(clamped)
        print(f"{step_tag} 逆解：{'可达' if ok else '不可达'}（{reason}）")
        if not ok:
            return None
        print(f"{step_tag} 实际下发位姿 {np.round(resolved, 4).tolist()}")
        entry = {"q": np.asarray(q, dtype=float), "resolved": resolved,
                 "reason": reason, "nominal": clamped, "cmd": None}
        self.stage_cache[tag] = entry
        return entry

    def _last_cmd(self):
        """最后一次下发的关节目标（含 trim 补偿）；收尾照它回放，
        这样两个方向的参考终点逐关节相同，而不是差一个补偿量"""
        return None if self.q_target is None else self.q_target.copy()

    def _pose_beat(self, entry, beat_tag):
        """位姿段那一拍：只判关节角是否进 ±MOVE_ARRIVE_JOINT_TOL。

        不再看笛卡尔残差、也不再「残差不再改善就提前退出 / 把目标挪到实测位姿」：
        那套判法会把实测偏差 100 mm 级的结果判成到位。到不了就返回 False，
        调用方不得继续下一步。"""
        return self._wait_arrive_joint(entry["q"], beat_tag)

    def _lead_beat_q(self, q, lead_idx):
        """第一拍目标：只动 lead_idx 这些关节，其余钉在当前实测值上，
        adapter 插值就不会带着它们一起走"""
        q_lead = np.asarray(self.realtime_joint, dtype=float).copy()
        q_lead[lead_idx] = np.asarray(q, dtype=float)[lead_idx]
        return q_lead

    def exec_stage(self, q, entry, tag, lead=None):
        """下发给定关节解并等到位。lead=(下标, 标签) 时分两拍：先只动这些关节、等它们进
        关节容差再动其余关节；lead=None 则一步到位。任何一拍到不了都返回 False，
        不执行下一步。dry-run 只打印不下发。"""
        step_tag = f"[Stage] {tag}"
        q = np.asarray(q, dtype=float)
        if self.dry_run:
            if lead is not None:
                self.report_split(q, tag, lead)
            return True
        if lead is not None:
            if not self.joint_ready:
                print(f"{step_tag} 无关节反馈，无法分拍下发")
                return False
            lead_idx, lead_label = lead
            beats = ((self._lead_beat_q(q, lead_idx), lead_label, lead_idx),
                     (q, "其余关节", None))
        else:
            beats = ((q, None, None),)
        t_stage = time.monotonic()
        for q_step, label, idx in beats:
            beat_tag = f"{step_tag} {label}" if label else step_tag
            t_beat = time.monotonic()
            if self._set_joint_target(q_step, beat_tag) != 0:
                print(f"{beat_tag} 下发失败，停止后续分拍")
                return False
            if idx is not None:
                # 先导拍同样只认关节容差（trim 也作用于这几个关节），到不了就停，
                # 不带着没到位的先导关节去发下一拍
                if not self._wait_arrive_joint(q_step, beat_tag, cand=idx):
                    return False
            elif not self._pose_beat(entry, beat_tag):
                return False
            print(f"{beat_tag} 本拍用时 {time.monotonic() - t_beat:.2f}s")
        print(f"{step_tag} 全段用时 {time.monotonic() - t_stage:.2f}s")
        entry["cmd"] = self._last_cmd()
        self.report_measured(step_tag)
        return True

    def report_split(self, q, tag, lead):
        """dry-run：打印分拍顺序与每拍要动多少个关节（相对上一拍结束时的状态算增量，
        否则第 2 拍会把第 1 拍已经动过的关节再数一遍），以及先导关节的角度增量。不下发。"""
        lead_idx, lead_label = lead
        q_lead = self._lead_beat_q(q, lead_idx)
        cur = np.asarray(self.realtime_joint, dtype=float)
        prev = cur
        for i, (label, q_step) in enumerate(((lead_label, q_lead), ("其余关节", q)), 1):
            q_step = np.asarray(q_step, dtype=float)
            d = np.abs(q_step - prev)
            print(f"[Stage] {tag} 第{i}拍 {label}：动 {int(np.count_nonzero(d > 1e-6))} "
                  f"个关节，最大增量 {float(d.max()):.3f} rad")
            prev = q_step
        for j in lead_idx:
            print(f"[Stage] {tag}   {RIGHT_ARM_JOINTS[j]}: "
                  f"{cur[j]:.3f} -> {q[j]:.3f} rad")

    def go_home(self):
        if self.dry_run:
            dev = float(np.max(np.abs(np.asarray(self.realtime_joint) - HOME_JOINT)))
            print(f"[Home] dry-run：HOME 与当前实测关节最大偏差 {dev:.3f} rad（不下发）")
            return True
        if not self._movej_j_blocking(HOME_JOINT, "[Home] 回 HOME"):
            return False
        self.report_measured("[Home] 回 HOME")
        if self.open_hand_at_home:
            self._publish_hand_positions([0] * Config.HAND_DOF_COUNT, tag="[Home] 灵巧手全0")
        return True

    def _movej_j_blocking(self, q, tag):
        """阻塞下发关节空间目标并等 /joint_states 收敛（退出收尾回 HOME 用）。

        HOME 是关节位而不是笛卡尔目标，不走逆解闸门：一次性下发后 adapter 从当前位置
        插值过去，因此只应该在收臂走完、手已经回到身侧之后调用它。"""
        q = np.asarray(q, dtype=float)
        if self._move_joint(q, tag) != 0:
            print(f"{tag} 下发失败")
            return False
        arrived, dev = self._wait_joint_arrive(q, Config.MOVE_ARRIVE_JOINT_TOL,
                                               Config.MOVE_WAIT_TIMEOUT, key=tag)
        if not arrived:
            print(f"{tag} 警告：关节未到位（最大偏差 {dev:.3f} rad > "
                  f"{Config.MOVE_ARRIVE_JOINT_TOL:.3f}）")
            return False
        print(f"{tag} 完成：最大关节偏差 {dev:.3f} rad")
        return True

    def _report_joint(self, dev, tol, meas, q_target, cand, comp):
        """打印实测/目标/累计补偿三列：能看出差的是稳态误差还是根本没跟上来"""
        diff = np.abs(meas - q_target)[cand]
        order = cand[np.argsort(diff)[::-1][:3]]
        detail = ", ".join(
            f"{RIGHT_ARM_JOINTS[i]} 实测{meas[i]:+.3f} 目标{q_target[i]:+.3f}"
            f" 补偿{comp[i]:+.3f}" for i in order)
        print(f"[Joint] 未到位：最大残差 {dev:.3f} rad（容差 {tol:.3f}）；{detail}")

    def _wait_joint_window(self, q_ref, tol, timeout, cand=None):
        """在一拍下发后的固定窗口里等实测关节进 tol。窗口 = adapter 插值
        UPPER_INTERP_SEC + SETTLE_SEC，不再判断残差是否还在改善：窗口一满仍超差就
        返回 False 交给调用方 trim，进容差才返回 True（唯一的到位判据）。
        窗口一律从调用时刻算，不能用 last_arm_publish：目标与上一条相同时
        _publish_ref 会去重、不刷新时间戳（收尾回放的就是起手最后那条已下发目标），
        拿它算窗口会得到一个已经过期的时间点，导致一次判断都不做就判失败。
        残差一律相对 q_ref（原始想要的关节位置，不是已补偿后的指令）计算，否则补偿
        加多少残差都不变，迭代永远不会收敛。
        返回 (已进容差, 最后残差, 最后实测关节)"""
        q_ref = np.asarray(q_ref, dtype=float)
        cand = np.arange(JOINT_COUNT) if cand is None else np.asarray(cand, dtype=int)
        window = min(timeout, Config.UPPER_INTERP_SEC + Config.SETTLE_SEC)
        deadline = time.monotonic() + window
        next_log = 0.0
        meas = None
        dev = float("nan")
        while time.monotonic() < deadline and not self.abort_requests:
            if self.joint_ready:
                meas = np.asarray(self.realtime_joint, dtype=float)
                dev = float(np.max(np.abs(meas[cand] - q_ref[cand])))
                if dev <= tol:
                    return True, dev, meas
                now = time.monotonic()
                if now >= next_log:
                    next_log = now + 0.5
                    print(f"[Joint] 等待中 最大偏差 {dev:.3f} rad（容差 {tol:.3f}）"
                          f"  剩余 {deadline - now:.1f}s")
            time.sleep(0.02)
        return False, dev, meas

    def _remember_approach_ff(self):
        """APPROACH 到位后缓存本轮逆解目标和累计补偿。
        没触发 trim 就到位时，用到位瞬间的关节残差×INIT_GAIN 继续学习，保证常见情况下
        前馈也能积累起来；残差已在容差内则不改动。"""
        if not Config.TRIM_FF_ENABLED or self.catch_target_joint is None:
            return
        if self.approach_comp is None:
            return
        comp = self.approach_comp.copy()
        if self.joint_ready:
            err = self.catch_target_joint - np.asarray(self.realtime_joint, dtype=float)
            if float(np.max(np.abs(err))) > Config.MOVE_ARRIVE_JOINT_TOL:
                comp = np.clip(
                    comp + Config.APPROACH_FF_INIT_GAIN * err,
                    -Config.TRIM_MAX, Config.TRIM_MAX)
        self._ff_record_point(self.catch_target_joint, comp, tag="approach")

    def _approach_trim_tick(self, dis_err):
        """APPROACH 期间的残差补偿：adapter 插值 + 静置后仍未到 xOy 阈值，就按关节
        残差推一次参考。最多 TRIM_ITERS 次；到位判据为 xOy + 关节残差，不放宽。
        返回 True 表示补偿停滞（疑似接触/饱和），调用方应提前结束接近，不再加力。"""
        if (not Config.TRIM_ENABLED or not self.joint_ready
                or self.catch_target_joint is None or self.approach_comp is None):
            return False
        if self.approach_trim_count >= Config.TRIM_ITERS:
            return False
        now = time.monotonic()
        if now < self.approach_next_trim_time:
            return False
        err = self.catch_target_joint - np.asarray(self.realtime_joint, dtype=float)
        max_err = float(np.max(np.abs(err)))
        if max_err <= Config.APPROACH_TRIM_JOINT_TOL:
            # 关节已足够准，xOy 还超差多半是姿态/标定误差，再推关节也没有意义
            self.approach_next_trim_time = now + Config.APPROACH_TRIM_INTERVAL
            return False
        comp = self.approach_comp.copy()
        old = comp.copy()
        comp = np.clip(old + Config.TRIM_GAIN * err,
                       -Config.TRIM_MAX, Config.TRIM_MAX)
        delta = comp - old
        delta_max = float(np.max(np.abs(delta)))
        if delta_max < 1e-3:
            self.approach_next_trim_time = now + Config.APPROACH_TRIM_INTERVAL
            return False
        if self.approach_stall_guard.stalled(max_err):
            self.approach_trim_count = Config.TRIM_ITERS  # 封住后续补偿
            print(f"[Trim] approach 连续{Config.TRIM_STALL_COUNT}轮补偿推不动残差"
                  f"（当前 {max_err:.3f} rad），疑似接触/饱和，停止加力")
            return True
        if self._set_joint_target(self.catch_target_joint + comp,
                                  "approach trim") != 0:
            print("[Trim] approach 补偿指令下发失败")
            self.approach_next_trim_time = now + Config.APPROACH_TRIM_INTERVAL
            return False
        self.approach_comp = comp
        self.approach_trim_count += 1
        self.approach_next_trim_time = now + Config.APPROACH_TRIM_INTERVAL
        self.approach_stall_guard.pushed(max_err, delta_max)
        self._ff_record_point(self.catch_target_joint, comp, tag="approach trim")  # 未到位也记录
        j = int(np.argmax(np.abs(err)))
        clamped = bool(np.max(np.abs(
            (old + Config.TRIM_GAIN * err) - comp)) > 1e-6)
        print(f"[Trim] approach 第{self.approach_trim_count}次：xOy 偏差 {dis_err:.3f}m，"
              f"关节最大残差 {max_err:.3f} rad（{RIGHT_ARM_JOINTS[j]}，"
              f"累计补偿 {float(comp[j]):+.3f} rad），本轮再推 "
              f"{delta_max:.3f} rad"
              f"{'，已触及 TRIM_MAX' if clamped else ''}，已记录前馈")
        return False

    def _wait_joint_arrive(self, q_target, tol, timeout, cand=None, key=None):
        """判到位只有一条：实测关节进 q_target 的 ±tol。每轮先在一个固定窗口里等
        （_wait_joint_window，不判残差改善）；窗口满仍超差就把误差按 TRIM_GAIN 加到
        参考上重新下发，最多 TRIM_ITERS 次。补偿是「让实测落到目标关节角上」而不是
        「放宽判据」，所以容差不用动。
        key 是该阶段标签：开局先经 _ff_initial_comp 钩子取前馈补偿预加到第一条指令上，
        让残差在运动开始前就被消掉一部分；收敛后再经 _ff_wait_converged 记录本次 comp。
        cand 缺省判全部 7 个右臂关节；分拍的先导拍传 7 维内的局部下标。
        返回 (到位, 最后残差)。"""
        q_target = np.asarray(q_target, dtype=float)
        cand = np.arange(JOINT_COUNT) if cand is None else np.asarray(cand, dtype=int)
        comp = np.zeros(q_target.size)
        if key is not None and Config.TRIM_FF_ENABLED:
            comp = self._ff_initial_comp(q_target, cand, key)
        cmd = q_target + comp
        attempt = 0
        guard = TrimStallGuard()
        if np.any(comp != 0.0):
            # 开局就带前馈下发，替代调用方刚发出的无补偿目标
            if self._set_joint_target(cmd, f"{key or '关节'} 前馈") != 0:
                print("[Trim] 前馈目标下发失败")
                return False, float("nan")
        while True:
            attempt += 1
            ok, dev, meas = self._wait_joint_window(q_target, tol, timeout, cand)
            if ok:
                self._ff_wait_converged(q_target, comp, cand, key)
                if attempt > 1:
                    print(f"[Trim] 第{attempt - 1}次补偿后到位：残差 {dev:.3f} rad")
                return True, dev
            if meas is None:
                print("[Joint] 等待期间没有关节反馈，给不出残差")
                return False, dev
            if not Config.TRIM_ENABLED or attempt > Config.TRIM_ITERS:
                self._report_joint(dev, tol, meas, q_target, cand, comp)
                return False, dev
            err = q_target[cand] - meas[cand]
            new_comp = np.clip(comp[cand] + Config.TRIM_GAIN * err,
                               -Config.TRIM_MAX, Config.TRIM_MAX)
            delta = new_comp - comp[cand]
            comp[cand] = new_comp
            cmd = q_target + comp
            worst = int(np.argmax(np.abs(new_comp)))
            delta_max = float(np.max(np.abs(delta)))
            if delta_max < 1e-3:
                self._report_joint(dev, tol, meas, q_target, cand, comp)
                print("[Trim] 补偿已到限幅，不再迭代")
                return False, dev
            if guard.stalled(dev):
                self._report_joint(dev, tol, meas, q_target, cand, comp)
                print(f"[Trim] 连续{Config.TRIM_STALL_COUNT}轮补偿推不动残差"
                      f"（{dev:.3f} rad），疑似接触/饱和，停止加力")
                return False, dev
            print(f"[Trim] 第{attempt}次：残差 {dev:.3f} rad，本轮再推 "
                  f"{delta_max:.3f} rad；最大累计 "
                  f"{RIGHT_ARM_JOINTS[cand[worst]]} {float(new_comp[worst]):+.3f} rad")
            if self._set_joint_target(cmd, "[Trim] 补偿后") != 0:
                print("[Trim] 补偿目标下发失败")
                return False, dev
            guard.pushed(dev, delta_max)

    def _is_holding_grasp(self):
        """闭合指令成功下发后，保护可能握持的物品，直到成功下发张手。"""
        return self.catch_grasp_done

    def init_sdk(self):
        """初始化纯 zv_robot_sdk（DDS + RPC）通信接口（0 ROS 2 依赖）：
          * 物品检测与右臂逆解：HandSkillClient
          * TF 树（rt/hand_tf/tf, rt/hand_tf/tf_static）：HandTransformClient
          * 关节反馈（rt/robot/driver/joint_states）：ChannelSubscriber_JointStates_
          * 灵巧手指令与回读：Revo2Client.SetPositions + ChannelSubscriber_ToolStates_
          * 上肢目标（rt/robot/t4_balance/upper_body_target）：原生 ChannelPublisher_Float64MultiArray_
        """
        print("初始化 zv_robot_sdk 纯 DDS 通信...")
        self.zv = load_sdk(self._sdk_dir)
        domain_id, dds_uri, net_if = init_channel_factory(
            self.zv,
            domain_id=self._domain_id,
            dds_uri=self._dds_uri,
            network_interface=self._network_interface,
        )
        self.hand_skill_client = self.zv.HandSkillClient()
        self.hand_skill_client.SetTimeout(
            max(Config.IK_CALL_TIMEOUT, Config.DETECT_RPC_TIMEOUT) + 4.0)
        self.tf_client = self.zv.HandTransformClient()

        self.joint_sub = self.zv.ChannelSubscriber_JointStates_(Config.SDK_JOINT_STATE_TOPIC)
        self.joint_sub.InitChannel(
            self._on_joint_states, Config.SDK_DDS_QUEUE_LEN, Config.SDK_DDS_RELIABLE)

        self.revo2_client = self.zv.Revo2Client()
        self.tool_sub = self.zv.ChannelSubscriber_ToolStates_(Config.SDK_TOOL_STATE_TOPIC)
        self.tool_sub.InitChannel(
            self._on_tool_states, Config.SDK_DDS_QUEUE_LEN, Config.SDK_DDS_RELIABLE)

        self.create_upper_body_pub(self.zv, Config.SDK_UPPER_BODY_TOPIC)

        # x 朝下的抓取姿态下，yaw=0 时两根参考轴在 torso_link xOy 的方位（度）：基准 yaw 用
        # 指向轴换算、话题姿态的闭合轴用闭合轴换算，两者才能落到同一个 yaw 量上比较
        self.pointing_yaw_offset = self._axis_yaw_offset(Config.HAND_POINTING_AXIS)
        self.closing_yaw_offset = self._axis_yaw_offset(Config.HAND_CLOSING_AXIS)
        print(f"[Grasp] 抓取姿态约定：HR x 朝 torso_link 正下方；yaw=0 时 指向轴"
              f"{Config.HAND_POINTING_AXIS} 方位 {self.pointing_yaw_offset:.0f}°，闭合轴"
              f"{Config.HAND_CLOSING_AXIS} 方位 {self.closing_yaw_offset:.0f}°"
              f"（按实测手几何两者同为 -y，四指侧转向 right_shoulder_roll_link->物品连线）")
        print(f"通信初始化完成（纯 DDS domain={domain_id}, uri={dds_uri or '<auto>'}, iface={net_if or '<auto>'}）："
              f"订阅={Config.SDK_JOINT_STATE_TOPIC}, {Config.SDK_TOOL_STATE_TOPIC}；"
              f"灵巧手={Config.HAND_CMD_DESC}；发布={Config.SDK_UPPER_BODY_TOPIC}"
              f"（backend={getattr(self.ref_pub, 'backend', 'sdk_python')}）；"
              f"RPC=DetectObjects/Solve；TF=HandTransformClient")

    def _publish_hand_positions(self, positions, tag="", force=False):
        """下发右手 6 通道位置目标（0=全开，1000=全闭）。

        只填 tar_pos，tar_duration 留空由驱动按默认值处理。
        只在期望 tar_pos 变化时下发一次，不做周期重发；force=True 时无视去重强制下发
        （抓空探测会重发一次闭合指令）。
        这组值在发布前就记为「当前期望状态」（发布失败也记录）。
        返回 0=已发布，非 0=未发布。"""
        try:
            values = [int(np.clip(round(float(v)), 0, Config.HAND_POS_CLOSED))
                      for v in positions]
        except (TypeError, ValueError) as e:
            self._note_hand_error(f"张开目标 {positions}", str(e))
            return 1
        if len(values) != Config.HAND_DOF_COUNT:
            self._note_hand_error(f"张开目标 {values}",
                                  f"通道数 {len(values)} 应为 {Config.HAND_DOF_COUNT}")
            return 1
        if not force and self.hand_cmd == tuple(values):
            return 0  # 期望状态没变，不重复下发
        # 记录期望状态（失败也记录：下次目标不同才会再发）
        self.hand_cmd = tuple(values)
        self.hand_cmd_tag = tag
        self.last_hand_cmd_time = time.monotonic()
        return self._publish_hand_msg(values, tag)

    def _publish_hand_msg(self, values, tag):
        """通过 Revo2Client.SetPositions 下发右手 6 通道目标，不写回期望状态。返回 0=已发布，非 0=未发布。"""
        if self.revo2_client is None or self.zv is None or self._sdk_closed:
            return 2
        positions = [int(v) for v in values]
        deadline = time.monotonic() + max(0.0, float(Config.HAND_DISCOVERY_RETRY_SEC))
        while True:
            try:
                ok = self.revo2_client.SetPositions(self.zv.HandSide.Right, positions)
            except RuntimeError as e:
                if (str(e).startswith("no matched subscriber:")
                        and not self.abort_requests
                        and not self._sdk_closed
                        and time.monotonic() < deadline):
                    time.sleep(0.05)
                    continue
                self._note_hand_error(tag or "手指位置指令", str(e))
                return 3
            except Exception as e:
                self._note_hand_error(tag or "手指位置指令", str(e))
                return 3
            # Revo2Client.SetPositions 返回 bool 表示本次是否实际发包（与上次目标相同时
            # 内部去重返回 False，不代表失败；真正出错会抛异常）。
            return 0

    def _note_hand_error(self, context, message):
        """灵巧手指令失败：只限频提示。它不是全身反馈故障，不判定链路断开"""
        now = time.monotonic()
        if now - self.last_hand_warn_time >= 2.0:
            self.last_hand_warn_time = now
            print(f"[Hand] {context} 失败：{message}，灵巧手可能无响应")

    def _on_joint_states(self, msg):
        """右臂关节反馈（SDK DDS JointStates_ 回调）：按 URDF 名映射到固定的 7 关节顺序后整体替换缓存。
        回调在 CycloneDDS 接收线程执行，只写单句赋值（不加锁、不调用任何阻塞/运动接口），
        读到的要么是旧数组要么是新数组。"""
        if self._sdk_closed:
            return
        latest = self._joint_cache
        for js in msg.states_:
            semantic = semantic_joint_name(js.joint_name_)
            pos = float(js.position_)
            if semantic in JOINT_INDEX and math.isfinite(pos):
                latest[semantic] = pos
        q = np.array([latest.get(name) for name in RIGHT_ARM_JOINTS], dtype=float)
        if np.any(np.isnan(q)):
            self.joint_ready = False
            return
        self.realtime_joint = q
        now = time.monotonic()
        if self._joint_prev is not None:
            dt = now - self._joint_prev_stamp
            if dt > 1e-4:
                self.joint_speed = float(np.max(np.abs(q - self._joint_prev)) / dt)
        self._joint_prev = q
        self._joint_prev_stamp = now
        self.joint_stamp = now
        self.joint_ready = True
        if self.joint_missing_reported:
            return
        covered = len(latest)
        if covered < JOINT_COUNT:
            self.joint_missing_reported = True
            print(f"[State] {Config.JOINT_STATE_TOPIC} 只覆盖 {covered} 个右臂 URDF 关节名，"
                  f"无法拼出 {JOINT_COUNT} 个右臂关节（检查 {Config.SDK_JOINT_STATE_TOPIC} 关节名）")

    def _on_tool_states(self, msg):
        """灵巧手回读（SDK DDS ToolStates_ 回调）：取匹配右手的路数，缓存 actpos_（0~1000）。
        同样只做单句赋值，不加锁。"""
        if self._sdk_closed:
            return
        for state in msg.states_:
            if state.name_ not in Config.HAND_STATE_NAMES:
                continue
            if len(state.actpos_) == Config.HAND_DOF_COUNT:
                self.realtime_hand_angle = [int(v) for v in state.actpos_]
                self.hand_state_valid = True
                self.hand_state_stamp = time.monotonic()
            if state.enable_state_ == 0:
                self._note_hand_error(
                    f"{state.name_} 手状态", f"未使能（{state.description_}）")
            elif state.description_ and self.last_hand_state_desc != state.description_:
                self.last_hand_state_desc = state.description_
                print(f"[Hand] {state.name_} 状态：{state.description_}")

    def get_arm_state(self):
        """状态线程调用：TF 量测一次末端位姿（torso_link -> HR），刷新 realtime_ee_pose。
        单次量测失败不判定故障，避免 TF 抖动打断正在执行的抓取。"""
        self._measure_ee_pose()

    def reset_hand(self, name: str = ""):
        """灵巧手复位：张开到该物品的默认张开角（按物品名匹配专属张开角，未定义用默认）。
        张手指令成功下发后才清除可能握持的标志。"""
        angles = Config.DEFAULT_HAND_ANGLE.get(name, Config.DEFAULT_CATCH_HAND_ANGLE)
        code = self._publish_hand_positions(angles, tag=f"张手({name or '默认'})")
        if code == 0:
            self.catch_grasp_done = False
        return code

    def _empty_by_angles(self, angles):
        """抓空条件（actpos 0~1000，数值越大越闭合）：拇指 / 食指 / 中指都达到本轮闭合
        指令 tar_pos - GRASP_EMPTY_MARGIN，即三指无阻挡闭到指令位 => 指间没有物品。
        angles 无效（None 或长度不足）或本轮没有闭合指令时返回 None。"""
        if angles is None or len(angles) != Config.HAND_DOF_COUNT:
            return None
        if self.catch_hand_action is None:
            return None
        tar = self.catch_hand_action
        return bool(all(angles[ch] >= tar[ch] - Config.GRASP_EMPTY_MARGIN
                        for ch in (Config.HAND_CH_THUMB, Config.HAND_CH_INDEX,
                                   Config.HAND_CH_MIDDLE)))

    def _fingertip_zs(self, pose):
        """由末端（HR 掌心中心）位姿解算两个指尖的高度，返回 {"中指": z, "拇指": z}
        （torso_link 系，米）。返回 None 表示无法解算（位姿异常）。"""
        try:
            R = quat_to_matrix(pose[3:])
        except Exception:
            return None
        zs = {}
        for name, p_hr in (("中指", Config.MIDDLE_TIP_HR), ("拇指", Config.THUMB_TIP_HR)):
            z = float(pose[2]) + float(R[2] @ np.asarray(p_hr, dtype=float))
            if not np.isfinite(z):
                return None
            zs[name] = z
        return zs

    def _clamp_fingertip_z(self, pose, tag):
        """指令可能让任一指尖低于 SAFE_Z_THRESHOLD 时，抬高 z 使最低指尖恰好等于阈值后返回。
        解算不出高度时原样返回（由调用方的 fail-closed 可达性检查兜底）"""
        zs = self._fingertip_zs(pose)
        if not zs:
            return pose
        low_name = min(zs, key=zs.get)
        low = zs[low_name]
        if low >= Config.SAFE_Z_THRESHOLD:
            return pose
        lifted = list(pose)
        lifted[2] = float(pose[2]) + (Config.SAFE_Z_THRESHOLD - low)
        print(f"{tag}：{low_name}指尖高度 {low:.3f}"
              f"（中指 {zs['中指']:.3f} / 拇指 {zs['拇指']:.3f}）低于安全阈值 "
              f"{Config.SAFE_Z_THRESHOLD:.3f}，指令 z 由 {pose[2]:.3f} 强制抬到 {lifted[2]:.3f}")
        return lifted

    def _current_ee_z(self):
        """读取当前末端 HR 的 z（torso_link 系，米）；读取失败返回 None"""
        pose = self._measure_ee_pose()
        return None if pose is None else float(pose[2])

    def _pullback_to_reachable(self, target_xyz):
        """沿「YAW_REF_FRAME(right_shoulder_roll_link) -> 目标点」连线，由远及近找第一个可达的抬手位姿。

        回退线的几何：起点是 right_shoulder_roll_link 在 torso_link xOy 的投影，z 固定在 max(目标 z,
        INIT_STAGE1_Z_MIN)（回退不会把点拉到下限以下），步长 INIT_STAGE1_PULLBACK_STEP。
        姿态整条线恒定为 STAGE1_QUAT（先绕 torso_link z 转 -45°、再绕 torso_link y 转 90°，
        两次都绕固定轴），所以回退只改位置、不改朝向，也不随连线方位变化。
        位置优先，姿态另可在 INIT_STAGE1_ORIENT_TOL_DEG 内放宽。
        返回 (位姿, 说明)，全段都不可达时 (None, 原因)。只调逆解，不下发任何运动。"""
        ref_xy = self._yaw_reference_xy()
        if ref_xy is None:
            return None, (f"读不到 {Config.BASE_FRAME} -> {Config.YAW_REF_FRAME}，"
                          f"没有连线起点可回退")
        dx = float(target_xyz[0]) - ref_xy[0]
        dy = float(target_xyz[1]) - ref_xy[1]
        z = max(float(target_xyz[2]), Config.INIT_STAGE1_Z_MIN)
        dist = float(np.hypot(dx, dy))
        step = Config.INIT_STAGE1_PULLBACK_STEP
        pulls = range(0, int(dist / step) + 2) if dist > 1e-6 else (0,)
        last_reason = ""
        for k in pulls:
            t = max(1.0 - k * step / dist, 0.0) if dist > 1e-6 else 1.0
            pose = [ref_xy[0] + dx * t, ref_xy[1] + dy * t, z] + STAGE1_QUAT
            ok, _q, resolved, reason = self._plan_pose(
                pose, orient_tol=Config.INIT_STAGE1_ORIENT_TOL_DEG)
            if ok:
                pulled = (1.0 - t) * dist
                note = ("就地可达" if pulled < 1e-6 else
                        f"目标点不可达，沿连线朝肩膀回退 {pulled * 100:.0f} cm")
                return resolved, (f"{note}；姿态 Rz({Config.INIT_STAGE1_ZY_DEG[0]:.0f}°)→"
                                  f"Ry({Config.INIT_STAGE1_ZY_DEG[1]:.0f}°)（torso_link 固定轴），"
                                  f"z={z:.3f}")
            last_reason = reason
        return None, (f"连线上 {len(pulls)} 个候选全部不可达"
                      f"（最近一次：{last_reason}）")

    def resolve_stage1(self, tag):
        """算抬手点（只调逆解，不下发运动）；算不出返回 None。
        缺省用历史 Z01 记录的全位姿（WP1，sp1 正解），只做就地可达性校验；仅当 --stage1 显式给了
        位置目标（stage1_measured_pose 被清掉）才走沿 right_shoulder_roll_link 连线回退的旧路径。"""
        if self.stage1_measured_pose is not None:
            pose = [float(v) for v in self.stage1_measured_pose]
            ok, _q, resolved, reason = self._plan_pose(pose)
            if not ok:
                print(f"[{tag}] 实测抬手点不可达（{reason}）")
                return None
            print(f"[{tag}] 抬手点 {np.round(resolved[:3], 3).tolist()}"
                  f"（实测位姿 sp1 正解，{reason}）")
            self.stage1_pose = resolved
            return resolved
        pose, note = self._pullback_to_reachable(self.stage1_xyz)
        if pose is None:
            print(f"[{tag}] 第一段无可达点（{note}）")
            return None
        print(f"[{tag}] 抬手点 {np.round(pose[:3], 3).tolist()}（{note}）")
        self.stage1_pose = pose
        return pose

    def _joint_waypoints(self):
        """起手/收手用的关节航点。--stage1 显式给位置目标（stage1_measured_pose 为 None）
        时返回空，退回笛卡尔位姿航点"""
        if not Config.INIT_JOINT_WAYPOINTS or self.stage1_measured_pose is None:
            return []
        return list(Config.INIT_JOINT_WAYPOINTS)

    def plan_joint_stage(self, q7, tag):
        """关节航点：不求逆解，直接使用右臂 7 关节角，并缓存供收尾反序回放。"""
        q = np.asarray(q7, dtype=float).copy()
        entry = {"q": q, "cmd": None}
        self.stage_cache[tag] = entry
        print(f"\n[Stage] {tag} 关节目标（不求逆解） "
              + " ".join(f"{v:+.3f}" for v in q))
        return entry

    def raise_sequence(self):
        """起手（只下发右臂 7 关节，其余关节由 t4_balance 维稳策略管理）：
          缺省走关节航点 Config.INIT_JOINT_WAYPOINTS：直接下发右臂 7 关节角、不求逆解，
          按 Config.INIT_JOINT_WAYPOINTS 的顺序（当前 WP1 -> WP2 -> WP3 -> WP4）逐段执行、
          每段一步到位，等到关节进容差再发下一段；
          起手前若实测 HR 的 z 已高于 Config.HR_Z_SKIP_THRESHOLD（手已经抬高），
          跳过前面所有中间航点，直接把最后一段当唯一目标下发；
          仅 --stage1 显式给位置目标时退回笛卡尔位姿航点：
          ① 抬手点（分两拍：先 right_shoulder_roll/right_shoulder_yaw 到位，再动其余关节）
          ② 中间航点 Config.INIT_STAGE2_POSE
          ③ 终点 Config.INIT_STAGE3_POSE（=WP2）。
        每段都缓存，收尾照缓存反向回放。上肢指令是连续跟踪、只有最后一个目标生效，
        所以每段都必须等到位再发下一段。读不到末端位姿或某段未到位时停住，不再发后续段。"""
        pose = self._measure_ee_pose()
        if pose is None:
            print("[Raise] 读不到 torso_link -> HR，不起手")
            return False
        joint_wps = self._joint_waypoints()
        if joint_wps and pose[2] > Config.HR_Z_SKIP_THRESHOLD:
            tag = f"第{len(joint_wps)}段"
            print(f"[Raise] HR z = {pose[2]:+.3f} > {Config.HR_Z_SKIP_THRESHOLD:+.2f}"
                  f"（手已在目标高度），跳过前 {len(joint_wps) - 1} 段，直接到 {tag}")
            self.maybe_pause(tag)
            entry = self.plan_joint_stage(joint_wps[-1], tag)
            if not self.exec_stage(entry["q"], entry, tag):
                print(f"[Raise] {tag} 未完成，起手失败")
                return False
            return True
        if joint_wps:
            for i, q7 in enumerate(joint_wps, 1):
                tag = f"第{i}段"
                self.maybe_pause(tag)
                entry = self.plan_joint_stage(q7, tag)
                if not self.exec_stage(entry["q"], entry, tag):
                    print(f"[Raise] {tag} 未完成，停止后续起手")
                    return False
            return True
        stage1 = self.resolve_stage1("Raise")
        if stage1 is None:
            return False
        for target, tag, lead in ((stage1, "第一段 抬手点", RAISE_LEAD),
                                  (Config.INIT_STAGE2_POSE, "第二段 中间航点", None),
                                  (Config.INIT_STAGE3_POSE, "第三段", None)):
            self.maybe_pause(tag)
            entry = self.plan_stage(target, tag)
            if entry is None:
                print(f"[Raise] {tag} 不可达，停止后续起手")
                return False
            if not self.exec_stage(entry["q"], entry, tag, lead=lead):
                print(f"[Raise] {tag} 未完成，停止后续起手")
                return False
        return True

    def retract_sequence(self):
        """收尾：反序回放起手缓存的同一组关节解，最后关节空间回 HOME。
        不重解逆解——冗余逆解从不同 seed 会落到不同解支，重解出来的终点和起手不一样，
        而关节指令没有笛卡尔插值，终点不同轨迹就完全不同。
        关节航点模式：按起手顺序反序回放（当前 WP4 -> WP3 -> WP2 -> WP1）-> HOME，每段一步到位；
        收尾前若实测 HR 的 z 已低于 Config.HR_Z_SKIP_THRESHOLD（手已放低），跳过整个
        反序回放，直接关节空间回 HOME；
        笛卡尔模式：③ -> ② -> ①抬手点（先只动 right_shoulder_yaw 再动其余关节）-> HOME。
        没下发过任何运动、或反馈异常时不收臂。"""
        if not self.moved:
            print("[Retract] 本次没有下发过任何运动，不做收臂")
            return True
        if self.arm_disconnected:
            print(f"[Retract] 反馈异常（{self.disconnect_reason}），跳过收尾")
            return False
        pose = self._measure_ee_pose()
        if pose is not None and pose[2] < Config.HR_Z_SKIP_THRESHOLD:
            print(f"[Retract] HR z = {pose[2]:+.3f} < {Config.HR_Z_SKIP_THRESHOLD:+.2f}"
                  f"（手已在低位），跳过反序回放，直接回 HOME")
            if self.no_home:
                print("[Retract] --no-home：不回 HOME")
                return True
            return self.go_home()
        joint_wps = self._joint_waypoints()
        if joint_wps:
            plan = [(f"第{i}段", q7) for i, q7 in reversed(list(enumerate(joint_wps, 1)))]
        else:
            plan = [("第三段", Config.INIT_STAGE3_POSE),
                    ("第二段 中间航点", Config.INIT_STAGE2_POSE),
                    ("第一段 抬手点", None)]
        for tag, fallback in plan:
            lead = None if joint_wps else (RETRACT_LEAD if tag == "第一段 抬手点" else None)
            entry = self.stage_cache.get(tag)
            if entry is None:
                # 起手没走到这一段（中途失败/异常退出）：没有缓存可回放，只能按常量补一段
                if fallback is None:
                    target = self.stage1_pose or self.resolve_stage1("Retract")
                    if target is None:
                        return False
                    print(f"[Retract] {tag} 无起手缓存，就地解一次逆解（不保证与起手镜像）")
                    entry = self.plan_stage(target, tag)
                elif joint_wps:
                    print(f"[Retract] {tag} 无起手缓存，按关节航点常量补一段")
                    entry = self.plan_joint_stage(fallback, tag)
                else:
                    print(f"[Retract] {tag} 无起手缓存，按位姿航点常量补一段")
                    entry = self.plan_stage(fallback, tag)
                if entry is None:
                    print(f"[Retract] {tag} 不可达，停止后续收尾")
                    return False
            q = entry["q"] if entry["cmd"] is None else entry["cmd"]
            self.maybe_pause(tag)
            d = np.abs(q - np.asarray(self.realtime_joint, dtype=float))
            print(f"\n[Stage] {tag} 回放起手关节解：动 {int(np.count_nonzero(d > 1e-6))} "
                  f"个关节，最大增量 {float(d.max()):.3f} rad"
                  + ("（含起手 trim 补偿）" if entry["cmd"] is not None else ""))
            if not self.exec_stage(q, entry, tag, lead=lead):
                print(f"[Retract] {tag} 未完成，停止后续收尾")
                return False
        if self.no_home:
            print("[Retract] --no-home：收尾走完，不回 HOME")
            return True
        return self.go_home()

    @staticmethod
    def _axis_yaw_offset(axis):
        """yaw=0 的目标姿态下，HR 的带符号轴 axis 在 torso_link xOy 平面内的方位（度）。

        抓取姿态被约定成 R = Rz(yaw)·Ry(90°)，于是水平轴在 yaw 变化时方位恒为
        「本值 + yaw」，偏航换算只是减掉这个常数。axis 写成 ±1 / ±2（负号取相反半轴），
        x 轴(0) 被固定用于朝下、没有水平方位可用。"""
        sign = -1.0 if int(axis) < 0 else 1.0
        if abs(int(axis)) not in (1, 2):
            raise ValueError(f"HR 参考轴 {axis} 非法：只能是 ±1(y) 或 ±2(z)，"
                             f"x 轴 0 已固定朝正下方，没有水平方位")
        col = sign * quat_to_matrix(Config.GRASP_DOWN_QUAT)[:, abs(int(axis))]
        return float(np.degrees(np.arctan2(col[1], col[0])))

    def _yaw_reference_xyz(self, frame=None):
        """TF 现读参考帧（缺省 YAW_REF_FRAME）原点在 torso_link 下的三维坐标。
        读不到返回 None（调用方不再猜一个参考点）"""
        frame = Config.YAW_REF_FRAME if frame is None else frame
        try:
            pos, _quat = self.lookup_transform(
                Config.BASE_FRAME, frame,
                max_age_ms=int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000)))
        except Exception as e:
            self._note_op_error(f"TF {Config.BASE_FRAME} -> {frame}", str(e))
            return None
        return float(pos[0]), float(pos[1]), float(pos[2])

    def _yaw_reference_xy(self, frame=None):
        """参考帧（缺省 YAW_REF_FRAME）原点在 torso_link xOy 上的投影；读不到返回 None"""
        xyz = self._yaw_reference_xyz(frame)
        return None if xyz is None else (xyz[0], xyz[1])

    def _yaw_from_refs(self, pos, shoulder_xy, elbow_xy):
        """纯函数：给定肩/肘参考原点（torso_link xOy）算基准 yaw（度）+ 肩/肘分段，不读 TF。
        先用肩参考算 yaw。若 yaw > 0 且有肘参考，则用肘参考重算一次。
        返回 (base_yaw, ref_xy, bearing, used_elbow)，ref_xy/bearing 取实际采用的参考；
        肩参考为 None 时返回 (None, None, None, False)。"""
        if shoulder_xy is None:
            return None, None, None, False
        bearing = float(np.degrees(np.arctan2(
            float(pos[1]) - shoulder_xy[1], float(pos[0]) - shoulder_xy[0])))
        base_yaw = self._wrap_deg(bearing - self.pointing_yaw_offset)
        used_elbow = False
        if elbow_xy is not None and base_yaw > 0.0:
            bearing = float(np.degrees(np.arctan2(
                float(pos[1]) - elbow_xy[1], float(pos[0]) - elbow_xy[0])))
            base_yaw = self._wrap_deg(bearing - self.pointing_yaw_offset)
            shoulder_xy = elbow_xy
            used_elbow = True
        return base_yaw, shoulder_xy, bearing, used_elbow

    @staticmethod
    def _wrap_deg(deg):
        """角度归一化到 [-180, 180)"""
        return (float(deg) + 180.0) % 360.0 - 180.0

    @classmethod
    def _fold_yaw(cls, yaw_deg, base_yaw=0.0):
        """偏航折叠到「基准方向 ± (MIN/MAX)」窗口，返回 (采用角度, 是否翻转180°, 是否越界夹取)。

        允许范围是相对基准方向的偏移窗口 [base_yaw + MIN, base_yaw + MAX]。
        原值可用直接用；否则翻转180°再试。两个等价朝向（θ 与 θ±180°）都不在范围内时，
        取**离允许范围更近**的那个朝向，再夹到最近的边界，
        以该边界姿态尝试抓取，不再丢弃位姿。"""
        lo, hi = Config.HAND_YAW_MIN_DEG, Config.HAND_YAW_MAX_DEG
        rel = cls._wrap_deg(yaw_deg - base_yaw)
        if lo <= rel <= hi:
            return cls._wrap_deg(base_yaw + rel), False, False
        alt = cls._wrap_deg(rel + 180.0)
        if lo <= alt <= hi:
            return cls._wrap_deg(base_yaw + alt), True, False

        def distance(v):
            return max(lo - v, v - hi, 0.0)   # 到区间的距离（区间内为 0）

        use_alt = distance(alt) < distance(rel)
        chosen = alt if use_alt else rel
        return cls._wrap_deg(base_yaw + min(max(chosen, lo), hi)), use_alt, True

    @classmethod
    def _fold_pipe_yaw(cls, yaw_raw, base_yaw):
        """pipe 专用偏航选择：以 Pose 角度为基准取 ±PIPE_YAW_OFFSET_DEG 两个角度及其
        180° 翻转共四个候选，返回第一个落在合法范围 [base+MIN, base+MAX] 内的候选；
        都不在范围内时取距离范围最近的候选并夹到最近的边界。
        返回 (采用角度, 是否采用翻转180°的候选, 是否越界夹取)。"""
        lo, hi = Config.HAND_YAW_MIN_DEG, Config.HAND_YAW_MAX_DEG
        off = Config.PIPE_YAW_OFFSET_DEG
        candidates = [cls._wrap_deg(yaw_raw + d)
                      for d in (+off, +off + 180.0, -off, -off + 180.0)]

        def rel(v):
            return cls._wrap_deg(v - base_yaw)

        for i, cand in enumerate(candidates):
            if lo <= rel(cand) <= hi:
                return cand, i % 2 == 1, False

        def distance(v):
            r = rel(v)
            return max(lo - r, r - hi, 0.0)   # 到区间的距离（区间内为 0）

        best_i = min(range(4), key=lambda i: distance(candidates[i]))
        best = candidates[best_i]
        chosen = cls._wrap_deg(base_yaw + min(max(rel(best), lo), hi))
        return chosen, best_i % 2 == 1, True

    def _print_target_skip(self, text):
        """抓取目标被丢弃的提示按 1Hz 节流，避免 DETECTION 阶段高频刷屏"""
        now = time.monotonic()
        if now - self.last_target_skip_print >= 1.0:
            self.last_target_skip_print = now
            print(text)

    @staticmethod
    def _target_quat(yaw_deg):
        """抓取目标姿态四元数 (x,y,z,w)：R = Rz(yaw) · GRASP_DOWN_ROT。

        GRASP_DOWN_ROT = Ry(90°) 把 HR 的 x 轴转到 torso_link 正下方（-z），这正是全程要求的
        姿态；再绕 torso_link z 转 yaw 只改变其余两根水平轴的朝向，x 仍然竖直向下。"""
        rot = Rotation.from_rotvec([0.0, 0.0, np.radians(float(yaw_deg))]).as_matrix()
        return list(matrix_to_quat(rot @ quat_to_matrix(Config.GRASP_DOWN_QUAT)))

    def get_catch_pose_adjust(self, name: str, pos: np.ndarray, quat: np.ndarray):
        """由夹爪参考抓取位姿计算抓取目标位姿 [x, y, z, qx, qy, qz, qw]（torso_link 系，HR=抓取中心）。

          1. 入参已是 torso_link 系（检测回调已按 frame_id 用 TF 转到 torso_link 系）；
             pos 就是抓取中心要去的位置——本体没有法兰/TCP 偏移，不加任何平移量；
          2. 读取在线肩、肘 TF，按 _yaw_from_refs 计算基准 yaw。
          3. 其他物品：取抓取参考系闭合轴（GRASP_CLOSING_AXIS，binormal）在 torso_link xOy 的
             方位，减掉 HR 闭合轴在 yaw=0 时的方位得到 yaw；该 yaw（或翻转 180° 后）落在
             「基准 + [MIN, MAX]」窗口内则直接用，两个朝向都越界则取更近的边界夹取。
             按实测手几何，指向轴与闭合轴同在 HR 的 -y 半轴上，所以这里比较的其实是同一条
             夹持线的两个朝向（四指侧朝物品 还是 拇指侧朝物品）；
          4. 姿态 = Rz(yaw) · Ry(90°)，即抓取中心 HR 的 x 轴恒朝 torso_link 正下方；俯仰/滚转
             没有可调量，yaw 是唯一自由度；
          5. 用单臂逆解确认目标位姿可达：位置/姿态容差由 MoveIt 服务内部 FK 复检，
             姿态允许偏差（标称姿态无解时按 ORIENT_TOLERANCE_DEG 逐步偏转重试，
             取第一个位置可达的姿态）；非右臂关节保持实测值，
             腰/腿/平衡由 t4_balance 策略负责。

        例外（pipe）：以话题姿态角度为基准取 ±PIPE_YAW_OFFSET_DEG 两个角度及其 180° 翻转
        共四个候选，取第一个落在合法范围（基准 + HAND_YAW_MIN/MAX）内的；都不在范围内
        则取距离最近的候选并夹到最近的边界。

        例外（orange / wrist_part / bottle_vertical）：偏航直接取基准 yaw（话题姿态不参与），
        且不做 180° 翻转、不受 HAND_YAW_MIN/MAX_DEG 限制。bottle_vertical 原本是「横向抓取」，
        x 轴恒朝下之后该姿态已不存在，它只剩「按基准 yaw 从上往下抓」这一层含义。

        返回目标位姿；读不到 right_shoulder_roll_link、物品 y 越界或目标不可达时返回 None
        （调用方继续请求新的检测位姿）。"""
        if float(pos[1]) < Config.OBJECT_MIN_Y:
            self._print_target_skip(
                f"[Catch] 物品 y={float(pos[1]):.3f} 小于下限 {Config.OBJECT_MIN_Y:.3f}"
                f"（torso_link 系），丢弃本次位姿")
            return None
        res = self._solve_grasp_target(name, pos, quat)
        if res is None:
            self._print_target_skip(
                f"[Catch] 基准 yaw 无参考点（{Config.BASE_FRAME}->{Config.YAW_REF_FRAME}）"
                f"或目标不可达，丢弃本次位姿")
            return None
        target = res["target"]
        # 记录偏移前的抓取点高度：下降段以物品抓取点高度为基准加掌心偏置 CATCH_Z
        self.catch_object_z = float(pos[2])
        base_yaw, ref_xy, bearing = res["base_yaw"], res["ref_xy"], res["bearing"]
        used_elbow, yaw_deg, flipped = res["used_elbow"], res["yaw_deg"], res["flipped"]
        if Config.TEST_APPROACH_ONLY and Config.APPROACH_TEST_LIFT_Z:
            print(f"[Catch] TEST_APPROACH_ONLY：接近目标 z 临时抬高 "
                  f"{Config.APPROACH_TEST_LIFT_Z:+.3f}")
        elif any(Config.CATCH_TARGET_OFFSET):
            print(f"[Catch] 抓取点偏移 (dx,dy,dz)={tuple(Config.CATCH_TARGET_OFFSET)}"
                  f" → {np.round(target[:3], 3)}")
        if name in ("orange", "wrist_part", "bottle_vertical"):
            ref_name = Config.YAW_REF_ELBOW_FRAME if used_elbow else Config.YAW_REF_FRAME
            self._print_target_skip(
                f"[Catch] {name} 抓取方向：{ref_name} {np.round(ref_xy, 3)} → 物品 "
                f"{np.round(pos[:2], 3)}，连线方位 {bearing:.1f}° → 基准 yaw {yaw_deg:.1f}°"
                f"（{'肘' if used_elbow else '肩'}参考，不限位、不翻转）")
        elif res["clamped"]:
            yaw_raw = res["yaw_raw"]
            if name == "pipe":
                self._print_target_skip(
                    f"[Catch] pipe 候选偏航（Pose 角度 {yaw_raw:.1f}° ± "
                    f"{Config.PIPE_YAW_OFFSET_DEG:.0f}° 及 180° 翻转）均超出 "
                    f"[{Config.HAND_YAW_MIN_DEG:.0f}°, {Config.HAND_YAW_MAX_DEG:.0f}°]"
                    f"（相对基准 {base_yaw:.1f}°），取距离最近的候选夹到边界 "
                    f"{yaw_deg:.1f}° 尝试抓取")
            else:
                rel = self._wrap_deg(yaw_raw - base_yaw)
                rel_alt = self._wrap_deg(rel + 180.0)
                self._print_target_skip(
                    f"[Catch] 偏航 {yaw_raw:.1f}°（相对基准 {base_yaw:.1f}° 偏 {rel:+.1f}°，"
                    f"翻转180°后 {rel_alt:+.1f}°）超出 "
                    f"[{Config.HAND_YAW_MIN_DEG:.0f}°, {Config.HAND_YAW_MAX_DEG:.0f}°]，"
                    f"取更近的边界 {yaw_deg:.1f}° "
                    f"（相对 {self._wrap_deg(yaw_deg - base_yaw):+.1f}°）尝试抓取")
        ref_name = Config.YAW_REF_ELBOW_FRAME if used_elbow else Config.YAW_REF_FRAME
        print(f"[Catch] 抓取中心(torso_link 系)=抓取点 {np.round(pos, 3)}  "
              f"基准 yaw {base_yaw:.1f}°（{ref_name}→物品 {bearing:.1f}°）  "
              f"采用 yaw {yaw_deg:.1f}°{'（翻转180°）' if flipped else ''}  "
              f"目标位姿: {[f'{v:.3f}' for v in target]}")
        return target

    def _solve_grasp_target(self, name, pos, quat):
        """按在线肩肘 TF 计算本轮抓取目标并校验 IK。"""
        shoulder_xy = self._yaw_reference_xy()
        elbow_xy = (self._yaw_reference_xy(Config.YAW_REF_ELBOW_FRAME)
                    if Config.YAW_REF_ELBOW_FRAME else None)
        base_yaw, ref_xy, bearing, used_elbow = self._yaw_from_refs(pos, shoulder_xy, elbow_xy)
        if base_yaw is None:
            return None
        flipped = clamped = False
        yaw_raw = None
        if name in ("orange", "wrist_part", "bottle_vertical"):
            yaw_deg = base_yaw
        else:
            R_grasp = quat_to_matrix(quat)
            c_grasp = R_grasp[:, Config.GRASP_CLOSING_AXIS]
            yaw_raw = self._wrap_deg(np.degrees(np.arctan2(c_grasp[1], c_grasp[0]))
                                     - self.closing_yaw_offset)
            if name == "pipe":
                yaw_deg, flipped, clamped = self._fold_pipe_yaw(yaw_raw, base_yaw)
            else:
                yaw_deg, flipped, clamped = self._fold_yaw(yaw_raw, base_yaw)
        target = [float(v) for v in np.asarray(pos, dtype=float)] + self._target_quat(yaw_deg)
        if Config.TEST_APPROACH_ONLY and Config.APPROACH_TEST_LIFT_Z:
            target[2] = float(target[2]) + Config.APPROACH_TEST_LIFT_Z
        elif any(Config.CATCH_TARGET_OFFSET):
            for axis, delta in enumerate(Config.CATCH_TARGET_OFFSET):
                target[axis] = float(target[axis]) + delta
        target = self._clamp_fingertip_z(target, "[Catch] 接近目标")
        ok, q, resolved, reason = self._plan_pose(target)
        if not ok:
            return None
        if resolved is not None:
            # 姿态偏转解同样要过指尖阈值
            target = self._clamp_fingertip_z(resolved, "[Catch] 接近目标")
        return {"target": target, "q": np.asarray(q, dtype=float),
                "yaw_deg": float(yaw_deg), "base_yaw": float(base_yaw),
                "ref_xy": ref_xy, "bearing": float(bearing), "used_elbow": used_elbow,
                "flipped": flipped, "clamped": clamped, "yaw_raw": yaw_raw,
                "reason": reason}

    def _resolve_object_config(self, name):
        """按物品名解析本轮抓取动作（闭合 tar_pos）并快照 round_object_name：
        未定义的物品名（含空名）统一使用默认值"""
        self.round_object_name = name
        self.catch_hand_action = Config.CATCH_HAND_SEQUENCE.get(
            name, Config.DEFAULT_CATCH_SEQUENCE)
        print(f"[Catch] 物品 '{name or '<未命名>'}' "
              f"{'匹配专属' if name in Config.CATCH_HAND_SEQUENCE else '使用默认'}"
              f"闭合动作 tar_pos {self.catch_hand_action}")

    def _begin_approach(self, target):
        """下发悬停目标，成功后初始化 APPROACH 的补偿和计时。"""
        code = self._move_pose(target, "approach")
        if code != 0:
            return code
        self.catch_target_pose = target
        self.catch_target_joint = None if self.q_target is None else self.q_target.copy()
        self.approach_comp = np.zeros(JOINT_COUNT, dtype=float)
        self.approach_ok_since = 0.0
        self.approach_trim_count = 0
        self.approach_stall_guard = TrimStallGuard()
        self.catch_start_time = time.monotonic()
        self.approach_next_trim_time = (self.catch_start_time
                                        + Config.APPROACH_TRIM_INTERVAL)
        self._apply_approach_ff()
        self.reset_hand(self.round_object_name)  # 进入 APPROACH 前再张手一次
        self.catch_phase = CatchPhase.APPROACH
        return 0

    def _print_arrive_pose_delta(self):
        """到位后打印目标位姿与实测位姿的差值（位置三轴 + 姿态角），
        用于核对 xOy/关节判据通过时实际停在什么姿态"""
        tgt = np.asarray(self.catch_target_pose[:7], dtype=float)
        cur = np.asarray(self.realtime_ee_pose[:7], dtype=float)
        dp = cur[:3] - tgt[:3]
        qt, qc = tgt[3:7], cur[3:7]
        nt, nc = float(np.linalg.norm(qt)), float(np.linalg.norm(qc))
        ang = 0.0
        if nt > 1e-9 and nc > 1e-9:
            dot = abs(float(np.dot(qt / nt, qc / nc)))
            ang = 2.0 * float(np.arccos(min(1.0, dot)))
        print(f"[Catch] 到位位姿核对 目标 xyz=[{tgt[0]:+.4f} {tgt[1]:+.4f} {tgt[2]:+.4f}] "
              f"quat=[{tgt[3]:+.4f} {tgt[4]:+.4f} {tgt[5]:+.4f} {tgt[6]:+.4f}]")
        print(f"[Catch] 到位位姿核对 实测 xyz=[{cur[0]:+.4f} {cur[1]:+.4f} {cur[2]:+.4f}] "
              f"quat=[{cur[3]:+.4f} {cur[4]:+.4f} {cur[5]:+.4f} {cur[6]:+.4f}]")
        print(f"[Catch] 到位位姿差 dx={dp[0]:+.4f} dy={dp[1]:+.4f} dz={dp[2]:+.4f} "
              f"|d|={float(np.linalg.norm(dp)):.4f}m  姿态差={np.degrees(ang):.2f}°"
              f"({ang:.4f}rad)")

    def _catch_approach(self):
        """APPROACH：机械臂运动到 DETECTION 结束时确定的抓取目标位姿，
        期间不再更新目标（指令与到位判据使用同一目标），
        到位后进入 CATCH；超时则停止运动并转入 DETECTION 结束本轮。
        TEST_APPROACH_ONLY=True 时只做接近，到位/超时后保持并结束，不进入 CATCH"""
        if self.catch_target_pose is None:
            return

        arrive_timeout = (Config.APPROACH_TEST_TIMEOUT if Config.TEST_APPROACH_ONLY
                          else Config.CATCH_APPROACH_TIMEOUT)
        # xOy 平面偏差 + 右臂关节残差双重判据：只看 xOy 会在运动途中瞬时穿过阈值，
        # 把还在追过补偿指令的畸形姿态误判为到位
        dis_err = float(np.hypot(
            self.realtime_ee_pose[0] - self.catch_target_pose[0],
            self.realtime_ee_pose[1] - self.catch_target_pose[1]))
        joint_err = None
        if self.joint_ready and self.catch_target_joint is not None:
            joint_err = float(np.max(np.abs(
                self.catch_target_joint
                - np.asarray(self.realtime_joint, dtype=float))))
        ok = (dis_err < Config.CATCH_ARRIVE_DISTANCE
              and joint_err is not None
              and joint_err <= Config.APPROACH_ARRIVE_JOINT_TOL
              and self.joint_speed <= Config.APPROACH_ARRIVE_MAX_SPEED)
        now = time.monotonic()
        if ok:
            if self.approach_ok_since <= 0.0:
                self.approach_ok_since = now
            if now - self.approach_ok_since < Config.APPROACH_ARRIVE_STABLE:
                return  # 条件刚满足：先观察一段时间，期间不做补偿
            self.approach_ok_since = 0.0
            self._print_arrive_pose_delta()  # 打印目标与实际位姿差，便于核对停在哪里
            self._remember_approach_ff()  # 到位后把本次补偿在线更新进前馈网络
            # 冻结本阶段生效的补偿：后续 hold / 下降 / 抬回都要叠加上它，
            # 否则参考里一撤补偿，实测会立刻回落到「目标-补偿」的位置
            self.catch_arm_comp = (None if self.approach_comp is None
                                   else np.asarray(self.approach_comp, dtype=float).copy())
            if Config.TEST_APPROACH_ONLY:
                print(f"[Catch] 已到位(xOy {dis_err:.3f}m，关节残差 {joint_err:.3f} rad，"
                      f"关节速度 {self.joint_speed:.3f} rad/s)")
                print("[Catch] TEST_APPROACH_ONLY：已停在抓取目标位姿，"
                      "后续下降/闭合/抬回不执行（Ctrl+C 收臂回 HOME）")
                self._hold_reference(True, "APPROACH 测试保持", arm_ff=self.catch_arm_comp)
                self.catch_target_pose = None
                return
            print(f"[Catch] 已到位(xOy 偏差 {dis_err:.3f}m，关节残差 {joint_err:.3f} rad，"
                  f"关节速度 {self.joint_speed:.3f} rad/s)，开始下降")
            self.catch_phase = CatchPhase.CATCH
            self.catch_grasp_done = False
            self.catch_descend_target = None
            self.catch_descend_start = 0.0
        elif now - self.catch_start_time > arrive_timeout:
            self.approach_ok_since = 0.0
            print(f"[Catch] 接近超时(>{arrive_timeout:.0f}s)，停止运动并转入 DETECTION")
            self._print_arrive_pose_delta()  # 超时也打印差，便于核对停在哪
            self._hold_reference(True, "接近超时", arm_ff=self.approach_comp)
            if Config.TEST_APPROACH_ONLY:
                print("[Catch] TEST_APPROACH_ONLY：接近超时后保持当前位置，不转入 DETECTION")
                self.catch_target_pose = None
                return
            self._enter_detection()
        else:
            self.approach_ok_since = 0.0
            # 还没到位也没超时：插值+静置后按关节残差补一次，缩短 xOy 偏差
            if self._approach_trim_tick(dis_err):
                print("[Catch] 接近补偿停滞（疑似接触/饱和），停止运动并转入 DETECTION")
                self._hold_reference(True, "接近停滞", arm_ff=self.approach_comp)
                if Config.TEST_APPROACH_ONLY:
                    self.catch_target_pose = None
                    return
                self._enter_detection()

    def _catch_grasp(self):
        """CATCH：在 APPROACH 冻结的前馈补偿基础上，把抓取目标从悬停点下降到
        「物品抓取点 z + CATCH_Z」（x,y 与姿态不变，受 DESCEND_Z_MIN 下限保护），到位后
        做小幅残差修正并保存前馈，再下发灵巧手闭合、把目标抬回最初高度，等残差稳定后准备收臂"""
        if self.catch_grasp_done:
            self._catch_lift_wait()
            return
        if self.catch_target_pose is None or self.catch_hand_action is None:
            self._back_to_wait_pose("缺少抓取目标或手部闭合动作")
            return
        if self.catch_descend_target is None:
            self._catch_descend_begin()
            return
        self._catch_descend_tick()

    def _catch_descend_tick(self):
        """CATCH 下降轮询：用 TF 实测位姿判到位，未到位就按关节残差做小幅修正；
        连续停稳 CATCH_DESCEND_STABLE 秒后保存前馈并闭合；超时冻结参考并结束本轮"""
        descend = self.catch_descend_target
        now = time.monotonic()
        actual = np.array(self.realtime_ee_pose[:3], dtype=float)
        dis_err = float(np.linalg.norm(actual - np.array(descend[:3], dtype=float)))
        if dis_err < Config.CATCH_ARRIVE_DISTANCE:
            if self.catch_descend_stable_since == 0.0:
                self.catch_descend_stable_since = now
            if now - self.catch_descend_stable_since < Config.CATCH_DESCEND_STABLE:
                return
            zs = self._fingertip_zs([float(v) for v in self.realtime_ee_pose])
            tip_text = (f"  指尖 z 中指 {zs['中指']:.3f} 拇指 {zs['拇指']:.3f}" if zs else "")
            print(f"[Catch] 下降到位，实际位置 {np.round(actual, 3)}"
                  f"  到位残差 {dis_err * 1000:.1f} mm{tip_text}")
            self._remember_catch_descend_ff()   # 到位后把本次补偿在线更新进前馈网络
            self._catch_close_and_lift()
            return
        self.catch_descend_stable_since = 0.0
        if self._catch_descend_trim_tick(dis_err):
            print(f"[Catch] 下降补偿停滞（疑似接触/饱和），停止运动，"
                  f"实际位置 {np.round(actual, 3)} 距下降目标 {dis_err:.3f}m")
            self._hold_reference(True, "下降停滞")
            self._back_to_wait_pose("下降补偿推不动残差（疑似接触）")
            return
        if now - self.catch_descend_start > Config.CATCH_DESCEND_TIMEOUT:
            print(f"[Catch] 下降超时(>{Config.CATCH_DESCEND_TIMEOUT}s)，停止运动，"
                  f"实际位置 {np.round(actual, 3)} 距下降目标 {dis_err:.3f}m")
            self._hold_reference(True, "下降超时")
            self._back_to_wait_pose("下降运动未到位超时")

    def _catch_descend_trim_tick(self, dis_err):
        """CATCH 下降段的小幅残差修正（与 APPROACH/PLACE 同一套）：adapter 插值 + 静置后
        仍未到位，就按关节残差推一次参考，最多 TRIM_ITERS 次；门限 CATCH_TRIM_JOINT_TOL。
        返回 True 表示补偿停滞（疑似接触/饱和），调用方应提前结束下降，不再加力。"""
        if (not Config.TRIM_ENABLED or not self.joint_ready
                or self.catch_descend_joint is None or self.catch_descend_comp is None):
            return False
        if self.catch_descend_trim_count >= Config.TRIM_ITERS:
            return False
        now = time.monotonic()
        if now < self.catch_descend_next_trim_time:
            return False
        err = self.catch_descend_joint - np.asarray(self.realtime_joint, dtype=float)
        arm_err = err
        max_err = float(np.max(np.abs(arm_err)))
        if max_err <= Config.CATCH_TRIM_JOINT_TOL:
            self.catch_descend_next_trim_time = now + Config.CATCH_TRIM_INTERVAL
            return False
        comp = self.catch_descend_comp.copy()
        old = comp.copy()
        comp = np.clip(old + Config.TRIM_GAIN * arm_err,
                       -Config.TRIM_MAX, Config.TRIM_MAX)
        delta = comp - old
        delta_max = float(np.max(np.abs(delta)))
        if delta_max < 1e-3:
            self.catch_descend_next_trim_time = now + Config.CATCH_TRIM_INTERVAL
            return False
        if self.catch_descend_stall_guard.stalled(max_err):
            self.catch_descend_trim_count = Config.TRIM_ITERS  # 封住后续补偿
            print(f"[Trim] catch 下降连续{Config.TRIM_STALL_COUNT}轮补偿推不动残差"
                  f"（当前 {max_err:.3f} rad，距下降点 {dis_err:.3f}m），"
                  f"疑似接触/饱和，停止加力")
            return True
        if self._set_joint_target(self.catch_descend_joint + comp,
                                  "catch 下降 trim") != 0:
            print("[Trim] catch 下降补偿指令下发失败")
            self.catch_descend_next_trim_time = now + Config.CATCH_TRIM_INTERVAL
            return False
        self.catch_descend_comp = comp
        self.catch_descend_trim_count += 1
        self.catch_descend_next_trim_time = now + Config.CATCH_TRIM_INTERVAL
        self.catch_descend_stall_guard.pushed(max_err, delta_max)
        self._ff_record_point(self.catch_descend_joint, comp, tag="catch 下降 trim")  # 未到位也记录
        j = int(np.argmax(np.abs(arm_err)))
        clamped = bool(np.max(np.abs(
            (old + Config.TRIM_GAIN * arm_err) - comp)) > 1e-6)
        print(f"[Trim] catch 下降第{self.catch_descend_trim_count}次：距下降点 "
              f"{dis_err:.3f}m，关节最大残差 {max_err:.3f} rad"
              f"（{RIGHT_ARM_JOINTS[j]}，累计补偿 "
              f"{float(comp[j]):+.3f} rad），本轮再推 "
              f"{delta_max:.3f} rad"
              f"{'，已触及 TRIM_MAX' if clamped else ''}，已记录前馈")
        return False

    def _remember_catch_descend_ff(self):
        """下降到位后把（下降点逆解, 累计补偿）作为训练样本在线更新网络；
        没触发修正就到位时用到位瞬间的关节残差×INIT_GAIN 继续学习"""
        if not Config.TRIM_FF_ENABLED or self.catch_descend_joint is None:
            return
        if self.catch_descend_comp is None:
            return
        comp = self.catch_descend_comp.copy()
        if self.joint_ready:
            err = self.catch_descend_joint - np.asarray(self.realtime_joint, dtype=float)
            if float(np.max(np.abs(err))) > Config.MOVE_ARRIVE_JOINT_TOL:
                comp = np.clip(
                    comp + Config.APPROACH_FF_INIT_GAIN * err,
                    -Config.TRIM_MAX, Config.TRIM_MAX)
        self._ff_record_point(self.catch_descend_joint, comp, tag="catch 下降")

    def _catch_close_and_lift(self):
        """下发灵巧手闭合，随后把目标抬回最初（接近）高度，等残差稳定再准备收臂"""
        code = self._publish_hand_positions(self.catch_hand_action, tag="闭合")
        if code == 0:
            print(f"[Catch] 抓取动作（tar_pos 0~1000）: {list(self.catch_hand_action)}")
        else:
            print(f"[Catch] 抓取动作下发失败（返回码 {code}），手指可能未闭合")
        self.catch_grasp_done = True

        lift = list(self.catch_target_pose)
        self.catch_lift_target = lift
        self.catch_lift_start = time.monotonic()
        self.catch_lift_best = float("inf")
        self.catch_lift_stable_since = 0.0
        if self._move_pose(lift, "[Catch] 抬回", arm_comp=self.catch_arm_comp) != 0:
            print("[Catch] 抬回指令下发失败，保持握持并等待超时处理")
            self._hold_reference(True, "抬回指令下发失败", arm_ff=self.catch_arm_comp)
            return
        print(f"[Catch] 已闭合，抬回最初高度 z={lift[2]:.3f}，等残差稳定后准备收臂")

    def _catch_lift_wait(self):
        """等抬回完成后先做一次主动抓空探测再准备收臂：三维残差进容差，或残差连续
        CATCH_LIFT_STABLE 秒不再改善且 z 已到位；高度没到的平台期不放行（避免贴桌拖行），
        超时冻结参考结束本轮。探测判抓空则中止放置转 DETECTION"""
        if self.catch_lift_target is None:
            self._deliver_after_lift()
            return
        actual = np.asarray(self.realtime_ee_pose[:3], dtype=float)
        dis_err = float(np.linalg.norm(
            actual - np.asarray(self.catch_lift_target[:3], dtype=float)))
        now = time.monotonic()
        if dis_err < Config.CATCH_ARRIVE_DISTANCE:
            print(f"[Catch] 抬回到位（残差 {dis_err * 1000:.0f} mm），准备收臂")
            self.catch_lift_target = None
            self._deliver_after_lift()
            return
        if dis_err < self.catch_lift_best - 1e-4:
            self.catch_lift_best = dis_err
            self.catch_lift_stable_since = now
        elif self.catch_lift_stable_since == 0.0:
            self.catch_lift_stable_since = now
        if now - self.catch_lift_stable_since >= Config.CATCH_LIFT_STABLE:
            # 平台期捷径只在高度已到位时放行：残差不再改善但 z 还差得远，说明抬升
            # 被卡住/补偿不足，此时转放置会把物品贴着桌面拖走，继续等超时兜底
            if float(actual[2]) >= float(self.catch_lift_target[2]) - Config.CATCH_ARRIVE_DISTANCE:
                print(f"[Catch] 抬回残差不再改善（{dis_err * 1000:.0f} mm，"
                      f"最好 {self.catch_lift_best * 1000:.0f} mm），高度已到位，准备收臂")
                self.catch_lift_target = None
                self._deliver_after_lift()
                return
        if now - self.catch_lift_start > Config.CATCH_LIFT_TIMEOUT:
            print(f"[Catch] 抬回超时(>{Config.CATCH_LIFT_TIMEOUT:.0f}s)，停止运动")
            self._hold_reference(True, "抬回超时", arm_ff=self.catch_arm_comp)
            self._end_catch_round()

    def _hand_in_frozen_box(self):
        """任一被追踪的人手 TF 帧原点落在 FROZEN_BOX 内（torso_link 系）且量测新鲜即返回 True。
        帧查不到或超过 FROZEN_HAND_STALE_TIMEOUT 未刷新按「手不在」处理：视觉侧无手时
        可能停发手帧，停发与移出范围都算离开。"""
        lo = np.asarray(Config.FROZEN_BOX_MIN, dtype=float)
        hi = np.asarray(Config.FROZEN_BOX_MAX, dtype=float)
        max_age_ms = int(round(Config.FROZEN_HAND_STALE_TIMEOUT * 1000))
        for frame in Config.FROZEN_HAND_FRAMES:
            try:
                pos, _quat = self.lookup_transform(
                    Config.BASE_FRAME, frame, max_age_ms=max_age_ms)
            except Exception:
                continue
            p = np.asarray(pos, dtype=float)
            if bool(np.all(p >= lo) and np.all(p <= hi)):
                return True
        return False

    def _enter_frozen(self):
        """人手进入保护范围：快照当前子阶段，冻结手臂（发实测关节+当前补偿主动停住），
        暂停一切手部动作。FROZEN 期间主循环只做手在不在范围的判定，不推进原阶段，
        也不下发任何新的手指/手臂指令。冻结叠当前阶段的补偿，避免撤补偿后手臂下沉。"""
        prev = self.catch_phase
        if prev == CatchPhase.APPROACH:
            ff = self.approach_comp
        elif prev == CatchPhase.CATCH:
            ff = self.catch_arm_comp
            if not self.catch_grasp_done and self.catch_descend_comp is not None:
                ff = self.catch_descend_comp
        else:
            ff = None
        self.frozen_prev_phase = prev
        self.catch_phase = CatchPhase.FROZEN
        self.frozen_no_hand_since = 0.0
        self._hold_reference(True, "人手进入保护范围", arm_ff=ff)
        print(f"[Frozen] 检测到人手在保护范围 "
              f"{list(Config.FROZEN_BOX_MIN)}~{list(Config.FROZEN_BOX_MAX)}（torso_link 系），"
              f"暂停手臂与手部动作（进入前阶段 {prev.name}）")

    def _frozen_tick(self):
        """保持冻结，连续 FROZEN_EXIT_ABSENCE_SEC 无手后结束本轮。"""
        now = time.monotonic()
        if self._hand_in_frozen_box():
            self.frozen_no_hand_since = 0.0
            return
        if self.frozen_no_hand_since == 0.0:
            self.frozen_no_hand_since = now
            return
        if now - self.frozen_no_hand_since < Config.FROZEN_EXIT_ABSENCE_SEC:
            return
        prev = self.frozen_prev_phase
        self.frozen_prev_phase = None
        self.frozen_no_hand_since = 0.0
        print(f"[Frozen] 人手已离开保护范围（进入前阶段 "
              f"{prev.name if prev else '未知'}），结束本轮")
        self._enter_detection()

    def _wait_hand_settle(self, target, margin, settle_sec):
        """等手指回读稳定到 target±margin 内（回读须新鲜有效）。
        返回 (是否到位, 最后一次有效回读)；超时给不出结论时回读为 None。"""
        deadline = time.monotonic() + settle_sec
        last = None
        target = np.asarray(target, dtype=float)
        while time.monotonic() < deadline and not self.abort_requests:
            fresh = (self.hand_state_valid
                     and time.monotonic() - self.hand_state_stamp
                     <= Config.HAND_STATE_STALE_TIMEOUT)
            if fresh:
                angles = np.asarray(self.realtime_hand_angle, dtype=float)
                last = angles
                if bool(np.all(np.abs(angles - target) <= margin)):
                    return True, angles
            time.sleep(0.02)
        return False, last

    def _deliver_after_lift(self):
        """抬回后确认夹持，再执行收臂前的抬升检查。"""
        empty = self._probe_grasp_empty()
        if self.abort_requests:
            return
        if empty is True:
            print("[Catch] 抓空探测判定抓空（手指无阻挡闭到底），结束本轮")
            self._retry_empty_grasp()
            return
        self._start_deliver()

    def _state_reading_loop(self):
        """后台线程：周期量测末端位姿（TF torso_link→HR）。
        关节角度与手指位置由 /joint_states、/robot/tool_control/tool_states 的订阅回调
        实时写入缓存（_on_joint_states / _on_tool_states），没有需要主动轮询的同步接口，因此
        本线程只做 TF 量测，让到位判定与状态打印随时拿到最新位姿。"""
        print("[Thread] 状态读取线程已启动")
        while self.state_reading_running:
            # 链路断开期间停止量测，交给本轮退出流程。
            if self.arm_disconnected:
                time.sleep(Config.STATE_READ_INTERVAL)
                continue
            try:
                self.get_arm_state()
                time.sleep(Config.STATE_READ_INTERVAL)
            except Exception as e:
                print(f"[Thread] 状态读取异常: {e}")
                time.sleep(0.1)
        print("[Thread] 状态读取线程已停止")

    def start_state_reading_thread(self):
        if self.state_reading_thread is None or not self.state_reading_thread.is_alive():
            self.state_reading_running = True
            self.state_reading_thread = threading.Thread(target=self._state_reading_loop, daemon=True)
            self.state_reading_thread.start()
            print("[Main] 状态读取线程已启动")
        else:
            print("[Main] 状态读取线程已在运行中")

    def stop_state_reading_thread(self):
        if self.state_reading_thread is not None and self.state_reading_thread.is_alive():
            self.state_reading_running = False
            self.state_reading_thread.join(timeout=2.0)
            print("[Main] 状态读取线程已停止")
        else:
            print("[Main] 状态读取线程未运行")

    def close_sdk_channels(self):
        """释放 SDK DDS 订阅/发布通道（含 upper_body_target）与 Revo2Client 引用。"""
        if self._sdk_closed:
            return
        self._sdk_closed = True
        if is_real_sdk_active():
            # zv_robot_sdk 1.0.22 在高频 DDS 回调活跃时调用 CloseChannel/析构易与 recvUC
            # 线程竞态（EntityDelegate::prevent_callbacks 断言崩或 GIL 互锁）；固定引用交由
            # 进程 os._exit() 回收。
            pin_native_objects(
                self.ref_pub,
                self.revo2_client,
                self.joint_sub,
                self.tool_sub,
                self.tf_client,
                self.hand_skill_client,
            )
            return
        self.close_upper_body_pub()
        self.revo2_client = None
        for ch_name in ("joint_sub", "tool_sub"):
            ch = getattr(self, ch_name, None)
            if ch is not None:
                try:
                    ch.CloseChannel()
                except Exception:
                    pass

    def _pause_for_tracked_hand(self):
        """有手进入范围时暂停抓取，直到原阶段恢复。"""
        if self.catch_phase == CatchPhase.FROZEN:
            self._frozen_tick()
            return True
        if self._hand_in_frozen_box():
            self._enter_frozen()
            return True
        return False

    def _advance_catch_phase(self):
        if self._pause_for_tracked_hand():
            return
        if self.catch_phase == CatchPhase.APPROACH:
            self._catch_approach()
        elif self.catch_phase == CatchPhase.CATCH:
            self._catch_grasp()

    def shutdown(self):
        """退出收尾：只在主线程调用（Ctrl+C / SIGTERM / SIGHUP / 构造期异常）。
        顺序要求：收尾运动期间保持 TF/IK/关节反馈与上肢指令接口运行，收尾结束后再停状态线程，
        最后关闭全部 SDK DDS 通道。"""
        try:
            if not self.arm_disconnected:
                self._shutdown_motion()
            else:
                print("[Main] 机械臂处于断开状态，跳过收臂动作")
        except KeyboardInterrupt:
            print("\n[Main] 收尾中再次 Ctrl+C：中断在途等待，停发指令"
                  "（本体保持最后一个上肢目标）")
        except Exception as e:
            print(f"[Main] 收尾运动异常（{e}），跳过剩余收尾，直接停通信退出")
        finally:
            self.abort_requests = True
            self.stop_state_reading_thread()
            self.close_sdk_channels()
        print("程序已完全退出")
