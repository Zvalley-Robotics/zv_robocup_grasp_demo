# RoboCup 抓取 DEMO（纯 zv_robot_sdk + DDS 版）

在 Z01 上检测指定物体，右臂抓取一轮，持物回到 HOME 后退出，默认类别为 `orange`。

抓取客户端（`grasp_demo/` 与 `scripts/catch_lib/`）已完全迁移至 [zv_robot_sdk](https://github.com/Zvalley-Robotics/zv_robot_sdk) 纯 DDS / RPC 通信（零 `rclpy` 运行时依赖），可直接与机器开机自启的 ROS 2 Humble 后台服务在同一默认终端中共存运行，无需新开隔离终端。部署目标为比赛机 Ubuntu 22.04 / ROS 2 Humble / `zv_robot_sdk >= 1.0.22` / `zvmw >= 0.0.145`。

---

## 一键安装

### 前置条件
- 机器人底座运控、驱动、右手驱动、头部 RGB-D 相机与 `zv_api_node`（`zvmw >= 0.0.145`）已按比赛流程启动。
- 比赛机已安装 `~/zv_robot_sdk/current`（版本 `>= 1.0.22`），配置好 ROS 2 Humble apt 源与 JetPack 6 / CUDA 12.6。物品和人手 YOLO 权重已随仓库提供。

### 拉取与安装
将仓库克隆到比赛机（`~/t4_hand_ws`）后，使用普通机器人账号执行一键安装脚本；脚本会自动安装所需依赖、通过 `colcon build` 构建 TF / IK 支撑包、检查 YOLO 视觉环境，并安装启动三个 `systemd` 用户服务（客户端已 100% 纯 Python 对接 `zv_robot_sdk`，无需额外编译 C++ 上肢库）：

```bash
git clone -b dev_SDK https://gitee.com/xiangyang_liu/t4_hand_ws.git ~/t4_hand_ws
cd ~/t4_hand_ws
bash ./install_hand_ws.sh --with-autostart
```

- 常用选项：
  - `--skip-apt`：复用已安装的系统依赖（日常重编/重装推荐）。
  - `--urdf ...` / `--ik-srdf ...`：显式指定模型（默认共用随包 `Z01_edm_radar_head_v2` URDF 与 `z01_edm_radar_head.srdf`）。
  - 省略 `--with-autostart`：仅完成 ROS 2 支撑包构建与环境检查后退出。
- 若之前启用过旧版服务（`zl_robot_tf` / `arm_ik` / `yolo-obb` / `robocup-catch`），安装器会提示冲突；先停用旧服务再重跑：

```bash
systemctl --user disable --now zl_robot_tf.service arm_ik.service yolo-obb.service
bash ./install_hand_ws.sh --with-autostart --skip-apt
```

- 查看或重启支撑服务（**重启后请等待 10–15 秒**，让 `grasp-demo-tf` 等待首帧 `/joint_states` 并让 `grasp-demo-yolo` 完成 PyTorch/权重加载）：

```bash
systemctl --user restart grasp-demo-tf grasp-demo-ik grasp-demo-yolo
systemctl --user status grasp-demo-tf grasp-demo-ik grasp-demo-yolo
journalctl --user -u grasp-demo-tf -u grasp-demo-ik -u grasp-demo-yolo -n 50
```

---

## 无动作全链路自检

支撑服务就绪并预热完成后，在**默认终端直接运行**（无需额外 `source`，也无需新开隔离终端；客户端自动探测 `~/zv_robot_sdk/current` 并依次读取当前环境变量、`/etc/robot/ros.env` 或默认域 `100`）：

```bash
/usr/bin/python3 -m grasp_demo --check-ik
/usr/bin/python3 -m grasp_demo --check-sdk
```

`--check-sdk` 全程只读无动作，逐项校验以下 **9 项**，全部通过返回 `0`（`9/9 项通过`）：

| 序号 | 检查项 | 校验目标与通过条件 |
| :--- | :--- | :--- |
| 1 | **SDK加载** | 成功导入 `zv_robot_sdk_python` |
| 2 | **DDS初始化** | `ChannelFactory` 按目标 `domain_id` 与 `CYCLONEDDS_URI` 初始化成功 |
| 3 | **关节反馈DDS** | `rt/robot/driver/joint_states` 覆盖右臂 `7/7` 关节 |
| 4 | **灵巧手SDK** | `Revo2Client` 就绪且 `rt/robot/tool_control/tool_states` 回读 `enable_state == 1` |
| 5 | **上肢控制DDS** | `rt/robot/t4_balance/upper_body_target` 发布器就绪且匹配订阅者 `> 0` |
| 6 | **TF(末端HR)** | `HandTransformClient` 成功获取新鲜的 `torso_link -> HR` 位姿 |
| 7 | **TF(肩参考)** | `HandTransformClient` 成功获取新鲜的 `torso_link -> right_shoulder_roll_link` 位姿 |
| 8 | **Detect RPC** | `HandSkillClient.DetectObjects` RPC 在超时内正常返回 |
| 9 | **IK RPC** | `HandSkillClient.Solve` 对当前 `HR` 位姿逆解成功（`reachable=True` 且返回 7 关节角） |

---

## 启动抓取

确认以下现场条件后再运行抓取：
1. `--check-sdk` 已输出 `9/9 项通过`；
2. 双臂处于标定 HOME、右手已使能且为空手；
3. 清空运动区域，且没有其他节点同时发布 `rt/robot/t4_balance/upper_body_target`。

```bash
ALLOW_UNVALIDATED_MOTION=1 /usr/bin/python3 -m grasp_demo --object orange
```

- 常用覆盖参数：`--camera-frame camera_real_link`、`--sdk-dir`、`--domain-id`、`--dds-uri`、`--network-interface`。
- 返回码：`0` 表示反馈确认持物并已回 HOME，`1` 表示失败，`130` 表示操作员中止。
- 如不使用 `systemd` 自启动，也可在 3 个独立终端手动启动支撑节点：
  - `source setup_hand_ws.sh && ros2 launch hand_tf_bringup tf_bringup.launch.py`
  - `source setup_hand_ws.sh && ros2 run t4_ik_bench arm_ik_service --ros-args -p trajectory_step:=10.0 -p timeout_sec:=0.3`
  - `bash yolo/run_yolo_obb.sh`

---

## 通信架构与 ROS 2 共存说明

| 能力 | 通信方式 |
| :--- | :--- |
| **物体检测（Detect）** | `zv_robot_sdk` `HandSkillClient.DetectObjects`（RPC，经 `zv_api` 对接 YOLO） |
| **右臂逆解（IK）** | `zv_robot_sdk` `HandSkillClient.Solve`（RPC，经 `zv_api` 对接 `t4_ik_bench` 话题接口） |
| **TF / FK 查询** | `zv_robot_sdk` `HandTransformClient.LookupTransform`（底层 DDS 订阅 `rt/hand_tf/tf` & `tf_static`） |
| **右臂关节反馈** | `zv_robot_sdk` `ChannelSubscriber_JointStates_`（DDS `rt/robot/driver/joint_states`） |
| **灵巧手控制与回读** | `zv_robot_sdk` `Revo2Client.SetPositions`（指令下发） / `ChannelSubscriber_ToolStates_`（回读 `rt/robot/tool_control/tool_states`，保留 `enable_state == 1` 使能校验与精确帧时间戳） |
| **上肢目标下发（纯 DDS）** | `zv_robot_sdk` 原生 `ChannelPublisher_Float64MultiArray_`（`Float64MultiArray_` 直接发布 `rt/robot/t4_balance/upper_body_target`） |

`zv_robot_sdk_python` 与 `libzv_robot_sdk.so` 均写入了 `DT_RPATH`（加载优先级高于 `LD_LIBRARY_PATH`），且客户端零 C++ 胶水、零 `rclpy` 导入；因此在已 `source /opt/ros/humble/setup.bash` 的默认终端中也会优先加载 SDK 自带 `libddsc.so.0`，可与后台 ROS 2 服务安全共存。

---

## 常见问题、修改后编译规则与离线单测

### 常见排障（3 条高频问题）
1. **换目录或新克隆后未编译，导致支撑服务反复重启（TF / Detect / IK 全超时）**：
   - `grasp-demo-tf` / `ik` / `yolo` 启动时会加载 `install/local_setup.bash`。若缺失，执行一次 `bash ./install_hand_ws.sh --skip-apt` 后重启三服务即可。
2. **刚重启服务立刻自检报错**：
   - `grasp-demo-tf` 需等待首帧 `/joint_states`，`grasp-demo-yolo` 需加载 PyTorch 与权重；重启后请等待 **10–15 秒** 再运行 `--check-sdk`。
3. **`IK RPC` 报 `code=-6 Hand skill result timed out`**：
   - `zv_api`（`zvmw >= 0.0.145`）通过话题 `/ik/right_hand_pose/target`（`PoseStamped`）与 `/ik/right_hand_pose/result`（`t4_ik_bench/msg/ArmIkResult`）调用 IK。用 `ros2 topic info /ik/right_hand_pose/target` 核对 `Subscription count` 是否为 `1`，确认运行的是 `dev_SDK` 中已包含 `ArmIkResult.msg` 的 `t4_ik_bench`。

### 改动代码后是否需要重新编译
- **修改 Python 代码**（`grasp_demo/*.py`、`scripts/catch_lib/*.py`、`yolo/yolo_obb_ros2.py`）：**不需要编译**，改完直接运行即可（改了 `yolo_obb_ros2.py` 需重启 `grasp-demo-yolo`）。
- **修改 `src/` 下 ROS 2 包或 `interfaces/`**：增量重编对应包后重启服务，例如：
  `source setup_hand_ws.sh --underlay-only && colcon build --base-paths src --packages-select t4_ik_bench --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF`

### 离线单元测试
```bash
python3 -B -m unittest discover -s tests -v
```
