# ZV RoboCup Grasp Demo

中文 | [English](README_EN.md)

面向 **Z01** 机器人的 RoboCup 右臂单轮抓取示例：检测指定目标物体，规划并执行右臂抓起后持物回到标定 HOME 位退出（默认目标类别为 `orange`）。

抓取客户端（`grasp_demo/` 与 `scripts/catch_lib/`）100% 基于纯 Python [zv_robot_sdk](https://github.com/Zvalley-Robotics/zv_robot_sdk)（DDS + RPC）实现，**零 `rclpy` 运行时依赖、零客户端 C++ 胶水**，可直接在默认已加载 ROS 2 Humble 环境的终端中共存运行，无需新开隔离终端。

## 目标运行环境

- **操作系统 / ROS**：Ubuntu 22.04 + ROS 2 Humble
- **SDK 与中间件**：`zv_robot_sdk >= 1.0.22`（需包含原生 `ChannelPublisher_Float64MultiArray_` / `Float64MultiArray_` 与 `Revo2Client` Python 导出）、`zvmw >= 0.0.145`
- **视觉推理**：JetPack 6 / CUDA 12.6（随仓库提供物品与人手 YOLO 权重）

---

## 仓库目录结构与核心模块

```text
zv_robocup_grasp_demo/
├── grasp_demo/                    # 抓取客户端主流程与 CLI（纯 Python + zv_robot_sdk）
│   ├── __main__.py                # 命令行入口、--check-ik 与 9 项 --check-sdk 无动作自检
│   ├── controller.py              # GraspDemoController 状态机与抓取异常收尾控制
│   ├── perception.py              # 调用 HandSkillClient.DetectObjects 并经 TF 转至 torso_link
│   ├── planning.py                # 俯抓姿态生成与 HandSkillClient.Solve IK 可达性校验
│   ├── execution.py               # 起手、接近/下降/闭合/抬回、抓空探测与持物回 HOME
│   └── errors.py                  # GraspAbort / GraspRetry 控制异常定义
├── scripts/
│   ├── catch_lib/                 # 底层纯 DDS 运动控制、灵巧手接口与前馈补偿库
│   │   ├── sdk_bridge.py          # zv_robot_sdk 探测、ros.env 兜底、CycloneDDS 初始化与退出保护
│   │   ├── arm_command.py         # UpperBodyCommandMixin（14 维 upper_body_target 下发原子层）
│   │   ├── catch_base.py          # BaseActionController（关节/手部状态反馈、IK/TF、人手侵入冻结）
│   │   ├── joint_map.py           # 右臂 7 关节顺序、URDF 别名映射与 HOME 关节角
│   │   ├── trim_motion.py         # 基于查表前馈的关节残差补偿与抓空探测控制器
│   │   └── trim_table.py          # 阶段/接近点前馈缓存读写（~/.cache/hand_ws/z01_trim_ff.json）
│   └── run_grasp_node.sh          # systemd 支撑服务统一启动包装脚本
├── src/                           # 后台 ROS 2 支撑服务包（与客户端通过 zv_api/DDS 解耦）
│   ├── hand_tf_bringup/           # Z01 URDF 模型与 robot_state_publisher / hand_tf 发布节点
│   ├── hand_ankle_transform/      # 手-踝坐标辅助变换支撑包
│   └── t4_ik_bench/               # MoveIt 话题式 IK 服务（ArmIkResult.msg）与 SRDF 配置
├── interfaces/robot_interfaces/   # 机器人底层 ROS 2 接口定义（本地构建兜底使用）
├── yolo/                          # YOLO-OBB 物品与人手检测节点、启动脚本及模型权重
│   ├── yolo_obb_ros2.py
│   ├── install_yolo_env.sh
│   ├── run_yolo_obb.sh
│   └── weights/
├── config/
│   └── cyclonedds_open_network.xml # 默认 CycloneDDS 网络配置文件
├── tests/
│   └── test_sdk_grasp_demo.py     # 离线单元测试与客户端零 ROS 2 依赖 AST 静态审计
├── install_hand_ws.sh             # 一键环境安装、ROS 2 支撑包构建与 systemd 服务注册脚本
└── setup_hand_ws.sh               # ROS 2 支撑服务环境变量与工作空间加载脚本
```

---

## 安装与部署

### 前置条件

1. 机器人底座运控、关节驱动、右手驱动、头部 RGB-D 相机与 `zv_api_node`（`zvmw >= 0.0.145`）已正常启动。
2. 机器人已安装 `~/zv_robot_sdk/current`（版本 `>= 1.0.22`），配置好 ROS 2 Humble apt 源与 JetPack 6 / CUDA 12.6。

### 克隆与一键安装

使用机器人普通用户账号克隆仓库并执行安装脚本；脚本会自动安装系统依赖、构建 `src/` 下的 TF / IK 支撑包、检查 YOLO 视觉环境，并注册启动 3 个 `systemd` 用户服务（客户端本身为纯 Python，无需编译）：

```bash
git clone https://github.com/Zvalley-Robotics/zv_robocup_grasp_demo.git ~/zv_robocup_grasp_demo
cd ~/zv_robocup_grasp_demo
bash ./install_hand_ws.sh --with-autostart
```

- **常用安装选项**：
  - `--skip-apt`：跳过 apt 依赖安装，复用已配置的系统环境（日常重编/更新推荐）。
  - `--urdf PATH` / `--ik-srdf PATH`：显式指定机器人模型文件（默认共用仓库内置 `Z01_edm_radar_head_v2` URDF 与 `z01_edm_radar_head.srdf`）。
  - 省略 `--with-autostart`：仅完成 ROS 2 支撑包构建与依赖检查，不注册开机自启动服务。

### 已有 YOLO 环境缺少依赖

TF / IK 已构建成功时，可在仓库根目录运行 `bash yolo/install_yolo_env.sh` 单独修复视觉环境。默认环境为 `${CONDA_ROOT:-$HOME/miniforge3}/envs/yolo_obb_gpu`。脚本会排除用户目录和外部 `PYTHONPATH` 后执行 `pip check`，锁定已安装版本，按当前 Torch、torchvision 和 Ultralytics 的依赖声明补包，并检查 `typing_extensions`。随后加载 ROS 工作空间，验证 YOLO 导入与 CUDA 可用性。

如果默认环境缺少核心包、已有版本冲突或 CUDA 检查失败，按报错排查，脚本不会自动替换已有的 Jetson 版 PyTorch。指定 `YOLO_PYTHON` 或非默认 `YOLO_CONDA_ENV` 时只做运行检查。单独修复不会注册或重启服务，首次安装在视觉检查处中断时，修复后可运行 `bash ./install_hand_ws.sh --with-autostart --skip-apt` 完成服务注册。

### 支撑服务管理

安装 `--with-autostart` 后会注册并启动 `grasp-demo-tf`、`grasp-demo-ik`、`grasp-demo-yolo` 三个用户级服务。**重启服务后请等待 10–15 秒**（待 `grasp-demo-tf` 收到首帧 `/joint_states`、`grasp-demo-yolo` 完成 PyTorch 与权重加载）再执行自检或抓取：

```bash
systemctl --user restart grasp-demo-tf grasp-demo-ik grasp-demo-yolo
systemctl --user status grasp-demo-tf grasp-demo-ik grasp-demo-yolo
journalctl --user -u grasp-demo-tf -u grasp-demo-ik -u grasp-demo-yolo -n 50
```

---

## 无动作全链路自检

支撑服务就绪后，可在**默认终端直接运行**（客户端会自动探测 `~/zv_robot_sdk/current`，并按「命令行参数 → 环境变量 → `/etc/robot/ros.env` → 默认 Domain `100`」解析 DDS 配置）：

```bash
/usr/bin/python3 -m grasp_demo --check-ik
/usr/bin/python3 -m grasp_demo --check-sdk
```

`--check-sdk` 全程只读无运动，逐项校验以下 **9 项**，全部通过返回退出码 `0`（`9/9 项通过`）：

| 序号 | 检查项 | 校验目标与通过条件 |
| :--- | :--- | :--- |
| 1 | **SDK加载** | 成功导入 `zv_robot_sdk_python` |
| 2 | **DDS初始化** | `ChannelFactory` 按目标 `domain_id` 与 `CYCLONEDDS_URI` 初始化成功 |
| 3 | **关节反馈DDS** | `rt/robot/driver/joint_states` 覆盖右臂 `7/7` 关节 |
| 4 | **灵巧手SDK** | `Revo2Client` 初始化成功，且 `rt/robot/tool_control/tool_states` 回读 `enable_state == 1` |
| 5 | **上肢控制DDS** | `rt/robot/t4_balance/upper_body_target` 原生发布器就绪且匹配订阅者 `> 0` |
| 6 | **TF(末端HR)** | `HandTransformClient` 成功获取新鲜的 `torso_link -> HR` 位姿 |
| 7 | **TF(肩参考)** | `HandTransformClient` 成功获取新鲜的 `torso_link -> right_shoulder_roll_link` 位姿 |
| 8 | **Detect RPC** | `HandSkillClient.DetectObjects` RPC 在超时内正常返回 |
| 9 | **IK RPC** | `HandSkillClient.Solve` 对当前 `HR` 位姿逆解成功（`reachable=True` 且返回 7 关节角） |

---

## 运行抓取

### 现场安全确认

触发实机运动前，请务必确认：
1. `--check-sdk` 已输出 `9/9 项通过`；
2. 双臂处于标定 HOME 位、右手已使能且为空手状态；
3. 工作空间已清空，且没有其他节点同时向 `rt/robot/t4_balance/upper_body_target` 发布指令。

### 启动命令

```bash
ALLOW_UNVALIDATED_MOTION=1 /usr/bin/python3 -m grasp_demo --object orange
```

- **常用 CLI 参数**：
  - `--object NAME`：目标物体类别名（默认 `orange`）。
  - `--camera-frame FRAME`：校验检测结果使用的相机光学帧（例如 `camera_real_link`）。
  - `--sdk-dir PATH`：显式指定 `zv_robot_sdk` 根目录或 `current` 目录。
  - `--domain-id ID` / `--dds-uri URI` / `--network-interface IFACE`：覆盖 DDS 域、XML 配置或网卡名。
  - `--check-timeout SEC`：`--check-sdk` 等待 DDS 反馈的超时秒数（默认 `3.0`）。
- **退出码含义**：`0` 表示反馈确认持物并安全回到 HOME；`1` 表示执行失败或校验未通过；`130` 表示操作员中断（`Ctrl+C` / `SIGTERM`）。

### 手动启动支撑节点（可选）

若未启用 `systemd` 自启动，也可在 3 个独立终端手动拉起后台支撑节点：

```bash
source setup_hand_ws.sh && ros2 launch hand_tf_bringup tf_bringup.launch.py
source setup_hand_ws.sh && ros2 run t4_ik_bench arm_ik_service --ros-args -p trajectory_step:=10.0 -p timeout_sec:=0.3
bash yolo/run_yolo_obb.sh
```

---

## 通信架构与 ROS 2 共存说明

| 能力模块 | 通信实现 |
| :--- | :--- |
| **物体检测（Detect）** | `zv_robot_sdk` `HandSkillClient.DetectObjects`（RPC，经 `zv_api` 对接 YOLO 节点） |
| **右臂逆解（IK）** | `zv_robot_sdk` `HandSkillClient.Solve`（RPC，经 `zv_api` 对接 `t4_ik_bench` 话题接口） |
| **TF / FK 查询** | `zv_robot_sdk` `HandTransformClient.LookupTransform`（底层 DDS 订阅 `rt/hand_tf/tf` & `tf_static`） |
| **右臂关节反馈** | `zv_robot_sdk` `ChannelSubscriber_JointStates_`（DDS `rt/robot/driver/joint_states`） |
| **灵巧手控制与回读** | `zv_robot_sdk` `Revo2Client.SetPositions`（指令下发）/ `ChannelSubscriber_ToolStates_`（回读 `rt/robot/tool_control/tool_states`，保留 `enable_state == 1` 与帧时间戳） |
| **上肢目标下发（纯 DDS）** | `zv_robot_sdk` 原生 `ChannelPublisher_Float64MultiArray_`（`Float64MultiArray_` 直接发布 `rt/robot/t4_balance/upper_body_target`） |

`zv_robot_sdk_python` 与 `libzv_robot_sdk.so` 均写入了优先于 `LD_LIBRARY_PATH` 的 `DT_RPATH`，且客户端零 `rclpy` 导入；因此在已加载 `/opt/ros/humble/setup.bash` 的默认终端中也会优先链接 SDK 自带 `libddsc.so.0`，不会与后台 ROS 2 支撑服务发生 CycloneDDS 符号冲突。

---

## 常见问题、修改后编译规则与离线单测

### 常见排障

1. **新克隆或移动工作目录后未构建，导致支撑服务反复重启（TF / Detect / IK 全超时）**
   - `grasp-demo-tf` / `ik` / `yolo` 启动时会加载 `install/local_setup.bash`。请执行 `bash ./install_hand_ws.sh --skip-apt` 重建工作空间后重启三项服务。
2. **刚重启支撑服务立刻自检报错**
   - `grasp-demo-tf` 需等待首帧 `/joint_states`，`grasp-demo-yolo` 需加载 PyTorch 与模型权重；请等待 **10–15 秒** 后再运行 `--check-sdk`。
3. **`IK RPC` 报 `code=-6 Hand skill result timed out`**
   - `zv_api`（`zvmw >= 0.0.145`）通过 `/ik/right_hand_pose/target`（`PoseStamped`）与 `/ik/right_hand_pose/result`（`t4_ik_bench/msg/ArmIkResult`）调用 IK。可用 `ros2 topic info /ik/right_hand_pose/target` 核对 `Subscription count` 是否为 `1`，确认当前运行的 `t4_ik_bench` 已包含并编译了 `ArmIkResult.msg`。

### 修改代码后是否需要重新编译

- **修改客户端与视觉 Python 代码**（`grasp_demo/*.py`、`scripts/catch_lib/*.py`、`yolo/yolo_obb_ros2.py`）：**无需编译**，直接运行即可（修改 `yolo_obb_ros2.py` 后需重启 `grasp-demo-yolo`）。
- **修改 `src/` 下 ROS 2 包或 `interfaces/`**：需增量重编对应包并重启服务，例如：
  ```bash
  source setup_hand_ws.sh --underlay-only
  colcon build --base-paths src --packages-select t4_ik_bench --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
  ```

### 离线单元测试

仓库内置 8 项离线单元测试（含 AST 级零 ROS 2 导入静态审计），不依赖真机、ROS 2 或真实 SDK 即可运行：

```bash
python3 -B -m unittest discover -s tests -v
```
