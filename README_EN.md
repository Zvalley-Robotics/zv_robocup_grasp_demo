# ZV RoboCup Grasp Demo

[中文](README.md) | English

A single-round right-arm RoboCup grasping demo for the **Z01** humanoid robot: detects a target object, plans and executes a top-down right-arm grasp, and returns the arm holding the object to the calibrated HOME pose before exiting (default target object: `orange`).

The grasp client (`grasp_demo/` and `scripts/catch_lib/`) is built 100% in pure Python on top of [zv_robot_sdk](https://github.com/Zvalley-Robotics/zv_robot_sdk) (DDS + RPC) with **zero `rclpy` runtime dependencies and zero client-side C++ wrappers**. It runs directly in a standard terminal where ROS 2 Humble is already sourced, without requiring an isolated shell.

## Target Environment

- **OS / ROS**: Ubuntu 22.04 + ROS 2 Humble
- **SDK & Middleware**: `zv_robot_sdk >= 1.0.22` (with native Python bindings for `ChannelPublisher_Float64MultiArray_`, `Float64MultiArray_`, and `Revo2Client`), `zvmw >= 0.0.145`
- **Vision Inference**: JetPack 6 / CUDA 12.6 (object and hand YOLO-OBB weights are bundled in the repository)

---

## Repository Structure & Core Modules

```text
zv_robocup_grasp_demo/
├── grasp_demo/                    # Pure-Python grasp client state machine and CLI
│   ├── __main__.py                # CLI entry point, --check-ik, and 9-point --check-sdk self-check
│   ├── controller.py              # GraspDemoController state machine and abort/cleanup handlers
│   ├── perception.py              # HandSkillClient.DetectObjects calls and TF transform to torso_link
│   ├── planning.py                # Top-down grasp pose generation and HandSkillClient.Solve IK checks
│   ├── execution.py               # Arm raise, approach/descend/close/lift, empty-grasp probe, return HOME
│   └── errors.py                  # GraspAbort / GraspRetry control-flow exceptions
├── scripts/
│   ├── catch_lib/                 # Low-level pure-DDS motion control, hand control, and feedforward library
│   │   ├── sdk_bridge.py          # zv_robot_sdk discovery, ros.env fallback, CycloneDDS init & exit guard
│   │   ├── arm_command.py         # UpperBodyCommandMixin (14-DoF upper_body_target command publisher)
│   │   ├── catch_base.py          # BaseActionController (joint/hand feedback, IK/TF, human-hand freeze box)
│   │   ├── joint_map.py           # Right-arm 7-joint ordering, URDF aliases, and HOME joint angles
│   │   ├── trim_motion.py         # Table-based feedforward joint residual trim and empty-grasp probing
│   │   └── trim_table.py          # Persistent stage/approach feedforward cache (~/.cache/hand_ws/z01_trim_ff.json)
│   └── run_grasp_node.sh          # Unified launcher script for systemd user services
├── src/                           # Background ROS 2 support packages (decoupled via zv_api / DDS)
│   ├── hand_tf_bringup/           # Z01 URDF assets, robot_state_publisher, and hand_tf broadcaster
│   ├── hand_ankle_transform/      # Hand-to-ankle coordinate transform support package
│   └── t4_ik_bench/               # Topic-based MoveIt IK service (ArmIkResult.msg) and SRDF configs
├── interfaces/robot_interfaces/   # Fallback ROS 2 interface definitions built locally if not in underlay
├── yolo/                          # YOLO-OBB object & human-hand detector node, scripts, and weights
│   ├── yolo_obb_ros2.py
│   ├── install_yolo_env.sh
│   ├── run_yolo_obb.sh
│   └── weights/
├── config/
│   └── cyclonedds_open_network.xml # Default CycloneDDS XML configuration
├── tests/
│   └── test_sdk_grasp_demo.py     # Offline unit tests and AST-based zero-ROS-2 static dependency audit
├── install_hand_ws.sh             # One-shot installer, ROS 2 support workspace builder, and systemd setup
└── setup_hand_ws.sh               # ROS 2 support workspace and DDS environment setup script
```

---

## Installation & Deployment

### Prerequisites

1. Robot base motion control, joint drivers, right dexterous hand driver, head RGB-D camera, and `zv_api_node` (`zvmw >= 0.0.145`) are running.
2. `~/zv_robot_sdk/current` (`>= 1.0.22`) is installed, along with ROS 2 Humble apt repositories and JetPack 6 / CUDA 12.6.

### Clone & Install

Using the non-root robot user account, clone the repository and run the installer. It installs required system dependencies, builds the `src/` TF/IK support packages, checks the YOLO environment, and registers three `systemd` user services (the pure-Python client itself requires no compilation):

```bash
git clone https://github.com/Zvalley-Robotics/zv_robocup_grasp_demo.git ~/zv_robocup_grasp_demo
cd ~/zv_robocup_grasp_demo
bash ./install_hand_ws.sh --with-autostart
```

- **Common installer flags**:
  - `--skip-apt`: Skip `apt-get` installation and reuse existing system packages (recommended for routine rebuilds).
  - `--urdf PATH` / `--ik-srdf PATH`: Override the robot URDF/SRDF used by background services (defaults to the bundled `Z01_edm_radar_head_v2` URDF and `z01_edm_radar_head.srdf`).
  - Omit `--with-autostart`: Build the ROS 2 support packages and verify dependencies without registering `systemd` services.

### Missing dependencies in an existing YOLO environment

After TF and IK build successfully, run `bash yolo/install_yolo_env.sh` from the repository root to repair the vision environment alone. For the default environment at `${CONDA_ROOT:-$HOME/miniforge3}/envs/yolo_obb_gpu`, the installer runs `pip check` without the user site or inherited `PYTHONPATH`. It pins installed versions during repair, fills in missing dependencies declared by the installed Torch, torchvision and Ultralytics packages, and checks `typing_extensions`. It then loads the ROS workspace to verify YOLO imports and CUDA availability.

If a core package is missing, versions conflict or CUDA is unavailable, follow the reported error. Repair preserves the existing Jetson PyTorch build. With `YOLO_PYTHON` or a non-default `YOLO_CONDA_ENV`, the installer only runs the runtime check. Standalone repair does not register or restart services. If initial setup stopped at the vision check, run `bash ./install_hand_ws.sh --with-autostart --skip-apt` after repair to finish service registration.

### Managing Support Services

With `--with-autostart`, three user-level units are enabled: `grasp-demo-tf`, `grasp-demo-ik`, and `grasp-demo-yolo`. **Wait 10–15 seconds after restarting** (for `grasp-demo-tf` to receive the first `/joint_states` frame and `grasp-demo-yolo` to load PyTorch and model weights) before running self-checks or grasping:

```bash
systemctl --user restart grasp-demo-tf grasp-demo-ik grasp-demo-yolo
systemctl --user status grasp-demo-tf grasp-demo-ik grasp-demo-yolo
journalctl --user -u grasp-demo-tf -u grasp-demo-ik -u grasp-demo-yolo -n 50
```

---

## Motion-Free Full-Stack Self-Check

Once the support services are ready, run the following in a **default terminal** (no extra `source` or isolated shell required; the client auto-detects `~/zv_robot_sdk/current` and resolves DDS settings from CLI flags, environment variables, `/etc/robot/ros.env`, or default domain `100`):

```bash
/usr/bin/python3 -m grasp_demo --check-ik
/usr/bin/python3 -m grasp_demo --check-sdk
```

`--check-sdk` is strictly read-only (no robot motion) and validates **9 checks**, exiting with `0` when all pass (`9/9 项通过`):

| # | Check | Verification Target & Pass Criteria |
| :--- | :--- | :--- |
| 1 | **SDK加载 (SDK Import)** | Imports `zv_robot_sdk_python` cleanly |
| 2 | **DDS初始化 (DDS Init)** | Initializes `ChannelFactory` with target `domain_id` and `CYCLONEDDS_URI` |
| 3 | **关节反馈DDS (Joint States)** | `rt/robot/driver/joint_states` covers all `7/7` right-arm joints |
| 4 | **灵巧手SDK (Hand SDK)** | `Revo2Client` initializes and `rt/robot/tool_control/tool_states` reports `enable_state == 1` |
| 5 | **上肢控制DDS (Upper Body)** | Native `rt/robot/t4_balance/upper_body_target` publisher has matched subscribers `> 0` |
| 6 | **TF(末端HR)** | `HandTransformClient` returns a fresh `torso_link -> HR` transform |
| 7 | **TF(肩参考)** | `HandTransformClient` returns a fresh `torso_link -> right_shoulder_roll_link` transform |
| 8 | **Detect RPC** | `HandSkillClient.DetectObjects` RPC responds within timeout |
| 9 | **IK RPC** | `HandSkillClient.Solve` succeeds for the current `HR` pose (`reachable=True`, 7 joints) |

---

## Running a Grasp

### Pre-Flight Safety Checklist

Before triggering live robot motion, verify:
1. `--check-sdk` passes `9/9`;
2. Both arms are at the calibrated HOME pose, and the right hand is enabled and empty;
3. The workspace is clear and no other node is publishing to `rt/robot/t4_balance/upper_body_target`.

### Launch Command

```bash
ALLOW_UNVALIDATED_MOTION=1 /usr/bin/python3 -m grasp_demo --object orange
```

- **Common CLI options**:
  - `--object NAME`: Target object class name (default `orange`).
  - `--camera-frame FRAME`: Expected camera optical frame for detections (e.g., `camera_real_link`).
  - `--sdk-dir PATH`: Explicit path to the `zv_robot_sdk` root or `current` directory.
  - `--domain-id ID` / `--dds-uri URI` / `--network-interface IFACE`: Override DDS domain ID, XML URI, or network interface.
  - `--check-timeout SEC`: DDS feedback wait timeout for `--check-sdk` (default `3.0`).
- **Exit codes**: `0` = object grasped (confirmed by finger feedback) and returned to HOME; `1` = failure or pre-check rejection; `130` = aborted by operator (`Ctrl+C` / `SIGTERM`).

### Manual Support Launch (Optional)

Without `systemd` autostart, start the three background support nodes in separate terminals:

```bash
source setup_hand_ws.sh && ros2 launch hand_tf_bringup tf_bringup.launch.py
source setup_hand_ws.sh && ros2 run t4_ik_bench arm_ik_service --ros-args -p trajectory_step:=10.0 -p timeout_sec:=0.3
bash yolo/run_yolo_obb.sh
```

---

## Communication Architecture & ROS 2 Coexistence

| Capability | Transport / Interface |
| :--- | :--- |
| **Object Detection** | `zv_robot_sdk` `HandSkillClient.DetectObjects` (RPC via `zv_api` to YOLO node) |
| **Right-Arm IK** | `zv_robot_sdk` `HandSkillClient.Solve` (RPC via `zv_api` to `t4_ik_bench` topic interface) |
| **TF / FK Lookup** | `zv_robot_sdk` `HandTransformClient.LookupTransform` (DDS `rt/hand_tf/tf` & `tf_static`) |
| **Right-Arm Joint Feedback** | `zv_robot_sdk` `ChannelSubscriber_JointStates_` (DDS `rt/robot/driver/joint_states`) |
| **Dexterous Hand Control & Feedback** | `zv_robot_sdk` `Revo2Client.SetPositions` (command) / `ChannelSubscriber_ToolStates_` (`rt/robot/tool_control/tool_states` for `enable_state == 1` & frame timestamps) |
| **Upper-Body Target (Pure DDS)** | `zv_robot_sdk` native `ChannelPublisher_Float64MultiArray_` (`Float64MultiArray_` on `rt/robot/t4_balance/upper_body_target`) |

Both `zv_robot_sdk_python` and `libzv_robot_sdk.so` embed `DT_RPATH` entries (taking precedence over `LD_LIBRARY_PATH`), and the client imports zero `rclpy` modules. As a result, it safely loads the SDK's bundled `libddsc.so.0` even in shells that already sourced `/opt/ros/humble/setup.bash`, coexisting cleanly with background ROS 2 nodes.

---

## Troubleshooting, Rebuild Rules & Offline Tests

### Common Troubleshooting

1. **Support services crash-loop after moving or freshly cloning the workspace (TF / Detect / IK all time out)**
   - `grasp-demo-tf`, `ik`, and `yolo` source `install/local_setup.bash` at startup. Run `bash ./install_hand_ws.sh --skip-apt` and restart the three services.
2. **`--check-sdk` fails immediately after restarting services**
   - `grasp-demo-tf` waits for the first `/joint_states` frame and `grasp-demo-yolo` needs time to load PyTorch and weights. Wait **10–15 seconds** before running `--check-sdk`.
3. **`IK RPC` fails with `code=-6 Hand skill result timed out`**
   - `zv_api` (`zvmw >= 0.0.145`) communicates with `t4_ik_bench` over `/ik/right_hand_pose/target` (`PoseStamped`) and `/ik/right_hand_pose/result` (`t4_ik_bench/msg/ArmIkResult`). Run `ros2 topic info /ik/right_hand_pose/target` to confirm `Subscription count` is `1` and verify `t4_ik_bench` was built with `ArmIkResult.msg`.

### When Recompilation Is Needed

- **Editing client or vision Python code** (`grasp_demo/*.py`, `scripts/catch_lib/*.py`, `yolo/yolo_obb_ros2.py`): **No compilation required** (restart `grasp-demo-yolo` if `yolo_obb_ros2.py` changed).
- **Editing ROS 2 packages under `src/` or `interfaces/`**: Rebuild the modified package and restart its service, e.g.:
  ```bash
  source setup_hand_ws.sh --underlay-only
  colcon build --base-paths src --packages-select t4_ik_bench --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
  ```

### Offline Unit Tests

The test suite includes 8 offline unit tests and an AST-based zero-ROS-2 dependency audit, runnable without a robot, ROS 2, or a live SDK installation:

```bash
python3 -B -m unittest discover -s tests -v
```
