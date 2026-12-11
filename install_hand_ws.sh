#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
用法: ./install_hand_ws.sh [--with-autostart] [--skip-apt] [--urdf PATH] [--ik-srdf PATH]
      ./install_hand_ws.sh --repair-ik
安装 ROS 2 Humble 和视觉依赖，构建比赛抓取工作空间。
  --with-autostart  安装并启动 TF、IK 和 YOLO 的 systemd 用户服务，启用开机自启动
  --skip-apt        复用已安装的系统依赖
  --repair-ik       复用已安装的依赖，仅重建并验证 IK 接口和节点
  --urdf PATH       TF 和 IK 共用的机器人模型（用于自启动服务）
  --ik-srdf PATH    IK 语义模型（用于自启动服务）
EOF
}

fail() {
    printf '[安装失败] %s\n' "$*" >&2
    exit 1
}

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$workspace"
autostart=false
skip_apt=false
repair_ik=false
urdf=
srdf=
while (($#)); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --with-autostart) autostart=true ;;
        --skip-apt) skip_apt=true ;;
        --repair-ik) repair_ik=true ;;
        --urdf|--ik-srdf|--urdf=*|--ik-srdf=*)
            option="${1%%=*}"
            if [[ "$1" == *=* ]]; then
                value="${1#*=}"
            else
                value="${2:-}"
                shift
            fi
            [[ -n "$value" && "$value" != --* ]] || fail "$option 需要文件路径。"
            if [[ "$option" == --urdf ]]; then urdf="$value"; else srdf="$value"; fi
            ;;
        *) fail "未知参数 $1，使用 --help 查看用法。" ;;
    esac
    shift
done

[[ "$EUID" != 0 ]] || fail '请使用比赛机上的普通机器人账号运行脚本。'
vendor="${ZL_ROBOT_UNDERLAY:-}"
if [[ -n "$vendor" && ! -r "$vendor/setup.bash" ]]; then
    fail "找不到显式指定的 $vendor/setup.bash，请检查 ZL_ROBOT_UNDERLAY。"
fi

system_ros_env() {
    # The installer may be invoked from the team's ik_controller Conda shell.
    unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
    export PATH="/usr/bin:/bin:$PATH" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
    source ./setup_hand_ws.sh "$@"
}

check_ik_bindings() {
    /usr/bin/python3 - "$workspace/install" <<'PY'
import sys
from pathlib import Path

from rosidl_generator_py import import_type_support
from t4_ik_bench import srv
from t4_ik_bench.srv import ArmIk

module = Path(srv.__file__).absolute()
if not module.is_relative_to(Path(sys.argv[1]).absolute()):
    sys.exit(f'ArmIk 从其他工作空间加载：{module}')
import_type_support('t4_ik_bench')
print(f'[检查] {ArmIk.__name__} Python 接口：{module}')
PY
}

exec 9< "$workspace"
flock -n 9 || fail '该工作空间已有安装任务在运行。'

if "$repair_ik"; then
    if "$autostart" || [[ -n "$urdf" || -n "$srdf" ]]; then
        fail '--repair-ik 单独使用。'
    fi
    layout_args=()
    if [[ -r install/.colcon_install_layout && "$(< install/.colcon_install_layout)" == merged ]]; then
        layout_args+=(--merge-install)
    fi
    echo '[修复] 使用系统 Python 重新生成 ArmIk 接口'
    (
        system_ros_env --underlay-only
        colcon build --base-paths src --packages-select t4_ik_bench "${layout_args[@]}" \
            --cmake-clean-cache --cmake-force-configure \
            --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
    )
    (
        system_ros_env
        check_ik_bindings
    )
    echo '[完成] IK 接口已通过导入检查，可重新加载 setup_hand_ws.sh。'
    exit 0
fi

default_urdf=src/hand_tf_bringup/description/Z01_edm_radar_head_v2/urdf/Z01_edm_radar_head.urdf
default_srdf=src/t4_ik_bench/config/z01_edm_radar_head.srdf
if [[ -n "$urdf" || -n "$srdf" ]]; then
    "$autostart" || fail '--urdf 和 --ik-srdf 与 --with-autostart 一起使用。'
fi
if [[ "$srdf" == grasp_demo/z01_edm_radar_head.srdf && ! -e "$srdf" ]]; then
    srdf="$default_srdf"
fi
[[ -f "${urdf:-$default_urdf}" && -r "${urdf:-$default_urdf}" ]] || fail "URDF 文件不可读：${urdf:-$default_urdf}"
[[ -f "${srdf:-$default_srdf}" && -r "${srdf:-$default_srdf}" ]] || fail "SRDF 文件不可读：${srdf:-$default_srdf}"
export GRASP_DEMO_URDF="$(realpath -e -- "${urdf:-$default_urdf}")"
export GRASP_DEMO_IK_SRDF="$(realpath -e -- "${srdf:-$default_srdf}")"
/usr/bin/python3 -I - "$GRASP_DEMO_URDF" "$GRASP_DEMO_IK_SRDF" <<'PY'
import sys
import xml.etree.ElementTree as ET

urdf, srdf = (ET.parse(path).getroot() for path in sys.argv[1:])
if urdf.tag != 'robot' or srdf.tag != 'robot' or urdf.get('name') != srdf.get('name'):
    sys.exit('URDF 与 SRDF 必须使用同一个机器人名称。')
links = {link.get('name') for link in urdf.findall('link')}
required_links = {'torso_link', 'HR', 'camera_real_link', 'right_shoulder_roll_link', 'right_elbow_link'}
if not required_links <= links or srdf.find("group[@name='right_hand']") is None:
    sys.exit('模型缺少抓取所需的坐标帧或 SRDF right_hand 规划组。')
PY

check_legacy_units() {
    local scope unit enabled
    local -a manager conflicts=()
    for scope in user system; do
        manager=(systemctl "--$scope")
        for unit in zl_robot_tf.service arm_ik.service yolo-obb.service robocup-catch.service; do
            enabled="$("${manager[@]}" is-enabled "$unit" 2>/dev/null || true)"
            if "${manager[@]}" is-active --quiet "$unit" || [[ "$enabled" == enabled || "$enabled" == enabled-runtime ]]; then
                conflicts+=("$scope/$unit")
            fi
        done
    done
    ((${#conflicts[@]} == 0)) || fail "检测到已启用或正在运行的旧服务：${conflicts[*]}。请先完成现场服务切换再执行安装。"
}

if "$autostart"; then
    systemctl --user show-environment >/dev/null || fail '无法连接 systemd 用户会话，请用比赛机账号登录后重试。'
    check_legacy_units
fi

if ! "$skip_apt"; then
    source /etc/os-release
    [[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]] || fail '自动安装 apt 依赖要求 Ubuntu 22.04，已配置依赖的机器可用 --skip-apt。'
    echo '[安装] ROS 2 Humble 和构建依赖'
    sudo apt-get update
    apt-cache show ros-humble-ros-base >/dev/null 2>&1 || fail 'apt 找不到 ROS 2 Humble，请先配置比赛机的 ROS 2 apt 软件源。'
    sudo apt-get install -y --no-install-recommends \
        ros-humble-ros-base ros-humble-ros2launch ros-humble-robot-state-publisher \
        ros-humble-rmw-cyclonedds-cpp ros-humble-moveit-ros-planning \
        ros-humble-moveit-kinematics ros-humble-rosidl-default-generators \
        python3-colcon-common-extensions python3-numpy python3-scipy \
        build-essential libeigen3-dev liburdfdom-dev curl ca-certificates
fi

find_active_underlay() {
    local prefix parent
    local -a prefixes
    IFS=: read -r -a prefixes <<< "${AMENT_PREFIX_PATH:-}"
    for prefix in "${prefixes[@]}"; do
        [[ "$prefix" = /* && "$prefix" != "$workspace/"* ]] || continue
        [[ -f "$prefix/share/ament_index/resource_index/packages/robot_interfaces" &&
           -r "$prefix/share/robot_interfaces/cmake/robot_interfacesConfig.cmake" ]] || continue
        if [[ -r "$prefix/setup.bash" ]]; then
            printf '%s\n' "$prefix"
            return
        fi
        parent="${prefix%/*}"
        if [[ "${prefix##*/}" == robot_interfaces && -r "$parent/setup.bash" ]]; then
            printf '%s\n' "$parent"
            return
        fi
    done
}

if [[ -z "$vendor" ]]; then
    vendor="$(find_active_underlay)"
    if [[ -z "$vendor" && -r .robot_interfaces/underlay ]]; then
        IFS= read -r previous_vendor < .robot_interfaces/underlay
        if [[ "$previous_vendor" != "$workspace/.robot_interfaces/install" &&
              -r "$previous_vendor/setup.bash" ]]; then
            vendor="$previous_vendor"
        fi
    fi
    default_vendor="$HOME/robotcup_combine/third_party/zl_interfaces/install"
    if [[ -z "$vendor" && -r "$default_vendor/setup.bash" ]]; then
        vendor="$default_vendor"
    fi
fi

if [[ -z "$vendor" ]]; then
    echo '[安装] 构建随部署包提供的 robot_interfaces 消息'
    (
        system_ros_env --ros-only
        colcon --log-base .robot_interfaces/log build --base-paths interfaces \
            --build-base .robot_interfaces/build --install-base .robot_interfaces/install \
            --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
    )
    vendor="$workspace/.robot_interfaces/install"
else
    printf '[安装] 使用机器人接口 %s\n' "$vendor"
fi
export ZL_ROBOT_UNDERLAY="$(realpath -e -- "$vendor")"

echo '[安装] 构建 TF 和 IK 工作空间'
(
    system_ros_env --underlay-only
    colcon build --base-paths src --cmake-clean-cache \
        --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
)
(
    system_ros_env
    check_ik_bindings
    /usr/bin/python3 -c \
        'import numpy, scipy, rclpy, tf2_ros; from robot_interfaces.msg import JointStates, ToolCmd, ToolControl, ToolStates; from rosidl_generator_py import import_type_support; import_type_support("robot_interfaces")'
)
mkdir -p .robot_interfaces
printf '%s\n' "$ZL_ROBOT_UNDERLAY" > .robot_interfaces/underlay.tmp
mv -f .robot_interfaces/underlay.tmp .robot_interfaces/underlay

echo '[安装] 检查视觉推理环境'
bash yolo/install_yolo_env.sh

if ! "$autostart"; then
    echo '[完成] 构建和依赖检查通过。手动启动方式见 README.md。'
    exit 0
fi

# 单元中的路径和环境值按 systemd 语法编码，支持空格、反斜杠和字面百分号。
quote_unit_value() {
    local value="$1"
    [[ "$value" != *$'\n'* && "$value" != *$'\r'* ]] || fail '服务配置中不能包含换行符。'
    value="${value//\\/\\\\}"
    value="${value//\"/\\\"}"
    value="${value//%/%%}"
    printf '"%s"' "$value"
}

write_unit() {
    local role="$1" description="$2" key quoted
    printf '[Unit]\nDescription=%s\n' "$description"
    if [[ "$role" == ik ]]; then
        printf 'Wants=grasp-demo-tf.service\nAfter=grasp-demo-tf.service\n'
    fi
    printf '\n[Service]\nType=simple\n'
    for key in ZL_ROBOT_UNDERLAY ROS_SETUP ROS_DOMAIN_ID RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_LOCALHOST_ONLY \
        GRASP_DEMO_URDF GRASP_DEMO_IK_SRDF CONDA_ROOT YOLO_CONDA_ENV YOLO_PYTHON YOLO_IN_COLOR; do
        if [[ -n "${!key}" ]]; then
            quoted="$(quote_unit_value "$key=${!key}")"
            printf 'Environment=%s\n' "$quoted"
        fi
    done
    quoted="$(quote_unit_value "$workspace/scripts/run_grasp_node.sh")"
    printf 'ExecStart=:/bin/bash %s %s\n' "$quoted" "$role"
    printf 'Restart=always\nRestartSec=5\n\n[Install]\nWantedBy=default.target\n'
}

check_legacy_units
unit_dir="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
mkdir -p -- "$unit_dir"
unit_staging="$(mktemp -d "$unit_dir/.grasp-demo.XXXXXXXX")"
units=(grasp-demo-tf.service grasp-demo-ik.service grasp-demo-yolo.service)
trap 'rm -f -- "$unit_staging"/grasp-demo-{tf,ik,yolo}.service; rmdir -- "$unit_staging"' EXIT
write_unit tf 'Grasp Demo Z01 joint feedback and TF' > "$unit_staging/${units[0]}"
write_unit ik 'Grasp Demo Z01 right-arm IK' > "$unit_staging/${units[1]}"
write_unit yolo 'Grasp Demo object and hand detection' > "$unit_staging/${units[2]}"

if [[ "$(loginctl show-user "$(id -u)" --property=Linger --value)" != yes ]]; then
    loginctl enable-linger "$(id -un)" || sudo loginctl enable-linger "$(id -un)"
fi
for unit in "${units[@]}"; do
    mv -f -- "$unit_staging/$unit" "$unit_dir/$unit"
done
systemctl --user daemon-reload
systemctl --user enable "${units[@]}"
systemctl --user restart "${units[@]}"
printf '[完成] 支撑服务已配置开机启动。查看状态：systemctl --user status %s\n' "${units[*]}"
