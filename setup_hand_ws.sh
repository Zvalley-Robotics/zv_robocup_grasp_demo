#!/usr/bin/env bash
# Source with --sdk-only (optional DDS env), --ros-only, --underlay-only, or no arguments.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo "请用 source setup_hand_ws.sh 加载环境。" >&2
    exit 1
fi

_grasp_demo_load_dds_env() {
    local workspace="$1"
    local env_file="/etc/robot/ros.env"
    local key value
    if [[ -r "$env_file" ]]; then
        while IFS='=' read -r key value || [[ -n "$key" ]]; do
            case "$key" in
                ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI|ROS_LOCALHOST_ONLY)
                    [[ -n "${!key+x}" ]] && continue
                    value="${value%$'\r'}"
                    case "$value" in
                        \"*\"|\'*\') value="${value:1:-1}" ;;
                    esac
                    export "$key=$value"
                    ;;
            esac
        done < "$env_file"
    fi

    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-100}"
    export ZV_DDS_DOMAIN_ID="${ZV_DDS_DOMAIN_ID:-$ROS_DOMAIN_ID}"
    export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$workspace/config/cyclonedds_open_network.xml}"
}

_grasp_demo_setup() {
    local workspace ros_setup vendor
    workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)" || return 1

    if [[ "${1:-}" == "--sdk-only" ]]; then
        _grasp_demo_load_dds_env "$workspace"
        if [[ -z "${ZV_ROBOT_SDK_DIR:-}" ]]; then
            if [[ -d "$HOME/zv_robot_sdk/current" ]]; then
                export ZV_ROBOT_SDK_DIR="$HOME/zv_robot_sdk/current"
            elif [[ -d "$HOME/zv_robot_sdk" ]]; then
                export ZV_ROBOT_SDK_DIR="$HOME/zv_robot_sdk"
            fi
        fi
        return 0
    fi

    ros_setup="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
    vendor="${ZL_ROBOT_UNDERLAY:-}"

    if [[ ! -r "$ros_setup" ]]; then
        echo "找不到 ROS 2 Humble 环境 $ros_setup。" >&2
        return 1
    fi
    source "$ros_setup" || return 1
    if [[ "${1:-}" == --ros-only ]]; then
        return 0
    fi

    if [[ -z "$vendor" && -r "$workspace/.robot_interfaces/underlay" ]]; then
        IFS= read -r vendor < "$workspace/.robot_interfaces/underlay" || return 1
    fi
    if [[ -z "$vendor" ]]; then
        vendor="$HOME/robotcup_combine/third_party/zl_interfaces/install"
        if [[ ! -r "$vendor/setup.bash" ]]; then
            vendor="$workspace/.robot_interfaces/install"
        fi
    fi
    if [[ ! -r "$vendor/setup.bash" ]]; then
        echo "找不到机器人接口环境 $vendor/setup.bash，请运行 bash ./install_hand_ws.sh 或设置 ZL_ROBOT_UNDERLAY。" >&2
        return 1
    fi
    source "$vendor/setup.bash" || return 1

    if [[ "${1:-}" == --underlay-only ]]; then
        return 0
    fi
    if [[ ! -r "$workspace/install/local_setup.bash" ]]; then
        echo "找不到本工作空间的 install/local_setup.bash，请先执行 README 中的 colcon build。" >&2
        return 1
    fi
    source "$workspace/install/local_setup.bash" || return 1

    _grasp_demo_load_dds_env "$workspace"
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
}

_grasp_demo_setup "$@"
