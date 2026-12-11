#!/usr/bin/env bash
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
case "${1:-}" in
    tf)
        source ./setup_hand_ws.sh
        args=(driver_wait_timeout_sec:=30.0)
        if [[ -n "${GRASP_DEMO_URDF:-}" ]]; then args+=("urdf:=$GRASP_DEMO_URDF"); fi
        exec ros2 launch hand_tf_bringup tf_bringup.launch.py "${args[@]}"
        ;;
    ik)
        source ./setup_hand_ws.sh
        ros2 run hand_tf_bringup wait_for_topic --ros-args \
            -p topic:=/joint_states -p timeout_sec:=30.0 -p require_publisher:=true
        args=(-p trajectory_step:=10.0 -p timeout_sec:=0.3)
        if [[ -n "${GRASP_DEMO_URDF:-}" ]]; then args+=(-p "urdf:=$GRASP_DEMO_URDF"); fi
        if [[ -n "${GRASP_DEMO_IK_SRDF:-}" ]]; then args+=(-p "srdf:=$GRASP_DEMO_IK_SRDF"); fi
        exec ros2 run t4_ik_bench arm_ik_service --ros-args "${args[@]}"
        ;;
    yolo) exec bash yolo/run_yolo_obb.sh ;;
    *) echo '用法: bash scripts/run_grasp_node.sh {tf|ik|yolo}' >&2; exit 2 ;;
esac
