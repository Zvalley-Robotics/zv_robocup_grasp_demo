#!/usr/bin/env bash
set -e

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -z "${YOLO_PYTHON:-}" ]]; then
    conda_root="${CONDA_ROOT:-$HOME/miniforge3}"
    conda_env="${YOLO_CONDA_ENV:-yolo_obb_gpu}"
    if ! declare -F conda >/dev/null; then
        conda_setup="$conda_root/etc/profile.d/conda.sh"
        if [[ ! -r "$conda_setup" ]]; then
            echo "[YOLO] 缺少 Conda 初始化脚本 $conda_setup，请检查 CONDA_ROOT 或设置 YOLO_PYTHON。" >&2
            exit 1
        fi
        source "$conda_setup"
    fi
    if [[ "$conda_env" == yolo_obb_gpu && -d "$conda_root/envs/$conda_env" ]]; then
        conda_env="$conda_root/envs/$conda_env"
    fi
    conda activate "$conda_env"
fi

source "$workspace_dir/setup_hand_ws.sh"
export PYTHONNOUSERSITE=1
python="${YOLO_PYTHON:-python3}"
if [[ "${1:-}" == --check-env ]]; then
    if [[ "$#" -ne 1 ]]; then
        echo "[YOLO] --check-env 不接受其他参数。" >&2
        exit 2
    fi
    exec "$python" - <<'PY'
import cv2
import numpy
import rclpy
import torch
import torchvision
from ultralytics import YOLO
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage

if not torch.cuda.is_available():
    raise SystemExit('[YOLO] PyTorch 无法使用 CUDA，请检查 JetPack、CUDA 与 cuDSS。')
print(f'[YOLO] 已通过环境检查：{torch.cuda.get_device_name(0)}，CUDA {torch.version.cuda}')
PY
fi
exec "$python" -u "$workspace_dir/yolo/yolo_obb_ros2.py" "$@"
