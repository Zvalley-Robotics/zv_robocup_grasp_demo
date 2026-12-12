#!/usr/bin/env bash
set -euo pipefail

yolo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
conda_root="${CONDA_ROOT:-$HOME/miniforge3}"
conda_bin="$conda_root/bin/conda"
env_prefix="$conda_root/envs/yolo_obb_gpu"
env_python="$env_prefix/bin/python"
env_pending="$conda_root/.grasp_demo_yolo_installing"
export PYTHONNOUSERSITE=1

fail() {
    echo "[YOLO] $*" >&2
    exit 1
}

# pip 只检查视觉环境。运行检查再由启动脚本加载 ROS 工作空间。
yolo_pip() {
    PYTHONPATH= "$env_python" -m pip "$@"
}

if [[ -n "${YOLO_PYTHON:-}" || "${YOLO_CONDA_ENV:-yolo_obb_gpu}" != yolo_obb_gpu ]]; then
    bash "$yolo_dir/run_yolo_obb.sh" --check-env || fail '指定的视觉环境检查失败，请修复该环境后重试。'
    echo '[YOLO] 复用指定的视觉环境。'
    exit 0
fi

tmp_dir="$(mktemp -d)"
trap 'rm -rf -- "$tmp_dir"' EXIT

if [[ ( -e "$env_prefix" || -L "$env_prefix" ) && ! -f "$env_pending" ]]; then
    [[ -x "$env_python" ]] || fail "找不到 ${env_python}，请检查已有环境或设置 YOLO_PYTHON。"
    if ! yolo_pip check || ! PYTHONPATH= "$env_python" -c 'import typing_extensions'; then
        # 只补缺包，避免解析依赖时替换 Jetson 专用 wheel 或升级已有的 NumPy。
        yolo_pip list --format=freeze > "$tmp_dir/constraints.txt"
        for package in torch torchvision ultralytics; do
            grep -qi "^$package==" "$tmp_dir/constraints.txt" || \
                fail "已有环境缺少 ${package}，请核对 Jetson 视觉环境，未自动重装。"
        done
        echo '[YOLO] 保留已安装的版本，补齐视觉依赖。'
        yolo_pip install --no-user --constraint "$tmp_dir/constraints.txt" \
            torch torchvision ultralytics typing-extensions || fail '无法在保留现有版本的情况下补齐依赖，请检查上方 pip 报错。'
        yolo_pip check
    fi
    bash "$yolo_dir/run_yolo_obb.sh" --check-env
    echo '[YOLO] 复用现有视觉环境。'
    exit 0
fi

# Conda 也可能将同名环境放在自定义的 envs_dirs 下。
if [[ ! -f "$env_pending" ]] && bash "$yolo_dir/run_yolo_obb.sh" --check-env; then
    echo '[YOLO] 复用现有视觉环境。'
    exit 0
fi

source /etc/os-release
if [[ "$(uname -m)" != aarch64 || "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 22.04 ]]; then
    fail '自动安装适用于 Ubuntu 22.04 aarch64 Jetson，请指定已配置的 YOLO_PYTHON。'
fi
if ! grep -qs '^# R36' /etc/nv_tegra_release; then
    l4t_version="$(dpkg-query -W -f='${Version}' nvidia-l4t-core 2>/dev/null || true)"
    [[ "$l4t_version" == 36.* ]] || fail '未检测到 JetPack 6。请使用已安装 CUDA 12.6 的机器人系统。'
fi

download_verified() {
    local url="$1" path="$2" checksum="$3"
    curl --fail --location --retry 3 --connect-timeout 20 --output "$path" "$url" || return 1
    printf '%s  %s\n' "$checksum" "$path" | sha256sum -c -
}

miniforge_pending="${conda_root}.grasp_demo_installing"
if [[ ! -x "$conda_bin" || ! -r "$conda_root/etc/profile.d/conda.sh" ]] || ! "$conda_bin" --version; then
    miniforge_args=(-b -p "$conda_root")
    if [[ -e "$conda_root" || -L "$conda_root" ]]; then
        [[ -f "$miniforge_pending" ]] || fail "已有 $conda_root 目录，请检查 Conda 安装或更改 CONDA_ROOT。"
        miniforge_args+=(-u)
    fi
    miniforge_version=26.9.4-2
    package="Miniforge3-$miniforge_version-Linux-aarch64.sh"
    checksum=1adf18b530e4ffb00886ce6d5bd2eb1fa6311d2f14709b13bd154d8cd98d94c8
    download_verified "https://mirrors.tuna.tsinghua.edu.cn/github-release/conda-forge/miniforge/LatestRelease/$package" \
        "$tmp_dir/$package" "$checksum" || \
        download_verified "https://github.com/conda-forge/miniforge/releases/download/$miniforge_version/$package" \
            "$tmp_dir/$package" "$checksum"
    mkdir -p -- "$(dirname -- "$conda_root")"
    touch "$miniforge_pending"
    bash "$tmp_dir/$package" "${miniforge_args[@]}"
fi
rm -f -- "$miniforge_pending"

package_manager="$conda_root/bin/mamba"
[[ -x "$package_manager" ]] || package_manager="$conda_bin"
python_version="$(/usr/bin/python3 -c 'import platform; print(platform.python_version())')"
touch "$env_pending"
action=create
[[ ! -f "$env_prefix/conda-meta/history" ]] || action=install
"$package_manager" "$action" -y --prefix "$env_prefix" --override-channels -c conda-forge \
    "python=$python_version" 'numpy=1.26.4' 'opencv=4.13.0' 'mako=1.4.1' pip

yolo_pip install --no-user --index-url https://pypi.jetson-ai-lab.io/jp6/cu126/+simple/ \
    'torch==2.11.0' 'torchvision==0.26.0'
printf '%s\n' 'numpy==1.26.4' 'torch==2.11.0' 'torchvision==0.26.0' > "$tmp_dir/constraints.txt"
yolo_pip install --no-user --constraint "$tmp_dir/constraints.txt" 'ultralytics==8.4.137' typing-extensions
yolo_pip check

cudss_rel_dir=usr/lib/aarch64-linux-gnu/libcudss/12
if [[ ! -e "$env_prefix/$cudss_rel_dir/libcudss.so.0" ]]; then
    package=cudss-local-tegra-repo-ubuntu2204-0.7.1_0.7.1-1_arm64.deb
    download_verified "https://developer.download.nvidia.com/compute/cudss/0.7.1/local_installers/$package" \
        "$tmp_dir/$package" 51cd3be4fcc83423393de75217fa108a28e02d82f4086651d6c67c6bc61996d8
    dpkg-deb -x "$tmp_dir/$package" "$tmp_dir/cudss_repo"
    runtime_deb="$(find "$tmp_dir/cudss_repo" -name 'libcudss0-cuda-12_*.deb' -print -quit)"
    [[ -n "$runtime_deb" ]] || fail "找不到 cuDSS CUDA 12 运行库包。"
    dpkg-deb -x "$runtime_deb" "$env_prefix"
fi
mkdir -p -- "$env_prefix/etc/conda/activate.d"
cat > "$env_prefix/etc/conda/activate.d/90_jetson_cuda.sh" <<'SH'
_grasp_cudss="$CONDA_PREFIX/usr/lib/aarch64-linux-gnu/libcudss/12"
case ":${LD_LIBRARY_PATH:-}:" in
    *":$_grasp_cudss:"*) ;;
    *) export LD_LIBRARY_PATH="$_grasp_cudss:$CONDA_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ;;
esac
unset _grasp_cudss
SH

bash "$yolo_dir/run_yolo_obb.sh" --check-env
rm -f -- "$env_pending"
