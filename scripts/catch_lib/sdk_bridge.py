"""zv_robot_sdk Python 加载、CycloneDDS 域初始化与 upper_body_target 纯 DDS 发布桥接。"""

from __future__ import annotations

import importlib
import json
import os
import sys
import threading
from pathlib import Path


_WORKSPACE = Path(__file__).resolve().parents[2]
_DEFAULT_DDS_XML = _WORKSPACE / "config" / "cyclonedds_open_network.xml"

_SDK_OVERRIDE = None
_FACTORY_LOCK = threading.Lock()
_FACTORY_INITIALIZED = False
_PINNED_NATIVE_OBJECTS: list[object] = []


def set_sdk_module(module) -> None:
    """注入测试用的模拟 SDK 模块（传 None 恢复真实加载）。"""
    global _SDK_OVERRIDE
    _SDK_OVERRIDE = module


def is_real_sdk_active() -> bool:
    """当前是否正在使用真实 C++ zv_robot_sdk_python（非测试 Mock）。"""
    return _SDK_OVERRIDE is None


def should_fast_exit() -> bool:
    """真实 CycloneDDS 已在本进程初始化时，顶层退出应跳过 C++ 析构以免与回调线程互锁/段错误。"""
    return _SDK_OVERRIDE is None and _FACTORY_INITIALIZED


def pin_native_objects(*objs) -> None:
    """在真实 SDK 模式下固定 C++ 对象引用，避免在 os._exit() 前被 GC 析构。"""
    if not is_real_sdk_active():
        return
    for obj in objs:
        if obj is not None:
            _PINNED_NATIVE_OBJECTS.append(obj)


def reset_channel_factory_state() -> None:
    """重置进程级 ChannelFactory 初始化状态（供单元测试使用）。"""
    global _FACTORY_INITIALIZED
    with _FACTORY_LOCK:
        _FACTORY_INITIALIZED = False
    _PINNED_NATIVE_OBJECTS.clear()


def _candidate_python_paths(sdk_dir: str | Path) -> list[Path]:
    raw = Path(sdk_dir).expanduser().resolve()
    candidates: list[Path] = []
    for sub in (
        raw / "current" / "libs" / "python",
        raw / "libs" / "python",
        raw,
    ):
        if sub.is_dir() and sub not in candidates:
            candidates.append(sub)
    return candidates


def load_sdk(sdk_dir: str | None = None):
    """加载 zv_robot_sdk_python 模块，支持显式路径、环境变量、~/zv_robot_sdk/current 及测试注入。"""
    if _SDK_OVERRIDE is not None:
        return _SDK_OVERRIDE

    search_dirs: list[str | Path] = []
    if sdk_dir:
        search_dirs.append(sdk_dir)
    for env_name in ("ZV_ROBOT_SDK_DIR", "ZV_SDK_PYTHON_DIR"):
        env_val = os.environ.get(env_name, "").strip()
        if env_val:
            search_dirs.append(env_val)
    for default_dir in (
        Path.home() / "zv_robot_sdk" / "current",
        Path.home() / "zv_robot_sdk",
    ):
        if default_dir.is_dir():
            search_dirs.append(default_dir)

    for entry in reversed(search_dirs):
        for candidate in reversed(_candidate_python_paths(entry)):
            text = str(candidate)
            if text not in sys.path:
                sys.path.insert(0, text)

    try:
        return importlib.import_module("zv_robot_sdk_python")
    except ImportError as exc:
        raise ImportError(
            "无法导入 zv_robot_sdk_python。请确认已安装 SDK Python 包，"
            "或通过 --sdk-dir / ZV_ROBOT_SDK_DIR / ZV_SDK_PYTHON_DIR "
            f"指定 zv_robot_sdk 路径（默认探测 ~/zv_robot_sdk/current）（{exc}）"
        ) from exc


def _read_ros_env(env_file: str | Path | None = "/etc/robot/ros.env") -> dict[str, str]:
    """从 /etc/robot/ros.env 兜底读取 DDS/ROS 配置，不覆盖已生效的进程环境变量。"""
    if not env_file:
        return {}
    path = Path(env_file)
    try:
        if not path.is_file():
            return {}
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return {}

    allowed = {"ROS_DOMAIN_ID", "CYCLONEDDS_URI", "ZV_DDS_DOMAIN_ID", "ZV_DDS_INTERFACE"}
    parsed: dict[str, str] = {}
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        key = key.strip()
        if key not in allowed:
            continue
        value = value.strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        if value:
            parsed[key] = value
    return parsed


def resolve_dds_config(
    domain_id: int | None = None,
    dds_uri: str | None = None,
    network_interface: str | None = None,
    workspace: str | Path | None = None,
    env_file: str | Path | None = "/etc/robot/ros.env",
) -> tuple[int, str, str]:
    """解析并对齐 zv_robot_sdk 共用的 DDS 域、XML 配置和网卡名。"""
    file_env = _read_ros_env(env_file)

    if domain_id is None:
        raw_domain = (
            os.environ.get("ROS_DOMAIN_ID", "").strip()
            or os.environ.get("ZV_DDS_DOMAIN_ID", "").strip()
            or file_env.get("ROS_DOMAIN_ID", "").strip()
            or file_env.get("ZV_DDS_DOMAIN_ID", "").strip()
        )
        resolved_domain = int(raw_domain) if raw_domain else 100
    else:
        resolved_domain = int(domain_id)

    if dds_uri is None:
        env_uri = (
            os.environ.get("CYCLONEDDS_URI", "").strip()
            or file_env.get("CYCLONEDDS_URI", "").strip()
        )
        if env_uri:
            resolved_uri = env_uri
        else:
            ws_path = Path(workspace).resolve() if workspace is not None else _WORKSPACE
            xml_path = ws_path / "config" / "cyclonedds_open_network.xml"
            resolved_uri = f"file://{xml_path}" if xml_path.is_file() else ""
    else:
        resolved_uri = str(dds_uri).strip()

    if network_interface is None:
        resolved_iface = (
            os.environ.get("ZV_DDS_INTERFACE", "").strip()
            or file_env.get("ZV_DDS_INTERFACE", "").strip()
        )
    else:
        resolved_iface = str(network_interface).strip()

    return resolved_domain, resolved_uri, resolved_iface


def init_channel_factory(
    zv,
    domain_id: int | None = None,
    dds_uri: str | None = None,
    network_interface: str | None = None,
    workspace: str | Path | None = None,
) -> tuple[int, str, str]:
    """进程级幂等初始化 zv.ChannelFactory。"""
    global _FACTORY_INITIALIZED
    resolved = resolve_dds_config(
        domain_id=domain_id,
        dds_uri=dds_uri,
        network_interface=network_interface,
        workspace=workspace,
    )
    dom, uri, iface = resolved
    with _FACTORY_LOCK:
        if not _FACTORY_INITIALIZED:
            factory = zv.ChannelFactory.Instance()
            if uri:
                payload = json.dumps({"domain_id": int(dom), "dds_uri": uri})
                factory.Init(json_config_str=payload)
            else:
                factory.Init(int(dom), iface)
            _FACTORY_INITIALIZED = True
    return resolved


class _NativeSdkFloat64Publisher:
    """当 zv_robot_sdk_python 原生导出 ChannelPublisher_Float64MultiArray_ 时直接使用。"""

    backend = "sdk_python"

    def __init__(self, zv, topic: str):
        self._zv = zv
        self.topic = topic
        self._pub = zv.ChannelPublisher_Float64MultiArray_(topic)
        self._pub.InitChannel()
        self._closed = False

    def write(self, values) -> None:
        if self._closed:
            raise RuntimeError("upper_body_target DDS publisher already closed")
        msg = self._zv.Float64MultiArray_()
        data = [float(v) for v in values]
        data_attr = getattr(msg, "data_", None)
        if callable(data_attr):
            try:
                msg.data_(data)
            except TypeError:
                target = msg.data_()
                target[:] = data
        else:
            msg.data_ = data
        self._pub.Write(msg)

    def get_matched_subscriber_count(self) -> int:
        if self._closed:
            return 0
        return int(self._pub.GetMatchedSubscriberCount())

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._pub.CloseChannel()
        except Exception:
            pass


def create_upper_body_publisher(
    zv,
    topic: str = "rt/robot/t4_balance/upper_body_target",
):
    """创建 upper_body_target 纯 DDS 发布器（使用 zv_robot_sdk_python 原生导出）。"""
    if (
        zv is not None
        and hasattr(zv, "ChannelPublisher_Float64MultiArray_")
        and hasattr(zv, "Float64MultiArray_")
    ):
        return _NativeSdkFloat64Publisher(zv, topic)
    raise RuntimeError(
        "当前 zv_robot_sdk_python 缺少 ChannelPublisher_Float64MultiArray_ / Float64MultiArray_ 导出，"
        "请升级至包含原生上肢 DDS 导出的 zv_robot_sdk >= 1.0.22。"
    )
