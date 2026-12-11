"""zv_robot_sdk 纯 DDS 版 grasp_demo 离线单元测试与零 ROS 2 依赖审计。"""

import ast
import json
import math
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock


def _ensure_numpy_and_scipy():
    """若测试机未安装 numpy/scipy，注入纯 Python 最小等价实现以便离线运行全部单元测试。"""
    try:
        import numpy as _np  # noqa: F401
        from scipy.spatial.transform import Rotation as _Rot  # noqa: F401
        return
    except ImportError:
        pass

    np_mod = types.ModuleType("numpy")
    np_mod.nan = float("nan")
    np_mod.inf = float("inf")
    np_mod.pi = math.pi
    np_mod.bool_ = bool

    class _NdArray:
        def __init__(self, data, dtype=float):
            if isinstance(data, _NdArray):
                data = data._data
            if isinstance(data, (list, tuple)) and data and isinstance(data[0], (list, tuple, _NdArray)):
                self._data = [[dtype(x) for x in (r._data if isinstance(r, _NdArray) else r)] for r in data]
                self.shape = (len(self._data), len(self._data[0]))
                self.ndim = 2
            else:
                self._data = [dtype(x) for x in data]
                self.shape = (len(self._data),)
                self.ndim = 1
            self.dtype = dtype

        @property
        def size(self):
            return len(self._data) if self.ndim == 1 else self.shape[0] * self.shape[1]

        def copy(self):
            return _NdArray(self._data, self.dtype)

        def tolist(self):
            return [list(r) for r in self._data] if self.ndim == 2 else list(self._data)

        def __len__(self):
            return len(self._data)

        def __iter__(self):
            if self.ndim == 2:
                return (_NdArray(r, self.dtype) for r in self._data)
            return iter(self._data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple) and self.ndim == 2:
                r, c = idx
                rows = self._data[r] if isinstance(r, slice) else [self._data[r]]
                if isinstance(c, slice):
                    out = [row[c] for row in rows]
                    return _NdArray(out, self.dtype) if isinstance(r, slice) else _NdArray(out[0], self.dtype)
                col_vals = [row[c] for row in rows]
                return _NdArray(col_vals, self.dtype) if isinstance(r, slice) else col_vals[0]
            if isinstance(idx, _NdArray):
                return _NdArray([self._data[int(i)] for i in idx._data], self.dtype)
            val = self._data[idx]
            return _NdArray(val, self.dtype) if isinstance(val, list) else val

        def all(self):
            return all(bool(x) for x in _flat(self))

        def any(self):
            return any(bool(x) for x in _flat(self))

        def __truediv__(self, other):
            return self._binop(other, lambda a, b: a / b, float)

        def __setitem__(self, idx, value):
            self._data[idx] = self.dtype(value)

        def _binop(self, other, fn, out_dtype=None):
            dt = out_dtype or self.dtype
            if self.ndim == 2:
                if isinstance(other, _NdArray) and other.ndim == 1:
                    return _NdArray([sum(a * b for a, b in zip(row, other._data)) for row in self._data], dt)
                raise NotImplementedError
            o = other._data if isinstance(other, _NdArray) else [other] * len(self._data)
            return _NdArray([fn(a, b) for a, b in zip(self._data, o)], dt)

        def __add__(self, other):
            return self._binop(other, lambda a, b: a + b)

        def __radd__(self, other):
            return self._binop(other, lambda a, b: b + a)

        def __sub__(self, other):
            return self._binop(other, lambda a, b: a - b)

        def __rsub__(self, other):
            return self._binop(other, lambda a, b: b - a)

        def __mul__(self, other):
            return self._binop(other, lambda a, b: a * b)

        def __rmul__(self, other):
            return self._binop(other, lambda a, b: b * a)

        def __matmul__(self, other):
            if self.ndim == 2 and isinstance(other, _NdArray) and other.ndim == 1:
                return _NdArray([sum(a * b for a, b in zip(row, other._data)) for row in self._data], float)
            if self.ndim == 2 and isinstance(other, _NdArray) and other.ndim == 2:
                cols = [[other._data[r][c] for r in range(other.shape[0])] for c in range(other.shape[1])]
                return _NdArray([[sum(a * b for a, b in zip(row, col)) for col in cols] for row in self._data], float)
            if self.ndim == 1 and isinstance(other, _NdArray) and other.ndim == 1:
                return sum(a * b for a, b in zip(self._data, other._data))
            raise NotImplementedError

        def __gt__(self, other):
            return self._binop(other, lambda a, b: a > b, bool)

        def __ge__(self, other):
            return self._binop(other, lambda a, b: a >= b, bool)

        def __le__(self, other):
            return self._binop(other, lambda a, b: a <= b, bool)

        def __ne__(self, other):
            return self._binop(other, lambda a, b: a != b, bool)

    def _flat(x):
        if isinstance(x, _NdArray):
            return [v for r in x._data for v in r] if x.ndim == 2 else list(x._data)
        if isinstance(x, (list, tuple)):
            out = []
            for item in x:
                out.extend(_flat(item))
            return out
        return [x]

    np_mod.ndarray = _NdArray
    np_mod.asarray = lambda a, dtype=float: a if (isinstance(a, _NdArray) and a.dtype is dtype) else _NdArray(a, dtype=dtype)
    np_mod.array = lambda a, dtype=float: _NdArray(a, dtype=dtype)
    np_mod.zeros = lambda n, dtype=float: _NdArray([0] * int(n), dtype=dtype)
    np_mod.zeros_like = lambda a, dtype=None: _NdArray([0] * len(a), dtype=dtype or a.dtype)
    np_mod.full = lambda n, v, dtype=float: _NdArray([v] * int(n), dtype=dtype)
    np_mod.arange = lambda n: _NdArray(list(range(int(n))), dtype=int)
    np_mod.eye = lambda n: _NdArray([[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)], float)
    np_mod.isfinite = lambda a: _NdArray([math.isfinite(float(x)) for x in _flat(a)], bool)
    np_mod.isnan = lambda a: _NdArray([math.isnan(float(x)) for x in _flat(a)], bool)
    np_mod.abs = lambda a: _NdArray([abs(x) for x in _flat(a)], float)
    np_mod.max = lambda a: max(_flat(a))
    np_mod.any = lambda a: any(bool(x) for x in _flat(a))
    np_mod.all = lambda a: all(bool(x) for x in _flat(a))
    np_mod.allclose = lambda a, b, atol=1e-8: all(abs(x - y) <= atol for x, y in zip(_flat(a), _flat(b)))
    np_mod.clip = lambda a, lo, hi: (
        _NdArray([min(max(x, lo), hi) for x in _flat(a)], float)
        if isinstance(a, (_NdArray, list, tuple))
        else min(max(a, lo), hi)
    )
    np_mod.round = lambda a, n=0: _NdArray([round(x, n) for x in _flat(a)], float) if isinstance(a, (_NdArray, list, tuple)) else round(a, n)
    np_mod.hypot = lambda x, y: math.hypot(x, y)
    np_mod.radians = lambda d: math.radians(d)
    np_mod.degrees = lambda r: math.degrees(r)
    np_mod.arctan2 = lambda y, x: math.atan2(y, x)
    np_mod.sin = lambda x: math.sin(x)
    np_mod.cos = lambda x: math.cos(x)

    linalg_mod = types.ModuleType("numpy.linalg")
    linalg_mod.norm = lambda a: math.sqrt(sum(float(x) * float(x) for x in _flat(a)))
    np_mod.linalg = linalg_mod

    testing_mod = types.ModuleType("numpy.testing")

    def assert_allclose(actual, desired, atol=1e-7):
        for a, b in zip(_flat(actual), _flat(desired)):
            if abs(a - b) > atol:
                raise AssertionError(f"assert_allclose failed: {list(_flat(actual))} != {list(_flat(desired))}")

    testing_mod.assert_allclose = assert_allclose
    np_mod.testing = testing_mod

    sys.modules["numpy"] = np_mod
    sys.modules["numpy.linalg"] = linalg_mod
    sys.modules["numpy.testing"] = testing_mod

    def _quat_to_mat(q):
        x, y, z, w = [float(v) for v in q]
        n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
        x, y, z, w = x / n, y / n, z / n, w / n
        return _NdArray([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ], float)

    def _mat_to_quat(m):
        M = m._data if isinstance(m, _NdArray) else m
        t = M[0][0] + M[1][1] + M[2][2]
        if t > 0:
            s = 0.5 / math.sqrt(t + 1.0)
            w = 0.25 / s
            x = (M[2][1] - M[1][2]) * s
            y = (M[0][2] - M[2][0]) * s
            z = (M[1][0] - M[0][1]) * s
        elif M[0][0] > M[1][1] and M[0][0] > M[2][2]:
            s = 2.0 * math.sqrt(1.0 + M[0][0] - M[1][1] - M[2][2])
            w = (M[2][1] - M[1][2]) / s
            x = 0.25 * s
            y = (M[0][1] + M[1][0]) / s
            z = (M[0][2] + M[2][0]) / s
        elif M[1][1] > M[2][2]:
            s = 2.0 * math.sqrt(1.0 + M[1][1] - M[0][0] - M[2][2])
            w = (M[0][2] - M[2][0]) / s
            x = (M[0][1] + M[1][0]) / s
            y = 0.25 * s
            z = (M[1][2] + M[2][1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + M[2][2] - M[0][0] - M[1][1])
            w = (M[1][0] - M[0][1]) / s
            x = (M[0][2] + M[2][0]) / s
            y = (M[1][2] + M[2][1]) / s
            z = 0.25 * s
        return _NdArray([x, y, z, w], float)

    def _axis_mat(axis_ch, rad):
        c, s = math.cos(rad), math.sin(rad)
        a = axis_ch.lower()
        if a == "x":
            return _NdArray([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], float)
        if a == "y":
            return _NdArray([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], float)
        return _NdArray([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], float)

    class Rotation:
        def __init__(self, mat):
            self._mat = mat

        @classmethod
        def from_quat(cls, q):
            return cls(_quat_to_mat(q))

        @classmethod
        def from_matrix(cls, m):
            return cls(_NdArray(m, float))

        @classmethod
        def from_rotvec(cls, rv):
            v = [float(x) for x in _flat(rv)]
            ang = math.sqrt(sum(x * x for x in v))
            if ang < 1e-12:
                return cls(np_mod.eye(3))
            kx, ky, kz = [x / ang for x in v]
            c, s, t = math.cos(ang), math.sin(ang), 1.0 - math.cos(ang)
            return cls(_NdArray([
                [c + kx * kx * t, kx * ky * t - kz * s, kx * kz * t + ky * s],
                [ky * kx * t + kz * s, c + ky * ky * t, ky * kz * t - kx * s],
                [kz * kx * t - ky * s, kz * ky * t + kx * s, c + kz * kz * t],
            ], float))

        @classmethod
        def from_euler(cls, seq, angles, degrees=False):
            angs = [angles] if isinstance(angles, (int, float)) else list(angles)
            if degrees:
                angs = [math.radians(a) for a in angs]
            mat = np_mod.eye(3)
            for ch, rad in zip(seq, angs):
                step = _axis_mat(ch, rad)
                mat = mat @ step if ch.isupper() else step @ mat
            return cls(mat)

        def as_matrix(self):
            return self._mat

        def as_quat(self):
            return _mat_to_quat(self._mat)

    scipy_mod = types.ModuleType("scipy")
    spatial_mod = types.ModuleType("scipy.spatial")
    transform_mod = types.ModuleType("scipy.spatial.transform")
    transform_mod.Rotation = Rotation
    spatial_mod.transform = transform_mod
    scipy_mod.spatial = spatial_mod
    sys.modules["scipy"] = scipy_mod
    sys.modules["scipy.spatial"] = spatial_mod
    sys.modules["scipy.spatial.transform"] = transform_mod


_ensure_numpy_and_scipy()
import numpy as np  # noqa: E402


WORKSPACE = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = WORKSPACE / "scripts"
if str(WORKSPACE) not in sys.path:
    sys.path.insert(0, str(WORKSPACE))
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))


def _make_fake_sdk():
    """构建模拟的 zv_robot_sdk_python 模块并记录所有 RPC/DDS 交互（0 ROS 2 依赖）。"""
    sdk = types.ModuleType("zv_robot_sdk_python")

    class _FakeHandSide:
        Left = 0
        Right = 1

    class _FakeHandPose:
        def __init__(self):
            self.position = [0.0, 0.0, 0.0]
            self.orientation = [0.0, 0.0, 0.0, 1.0]

    class _FakeArmIkResult:
        def __init__(self, reachable=True, error_code=0, message="", joint_names=None, positions=None):
            self.reachable = reachable
            self.reused_plan = False
            self.error_code = error_code
            self.message = message
            self.joint_names = joint_names or []
            self.positions = positions or []

    class _FakeDetectedObject:
        def __init__(self, name, frame_id, child_frame_id, pos, quat):
            self.name = name
            self.frame_id = frame_id
            self.child_frame_id = child_frame_id
            self.pose = _FakeHandPose()
            self.pose.position = list(pos)
            self.pose.orientation = list(quat)

    class _FakeFloat64MultiArray:
        def __init__(self):
            self.data_ = []

    class _FakeJointState:
        def __init__(self, name, position):
            self.joint_name_ = name
            self.position_ = position

    class _FakeJointStates:
        def __init__(self, states):
            self.states_ = states

    class _FakeToolState:
        def __init__(self, name, actpos, enable_state=1, description="ok"):
            self.name_ = name
            self.actpos_ = list(actpos)
            self.enable_state_ = enable_state
            self.description_ = description

    class _FakeToolStates:
        def __init__(self, states):
            self.states_ = states

    state = {
        "factory_inits": [],
        "detected_batches": [],
        "ik_handler": None,
        "ik_calls": [],
        "transforms": {},
        "revo2_cmds": [],
        "revo2_result": True,
        "revo2_error": None,
        "revo2_init_error": None,
        "upper_body_cmds": [],
        "upper_body_sub_count": 1,
        "upper_body_closed": False,
        "joint_cb": None,
        "tool_cb": None,
        "closed_channels": [],
    }

    class _FakeFactory:
        _inst = None

        @classmethod
        def Instance(cls):
            if cls._inst is None:
                cls._inst = cls()
            return cls._inst

        def Init(self, *args, **kwargs):
            state["factory_inits"].append((args, kwargs))

    class _FakeHandSkillClient:
        def __init__(self):
            self.timeout = 0.0

        def SetTimeout(self, sec):
            self.timeout = float(sec)

        def DetectObjects(self, timeout=5.0):
            if not state["detected_batches"]:
                return []
            item = state["detected_batches"].pop(0)
            if isinstance(item, Exception):
                raise item
            return item

        def Solve(self, side, target, frame="torso_link", timeout=1.5):
            state["ik_calls"].append((side, list(target.position), list(target.orientation), frame, timeout))
            if state["ik_handler"] is not None:
                return state["ik_handler"](side, target, frame, timeout)
            return _FakeArmIkResult(
                reachable=True,
                error_code=0,
                message="ok",
                joint_names=[
                    "right_shoulder_pitch",
                    "right_shoulder_roll",
                    "right_shoulder_yaw",
                    "right_elbow",
                    "right_wrist_yaw",
                    "right_wrist_pitch",
                    "right_wrist_roll",
                ],
                positions=[0.35, -0.18, 0.0, -0.7, 0.0, 0.0, 0.0],
            )

    class _FakeHandTransformClient:
        def LookupTransform(self, target, source, max_age_ms=1000):
            key = (target, source)
            val = state["transforms"].get(key)
            if val is None:
                raise RuntimeError(f"missing TF {target} -> {source}")
            if isinstance(val, Exception):
                raise val
            pos, quat = val
            hp = _FakeHandPose()
            hp.position = list(pos)
            hp.orientation = list(quat)
            return hp

    class _FakeJointSub:
        def __init__(self, channel_name):
            self.channel_name = channel_name

        def InitChannel(self, handler, queue_len=0, reliable=True, transient_local=False):
            state["joint_cb"] = handler
            self.queue_len = queue_len
            self.reliable = reliable

        def CloseChannel(self):
            state["closed_channels"].append(("joint_sub", self.channel_name))

    class _FakeRevo2Client:
        def __init__(self):
            err = state["revo2_init_error"]
            if err is not None:
                raise err

        def SetPositions(self, side, positions):
            err = state["revo2_error"]
            if callable(err):
                err = err()
            if err is not None:
                raise err
            state["revo2_cmds"].append((side, list(positions)))
            return bool(state["revo2_result"])

    class _FakeFloat64Pub:
        def __init__(self, channel_name):
            self.channel_name = channel_name

        def InitChannel(self):
            pass

        def Write(self, msg, wait_microsec=0):
            state["upper_body_cmds"].append((self.channel_name, [float(v) for v in msg.data_]))

        def GetMatchedSubscriberCount(self):
            return state["upper_body_sub_count"]

        def CloseChannel(self):
            state["upper_body_closed"] = True
            state["closed_channels"].append(("upper_body_pub", self.channel_name))

    class _FakeToolSub:
        def __init__(self, channel_name):
            self.channel_name = channel_name

        def InitChannel(self, handler, queue_len=0, reliable=True, transient_local=False):
            state["tool_cb"] = handler
            self.queue_len = queue_len
            self.reliable = reliable

        def CloseChannel(self):
            state["closed_channels"].append(("tool_sub", self.channel_name))

    sdk.__file__ = "<fake_zv_robot_sdk_python>"
    sdk.HandSide = _FakeHandSide
    sdk.HandPose = _FakeHandPose
    sdk.ArmIkResult = _FakeArmIkResult
    sdk.DetectedObject = _FakeDetectedObject
    sdk.Float64MultiArray_ = _FakeFloat64MultiArray
    sdk.JointState_ = _FakeJointState
    sdk.JointStates_ = _FakeJointStates
    sdk.ToolState_ = _FakeToolState
    sdk.ToolStates_ = _FakeToolStates
    sdk.ChannelFactory = _FakeFactory
    sdk.HandSkillClient = _FakeHandSkillClient
    sdk.HandTransformClient = _FakeHandTransformClient
    sdk.Revo2Client = _FakeRevo2Client
    sdk.ChannelSubscriber_JointStates_ = _FakeJointSub
    sdk.ChannelPublisher_Float64MultiArray_ = _FakeFloat64Pub
    sdk.ChannelSubscriber_ToolStates_ = _FakeToolSub
    return sdk, state


class StaticDependencyAuditTest(unittest.TestCase):
    """AST 审计：确认 grasp_demo 与 catch_lib 彻底 0 rclpy、0 std_msgs、0 ROS 2 依赖。"""

    FORBIDDEN_ROOTS = {
        "rclpy",
        "std_msgs",
        "tf2_ros",
        "t4_ik_bench",
        "robot_interfaces",
        "sensor_msgs",
        "geometry_msgs",
        "rosidl_generator_py",
    }

    def test_zero_ros2_imports_across_client(self):
        targets = list((WORKSPACE / "grasp_demo").glob("*.py")) + list(SCRIPTS_DIR.glob("catch_lib/*.py"))
        self.assertTrue(targets)
        for path in targets:
            tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        root = alias.name.split(".", 1)[0]
                        self.assertNotIn(root, self.FORBIDDEN_ROOTS, f"{path} 仍导入了禁止模块 {alias.name}")
                elif isinstance(node, ast.ImportFrom):
                    module = node.module or ""
                    root = module.split(".", 1)[0]
                    self.assertNotIn(root, self.FORBIDDEN_ROOTS, f"{path} 仍导入了禁止模块 {module}")


class SdkGraspDemoTests(unittest.TestCase):
    def setUp(self):
        # 确认测试进程环境中没有残留任何 ROS 2 模块
        for mod in ("rclpy", "std_msgs"):
            sys.modules.pop(mod, None)

        self.sdk, self.sdk_state = _make_fake_sdk()

        from catch_lib import sdk_bridge

        self.sdk_bridge = sdk_bridge
        sdk_bridge.reset_channel_factory_state()
        sdk_bridge.set_sdk_module(self.sdk)

        self.tmpdir = tempfile.TemporaryDirectory()
        self.ff_file = str(Path(self.tmpdir.name) / "trim_ff.json")
        self._env_patch = mock.patch.dict(
            os.environ,
            {
                "ALLOW_UNVALIDATED_MOTION": "1",
                "TEST_CATCH_TRIM_FF_FILE": self.ff_file,
                "ROS_DOMAIN_ID": "100",
            },
        )
        self._env_patch.start()

        from catch_lib import catch_base

        self.catch_base = catch_base
        self._orig_trim_file = catch_base.Config.TRIM_FF_FILE
        catch_base.Config.TRIM_FF_FILE = self.ff_file

        self.home_q = list(catch_base.HOME_JOINT)
        self.sdk_state["transforms"][("torso_link", "HR")] = ([0.30, -0.20, 0.15], [0.0, 0.70710678, 0.0, 0.70710678])
        self.sdk_state["transforms"][("torso_link", "right_shoulder_roll_link")] = ([0.0, -0.20, 0.25], [0.0, 0.0, 0.0, 1.0])
        self.sdk_state["transforms"][("torso_link", "right_elbow_link")] = ([0.05, -0.25, 0.05], [0.0, 0.0, 0.0, 1.0])
        self.sdk_state["transforms"][("torso_link", "camera_real_link")] = ([0.10, 0.0, 0.40], [0.0, 0.0, 0.0, 1.0])

    def tearDown(self):
        self.catch_base.Config.TRIM_FF_FILE = self._orig_trim_file
        self._env_patch.stop()
        self.tmpdir.cleanup()
        self.sdk_bridge.set_sdk_module(None)
        self.sdk_bridge.reset_channel_factory_state()
        self.assertNotIn("rclpy", sys.modules)
        self.assertNotIn("std_msgs", sys.modules)

    def _emit_joints(self, q=None):
        q = self.home_q if q is None else q
        names = [
            "right_shoulder_pitch",
            "right_shoulder_roll",
            "right_shoulder_yaw",
            "right_elbow",
            "right_wrist_yaw",
            "right_wrist_pitch",
            "right_wrist_roll",
        ]
        msg = self.sdk.JointStates_([self.sdk.JointState_(n, v) for n, v in zip(names, q)])
        self.sdk_state["joint_cb"](msg)

    def _emit_hand(self, actpos, name="Right Tool", enable_state=1):
        msg = self.sdk.ToolStates_([self.sdk.ToolState_(name, actpos, enable_state=enable_state)])
        self.sdk_state["tool_cb"](msg)

    def _make_controller(self):
        from grasp_demo.controller import GraspDemoController

        orig_wait = GraspDemoController._wait_robot_ready

        def _ready_with_feed(ctrl):
            self._emit_joints()
            self._emit_hand([0, 1000, 0, 0, 0, 0])
            return orig_wait(ctrl)

        with mock.patch.object(GraspDemoController, "_wait_robot_ready", _ready_with_feed):
            ctrl = GraspDemoController()
        return ctrl

    def test_sdk_bridge_paths_dds_init_and_upper_body_backends(self):
        # 1. 验证 <sdk>/current/libs/python 路径自动探测
        root = Path(self.tmpdir.name) / "zv_robot_sdk"
        cur_py = root / "current" / "libs" / "python"
        cur_py.mkdir(parents=True)
        cands = self.sdk_bridge._candidate_python_paths(root)
        self.assertEqual(cands[0], cur_py.resolve())

        # 2. 验证 DDS 配置解析（含 /etc/robot/ros.env 兜底与环境变量优先）与幂等初始化
        ros_env_file = Path(self.tmpdir.name) / "ros.env"
        ros_env_file.write_text(
            '# comment\nROS_DOMAIN_ID="108"\nCYCLONEDDS_URI=\'file:///tmp/from_ros_env.xml\'\nZV_DDS_INTERFACE=eth0\n',
            encoding="utf-8",
        )
        with mock.patch.dict(os.environ, {}, clear=True):
            dom, uri, iface = self.sdk_bridge.resolve_dds_config(env_file=ros_env_file)
            self.assertEqual(dom, 108)
            self.assertEqual(uri, "file:///tmp/from_ros_env.xml")
            self.assertEqual(iface, "eth0")

        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "100", "CYCLONEDDS_URI": "file:///tmp/c.xml"}):
            dom, uri, iface = self.sdk_bridge.resolve_dds_config(env_file=ros_env_file)
            self.assertEqual(dom, 100)
            self.assertEqual(uri, "file:///tmp/c.xml")
            self.assertEqual(iface, "eth0")

        # 验证旧 C++ 胶水与 CMake 文件已移除
        self.assertFalse((WORKSPACE / "scripts" / "catch_lib" / "CMakeLists.txt").exists())
        self.assertFalse((WORKSPACE / "scripts" / "catch_lib" / "upper_body_dds.cpp").exists())
        self.assertFalse((WORKSPACE / "scripts" / "build_upper_body_dds.sh").exists())

        self.sdk_bridge.init_channel_factory(self.sdk, domain_id=100, dds_uri="file:///a.xml")
        self.sdk_bridge.init_channel_factory(self.sdk, domain_id=101, dds_uri="file:///b.xml")
        self.assertEqual(len(self.sdk_state["factory_inits"]), 1)
        args, kwargs = self.sdk_state["factory_inits"][0]
        self.assertEqual(args, ())
        self.assertEqual(json.loads(kwargs["json_config_str"]), {"domain_id": 100, "dds_uri": "file:///a.xml"})

        # 3. 验证原生 ChannelPublisher_Float64MultiArray_ 与缺原生导出报错
        incomplete_sdk = types.SimpleNamespace()
        with self.assertRaises(RuntimeError) as ctx:
            self.sdk_bridge.create_upper_body_publisher(
                incomplete_sdk, "rt/robot/t4_balance/upper_body_target")
        self.assertIn("ChannelPublisher_Float64MultiArray_", str(ctx.exception))

        pub = self.sdk_bridge.create_upper_body_publisher(self.sdk, "rt/robot/t4_balance/upper_body_target")
        self.assertEqual(pub.backend, "sdk_python")
        self.assertEqual(pub.get_matched_subscriber_count(), 1)
        pub.write([0.1] * 14)
        self.assertEqual(self.sdk_state["upper_body_cmds"], [("rt/robot/t4_balance/upper_body_target", [0.1] * 14)])
        pub.close()
        self.assertTrue(self.sdk_state["upper_body_closed"])

        # 4. 验证真实 SDK 退出保护判定与对象固定逻辑（Mock 模式下不启用 fast_exit）
        self.assertFalse(self.sdk_bridge.is_real_sdk_active())
        self.assertFalse(self.sdk_bridge.should_fast_exit())
        marker = object()
        self.sdk_bridge.pin_native_objects(marker)
        self.assertEqual(self.sdk_bridge._PINNED_NATIVE_OBJECTS, [])

        try:
            self.sdk_bridge.set_sdk_module(None)
            self.assertTrue(self.sdk_bridge.is_real_sdk_active())
            self.assertTrue(self.sdk_bridge.should_fast_exit())
            self.sdk_bridge.pin_native_objects(marker, None)
            self.assertEqual(self.sdk_bridge._PINNED_NATIVE_OBJECTS, [marker])
        finally:
            self.sdk_bridge._PINNED_NATIVE_OBJECTS.clear()
            self.sdk_bridge.set_sdk_module(self.sdk)

    def test_upper_body_command_pure_dds_and_dedup(self):
        ctrl = self._make_controller()
        try:
            self.assertEqual(ctrl.upper_body_subscriber_count(), 1)
            q_cmd = [0.1, -0.2, 0.0, -0.5, 0.0, 0.1, 0.0]
            self.assertEqual(ctrl._set_joint_target(q_cmd, "test1"), 0)
            self.assertEqual(len(self.sdk_state["upper_body_cmds"]), 1)
            topic, vec = self.sdk_state["upper_body_cmds"][0]
            self.assertEqual(topic, "rt/robot/t4_balance/upper_body_target")
            self.assertEqual(len(vec), 14)
            np.testing.assert_allclose(vec[:7], self.catch_base.Config.LEFT_ARM_HOME)
            np.testing.assert_allclose(vec[7:], q_cmd)

            # 相同目标去重，不重复发送
            self.assertEqual(ctrl._set_joint_target(q_cmd, "test1_dup"), 0)
            self.assertEqual(len(self.sdk_state["upper_body_cmds"]), 1)
            ctrl.moved = False
        finally:
            ctrl.shutdown()
        self.assertTrue(self.sdk_state["upper_body_closed"])

    def test_detect_target_via_sdk_and_tf(self):
        from grasp_demo.errors import GraspRetry
        from grasp_demo.perception import detect_target

        ctrl = self._make_controller()
        try:
            self.sdk_state["detected_batches"].append([
                self.sdk.DetectedObject("orange", "camera_real_link", "orange", [0.25, -0.15, -0.35], [0.0, 0.0, 0.0, 1.0])
            ])
            res = detect_target(ctrl, "orange", camera_frame="camera_real_link")
            np.testing.assert_allclose(res["pos"], [0.35, -0.15, 0.05], atol=1e-6)
            self.assertEqual(res["quat"].shape, (4,))

            self.sdk_state["detected_batches"].append([
                self.sdk.DetectedObject("orange", "other_cam", "orange", [0.25, -0.15, -0.35], [0.0, 0.0, 0.0, 1.0])
            ])
            with self.assertRaises(GraspRetry):
                detect_target(ctrl, "orange", camera_frame="camera_real_link")
        finally:
            ctrl.shutdown()

    def test_ik_via_sdk_remapping_and_failure_gates(self):
        ctrl = self._make_controller()
        try:
            self.sdk_state["ik_handler"] = lambda *_a: self.sdk.ArmIkResult(
                reachable=True,
                error_code=0,
                message="ok",
                joint_names=[
                    "J_arm_r_07", "J_arm_r_01", "J_arm_r_04", "J_arm_r_02",
                    "J_arm_r_06", "J_arm_r_03", "J_arm_r_05",
                ],
                positions=[0.7, 0.1, 0.4, 0.2, 0.6, 0.3, 0.5],
            )
            ok, q, _msg, err = ctrl._solve_pose([0.3, -0.2, 0.1, 0.0, 0.707, 0.0, 0.707])
            self.assertTrue(ok)
            self.assertEqual(err, 0.0)
            np.testing.assert_allclose(q, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])

            self.sdk_state["ik_handler"] = lambda *_a: self.sdk.ArmIkResult(
                reachable=True, error_code=0, message="step 1/4",
                joint_names=["right_shoulder_pitch"] * 7, positions=[0.0] * 7,
            )
            ok, _q, msg, _err = ctrl._solve_pose([0.3, -0.2, 0.1, 0.0, 0.707, 0.0, 0.707])
            self.assertFalse(ok)
            self.assertIn("分步轨迹", msg)

            self.sdk_state["ik_handler"] = lambda *_a: self.sdk.ArmIkResult(
                reachable=True, error_code=2, message="bad frame",
            )
            ok, _q, msg, _err = ctrl._solve_pose([0.3, -0.2, 0.1, 0.0, 0.707, 0.0, 0.707])
            self.assertFalse(ok)
            self.assertIn("拒绝", msg)
        finally:
            ctrl.shutdown()

    def test_hand_dds_and_frozen_box(self):
        ctrl = self._make_controller()
        try:
            self._emit_hand([10, 1000, 10, 10, 10, 10], name="Right", enable_state=1)
            self.assertTrue(ctrl.hand_enabled)
            self.assertEqual(ctrl.realtime_hand_angle, [10, 1000, 10, 10, 10, 10])
            self.assertTrue(ctrl.hand_client_ready())

            self.assertEqual(ctrl.reset_hand("orange"), 0)
            count_before = len(self.sdk_state["revo2_cmds"])
            self.assertEqual(ctrl._publish_hand_positions([500, 1000, 500, 500, 500, 500], tag="probe", force=False), 0)
            self.assertEqual(ctrl._publish_hand_positions([500, 1000, 500, 500, 500, 500], tag="probe", force=False), 0)
            self.assertEqual(len(self.sdk_state["revo2_cmds"]), count_before + 1)
            self.assertEqual(ctrl._publish_hand_positions([500, 1000, 500, 500, 500, 500], tag="probe", force=True), 0)
            self.assertEqual(len(self.sdk_state["revo2_cmds"]), count_before + 2)
            self.assertEqual(
                self.sdk_state["revo2_cmds"][-1],
                (self.sdk.HandSide.Right, [500, 1000, 500, 500, 500, 500]),
            )

            # Revo2Client 返回 False 表示与上次目标相同的 SDK 内部去重跳过，应返回 0；
            # 真正失败通过抛异常体现，其中 "no matched subscriber:" 支持短时发现重试。
            self.sdk_state["revo2_result"] = False
            self.assertEqual(self.catch_base.BaseActionController._publish_hand_msg(ctrl, [0, 1000, 0, 0, 0, 0], "dedup"), 0)
            self.sdk_state["revo2_result"] = True

            attempts = {"n": 0}

            def _flaky_discovery():
                attempts["n"] += 1
                if attempts["n"] == 1:
                    return RuntimeError("no matched subscriber: rt/robot/tool_control/tool_cmd")
                return None

            self.sdk_state["revo2_error"] = _flaky_discovery
            with mock.patch.object(self.catch_base.Config, "HAND_DISCOVERY_RETRY_SEC", 0.2):
                self.assertEqual(self.catch_base.BaseActionController._publish_hand_msg(ctrl, [0, 1000, 0, 0, 0, 0], "retry"), 0)
            self.assertEqual(attempts["n"], 2)

            self.sdk_state["revo2_error"] = RuntimeError("no matched subscriber: rt/robot/tool_control/tool_cmd")
            with mock.patch.object(self.catch_base.Config, "HAND_DISCOVERY_RETRY_SEC", 0.05):
                self.assertEqual(self.catch_base.BaseActionController._publish_hand_msg(ctrl, [0, 1000, 0, 0, 0, 0], "fail"), 3)

            self.sdk_state["revo2_error"] = RuntimeError("boom")
            self.assertEqual(self.catch_base.BaseActionController._publish_hand_msg(ctrl, [0, 1000, 0, 0, 0, 0], "err"), 3)
            self.sdk_state["revo2_error"] = None

            self.sdk_state["transforms"][("torso_link", "hand")] = ([0.30, 0.0, 0.10], [0.0, 0.0, 0.0, 1.0])
            self.assertTrue(ctrl._hand_in_frozen_box())
            self.sdk_state["transforms"][("torso_link", "hand")] = RuntimeError("stale")
            self.assertFalse(ctrl._hand_in_frozen_box())
        finally:
            ctrl.shutdown()

        # 关闭后 DDS 回调应立即短路，不再修改已收尾状态
        prev_hand = list(ctrl.realtime_hand_angle)
        prev_joint = list(ctrl.realtime_joint)
        self._emit_hand([999, 999, 999, 999, 999, 999])
        self._emit_joints([1.23] * 7)
        self.assertEqual(ctrl.realtime_hand_angle, prev_hand)
        self.assertEqual(list(ctrl.realtime_joint), prev_joint)

    def test_full_run_grasp_end_to_end_mocked(self):
        from grasp_demo.controller import run_grasp

        ctrl = self._make_controller()
        try:
            def _detect_side_effect(timeout=1.5):
                self._emit_joints()
                self._emit_hand([0, 1000, 0, 0, 0, 0])
                return [self.sdk.DetectedObject("orange", "camera_real_link", "orange", [0.25, -0.15, -0.35], [0.0, 0.0, 0.0, 1.0])]

            def _fake_execute_grasp(robot, hover):
                self._emit_joints()
                self._emit_hand([280, 1000, 290, 295, 500, 500])
                robot.catch_grasp_done = True
                robot.moved = True
                robot.return_waypoint_reached = True

            def _fake_raise_sequence():
                self._emit_joints()
                self._emit_hand([0, 1000, 0, 0, 0, 0])
                return True

            def _fake_retract_sequence():
                self._emit_joints()
                self._emit_hand([280, 1000, 290, 295, 500, 500])
                return True

            with mock.patch.object(ctrl, "detect_objects", side_effect=_detect_side_effect), \
                 mock.patch.object(ctrl, "raise_sequence", side_effect=_fake_raise_sequence), \
                 mock.patch.object(ctrl, "retract_sequence", side_effect=_fake_retract_sequence), \
                 mock.patch("grasp_demo.controller.execute_grasp", side_effect=_fake_execute_grasp):
                run_grasp(ctrl, "orange", camera_frame="camera_real_link")
                self.assertTrue(ctrl.return_waypoint_reached)
                self.assertFalse(ctrl.moved)
        finally:
            ctrl.shutdown()

        closed_names = {kind for kind, _topic in self.sdk_state["closed_channels"]}
        self.assertEqual(closed_names, {"joint_sub", "tool_sub", "upper_body_pub"})

    def test_cli_check_sdk_and_check_ik(self):
        from grasp_demo import __main__ as cli

        with mock.patch.object(sys, "argv", ["grasp_demo", "--check-ik"]):
            self.assertEqual(cli.main(), 0)

        orig_init_joint = self.sdk.ChannelSubscriber_JointStates_.InitChannel

        def _joint_init_and_emit(sub_self, handler, *args, **kwargs):
            orig_init_joint(sub_self, handler, *args, **kwargs)
            self._emit_joints()

        orig_init_tool = self.sdk.ChannelSubscriber_ToolStates_.InitChannel

        def _tool_init_and_emit(sub_self, handler, *args, **kwargs):
            orig_init_tool(sub_self, handler, *args, **kwargs)
            self._emit_hand([0, 1000, 0, 0, 0, 0])

        with mock.patch.object(self.sdk.ChannelSubscriber_JointStates_, "InitChannel", _joint_init_and_emit), \
             mock.patch.object(self.sdk.ChannelSubscriber_ToolStates_, "InitChannel", _tool_init_and_emit), \
             mock.patch.object(sys, "argv", ["grasp_demo", "--check-sdk", "--check-timeout", "0.5"]):
            self.assertEqual(cli.main(), 0)

        # upper_body_target 无匹配订阅者时应失败返回 1
        self.sdk_state["upper_body_sub_count"] = 0
        with mock.patch.object(self.sdk.ChannelSubscriber_JointStates_, "InitChannel", _joint_init_and_emit), \
             mock.patch.object(self.sdk.ChannelSubscriber_ToolStates_, "InitChannel", _tool_init_and_emit), \
             mock.patch.object(sys, "argv", ["grasp_demo", "--check-sdk", "--check-timeout", "0.2"]):
            self.assertEqual(cli.main(), 1)

        # 灵巧手未使能或 Revo2Client 构造异常时应失败返回 1
        self.sdk_state["upper_body_sub_count"] = 1

        def _tool_init_disabled(sub_self, handler, *args, **kwargs):
            orig_init_tool(sub_self, handler, *args, **kwargs)
            self._emit_hand([0, 1000, 0, 0, 0, 0], enable_state=0)

        with mock.patch.object(self.sdk.ChannelSubscriber_JointStates_, "InitChannel", _joint_init_and_emit), \
             mock.patch.object(self.sdk.ChannelSubscriber_ToolStates_, "InitChannel", _tool_init_disabled), \
             mock.patch.object(sys, "argv", ["grasp_demo", "--check-sdk", "--check-timeout", "0.2"]):
            self.assertEqual(cli.main(), 1)

        self.sdk_state["revo2_init_error"] = RuntimeError("revo2 unavailable")
        with mock.patch.object(self.sdk.ChannelSubscriber_JointStates_, "InitChannel", _joint_init_and_emit), \
             mock.patch.object(self.sdk.ChannelSubscriber_ToolStates_, "InitChannel", _tool_init_and_emit), \
             mock.patch.object(sys, "argv", ["grasp_demo", "--check-sdk", "--check-timeout", "0.2"]):
            self.assertEqual(cli.main(), 1)


if __name__ == "__main__":
    unittest.main()
