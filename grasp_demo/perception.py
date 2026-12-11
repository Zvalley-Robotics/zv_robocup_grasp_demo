"""通过 zv_robot_sdk 请求实时检测，再用 DDS TF 树将检测位姿转换到躯干系。"""

from __future__ import annotations

import time
from math import hypot, isfinite

import numpy as np

from catch_lib.catch_base import CatchPhase, Config, matrix_to_quat, quat_to_matrix

from .errors import GraspRetry


DETECT_WINDOW_SEC = 3.0


def _wait_for_detection(robot, name: str) -> dict:
    robot.catch_phase = CatchPhase.DETECTION

    print(f"[检测] 通过 {Config.DETECT_SERVICE} 请求检测，等待 {name!r}")
    deadline = time.monotonic() + DETECT_WINDOW_SEC
    last_error = None
    while time.monotonic() < deadline:
        robot._check_grasp_progress()
        if robot._pause_for_tracked_hand():
            time.sleep(Config.MAIN_LOOP_INTERVAL)
            continue
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            break
        rpc_timeout = min(Config.DETECT_RPC_TIMEOUT, max(0.2, remaining))
        try:
            objects = robot.detect_objects(timeout=rpc_timeout)
        except Exception as exc:
            last_error = str(exc)
            time.sleep(min(Config.MAIN_LOOP_INTERVAL, max(0.0, deadline - time.monotonic())))
            continue

        if objects is None:
            objects = []
        for item in reversed(list(objects)):
            label = (getattr(item, "name", "") or getattr(item, "child_frame_id", "") or "").strip()
            if label == name:
                pose = item.pose
                return {
                    "name": getattr(item, "name", ""),
                    "child_frame_id": getattr(item, "child_frame_id", ""),
                    "frame_id": getattr(item, "frame_id", ""),
                    "position": list(pose.position),
                    "orientation": list(pose.orientation),
                }
        time.sleep(min(Config.MAIN_LOOP_INTERVAL, max(0.0, deadline - time.monotonic())))

    if last_error:
        raise GraspRetry(f"检测窗口内未找到 {name!r}（最近检测异常：{last_error}）")
    raise GraspRetry(f"检测窗口内未找到 {name!r}")


def _parse_pose(position, orientation):
    p = np.asarray(position, dtype=float)
    q = np.asarray(orientation, dtype=float)
    if p.shape != (3,) or q.shape != (4,) or not np.isfinite(p).all():
        raise ValueError("位置或四元数无效")
    norm = hypot(*q)
    if not isfinite(norm) or norm < 1e-9:
        raise ValueError("四元数无效")
    return p, q / norm


def detect_target(robot, name: str, camera_frame: str | None = None) -> dict:
    """返回本轮目标在 torso_link 中的位置和 XYZW 四元数。"""
    item = _wait_for_detection(robot, name)
    frame = item.get("frame_id")
    if not isinstance(frame, str) or not frame or frame.startswith("/") or any(c.isspace() for c in frame):
        raise GraspRetry(f"{name!r} 的检测结果缺少有效的相机 frame_id")
    if frame == Config.BASE_FRAME:
        raise GraspRetry(f"{name!r} 的检测结果应使用相机光学帧，实际为 {frame!r}")
    if camera_frame is not None and frame != camera_frame:
        raise GraspRetry(f"YOLO 相机帧为 {frame!r}，与 --camera-frame {camera_frame!r} 不符")
    try:
        position, quaternion = _parse_pose(item.get("position"), item.get("orientation"))
    except (TypeError, ValueError, OverflowError) as exc:
        raise GraspRetry(f"{name!r} 在 {frame!r} 中的检测位姿无效") from exc

    # 检测结果不包含图像时间戳，通过 SDK HandTransformClient 取最新相机变换。
    try:
        t_pos, t_quat = robot.lookup_transform(
            Config.BASE_FRAME, frame,
            max_age_ms=int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000)),
        )
    except Exception as exc:
        raise GraspRetry(f"相机 TF 不可用（{frame} → {Config.BASE_FRAME}），请核对 URDF 和 YOLO 帧名（{exc}）") from exc

    try:
        translation, rotation_q = _parse_pose(t_pos, t_quat)
        rotation = quat_to_matrix(rotation_q)
        pos = rotation @ position + translation
        quat = matrix_to_quat(rotation @ quat_to_matrix(quaternion))
        pos, quat = _parse_pose(pos, quat)
    except (TypeError, ValueError, OverflowError) as exc:
        raise GraspRetry(f"相机 TF 变换后的位姿无效（{frame} → {Config.BASE_FRAME}）") from exc

    print(f"[TF] {name!r} 位置 {position.tolist()} m（{frame}）→ {pos.tolist()} m（{Config.BASE_FRAME}）")
    return {"pos": pos, "quat": quat}
