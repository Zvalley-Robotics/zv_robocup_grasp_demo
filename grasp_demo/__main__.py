"""比赛抓取 Demo 的命令行入口（100% 纯 zv_robot_sdk + DDS，0 ROS 2 运行时依赖）。"""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from pathlib import Path


WORKSPACE = Path(__file__).resolve().parents[1]


def _check_ik_binding(sdk_dir: str | None) -> int:
    """检查 zv_robot_sdk_python 及 HandSkillClient 接口是否可用（无动作）。"""
    from catch_lib.sdk_bridge import load_sdk

    try:
        zv = load_sdk(sdk_dir)
    except ImportError as exc:
        print(f"[IK] 加载 zv_robot_sdk_python 失败：{exc}", file=sys.stderr)
        return 1
    required = (
        "HandSkillClient",
        "HandTransformClient",
        "HandPose",
        "HandSide",
        "Revo2Client",
        "ChannelPublisher_Float64MultiArray_",
        "Float64MultiArray_",
    )
    missing = [name for name in required if not hasattr(zv, name)]
    if missing:
        print(f"[IK] zv_robot_sdk_python 缺少必要符号：{', '.join(missing)}", file=sys.stderr)
        return 1
    print(f"[IK] zv_robot_sdk_python 接口：{getattr(zv, '__file__', '<module>')}")
    print("[IK] HandSkillClient / HandTransformClient / Revo2Client / Float64MultiArray_ 就绪")
    return 0


def _run_sdk_check(args) -> int:
    """无动作检查：100% 纯 SDK/DDS 逐项核对通道与 RPC（0 ROS 2 依赖）。"""
    from catch_lib.catch_base import Config, JOINT_COUNT, RIGHT_ARM_JOINTS
    from catch_lib.joint_map import semantic_joint_name
    from catch_lib.sdk_bridge import (
        create_upper_body_publisher,
        init_channel_factory,
        is_real_sdk_active,
        load_sdk,
        pin_native_objects,
    )

    results: list[tuple[str, bool, str]] = []

    def record(label: str, ok: bool, detail: str):
        results.append((label, ok, detail))
        status = "PASS" if ok else "FAIL"
        print(f"[SDK自检][{status}] {label}: {detail}")

    try:
        zv = load_sdk(args.sdk_dir)
        record("SDK加载", True, getattr(zv, "__file__", "zv_robot_sdk_python"))
    except Exception as exc:
        record("SDK加载", False, str(exc))
        return 1

    try:
        dom, uri, iface = init_channel_factory(
            zv,
            domain_id=args.domain_id,
            dds_uri=args.dds_uri,
            network_interface=args.network_interface,
        )
        record("DDS初始化", True, f"domain={dom}, uri={uri or '<auto>'}, iface={iface or '<auto>'}")
    except Exception as exc:
        record("DDS初始化", False, str(exc))
        return 1

    joint_sub = zv.ChannelSubscriber_JointStates_(Config.SDK_JOINT_STATE_TOPIC)
    tool_sub = zv.ChannelSubscriber_ToolStates_(Config.SDK_TOOL_STATE_TOPIC)
    hand_client = zv.HandSkillClient()
    hand_client.SetTimeout(max(Config.IK_CALL_TIMEOUT, Config.DETECT_RPC_TIMEOUT) + 4.0)
    tf_client = zv.HandTransformClient()
    revo2_client = None
    revo2_err = None
    try:
        revo2_client = zv.Revo2Client()
    except Exception as exc:
        revo2_err = str(exc)
    upper_pub = None

    joint_lock = threading.Lock()
    joint_map: dict[str, float] = {}
    tool_lock = threading.Lock()
    tool_state_info: dict[str, object] = {}
    check_closed = False

    def on_joints(msg):
        if check_closed:
            return
        with joint_lock:
            for js in msg.states_:
                sem = semantic_joint_name(js.joint_name_)
                if sem in RIGHT_ARM_JOINTS:
                    joint_map[sem] = float(js.position_)

    def on_tool(msg):
        if check_closed:
            return
        with tool_lock:
            for st in msg.states_:
                if st.name_ in Config.HAND_STATE_NAMES:
                    tool_state_info["name"] = st.name_
                    tool_state_info["enable_state"] = int(st.enable_state_)
                    tool_state_info["actpos"] = list(st.actpos_)

    try:
        joint_sub.InitChannel(on_joints, Config.SDK_DDS_QUEUE_LEN, Config.SDK_DDS_RELIABLE)
        tool_sub.InitChannel(on_tool, Config.SDK_DDS_QUEUE_LEN, Config.SDK_DDS_RELIABLE)

        upper_err = None
        try:
            upper_pub = create_upper_body_publisher(zv, Config.SDK_UPPER_BODY_TOPIC)
        except Exception as exc:
            upper_err = str(exc)

        deadline = time.monotonic() + float(args.check_timeout)
        while time.monotonic() < deadline:
            with joint_lock:
                j_ok = len(joint_map) == JOINT_COUNT
            with tool_lock:
                t_ok = (
                    bool(tool_state_info)
                    and len(tool_state_info.get("actpos", [])) == Config.HAND_DOF_COUNT
                )
            u_ok = upper_pub is not None and upper_pub.get_matched_subscriber_count() > 0
            if j_ok and t_ok and u_ok:
                break
            time.sleep(0.05)

        with joint_lock:
            covered = len(joint_map)
        record(
            "关节反馈DDS",
            covered == JOINT_COUNT,
            f"{Config.SDK_JOINT_STATE_TOPIC} 覆盖 {covered}/{JOINT_COUNT} 个右臂关节",
        )

        with tool_lock:
            t_info = dict(tool_state_info)
        tool_ok = (
            revo2_client is not None
            and bool(t_info)
            and len(t_info.get("actpos", [])) == Config.HAND_DOF_COUNT
            and t_info.get("enable_state") == 1
        )
        revo2_desc = "ok" if revo2_client is not None else (revo2_err or "未就绪")
        record(
            "灵巧手SDK",
            tool_ok,
            f"Revo2Client={revo2_desc}, state={t_info or '无回读'}",
        )

        if upper_pub is None:
            record("上肢控制DDS", False, upper_err or "upper_body_target DDS 初始化失败")
        else:
            upper_subs = int(upper_pub.get_matched_subscriber_count())
            record(
                "上肢控制DDS",
                upper_subs > 0,
                f"{Config.SDK_UPPER_BODY_TOPIC} backend={getattr(upper_pub, 'backend', 'dds')}, "
                f"subscribers={upper_subs}",
            )

        hr_pose = None
        try:
            hr_pose = tf_client.LookupTransform(
                Config.BASE_FRAME, Config.HAND_FRAME,
                int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000)),
            )
            record(
                "TF(末端HR)",
                True,
                f"{Config.BASE_FRAME}->{Config.HAND_FRAME} pos={list(hr_pose.position)}",
            )
        except Exception as exc:
            record("TF(末端HR)", False, f"{Config.BASE_FRAME}->{Config.HAND_FRAME}: {exc}")

        try:
            ref_pose = tf_client.LookupTransform(
                Config.BASE_FRAME, Config.YAW_REF_FRAME,
                int(round(Config.FEEDBACK_STALE_TIMEOUT * 1000)),
            )
            record(
                "TF(肩参考)",
                True,
                f"{Config.BASE_FRAME}->{Config.YAW_REF_FRAME} pos={list(ref_pose.position)}",
            )
        except Exception as exc:
            record("TF(肩参考)", False, f"{Config.BASE_FRAME}->{Config.YAW_REF_FRAME}: {exc}")

        try:
            detected = hand_client.DetectObjects(Config.DETECT_RPC_TIMEOUT)
            names = [getattr(o, "name", "") for o in (detected or [])]
            record("Detect RPC", True, f"返回 {len(names)} 个目标: {names}")
        except Exception as exc:
            record("Detect RPC", False, str(exc))

        if hr_pose is not None:
            try:
                target = zv.HandPose()
                target.position = list(hr_pose.position)
                target.orientation = list(hr_pose.orientation)
                ik_res = hand_client.Solve(
                    zv.HandSide.Right, target, Config.IK_FRAME, Config.IK_CALL_TIMEOUT)
                ik_ok = (
                    bool(getattr(ik_res, "reachable", False))
                    and len(getattr(ik_res, "positions", [])) == JOINT_COUNT
                )
                record(
                    "IK RPC",
                    ik_ok,
                    f"reachable={getattr(ik_res, 'reachable', None)}, "
                    f"error_code={getattr(ik_res, 'error_code', None)}, "
                    f"msg={getattr(ik_res, 'message', '')}",
                )
            except Exception as exc:
                record("IK RPC", False, str(exc))
        else:
            record("IK RPC", False, "前置 TF(末端HR) 失败，跳过逆解校验")
    finally:
        check_closed = True
        if is_real_sdk_active():
            pin_native_objects(upper_pub, joint_sub, tool_sub, revo2_client, tf_client, hand_client)
        else:
            if upper_pub is not None:
                try:
                    upper_pub.close()
                except Exception:
                    pass
            for ch in (joint_sub, tool_sub):
                try:
                    ch.CloseChannel()
                except Exception:
                    pass

    passed = sum(1 for _, ok, _ in results if ok)
    print(f"[SDK自检] 汇总：{passed}/{len(results)} 项通过")
    return 0 if passed == len(results) else 1


def main() -> int:
    parser = argparse.ArgumentParser(
        prog="python -m grasp_demo",
        description="右臂真机抓取一轮并持物归位（zv_robot_sdk 纯 DDS 版）",
    )
    parser.add_argument("--object", default="orange", help="YOLO 检测类别名（默认 orange）")
    parser.add_argument("--camera-frame", type=str.strip, help="期望的彩色相机光学帧（默认读取检测结果）")
    parser.add_argument("--check-sdk", action="store_true", help="无动作全面自检纯 SDK/DDS 通道与 RPC")
    parser.add_argument("--check-ik", action="store_true", help="检查 zv_robot_sdk Python 接口与 HandSkillClient")
    parser.add_argument("--check-timeout", type=float, default=3.0, help="--check-sdk 等待 DDS 反馈超时（秒）")
    parser.add_argument("--sdk-dir", help="zv_robot_sdk 根目录或 current 目录（默认探测 ~/zv_robot_sdk/current）")
    parser.add_argument("--domain-id", type=int, help="覆盖 DDS Domain ID（默认读 ROS_DOMAIN_ID/ZV_DDS_DOMAIN_ID/100）")
    parser.add_argument("--dds-uri", help="覆盖 CycloneDDS XML URI（默认读 CYCLONEDDS_URI/工作空间配置）")
    parser.add_argument("--network-interface", help="指定 DDS 网卡名（未提供 dds_uri 时生效）")
    args = parser.parse_args()

    name = args.object.strip()
    if not name:
        parser.error("物体类别名不能为空")
    if args.camera_frame == "":
        parser.error("相机光学帧名不能为空")
    if args.check_timeout <= 0:
        parser.error("--check-timeout 必须大于 0")

    if not (args.check_ik or args.check_sdk) and os.environ.get("ALLOW_UNVALIDATED_MOTION") != "1":
        print("[失败] 完成实机标定和低速验证后，设置 ALLOW_UNVALIDATED_MOTION=1。", file=sys.stderr)
        return 1

    # 运动控制库随部署目录提供。
    sys.path.insert(0, str(WORKSPACE / "scripts"))
    try:
        if args.check_ik:
            return _check_ik_binding(args.sdk_dir)
        if args.check_sdk:
            return _run_sdk_check(args)
        from .controller import run_demo
    except (ImportError, RuntimeError) as exc:
        print(
            f"[失败] 无法初始化纯 SDK/DDS 运行依赖，请确认已安装包含原生 Float64MultiArray_ 与 Revo2Client 导出的 zv_robot_sdk（>= 1.0.22，或设置 ZV_ROBOT_SDK_DIR / --sdk-dir）（{exc}）",
            file=sys.stderr,
        )
        return 1

    return run_demo(
        name,
        args.camera_frame,
        sdk_dir=args.sdk_dir,
        domain_id=args.domain_id,
        dds_uri=args.dds_uri,
        network_interface=args.network_interface,
    )


if __name__ == "__main__":
    exit_code = main()
    try:
        from catch_lib.sdk_bridge import should_fast_exit
    except Exception:
        should_fast_exit = None
    if should_fast_exit is not None and should_fast_exit():
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(exit_code)
    raise SystemExit(exit_code)
