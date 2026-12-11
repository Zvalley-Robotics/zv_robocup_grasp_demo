"""用右臂完成一轮抓取，持物回到 HOME。"""

from __future__ import annotations

import signal
import sys
import time

from catch_lib.catch_base import CatchPhase, Config, _signal_to_keyboard_interrupt
from catch_lib.sdk_bridge import pin_native_objects
from catch_lib.trim_motion import TrimActionController

from .errors import GraspAbort, GraspRetry
from .execution import execute_grasp, prepare_arm, retract_with_object
from .perception import detect_target
from .planning import plan_grasp


DEMO_APPROACH_MAX_SPEED = 0.10  # rad/s


class GraspDemoController(TrimActionController):
    open_hand_at_home = False
    at_preparation_pose = False
    retracting = False
    hand_enabled = False
    return_waypoint_reached = False

    def _check_grasp_progress(self):
        if self.abort_requests or not self.comm_ok():
            raise GraspAbort("抓取已中止")
        stale = self._feedback_stale_reason()
        if stale is not None:
            self._mark_disconnected(stale)
        if self.arm_disconnected:
            raise GraspRetry(f"抓取期间反馈断流（{self.disconnect_reason}）")

    def _pause_for_tracked_hand(self):
        if self.catch_phase == CatchPhase.DETECTION:
            if self._hand_in_frozen_box():
                raise GraspRetry("人手进入抓取区域，已停止本轮检测")
            return False
        return super()._pause_for_tracked_hand()

    def _enter_detection(self):
        if self.catch_phase == CatchPhase.APPROACH:
            residual = "无有效反馈"
            if self.joint_ready and self.catch_target_joint is not None:
                max_error = max(abs(target - actual) for target, actual in zip(
                    self.catch_target_joint, self.realtime_joint, strict=True))
                residual = f"{max_error:.4f} rad"
            print(f"[接近诊断] 最大关节残差 {residual}（上限 {Config.APPROACH_ARRIVE_JOINT_TOL:.3f} rad），"
                  f"最大关节速度 {self.joint_speed:.4f} rad/s（上限 {Config.APPROACH_ARRIVE_MAX_SPEED:.3f} rad/s）")
        raise GraspRetry("抓取阶段中断，重新检测目标")

    def _retry_empty_grasp(self):
        self._check_grasp_progress()
        self.reset_hand(self.round_object_name)
        raise GraspRetry("抓空或掉落，重新检测目标")

    def _back_to_wait_pose(self, reason):
        raise GraspRetry(reason)

    def _end_catch_round(self):
        raise GraspRetry("抬回或收臂过渡位未到达")

    def _on_tool_states(self, msg):
        self.hand_enabled = any(
            state.name_ in Config.HAND_STATE_NAMES and state.enable_state_ == 1
            for state in msg.states_
        )
        super()._on_tool_states(msg)

    def require_hand_feedback(self):
        if (not self.hand_enabled or not self.hand_state_valid
                or time.monotonic() - self.hand_state_stamp > Config.HAND_STATE_STALE_TIMEOUT):
            raise GraspRetry("右手未使能或位置反馈不可用，请检查灵巧手")

    def _catch_close_and_lift(self):
        self.require_hand_feedback()
        super()._catch_close_and_lift()

    def _publish_hand_positions(self, positions, tag="", force=False):
        code = super()._publish_hand_positions(positions, tag=tag, force=force)
        if code != 0:
            raise GraspRetry(f"{tag or '灵巧手指令'}下发失败（{code}）")
        return code

    def _probe_grasp_empty(self):
        started = time.monotonic()
        empty = super()._probe_grasp_empty()
        self.require_hand_feedback()
        if empty is None or self.hand_state_stamp <= started:
            raise GraspRetry("抓空探测缺少新的手指回读，无法确认夹持")
        return empty

    def _start_deliver(self):
        """确认握持后，从物品上方抬至收臂所需高度。"""
        self._check_grasp_progress()
        if self._hand_in_frozen_box():
            raise GraspRetry("人手进入抓取区域，暂停收臂")
        pose = self._measure_ee_pose()
        if pose is None:
            raise GraspRetry("读不到末端位姿，无法确认收臂高度")
        min_z = Config.MOVE_SAFE_Z - 0.01
        if pose[2] < min_z:
            if not self._move_high_blocking(pose[0], pose[1], Config.MOVE_SAFE_Z, "[收臂] 安全抬升"):
                raise GraspRetry("收臂前抬升未完成")
            # 高处航点用关节容差到位，末端可能仍在抬升。
            deadline = time.monotonic() + Config.UPPER_INTERP_SEC + Config.SETTLE_SEC
            while True:
                self._check_grasp_progress()
                if self._hand_in_frozen_box():
                    raise GraspRetry("人手进入抓取区域，暂停收臂")
                z = self._current_ee_z()
                if z is not None and z >= min_z:
                    break
                if time.monotonic() >= deadline:
                    raise GraspRetry("末端未达到收臂安全高度")
                time.sleep(Config.MAIN_LOOP_INTERVAL)
        self.require_hand_feedback()
        if self._empty_by_angles(self.realtime_hand_angle) is not False:
            raise GraspRetry("收臂前手指回读未确认持物")
        self.return_waypoint_reached = True

    def _return_after_grasp(self):
        if self.abort_requests or (self._is_holding_grasp() and not self.return_waypoint_reached):
            return False
        return self.retract_sequence()

    def _shutdown_motion(self):
        if not self.moved:
            return
        if not self.comm_ok() or self._feedback_stale_reason() is not None:
            print("[收尾] 反馈不可用，结束本轮，请现场确认手臂状态")
        elif (self.retracting or self._hand_in_frozen_box()
              or not (self.at_preparation_pose or self.return_waypoint_reached)):
            self._hold_reference(True, "本轮中止，保持当前关节位置")
            print("[收尾] 请现场确认物品和手臂位置后复位")
        else:
            self._return_after_grasp()


def run_grasp(robot, name, camera_frame=None):
    """从实物检测开始，首次确认后起手，再用刷新后的位姿执行。"""
    detect_target(robot, name, camera_frame)
    prepare_arm(robot, name)
    target = detect_target(robot, name, camera_frame)
    hover = plan_grasp(robot, name, target)
    execute_grasp(robot, hover)
    retract_with_object(robot)


def run_demo(
    name: str,
    camera_frame: str | None = None,
    *,
    sdk_dir: str | None = None,
    domain_id: int | None = None,
    dds_uri: str | None = None,
    network_interface: str | None = None,
) -> int:
    for name_of_signal in ("SIGTERM", "SIGHUP"):
        signum = getattr(signal, name_of_signal, None)
        if signum is not None:
            signal.signal(signum, _signal_to_keyboard_interrupt)

    robot = None
    default_speed_limit = Config.APPROACH_ARRIVE_MAX_SPEED
    Config.APPROACH_ARRIVE_MAX_SPEED = DEMO_APPROACH_MAX_SPEED
    try:
        robot = GraspDemoController(
            sdk_dir=sdk_dir,
            domain_id=domain_id,
            dds_uri=dds_uri,
            network_interface=network_interface,
        )
        if not robot.arm_connected:
            raise GraspRetry(f"控制链路未就绪（{robot.disconnect_reason}）")
        run_grasp(robot, name, camera_frame)
    except KeyboardInterrupt:
        print("[中止] 收到退出信号")
        return 130
    except (GraspAbort, GraspRetry, RuntimeError) as exc:
        print(f"[失败] {exc}", file=sys.stderr)
        return 1
    finally:
        Config.APPROACH_ARRIVE_MAX_SPEED = default_speed_limit
        if robot is not None:
            robot.shutdown()
            pin_native_objects(robot)

    print(f"[完成] 已抓取 {name} 并持物回到 HOME")
    return 0
