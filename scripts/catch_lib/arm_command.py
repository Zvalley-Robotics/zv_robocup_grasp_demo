"""
arm_command.py - upper_body_target 纯 DDS 指令下发原子层（共用库）

把「上肢目标发布」这一组原子能力抽出供控制器继承调用：

  - create_upper_body_pub：创建 rt/robot/t4_balance/upper_body_target 纯 DDS 发布器
  - _publish_ref：左臂 HOME + 右臂 7 关节拼 14 维一次性下发（相同目标去重）
  - _set_joint_target：关节目标下发闸门（形状/链路/反馈断流检查，唯一运动出口）
  - _move_joint：关节空间运动入口（放置/复位）
  - _hold_reference：冻结/解冻运动（发实测关节主动停住）

以 Mixin 方式混入 BaseActionController，宿主须在 __init__ 里调用
self._init_upper_body_command(Config, JOINT_COUNT)，并在初始化 SDK 后调用
self.create_upper_body_pub(self.zv)；宿主还须提供：
  comm_ok / dry_run / arm_disconnected / moved / realtime_joint /
  _note_op_error / _feedback_stale_reason / _mark_disconnected
Config 须含 SDK_UPPER_BODY_TOPIC / LEFT_ARM_HOME。
"""

from __future__ import annotations

import numpy as np

from .sdk_bridge import create_upper_body_publisher


class UpperBodyCommandMixin:
    """upper_body_target 纯 DDS 指令下发原子层：14 维 = 左臂 HOME + 右臂 7 关节。"""

    def _init_upper_body_command(self, config, joint_count):
        self._cmd_config = config
        self._cmd_joint_count = int(joint_count)
        self.q_target = None        # 右臂 7 维目标关节角（rad）
        self.ref_hold = False       # 冻结运动（发实测右臂关节主动停住）
        self._last_pub_q = None     # 最近一次发出去的右臂 7 关节（判目标是否变化）
        self.ref_pub = None

    def create_upper_body_pub(self, zv, topic=None):
        """创建 upper_body_target 纯 DDS 发布器（14 维 Float64MultiArray_）。"""
        target_topic = topic or self._cmd_config.SDK_UPPER_BODY_TOPIC
        self.ref_pub = create_upper_body_publisher(zv, topic=target_topic)
        return self.ref_pub

    def upper_body_subscriber_count(self) -> int:
        """返回 upper_body_target DDS 话题的匹配订阅者数量。"""
        if self.ref_pub is None:
            return 0
        return int(self.ref_pub.get_matched_subscriber_count())

    def close_upper_body_pub(self) -> None:
        """关闭 upper_body_target 纯 DDS 发布通道。"""
        if self.ref_pub is not None:
            try:
                self.ref_pub.close()
            except Exception:
                pass
            self.ref_pub = None

    def _publish_ref(self, q):
        """把左臂 HOME + 右臂 7 关节拼成 14 维 Float64MultiArray_ 一次性发到 upper_body_target。
        接口内部对每条指令做 100 帧@50Hz（≈UPPER_INTERP_SEC）线性插值，本地不再斜升、
        也不周期重发：相同目标重发会被 adapter 去重，不同目标重发会重启插值。
        腰/腿由 t4_balance 策略自己管；左臂无控制动作，恒发 HOME。dry-run 只记录不发布。"""
        arm = np.asarray(q, dtype=float)
        if arm.shape != (self._cmd_joint_count,):
            raise ValueError(f"上肢目标应为右臂 {self._cmd_joint_count} 关节")
        if (self._last_pub_q is not None
                and not np.any(np.abs(arm - self._last_pub_q) > 1e-6)):
            return  # 目标没变，不重发（避免重启 adapter 插值）
        if not self.dry_run:
            if self.ref_pub is None:
                raise RuntimeError("upper_body_target DDS 发布器尚未初始化")
            payload = ([float(v) for v in self._cmd_config.LEFT_ARM_HOME]
                       + [float(v) for v in arm])
            self.ref_pub.write(payload)
        self._last_pub_q = arm.copy()

    def _hold_reference(self, hold, tag="", arm_ff=None):
        """冻结/解冻运动。冻结时把当前实测右臂关节一次性发出去，让 adapter 把手臂插值回
        当前位置（主动停住，而不是走完上一条指令的目标）；解冻只清标志，下一条指令再
        一次性下发新目标。"""
        if self.ref_hold == hold:
            return
        self.ref_hold = hold
        if hold:
            q = np.asarray(self.realtime_joint, dtype=float).copy()
            if arm_ff is not None:
                q += np.asarray(arm_ff, dtype=float)
            self._publish_ref(q)
        if tag:
            extra = ""
            if hold and arm_ff is not None:
                extra = (f"（叠加补偿 {float(np.max(np.abs(np.asarray(arm_ff)))):.3f} rad）")
            print(f"[Ref] {tag}：{'暂停运动（发实测右臂关节主动停住）' if hold else '恢复运动'}{extra}")

    def _set_joint_target(self, q, tag):
        """一次性下发右臂 7 关节目标（非阻塞）。返回 0=已接受，非 0=未下发。
        接口内部插值，本地不做斜升：q_target 记下目标供到位/trim 判据用。"""
        q = np.asarray(q, dtype=float)
        if q.shape != (self._cmd_joint_count,):
            self._note_op_error(f"关节目标({tag})",
                                f"长度 {q.size}，应为 {self._cmd_joint_count}")
            return 1
        if self.abort_requests:
            return 2
        if self.arm_disconnected or not self.comm_ok():
            self._note_op_error(f"关节目标({tag})", "控制链路不可用")
            return 2
        stale = self._feedback_stale_reason()
        if stale is not None:
            # 阻塞运动/trim 重发也走这里：反馈断流时拒绝继续推参考
            self._mark_disconnected(stale)
            return 2
        self.q_target = q.copy()
        # 新目标一律解除冻结：冻结只挡「上一条指令的在途运动」，不该挡住新指令
        self.ref_hold = False
        self._publish_ref(q)
        # 这里是所有关节指令的唯一出口：只要接受过一次目标，退出就必须收臂，
        # 哪怕这一段后来判失败、没走到 exec_stage 末尾
        self.moved = True
        return 0

    def _move_joint(self, q, tag):
        """关节空间运动（放置/复位）：目标须是当前位姿的逆解，否则参考会跨解支跳变"""
        q = np.asarray(q, dtype=float)
        if q.shape != (self._cmd_joint_count,):
            self._note_op_error(f"movej({tag})",
                                f"关节角长度 {q.size}，应为 {self._cmd_joint_count}")
            return 1
        return self._set_joint_target(q, tag)
