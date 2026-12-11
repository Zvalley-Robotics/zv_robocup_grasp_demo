"""右臂抓取的查表前馈补偿。"""

import time

import numpy as np
from scipy.spatial.transform import Rotation

from .catch_base import BaseActionController, Config, JOINT_COUNT, TrimStallGuard, matrix_to_quat
from .trim_table import TrimTableMixin


class TrimActionController(TrimTableMixin, BaseActionController):
    """使用阶段和接近点缓存补偿右臂运动的残差。"""

    def _probe_grasp_empty(self):
        if self.catch_hand_action is None:
            return None
        # 重发同一个闭合目标以补偿首次发布失败，然后用位置回读判定抓空。
        if self._publish_hand_positions(
                self.catch_hand_action, tag="抓空探测-闭合", force=True) != 0:
            return None
        _, angles = self._wait_hand_settle(
            self.catch_hand_action, Config.GRASP_EMPTY_MARGIN, Config.EMPTY_PROBE_CLOSE_SETTLE)
        return self._empty_by_angles(angles)

    # ─── 前馈钩子的查表实现 ───

    def _init_ff(self):
        self.trim_ff, self.approach_ff = self._load_trim_ff()

    def _ff_record_point(self, q_target, comp, tag=""):
        self._store_approach_ff_point(q_target, comp)

    def _ff_wait_converged(self, q_target, comp, cand, key):
        if key is not None and Config.TRIM_FF_ENABLED:
            self.trim_ff[key] = (q_target.copy(), comp.copy())
            self._save_trim_ff()

    def _remember_high_ff(self, q_target, comp, tag):
        """高处航点记入前馈库：按到位（或超时）后的右臂关节残差更新累计补偿，
        写入与 APPROACH/下降点共用的接近点缓存（最近点匹配，不是固定阶段标签，
        因为高点随物品位置变化）。残差在容差内则沿用原补偿。"""
        if not Config.TRIM_FF_ENABLED or not self.joint_ready:
            return
        q_target = np.asarray(q_target, dtype=float)
        comp = np.zeros_like(q_target) if comp is None else np.asarray(comp, dtype=float).copy()
        err = q_target - np.asarray(self.realtime_joint, dtype=float)
        max_err = float(np.max(np.abs(err)))
        if max_err > Config.HIGH_ARRIVE_JOINT_TOL:
            comp = np.clip(
                comp + Config.APPROACH_FF_INIT_GAIN * err,
                -Config.TRIM_MAX, Config.TRIM_MAX)
        self._store_approach_ff_point(q_target, comp)
        print(f"[Trim] {tag} 已记录前馈：残差 {max_err:.3f} rad，补偿 "
              f"{float(np.max(np.abs(comp))):.3f} rad")

    def _nearest_approach_ff(self, q_target):
        """在历史接近点里找与当前逆解最接近的一个（右臂 7 关节欧氏距离）。
        不设距离门限：缓存非空就一定返回最近点的补偿。高处航点（抬升/高处平移）靠这份
        前馈抵消肩肘约 0.2rad 稳态下垂、且不迭代修正，门限会饿死它导致抬不到位；下垂补偿
        在较广姿态范围内都成立，故最近邻即可。返回 (comp, 距离)。"""
        best_comp, best_dist = None, float("inf")
        arm = np.asarray(q_target, dtype=float)
        for target, comp in self.approach_ff:
            d = float(np.linalg.norm(arm - target))
            if d < best_dist:
                best_dist, best_comp = d, comp
        if best_comp is None:
            return None, best_dist
        return best_comp.copy(), best_dist

    def _move_high_blocking(self, x, y, z, tag):
        """高处航点（阻塞）：让「HR 绕自身 z 轴转 -45° 得到的指向标」严格对准
        right_shoulder_roll_link -> 该航点 的三维方向（不是只对齐水平投影），再绕指向标自身自转 -90°
        （自转不改变指向，只定手掌/手指的滚转）。
        构造：R_torso_HR = A · Rz(45°) · Spin(m, -90°)，
        A 是把 HR x 轴最小旋转到 right_shoulder_roll_link->HR 单位向量的姿态，m = Rz(-45°)·x 为指向标轴，
        于是 R · m = A · e_x = right_shoulder_roll_link->HR，指向标零残差。姿态只在规划时按该构造求一次，
        到位不设位置/姿态残差修正，只按 HIGH_ARRIVE_JOINT_TOL 大致等到位。
        返回是否到位。"""
        ref = self._yaw_reference_xyz()
        if ref is None:
            print(f"{tag} 读不到 right_shoulder_roll_link，高处航点的指向标方向无定义，未下发")
            return False
        d = (np.array([float(x), float(y), float(z)]) - np.asarray(ref, dtype=float))
        norm = float(np.linalg.norm(d))
        if norm < 1e-6:
            print(f"{tag} 航点与 right_shoulder_roll_link 重合，指向标方向无定义，未下发")
            return False
        d = d / norm
        R_align = Rotation.align_vectors([d], [[1.0, 0.0, 0.0]])[0].as_matrix()
        R_yaw = Rotation.from_euler(
            "Z", Config.MOVE_SAFE_YAW_OFFSET_DEG, degrees=True).as_matrix()
        # 指向标轴在 HR 系下：Rz(-45°)·x；绕它自转 -90°
        marker_hr = Rotation.from_euler(
            "Z", -Config.MOVE_SAFE_YAW_OFFSET_DEG, degrees=True).as_matrix()[:, 0]
        R_spin = Rotation.from_rotvec(
            marker_hr * np.radians(-Config.MOVE_SAFE_SPIN_DEG)).as_matrix()
        R = R_align @ R_yaw @ R_spin
        quat = list(matrix_to_quat(R))
        target = self._clamp_fingertip_z([float(x), float(y), float(z)] + quat, tag)
        ok, q, _resolved, reason = self._plan_pose(target, orient_tol=0.0)
        if not ok:
            print(f"{tag} 目标不可达（{reason}，right_shoulder_roll_link->HR 方向 "
                  f"{np.round(d, 3).tolist()}），未下发")
            return False
        q = np.asarray(q, dtype=float)
        # 高处航点是过路点：只加一次性前馈偏置（不迭代修正、不额外等待窗口），
        # 本体肩/肘有约 0.2 rad 稳态下垂，不加前馈根本抬不到 MOVE_SAFE_Z
        comp, dist = self._nearest_approach_ff(q)
        if comp is None:
            comp = np.zeros_like(q)
        if self._set_joint_target(q + comp, tag) != 0:
            return False
        arrived, dev, _meas = self._wait_joint_window(
            q, Config.HIGH_ARRIVE_JOINT_TOL, Config.MOVE_WAIT_TIMEOUT)
        self.report_measured(tag)
        if arrived:
            tag_note = f"前馈命中（距离 {dist:.3f} rad）" if dist != float("inf") else "无历史前馈"
            print(f"{tag} 完成：最大关节偏差 {dev:.3f} rad（容差 "
                  f"{Config.HIGH_ARRIVE_JOINT_TOL:.3f}，{tag_note}）")
        else:
            print(f"{tag} 未到位：最大关节偏差 {dev:.3f} rad > "
                  f"{Config.HIGH_ARRIVE_JOINT_TOL:.3f}，不执行下一步")
        self._remember_high_ff(q, comp, tag)
        return arrived

    def _ff_initial_comp(self, q_target, cand, key):
        cached = self.trim_ff.get(key)
        # 只对「同一个原始目标」复用前馈：收尾回放的 entry["cmd"] 已含补偿，
        # q_target 与缓存里的原始目标不同，必须跳过，否则会二次补偿。
        if cached is not None:
            ff_target, ff_comp = cached
            if np.allclose(q_target, ff_target, atol=1e-4):
                return np.asarray(ff_comp, dtype=float).copy()
        return np.zeros(q_target.size)

    def _apply_approach_ff(self):
        """APPROACH 开局前馈：按逆解关节目标找最接近的历史接近点，直接把补偿预加进去。"""
        if not Config.TRIM_FF_ENABLED or self.catch_target_joint is None:
            return
        ff, dist = self._nearest_approach_ff(self.catch_target_joint)
        if ff is None:
            return
        if self._set_joint_target(self.catch_target_joint + ff, "approach 前馈") != 0:
            print("[Trim] approach 前馈下发失败，按无补偿执行")
            return
        self.approach_comp = ff
        print(f"[Trim] approach 前馈命中（关节距离 {dist:.3f} rad），最大预补偿 "
              f"{float(np.max(np.abs(ff))):.3f} rad")

    def _catch_descend_begin(self):
        """CATCH 下降起点：算下降点（物品抓取点 z + CATCH_Z，低于 DESCEND_Z_MIN 用下限）→
        指尖高度钳制 → 单次逆解 → 叠加当前前馈补偿后非阻塞下发，转入每拍轮询到位"""
        target = self.catch_target_pose
        descend = list(target)
        # 下降基准是物品抓取点高度（不含接近偏移 dz）：接近目标只是悬停点，
        # 下降点 = 抓取点高度 + 掌心偏置 CATCH_Z（HR 在指尖上方，故 CATCH_Z 为正）
        grasp_z = (self.catch_object_z if self.catch_object_z is not None
                   else float(target[2]))
        catch_z = Config.CATCH_Z_BY_OBJECT.get(self.round_object_name, Config.CATCH_Z)
        descend[2] = max(grasp_z + catch_z, Config.DESCEND_Z_MIN)
        if descend[2] > grasp_z + catch_z:
            print(f"[Catch] 抓取点 z {grasp_z:.3f}{catch_z:+.3f} 低于下限，"
                  f"下降点直接采用 {Config.DESCEND_Z_MIN:.3f}")
        print(f"[Catch] 抓取点高度 {grasp_z:.3f} → "
              f"下降点(z = 抓取点{grasp_z:.3f}{catch_z:+.3f}): {np.round(descend[:3], 3)}")
        descend = self._clamp_fingertip_z(descend, "[Catch] 下降")
        ok, q, adjusted, reason = self._plan_pose(descend)
        print(f"[Catch] 下降点{'可达' if ok else '无解'}：{reason}")
        if not ok:
            self._back_to_wait_pose(f"下降点不可达（{reason}），可尝试调整 CATCH_Z")
            return
        if adjusted is not None:
            descend = adjusted
        q = np.asarray(q, dtype=float)

        # 补偿基准：优先复用下降点附近的历史前馈（右臂关节最近的），没有就用
        # APPROACH 到位时冻结的补偿；命令 = 下降点逆解 + 补偿
        ff, dist = self._nearest_approach_ff(q)
        if ff is not None:
            comp = ff
            print(f"[Trim] catch 下降前馈命中（关节距离 {dist:.3f} rad），最大预补偿 "
                  f"{float(np.max(np.abs(ff))):.3f} rad")
        else:
            comp = (np.zeros(JOINT_COUNT) if self.catch_arm_comp is None
                    else np.asarray(self.catch_arm_comp, dtype=float).copy())
        code = self._set_joint_target(q + comp, "[Catch] 下降")
        if code != 0:
            self._back_to_wait_pose(f"下降运动下发失败（返回码 {code}）")
            return
        self.catch_descend_target = list(descend)
        self.catch_descend_joint = q.copy()
        self.catch_descend_comp = comp
        self.catch_descend_start = time.monotonic()
        self.catch_descend_stable_since = 0.0
        self.catch_descend_trim_count = 0
        self.catch_descend_stall_guard = TrimStallGuard()
        self.catch_descend_next_trim_time = (self.catch_descend_start
                                             + Config.CATCH_TRIM_INTERVAL)
        print(f"[Catch] 下降已非阻塞下发（叠加当前前馈补偿最大 "
              f"{float(np.max(np.abs(comp))):.3f} rad），开始轮询到位"
              f"（容差 {Config.CATCH_ARRIVE_DISTANCE}m，需连续停稳 "
              f"{Config.CATCH_DESCEND_STABLE}s，超时 {Config.CATCH_DESCEND_TIMEOUT}s）")
