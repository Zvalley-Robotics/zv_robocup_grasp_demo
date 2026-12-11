"""读取和原子写回右臂的阶段及接近点补偿缓存。"""

import json
import os

import numpy as np

from .catch_base import Config, JOINT_COUNT

TRIM_FF_VERSION = 4


class TrimTableMixin:
    def _load_trim_ff(self):
        """返回阶段缓存和接近点缓存。文件缺失、损坏或版本不匹配时返回空缓存。"""
        path = Config.TRIM_FF_FILE
        try:
            with open(path, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            return {}, []
        except Exception as exc:
            print(f"[Trim] 前馈缓存读取失败（{exc}），忽略：{path}")
            return {}, []
        if not isinstance(data, dict) or data.get("model") != Config.MODEL_ID:
            print(f"[Trim] 缓存模型不匹配（需要 {Config.MODEL_ID}），忽略：{path}")
            return {}, []
        if data.get("version") != TRIM_FF_VERSION:
            print(f"[Trim] 缓存版本不支持（需要 version={TRIM_FF_VERSION}，"
                  f"实际 version={data.get('version')}），忽略：{path}")
            return {}, []
        cache = {}
        for key, item in data.get("stages", {}).items():
            try:
                target = np.asarray(item["target"], dtype=float)
                comp = np.asarray(item["comp"], dtype=float)
            except Exception:
                continue
            if target.shape != (JOINT_COUNT,) or comp.shape != (JOINT_COUNT,):
                continue
            cache[key] = (target.copy(), np.clip(comp, -Config.TRIM_MAX, Config.TRIM_MAX))
        approach = []
        for item in data.get("approach", []):
            try:
                target = np.asarray(item["target"], dtype=float)
                comp = np.asarray(item["comp"], dtype=float)
            except Exception:
                continue
            if target.shape != (JOINT_COUNT,) or comp.shape != (JOINT_COUNT,):
                continue
            approach.append((target, np.clip(comp, -Config.TRIM_MAX, Config.TRIM_MAX)))
        approach = approach[-Config.APPROACH_FF_MAX_ITEMS:]
        if cache or approach:
            print(f"[Trim] 已加载右臂前馈缓存 {len(cache)} 阶段 / {len(approach)} 接近点：{path}")
        return cache, approach

    def _save_trim_ff(self):
        """先写临时文件，再原子替换缓存。"""
        path = Config.TRIM_FF_FILE
        tmp = path + ".tmp"
        try:
            parent = os.path.dirname(path)
            if parent:
                os.makedirs(parent, exist_ok=True)

            def dump(items):
                return [{"target": [float(v) for v in target],
                         "comp": [float(v) for v in comp]}
                        for target, comp in items]

            data = {"version": TRIM_FF_VERSION,
                    "model": Config.MODEL_ID,
                    "stages": {key: dump([item])[0] for key, item in self.trim_ff.items()},
                    "approach": dump(self.approach_ff)}
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            os.replace(tmp, path)
        except Exception as exc:
            print(f"[Trim] 前馈缓存写入失败（{exc}）：{path}")

    def _store_approach_ff_point(self, q_target, comp):
        """更新附近的接近点补偿或新增一条记录，随后写回缓存。"""
        if not Config.TRIM_FF_ENABLED or q_target is None or comp is None:
            return
        if not np.any(comp != 0.0):
            return
        target = np.asarray(q_target, dtype=float).copy()
        comp = np.clip(np.asarray(comp, dtype=float), -Config.TRIM_MAX, Config.TRIM_MAX)
        approach = self.approach_ff
        for i, (old_target, _old_comp) in enumerate(approach):
            if np.linalg.norm(target - old_target) < Config.APPROACH_FF_MERGE_DIST:
                approach[i] = (target, comp)
                self._save_trim_ff()
                return
        approach.append((target, comp))
        if len(approach) > Config.APPROACH_FF_MAX_ITEMS:
            approach.pop(0)
        self._save_trim_ff()
