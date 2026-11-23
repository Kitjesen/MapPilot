"""
semantic_labeler.py — 为点云注入语义标签

从场景图 JSON 解析物体 {label, position, extent}，
用最近邻匹配为点云每个点分配语义标签。
"""

import json
import threading

import numpy as np

LABEL_BACKGROUND = "background"
LABEL_RADIUS_FACTOR = 1.5   # extent * factor = 最大匹配半径


class SemanticLabeler:
    """解析场景图，按距离为点云分配语义标签。"""

    def __init__(self):
        self._objects: list[dict] = []   # [{label, position, radius}, ...]
        self._lock = threading.Lock()

    def update_from_scene_graph(self, scene_graph_json: str) -> int:
        """解析场景图 JSON，返回解析到的物体数量。"""
        try:
            sg = json.loads(scene_graph_json)
        except (json.JSONDecodeError, TypeError):
            return 0

        objects = sg.get("objects", [])
        parsed = []
        for obj in objects:
            pos = obj.get("position")
            label = obj.get("label", "unknown")
            extent = obj.get("extent", [0.5, 0.5, 0.5])
            if pos is None or len(pos) != 3:
                continue
            # 匹配半径 = 最大 extent 维度 * factor
            radius = max(extent) * LABEL_RADIUS_FACTOR if extent else 0.75
            parsed.append({
                "label": label,
                "position": np.array(pos, dtype=np.float32),
                "radius": float(radius),
            })

        with self._lock:
            self._objects = parsed

        return len(parsed)

    def label_cloud(self, xyzrgb: np.ndarray) -> list[str]:
        """
        为 (N, 6) 点云中每个点分配语义标签。

        Returns:
            labels: list of str，长度 N
        """
        n = len(xyzrgb)
        if n == 0:
            return []

        with self._lock:
            objects = list(self._objects)

        if not objects:
            return [LABEL_BACKGROUND] * n

        points = xyzrgb[:, :3]
        px = points[:, 0]
        py = points[:, 1]
        pz = points[:, 2]

        best_d2 = np.full(n, np.inf, dtype=np.float64)
        best_id = np.full(n, -1, dtype=np.int32)

        for i, obj in enumerate(objects):
            r = obj["radius"]
            if r <= 0.0:
                continue
            pos = obj["position"]
            cx = float(pos[0])
            cy = float(pos[1])
            cz = float(pos[2])
            # Inclusive AABB prefilter avoids missing boundary points under float32 rounding.
            in_box = (
                (px >= cx - r) & (px <= cx + r)
                & (py >= cy - r) & (py <= cy + r)
                & (pz >= cz - r) & (pz <= cz + r)
            )
            cand = np.flatnonzero(in_box)
            if len(cand) == 0:
                continue
            dx = px[cand].astype(np.float64) - cx
            dy = py[cand].astype(np.float64) - cy
            dz = pz[cand].astype(np.float64) - cz
            d2 = dx * dx + dy * dy + dz * dz
            better = (d2 < r * r) & (d2 < best_d2[cand])
            if better.any():
                hit = cand[better]
                best_d2[hit] = d2[better]
                best_id[hit] = i

        palette = [LABEL_BACKGROUND, *(obj["label"] for obj in objects)]
        return list(map(palette.__getitem__, (best_id + 1).tolist()))

    @property
    def object_count(self) -> int:
        with self._lock:
            return len(self._objects)
