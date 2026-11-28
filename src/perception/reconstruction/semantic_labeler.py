"""
semantic_labeler.py — 为点云注入语义标签

从场景图 JSON 解析物体 {label, position, extent}，
用最近邻匹配为点云每个点分配语义标签（Rust ``lingtu_vision_core`` 加速）。
"""

from __future__ import annotations

import json
import threading

import numpy as np

LABEL_BACKGROUND = "background"
LABEL_RADIUS_FACTOR = 1.5  # extent * factor = 最大匹配半径


def _py_label_cloud_nearest(
    points: np.ndarray,
    obj_centers: np.ndarray,
    obj_radii: np.ndarray,
) -> np.ndarray:
    """Pure-NumPy fallback assigning nearest object index within radius, or -1."""
    n = len(points)
    best_d2 = np.full(n, np.inf, dtype=np.float64)
    best_id = np.full(n, -1, dtype=np.int32)
    if n == 0 or len(obj_radii) == 0:
        return best_id

    px = points[:, 0]
    py = points[:, 1]
    pz = points[:, 2]
    for i in range(len(obj_radii)):
        r = float(obj_radii[i])
        if r <= 0.0:
            continue
        cx, cy, cz = float(obj_centers[i, 0]), float(obj_centers[i, 1]), float(obj_centers[i, 2])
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
    return best_id


class SemanticLabeler:
    """解析场景图，按距离为点云分配语义标签。"""

    def __init__(self):
        self._objects: list[dict] = []
        self._centers = np.empty((0, 3), dtype=np.float64)
        self._radii = np.empty((0,), dtype=np.float64)
        self._palette: list[str] = [LABEL_BACKGROUND]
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
            radius = max(extent) * LABEL_RADIUS_FACTOR if extent else 0.75
            parsed.append({
                "label": label,
                "position": np.array(pos, dtype=np.float32),
                "radius": float(radius),
            })

        if parsed:
            centers = np.asarray([o["position"] for o in parsed], dtype=np.float64)
            radii = np.asarray([o["radius"] for o in parsed], dtype=np.float64)
            palette = [LABEL_BACKGROUND, *(o["label"] for o in parsed)]
        else:
            centers = np.empty((0, 3), dtype=np.float64)
            radii = np.empty((0,), dtype=np.float64)
            palette = [LABEL_BACKGROUND]

        with self._lock:
            self._objects = parsed
            self._centers = centers
            self._radii = radii
            self._palette = palette

        return len(parsed)

    def label_cloud(self, xyzrgb: np.ndarray) -> list[str]:
        """为 (N, 3+) 点云中每个点分配语义标签。"""
        n = len(xyzrgb)
        if n == 0:
            return []

        with self._lock:
            centers = self._centers
            radii = self._radii
            palette = self._palette

        if len(radii) == 0:
            return [LABEL_BACKGROUND] * n

        best_id = _label_cloud_nearest(xyzrgb, centers, radii)
        return list(map(palette.__getitem__, (best_id + 1).tolist()))

    @property
    def object_count(self) -> int:
        with self._lock:
            return len(self._objects)


from kernels.perception.vision_core.loader import load_vision_fn

_label_cloud_nearest = load_vision_fn("label_cloud_nearest", _py_label_cloud_nearest)
