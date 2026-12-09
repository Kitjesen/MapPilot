"""Lightweight online 3D semantic landmark graph, snapshot store, and room priors."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2

from decision.semantic_navigation import _rust_kernels as _rk
from decision.semantic_navigation.route_review import select_uniform_history
from runtime.msgs.numpy_compat import np

_ROOM_WEIGHTS: dict[str, dict[str, float]] = {
    "bathroom": {"toilet": 2.2, "sink": 1.3, "bathtub": 1.8, "shower": 1.8},
    "bedroom": {"bed": 2.4, "desk": 0.7, "chair": 0.4},
    "living_room": {"sofa": 2.2, "television": 1.6, "chair": 0.5},
    "kitchen": {"refrigerator": 2.0, "microwave": 1.6, "stove": 2.0, "sink": 0.7},
    "dining": {"dining table": 2.0, "chair": 0.7},
    "office": {"desk": 1.8, "chair": 0.9, "sofa": 0.9, "television": 0.8, "potted plant": 0.6},
    "qc_lab": {
        "cmm machine": 2.5,
        "workbench": 1.4,
        "cabinet": 1.2,
        "tool cart": 1.0,
    },
    "electrical_room": {
        "server rack": 2.5,
        "electrical cabinet": 2.5,
        "fire extinguisher": 0.8,
        "desk": 0.6,
    },
    "loading_dock": {
        "forklift": 2.5,
        "pallet": 2.0,
        "barrel": 1.8,
        "crate": 1.4,
        "fire extinguisher": 0.8,
    },
    "charging_bay": {
        "charging station": 2.6,
        "cabinet": 1.0,
        "tool cart": 0.8,
    },
    "assembly_area": {
        "conveyor belt": 2.5,
        "industrial machine": 1.8,
        "traffic cone": 0.8,
    },
    "warehouse_racks": {
        "storage rack": 2.4,
        "shelf": 2.0,
        "rack": 2.0,
        "pallet": 1.4,
        "crate": 1.2,
    },
    "machining_bay": {
        "cnc machine": 2.4,
        "industrial machine": 2.2,
        "machine": 1.8,
        "safety fence": 1.2,
    },
    "workbench_area": {
        "workbench": 2.2,
        "tool cart": 2.0,
        "cart": 1.6,
        "cabinet": 1.2,
    },
    "exterior_yard": {
        "delivery truck": 2.2,
        "truck": 2.0,
        "car": 1.8,
        "guardhouse": 1.8,
        "vending machine": 1.8,
        "bench": 1.5,
        "bike rack": 1.6,
    },
}

_ROOM_NAMES: tuple[str, ...] = tuple(_ROOM_WEIGHTS.keys())

_TARGET_ROOM_AFFINITY: dict[str, dict[str, float]] = {
    "toilet": {"bathroom": 0.25, "bedroom": 0.05, "living_room": -0.15, "kitchen": -0.25, "dining": -0.18, "office": -0.15},
    "bathtub": {"bathroom": 0.25, "bedroom": 0.04, "kitchen": -0.25, "living_room": -0.18},
    "shower": {"bathroom": 0.25, "bedroom": 0.04, "kitchen": -0.25, "living_room": -0.18},
    "bed": {"bedroom": 0.25, "living_room": -0.12, "kitchen": -0.25, "bathroom": -0.22},
    "sofa": {"living_room": 0.25, "office": 0.18, "bedroom": -0.05, "kitchen": -0.22, "bathroom": -0.25},
    "television": {"living_room": 0.22, "office": 0.16, "bedroom": 0.10, "kitchen": -0.20, "bathroom": -0.25},
    "chair": {"dining": 0.22, "living_room": 0.16, "office": 0.18, "bedroom": 0.08, "bathroom": -0.22},
    "houseplant": {"living_room": 0.20, "office": 0.16, "dining": 0.12, "bedroom": 0.10, "bathroom": -0.18},
    "sink": {"bathroom": 0.22, "kitchen": 0.20, "bedroom": -0.18, "living_room": -0.18},
    "refrigerator": {"kitchen": 0.25, "office": 0.14, "dining": 0.08, "bathroom": -0.25, "bedroom": -0.25},
    "microwave": {"kitchen": 0.25, "dining": 0.08, "bathroom": -0.25, "bedroom": -0.25},
    "stove": {"kitchen": 0.25, "dining": 0.08, "bathroom": -0.25, "bedroom": -0.25},
    "table": {"dining": 0.22, "living_room": 0.12, "office": 0.12, "bathroom": -0.25},
    "desk": {"office": 0.24, "bedroom": 0.16, "electrical_room": 0.10, "bathroom": -0.25, "kitchen": -0.22},
    "tool cart": {"workbench_area": 0.25, "qc_lab": 0.18, "machining_bay": 0.14, "charging_bay": 0.12, "warehouse_racks": -0.10, "exterior_yard": -0.20},
    "storage rack": {"warehouse_racks": 0.25, "workbench_area": -0.12, "machining_bay": -0.15, "exterior_yard": -0.18, "electrical_room": -0.10},
    "workbench": {"workbench_area": 0.25, "qc_lab": 0.20, "machining_bay": 0.12, "warehouse_racks": -0.12, "exterior_yard": -0.22},
    "cnc machine": {"machining_bay": 0.25, "workbench_area": 0.10, "warehouse_racks": -0.15, "exterior_yard": -0.22},
    "cmm machine": {"qc_lab": 0.26, "machining_bay": 0.10, "office": -0.15, "exterior_yard": -0.22},
    "server rack": {"electrical_room": 0.26, "warehouse_racks": -0.15, "exterior_yard": -0.22},
    "electrical cabinet": {"electrical_room": 0.26, "charging_bay": 0.10, "office": -0.15, "exterior_yard": -0.18},
    "charging station": {"charging_bay": 0.26, "workbench_area": 0.08, "office": -0.15, "exterior_yard": -0.18},
    "forklift": {"loading_dock": 0.26, "warehouse_racks": 0.14, "office": -0.22},
    "barrel": {"loading_dock": 0.24, "exterior_yard": 0.12, "office": -0.22},
    "pallet": {"loading_dock": 0.22, "warehouse_racks": 0.16, "office": -0.20},
    "conveyor belt": {"assembly_area": 0.26, "machining_bay": 0.12, "office": -0.20},
    "fire extinguisher": {"loading_dock": 0.12, "electrical_room": 0.12, "machining_bay": 0.10, "workbench_area": 0.10},
    "vending machine": {"exterior_yard": 0.24, "office": 0.10, "machining_bay": -0.15},
    "staircase": {"warehouse_racks": 0.08, "machining_bay": 0.08, "workbench_area": 0.08},
    "shipping container": {"exterior_yard": 0.25, "warehouse_racks": 0.06, "workbench_area": -0.18, "machining_bay": -0.20},
    "truck": {"exterior_yard": 0.25, "loading_dock": 0.12, "warehouse_racks": -0.20, "machining_bay": -0.22, "workbench_area": -0.22},
    "car": {"exterior_yard": 0.25, "warehouse_racks": -0.20, "machining_bay": -0.22, "workbench_area": -0.22},
}

_TARGET_SYNONYMS: tuple[tuple[tuple[str, ...], str], ...] = (
    (("toilet", "马桶", "坐便器"), "toilet"),
    (("bathtub", "bath tub", "浴缸"), "bathtub"),
    (("shower", "淋浴"), "shower"),
    (("bed", "床"), "bed"),
    (("sofa", "couch", "沙发"), "sofa"),
    (("television", "tv", "monitor", "电视"), "television"),
    (("houseplant", "potted plant", "plant", "绿植", "盆栽"), "houseplant"),
    (("armchair", "chair", "stool", "椅子", "座椅"), "chair"),
    (("refrigerator", "fridge", "冰箱"), "refrigerator"),
    (("microwave", "微波炉"), "microwave"),
    (("stove", "oven", "灶台"), "stove"),
    (("sink", "洗手池", "水槽"), "sink"),
    (("desk", "书桌", "办公桌"), "desk"),
    (("dining table", "table", "餐桌", "桌子", "茶几"), "table"),
    (("tool cart", "rolling cart", "工具车", "工具柜", "cart"), "tool cart"),
    (("server rack", "服务器机柜", "机柜"), "server rack"),
    (("storage rack", "warehouse rack", "货架", "储物架", "shelf", "rack"), "storage rack"),
    (("workbench", "workstation", "工作台", "实验台"), "workbench"),
    (("cmm machine", "三坐标", "测量机", "质检仪", "metrology"), "cmm machine"),
    (("cnc machine", "industrial machine", "machining center", "machining", "数控机床", "机床", "machine"), "cnc machine"),
    (("electrical cabinet", "switchgear", "配电柜", "开关柜", "高压柜"), "electrical cabinet"),
    (("charging station", "充电桩", "充电站", "充电位"), "charging station"),
    (("forklift", "叉车"), "forklift"),
    (("barrel", "drum", "油桶", "原料桶"), "barrel"),
    (("pallet", "栈板", "托盘"), "pallet"),
    (("conveyor belt", "conveyor", "传送带", "流水线"), "conveyor belt"),
    (("fire extinguisher", "灭火器"), "fire extinguisher"),
    (("vending machine", "售货机", "自动售货机"), "vending machine"),
    (("staircase", "stairs", "楼梯"), "staircase"),
    (("shipping container", "集装箱", "货柜", "container"), "shipping container"),
    (("delivery truck", "truck", "卡车", "货车"), "truck"),
    (("parked car", "car", "汽车", "轿车"), "car"),
)


def _match_target_key(instruction: str) -> str:
    lower = str(instruction or "").lower()
    for aliases, key in _TARGET_SYNONYMS:
        if any(tok in lower for tok in aliases):
            return key
    return ""


def _label_matches_query(label: str, query: str) -> bool:
    lbl = str(label or "").strip().lower()
    q = str(query or "").strip().lower()
    if not q:
        return True
    if not lbl:
        return False
    if q in lbl or lbl in q:
        return True
    q_key = _match_target_key(q)
    lbl_key = _match_target_key(lbl)
    return bool(q_key and lbl_key and q_key == lbl_key)


MIN_CONFIRMED_HITS = 2


@dataclass
class LandmarkNode:
    """Persistent 3D landmark node merged across multiple camera observations."""

    label: str
    x: float
    y: float
    z: float
    conf: float
    hits: int = 1

    @property
    def confirmed(self) -> bool:
        return self.hits >= MIN_CONFIRMED_HITS

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "z": round(self.z, 4),
            "conf": round(self.conf, 4),
            "hits": int(self.hits),
            "confirmed": self.confirmed,
            "provisional": not self.confirmed,
        }


@dataclass
class ViewSnapshot:
    """Sparse camera snapshot anchored to a map pose and inferred room."""

    snapshot_id: str
    x: float
    y: float
    z: float
    yaw: float
    room: str
    labels: tuple[str, ...]
    ts: float
    bgr: np.ndarray
    full_bgr: np.ndarray | None = None

    @property
    def note(self) -> str:
        return ",".join(self.labels[:3])

    def to_meta(self) -> dict[str, Any]:
        return {
            "snapshot_id": self.snapshot_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "z": round(self.z, 3),
            "yaw_deg": round(math.degrees(self.yaw), 1),
            "room": self.room,
            "labels": list(self.labels),
            "ts": round(self.ts, 3),
            "has_highres": self.full_bgr is not None,
        }


@dataclass
class VisitedNode:
    """Topological junction derived from recorded robot trajectory."""

    node_id: int
    x: float
    y: float
    z: float
    yaw: float
    visits: int = 1
    path_index: int = 0
    snapshot_id: str | None = None
    room: str = "unknown"
    rejected_branches: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "node_id": int(self.node_id),
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "z": round(self.z, 3),
            "yaw_deg": round(math.degrees(self.yaw), 1),
            "visits": int(self.visits),
            "path_index": int(self.path_index),
            "snapshot_id": self.snapshot_id,
            "room": self.room,
            "rejected_branches": list(self.rejected_branches),
        }


class OnlineSceneMemory:
    """Maintains observed 3D semantic landmarks, snapshots, and room priors online."""

    def __init__(
        self,
        max_nodes: int = 96,
        max_snapshots: int = 48,
        max_highres_snapshots: int = 12,
    ) -> None:
        self._max_nodes = max(16, int(max_nodes))
        self._max_snapshots = max(8, int(max_snapshots))
        self._max_highres = max(2, int(max_highres_snapshots))
        self._map_context: tuple[str, str, int] | None = None
        self._nodes: list[LandmarkNode] = []
        self._snapshots: list[ViewSnapshot] = []
        self._snapshot_seq: int = 0
        self._trajectory: list[tuple[float, float, float, float]] = []
        self._visited_nodes: list[VisitedNode] = []
        self._visited_edges: dict[tuple[int, int], float] = {}
        self._current_node_id: int | None = None
        self._left_path_index: int = 0
        self._segment_arc_m: float = 0.0
        self._revision: int = 0
        self._traj_rev: int = 0
        self._nodes_cache_sig: tuple[int, int] | None = None
        self._nodes_xy_cache: np.ndarray | None = None
        self._nodes_confs_cache: np.ndarray | None = None
        self._nodes_hits_cache: np.ndarray | None = None
        self._nodes_doors_cache: np.ndarray | None = None
        self._nodes_weights_cache: np.ndarray | None = None
        self._visited_cache_sig: tuple[int, int] | None = None
        self._visited_xyz_cache: np.ndarray | None = None
        self._visited_pidx_cache: np.ndarray | None = None
        self._traj_cache_sig: tuple[int, int] | None = None
        self._traj_xy_cache: np.ndarray | None = None

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def nodes(self) -> list[LandmarkNode]:
        return list(self._nodes)

    @property
    def snapshots(self) -> list[ViewSnapshot]:
        return list(self._snapshots)

    @property
    def visited_nodes(self) -> list[VisitedNode]:
        return list(self._visited_nodes)

    @property
    def current_node_id(self) -> int | None:
        return self._current_node_id

    @property
    def map_context(self) -> tuple[str, str, int] | None:
        return self._map_context

    def reset(self) -> None:
        self._nodes.clear()
        self._snapshots.clear()
        self._snapshot_seq = 0
        self._trajectory.clear()
        self._visited_nodes.clear()
        self._visited_edges.clear()
        self._current_node_id = None
        self._left_path_index = 0
        self._segment_arc_m = 0.0
        self._revision += 1
        self._traj_rev += 1

    def _ensure_nodes_cache(
        self,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        sig = (self._revision, len(self._nodes))
        if (
            self._nodes_cache_sig == sig
            and self._nodes_xy_cache is not None
            and self._nodes_confs_cache is not None
            and self._nodes_hits_cache is not None
            and self._nodes_doors_cache is not None
            and self._nodes_weights_cache is not None
        ):
            return (
                self._nodes_xy_cache,
                self._nodes_confs_cache,
                self._nodes_hits_cache,
                self._nodes_doors_cache,
                self._nodes_weights_cache,
            )
        if not self._nodes:
            self._nodes_xy_cache = np.empty((0, 2), dtype=np.float64)
            self._nodes_confs_cache = np.empty((0,), dtype=np.float64)
            self._nodes_hits_cache = np.empty((0,), dtype=np.int64)
            self._nodes_doors_cache = np.empty((0,), dtype=np.uint8)
            self._nodes_weights_cache = np.empty((0, len(_ROOM_NAMES)), dtype=np.float64)
        else:
            zero_row = [0.0] * len(_ROOM_NAMES)
            self._nodes_xy_cache = np.asarray([(n.x, n.y) for n in self._nodes], dtype=np.float64)
            self._nodes_confs_cache = np.asarray([n.conf for n in self._nodes], dtype=np.float64)
            self._nodes_hits_cache = np.asarray([n.hits for n in self._nodes], dtype=np.int64)
            self._nodes_doors_cache = np.asarray(
                [1 if n.label == "doorway" else 0 for n in self._nodes], dtype=np.uint8
            )
            # Gate room voting on MIN_CONFIRMED_HITS (node.confirmed) by zeroing provisional weights.
            self._nodes_weights_cache = np.asarray(
                [
                    (
                        [float(_ROOM_WEIGHTS[r].get(n.label.lower(), 0.0)) for r in _ROOM_NAMES]
                        if n.confirmed
                        else zero_row
                    )
                    for n in self._nodes
                ],
                dtype=np.float64,
            )
        self._nodes_cache_sig = sig
        return (
            self._nodes_xy_cache,
            self._nodes_confs_cache,
            self._nodes_hits_cache,
            self._nodes_doors_cache,
            self._nodes_weights_cache,
        )

    def _ensure_visited_cache(self) -> tuple[np.ndarray, np.ndarray]:
        sig = (self._traj_rev, len(self._visited_nodes))
        if (
            self._visited_cache_sig == sig
            and self._visited_xyz_cache is not None
            and self._visited_pidx_cache is not None
        ):
            return self._visited_xyz_cache, self._visited_pidx_cache
        if not self._visited_nodes:
            self._visited_xyz_cache = np.empty((0, 3), dtype=np.float64)
            self._visited_pidx_cache = np.empty((0,), dtype=np.int64)
        else:
            self._visited_xyz_cache = np.asarray(
                [(n.x, n.y, n.z) for n in self._visited_nodes], dtype=np.float64
            )
            self._visited_pidx_cache = np.asarray(
                [n.path_index for n in self._visited_nodes], dtype=np.int64
            )
        self._visited_cache_sig = sig
        return self._visited_xyz_cache, self._visited_pidx_cache

    def _ensure_traj_cache(self) -> np.ndarray:
        sig = (self._traj_rev, len(self._trajectory))
        if self._traj_cache_sig == sig and self._traj_xy_cache is not None:
            return self._traj_xy_cache
        self._traj_xy_cache = (
            np.asarray([(p[0], p[1]) for p in self._trajectory], dtype=np.float64)
            if self._trajectory
            else np.empty((0, 2), dtype=np.float64)
        )
        self._traj_cache_sig = sig
        return self._traj_xy_cache

    def get_visited_node(self, node_id: int) -> VisitedNode | None:
        for node in self._visited_nodes:
            if node.node_id == int(node_id):
                return node
        return None

    def record_pose(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        snapshot_id: str | None = None,
        spacing_m: float = 2.5,
        snap_frac: float = 0.6,
        max_floor_dz: float = 0.6,
        max_visited: int = 64,
    ) -> VisitedNode | None:
        """Append pose to trajectory and maintain a same-floor junction graph."""

        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return None
        rx, ry, rz, ryaw = float(x), float(y), float(z), float(yaw)
        if not self._trajectory:
            self._trajectory.append((rx, ry, rz, ryaw))
            room, _ = self.infer_zone_room(rx, ry, radius_m=3.0)
            first = VisitedNode(
                node_id=0,
                x=rx,
                y=ry,
                z=rz,
                yaw=ryaw,
                visits=1,
                path_index=0,
                snapshot_id=snapshot_id,
                room=room,
            )
            self._visited_nodes.append(first)
            self._current_node_id = 0
            self._left_path_index = 0
            self._segment_arc_m = 0.0
            self._revision += 1
            self._traj_rev += 1
            return first

        px, py, pz, _ = self._trajectory[-1]
        step_3d = math.sqrt((rx - px) ** 2 + (ry - py) ** 2 + (rz - pz) ** 2)
        if step_3d > 0.05:
            seg_xy = math.hypot(rx - px, ry - py)
            self._trajectory.append((rx, ry, rz, ryaw))
            if len(self._trajectory) > 2048:
                drop = len(self._trajectory) - 2048
                del self._trajectory[:drop]
                self._left_path_index = max(0, self._left_path_index - drop)
                for node in self._visited_nodes:
                    node.path_index = max(0, node.path_index - drop)
            self._segment_arc_m += seg_xy
            self._traj_rev += 1

        path_idx = len(self._trajectory) - 1
        snap_dist = float(snap_frac) * float(spacing_m)
        best: VisitedNode | None = None
        best_d = float("inf")
        if not self._visited_nodes:
            pass
        elif len(self._visited_nodes) < 128:
            dz_limit = float(max_floor_dz)
            for node in self._visited_nodes:
                if abs(rz - node.z) > dz_limit:
                    continue
                d = math.hypot(rx - node.x, ry - node.y)
                if d < best_d:
                    best_d = d
                    best = node
        else:
            v_xyz, _ = self._ensure_visited_cache()
            nearest = _rk.nearest_visited_node(v_xyz, rx, ry, rz, float(max_floor_dz))
            if nearest is not None:
                best = self._visited_nodes[nearest[0]]
                best_d = float(nearest[1])

        def _link_edge(a: int, b: int, arc_len: float) -> None:
            key = (a, b) if a < b else (b, a)
            prev = self._visited_edges.get(key)
            if prev is None or arc_len < prev:
                self._visited_edges[key] = round(float(arc_len), 3)

        if best is not None and best_d <= snap_dist and best.node_id != self._current_node_id:
            if self._current_node_id is not None:
                _link_edge(self._current_node_id, best.node_id, self._segment_arc_m)
            best.visits += 1
            best.path_index = path_idx
            self._current_node_id = best.node_id
            self._left_path_index = path_idx
            self._segment_arc_m = 0.0
            self._traj_rev += 1
        elif (best is None or best_d > float(spacing_m)) and len(self._visited_nodes) < int(max_visited):
            room, _ = self.infer_zone_room(rx, ry, radius_m=3.0)
            node = VisitedNode(
                node_id=len(self._visited_nodes),
                x=rx,
                y=ry,
                z=rz,
                yaw=ryaw,
                visits=1,
                path_index=path_idx,
                snapshot_id=snapshot_id,
                room=room,
            )
            self._visited_nodes.append(node)
            if self._current_node_id is not None:
                _link_edge(self._current_node_id, node.node_id, self._segment_arc_m)
            self._current_node_id = node.node_id
            self._left_path_index = path_idx
            self._segment_arc_m = 0.0
            self._revision += 1
            self._traj_rev += 1

        current = (
            self.get_visited_node(self._current_node_id)
            if self._current_node_id is not None
            else None
        )
        if current is not None:
            if snapshot_id and (
                current.snapshot_id is None
                or math.hypot(rx - current.x, ry - current.y) <= 1.0
            ):
                current.snapshot_id = snapshot_id
            room, _ = self.infer_zone_room(current.x, current.y, radius_m=3.0)
            if room != "unknown" and current.room != room:
                current.room = room
                self._revision += 1
        return current

    def mark_branch_rejected(self, node_id: int, branch: str) -> bool:
        """Record one rejected direction/branch against a visited node."""

        node = self.get_visited_node(node_id)
        tag = str(branch or "").strip()[:80]
        if node is None or not tag:
            return False
        if tag not in node.rejected_branches:
            node.rejected_branches.append(tag)
            del node.rejected_branches[:-8]
            self._revision += 1
        return True

    def visited_node_table(self, robot_pose: Sequence[float] | Any, *, limit: int = 12) -> list[dict[str, Any]]:
        """Summarize visited junction nodes relative to the current robot pose."""

        if hasattr(robot_pose, "x"):
            rx, ry, ryaw = float(robot_pose.x), float(robot_pose.y), float(robot_pose.yaw)
        else:
            rx, ry = float(robot_pose[0]), float(robot_pose[1])
            ryaw = float(robot_pose[3]) if len(robot_pose) >= 4 else 0.0

        k = min(len(self._visited_nodes), max(1, int(limit)))
        if k == 0:
            return []
        nodes = self._visited_nodes[:k]
        v_xyz, v_pidx = self._ensure_visited_cache()
        traj_xy = self._ensure_traj_cache()
        dists, bearings, walked = _rk.visited_node_metrics(v_xyz[:k], v_pidx[:k], traj_xy, rx, ry, ryaw)

        table: list[dict[str, Any]] = []
        for idx, node in enumerate(nodes):
            neighbors = sorted(
                b if a == node.node_id else a
                for (a, b) in self._visited_edges
                if node.node_id in (a, b)
            )
            table.append({
                "node_id": node.node_id,
                "x": round(node.x, 3),
                "y": round(node.y, 3),
                "z": round(node.z, 3),
                "dist_m": round(float(dists[idx]), 2),
                "rel_bearing_deg": round(float(bearings[idx]), 1),
                "visits": node.visits,
                "neighbors": neighbors,
                "return_walked_m": round(float(walked[idx]), 2),
                "snapshot_id": node.snapshot_id,
                "room": node.room,
                "rejected_branches": list(node.rejected_branches),
                "is_current": node.node_id == self._current_node_id,
            })
        return table

    def select_history_snapshots(
        self,
        max_frames: int = 4,
        *,
        key_snapshot_ids: Sequence[str] = (),
    ) -> list[ViewSnapshot]:
        """Return Uniform-K snapshots keeping start, latest, and junction key frames."""

        snaps = self._snapshots
        if not snaps:
            return []
        explicit_ids = {str(s).strip() for s in key_snapshot_ids if str(s).strip()}
        branch_ids = {
            node.snapshot_id
            for node in self._visited_nodes
            if node.snapshot_id and (node.visits > 1 or node.rejected_branches)
        }
        key_indices = [idx for idx, snap in enumerate(snaps) if snap.snapshot_id in explicit_ids]
        key_indices.extend(
            idx
            for idx, snap in enumerate(snaps)
            if snap.snapshot_id in branch_ids and snap.snapshot_id not in explicit_ids
        )
        return select_uniform_history(snaps, max_frames=max_frames, key_indices=key_indices)

    def bind_context(self, context: tuple[str, str, int] | None) -> bool:
        """Bind memory to a runtime navigation context; clear when map/boot changes."""
        cleared = False
        if self._map_context is not None and context is not None and context != self._map_context:
            self.reset()
            cleared = True
        if context is not None:
            self._map_context = (str(context[0]), str(context[1]), int(context[2]))
        return cleared

    def observe_landmark(self, label: str, xyz: tuple[float, float, float], conf: float = 0.5) -> None:
        lbl = str(label or "").strip().lower()
        if not lbl or len(xyz) < 3 or not all(math.isfinite(float(v)) for v in xyz[:3]):
            return
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        c = float(max(0.1, min(1.0, conf)))
        best: LandmarkNode | None = None
        if len(self._nodes) < 128:
            best_d = 1.2
            for node in self._nodes:
                if node.label != lbl:
                    continue
                d = math.hypot(node.x - x, node.y - y)
                if d <= best_d:
                    best_d = d
                    best = node
        else:
            node_xy, _, _, _, _ = self._ensure_nodes_cache()
            best_idx = _rk.match_landmark_2d(
                node_xy,
                np.asarray([1 if n.label == lbl else 0 for n in self._nodes], dtype=np.uint8),
                x,
                y,
                1.2,
            )
            if best_idx is not None:
                best = self._nodes[best_idx]
        if best is not None:
            w_old = best.conf * float(best.hits)
            w_tot = w_old + c
            best.x = (best.x * w_old + x * c) / w_tot
            best.y = (best.y * w_old + y * c) / w_tot
            best.z = (best.z * w_old + z * c) / w_tot
            best.hits += 1
            best.conf = max(best.conf, c)
            self._revision += 1
            return
        self._nodes.append(LandmarkNode(lbl, x, y, z, c, 1))
        if len(self._nodes) > self._max_nodes:
            self._nodes.sort(key=lambda n: (n.label == "doorway", n.confirmed, n.hits, n.conf))
            self._nodes.pop(0)
        self._revision += 1

    def record_snapshot(
        self,
        bgr: np.ndarray | None,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        labels: Sequence[str] = (),
        ts: float = 0.0,
        keep_full: bool = True,
    ) -> ViewSnapshot | None:
        """Retain a pose-anchored view thumbnail (plus high-res copy for newest views)."""
        if bgr is None or getattr(bgr, "size", 0) == 0:
            return None
        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return None
        rx, ry, rz, ryaw = float(x), float(y), float(z), float(yaw)
        if self._snapshots:
            last = self._snapshots[-1]
            ang_delta = abs(math.atan2(math.sin(ryaw - last.yaw), math.cos(ryaw - last.yaw)))
            if math.hypot(rx - last.x, ry - last.y) < 0.55 and ang_delta < math.radians(22.0):
                return None

        clean_labels = tuple(dict.fromkeys(str(lbl).strip().lower() for lbl in labels if str(lbl).strip()))
        room, _ = self.infer_zone_room(rx, ry, radius_m=3.0)
        thumb = cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
        self._snapshot_seq += 1
        snap = ViewSnapshot(
            snapshot_id=f"snap_{self._snapshot_seq:02d}",
            x=rx,
            y=ry,
            z=rz,
            yaw=ryaw,
            room=room,
            labels=clean_labels,
            ts=float(ts or 0.0),
            bgr=thumb,
            full_bgr=bgr.copy() if keep_full else None,
        )
        self._snapshots.append(snap)
        if len(self._snapshots) > self._max_snapshots:
            del self._snapshots[: -self._max_snapshots]
        cutoff = len(self._snapshots) - self._max_highres
        for idx in range(max(0, cutoff)):
            self._snapshots[idx].full_bgr = None
        self._revision += 1
        self.record_pose(rx, ry, rz, ryaw, snapshot_id=snap.snapshot_id)
        return snap

    def get_snapshot(self, snapshot_id: str) -> ViewSnapshot | None:
        key = str(snapshot_id or "").strip().lower()
        if not key:
            return None
        for snap in reversed(self._snapshots):
            if snap.snapshot_id.lower() == key:
                return snap
        return None

    def list_snapshots(
        self,
        *,
        room: str = "",
        label: str = "",
        limit: int = 12,
    ) -> list[dict[str, Any]]:
        room_f = str(room or "").strip().lower()
        out: list[dict[str, Any]] = []
        for snap in reversed(self._snapshots):
            resolved_room = snap.room
            if resolved_room == "unknown":
                resolved_room, _ = self.infer_zone_room(snap.x, snap.y, radius_m=3.0)
            if room_f and resolved_room.lower() != room_f:
                continue
            if label and not any(_label_matches_query(lbl, label) for lbl in snap.labels):
                continue
            meta = snap.to_meta()
            meta["room"] = resolved_room
            out.append(meta)
            if len(out) >= max(1, int(limit)):
                break
        return out

    def infer_zone_room(self, x: float, y: float, radius_m: float = 3.0) -> tuple[str, list[str]]:
        nearby = [
            node
            for node in self._nodes
            if node.label != "doorway" and math.hypot(node.x - x, node.y - y) <= radius_m
        ]
        if not nearby:
            return "unknown", []
        nearby.sort(key=lambda n: (n.confirmed, n.hits, n.conf), reverse=True)
        labels: list[str] = []
        for node in nearby:
            if node.label not in labels:
                labels.append(node.label)
        # Gate room voting on multi-frame hits so single-frame noise never pollutes zone priors.
        confirmed = [node for node in nearby if node.confirmed]
        if not confirmed:
            return "unknown", labels[:4]
        room_scores = {
            room: sum(weights.get(node.label.lower(), 0.0) * max(0.2, node.conf) for node in confirmed)
            for room, weights in _ROOM_WEIGHTS.items()
        }
        best_room, best_score = max(room_scores.items(), key=lambda kv: kv[1])
        if best_score <= 0.0:
            return "unknown", labels[:4]
        return best_room, labels[:4]

    def room_clusters(self, *, anchor_xy: tuple[float, float] = (0.0, 0.0)) -> list[dict[str, Any]]:
        """Group non-doorway 3D landmarks into room-level semantic zones."""
        if not any(n.label != "doorway" for n in self._nodes):
            return []
        node_xy, node_confs, node_hits, node_is_doorway, node_room_weights = self._ensure_nodes_cache()
        raw_clusters = _rk.cluster_room_nodes(
            node_xy,
            node_confs,
            node_hits,
            node_is_doorway,
            node_room_weights,
            len(_ROOM_NAMES),
            float(anchor_xy[0]),
            float(anchor_xy[1]),
            3.5,
        )
        result: list[dict[str, Any]] = []
        for best_room_idx, gx, gy, count, nearby_idx in raw_clusters:
            room = _ROOM_NAMES[best_room_idx] if best_room_idx is not None else "unknown"
            nearby_nodes = sorted(
                (self._nodes[i] for i in nearby_idx),
                key=lambda n: (n.confirmed, n.hits, n.conf),
                reverse=True,
            )
            labels: list[str] = []
            for node in nearby_nodes:
                if node.label not in labels:
                    labels.append(node.label)
            confirmed_cnt = sum(1 for node in nearby_nodes if node.confirmed)
            result.append({
                "room": room,
                "x": round(float(gx), 3),
                "y": round(float(gy), 3),
                "labels": labels[:4],
                "count": int(count),
                "confirmed_count": confirmed_cnt,
                "provisional": confirmed_cnt == 0,
            })
        return result

    def query_landmarks(
        self,
        query: str = "",
        *,
        room: str = "",
        limit: int = 8,
    ) -> list[dict[str, Any]]:
        """Query persisted 3D landmarks by target alias/substring or inferred room."""
        room_f = str(room or "").strip().lower()
        hits: list[dict[str, Any]] = []
        ordered = sorted(self._nodes, key=lambda n: (n.confirmed, n.hits, n.conf), reverse=True)
        for node in ordered:
            if not _label_matches_query(node.label, query):
                continue
            n_room, _ = self.infer_zone_room(node.x, node.y, radius_m=3.0)
            if room_f and n_room.lower() != room_f:
                continue
            hits.append({
                "label": node.label,
                "x": round(node.x, 3),
                "y": round(node.y, 3),
                "z": round(node.z, 3),
                "room": n_room,
                "conf": round(node.conf, 3),
                "hits": int(node.hits),
                "confirmed": node.confirmed,
                "provisional": not node.confirmed,
            })
            if len(hits) >= max(1, int(limit)):
                break
        return hits

    def frontier_room_prior(self, x: float, y: float, instruction: str) -> float:
        target_key = _match_target_key(instruction)
        room, _ = self.infer_zone_room(x, y, radius_m=3.0)
        adj = 0.0
        if target_key and room != "unknown":
            adj += _TARGET_ROOM_AFFINITY.get(target_key, {}).get(room, 0.0)
        if any(node.label == "doorway" and math.hypot(node.x - x, node.y - y) <= 2.4 for node in self._nodes):
            adj += 0.10
        return float(max(-0.25, min(0.35, adj)))

    def summarize_for_prompt(self, robot_xy: tuple[float, float], candidates: Sequence[Any] = ()) -> str:
        if not self._nodes:
            return ""
        clusters = self.room_clusters(anchor_xy=robot_xy)
        room_parts: list[str] = []
        for cluster in clusters[:4]:
            labels = cluster["labels"]
            if labels:
                if cluster.get("provisional"):
                    room_parts.append(f"area({','.join(f'{lbl}?' for lbl in labels[:3])})")
                else:
                    tag = cluster["room"] if cluster["room"] != "unknown" else "area"
                    room_parts.append(f"{tag}({','.join(labels[:3])})")

        cue_parts: list[str] = []
        for cand in list(candidates)[:6]:
            cx = float(cand["x"] if isinstance(cand, dict) else cand.x)
            cy = float(cand["y"] if isinstance(cand, dict) else cand.y)
            lbl = str(cand.get("label", "") if isinstance(cand, dict) else getattr(cand, "label", "")).strip()
            if not lbl:
                continue
            tags: list[str] = []
            if any(n.label == "doorway" and math.hypot(n.x - cx, n.y - cy) <= 2.4 for n in self._nodes):
                tags.append("doorway")
            room, _ = self.infer_zone_room(cx, cy, radius_m=3.0)
            if room != "unknown":
                tags.append(room)
            if tags:
                cue_parts.append(f"{lbl}={'/'.join(tags)}")

        sections: list[str] = []
        if room_parts:
            sections.append(f"Rooms: {'; '.join(room_parts)}.")
        if cue_parts:
            sections.append(f"Cues: {', '.join(cue_parts)}.")
        return " ".join(sections)[:280]

    def to_dict(self, *, include_provisional: bool = True) -> dict[str, Any]:
        nodes = self._nodes if include_provisional else [n for n in self._nodes if n.confirmed or n.label == "doorway"]
        return {
            "map_context": list(self._map_context) if self._map_context is not None else None,
            "revision": self._revision,
            "nodes": [n.to_dict() for n in nodes],
            "snapshots": [s.to_meta() for s in self._snapshots],
            "visited_nodes": [n.to_dict() for n in self._visited_nodes],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> OnlineSceneMemory:
        mem = cls()
        ctx = data.get("map_context")
        if isinstance(ctx, (list, tuple)) and len(ctx) >= 3:
            mem._map_context = (str(ctx[0]), str(ctx[1]), int(ctx[2]))
        for raw in data.get("nodes", ()) or ():
            if not isinstance(raw, Mapping):
                continue
            try:
                mem._nodes.append(LandmarkNode(
                    label=str(raw["label"]),
                    x=float(raw["x"]),
                    y=float(raw["y"]),
                    z=float(raw["z"]),
                    conf=float(raw.get("conf", 0.5)),
                    hits=max(1, int(raw.get("hits", 1))),
                ))
            except (KeyError, TypeError, ValueError):
                continue
        for raw in data.get("visited_nodes", ()) or ():
            if not isinstance(raw, Mapping):
                continue
            try:
                mem._visited_nodes.append(VisitedNode(
                    node_id=int(raw["node_id"]),
                    x=float(raw["x"]),
                    y=float(raw["y"]),
                    z=float(raw["z"]),
                    yaw=math.radians(float(raw.get("yaw_deg", 0.0))),
                    visits=max(1, int(raw.get("visits", 1))),
                    path_index=max(0, int(raw.get("path_index", 0))),
                    snapshot_id=(str(raw["snapshot_id"]) if raw.get("snapshot_id") else None),
                    room=str(raw.get("room") or "unknown"),
                    rejected_branches=[str(b) for b in (raw.get("rejected_branches") or ()) if str(b).strip()],
                ))
            except (KeyError, TypeError, ValueError):
                continue
        if mem._visited_nodes:
            mem._current_node_id = mem._visited_nodes[-1].node_id
        return mem

    def save_json(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps(self.to_dict(include_provisional=False), indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        return out

    @classmethod
    def load_json(
        cls,
        path: str | Path,
        *,
        expected_context: tuple[str, str, int] | None = None,
    ) -> OnlineSceneMemory:
        src = Path(path)
        if not src.exists():
            mem = cls()
            mem.bind_context(expected_context)
            return mem
        data = json.loads(src.read_text(encoding="utf-8"))
        mem = cls.from_dict(data)
        if expected_context is not None and mem.map_context is not None and mem.map_context != expected_context:
            fresh = cls()
            fresh.bind_context(expected_context)
            return fresh
        if expected_context is not None:
            mem.bind_context(expected_context)
        return mem
