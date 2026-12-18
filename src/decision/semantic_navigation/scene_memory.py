"""Lightweight online 3D semantic landmark graph, snapshot store, and room priors."""

from __future__ import annotations

import base64
import json
import math
import re
import time
import uuid
from bisect import bisect_right
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict, dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Any

import cv2

from decision.semantic_navigation import _rust_kernels as _rk
from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    estimate_mark_normal,
    propose_inspection_views,
    score_frontiers_with_memory,
)
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.route_review import select_uniform_history
from memory.spatial.episodic import SiteEvent, compare_sites, in_time_range, summarize_episode
from memory.spatial.identity import (
    AppearanceCue,
    assess_site_identity,
    best_gallery_patch_match,
    bhattacharyya_sim,
    depth_foreground_mask,
    extract_crop_patches,
    extract_frame_appearances,
    extract_lab_hist,
    patch_mnn_score,
)
from memory.spatial.relations import LocatedEntity, TemporalRelationGraph
from memory.spatial.visibility import DepthView, Surface
from memory.storage.temporal_store import encode_jpeg, thumbnail_crop
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.numpy_compat import np
from runtime.msgs.scene import BELIEF_SIGMA_BASE, BELIEF_SIGMA_DEPTH_COEFF
from runtime.msgs.sensor import Image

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
    "armchair": {"living_room": 0.22, "office": 0.16, "bedroom": 0.12, "dining": 0.10, "bathroom": -0.22},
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
    "first aid kit": {"kitchen": 0.18, "workbench_area": 0.18, "office": 0.14},
    "traffic cone": {"kitchen": 0.14, "workbench_area": 0.16, "office": 0.10, "loading_dock": 0.16},
    "backpack": {"office": 0.20, "living_room": 0.16, "kitchen": 0.10},
    "hard hat": {"workbench_area": 0.22, "machining_bay": 0.14, "loading_dock": 0.12},
    "cable reel": {"electrical_room": 0.22, "workbench_area": 0.20, "loading_dock": 0.10},
    "wet floor sign": {"kitchen": 0.18, "office": 0.12, "loading_dock": 0.10},
    "coffee cart": {"kitchen": 0.24, "office": 0.12},
    "tool chest": {"workbench_area": 0.24, "machining_bay": 0.16, "electrical_room": 0.10},
    "hand truck": {"loading_dock": 0.24, "office": 0.10, "workbench_area": 0.12},
    "plastic crate": {"loading_dock": 0.20, "workbench_area": 0.18, "warehouse_racks": 0.16},
    "electric kettle": {"kitchen": 0.24, "office": 0.12},
}

_TARGET_SYNONYMS: tuple[tuple[tuple[str, ...], str], ...] = (
    (("desk lamp", "desklamp", "table lamp", "tablelamp", "bedside lamp", "bedsidelamp", "台灯"), "desk lamp"),
    (("floor lamp", "floorlamp", "standing lamp", "standinglamp", "落地灯"), "floor lamp"),
    (("tv stand", "tvstand", "tv cabinet", "tvcabinet", "电视柜"), "tv stand"),
    (("side table", "sidetable", "coffee table", "coffeetable", "nightstand", "end table", "endtable", "边桌", "茶几", "床头柜"), "side table"),
    (("laptop", "notebook computer", "笔记本", "笔记本电脑"), "laptop"),
    (("water bottle", "water_bottle", "bottle", "水瓶", "矿泉水"), "water bottle"),
    (("cup", "mug", "杯子", "水杯", "马克杯", "红杯", "绿杯", "蓝杯"), "cup"),
    (("toaster", "烤面包机", "面包机"), "toaster"),
    (("dresser", "chest of drawers", "梳妆台", "斗柜"), "dresser"),
    (("garbage can", "garbagecan", "trash can", "trashcan", "wastebasket", "垃圾桶"), "garbage can"),
    (("coffee machine", "coffeemachine", "coffee maker", "coffeemaker", "咖啡机"), "coffee machine"),
    (("toilet", "马桶", "坐便器"), "toilet"),
    (("bathtub", "bath tub", "浴缸"), "bathtub"),
    (("shower", "淋浴"), "shower"),
    (("bed", "床"), "bed"),
    (("sofa", "couch", "沙发"), "sofa"),
    (("television", "tv", "monitor", "电视"), "television"),
    (("houseplant", "potted plant", "pottedplant", "plant", "绿植", "盆栽"), "houseplant"),
    (("armchair", "lounge chair", "loungechair", "扶手椅", "单人沙发"), "armchair"),
    (("chair", "stool", "椅子", "座椅"), "chair"),
    (("refrigerator", "fridge", "冰箱"), "refrigerator"),
    (("microwave", "微波炉"), "microwave"),
    (("stove", "oven", "灶台"), "stove"),
    (("sink", "洗手池", "水槽"), "sink"),
    (("desk", "书桌", "办公桌"), "desk"),
    (("dining table", "diningtable", "table", "餐桌", "桌子"), "table"),
    (("tool cart", "toolcart", "rolling cart", "rollingcart", "工具车", "工具柜", "cart"), "tool cart"),
    (("server rack", "serverrack", "服务器机柜", "机柜"), "server rack"),
    (("storage rack", "storagerack", "warehouse rack", "shelving unit", "shelvingunit", "货架", "储物架", "shelf", "rack"), "storage rack"),
    (("workbench", "workstation", "工作台", "实验台"), "workbench"),
    (("cmm machine", "cmmmachine", "三坐标", "测量机", "质检仪", "metrology"), "cmm machine"),
    (("cnc machine", "cncmachine", "industrial machine", "machining center", "machining", "数控机床", "机床", "machine"), "cnc machine"),
    (("electrical cabinet", "electricalcabinet", "switchgear", "配电柜", "开关柜", "高压柜"), "electrical cabinet"),
    (("charging station", "chargingstation", "充电桩", "充电站", "充电位"), "charging station"),
    (("forklift", "叉车"), "forklift"),
    (("barrel", "drum", "油桶", "原料桶"), "barrel"),
    (("pallet", "栈板", "托盘"), "pallet"),
    (("conveyor belt", "conveyorbelt", "conveyor", "传送带", "流水线"), "conveyor belt"),
    (("fire extinguisher", "fireextinguisher", "灭火器"), "fire extinguisher"),
    (("vending machine", "vendingmachine", "售货机", "自动售货机"), "vending machine"),
    (("staircase", "stairs", "楼梯"), "staircase"),
    (("shipping container", "shippingcontainer", "集装箱", "货柜", "container"), "shipping container"),
    (("delivery truck", "truck", "卡车", "货车"), "truck"),
    (("cardboard box", "box", "箱子", "纸箱"), "box"),
    (("parked car", "car", "汽车", "轿车"), "car"),
    (("first aid kit", "first aid", "medical kit", "急救箱", "医药箱", "医疗箱"), "first aid kit"),
    (("traffic cone", "safety cone", "安全锥", "路锥", "交通锥", "锥桶"), "traffic cone"),
    (("backpack", "rucksack", "双肩包", "背包", "书包"), "backpack"),
    (("hard hat", "safety helmet", "安全帽", "头盔"), "hard hat"),
    (("cable reel", "cable drum", "extension reel", "绕线盘", "电缆盘", "接线盘"), "cable reel"),
    (("wet floor sign", "warning sign", "小心地滑", "地滑牌", "警示牌"), "wet floor sign"),
    (("coffee cart", "coffee machine", "espresso machine", "咖啡车", "咖啡机"), "coffee cart"),
    (("tool chest", "toolbox", "金属工具箱", "工具箱"), "tool chest"),
    (("utility cart", "tool cart", "工具车", "推车"), "tool cart"),
    (("hand truck", "dolly", "手推车", "拉车"), "hand truck"),
    (("plastic crate", "storage crate", "塑料箱", "周转箱", "整理箱"), "plastic crate"),
    (("electric kettle", "kettle", "电热水壶", "热水壶"), "electric kettle"),
    (("laptop", "notebook computer", "笔记本电脑", "笔记本"), "laptop"),
    (("waste bin", "trash can", "garbage bin", "垃圾桶", "废纸篓"), "waste bin"),
    (("wall clock", "挂钟", "时钟"), "wall clock"),
)


@lru_cache(maxsize=512)
def _match_target_key_cached(lower: str) -> str:
    for aliases, key in _TARGET_SYNONYMS:
        if any(tok in lower for tok in aliases):
            return key
    return ""


def _match_target_key(instruction: str) -> str:
    return _match_target_key_cached(str(instruction or "").lower())


_SUPPORT_LABELS = frozenset(
    {
        "desk",
        "table",
        "side table",
        "workbench",
        "storage rack",
        "shelf",
        "dresser",
        "tv stand",
        "counter",
    }
)


def _region_extent(obj: FrameObject) -> tuple[float, float, float]:
    if obj._extent_cache is not None:
        return obj._extent_cache
    if obj.surface is not None and obj.surface.points.shape[0] >= 6:
        span = np.ptp(np.asarray(obj.surface.points, dtype=np.float64), axis=0)
        if span.shape == (3,) and np.isfinite(span).all():
            ext = (
                max(0.05, float(span[0])),
                max(0.05, float(span[1])),
                max(0.05, float(span[2])),
            )
            obj._extent_cache = ext
            return ext
    if obj.target.label.strip().lower() in _SUPPORT_LABELS:
        return (1.0, 0.6, 0.08)
    return (0.12, 0.12, 0.12)


def _region_crop_bgr(snap: ViewSnapshot, obj: FrameObject) -> np.ndarray | None:
    if obj.detail is not None and obj.detail.size:
        return obj.detail
    if obj.box is None:
        return None
    if snap.full_bgr is not None and snap.full_bgr.size:
        h, w = snap.full_bgr.shape[:2]
        x0, y0, x1, y1 = obj.box
        cx0, cy0 = max(0, min(w, int(x0))), max(0, min(h, int(y0)))
        cx1, cy1 = max(cx0, min(w, int(x1))), max(cy0, min(h, int(y1)))
        if cx1 > cx0 and cy1 > cy0:
            return snap.full_bgr[cy0:cy1, cx0:cx1]
    if snap.frame_size is not None:
        crop = thumbnail_crop(snap.bgr, snap.frame_size, obj.box)
        if crop.size:
            return crop
    return None


_RUST_ROOM_NAMES: list[str] = list(_ROOM_NAMES)
_RUST_ROOM_WEIGHTS: list[tuple[str, list[tuple[str, float]]]] = [
    (room, list(weights.items())) for room, weights in _ROOM_WEIGHTS.items()
]
_RUST_TARGET_AFFINITIES: list[tuple[str, list[tuple[str, float]]]] = [
    (target, list(affs.items())) for target, affs in _TARGET_ROOM_AFFINITY.items()
]
_RUST_SYNONYMS: list[tuple[str, str]] = [
    (alias, key) for aliases, key in _TARGET_SYNONYMS for alias in aliases
]


@lru_cache(maxsize=2048)
def _label_matches_norm(lbl: str, q: str) -> bool:
    if not q:
        return True
    if not lbl:
        return False
    if lbl == q:
        return True
    q_key = _match_target_key_cached(q)
    lbl_key = _match_target_key_cached(lbl)
    if q_key or lbl_key:
        return bool(
            q_key
            and lbl_key
            and (q_key == lbl_key or (q_key == "chair" and lbl_key == "armchair"))
        )
    return lbl.endswith(" " + q) or q.endswith(" " + lbl)


def _label_matches_query(label: str, query: str) -> bool:
    return _label_matches_norm(str(label or "").strip().lower(), str(query or "").strip().lower())


def _query_colour(text: str) -> str:
    # Only the three dominant channels measured by FrameObject are searchable attributes.
    tokens = re.findall(r"\b(?:red|green|blue)\b|[红绿蓝](?=色|杯|水杯|马克杯)", text.lower())
    colours = {{"红": "red", "绿": "green", "蓝": "blue"}.get(token, token) for token in tokens}
    return colours.pop() if len(colours) == 1 else ""


MIN_CONFIRMED_HITS = 2


@dataclass
class FrameObject:
    """One located region of the current capture, before any cross-frame association."""

    target: ObjectTarget
    conf: float
    box: tuple[int, int, int, int] | None = None
    surface: Surface | None = None
    colour: str = ""
    site: str = ""
    detail: np.ndarray | None = field(default=None, repr=False, compare=False)
    patches: np.ndarray | None = field(default=None, repr=False, compare=False)
    lab_hist: np.ndarray | None = field(default=None, repr=False, compare=False)
    _extent_cache: tuple[float, float, float] | None = field(default=None, repr=False, compare=False)

    def saved_region(self, *, with_depth: bool = True) -> dict[str, Any]:
        s = self.surface if with_depth else None
        out: dict[str, Any] = {
            "site": self.site, "label": self.target.label, "position": self.target.position,
            "conf": self.conf, "colour": self.colour, "box": self.box,
            "patch": (s.points.tolist(), s.nearby.tolist(), s.margin_m) if s else None,
        }
        if with_depth:
            if self.lab_hist is not None and self.lab_hist.size:
                h16 = np.asarray(self.lab_hist, dtype=np.float16).ravel()
                out["lab_hist_f16"] = base64.b64encode(h16.tobytes()).decode("ascii")
            if self.patches is not None and self.patches.ndim == 2 and self.patches.shape[0] > 0:
                p16 = np.asarray(self.patches, dtype=np.float16)
                out["patches_f16"] = [
                    int(p16.shape[0]),
                    int(p16.shape[1]),
                    base64.b64encode(p16.tobytes()).decode("ascii"),
                ]
        return out

    @classmethod
    def from_region(cls, obj: dict[str, Any]) -> FrameObject:
        surface = None
        if obj["patch"]:
            points, nearby, margin = obj["patch"]
            surface = Surface(np.asarray(points), np.asarray(nearby).reshape(-1, 3), margin)
        lab_hist = None
        if raw_hist := obj.get("lab_hist_f16"):
            lab_hist = np.frombuffer(base64.b64decode(raw_hist), dtype=np.float16).astype(np.float32).copy()
        patches = None
        if raw_patches := obj.get("patches_f16"):
            rows, cols, payload = int(raw_patches[0]), int(raw_patches[1]), raw_patches[2]
            patches = (
                np.frombuffer(base64.b64decode(payload), dtype=np.float16)
                .astype(np.float32)
                .reshape(rows, cols)
                .copy()
            )
        return cls(
            ObjectTarget("", obj["label"], tuple(obj["position"])), obj["conf"],
            tuple(obj["box"]) if obj["box"] else None, surface, obj["colour"], obj["site"],
            patches=patches, lab_hist=lab_hist,
        )

    @staticmethod
    def measure_many(objects: Sequence[FrameObject], bgr: np.ndarray, camera: DepthView | None) -> None:
        """Batch-extract detail crops, 3D depth surfaces, and appearance descriptors for a frame."""
        boxed = [obj for obj in objects if obj.box is not None]
        if not boxed:
            return
        highres = bgr.shape[1] > 320 or bgr.shape[0] > 240
        for obj in boxed:
            x, y, right, bottom = obj.box
            obj._extent_cache = None
            if highres:
                patch = bgr[y:bottom, x:right]
                height, width = patch.shape[:2]
                if max(height, width) > 320:
                    scale = 320 / max(height, width)
                    size = max(1, round(width * scale)), max(1, round(height * scale))
                    obj.detail = cv2.resize(patch, size, interpolation=cv2.INTER_AREA)
                else:
                    obj.detail = patch.copy()
        boxes = [obj.box for obj in boxed]
        has_depth = camera is not None and camera.depth is not None
        if camera is not None:
            for obj, surf in zip(boxed, camera.sample_many(boxes)):
                obj.surface = surf
        appearances = extract_frame_appearances(
            bgr,
            camera.depth if has_depth else None,
            float(camera.scale) if camera is not None else 1.0,
            boxes,
        )
        h_lim = min(bgr.shape[0], camera.depth.shape[0]) if has_depth else 0
        w_lim = min(bgr.shape[1], camera.depth.shape[1]) if has_depth else 0
        for obj, (colour, hist, patches) in zip(boxed, appearances):
            if colour:
                obj.colour = colour
            if has_depth:
                x, y, right, bottom = obj.box
                x0, y0 = max(0, int(x)), max(0, int(y))
                x1, y1 = min(w_lim, int(right)), min(h_lim, int(bottom))
                if x1 - x0 >= 4 and y1 - y0 >= 4:
                    obj.lab_hist = hist if (hist is not None and hist.size) else None
                    obj.patches = patches

    def measure(self, bgr: np.ndarray, camera: DepthView | None) -> None:
        FrameObject.measure_many([self], bgr, camera)

    def covers(
        self,
        point: tuple[float, float, float],
        camera: DepthView | None,
        state: str,
        track: str,
        observer: tuple[float, float, float] | None = None,
    ) -> bool:
        # A reused detector ID or a nearby class label cannot establish continuity alone.
        if camera is None or self.box is None:
            return bool(track and self.target.object_id == track and math.dist(self.target.position, point) <= BELIEF_SIGMA_BASE)
        relative = camera.map_from_camera[:3, :3].T @ (point - camera.map_from_camera[:3, 3])
        if relative[2] <= 0:
            return False
        u, v, z = camera.intrinsics @ relative
        x0, y0, x1, y1 = self.box
        if not (x0 <= u / z < x1 and y0 <= v / z < y1):
            return False
        if state == "surface" or math.dist(self.target.position, point) <= BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * z:
            return True
        if state not in {"blocked", "partial"} or observer is None:
            return False
        # Opposite/side viewpoint self-occlusion: an earlier front face lies behind the new face.
        v_old = np.asarray(point, dtype=np.float64) - np.asarray(observer, dtype=np.float64)
        v_new = np.asarray(self.target.position, dtype=np.float64) - camera.map_from_camera[:3, 3]
        n_old, n_new = float(np.linalg.norm(v_old)), float(np.linalg.norm(v_new))
        if n_old <= 1e-6 or n_new <= 1e-6 or float(np.dot(v_old, v_new) / (n_old * n_new)) > 0.5:
            return False
        rel_obj = camera.map_from_camera[:3, :3].T @ v_new
        z_obj = float(rel_obj[2])
        fx, fy = float(camera.intrinsics[0, 0]), float(camera.intrinsics[1, 1])
        if z_obj <= 0.0 or fx <= 0.0 or fy <= 0.0:
            return False
        w_m = (x1 - x0) * z_obj / fx
        h_m = (y1 - y0) * z_obj / fy
        cap = 0.85 if self.target.label.strip().lower() in _SUPPORT_LABELS else 0.35
        max_thickness = min(cap, max(0.08, w_m)) + BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * z_obj
        if not (0.0 < (float(z) - z_obj) <= max_thickness):
            return False
        if abs(float(point[2]) - float(self.target.position[2])) > max(0.08, 0.5 * h_m):
            return False
        return math.hypot(float(relative[0] - rel_obj[0]), float(relative[1] - rel_obj[1])) <= 0.5 * max(0.08, w_m) + BELIEF_SIGMA_BASE


@dataclass
class LandmarkNode:
    """Persistent 3D landmark node merged across multiple camera observations."""

    label: str
    x: float
    y: float
    z: float
    conf: float
    hits: int = 1
    last_seen: float = 0.0
    sequence: int = 0
    track: str = ""
    surface: Surface | None = field(default=None, repr=False, compare=False)
    colour: str = ""
    lab_hist: np.ndarray | None = field(default=None, repr=False, compare=False)
    review: str = ""
    site: str = ""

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


@dataclass(frozen=True)
class ObjectReference:
    """One selected detection, independent of the next camera viewpoint."""

    snapshot_id: str
    site: str
    image_url: str = field(repr=False)

    @property
    def citation(self) -> dict[str, str]:
        return {"snapshot_id": self.snapshot_id, "site": self.site}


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
    sequence: int = 0
    objects: tuple[ObjectTarget, ...] = ()
    verification: dict[str, Any] | None = None
    reviews: tuple[dict[str, Any], ...] = ()
    regions: tuple[FrameObject, ...] = ()
    session_id: str = ""
    source_generation: int = 0
    visit: tuple[int, int] | None = None
    archived: bool = False
    frame_size: tuple[int, int] | None = None
    _b64_cache: str | None = field(default=None, init=False, repr=False, compare=False)

    @classmethod
    def restore(cls, meta: dict[str, Any], bgr: np.ndarray) -> ViewSnapshot:
        return cls(
            snapshot_id=meta["snapshot_id"], x=meta["x"], y=meta["y"], z=meta["z"],
            yaw=meta["yaw"], room=meta["room"], labels=tuple(meta["labels"]), ts=meta["ts"],
            bgr=bgr, sequence=meta["sequence"], verification=meta["verification"],
            objects=tuple(ObjectTarget("", o["label"], tuple(o["object_position"])) for o in meta["objects"]),
            reviews=tuple(meta["reviews"]), regions=tuple(FrameObject.from_region(obj) for obj in meta["regions"]), archived=True,
            session_id=meta["session_id"], source_generation=meta["source_generation"],
            visit=tuple(meta["visit"]) if meta["visit"] else None,
            frame_size=tuple(meta["frame_size"]) if meta.get("frame_size") else None,
        )

    @property
    def note(self) -> str:
        return ",".join(self.labels[:3])

    def jpeg_b64(self) -> str | None:
        """Return cached base64 JPEG encoding of the snapshot thumbnail."""
        if self._b64_cache is None:
            from decision.vision.vlm_scene import encode_image_b64

            self._b64_cache = encode_image_b64(self.bgr)
        return self._b64_cache

    def to_meta(self) -> dict[str, Any]:
        return {
            "snapshot_id": self.snapshot_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "z": round(self.z, 3),
            "yaw_deg": round(math.degrees(self.yaw), 1),
            "room": self.room,
            "labels": list(self.labels),
            "ts": self.ts,
            "sequence": self.sequence,
            "objects": [
                {"label": obj.label, "object_position": list(obj.position)} for obj in self.objects
            ],
            "has_highres": self.full_bgr is not None,
            "verification": self.verification,
            "reviews": list(self.reviews),
            "archived": self.archived,
            "session_id": self.session_id,
            "source_generation": self.source_generation,
            "visit": list(self.visit) if self.visit else None,
        }


def _history_sheet(views: Sequence[ViewSnapshot]) -> tuple[np.ndarray, list[list[int]]]:
    """Use one JPEG for the model and return each photo's crop without the caption strip."""
    if len(views) == 1:
        view = views[0]
        frame = view.full_bgr if view.full_bgr is not None else view.bgr
        return frame, [[0, 0, frame.shape[1], frame.shape[0]]]
    rects = []
    cols = 3 if len(views) > 4 else 2
    rows = math.ceil(len(views) / cols)
    h, w = views[0].bgr.shape[:2]
    sheet = np.full((rows * (h + 24), cols * w, 3), 28, dtype=np.uint8)
    for index, view in enumerate(views):
        y, x = (index // cols) * (h + 24), (index % cols) * w
        cv2.putText(sheet, view.snapshot_id, (x + 8, y + 17), cv2.FONT_HERSHEY_SIMPLEX,
                    0.52, (230, 240, 240), 1, cv2.LINE_AA)
        sheet[y + 24:y + 24 + h, x:x + w] = view.bgr
        rects.append([x, y + 24, w, h])
    return sheet, rects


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
        self._room_affinity_overrides: dict[str, dict[str, float]] = {}
        self._snapshots: list[ViewSnapshot] = []
        self._attempts: dict[str, dict[str, Any]] = {}
        self._support_tail: ViewSnapshot | None = None
        self._snapshot_seq: int = 0
        self._history: Any | None = None
        self._vectors: Any | None = None
        self._session_id = ""
        self._archive: list[ViewSnapshot] = []
        self._snapshot_by_id: dict[str, ViewSnapshot] = {}
        self._prior_sites: list[LandmarkNode] = []
        self._last_capture: tuple[float, int] | None = None
        self._trajectory: list[tuple[float, float, float, float]] = []
        self._visited_nodes: list[VisitedNode] = []
        self._visited_edges: dict[tuple[int, int], float] = {}
        self._relations: TemporalRelationGraph | None = None
        self._relations_dirty: bool = True
        self._relations_tail_clock: tuple[float, int] | None = None
        self._relations_tail_id: str = ""
        self._site_events_cache: tuple[tuple[int, int, str], dict[str, list[SiteEvent]]] | None = None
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
        self._rust_core: Any | None = _rk.create_scene_memory_core(
            _RUST_ROOM_NAMES,
            _RUST_ROOM_WEIGHTS,
            _RUST_TARGET_AFFINITIES,
            _RUST_SYNONYMS,
            self._max_nodes,
        )

    def _active_rust_core(self) -> Any | None:
        if _rk.is_vision_core_disabled():
            return None
        return self._rust_core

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
        self._room_affinity_overrides.clear()
        # Keep the counter across maps so old conversation references expire.
        self._snapshots.clear()
        self._attempts.clear()
        self._support_tail = None
        self._last_capture = None
        self._archive.clear()
        self._snapshot_by_id.clear()
        self._prior_sites.clear()
        self._trajectory.clear()
        self._visited_nodes.clear()
        self._visited_edges.clear()
        self._relations = None
        self._relations_dirty = True
        self._relations_tail_clock = None
        self._relations_tail_id = ""
        self._site_events_cache = None
        self._current_node_id = None
        self._left_path_index = 0
        self._segment_arc_m = 0.0
        self._revision += 1
        self._traj_rev += 1
        if self._rust_core is not None:
            self._rust_core.reset()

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
        if self._rust_core is not None:
            self._rust_core.record_pose(
                rx,
                ry,
                rz,
                ryaw,
                snapshot_id=snapshot_id,
                spacing_m=float(spacing_m),
                snap_frac=float(snap_frac),
                max_floor_dz=float(max_floor_dz),
                max_visited=int(max_visited),
            )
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
        if self._rust_core is not None:
            self._rust_core.mark_branch_rejected(int(node_id), tag)
        return True

    def visited_node_table(self, robot_pose: Sequence[float] | PoseStamped, *, limit: int = 12) -> list[dict[str, Any]]:
        """Summarize visited junction nodes relative to the current robot pose."""

        if isinstance(robot_pose, PoseStamped):
            rx, ry, ryaw = float(robot_pose.x), float(robot_pose.y), float(robot_pose.yaw)
        else:
            rx, ry = float(robot_pose[0]), float(robot_pose[1])
            ryaw = float(robot_pose[3]) if len(robot_pose) >= 4 else 0.0

        core = self._active_rust_core()
        if core is not None:
            rows: list[dict[str, Any]] = core.visited_node_table(rx, ry, ryaw, int(limit))
            return rows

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

    def use_history(self, temporal: Any, session_id: str, vectors: Any = None) -> None:
        """Bind the existing Host writer. A named view must remain unique across restarts."""
        self._session_id = session_id
        self._vectors = vectors
        if temporal is not None and temporal.store is not None:
            self._history = temporal
            self._snapshot_seq = temporal.store.view_number()

    def start_attempt(
        self, run_id: str, instruction: str, target: str, snapshot_id: str = "",
        *, reference: ObjectReference | None = None,
    ) -> str:
        _, map_id, epoch = self._map_context or ("", "", 0)
        attempt_id = uuid.uuid4().hex
        self._attempts[attempt_id] = {
            "attempt_id": attempt_id, "run_id": run_id, "instruction": instruction,
            "label": _match_target_key(target) or target.strip().lower(), "snapshot_id": snapshot_id,
            "map_id": map_id, "map_content_epoch": epoch, "session_id": self._session_id,
            "started": time.time(), "events": [],
        }
        if reference:
            self._attempts[attempt_id]["reference"] = reference.citation
        if len(self._attempts) > self._max_snapshots:
            del self._attempts[next(iter(self._attempts))]
        self.record_action(attempt_id, "requested")
        return attempt_id

    def record_action(self, attempt_id: str, state: str, **details: Any) -> None:
        attempt = self._attempts.get(attempt_id)
        if attempt is None:
            return
        # The background writer must see the same event sequence as the reader.
        event = {"state": state, "ts": time.time(), **details}
        attempt = {**attempt, "events": [*attempt["events"], event]}
        self._attempts[attempt_id] = attempt
        if self._history is not None and attempt["map_id"] and attempt["map_content_epoch"] > 0:
            self._history.save_attempt(attempt)

    def interrupt_attempt(self, attempt_id: str, reason: str) -> None:
        """Explain incomplete work without replacing the last terminal receipt or claiming a stop."""
        attempt = self._attempts.get(attempt_id)
        if attempt and attempt["events"][-1]["state"] in {
            "requested", "preview_rejected", "dispatched", "accepted", "reached", "reviewed",
        }:
            state = "superseded" if reason == "semantic_instruction_replaced" else "interrupted"
            self.record_action(attempt_id, state, reason=reason)

    def recall_attempts(self, text: str = "", *, run_id: str = "", limit: int = 5) -> list[dict[str, Any]]:
        """Read a search trace without restoring ownership or resuming motion."""
        label = _match_target_key(text) or text.strip().lower()
        recent = {
            key: item for key, item in reversed(self._attempts.copy().items())
            if (not run_id or item["run_id"] == run_id) and (not label or item["label"] == label)
        }
        if self._history is not None and self._map_context and len(recent) < limit:
            _, map_id, epoch = self._map_context
            for item in self._history.store.load_attempts(map_id, epoch, label=label, run_id=run_id, limit=limit):
                recent.setdefault(item["attempt_id"], item)
        return list(recent.values())[:limit]

    def _store_view(self, view: ViewSnapshot) -> None:
        if self._history is None or not self._map_context or view.archived:
            return
        _, map_id, epoch = self._map_context
        if not map_id or epoch <= 0:
            return
        meta = view.to_meta()
        meta["yaw"] = view.yaw
        meta["frame_size"] = view.frame_size
        meta["regions"] = [obj.saved_region() for obj in view.regions]
        crops = {r.site: r.detail for r in view.regions if r.detail is not None}
        self._history.save_view(int(view.snapshot_id[5:]), map_id, epoch, meta, view.bgr, crops=crops)

    def _saved_views(
        self, as_of: float | None = None, *, snapshot_id: str = "", text: str = "",
        sites: tuple[str, ...] = (), numbers: tuple[int, ...] = (),
    ) -> list[ViewSnapshot]:
        if self._history is None or not self._map_context:
            return []
        _, map_id, epoch = self._map_context
        labels: tuple[str, ...] = ()
        if text:
            key = _match_target_key(text)
            labels = next((aliases for aliases, name in _TARGET_SYNONYMS if name == key), (text.strip().lower(),))
        records = self._history.store.load_views(
            map_id, epoch, limit=self._max_snapshots, as_of=as_of, snapshot_id=snapshot_id,
            labels=labels, sites=sites, numbers=numbers,
        )
        return [ViewSnapshot.restore(meta, bgr) for meta, bgr in records]

    def _restore_history(self, frames: Iterable[dict[str, Any]]) -> None:
        # Restored locations are only checked against a fresh frame. They cannot
        # become navigation landmarks or contribute hits until observed again.
        self._archive = self._saved_views()
        self._snapshot_by_id = {
            v.snapshot_id.lower(): v
            for v in (*self._archive, *self._snapshots)
            if v.snapshot_id
        }
        self._relations = None
        self._relations_dirty = True
        self._relations_tail_clock = None
        self._relations_tail_id = ""
        self._site_events_cache = None
        resolved: set[str] = set()
        self._prior_sites.clear()
        for frame in frames:
            for event in frame["reviews"]:
                if event["state"] in {"clear", "appearance_changed"}:
                    resolved.add(event["site"])
            for region in frame["regions"]:
                if not region["patch"] or region["site"] in resolved:
                    continue
                obj = FrameObject.from_region(region)
                if obj.surface is not None and obj.surface.observer is None:
                    obj.surface.observer = (float(frame["x"]), float(frame["y"]), float(frame["z"]))
                resolved.add(obj.site)
                self._prior_sites.append(LandmarkNode(
                    obj.target.label, *obj.target.position, obj.conf, last_seen=frame["ts"],
                    sequence=frame["sequence"], site=obj.site, surface=obj.surface, colour=obj.colour,
                    lab_hist=obj.lab_hist,
                ))
                if len(self._prior_sites) >= self._max_nodes:
                    return

    def bind_context(self, context: tuple[str, str, int] | None) -> bool:
        """Bind memory to a runtime navigation context; clear when map/boot changes."""
        cleared = False
        if self._map_context is not None and context is not None and context != self._map_context:
            self.finish_visit()
            self.reset()
            cleared = True
        if context is not None and self._map_context != context:
            self._map_context = (str(context[0]), str(context[1]), int(context[2]))
            if self._history is not None:
                _, map_id, epoch = self._map_context
                self._restore_history(self._history.store.site_history(map_id, epoch))
                if getattr(self._vectors, "image_model", ""):
                    self._history.index_history(map_id, epoch, self._vectors)
                for view in self._snapshots:
                    self._store_view(view)
        return cleared

    def observe_landmark(self, label: str, xyz: tuple[float, float, float], conf: float = 0.5) -> None:
        lbl = str(label or "").strip().lower()
        if not lbl or len(xyz) < 3 or not all(math.isfinite(float(v)) for v in xyz[:3]):
            return
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        c = float(max(0.1, min(1.0, conf)))
        if self._rust_core is not None:
            update = self._rust_core.observe_landmark(lbl, x, y, z, c)
            if update is not None:
                merged, evicted = update
                if merged is None:
                    self._nodes.append(LandmarkNode(lbl, x, y, z, c))
                    if evicted is not None:
                        self._nodes.pop(evicted)
                else:
                    node = self._nodes[merged[0]]
                    _, node.x, node.y, node.z, node.conf, node.hits = merged
                self._revision += 1
                return
        best: LandmarkNode | None = None
        if len(self._nodes) < 128:
            best_d = 1.2
            for node in self._nodes:
                if node.label != lbl or abs(node.z - z) > 0.8:
                    continue
                d = math.hypot(node.x - x, node.y - y)
                if d <= best_d:
                    best_d = d
                    best = node
        else:
            node_xy, _, _, _, _ = self._ensure_nodes_cache()
            best_idx = _rk.match_landmark_2d(
                node_xy,
                np.asarray(
                    [1 if (n.label == lbl and abs(n.z - z) <= 0.8) else 0 for n in self._nodes],
                    dtype=np.uint8,
                ),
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
            weakest = min(self._nodes, key=lambda n: (n.label == "doorway", n.confirmed, n.hits, n.conf))
            self._nodes.remove(weakest)
        self._revision += 1

    def observe_frame(
        self,
        objects: list[FrameObject],
        camera: DepthView | None,
        *,
        ts: float,
        sequence: int,
        source_generation: int = 0,
        supplement: bool = False,
    ) -> tuple[bool, tuple[dict[str, Any], ...]]:
        """Associate a whole capture before updating either landmark store."""
        key = ts, sequence
        if self._last_capture is not None and key < self._last_capture:
            # Late recognition enriches the old photograph only.
            return False, ()
        same = key == self._last_capture
        if same and not supplement:
            return False, ()
        self._last_capture = key

        reviews = []
        removed: set[int] = set()
        updates = []
        changed = False
        measurements = {}
        edges = []
        active = len(self._nodes)
        candidates = self._nodes + self._prior_sites
        patches = {i: n.surface for i, n in enumerate(candidates) if n.surface is not None}
        checks = dict(zip(patches, camera.review_many(list(patches.values())))) if camera else {}
        for i, node in enumerate(candidates):
            point = (node.x, node.y, node.z)
            state, counts, box = checks.get(i, ("unknown", {}, None))
            if node.surface is not None and not same and state != "outside":
                measurements[i] = state, counts, box
            if state in {"clear", "outside"}:
                continue
            observer = node.surface.observer if node.surface is not None else None
            for j, obj in enumerate(objects):
                if node.label != obj.target.label:
                    continue
                distance = math.dist(obj.target.position, point)
                if (distance == 0 and state != "blocked") or obj.covers(point, camera, state, node.track, observer=observer):
                    edges.append((distance, point, obj.target.position, i, j))

        # Prefer the closest compatible observation across the whole frame, independent
        # of detector order. One detection and one old site can each be used only once.
        matched: set[int] = set()
        claimed: set[int] = set()
        reused: set[int] = set()
        for _, _, _, i, j in sorted(edges):
            if i in matched or j in claimed:
                continue
            node, obj = candidates[i], objects[j]
            matched.add(i)
            if node.colour and obj.colour and node.colour != obj.colour and not same:
                hist_ok = (
                    node.lab_hist is not None
                    and obj.lab_hist is not None
                    and bhattacharyya_sim(node.lab_hist, obj.lab_hist) >= 0.72
                )
                if not hist_ok:
                    _, counts, box = checks.get(i, ("", {}, None))
                    measurements[i] = "appearance_changed", counts, box
                    continue
            claimed.add(j)
            obj.site = node.site
            measurements.pop(i, None)
            if i >= active:
                continue
            reused.add(j)
            if (node.last_seen, node.sequence) == key:
                continue
            changed |= bool(node.review)
            node.review = ""
            node.x, node.y, node.z = obj.target.position
            node.conf = max(node.conf, obj.conf)
            node.hits += 1
            node.last_seen, node.sequence, node.track = ts, sequence, obj.target.object_id
            node.colour = obj.colour or node.colour
            if obj.lab_hist is not None:
                node.lab_hist = obj.lab_hist
            if obj.surface is not None:
                node.surface = obj.surface
            updates.append((i, node.x, node.y, node.z, node.conf, node.hits))

        for i, (state, counts, box) in measurements.items():
            node = candidates[i]
            if state == node.review and state != "surface":
                continue
            changed |= state != node.review
            node.review = state
            reviews.append({
                "label": node.label, "object_position": [node.x, node.y, node.z],
                "observed_ts": node.last_seen, "observed_sequence": node.sequence,
                "state": state, "samples": counts, "site": node.site, "colour": node.colour, "box": box,
            })
            if state in {"clear", "appearance_changed"}:
                removed.add(i)

        if self._prior_sites:
            self._prior_sites = [node for i, node in enumerate(self._prior_sites, active)
                                 if i not in matched and i not in removed]
            removed = {i for i in removed if i < active}
        for j, obj in enumerate(objects):
            if j in reused:
                continue
            if not obj.site:
                obj.site = f"{self._session_id}:{source_generation}:{ts}:{sequence}:{j}"
            node = LandmarkNode(
                obj.target.label, *obj.target.position, obj.conf, last_seen=ts, sequence=sequence,
                track=obj.target.object_id, surface=obj.surface, colour=obj.colour, site=obj.site,
                lab_hist=obj.lab_hist,
            )
            self._nodes.append(node)
            changed = True
            if self._rust_core is not None:
                self._rust_core.push_landmark(node.label, node.x, node.y, node.z, node.conf)

        excess = len(self._nodes) - len(removed) - self._max_nodes
        if excess > 0:
            order = sorted(
                (n.label == "doorway", n.confirmed, n.hits, n.conf, i)
                for i, n in enumerate(self._nodes) if i not in removed
            )
            removed.update(row[-1] for row in order[:excess])
        if self._rust_core is not None and (updates or removed):
            self._rust_core.update_landmarks(updates, list(removed))
        for i in sorted(removed, reverse=True):
            self._nodes.pop(i)
        if changed or updates or removed:
            self._revision += 1
        return changed, tuple(reviews)

    def record_snapshot(
        self,
        bgr: np.ndarray | Image | None,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        labels: Sequence[str] = (),
        ts: float = 0.0,
        sequence: int = 0,
        objects: tuple[ObjectTarget, ...] = (),
        verification: dict[str, Any] | None = None,
        reviews: tuple[dict[str, Any], ...] = (),
        regions: tuple[FrameObject, ...] = (),
        source_generation: int = 0,
        changed: bool = False,
        keep_full: bool = True,
    ) -> ViewSnapshot | None:
        """Retain a pose-anchored view thumbnail (plus high-res copy for newest views)."""
        if bgr is None:
            return None
        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return None
        rx, ry, rz, ryaw = float(x), float(y), float(z), float(yaw)
        clean_labels = tuple(dict.fromkeys(str(lbl).strip().lower() for lbl in labels if str(lbl).strip()))
        tail = self._support_tail
        if tail is not None and (ts, sequence) >= (tail.ts, tail.sequence):
            # A cited photo must remain addressable, even during a continuous sighting.
            seen = {r.site for r in regions}
            surfaces = {r["site"] for r in reviews if r["state"] == "surface"}
            if (tail.snapshot_id or (ts, sequence) == (tail.ts, tail.sequence)
                    or any(r.site not in seen for r in tail.regions)
                    or any(r["state"] == "surface" and r["site"] not in surfaces for r in tail.reviews)):
                self.finish_visit()
            self._support_tail = None
        index = len(self._snapshots)
        redundant = False
        if index and ts and ts <= self._snapshots[-1].ts:
            # A clock tick can span several frames. Late labels belong to one capture.
            index = bisect_right(self._snapshots, (ts, sequence), key=lambda v: (v.ts, v.sequence))
            if not index:
                return None
        if index:
            last = self._snapshots[index - 1]
            if ts and (ts, sequence) == (last.ts, last.sequence):
                merged = tuple(dict.fromkeys((*last.labels, *clean_labels)))
                targets = tuple(dict.fromkeys((*last.objects, *objects)))
                if merged != last.labels or targets != last.objects or verification or reviews:
                    last.reviews = reviews or last.reviews
                    if regions:
                        merged_regions = {obj.site: obj for obj in (*last.regions, *regions) if obj.site}
                        last.regions = tuple(merged_regions.values())
                    last.labels, last.objects = merged, targets
                    last.verification = verification or last.verification
                    if regions or reviews:
                        self._relations = None
                        self._relations_dirty = True
                        self._relations_tail_clock = None
                        self._relations_tail_id = ""
                    self._store_view(last)
                    self._revision += 1
                return last
            ang_delta = abs(math.atan2(math.sin(ryaw - last.yaw), math.cos(ryaw - last.yaw)))
            redundant = (not changed and verification is None
                         and math.hypot(rx - last.x, ry - last.y) < 0.55 and ang_delta < math.radians(22.0)
                         and not set(clean_labels).difference(last.labels))

        regions = tuple(obj for obj in regions if obj.site)
        if redundant and (index != len(self._snapshots) or self._support_tail is not None or not (regions or reviews)):
            return None

        frame: np.ndarray = bgr.to_bgr().data if isinstance(bgr, Image) else bgr
        if frame.size == 0:
            return None
        room = self._snapshots[-1].room if redundant else self.infer_zone_room(rx, ry, radius_m=3.0)[0]
        thumb = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_LINEAR)
        snap = ViewSnapshot(
            snapshot_id="",
            x=rx,
            y=ry,
            z=rz,
            yaw=ryaw,
            room=room,
            labels=clean_labels,
            ts=float(ts or 0.0),
            sequence=sequence,
            objects=objects,
            verification=verification,
            reviews=reviews,
            regions=regions,
            session_id=self._session_id,
            source_generation=source_generation,
            bgr=thumb,
            frame_size=(frame.shape[1], frame.shape[0]),
            full_bgr=frame.copy() if keep_full and not redundant else None,
        )
        if redundant:
            snap.visit = self._snapshots[-1].visit
            self._support_tail = snap
            return None
        self._retain_view(snap, index)
        return snap

    def finish_visit(self) -> None:
        """Keep the last supported frame before a transition, map switch or clean shutdown."""
        if self._support_tail is not None:
            self._retain_view(self._support_tail, len(self._snapshots))
            self._support_tail = None

    def _name_view(self, snap: ViewSnapshot) -> None:
        if not snap.snapshot_id:
            self._snapshot_seq += 1
            snap.snapshot_id = f"snap_{self._snapshot_seq:02d}"

    def _retain_view(self, snap: ViewSnapshot, index: int) -> None:
        self._name_view(snap)
        appending_tail = index == len(self._snapshots)
        self._snapshots.insert(index, snap)
        if snap.snapshot_id:
            self._snapshot_by_id[snap.snapshot_id.lower()] = snap
        self._revision += 1
        if self._snapshots[-1] is snap and snap is not self._support_tail:
            node = self.record_pose(snap.x, snap.y, snap.z, snap.yaw, snapshot_id=snap.snapshot_id)
            if node is not None:
                snap.visit = (node.node_id, node.visits)
        # A late capture can fall outside the hot window on insertion. Queue its crops first.
        self._store_view(snap)
        cutoff = len(self._snapshots) - self._max_highres
        if cutoff > 0:
            expired = self._snapshots[min(index, cutoff - 1)]
            expired.full_bgr = None
            for region in expired.regions:
                region.detail = None
        evicted_items: list[ViewSnapshot] = []
        if len(self._snapshots) > self._max_snapshots:
            evicted_items = self._snapshots[: -self._max_snapshots]
            del self._snapshots[: -self._max_snapshots]
            for old in evicted_items:
                k = old.snapshot_id.lower()
                if k and self._snapshot_by_id.get(k) is old:
                    self._snapshot_by_id.pop(k, None)
                    archived_match = next(
                        (v for v in reversed(self._archive) if v.snapshot_id.lower() == k),
                        None,
                    )
                    if archived_match is not None:
                        self._snapshot_by_id[k] = archived_match
        if evicted_items and self._history is None:
            self._relations = None
            self._relations_dirty = True
            self._relations_tail_clock = None
            self._relations_tail_id = ""
        elif (
            appending_tail
            and self._relations is not None
            and not self._relations_dirty
            and not self._relations_tail_id
            and (
                self._relations_tail_clock is None
                or (snap.ts, snap.sequence) >= self._relations_tail_clock
            )
        ):
            self._apply_view_to_relations(self._relations, snap)
            self._relations_tail_clock = (snap.ts, snap.sequence)
        else:
            self._relations_dirty = True

    def get_snapshot(self, snapshot_id: str) -> ViewSnapshot | None:
        key = str(snapshot_id or "").strip().lower()
        if not key:
            return None
        if self._support_tail is not None and self._support_tail.snapshot_id.lower() == key:
            return self._support_tail
        if hit := self._snapshot_by_id.get(key):
            return hit
        return next(iter(self._saved_views(snapshot_id=key)), None)

    def sighting_refs(self, selections: Sequence[tuple[str, str]]) -> dict[str, Any]:
        """Resolve the cited detections without promoting later surface reviews to sightings."""
        _, map_id, epoch = self._map_context or ("", "", 0)
        views = []
        for snapshot_id, site in selections:
            photo = self.get_snapshot(snapshot_id)
            if photo is None:
                return {"error": "snapshot_unavailable"}
            subject = next((obj for obj in photo.regions if obj.site == site), None)
            if subject is None or subject.box is None:
                return {"error": "region_unavailable"}
            views.append({
                "snapshot_id": photo.snapshot_id, "site": site, "session_id": photo.session_id,
                "sequence": photo.sequence, "ts": photo.ts, "label": subject.target.label, "box": list(subject.box),
            })
        return {"map_id": map_id, "map_content_epoch": epoch, "views": views}

    def match_snapshot(self, hit: Mapping[str, Any]) -> ViewSnapshot | None:
        """Join a memory index hit to the exact capture in this navigation context."""
        if self._map_context is None or self._map_context[1:] != (hit.get("map_id"), hit.get("map_content_epoch")):
            return None
        sequence, ts = hit.get("sequence"), hit.get("ts")
        return next((v for v in reversed(self._snapshots) if v.sequence == sequence and v.ts == ts), None)

    def can_revisit(self, view: ViewSnapshot, query: str) -> bool:
        """Keep a contradicted sighting readable without letting a label index revive it."""
        sites = {obj.site for obj in view.regions if _label_matches_query(obj.target.label, query)}
        if not sites:
            return True
        for later in reversed(self._snapshots):
            if (later.ts, later.sequence) <= (view.ts, view.sequence):
                break
            for review in later.reviews:
                if review["state"] in {"clear", "appearance_changed"}:
                    sites.discard(review["site"])
        return bool(sites)

    def review_snapshot(self, snapshot_id: str, target: ObjectTarget, verdict: str, *, confirmed: bool) -> None:
        """Attach the verdict to the frame actually examined, even if newer views arrived."""
        snap = self.get_snapshot(snapshot_id)
        if snap is None or snap.verification is None:
            return
        snap.verification.update(verdict=verdict, confirmed=confirmed)
        if confirmed:
            snap.labels = tuple(dict.fromkeys((*snap.labels, target.label)))
            snap.objects = tuple(dict.fromkeys((*snap.objects, target)))
        self._store_view(snap)
        self._revision += 1

    def _evidence_frames(
        self, views: dict[str, ViewSnapshot], sites: set[str] | None, since: float | None, as_of: float | None,
        *, with_depth: bool = False,
    ) -> Iterable[dict[str, Any]]:
        """Merge resident captures with older metadata, giving unsaved edits precedence."""
        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(
                map_id, epoch, since=since, as_of=as_of, sites=tuple(sites or ()),
            ):
                if frame["snapshot_id"] not in views:
                    yield frame
        for view in views.values():
            if view.regions or view.reviews:
                meta = view.to_meta()
                meta["regions"] = [r.saved_region(with_depth=with_depth) for r in view.regions]
                meta["yaw"] = view.yaw
                yield meta

    def _full_site_events_index(self) -> dict[str, list[SiteEvent]]:
        tail_id = self._support_tail.snapshot_id if self._support_tail is not None else ""
        sig = (self._revision, len(self._archive), tail_id)
        if self._site_events_cache is not None and self._site_events_cache[0] == sig:
            return self._site_events_cache[1]
        views = {v.snapshot_id: v for v in self._retained_views(None)}
        grouped: dict[str, list[SiteEvent]] = {}
        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(map_id, epoch):
                if frame["snapshot_id"] not in views:
                    for event in SiteEvent.from_frame(frame):
                        grouped.setdefault(event.site, []).append(event)
        for view in views.values():
            if view.regions or view.reviews:
                for event in SiteEvent.from_snapshot(view):
                    grouped.setdefault(event.site, []).append(event)
        for events in grouped.values():
            events.sort(key=lambda e: (e.ts, e.sequence))
        self._site_events_cache = (sig, grouped)
        return grouped

    def _site_events(
        self, text: str = "", sites: set[str] | None = None, *, views: dict[str, ViewSnapshot] | None = None,
        since: float | None = None, as_of: float | None = None, relative: str = "", pivot: tuple[float, int] | None = None,
    ) -> dict[str, list[SiteEvent]]:
        colour = _query_colour(text)
        grouped: dict[str, list[SiteEvent]] = {}
        if views is None:
            index = self._full_site_events_index()
            cand_sites = [s for s in sites if s in index] if sites is not None else index.keys()
            for site in cand_sites:
                filtered = [
                    e for e in index[site]
                    if (since is None or e.ts >= since)
                    and (as_of is None or e.ts <= as_of)
                    and in_time_range((e.ts, e.sequence), relative, pivot)
                    and _label_matches_query(e.label, text)
                ]
                if not filtered:
                    continue
                if colour:
                    if not any(e.colour == colour for e in filtered):
                        continue
                    filtered = [e for e in filtered if e.colour == colour or (e.state != "seen" and not e.colour)]
                grouped[site] = filtered
            return grouped

        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(
                map_id, epoch, since=since, as_of=as_of, sites=tuple(sites or ()),
            ):
                if frame["snapshot_id"] not in views and in_time_range((frame["ts"], frame["sequence"]), relative, pivot):
                    for event in SiteEvent.from_frame(frame):
                        if (sites is None or event.site in sites) and _label_matches_query(event.label, text):
                            grouped.setdefault(event.site, []).append(event)
        for view in views.values():
            if (view.regions or view.reviews) and in_time_range((view.ts, view.sequence), relative, pivot):
                for event in SiteEvent.from_snapshot(view):
                    if (sites is None or event.site in sites) and _label_matches_query(event.label, text):
                        grouped.setdefault(event.site, []).append(event)

        for site, events in list(grouped.items()):
            events.sort(key=lambda e: (e.ts, e.sequence))
            if colour:
                if not any(e.colour == colour for e in events):
                    del grouped[site]
                else:
                    grouped[site] = [e for e in events if e.colour == colour or (e.state != "seen" and not e.colour)]
        return grouped

    def latest_sighting(
        self, target: str, *, since: float | None = None, as_of: float | None = None,
        supports: tuple[str, ...] = (),
    ) -> tuple[ViewSnapshot | None, set[str]]:
        """Find the last photographed detection, keeping support evidence tied to that frame."""
        grouped = self._site_events(target, since=since, as_of=as_of)
        seen = [e for events in grouped.values() for e in events if e.state == "seen" and e.box]
        on_surface = set()
        if supports and seen:
            on_surface = {
                (rel.subject_site, sid)
                for rel in self._relation_graph().query(predicate="on", as_of=as_of)
                if rel.object_label.lower() in supports
                for sid in rel.support_snapshots
            }
            supported = [e for e in seen if (e.site, e.snapshot_id) in on_surface]
            if supported:
                seen = supported
        if not seen:
            return None, set()
        latest = max(seen, key=lambda e: (e.ts, e.sequence))
        return self.get_snapshot(latest.snapshot_id), {s for s, sid in on_surface if sid == latest.snapshot_id}

    def location_history(self, target: str, *, as_of: float | None = None) -> list[dict[str, Any]]:
        """Rank inspection leads by distinct visits, never by the number of frames."""
        grouped = self._site_events(target, as_of=as_of)
        if not grouped:
            return []
        # A desk can outlast several separate occupancies. Count only frames which actually
        # support the relation, without assigning a common identity to the objects on it.
        supports = {
            (rel.subject_site, sid): (rel.object_site, rel.object_label)
            for rel in self._relation_graph().query(predicate="on", as_of=as_of)
            if rel.subject_site in grouped and rel.object_label.lower() in _SUPPORT_LABELS
            for sid in rel.support_snapshots
        }
        arrivals: dict[str, dict[tuple[str, int, int], tuple[float, int, str]]] = {}
        places: list[dict[str, Any]] = []
        for site, events in grouped.items():
            seen = [event for event in events if event.state == "seen"]
            if not seen:
                continue
            # The camera generation can change while the robot stays at one observation point.
            visits: dict[tuple[str, int, int], str] = {}
            for event in seen:
                if event.visit is None:
                    continue
                visit = event.visit[0], event.visit[2], event.visit[3]
                visits[visit] = event.snapshot_id
                if support := supports.get((site, event.snapshot_id)):
                    observations = arrivals.setdefault(support[0], {})
                    sample = event.ts, event.sequence, event.snapshot_id
                    if visit not in observations or sample > observations[visit]:
                        observations[visit] = sample
            last, latest = seen[-1], events[-1]
            place: dict[str, Any] = {
                "site": site, "label": last.label, "colour": last.colour, "has_region": last.box is not None,
                "object_position": list(last.position), "snapshot_id": last.snapshot_id,
                "last_seen_ts": last.ts, "state": latest.state, "detections": len(seen),
                "visits": len(visits), "sessions": len({key[0] for key in visits if key[0]}),
                "examples": list(visits.values())[-3:],
            }
            if latest.state != "seen":
                place.update(review_snapshot_id=latest.snapshot_id, review_ts=latest.ts)
            places.append(place)
        # The archive yields newest frames first. Each occupancy can belong to a different site.
        examples = {
            surface: [sid for _, _, sid in sorted(seen_at.values())[-3:]]
            for surface, seen_at in arrivals.items()
        }
        for place in places:
            support = supports.get((place["site"], place["snapshot_id"]))
            if support and support[0] in arrivals:
                place["support"] = {
                    "site": support[0], "label": support[1], "visits": len(arrivals[support[0]]),
                    "examples": examples[support[0]],
                }
        places.sort(key=lambda row: (
            row["state"] not in {"clear", "appearance_changed"},
            max(row["visits"], row.get("support", {}).get("visits", 0)), row["last_seen_ts"],
        ), reverse=True)
        return places

    def _episodes(
        self, views: dict[str, ViewSnapshot], text: str, sites: set[str] | None,
        since: float | None, as_of: float | None, relative: str, pivot: tuple[float, int] | None,
        *, all_frames: bool = False,
    ) -> tuple[list[dict[str, Any]], dict[str, list[SiteEvent]]]:
        """Project observations and their later reviews independently of the image ranking."""
        grouped = self._site_events(text, sites, views=views, since=since, as_of=as_of, relative=relative, pivot=pivot)
        colour = _query_colour(text)
        evidence: dict[str, dict[str, Any]] = {}
        steps: dict[str, list[SiteEvent]] = {}
        for site, events in grouped.items():
            item, anchors = summarize_episode(events)
            evidence[site] = item
            for event in (events if all_frames else anchors):
                steps.setdefault(event.snapshot_id, []).append(event)

        if as_of is None and since is None and pivot is None:
            for node in self._nodes:
                if node.site in evidence and (not colour or node.colour == colour):
                    evidence[node.site].update(last_seen_ts=node.last_seen, observed_sequence=node.sequence)
        return sorted(evidence.values(), key=lambda r: r["last_seen_ts"], reverse=True), steps

    def _load_photos(
        self, by_id: dict[str, ViewSnapshot], ids: Sequence[str], as_of: float | None,
    ) -> None:
        missing = tuple(int(key[5:]) for key in ids if key not in by_id)
        if missing:
            for view in self._saved_views(as_of, numbers=missing):
                by_id[view.snapshot_id] = view

    def _image_scores(
        self, by_id: dict[str, ViewSnapshot], text: str, similar_to: str, as_of: float | None,
    ) -> dict[str, float]:
        _, map_id, epoch = self._map_context or ("", "", 0)
        rank = getattr(self._vectors, "rank_images", None)
        if callable(rank):
            images = {v.snapshot_id: (v.ts, v.bgr) for v in by_id.values()}
            # Expand an object alias without discarding colours and spatial relations.
            prompt = text.strip()
            if not prompt.isascii():
                for aliases, key in _TARGET_SYNONYMS:
                    if prompt in aliases:
                        prompt = key
                        break
                    if any(alias in prompt for alias in aliases):
                        prompt = f"{prompt} {key}"
                        break
            scores: dict[str, float] = rank(
                prompt, images, similar_to=similar_to, map_id=map_id, epoch=epoch, as_of=as_of,
                store=self._history.store if self._history is not None else None,
            )
            # Score the whole archive but only decode the best missing photos for display.
            best = sorted(scores, key=scores.__getitem__, reverse=True)[:self._max_snapshots]
            self._load_photos(by_id, best, as_of)
            return scores
        return {}

    @staticmethod
    def _rank_photos(
        by_id: dict[str, ViewSnapshot], text: str, matching: set[str],
        similar_to: str, scores: dict[str, float],
    ) -> tuple[list[str], set[str]]:
        colour = _query_colour(text)
        views = list(by_id.values())
        matched = {
            v.snapshot_id for v in views
            if (any(o.site in matching and o.colour == colour for o in v.regions) if colour
                else any(_label_matches_query(lbl, text) for lbl in v.labels))
        }
        reviewed = {v.snapshot_id for v in views if any(r["site"] in matching for r in v.reviews)}
        if similar_to:
            views = [v for v in views if v.snapshot_id in scores]
            views.sort(key=lambda v: (scores[v.snapshot_id], v.ts, v.sequence), reverse=True)
        else:
            views.sort(key=lambda v: (
                v.snapshot_id in matched,
                0.0 if v.snapshot_id in matched else scores.get(v.snapshot_id, -2.0),
                v.ts, v.sequence,
            ), reverse=True)
        if scores:
            # The best frame from each visit precedes repeats within its match group.
            visits = set()
            repeats = set()
            for v in views:
                if v.visit is None:
                    continue
                group = v.snapshot_id in matched and not similar_to
                visit = (group, v.session_id, v.source_generation, v.visit)
                if visit in visits:
                    repeats.add(v.snapshot_id)
                visits.add(visit)
            views.sort(key=lambda v: (
                not similar_to and v.snapshot_id not in matched, v.snapshot_id in repeats,
            ))
        if reviewed and not similar_to:
            latest = max((by_id[key] for key in reviewed), key=lambda v: (v.ts, v.sequence))
            if views[0] is not latest:
                views = views[:1] + [latest] + [v for v in views[1:] if v is not latest]
        return [v.snapshot_id for v in views], matched

    def _region_photo(self, view: ViewSnapshot, site: str) -> tuple[dict[str, Any], bytes] | None:
        """Read a direct detection. A projected position cannot supply an object's pixels."""
        obj = next((o for o in view.regions if o.site == site), None)
        if obj is None or obj.box is None or view.frame_size is None:
            return None
        crop = obj.detail
        stored = None
        if crop is None and self._history is not None and self._map_context:
            _, map_id, epoch = self._map_context
            stored = self._history.store.load_crop(map_id, epoch, int(view.snapshot_id[5:]), site)
        source = "capture"
        if stored:
            data, width, height = stored
        else:
            if crop is None:
                source = "thumbnail"
                crop = thumbnail_crop(view.bgr, view.frame_size, obj.box)
                if not crop.size:
                    return None
            height, width = crop.shape[:2]
            data = encode_jpeg(crop)
        return {
            "snapshot_id": view.snapshot_id, "ts": view.ts, "sequence": view.sequence,
            "session_id": view.session_id, "archived": view.archived, "object_position": list(obj.target.position),
            "match": {"site": site, "label": obj.target.label, "colour": obj.colour,
                      "box": list(obj.box), "size": [width, height], "source": source},
        }, data

    def object_reference(self, reference: dict[str, str]) -> ObjectReference | None:
        """Read the original pixels once, even if later captures evict the viewpoint."""
        if not isinstance(reference, dict):
            return None
        view = self.get_snapshot(reference.get("snapshot_id", ""))
        site = reference.get("site", "")
        photo = self._region_photo(view, site) if view and site else None
        if not view or not photo:
            return None
        url = "data:image/jpeg;base64," + base64.b64encode(photo[1]).decode("ascii")
        return ObjectReference(view.snapshot_id, site, url)

    def rank_regions(
        self, snapshot_id: str, site: str, *, companions: Sequence[tuple[ViewSnapshot, str]] = (),
        views: dict[str, ViewSnapshot] | None = None, relative: str = "after", since: float | None = None,
        as_of: float | None = None, exclude_sites: Sequence[str] = (), after: str = "", jpeg: bytes | None = None,
    ) -> dict[str, Any]:
        """Rank indexed detections. Only a full photo request needs to decode and compare the winners."""
        if views is None:
            if self._support_tail is not None:
                self._name_view(self._support_tail)
            views = {v.snapshot_id: v for v in self._retained_views(as_of)}
        selected = views.get(snapshot_id) or self.get_snapshot(snapshot_id)
        if selected is None:
            return {"error": "snapshot_unavailable"}
        _, map_id, epoch = self._map_context or ("", "", 0)
        result: dict[str, Any] = {}
        vectors = self._vectors
        if vectors is None or not vectors.image_model:
            return {"error": "image_encoder_unavailable"}
        model = vectors.image_model

        # A different detection in the example frame is an already known alternative.
        others = [o.site for o in selected.regions if o.site != site]
        excluded = {site, *others, *exclude_sites}
        index = {
            (int(v.snapshot_id[5:]), o.site): (v.ts, v.sequence)
            for v in views.values() for o in v.regions if o.box and v.frame_size
        }
        store = self._history.store if self._history is not None else None
        features: dict[tuple[int, str], np.ndarray] = {}
        pivot = selected.ts, selected.sequence
        query_key = int(selected.snapshot_id[5:]), site
        unindexed = set()
        if store is not None:
            start = min(selected.ts, since) if since is not None else None
            for number, place, ts, seq, feature in store.region_index(map_id, epoch, model, start, as_of):
                key = number, place
                index[key] = ts, seq
                if feature is None:
                    unindexed.add(key)
                else:
                    features[key] = feature
        keys = [
            key for key, clock in index.items()
            if key[1] not in excluded and (since is None or clock[0] >= since)
            and in_time_range(clock, relative, pivot)
        ]
        # If the example and its co-visible neighbours exhaust the gallery, no encoding is needed.
        extra = {(int(view.snapshot_id[5:]), place): view for view, place in companions}
        needed = list(dict.fromkeys([query_key, *extra, *keys])) if keys else []
        missing = {key: index[key][0] for key in needed if key in unindexed}
        if missing and self._history is not None:
            progress = self._history.request_regions(map_id, epoch, missing)
            if progress == "failed":
                return {"error": "image_encoder_unavailable"}
            if progress:
                return {"indexing": {"ready": sum(key in features for key in needed), "total": len(needed)}}
        samples = {}
        for key in needed:
            if key in features:
                continue
            number, place = key
            if key == query_key and jpeg is not None:
                samples[key] = selected.ts, jpeg
            elif key in unindexed and store is not None:
                data = store.region_jpeg(map_id, epoch, number, place)
                if data:
                    samples[key] = index[key][0], data
            else:
                source_view = extra.get(key) or views[f"snap_{number:02d}"]
                crop = self._region_photo(source_view, place)
                if crop:
                    samples[key] = source_view.ts, crop[1]
        if samples:
            encoded = vectors.region_features(samples)
            if len(encoded) != len(samples):
                return {"error": "image_encoder_unavailable"}
            features.update(encoded)
            if store is not None:
                store.cache_regions(model, encoded)
        keys = [key for key in keys if key in features]
        # Each reference can match a different face of the same record.
        matrix = np.stack([features[k] for k in keys]) if keys else None

        def ranked_scores(query: tuple[int, str]) -> list[tuple[int, float]]:
            if matrix is None:
                return []
            scores = vectors.image_scores(features[query], matrix)
            return sorted(scores, key=lambda pair: (pair[1], index[keys[pair[0]]]), reverse=True)

        def best_views(
            scores: list[tuple[int, float]], skip: set[str], start: tuple[float, int] | None,
        ) -> dict[str, tuple[str, float]]:
            top: dict[str, tuple[str, float]] = {}
            for i, score in scores:
                number, place = keys[i]
                if place not in skip and (start is None or index[keys[i]] > start):
                    top.setdefault(place, (f"snap_{number:02d}", score))
            return top

        original = ranked_scores(query_key)
        winners = best_views(original, set(), None)
        if companions:
            skipped = {obj.site for view, _ in companions for obj in view.regions}
            start_at = max((view.ts, view.sequence) for view, _ in companions)
            per_view = [best_views(original, skipped, start_at)]
            per_view.extend(best_views(ranked_scores(k), skipped, start_at) for k in extra)
            totals = {p: sum(matches[p][1] for matches in per_view) for p in per_view[0]}
            order = sorted(totals, key=totals.__getitem__, reverse=True)
            result["multi_view"] = {
                "references": [
                    {"snapshot_id": view.snapshot_id, "site": place} for view, place in [(selected, site), *companions]
                ],
                "candidates": [
                    {"site": p, "snapshot_ids": [matches[p][0] for matches in per_view],
                     "scores": [round(matches[p][1], 5) for matches in per_view],
                     "image_score": round(totals[p] / len(per_view), 5)}
                    for p in order[:3]
                ],
            }
        sites = list(winners)
        result.update(image_model=model, total_sites=len(sites), co_visible=others)
        if after:
            if after not in winners:
                return {"error": "site_unavailable"}
            sites = sites[sites.index(after) + 1:]
        if len(sites) > 3:
            result["next_after"] = sites[2]
        # A visually strong match can have a later clearance within this search window.
        page = sites[:3]
        grouped = self._site_events(
            sites={site, *page}, views=views, since=since, as_of=as_of, relative=relative, pivot=pivot,
        )
        result["events"] = grouped
        result["candidates"] = [
            {"site": p, "snapshot_id": winners[p][0], "image_score": round(winners[p][1], 5),
             "state": grouped[p][-1].state}
            for p in page
        ]
        return result

    def _region_recall(
        self, selected: ViewSnapshot, site: str, views: dict[str, ViewSnapshot], *,
        detail: bool, relative: str, since: float | None, as_of: float | None,
        exclude_sites: Sequence[str], after: str, relations: bool = False,
    ) -> dict[str, Any]:
        photo = self._region_photo(selected, site)
        if not photo:
            return {"error": "region_unavailable", "views": []}
        ref, jpeg = photo
        _, map_id, epoch = self._map_context or ("", "", 0)
        result: dict[str, Any] = {
            "source": "visual_history", "map_id": map_id, "map_content_epoch": epoch, "views": [],
        }
        if relations:
            result["relations"] = self.query_relations(site=site, as_of=as_of)
        url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
        if detail:
            result.update(detail=ref.pop("match"), views=[ref], image_data_url=url)
            return result
        ranking = self.rank_regions(
            selected.snapshot_id, site, views=views, relative=relative, since=since, as_of=as_of,
            exclude_sites=exclude_sites, after=after, jpeg=jpeg,
        )
        if "error" in ranking:
            return {"error": ranking["error"], "views": []}
        if "indexing" in ranking:
            result.update(
                indexing=ranking["indexing"], reference={**ref, "site": site, "relative": relative},
                exclude_sites=list(exclude_sites), since=since, as_of=as_of, after=after,
            )
            return result
        result.update(
            candidates=True, image_model=ranking["image_model"], total_sites=ranking["total_sites"], image_data_urls=[url],
            reference={**ref, "site": site, "relative": relative, "co_visible": ranking["co_visible"]},
            exclude_sites=sorted(exclude_sites), since=since, as_of=as_of,
        )
        if "next_after" in ranking:
            result["next_after"] = ranking["next_after"]
        grouped = ranking["events"]
        self._load_photos(views, [v["snapshot_id"] for v in ranking["candidates"]], as_of)
        ref_img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) if jpeg else None
        ref_hist = extract_lab_hist(ref_img) if ref_img is not None and ref_img.size else None
        ref_patches = extract_crop_patches(ref_img) if ref_img is not None and ref_img.size else None
        ref_colour = str(ref["match"]["colour"])
        ref_events = grouped.get(site, [])
        # The selected example may be outside the search interval.
        if not any(e.snapshot_id == selected.snapshot_id for e in ref_events):
            ref_events.append(SiteEvent(
                selected.snapshot_id, selected.ts, selected.sequence, site,
                str(ref["match"]["label"]), ref_colour, tuple(ref["object_position"]),
                "seen", selected.ts, selected.sequence, None, ref["match"].get("box"),
            ))
        ref_cue = AppearanceCue(lab_hist=ref_hist, patches=ref_patches, colour_tag=ref_colour)
        for candidate in ranking["candidates"]:
            place, sid = candidate["site"], candidate["snapshot_id"]
            view = views.get(sid)
            winner = self._region_photo(view, place) if view else None
            if winner:
                meta, data = winner
                distance = math.dist(ref["object_position"], meta["object_position"])
                cand_img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if data else None
                cand_hist = extract_lab_hist(cand_img) if cand_img is not None and cand_img.size else None
                cand_patches = extract_crop_patches(cand_img) if cand_img is not None and cand_img.size else None
                cand_colour = str(meta["match"]["colour"])
                cand_events = grouped[place]
                latest = cand_events[-1]
                verdict = assess_site_identity(
                    ref_events,
                    cand_events,
                    ref_cue,
                    AppearanceCue(lab_hist=cand_hist, patches=cand_patches, colour_tag=cand_colour),
                )
                result["views"].append({
                    **meta, "image_score": candidate["image_score"], "distance_m": round(distance, 3),
                    "site_status": {"state": latest.state, "snapshot_id": latest.snapshot_id, "ts": latest.ts},
                    "identity": {
                        "state": verdict.state,
                        "is_proven": verdict.is_proven,
                        "needs_disambiguation": verdict.needs_disambiguation,
                        "color_sim": verdict.color_sim,
                        "patch_mnn_frac": verdict.patch_mnn_frac,
                        "patch_mnn_sim": verdict.patch_mnn_sim,
                        "reasons": list(verdict.reasons),
                    },
                })
                result["image_data_urls"].append("data:image/jpeg;base64," + base64.b64encode(data).decode("ascii"))
        return result

    def recall(
        self, text: str, *, snapshot_id: str = "", after: str = "", as_of: float | None = None,
        similar_to: str = "", timeline: bool = False, since: float | None = None, site: str = "",
        relative: str = "", detail: bool = False, exclude_sites: Sequence[str] = (), all_frames: bool = False,
        relations: bool = False,
    ) -> dict[str, Any]:
        """Read historical photos or a chronological account of changes at the requested sites."""
        from decision.vision.vlm_scene import encode_image_b64

        timeline = timeline or all_frames
        if detail:
            if not snapshot_id or not site:
                return {"error": "detail_reference_required", "views": []}
            if relative or timeline or similar_to or after or since is not None:
                return {"error": "detail_filters_conflict", "views": []}
        if relative and relative not in ("before", "through", "after"):
            return {"error": "invalid_relative", "views": []}
        region_search = bool(similar_to and site)
        if relative and not (snapshot_id or region_search):
            return {"error": "snapshot_required", "views": []}
        if exclude_sites and not region_search:
            return {"error": "region_reference_required", "views": []}
        if region_search and snapshot_id:
            return {"error": "choose_one_reference", "views": []}
        timeline = timeline or (not region_search and (since is not None or bool(site or relative)))
        if timeline and similar_to:
            return {"error": "choose_timeline_or_similarity", "views": []}
        if since is not None and as_of is not None and since > as_of:
            return {"error": "invalid_time_range", "views": []}
        saved = self._archive if timeline or region_search or as_of is None else self._saved_views(as_of)
        by_id = {
            v.snapshot_id: v for v in (*saved, *self._snapshots)
            if (as_of is None or v.ts <= as_of) and (since is None or v.ts >= since)
        }
        pinned = snapshot_id or similar_to
        tail = self._support_tail
        if (tail is not None and (timeline or region_search or (pinned and pinned == tail.snapshot_id))
                and (as_of is None or tail.ts <= as_of) and (since is None or tail.ts >= since)):
            self._name_view(tail)
            by_id[tail.snapshot_id] = tail
        sites = {site} if site else None
        pivot = None
        if pinned:
            selected = by_id.get(pinned) or self.get_snapshot(pinned)
            if selected is None or (as_of is not None and selected.ts > as_of):
                return {"error": "snapshot_unavailable", "views": []}
            if detail or region_search:
                return self._region_recall(selected, site, by_id, detail=detail, relative=relative,
                                           since=since, as_of=as_of, exclude_sites=exclude_sites, after=after,
                                           relations=relations)
            # A prior photo may identify the site without contributing to this interval.
            if since is None or selected.ts >= since:
                by_id[selected.snapshot_id] = selected
            if snapshot_id:
                snapshot_id = selected.snapshot_id
                focus = {region.site for region in selected.regions}
                focus.update(review["site"] for review in selected.reviews)
                if site and site not in focus:
                    return {"error": "site_unavailable", "views": []}
                sites = sites or focus
                if relative:
                    pivot = selected.ts, selected.sequence
            else:
                similar_to = selected.snapshot_id
        elif not timeline and text and len(by_id) >= self._max_snapshots:
            for view in self._saved_views(as_of, text=text):
                by_id.setdefault(view.snapshot_id, view)
        _, map_id, epoch = self._map_context or ("", "", 0)
        scores: dict[str, float] = {}
        if not timeline and not snapshot_id and (similar_to or text.strip()) and by_id:
            scores = self._image_scores(by_id, text, similar_to, as_of)
            if similar_to and len(by_id) > 1 and not scores:
                return {"error": "image_encoder_unavailable", "views": []}

        evidence, steps = self._episodes(by_id, text, sites, since, as_of, relative, pivot, all_frames=all_frames)
        if timeline:
            ids = sorted(steps, key=lambda key: (steps[key][0].ts, steps[key][0].sequence))
            matched = {key for key, events in steps.items() if any(e.state == "seen" for e in events)}
        else:
            matching = {row["site"] for row in evidence}
            ids, matched = self._rank_photos(by_id, text, matching, "" if snapshot_id else similar_to, scores)
            if snapshot_id:
                ids = [snapshot_id]

        if after and (timeline or not snapshot_id):
            if after not in ids:
                return {"error": "snapshot_unavailable", "views": []}
            ids = ids[ids.index(after) + 1:]
        self._load_photos(by_id, ids[:6], as_of)
        page = [by_id[key] for key in ids[:6] if key in by_id]
        result: dict[str, Any] = {
            "source": "visual_history", "map_id": map_id, "map_content_epoch": epoch,
            "query": text, "views": [], "evidence": evidence[:12],
            "region_search": bool(getattr(self._vectors, "image_model", "")),
        }
        if relations:
            rel_label = "" if site else text.strip()
            result["relations"] = self.query_relations(site=site, label=rel_label, as_of=as_of)
        if not timeline and as_of is not None:
            result["as_of"] = as_of
        if timeline:
            result.update(timeline=True, since=since, as_of=as_of, total_frames=len(steps))
            if all_frames:
                result["all_frames"] = True
            if pivot is not None:
                result["reference"] = {"snapshot_id": snapshot_id, "site": site, "relative": relative, "ts": pivot[0]}
            frames = [steps[view.snapshot_id] for view in page]
            page_sites = {e.site for frame_events in frames for e in frame_events}
            result["evidence"] = [row for row in evidence if row["site"] in page_sites]
            comparison = compare_sites(evidence, frames)
            if comparison:
                result["comparison"] = comparison
        if not page:
            return result
        if len(ids) > 6:
            result["next_after"] = page[-1].snapshot_id
        frame, rects = _history_sheet(page)
        result["sheet_size"] = [frame.shape[1], frame.shape[0]]
        for view, rect in zip(page, rects):
            meta = view.to_meta()
            meta["observed_from"] = [meta.pop(axis) for axis in ("x", "y", "z")]
            meta["label_match"] = view.snapshot_id in matched
            if timeline or any(obj.box for obj in view.regions):
                meta["image_rect"] = rect
                if view.frame_size:
                    meta["frame_size"] = list(view.frame_size)
                if view.regions:
                    # Direct detections remain selectable even if another site's review selected this frame.
                    meta["subjects"] = [
                        {"site": obj.site, "label": obj.target.label, "colour": obj.colour,
                         "box": list(obj.box) if obj.box else None}
                        for obj in view.regions
                    ]
            if timeline:
                meta["events"] = [
                    {"site": e.site, "state": e.state, "label": e.label, "colour": e.colour,
                     "object_position": list(e.position), "box": list(e.box) if e.box else None} for e in steps[view.snapshot_id]
                ]
            if view.snapshot_id in scores:
                meta["image_score"] = round(scores[view.snapshot_id], 5)
            result["views"].append(meta)

        # The contact sheet is already made of thumbnails. Keep their captions legible.
        encoded = encode_image_b64(frame, max_dim=max(frame.shape[:2]))
        if encoded:
            result["image_data_url"] = f"data:image/jpeg;base64,{encoded}"
        return result

    @staticmethod
    def _apply_view_to_relations(graph: TemporalRelationGraph, view: ViewSnapshot) -> None:
        endings = [
            (r["site"], r["state"])
            for r in view.reviews
            if r["state"] in {"clear", "appearance_changed"}
        ]
        if not endings and len(view.regions) < 2:
            return
        entities = [
            LocatedEntity(r.site, r.target.label, tuple(r.target.position), _region_extent(r))
            for r in view.regions
            if r.site
        ]
        if len(entities) >= 2:
            graph.observe_frame(entities, view.snapshot_id, view.ts, observer_yaw=view.yaw)
        for site, state in endings:
            graph.retract_site(site, ended_ts=view.ts, snapshot_id=view.snapshot_id, reason=f"site_{state}")

    def _relation_graph(self, as_of: float | None = None) -> TemporalRelationGraph:
        """Project relations in capture order, including late labels and archived clearances."""
        tail_id = (
            self._support_tail.snapshot_id
            if (self._support_tail is not None and self._support_tail.snapshot_id)
            else ""
        )
        if self._relations is None or self._relations_dirty or tail_id != self._relations_tail_id:
            views = self._retained_views(None)
            by_id = {v.snapshot_id: v for v in views}
            graph = TemporalRelationGraph()
            spilled: list[tuple[float, int, str, float, list[LocatedEntity], list[tuple[str, str]]]] = []
            if self._history is not None and self._map_context and (
                len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
            ):
                _, map_id, epoch = self._map_context
                for frame in self._history.store.site_history(map_id, epoch):
                    if frame["snapshot_id"] in by_id:
                        continue
                    endings = [
                        (r["site"], r["state"])
                        for r in frame["reviews"]
                        if r["state"] in {"clear", "appearance_changed"}
                    ]
                    if not endings and len(frame["regions"]) < 2:
                        continue
                    entities = [
                        LocatedEntity(
                            r["site"],
                            r["label"],
                            tuple(r["position"]),
                            _region_extent(FrameObject.from_region(r)),
                        )
                        for r in frame["regions"]
                        if r["site"]
                    ]
                    spilled.append((frame["ts"], frame["sequence"], frame["snapshot_id"], frame["yaw"], entities, endings))

            if spilled:
                spilled.sort(key=lambda row: row[:2])
                si, vi = 0, 0
                while si < len(spilled) and vi < len(views):
                    s_row = spilled[si]
                    v_row = views[vi]
                    if (s_row[0], s_row[1]) <= (v_row.ts, v_row.sequence):
                        ts, _, sid, yaw, entities, endings = s_row
                        if len(entities) >= 2:
                            graph.observe_frame(entities, sid, ts, observer_yaw=yaw)
                        for site, state in endings:
                            graph.retract_site(site, ended_ts=ts, snapshot_id=sid, reason=f"site_{state}")
                        si += 1
                    else:
                        self._apply_view_to_relations(graph, v_row)
                        vi += 1
                for ts, _, sid, yaw, entities, endings in spilled[si:]:
                    if len(entities) >= 2:
                        graph.observe_frame(entities, sid, ts, observer_yaw=yaw)
                    for site, state in endings:
                        graph.retract_site(site, ended_ts=ts, snapshot_id=sid, reason=f"site_{state}")
                for v_row in views[vi:]:
                    self._apply_view_to_relations(graph, v_row)
            else:
                for view in views:
                    self._apply_view_to_relations(graph, view)

            self._relations = graph
            self._relations_dirty = False
            self._relations_tail_id = tail_id
            self._relations_tail_clock = (views[-1].ts, views[-1].sequence) if views else None

        if as_of is None:
            return self._relations

        sliced = TemporalRelationGraph()
        for rel in self._relations.query(as_of=as_of):
            key = (rel.subject_site, rel.predicate, rel.object_site, None if rel.viewpoint_yaw is None else round(math.degrees(rel.viewpoint_yaw) / 20.0))
            sliced._edges.setdefault(key, []).append(rel)
            sliced._index_relation(rel)
        return sliced

    def _retained_views(self, as_of: float | None = None) -> list[ViewSnapshot]:
        by_id: dict[str, ViewSnapshot] = {}
        for view in (*self._archive, *self._snapshots):
            if as_of is not None and view.ts > as_of:
                continue
            by_id[view.snapshot_id] = view
        if self._support_tail is not None and (as_of is None or self._support_tail.ts <= as_of):
            if self._support_tail.snapshot_id:
                by_id[self._support_tail.snapshot_id] = self._support_tail
        return sorted(by_id.values(), key=lambda v: (v.ts, v.sequence))

    def query_relations(
        self,
        *,
        site: str = "",
        label: str = "",
        predicate: str = "",
        as_of: float | None = None,
        active_only: bool = False,
    ) -> list[dict[str, Any]]:
        """Query temporal spatial relations reconstructed at ``as_of``."""
        rels = self._relation_graph().query(
            site=site or None,
            label=None,
            predicate=predicate or None,
            as_of=as_of,
            active_only=active_only,
        )
        label_query = str(label or "").strip()
        if label_query:
            rels = [
                rel
                for rel in rels
                if _label_matches_query(rel.subject_label, label_query)
                or _label_matches_query(rel.object_label, label_query)
            ]
        return [rel.to_dict() for rel in rels]

    def _appearance_cue(self, event: SiteEvent) -> AppearanceCue:
        view = self.get_snapshot(event.snapshot_id)
        if view is None:
            return AppearanceCue(colour_tag=event.colour)
        obj = next((r for r in view.regions if r.site == event.site), None)
        if obj is None:
            return AppearanceCue(colour_tag=event.colour)
        lab_hist = obj.lab_hist
        patches = obj.patches
        if lab_hist is None or patches is None:
            crop = _region_crop_bgr(view, obj)
            if crop is not None:
                if lab_hist is None:
                    lab_hist = extract_lab_hist(crop)
                    obj.lab_hist = lab_hist
                if patches is None:
                    patches = extract_crop_patches(crop)
                    obj.patches = patches
        return AppearanceCue(
            lab_hist=lab_hist,
            patches=patches,
            extent_m=_region_extent(obj) if obj.surface is not None else None,
            colour_tag=obj.colour,
        )

    def _site_gallery(
        self,
        events: Sequence[SiteEvent],
        max_views: int = 4,
    ) -> list[tuple[SiteEvent, AppearanceCue]]:
        seen = [e for e in events if e.state == "seen"]
        if not seen:
            return []
        if len(seen) <= max_views:
            chosen = seen
        else:
            chosen_idx = {0, len(seen) - 1}
            angles = [
                math.atan2(e.observer[1] - e.position[1], e.observer[0] - e.position[0])
                if e.observer is not None and (e.observer[0] != e.position[0] or e.observer[1] != e.position[1])
                else None
                for e in seen
            ]
            while len(chosen_idx) < max_views:
                best_idx = -1
                best_score = -1.0
                for i in range(1, len(seen) - 1):
                    if i in chosen_idx:
                        continue
                    ang_i = angles[i]
                    if ang_i is not None and any(angles[j] is not None for j in chosen_idx):
                        ang_sep = min(
                            abs(math.atan2(math.sin(ang_i - angles[j]), math.cos(ang_i - angles[j])))
                            for j in chosen_idx if angles[j] is not None
                        )
                    else:
                        ang_sep = 0.0
                    idx_sep = min(abs(i - j) for j in chosen_idx) / float(len(seen))
                    score = ang_sep + 0.01 * idx_sep
                    if score > best_score:
                        best_score = score
                        best_idx = i
                if best_idx < 0:
                    break
                chosen_idx.add(best_idx)
            chosen = [seen[i] for i in sorted(chosen_idx)]
        return [(ev, self._appearance_cue(ev)) for ev in chosen]

    def _co_visible_distractor_sim(
        self,
        pairs: Sequence[tuple[SiteEvent | None, AppearanceCue | None]],
        exclude_sites: set[str],
    ) -> float | None:
        best: float | None = None
        for ev, query_cue in pairs:
            if ev is None or query_cue is None or query_cue.patches is None:
                continue
            view = self.get_snapshot(ev.snapshot_id)
            if view is None:
                continue
            for reg in view.regions:
                if reg.site in exclude_sites or not _label_matches_query(reg.target.label, ev.label):
                    continue
                other_patches = reg.patches
                if other_patches is None:
                    other_crop = _region_crop_bgr(view, reg)
                    other_patches = extract_crop_patches(other_crop) if other_crop is not None else None
                    if other_patches is not None:
                        reg.patches = other_patches
                if other_patches is None:
                    continue
                d_frac, d_sim, _ = patch_mnn_score(query_cue.patches, other_patches)
                d_cov = d_frac * d_sim
                best = d_cov if best is None else max(best, d_cov)
        return best

    def compare_sightings(self, first: dict[str, Any], second: dict[str, Any]) -> dict[str, Any]:
        """Only the selected detections can establish whether those two subjects were co-visible."""
        grouped = self._site_events(
            sites={first["site"], second["site"]},
            since=min(first["ts"], second["ts"]), as_of=max(first["ts"], second["ts"]),
        )
        a, b = (
            next(e for e in grouped[ref["site"]] if e.snapshot_id == ref["snapshot_id"] and e.state == "seen")
            for ref in (first, second)
        )
        cue_a, cue_b = self._appearance_cue(a), self._appearance_cue(b)
        events_a, events_b = [a], [b]
        distractor: float | None = None
        if first["site"] != second["site"] and first["snapshot_id"] != second["snapshot_id"]:
            a_clock, b_clock = (a.ts, a.sequence), (b.ts, b.sequence)
            earlier, later_clock, target_events = (
                (a, b_clock, events_a) if a_clock <= b_clock else (b, a_clock, events_b)
            )
            earlier_clock = (earlier.ts, earlier.sequence)
            target_events.extend(
                ev for ev in grouped.get(earlier.site, [])
                if ev.state != "seen" and earlier_clock < (ev.ts, ev.sequence) <= later_clock
            )
            distractor = self._co_visible_distractor_sim([(a, cue_b), (b, cue_a)], {a.site, b.site})
        verdict = assess_site_identity(events_a, events_b, cue_a, cue_b, distractor_sim=distractor)
        return {**asdict(verdict), "reasons": list(verdict.reasons)}

    def assess_sites(
        self,
        site_a: str,
        site_b: str,
        *,
        as_of: float | None = None,
        cue_a: AppearanceCue | None = None,
        cue_b: AppearanceCue | None = None,
        distractor_sim: float | None = None,
    ) -> dict[str, Any]:
        """Compare two sites with epistemic non-overclaiming and an advisory disambiguation action."""
        grouped = self._site_events(sites={site_a, site_b}, as_of=as_of)
        events_a, events_b = grouped.get(site_a, []), grouped.get(site_b, [])
        last_a = next((e for e in reversed(events_a) if e.state == "seen"), None)
        last_b = next((e for e in reversed(events_b) if e.state == "seen"), None)
        gal_a = (
            self._site_gallery(events_a)
            if cue_a is None
            else ([(last_a, cue_a)] if last_a is not None else [])
        )
        gal_b = (
            self._site_gallery(events_b)
            if cue_b is None
            else ([(last_b, cue_b)] if last_b is not None else [])
        )
        cues_a = [c for _, c in gal_a]
        cues_b = [c for _, c in gal_b]
        eff_cue_a = cue_a or (cues_a[-1] if cues_a else None)
        eff_cue_b = cue_b or (cues_b[-1] if cues_b else None)
        eff_distractor = distractor_sim
        if (
            eff_distractor is None
            and any(c.patches is not None for c in cues_a)
            and any(c.patches is not None for c in cues_b)
        ):
            idx_a, idx_b, _, _ = best_gallery_patch_match(cues_a, cues_b)
            if idx_a is not None and idx_b is not None:
                ev_a, cue_match_a = gal_a[idx_a]
                ev_b, cue_match_b = gal_b[idx_b]
                eff_distractor = self._co_visible_distractor_sim(
                    [(ev_a, cue_match_b), (ev_b, cue_match_a)],
                    {site_a, site_b},
                )
        verdict = assess_site_identity(
            events_a,
            events_b,
            eff_cue_a,
            eff_cue_b,
            distractor_sim=eff_distractor,
            gallery_a=cues_a,
            gallery_b=cues_b,
        )
        seen_a = {e.snapshot_id for e in events_a if e.state == "seen"}
        seen_b = {e.snapshot_id for e in events_b if e.state == "seen"}
        shared = sorted(seen_a & seen_b)
        blocked_snaps = sorted(
            {e.snapshot_id for e in (*events_a, *events_b) if e.state in {"blocked", "partial"}}
        )
        if verdict.state == "distinct_co_visible":
            disambiguation: dict[str, Any] = {
                "action": "show_co_visible_frame",
                "requires_authorization": False,
                "co_visible_snapshot_id": shared[0] if shared else "",
            }
        elif verdict.state in {"distinct_geometry", "distinct_appearance"}:
            disambiguation = {
                "action": "compare_observations",
                "requires_authorization": False,
            }
        elif verdict.state == "relocated_candidate":
            disambiguation = {
                "action": "confirm_relocation_candidate",
                "requires_authorization": False,
            }
        elif blocked_snaps:
            disambiguation = {
                "action": "inspect_alternate_view",
                "requires_authorization": True,
                "blocked_snapshots": blocked_snaps,
            }
        else:
            disambiguation = {
                "action": "clarify_visually",
                "requires_authorization": False,
                "blocked_snapshots": [],
            }
        return {
            **asdict(verdict),
            "reasons": list(verdict.reasons),
            "disambiguation": disambiguation,
        }

    def alternate_view(self, site: str, failed: set[str]) -> dict[str, Any] | None:
        """Pick a previously successful line of sight furthest from the blocked one."""
        grouped = self._site_events()
        events = grouped.get(site, [])
        if not events:
            return None
        blocked = events[-1]
        observer = blocked.observer
        if observer is None:
            return None
        ray = np.subtract(observer, blocked.position)

        def separation(a: np.ndarray, b: np.ndarray) -> float:
            angle = math.atan2(float(np.linalg.norm(np.cross(a, b))), float(a @ b))
            return round(math.degrees(angle), 1)

        seen = {e.snapshot_id for e in events if e.state == "seen"}
        candidates = []
        for candidate_site, history in grouped.items():
            if candidate_site != site and any(e.snapshot_id in seen and e.state == "seen" for e in history):
                continue
            for event in reversed(history):
                if event.state in {"clear", "appearance_changed"}:
                    break
                if event.state != "seen" or event.snapshot_id in failed or event.observer is None:
                    continue
                if candidate_site != site:
                    # Opposite sides of a visible object can produce different surface locations.
                    # Overlap licenses borrowing the view only, never merging the two records.
                    if event.label != blocked.label:
                        continue
                    ranges = math.dist(event.observer, event.position) + math.dist(observer, blocked.position)
                    if math.dist(event.position, blocked.position) > 2 * BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * ranges:
                        continue
                other = np.subtract(event.observer, blocked.position)
                angle = separation(ray, other)
                if angle:
                    candidates.append((angle, event, other))
        if not candidates:
            return None
        angle, chosen, primary = max(candidates, key=lambda row: (row[0], row[1].ts))
        result: dict[str, Any] = {
            "snapshot_id": chosen.snapshot_id, "site": chosen.site, "blocked_by": blocked.snapshot_id,
            "basis": "same_site" if chosen.site == site else "overlapping_observations",
            "separation_deg": angle,
        }
        # A mark can be hidden on just one of two similar objects. A second view
        # should inspect the other side, not repeat the best first angle.
        others = [(separation(primary, v), e) for _, e, v in candidates if e.snapshot_id != chosen.snapshot_id]
        if others:
            distance, second = max(others, key=lambda row: (row[0], row[1].ts))
            if distance:
                result["complement"] = {
                    "snapshot_id": second.snapshot_id, "site": second.site, "separation_deg": distance,
                }
        return result

    def propose_memory_views(
        self,
        site: str,
        grid: np.ndarray,
        origin: float,
        res: float,
        robot_xy: tuple[float, float],
        *,
        robot_z: float = 0.0,
        mark_points_3d: np.ndarray | None = None,
        mark_observer_xyz: np.ndarray | None = None,
        radii: Sequence[float] = (1.0, 1.5, 2.0),
        n_angles: int = 16,
        dist_weight: float = 0.25,
        max_views: int = 4,
        now_ts: float | None = None,
    ) -> list[dict[str, Any]]:
        """Propose advisory collision-free viewpoints from blocked history and optional mark normal."""
        events = self._site_events(sites={site}).get(site, [])
        if not events:
            return []
        summary, _ = summarize_episode(events)
        blocked_poses = tuple(
            e.observer[:2] for e in events if e.state in {"blocked", "partial"} and e.observer is not None
        )
        mark_normal_xy: tuple[float, float] | None = None
        if mark_points_3d is not None and mark_observer_xyz is not None:
            normal = estimate_mark_normal(mark_points_3d, mark_observer_xyz)
            if normal is not None:
                mark_normal_xy = (normal[0], normal[1])
        ref_ts = float(now_ts) if now_ts is not None else float(events[-1].ts)
        age_s = max(0.0, ref_ts - float(summary.get("last_seen_ts", events[-1].ts)))
        hint = MemorySiteHint(
            site=site,
            label=str(summary.get("label", events[-1].label)),
            position=events[-1].position,
            state=str(summary.get("state", "unknown")),
            age_s=age_s,
            blocked_observer_poses=blocked_poses,
            mark_normal_xy=mark_normal_xy,
        )
        cands = propose_inspection_views(
            grid,
            origin,
            res,
            hint,
            robot_xy,
            robot_z=robot_z,
            radii=radii,
            n_angles=n_angles,
            dist_weight=dist_weight,
            max_views=max_views,
        )
        return [asdict(cand) for cand in cands]

    def rank_frontiers_with_memory(
        self,
        frontiers: Sequence[dict[str, Any]],
        target_label: str,
        *,
        now_ts: float | None = None,
    ) -> list[dict[str, Any]]:
        """Re-rank frontiers using site clearance, uncertainty, and P1 support surfaces."""
        grouped = self._site_events(target_label)

        hints: list[MemorySiteHint] = []
        latest_ts = max((e.ts for evs in grouped.values() for e in evs), default=0.0)
        ref_ts = float(now_ts) if now_ts is not None else float(latest_ts)
        for site, events in grouped.items():
            summary, _ = summarize_episode(events)
            blocked_poses = tuple(
                e.observer[:2]
                for e in events
                if e.state in {"blocked", "partial"} and e.observer is not None
            )
            hints.append(
                MemorySiteHint(
                    site=site,
                    label=str(summary.get("label", events[-1].label)),
                    position=events[-1].position,
                    state=str(summary.get("state", "unknown")),
                    age_s=max(0.0, ref_ts - float(summary.get("last_seen_ts", events[-1].ts))),
                    blocked_observer_poses=blocked_poses,
                )
            )

        relations = self._relation_graph()
        on_rels = [
            rel
            for rel in relations.query(predicate="on", active_only=False)
            if _label_matches_query(rel.subject_label, target_label)
        ]
        cleared_supports = {rel.object_site for rel in on_rels if rel.status != "active"}
        active_support_sites = {rel.object_site for rel in on_rels if rel.status == "active"}
        support_positions: list[tuple[float, float]] = []
        seen_xy: set[tuple[float, float]] = set()
        for node in self._nodes:
            if node.label.strip().lower() not in _SUPPORT_LABELS:
                continue
            if node.site and node.site in cleared_supports and node.site not in active_support_sites:
                continue
            xy = (float(node.x), float(node.y))
            if xy not in seen_xy:
                seen_xy.add(xy)
                support_positions.append(xy)
        # Hints are already synonym-filtered by _site_events; pass "" so active_viewpoints preserves non-ASCII aliases.
        return score_frontiers_with_memory(
            frontiers,
            hints,
            "",
            support_positions=support_positions,
        )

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
        core = self._active_rust_core()
        if core is not None:
            inferred: tuple[str, list[str]] = core.infer_zone_room(float(x), float(y), float(radius_m))
            return inferred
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
        core = self._active_rust_core()
        if core is not None:
            return [
                {
                    "room": room,
                    "x": round(float(gx), 3),
                    "y": round(float(gy), 3),
                    "labels": labels,
                    "count": count,
                    "confirmed_count": confirmed_count,
                    "provisional": provisional,
                }
                for room, gx, gy, labels, count, confirmed_count, provisional in core.room_clusters(
                    float(anchor_xy[0]), float(anchor_xy[1]), 3.5
                )
            ]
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

    def matching_sites(self, query: str) -> list[LandmarkNode]:
        """Return observed positions without rounding or discarding their source sites."""
        return sorted(
            (n for n in self._nodes if _label_matches_query(n.label, query)),
            key=lambda n: (n.confirmed, n.hits, n.conf), reverse=True,
        )

    def has_site(self, site: str) -> bool:
        return any(n.site == site for n in self._nodes)

    def seen_together(self, first: str, second: str) -> bool:
        if not first or not second or first == second:
            return False
        return any({first, second} <= {obj.site for obj in view.regions} for view in reversed(self._snapshots))

    def query_landmarks(
        self,
        query: str = "",
        *,
        room: str = "",
        limit: int = 8,
    ) -> list[dict[str, Any]]:
        """Query persisted 3D landmarks by target alias/substring or inferred room."""
        core = self._active_rust_core()
        if core is not None:
            return [
                {
                    "label": lbl,
                    "x": round(float(x), 3),
                    "y": round(float(y), 3),
                    "z": round(float(z), 3),
                    "room": n_room,
                    "conf": round(float(conf), 3),
                    "hits": int(hits),
                    "confirmed": bool(confirmed),
                    "provisional": not bool(confirmed),
                }
                for lbl, x, y, z, n_room, conf, hits, confirmed in core.query_landmarks(
                    str(query or ""), str(room or ""), int(limit)
                )
            ]
        room_f = str(room or "").strip().lower()
        hits: list[dict[str, Any]] = []
        for node in self.matching_sites(query):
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

    def set_room_affinity_override(self, instruction: str, affinity: Mapping[str, float]) -> None:
        """Register zero-shot room affinity deltas for an unseen instruction."""
        key = str(instruction or "").strip().lower()
        if not key or not affinity:
            return
        cleaned = {
            str(room): float(max(-0.30, min(0.30, float(val))))
            for room, val in affinity.items()
            if math.isfinite(float(val))
        }
        if not cleaned:
            return
        if len(self._room_affinity_overrides) >= 64:
            self._room_affinity_overrides.clear()
        self._room_affinity_overrides[key] = cleaned

    def frontier_room_prior(self, x: float, y: float, instruction: str) -> float:
        key = str(instruction or "").strip().lower()
        override = self._room_affinity_overrides.get(key)
        if override is not None:
            room, _ = self.infer_zone_room(x, y, radius_m=3.0)
            adj = float(override.get(room, 0.0)) if room != "unknown" else 0.0
            if any(node.label == "doorway" and math.hypot(node.x - x, node.y - y) <= 2.4 for node in self._nodes):
                adj += 0.10
            return float(max(-0.25, min(0.35, adj)))
        core = self._active_rust_core()
        if core is not None:
            return float(core.frontier_room_prior(float(x), float(y), str(instruction or "")))
        target_key = _match_target_key(instruction)
        room, _ = self.infer_zone_room(x, y, radius_m=3.0)
        adj = 0.0
        if target_key and room != "unknown":
            adj += _TARGET_ROOM_AFFINITY.get(target_key, {}).get(room, 0.0)
        if any(node.label == "doorway" and math.hypot(node.x - x, node.y - y) <= 2.4 for node in self._nodes):
            adj += 0.10
        return float(max(-0.25, min(0.35, adj)))

    def frontier_room_priors(self, points_xy: Sequence[tuple[float, float]], instruction: str) -> list[float]:
        """Batch-evaluate frontier room priors for candidate XY coordinates."""
        pts = [(float(x), float(y)) for x, y in points_xy]
        key = str(instruction or "").strip().lower()
        if key not in self._room_affinity_overrides:
            core = self._active_rust_core()
            if core is not None:
                return [float(v) for v in core.frontier_room_priors_batch(pts, str(instruction or ""))]
        return [self.frontier_room_prior(x, y, instruction) for x, y in pts]

    def summarize_for_prompt(self, robot_xy: tuple[float, float], candidates: Sequence[Any] = ()) -> str:
        core = self._active_rust_core()
        if core is not None:
            cands_list = list(candidates)[:6]
            cand_xy = [
                (
                    float(c["x"] if isinstance(c, dict) else c.x),
                    float(c["y"] if isinstance(c, dict) else c.y),
                )
                for c in cands_list
            ]
            cand_labels = [
                str(c.get("label", "") if isinstance(c, dict) else getattr(c, "label", "")).strip()
                for c in cands_list
            ]
            summary: str = core.summarize_for_prompt(float(robot_xy[0]), float(robot_xy[1]), cand_xy, cand_labels)
            return summary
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
        if mem._rust_core is not None:
            for node in mem._nodes:
                mem._rust_core.push_landmark(node.label, node.x, node.y, node.z, node.conf, node.hits)
            for vn in mem._visited_nodes:
                mem._rust_core.push_visited_node(
                    vn.node_id,
                    vn.x,
                    vn.y,
                    vn.z,
                    vn.yaw,
                    vn.visits,
                    vn.path_index,
                    vn.snapshot_id,
                    vn.room,
                    vn.rejected_branches,
                )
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
