"""Shared room priors, bilingual label matching, and visual evidence records."""

from __future__ import annotations

import base64
import math
import re
from collections.abc import Sequence
from dataclasses import dataclass, field
from functools import lru_cache
from typing import Any

import cv2

from decision.semantic_navigation.observation import ObjectTarget
from memory.spatial.identity import (
    bhattacharyya_sim,
    extent_compatibility,
    extract_frame_appearances,
    patch_mnn_score,
)
from memory.spatial.visibility import DepthView, Surface
from memory.storage.temporal_store import thumbnail_crop
from runtime.msgs.numpy_compat import np
from runtime.msgs.scene import BELIEF_SIGMA_BASE, BELIEF_SIGMA_DEPTH_COEFF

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
    (("television", "tv", "monitor", "电视", "显示器"), "television"),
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


_DEFAULT_CROP_MAX_PX = 320
_SUPPORT_CROP_MAX_PX = 640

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
    tokens = re.findall(r"\b(?:red|green|blue)\b|[红绿蓝](?=色|杯|水杯|马克杯|瓶|箱|盒|椅|桌|包|球|卡|的)", text.lower())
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
                max_px = (
                    _SUPPORT_CROP_MAX_PX
                    if obj.target.label.strip().lower() in _SUPPORT_LABELS
                    else _DEFAULT_CROP_MAX_PX
                )
                if max(height, width) > max_px:
                    scale = max_px / max(height, width)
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


def _local_cue_similarity(ref_obj: FrameObject, cand_obj: FrameObject) -> float | None:
    """Compute multi-cue local similarity from cached Lab/patch descriptors without JPEG decode."""
    terms: list[tuple[float, float]] = []
    if (
        ref_obj.patches is not None
        and ref_obj.patches.ndim == 2
        and ref_obj.patches.shape[0] > 0
        and cand_obj.patches is not None
        and cand_obj.patches.ndim == 2
        and cand_obj.patches.shape[0] > 0
    ):
        frac, sim, _ = patch_mnn_score(ref_obj.patches, cand_obj.patches)
        terms.append((0.55, max(0.0, min(1.0, float(frac) * float(sim)))))
    if (
        ref_obj.lab_hist is not None
        and ref_obj.lab_hist.size
        and cand_obj.lab_hist is not None
        and cand_obj.lab_hist.size
    ):
        terms.append((0.35, max(0.0, min(1.0, float(bhattacharyya_sim(ref_obj.lab_hist, cand_obj.lab_hist))))))
    if not terms:
        return None
    if ref_obj.surface is not None and cand_obj.surface is not None:
        terms.append((0.10, max(0.0, min(1.0, float(extent_compatibility(_region_extent(ref_obj), _region_extent(cand_obj)))))))
    total_w = sum(w for w, _ in terms)
    return round(sum(w * s for w, s in terms) / total_w, 5)


_ROOM_PRIOR_ALIASES: dict[str, str] = {
    "dining": "dining_room",
    "dining_room": "dining",
    "warehouse_racks": "storage",
    "storage": "warehouse_racks",
    "qc_lab": "lab",
    "lab": "qc_lab",
}
