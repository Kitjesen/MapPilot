#!/usr/bin/env python3
"""Academic ObjectNav / GOAT-Bench / Absent-Target evaluation harness for office_floor_3000m2.

Computes exact 2D/3D collision-free geodesic shortest-path distance L* directly from
office_floor_3000m2.xml's 525 solid colliders (0.20m grid inflated by 0.32m robot radius,
including the +0.12m server-room ramp heightfield), scores existing qa_explore_* runs
retroactively, or executes live closed-loop MuJoCo + Orbbec 355 benchmark suites.
"""

from __future__ import annotations

import argparse
import heapq
import itertools
import json
import math
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OFFICE_DIR = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2"
OFFICE_XML = OFFICE_DIR / "physics" / "office_floor_3000m2.xml"
OFFICE_META = OFFICE_DIR / "layout_metadata.json"
ACCEPTANCE_SCRIPT = ROOT / "sim" / "scripts" / "mujoco" / "rgbd_visual_explore_acceptance.py"

FLOOR_SLAB_NAMES = frozenset({"ground_main", "srv_raised_floor", "srv_ramp"})
DEFAULT_GRID_RES_M = 0.20
DEFAULT_ROBOT_RADIUS_M = 0.32
DEFAULT_ROBOT_Z_MIN_OFFSET = 0.14
DEFAULT_ROBOT_Z_MAX_OFFSET = 1.80
DEFAULT_MAX_STEP_DZ_M = 0.06

# Physical XY half-extents (m) matching rgbd_visual_explore_acceptance.py + full office catalog.
CATEGORY_HALF_EXTENTS: dict[str, float] = {
    "traffic_cone": 0.30,
    "wet_floor_sign": 0.32,
    "first_aid_kit": 0.28,
    "backpack": 0.32,
    "hard_hat": 0.28,
    "cable_reel": 0.30,
    "fire_extinguisher": 0.28,
    "coffee_cart": 0.65,
    "tool_chest": 0.50,
    "tool_cart": 0.55,
    "hand_truck": 0.45,
    "plastic_crate": 0.35,
    "kettle": 0.28,
    "laptop": 0.30,
    "waste_bin": 0.30,
    "thermos": 0.18,
    "tea_set": 0.24,
    "desk_lamp": 0.22,
    "clipboard": 0.20,
    "notebook": 0.20,
    "stationery": 0.20,
    "book_set": 0.26,
    "vase": 0.20,
    "stapler": 0.16,
    "multimeter": 0.18,
    "security_camera": 0.20,
    "fire_alarm": 0.18,
    "toolbox": 0.32,
    "wall_clock": 0.25,
    "screwdrivers": 0.20,
    "power_box": 0.32,
    "storage_cart": 0.48,
    "chalkboard": 0.40,
    "microscope": 0.24,
    "parcel_box": 0.32,
}

_INSTRUCTION_TO_CATEGORY: tuple[tuple[tuple[str, ...], str], ...] = (
    (("backpack", "rucksack", "背包", "双肩包"), "backpack"),
    (("traffic cone", "safety cone", "cone", "锥桶", "安全锥", "路锥"), "traffic_cone"),
    (("fire extinguisher", "extinguisher", "灭火器"), "fire_extinguisher"),
    (("first aid", "medical kit", "急救箱", "医药箱"), "first_aid_kit"),
    (("wet floor", "小心地滑"), "wet_floor_sign"),
    (("coffee cart", "咖啡餐车", "咖啡车"), "coffee_cart"),
    (("tool chest", "工具柜"), "tool_chest"),
    (("tool cart", "工具车"), "tool_cart"),
    (("hand truck", "手推车"), "hand_truck"),
    (("hard hat", "helmet", "安全帽"), "hard_hat"),
    (("kettle", "电热水壶", "热水壶"), "kettle"),
    (("thermos", "保温杯"), "thermos"),
    (("laptop", "笔记本电脑"), "laptop"),
    (("cable reel", "绕线盘"), "cable_reel"),
    (("plastic crate", "周转箱"), "plastic_crate"),
    (("waste bin", "trash", "垃圾桶"), "waste_bin"),
)


@dataclass(frozen=True, slots=True)
class SolidCollider:
    """Solid physics collider parsed directly from office_floor_3000m2.xml."""

    name: str
    gtype: str
    pos: tuple[float, float, float]
    size: tuple[float, float, float]
    euler: tuple[float, float, float]
    z_min: float
    z_max: float
    aabb_xy: tuple[float, float, float, float]
    is_floor_slab: bool


@dataclass(frozen=True, slots=True)
class TargetInstance:
    """Ground-truth target instance from layout_metadata.json."""

    object_id: str
    category: str
    zone: str
    xyz: tuple[float, float, float]
    aabb_min_xy: tuple[float, float]
    aabb_max_xy: tuple[float, float]
    support: str = "floor"
    difficulty: str = "medium"


@dataclass(frozen=True, slots=True)
class GeodesicSolution:
    """Collision-free shortest path from start to nearest unobstructed target vantage cell."""

    reachable: bool
    l_star_m: float | None
    straight_line_m: float | None
    nearest_target_id: str
    nearest_target_zone: str
    vantage_xy: tuple[float, float] | None
    start_snapped_xy: tuple[float, float] | None
    vantage_count: int
    path_xy: tuple[tuple[float, float], ...] = ()


@dataclass(frozen=True, slots=True)
class BenchmarkEpisodeSpec:
    """One single-goal, absent-target, or GOAT sequential multi-goal benchmark episode."""

    episode_id: str
    suite: str
    start_pose: tuple[float, float, float, float]
    instructions: tuple[str, ...]
    target_presets: tuple[str, ...]
    is_absent: bool = False
    duration_s: float = 180.0
    per_goal_timeout_s: float | None = None
    approach_distance_m: float = 1.5
    difficulty: str = "medium"

    @property
    def is_goat(self) -> bool:
        return len(self.instructions) > 1


@dataclass(slots=True)
class GoalEvaluation:
    """Academic metrics for one single-goal episode or one GOAT sub-goal leg."""

    episode_id: str
    goal_index: int
    instruction: str
    target_preset: str
    is_absent: bool
    status: str  # "completed" | "incomplete"
    start_xy: tuple[float, float]
    final_xy: tuple[float, float] | None
    found_verified: bool
    phase: str
    l_exec_m: float
    l_star_1_5m: float | None
    l_star_2_0m: float | None
    straight_line_m: float | None
    nearest_target_id: str
    final_surface_dist_m: float | None
    min_surface_dist_m: float | None
    final_geodesic_dtg_1_5m: float | None
    sr_1_5m: float | None
    sr_2_0m: float | None
    sr_3_5m: float | None
    oracle_sr_1_5m: float | None
    oracle_sr_2_0m: float | None
    spl_1_5m: float | None
    spl_2_0m: float | None
    soft_spl_1_5m: float | None
    soft_spl_2_0m: float | None
    false_positive: bool | None
    memory_recall_used: bool = False
    vlm_calls: int = 0
    fast_vision_calls: int = 0
    scout_steps: int = 0
    scout_think_skips: int = 0
    orbbec_glass_fraction: float | None = None
    orbbec_hole_fraction: float | None = None
    contact_steps: int | None = None
    rooms_visited_count: int = 0
    elapsed_s: float | None = None
    artifact_dir: str = ""
    extra: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        row = asdict(self)
        # Compatibility aliases for sim/evaluation/regression_gate.py.
        row["task_id"] = self.episode_id if self.goal_index == 0 else f"{self.episode_id}#g{self.goal_index + 1}"
        row["success_1_5m"] = bool(self.sr_1_5m and self.sr_1_5m >= 0.5) if self.sr_1_5m is not None else (
            not self.false_positive if self.is_absent and self.false_positive is not None else False
        )
        row["success_2_0m"] = bool(self.sr_2_0m and self.sr_2_0m >= 0.5) if self.sr_2_0m is not None else False
        return row


def _euler_xyz_matrix(rx: float, ry: float, rz: float) -> np.ndarray:
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=np.float64)
    Ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=np.float64)
    Rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def distance_point_to_aabb_xy(
    px: float,
    py: float,
    lo: tuple[float, float],
    hi: tuple[float, float],
) -> float:
    """Exact 2D Euclidean distance from point (px, py) to axis-aligned box [lo, hi]."""
    dx = max(lo[0] - px, 0.0, px - hi[0])
    dy = max(lo[1] - py, 0.0, py - hi[1])
    return math.hypot(dx, dy)


def normalize_category(preset_or_category: str, instruction: str = "") -> str:
    """Map preset names ('office_backpack', 'backpack', 'absent') to canonical layout category."""
    raw = str(preset_or_category or "").strip().lower()
    if raw in {"absent", "office_absent", "none", "negative"}:
        return "absent"
    if raw.startswith("office_"):
        raw = raw[len("office_") :]
    if raw in CATEGORY_HALF_EXTENTS:
        return raw
    inst = str(instruction or "").strip().lower()
    for aliases, cat in _INSTRUCTION_TO_CATEGORY:
        if any(tok in inst for tok in aliases):
            return cat
    return raw


def compute_spl(success: bool, l_star_m: float, l_exec_m: float) -> float:
    """Exact Habitat/HM3D-OVON SPL = SR * L* / max(L_exec, L*)."""
    if not success:
        return 0.0
    if not (math.isfinite(l_star_m) and math.isfinite(l_exec_m)):
        return 0.0
    l_star = max(0.0, float(l_star_m))
    l_exec = max(0.0, float(l_exec_m))
    if l_star <= 1e-6:
        return 1.0
    return float(l_star / max(l_exec, l_star))


def compute_soft_spl(d_final_m: float, l_star_m: float, l_exec_m: float) -> float:
    """Exact SoftSPL = (1 - d_final / max(L*, 1e-3))_+ * L* / max(L_exec, L*)."""
    if not (math.isfinite(d_final_m) and math.isfinite(l_star_m) and math.isfinite(l_exec_m)):
        return 0.0
    l_star = max(0.0, float(l_star_m))
    l_exec = max(0.0, float(l_exec_m))
    d_fin = max(0.0, float(d_final_m))
    if l_star <= 1e-6:
        return 1.0 if d_fin <= 1e-3 else 0.0
    progress = max(0.0, 1.0 - d_fin / max(l_star, 1e-3))
    efficiency = l_star / max(l_exec, l_star)
    return float(progress * efficiency)


def compute_fpr(absent_rows: Sequence[Mapping[str, Any] | GoalEvaluation]) -> float | None:
    """False Positive Rate over absent-target episodes (target NOT in scene)."""
    if not absent_rows:
        return None
    fps = 0
    total = 0
    for row in absent_rows:
        fp = row.false_positive if isinstance(row, GoalEvaluation) else row.get("false_positive")
        if fp is None:
            continue
        total += 1
        if bool(fp):
            fps += 1
    return (fps / float(total)) if total > 0 else None


def aggregate_goat_metrics(
    goal_rows: Sequence[Mapping[str, Any] | GoalEvaluation],
    *,
    radius_key: str = "1_5m",
) -> dict[str, Any]:
    """Compute GOAT-Bench cold-start vs memory-recalled SPL and normalized path reduction."""
    spl_attr = f"spl_{radius_key}"
    soft_attr = f"soft_spl_{radius_key}"
    lstar_attr = f"l_star_{radius_key}"
    sr_attr = f"sr_{radius_key}"

    def _get(obj: Mapping[str, Any] | GoalEvaluation, key: str, default: Any = None) -> Any:
        return getattr(obj, key, default) if isinstance(obj, GoalEvaluation) else obj.get(key, default)

    cold_spls: list[float] = []
    rec_spls: list[float] = []
    cold_soft: list[float] = []
    rec_soft: list[float] = []
    cold_srs: list[float] = []
    rec_srs: list[float] = []
    cold_ratios: list[float] = []
    rec_ratios: list[float] = []
    direct_recall_hits = 0
    recalled_total = 0
    not_started_goals = 0
    goal_timeouts = 0

    for row in goal_rows:
        if bool(_get(row, "is_absent", False)):
            continue
        g_idx = int(_get(row, "goal_index", 0) or 0)
        recalled_flag = bool(_get(row, "memory_recall_used", False))
        is_recalled_leg = g_idx > 0 or recalled_flag
        phase = str(_get(row, "phase", "") or "")
        if phase == "NOT_STARTED_BUDGET":
            not_started_goals += 1
        extra = _get(row, "extra", None)
        if isinstance(extra, Mapping) and bool(extra.get("goal_timeout_triggered")):
            goal_timeouts += 1
        spl = _get(row, spl_attr)
        soft = _get(row, soft_attr)
        sr = _get(row, sr_attr)
        l_star = _get(row, lstar_attr)
        l_exec = _get(row, "l_exec_m")

        # Only compare L_exec/L* efficiency on succeeded goals so early aborts or unstarted
        # legs (L_exec == 0) cannot inflate path reduction.
        ratio: float | None = None
        if (
            sr is not None
            and float(sr) >= 0.5
            and l_star is not None
            and l_exec is not None
            and float(l_star) > 1e-3
        ):
            ratio = float(l_exec) / float(l_star)

        if is_recalled_leg:
            recalled_total += 1
            if recalled_flag:
                direct_recall_hits += 1
            if spl is not None:
                rec_spls.append(float(spl))
            if soft is not None:
                rec_soft.append(float(soft))
            if sr is not None:
                rec_srs.append(float(sr))
            if ratio is not None:
                rec_ratios.append(ratio)
        else:
            if spl is not None:
                cold_spls.append(float(spl))
            if soft is not None:
                cold_soft.append(float(soft))
            if sr is not None:
                cold_srs.append(float(sr))
            if ratio is not None:
                cold_ratios.append(ratio)

    mean_cold_spl = float(np.mean(cold_spls)) if cold_spls else None
    mean_rec_spl = float(np.mean(rec_spls)) if rec_spls else None
    mean_cold_soft = float(np.mean(cold_soft)) if cold_soft else None
    mean_rec_soft = float(np.mean(rec_soft)) if rec_soft else None
    mean_cold_ratio = float(np.mean(cold_ratios)) if cold_ratios else None
    mean_rec_ratio = float(np.mean(rec_ratios)) if rec_ratios else None

    path_reduction_pct: float | None = None
    if mean_cold_ratio is not None and mean_rec_ratio is not None and mean_cold_ratio > 1e-6:
        path_reduction_pct = round(100.0 * (1.0 - mean_rec_ratio / mean_cold_ratio), 2)

    spl_gain = (
        round(mean_rec_spl - mean_cold_spl, 4)
        if mean_cold_spl is not None and mean_rec_spl is not None
        else None
    )

    return {
        "cold_goals": len(cold_spls),
        "recalled_goals": recalled_total,
        "not_started_goals": not_started_goals,
        "goal_timeouts": goal_timeouts,
        "direct_memory_recall_hits": direct_recall_hits,
        "direct_memory_recall_rate": round(direct_recall_hits / float(recalled_total), 4) if recalled_total else None,
        "cold_sr": round(float(np.mean(cold_srs)), 4) if cold_srs else None,
        "memory_recalled_sr": round(float(np.mean(rec_srs)), 4) if rec_srs else None,
        "cold_spl": round(mean_cold_spl, 4) if mean_cold_spl is not None else None,
        "memory_recalled_spl": round(mean_rec_spl, 4) if mean_rec_spl is not None else None,
        "spl_gain": spl_gain,
        "cold_soft_spl": round(mean_cold_soft, 4) if mean_cold_soft is not None else None,
        "memory_recalled_soft_spl": round(mean_rec_soft, 4) if mean_rec_soft is not None else None,
        "cold_path_ratio": round(mean_cold_ratio, 4) if mean_cold_ratio is not None else None,
        "recalled_path_ratio": round(mean_rec_ratio, 4) if mean_rec_ratio is not None else None,
        "path_reduction_pct": path_reduction_pct,
    }


def load_solid_colliders(xml_path: Path = OFFICE_XML) -> list[SolidCollider]:
    """Parse all solid colliders (contype != 0) directly from office_floor_3000m2.xml."""
    root = ET.parse(xml_path).getroot()
    colliders: list[SolidCollider] = []
    for geom in root.findall("./worldbody/geom"):
        if geom.attrib.get("contype", "1").strip() == "0":
            continue
        gtype = geom.attrib.get("type", "box").strip().lower()
        if gtype == "plane":
            continue
        name = geom.attrib.get("name", "")
        pos_raw = [float(v) for v in geom.attrib.get("pos", "0 0 0").split()]
        pos = (pos_raw[0], pos_raw[1], pos_raw[2])
        euler_raw = [float(v) for v in geom.attrib.get("euler", "0 0 0").split()]
        euler = (euler_raw[0], euler_raw[1], euler_raw[2])
        sz_raw = [float(v) for v in geom.attrib.get("size", "0.1 0.1 0.1").split()]
        if gtype == "box":
            sx, sy, sz = sz_raw[0], sz_raw[1], sz_raw[2]
            rot = _euler_xyz_matrix(*euler)
            ext = np.abs(rot) @ np.array([sx, sy, sz], dtype=np.float64)
            hx, hy, hz = float(ext[0]), float(ext[1]), float(ext[2])
            size = (sx, sy, sz)
            aabb_xy = (pos[0] - hx, pos[1] - hy, pos[0] + hx, pos[1] + hy)
            z_min, z_max = pos[2] - hz, pos[2] + hz
        elif gtype == "cylinder":
            r = sz_raw[0]
            hz = sz_raw[1] if len(sz_raw) > 1 else 0.5
            size = (r, hz, 0.0)
            aabb_xy = (pos[0] - r, pos[1] - r, pos[0] + r, pos[1] + r)
            z_min, z_max = pos[2] - hz, pos[2] + hz
        elif gtype == "capsule" and "fromto" in geom.attrib:
            ft = [float(v) for v in geom.attrib["fromto"].split()]
            r = sz_raw[0]
            pos = (0.5 * (ft[0] + ft[3]), 0.5 * (ft[1] + ft[4]), 0.5 * (ft[2] + ft[5]))
            size = (r, 0.5 * math.hypot(ft[3] - ft[0], ft[4] - ft[1]), 0.0)
            aabb_xy = (min(ft[0], ft[3]) - r, min(ft[1], ft[4]) - r, max(ft[0], ft[3]) + r, max(ft[1], ft[4]) + r)
            z_min, z_max = min(ft[2], ft[5]) - r, max(ft[2], ft[5]) + r
        else:
            r = sz_raw[0]
            size = (r, r, r)
            aabb_xy = (pos[0] - r, pos[1] - r, pos[0] + r, pos[1] + r)
            z_min, z_max = pos[2] - r, pos[2] + r

        colliders.append(
            SolidCollider(
                name=name,
                gtype=gtype,
                pos=pos,
                size=size,
                euler=euler,
                z_min=z_min,
                z_max=z_max,
                aabb_xy=aabb_xy,
                is_floor_slab=name in FLOOR_SLAB_NAMES,
            )
        )
    return colliders


def load_office_targets(meta_path: Path = OFFICE_META) -> tuple[dict[str, Any], dict[str, list[TargetInstance]]]:
    """Load layout_metadata.json and index searchable target instances by category."""
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    by_cat: dict[str, list[TargetInstance]] = {}
    for obj in meta.get("searchable_objects") or []:
        cat = str(obj.get("category") or "").strip().lower()
        if not cat:
            continue
        xyz = obj.get("xyz") or [0.0, 0.0, 0.0]
        cx, cy, cz = float(xyz[0]), float(xyz[1]), float(xyz[2])
        half = float(CATEGORY_HALF_EXTENTS.get(cat, 0.30))
        inst = TargetInstance(
            object_id=str(obj.get("id") or cat),
            category=cat,
            zone=str(obj.get("zone") or ""),
            xyz=(cx, cy, cz),
            aabb_min_xy=(cx - half, cy - half),
            aabb_max_xy=(cx + half, cy + half),
            support=str(obj.get("support") or "floor"),
            difficulty=str(obj.get("difficulty") or "medium"),
        )
        by_cat.setdefault(cat, []).append(inst)
    return meta, by_cat


class OfficeGeodesicMap:
    """Exact 2D/3D collision-free geodesic distance grid derived from XML solid colliders."""

    def __init__(
        self,
        xml_path: Path = OFFICE_XML,
        meta_path: Path = OFFICE_META,
        *,
        resolution_m: float = DEFAULT_GRID_RES_M,
        robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
    ) -> None:
        self.xml_path = Path(xml_path)
        self.meta_path = Path(meta_path)
        self.resolution_m = float(resolution_m)
        self.robot_radius_m = float(robot_radius_m)

        self.meta, self.targets_by_category = load_office_targets(self.meta_path)
        bounds = self.meta.get("bounds_xy_m") or [0.0, 0.0, 60.0, 50.0]
        self.x_min, self.y_min, self.x_max, self.y_max = (float(v) for v in bounds[:4])
        self.nx = int(math.ceil((self.x_max - self.x_min) / self.resolution_m))
        self.ny = int(math.ceil((self.y_max - self.y_min) / self.resolution_m))

        self.colliders = load_solid_colliders(self.xml_path)
        self.solid_collider_count = len(self.colliders)

        self.floor_z = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.blocked = np.zeros((self.ny, self.nx), dtype=bool)
        # Exact tall solid colliders (walls, thin glass panes, door leaves, booths) for analytical LOS.
        self.los_colliders: list[SolidCollider] = [
            col for col in self.colliders
            if not col.is_floor_slab and col.z_max > 0.95 and col.z_min < 1.60
        ]

        self._dijkstra_cache: dict[tuple[int, int], tuple[np.ndarray, np.ndarray]] = {}
        self._build_grids()

    def _cell_center(self, ix: int, iy: int) -> tuple[float, float]:
        return (
            self.x_min + (ix + 0.5) * self.resolution_m,
            self.y_min + (iy + 0.5) * self.resolution_m,
        )

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        ix = int(math.floor((float(x) - self.x_min) / self.resolution_m))
        iy = int(math.floor((float(y) - self.y_min) / self.resolution_m))
        return max(0, min(self.nx - 1, ix)), max(0, min(self.ny - 1, iy))

    def _build_grids(self) -> None:
        xs = self.x_min + (np.arange(self.nx, dtype=np.float64) + 0.5) * self.resolution_m
        ys = self.y_min + (np.arange(self.ny, dtype=np.float64) + 0.5) * self.resolution_m

        # 1. Populate exact 3D floor heightfield (ground_main=0.0, srv_raised_floor=0.12, srv_ramp linear).
        for col in self.colliders:
            if not col.is_floor_slab or col.name == "ground_main":
                continue
            x0, y0, x1, y1 = col.aabb_xy
            ix0 = max(0, int(math.floor((x0 - self.x_min) / self.resolution_m)))
            ix1 = min(self.nx, int(math.ceil((x1 - self.x_min) / self.resolution_m)))
            iy0 = max(0, int(math.floor((y0 - self.y_min) / self.resolution_m)))
            iy1 = min(self.ny, int(math.ceil((y1 - self.y_min) / self.resolution_m)))
            if ix1 <= ix0 or iy1 <= iy0:
                continue
            if col.name == "srv_raised_floor":
                self.floor_z[iy0:iy1, ix0:ix1] = np.float32(col.z_max)
            elif col.name == "srv_ramp":
                sub_y = ys[iy0:iy1]
                span_y = max(1e-6, y1 - y0)
                t = np.clip((sub_y - y0) / span_y, 0.0, 1.0)
                ramp_z = (t * 0.12).astype(np.float32)
                self.floor_z[iy0:iy1, ix0:ix1] = np.maximum(self.floor_z[iy0:iy1, ix0:ix1], ramp_z[:, None])

        # 2. Rasterize all non-floor solid colliders (exact inflated OBB/cylinder + un-inflated LOS).
        r_inf = self.robot_radius_m
        for col in self.colliders:
            if col.is_floor_slab:
                continue
            x0, y0, x1, y1 = col.aabb_xy
            ix0 = max(0, int(math.floor((x0 - r_inf - self.x_min) / self.resolution_m)))
            ix1 = min(self.nx, int(math.ceil((x1 + r_inf - self.x_min) / self.resolution_m)))
            iy0 = max(0, int(math.floor((y0 - r_inf - self.y_min) / self.resolution_m)))
            iy1 = min(self.ny, int(math.ceil((y1 + r_inf - self.y_min) / self.resolution_m)))
            if ix1 <= ix0 or iy1 <= iy0:
                continue

            gx = xs[ix0:ix1][None, :]
            gy = ys[iy0:iy1][:, None]
            dx = gx - col.pos[0]
            dy = gy - col.pos[1]

            if col.gtype == "box":
                yaw = col.euler[2]
                if abs(yaw) > 1e-6:
                    c, s = math.cos(yaw), math.sin(yaw)
                    lx = c * dx + s * dy
                    ly = -s * dx + c * dy
                else:
                    lx, ly = dx, dy
                hx, hy = col.size[0], col.size[1]
                ox = np.maximum(np.abs(lx) - hx, 0.0)
                oy = np.maximum(np.abs(ly) - hy, 0.0)
                dist2 = ox * ox + oy * oy
                hit_nav = dist2 <= (r_inf * r_inf)
            elif col.gtype == "cylinder":
                rad = col.size[0]
                dist2 = dx * dx + dy * dy
                hit_nav = dist2 <= ((rad + r_inf) ** 2)
            else:
                ox = np.maximum(np.maximum(x0 - gx, 0.0), gx - x1)
                oy = np.maximum(np.maximum(y0 - gy, 0.0), gy - y1)
                dist2 = ox * ox + oy * oy
                hit_nav = dist2 <= (r_inf * r_inf)

            local_fz = self.floor_z[iy0:iy1, ix0:ix1]
            in_robot_z = (col.z_max > (local_fz + DEFAULT_ROBOT_Z_MIN_OFFSET)) & (
                col.z_min < (local_fz + DEFAULT_ROBOT_Z_MAX_OFFSET)
            )
            self.blocked[iy0:iy1, ix0:ix1] |= hit_nav & in_robot_z

    def is_navigable(self, x: float, y: float) -> bool:
        if not (self.x_min <= x <= self.x_max and self.y_min <= y <= self.y_max):
            return False
        ix, iy = self.world_to_grid(x, y)
        return not bool(self.blocked[iy, ix])

    def snap_to_navigable(self, x: float, y: float, *, max_snap_m: float = 0.80) -> tuple[int, int] | None:
        ix0, iy0 = self.world_to_grid(x, y)
        if not self.blocked[iy0, ix0]:
            return ix0, iy0
        max_cells = max(1, int(math.ceil(max_snap_m / self.resolution_m)))
        best: tuple[int, int] | None = None
        best_d2 = float("inf")
        for dy in range(-max_cells, max_cells + 1):
            iy = iy0 + dy
            if iy < 0 or iy >= self.ny:
                continue
            for dx in range(-max_cells, max_cells + 1):
                ix = ix0 + dx
                if ix < 0 or ix >= self.nx or self.blocked[iy, ix]:
                    continue
                cx, cy = self._cell_center(ix, iy)
                d2 = (cx - x) ** 2 + (cy - y) ** 2
                if d2 <= max_snap_m * max_snap_m and d2 < best_d2:
                    best_d2 = d2
                    best = (ix, iy)
        return best

    @staticmethod
    def _segment_hits_collider(
        ax: float,
        ay: float,
        bx: float,
        by: float,
        col: SolidCollider,
    ) -> bool:
        """Exact 2D segment-vs-OBB/cylinder intersection (prevents tunneling through thin glass panes)."""
        x0, y0, x1, y1 = col.aabb_xy
        if max(ax, bx) < x0 or min(ax, bx) > x1 or max(ay, by) < y0 or min(ay, by) > y1:
            return False
        if col.gtype == "cylinder":
            vx, vy = bx - ax, by - ay
            denom = vx * vx + vy * vy
            if denom <= 1e-12:
                return math.hypot(ax - col.pos[0], ay - col.pos[1]) <= col.size[0]
            t = max(0.0, min(1.0, ((col.pos[0] - ax) * vx + (col.pos[1] - ay) * vy) / denom))
            return math.hypot((ax + t * vx) - col.pos[0], (ay + t * vy) - col.pos[1]) <= col.size[0]
        # Transform segment into oriented box local coordinates and apply Liang-Barsky slab clipping.
        yaw = col.euler[2]
        c, s = (math.cos(yaw), math.sin(yaw)) if abs(yaw) > 1e-6 else (1.0, 0.0)
        dax, day = ax - col.pos[0], ay - col.pos[1]
        dbx, dby = bx - col.pos[0], by - col.pos[1]
        lax, lay = c * dax + s * day, -s * dax + c * day
        lbx, lby = c * dbx + s * dby, -s * dbx + c * dby
        hx, hy = col.size[0], col.size[1]
        tmin, tmax = 0.0, 1.0
        for p0, p1, half in ((lax, lbx, hx), (lay, lby, hy)):
            d = p1 - p0
            if abs(d) <= 1e-12:
                if p0 < -half or p0 > half:
                    return False
            else:
                inv = 1.0 / d
                t1 = (-half - p0) * inv
                t2 = (half - p0) * inv
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin = max(tmin, t1)
                tmax = min(tmax, t2)
                if tmin > tmax:
                    return False
        return True

    def _los_clear(
        self,
        ix0: int,
        iy0: int,
        _ix1: int,
        _iy1: int,
        target: TargetInstance,
        *,
        endpoint_clear_m: float = 0.28,
    ) -> bool:
        """Exact analytical 2D LOS checking no tall wall/glass divider blocks vantage -> target."""
        vx, vy = self._cell_center(ix0, iy0)
        tx, ty = target.xyz[0], target.xyz[1]
        dx, dy = tx - vx, ty - vy
        dist = math.hypot(dx, dy)
        if dist <= endpoint_clear_m:
            return True
        # Stop slightly short of target center so wall-mounted/wall-flush targets aren't self-occluded.
        frac = max(0.0, (dist - endpoint_clear_m) / dist)
        ex, ey = vx + dx * frac, vy + dy * frac
        for col in self.los_colliders:
            if self._segment_hits_collider(vx, vy, ex, ey, col):
                return False
        return True

    def dijkstra_from(self, start_xy: tuple[float, float]) -> tuple[tuple[int, int] | None, np.ndarray, np.ndarray]:
        """Run 8-connected 3D-slope-aware Dijkstra from start_xy (cached per snapped start cell)."""
        snapped = self.snap_to_navigable(start_xy[0], start_xy[1])
        if snapped is None:
            inf_grid = np.full((self.ny, self.nx), np.inf, dtype=np.float64)
            par_grid = np.full((self.ny, self.nx), -1, dtype=np.int32)
            return None, inf_grid, par_grid

        cached = self._dijkstra_cache.get(snapped)
        if cached is not None:
            return snapped, cached[0], cached[1]

        nx, ny = self.nx, self.ny
        res = self.resolution_m
        diag = res * math.sqrt(2.0)
        blocked_flat = self.blocked.ravel()
        fz_flat = self.floor_z.ravel()

        dist = np.full(nx * ny, np.inf, dtype=np.float64)
        parent = np.full(nx * ny, -1, dtype=np.int32)
        s_idx = snapped[1] * nx + snapped[0]
        dist[s_idx] = 0.0
        heap: list[tuple[float, int]] = [(0.0, s_idx)]

        neighbors = (
            (-1, 0, res, False),
            (1, 0, res, False),
            (0, -1, res, False),
            (0, 1, res, False),
            (-1, -1, diag, True),
            (1, -1, diag, True),
            (-1, 1, diag, True),
            (1, 1, diag, True),
        )

        while heap:
            d_cur, idx = heapq.heappop(heap)
            if d_cur > dist[idx]:
                continue
            iy, ix = divmod(idx, nx)
            z_cur = float(fz_flat[idx])
            for ox, oy, base_cost, is_diag in neighbors:
                nix = ix + ox
                niy = iy + oy
                if nix < 0 or nix >= nx or niy < 0 or niy >= ny:
                    continue
                n_idx = niy * nx + nix
                if blocked_flat[n_idx]:
                    continue
                if is_diag and (blocked_flat[iy * nx + nix] or blocked_flat[niy * nx + ix]):
                    continue
                dz = float(fz_flat[n_idx]) - z_cur
                if abs(dz) > DEFAULT_MAX_STEP_DZ_M:
                    continue
                step = math.hypot(base_cost, dz) if dz != 0.0 else base_cost
                nd = d_cur + step
                if nd < dist[n_idx]:
                    dist[n_idx] = nd
                    parent[n_idx] = idx
                    heapq.heappush(heap, (nd, n_idx))

        dist_2d = dist.reshape((ny, nx))
        parent_2d = parent.reshape((ny, nx))
        self._dijkstra_cache[snapped] = (dist_2d, parent_2d)
        return snapped, dist_2d, parent_2d

    def vantage_cells_for_target(
        self,
        target: TargetInstance,
        *,
        success_radius_m: float = 1.5,
    ) -> list[tuple[int, int]]:
        """Find collision-free cells within success_radius_m of target AABB with unobstructed LOS."""
        r = max(0.20, float(success_radius_m))
        x0, y0 = target.aabb_min_xy
        x1, y1 = target.aabb_max_xy
        ix0 = max(0, int(math.floor((x0 - r - self.x_min) / self.resolution_m)))
        ix1 = min(self.nx - 1, int(math.ceil((x1 + r - self.x_min) / self.resolution_m)))
        iy0 = max(0, int(math.floor((y0 - r - self.y_min) / self.resolution_m)))
        iy1 = min(self.ny - 1, int(math.ceil((y1 + r - self.y_min) / self.resolution_m)))
        tix, tiy = self.world_to_grid(target.xyz[0], target.xyz[1])

        in_radius: list[tuple[int, int]] = []
        strict_los: list[tuple[int, int]] = []
        for iy in range(iy0, iy1 + 1):
            for ix in range(ix0, ix1 + 1):
                if self.blocked[iy, ix]:
                    continue
                cx, cy = self._cell_center(ix, iy)
                if distance_point_to_aabb_xy(cx, cy, target.aabb_min_xy, target.aabb_max_xy) <= r:
                    in_radius.append((ix, iy))
                    if self._los_clear(ix, iy, tix, tiy, target, endpoint_clear_m=0.30):
                        strict_los.append((ix, iy))
        if strict_los:
            return strict_los
        # Fallback for tight corner/wall-recessed items: allow slightly wider endpoint clearance.
        relaxed = [
            (ix, iy)
            for ix, iy in in_radius
            if self._los_clear(ix, iy, tix, tiy, target, endpoint_clear_m=0.55)
        ]
        return relaxed or in_radius

    def targets_for_preset(self, target_preset: str, instruction: str = "") -> list[TargetInstance]:
        cat = normalize_category(target_preset, instruction)
        if cat == "absent":
            return []
        return list(self.targets_by_category.get(cat, ()))

    def shortest_path_to_targets(
        self,
        start_xy: tuple[float, float],
        targets: Sequence[TargetInstance],
        *,
        success_radius_m: float = 1.5,
        include_path: bool = False,
    ) -> GeodesicSolution:
        """Compute exact collision-free geodesic distance L* to nearest unobstructed vantage cell."""
        if not targets:
            return GeodesicSolution(False, None, None, "", "", None, None, 0)

        snapped, dist_2d, parent_2d = self.dijkstra_from(start_xy)
        if snapped is None:
            return GeodesicSolution(False, None, None, "", "", None, None, 0)
        start_snapped_xy = self._cell_center(*snapped)

        best_dist = math.inf
        best_cell: tuple[int, int] | None = None
        best_target: TargetInstance | None = None
        total_vantages = 0

        for target in targets:
            vantages = self.vantage_cells_for_target(target, success_radius_m=success_radius_m)
            total_vantages += len(vantages)
            for ix, iy in vantages:
                d = float(dist_2d[iy, ix])
                if d < best_dist:
                    best_dist = d
                    best_cell = (ix, iy)
                    best_target = target

        if best_cell is None or best_target is None or not math.isfinite(best_dist):
            return GeodesicSolution(False, None, None, "", "", None, start_snapped_xy, total_vantages)

        vantage_xy = self._cell_center(*best_cell)
        straight_m = math.hypot(vantage_xy[0] - start_snapped_xy[0], vantage_xy[1] - start_snapped_xy[1])
        path_pts: tuple[tuple[float, float], ...] = ()
        if include_path:
            rev: list[tuple[float, float]] = []
            cur = best_cell[1] * self.nx + best_cell[0]
            pflat = parent_2d.ravel()
            guard = self.nx * self.ny
            while cur >= 0 and guard > 0:
                cy_i, cx_i = divmod(cur, self.nx)
                rev.append(self._cell_center(cx_i, cy_i))
                cur = int(pflat[cur])
                guard -= 1
            rev.reverse()
            path_pts = tuple(rev)

        return GeodesicSolution(
            reachable=True,
            l_star_m=round(best_dist, 4),
            straight_line_m=round(straight_m, 4),
            nearest_target_id=best_target.object_id,
            nearest_target_zone=best_target.zone,
            vantage_xy=(round(vantage_xy[0], 3), round(vantage_xy[1], 3)),
            start_snapped_xy=(round(start_snapped_xy[0], 3), round(start_snapped_xy[1], 3)),
            vantage_count=total_vantages,
            path_xy=path_pts,
        )

    def shortest_path_to_preset(
        self,
        start_xy: tuple[float, float],
        target_preset: str,
        *,
        instruction: str = "",
        success_radius_m: float = 1.5,
        include_path: bool = False,
    ) -> GeodesicSolution:
        targets = self.targets_for_preset(target_preset, instruction)
        return self.shortest_path_to_targets(
            start_xy,
            targets,
            success_radius_m=success_radius_m,
            include_path=include_path,
        )


def _nearest_surface_dist_targets(
    px: float,
    py: float,
    targets: Sequence[TargetInstance],
) -> tuple[float, str]:
    best_d = math.inf
    best_id = ""
    for t in targets:
        d = distance_point_to_aabb_xy(px, py, t.aabb_min_xy, t.aabb_max_xy)
        if d < best_d:
            best_d = d
            best_id = t.object_id
    return best_d, best_id


def _load_motion_rows(run_dir: Path) -> list[dict[str, Any]]:
    for rel in (
        Path("native/motion/motion.jsonl"),
        Path("motion.jsonl"),
    ):
        p = run_dir / rel
        if p.is_file():
            rows = [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]
            driving = [r for r in rows if r.get("driving")]
            return driving or rows
    return []


def _trajectory_length_m(rows: Sequence[Mapping[str, Any]]) -> float:
    if len(rows) < 2:
        return 0.0
    return float(
        sum(
            math.hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"]))
            for a, b in itertools.pairwise(rows)
        )
    )


def _extract_contact_steps(summary: Mapping[str, Any]) -> int | None:
    contacts = summary.get("contacts")
    if isinstance(contacts, Mapping) and contacts.get("contact_steps") is not None:
        return int(contacts["contact_steps"])
    if isinstance(contacts, (int, float)):
        return int(contacts)
    return None


def _extract_contacts_by_geom(summary: Mapping[str, Any]) -> dict[str, Any]:
    contacts = summary.get("contacts")
    if isinstance(contacts, Mapping) and isinstance(contacts.get("contacts_by_geom"), Mapping):
        return dict(contacts["contacts_by_geom"])
    return {}


def _score_single_goal_leg(
    geo: OfficeGeodesicMap,
    *,
    episode_id: str,
    goal_index: int,
    instruction: str,
    target_preset: str,
    start_xy: tuple[float, float],
    final_xy: tuple[float, float] | None,
    l_exec_m: float,
    found_verified: bool,
    phase: str,
    status: str,
    min_surface_dist_m: float | None,
    final_surface_dist_m: float | None,
    nearest_target_id: str,
    vlm_calls: int,
    fast_vision_calls: int,
    scout_steps: int,
    scout_think_skips: int,
    orbbec_glass_fraction: float | None,
    orbbec_hole_fraction: float | None,
    contact_steps: int | None,
    rooms_visited_count: int,
    elapsed_s: float | None,
    memory_recall_used: bool,
    artifact_dir: str,
    extra: Mapping[str, Any] | None = None,
) -> GoalEvaluation:
    cat = normalize_category(target_preset, instruction)
    is_absent = cat == "absent"
    targets = geo.targets_for_preset(target_preset, instruction)
    extra_dict = dict(extra or {})

    if is_absent:
        return GoalEvaluation(
            episode_id=episode_id,
            goal_index=goal_index,
            instruction=instruction,
            target_preset="absent",
            is_absent=True,
            status=status,
            start_xy=(round(start_xy[0], 3), round(start_xy[1], 3)),
            final_xy=(round(final_xy[0], 3), round(final_xy[1], 3)) if final_xy is not None else None,
            found_verified=found_verified,
            phase=phase,
            l_exec_m=round(l_exec_m, 3),
            l_star_1_5m=None,
            l_star_2_0m=None,
            straight_line_m=None,
            nearest_target_id="",
            final_surface_dist_m=None,
            min_surface_dist_m=None,
            final_geodesic_dtg_1_5m=None,
            sr_1_5m=None,
            sr_2_0m=None,
            sr_3_5m=None,
            oracle_sr_1_5m=None,
            oracle_sr_2_0m=None,
            spl_1_5m=None,
            spl_2_0m=None,
            soft_spl_1_5m=None,
            soft_spl_2_0m=None,
            false_positive=bool(found_verified) if status == "completed" else None,
            memory_recall_used=memory_recall_used,
            vlm_calls=vlm_calls,
            fast_vision_calls=fast_vision_calls,
            scout_steps=scout_steps,
            scout_think_skips=scout_think_skips,
            orbbec_glass_fraction=orbbec_glass_fraction,
            orbbec_hole_fraction=orbbec_hole_fraction,
            contact_steps=contact_steps,
            rooms_visited_count=rooms_visited_count,
            elapsed_s=elapsed_s,
            artifact_dir=artifact_dir,
            extra=extra_dict,
        )

    sol_15 = geo.shortest_path_to_targets(start_xy, targets, success_radius_m=1.5)
    sol_20 = geo.shortest_path_to_targets(start_xy, targets, success_radius_m=2.0)

    final_geo_dtg: float | None = None
    if final_xy is not None and targets:
        sol_fin = geo.shortest_path_to_targets(final_xy, targets, success_radius_m=1.5)
        if sol_fin.reachable and sol_fin.l_star_m is not None:
            final_geo_dtg = round(sol_fin.l_star_m, 3)

    d_fin = final_surface_dist_m
    d_min = min_surface_dist_m
    not_started = phase == "NOT_STARTED_BUDGET"
    if not_started and status == "completed":
        sr_15: float | None = 0.0
        sr_20: float | None = 0.0
        sr_35: float | None = 0.0
        oracle_15: float | None = 0.0
        oracle_20: float | None = 0.0
        spl_15: float | None = 0.0 if sol_15.l_star_m is not None else None
        spl_20: float | None = 0.0 if sol_20.l_star_m is not None else None
        soft_15: float | None = 0.0 if sol_15.l_star_m is not None else None
        soft_20: float | None = 0.0 if sol_20.l_star_m is not None else None
    else:
        sr_15 = (1.0 if (found_verified and d_fin is not None and d_fin <= 1.5) else 0.0) if status == "completed" else None
        sr_20 = (1.0 if (found_verified and d_fin is not None and d_fin <= 2.0) else 0.0) if status == "completed" else None
        sr_35 = (1.0 if (found_verified and d_fin is not None and d_fin <= 3.5) else 0.0) if status == "completed" else None
        oracle_15 = (1.0 if (d_min is not None and d_min <= 1.5) else 0.0) if status == "completed" else None
        oracle_20 = (1.0 if (d_min is not None and d_min <= 2.0) else 0.0) if status == "completed" else None

        spl_15 = (
            round(compute_spl(bool(sr_15), sol_15.l_star_m, l_exec_m), 4)
            if sr_15 is not None and sol_15.l_star_m is not None
            else None
        )
        spl_20 = (
            round(compute_spl(bool(sr_20), sol_20.l_star_m, l_exec_m), 4)
            if sr_20 is not None and sol_20.l_star_m is not None
            else None
        )
        soft_15 = (
            round(compute_soft_spl(d_fin, sol_15.l_star_m, l_exec_m), 4)
            if status == "completed" and d_fin is not None and sol_15.l_star_m is not None
            else None
        )
        soft_20 = (
            round(compute_soft_spl(d_fin, sol_20.l_star_m, l_exec_m), 4)
            if status == "completed" and d_fin is not None and sol_20.l_star_m is not None
            else None
        )

    return GoalEvaluation(
        episode_id=episode_id,
        goal_index=goal_index,
        instruction=instruction,
        target_preset=f"office_{cat}" if cat and not cat.startswith("office_") else cat,
        is_absent=False,
        status=status,
        start_xy=(round(start_xy[0], 3), round(start_xy[1], 3)),
        final_xy=(round(final_xy[0], 3), round(final_xy[1], 3)) if final_xy is not None else None,
        found_verified=found_verified,
        phase=phase,
        l_exec_m=round(l_exec_m, 3),
        l_star_1_5m=round(sol_15.l_star_m, 3) if sol_15.l_star_m is not None else None,
        l_star_2_0m=round(sol_20.l_star_m, 3) if sol_20.l_star_m is not None else None,
        straight_line_m=round(sol_15.straight_line_m, 3) if sol_15.straight_line_m is not None else None,
        nearest_target_id=nearest_target_id or sol_15.nearest_target_id,
        final_surface_dist_m=round(d_fin, 3) if d_fin is not None else None,
        min_surface_dist_m=round(d_min, 3) if d_min is not None else None,
        final_geodesic_dtg_1_5m=final_geo_dtg,
        sr_1_5m=sr_15,
        sr_2_0m=sr_20,
        sr_3_5m=sr_35,
        oracle_sr_1_5m=oracle_15,
        oracle_sr_2_0m=oracle_20,
        spl_1_5m=spl_15,
        spl_2_0m=spl_20,
        soft_spl_1_5m=soft_15,
        soft_spl_2_0m=soft_20,
        false_positive=None,
        memory_recall_used=memory_recall_used,
        vlm_calls=vlm_calls,
        fast_vision_calls=fast_vision_calls,
        scout_steps=scout_steps,
        scout_think_skips=scout_think_skips,
        orbbec_glass_fraction=orbbec_glass_fraction,
        orbbec_hole_fraction=orbbec_hole_fraction,
        contact_steps=contact_steps,
        rooms_visited_count=rooms_visited_count,
        elapsed_s=elapsed_s,
        artifact_dir=artifact_dir,
        extra=extra_dict,
    )


def _pad_unstarted_goat_goals(
    geo: OfficeGeodesicMap,
    *,
    episode_id: str,
    start_index: int,
    expected_instructions: Sequence[str],
    expected_target_presets: Sequence[str],
    anchor_xy: tuple[float, float],
    orbbec_glass_fraction: float | None,
    orbbec_hole_fraction: float | None,
    contact_steps: int | None,
    rooms_visited_count: int,
    artifact_dir: str,
) -> list[GoalEvaluation]:
    """Emit zero-credit failed rows for trailing GOAT goals never started before budget expiry."""
    expected_count = max(len(expected_instructions), len(expected_target_presets))
    padded: list[GoalEvaluation] = []
    for idx in range(start_index, expected_count):
        g_inst = str(expected_instructions[idx]) if idx < len(expected_instructions) else ""
        g_preset = str(expected_target_presets[idx]) if idx < len(expected_target_presets) else ""
        g_targets = geo.targets_for_preset(g_preset, g_inst)
        d_fin: float | None = None
        nearest = ""
        if g_targets:
            d_fin, nearest = _nearest_surface_dist_targets(anchor_xy[0], anchor_xy[1], g_targets)
        padded.append(
            _score_single_goal_leg(
                geo,
                episode_id=episode_id,
                goal_index=idx,
                instruction=g_inst,
                target_preset=g_preset,
                start_xy=anchor_xy,
                final_xy=anchor_xy,
                l_exec_m=0.0,
                found_verified=False,
                phase="NOT_STARTED_BUDGET",
                status="completed",
                min_surface_dist_m=d_fin,
                final_surface_dist_m=d_fin,
                nearest_target_id=nearest,
                vlm_calls=0,
                fast_vision_calls=0,
                scout_steps=0,
                scout_think_skips=0,
                orbbec_glass_fraction=orbbec_glass_fraction,
                orbbec_hole_fraction=orbbec_hole_fraction,
                contact_steps=contact_steps,
                rooms_visited_count=rooms_visited_count,
                elapsed_s=0.0,
                memory_recall_used=False,
                artifact_dir=artifact_dir,
            )
        )
    return padded


def score_run_dir(
    run_dir: Path,
    geo: OfficeGeodesicMap,
    *,
    episode_id: str | None = None,
    override_target_preset: str = "",
    expected_instructions: Sequence[str] = (),
    expected_target_presets: Sequence[str] = (),
) -> list[GoalEvaluation]:
    """Score an existing rgbd_visual_explore_acceptance output directory (single-goal or GOAT)."""
    run_dir = Path(run_dir)
    ep_id = episode_id or run_dir.name
    summary_path = run_dir / "summary.json"
    nav_path = run_dir / "navigation.json"
    rep_path = run_dir / "native" / "motion" / "rgbd-explore-report.json"

    summary: dict[str, Any] = json.loads(summary_path.read_text(encoding="utf-8")) if summary_path.is_file() else {}
    nav: dict[str, Any] = json.loads(nav_path.read_text(encoding="utf-8")) if nav_path.is_file() else {}
    exp: dict[str, Any] = dict(summary.get("exploration") or {})
    if not exp and rep_path.is_file():
        exp = json.loads(rep_path.read_text(encoding="utf-8"))

    motion_rows = _load_motion_rows(run_dir)
    has_report = bool(exp)

    if not has_report and not motion_rows and not nav:
        return [
            GoalEvaluation(
                episode_id=ep_id,
                goal_index=0,
                instruction="",
                target_preset=override_target_preset,
                is_absent=False,
                status="incomplete",
                start_xy=(0.0, 0.0),
                final_xy=None,
                found_verified=False,
                phase="NO_ARTIFACTS",
                l_exec_m=0.0,
                l_star_1_5m=None,
                l_star_2_0m=None,
                straight_line_m=None,
                nearest_target_id="",
                final_surface_dist_m=None,
                min_surface_dist_m=None,
                final_geodesic_dtg_1_5m=None,
                sr_1_5m=None,
                sr_2_0m=None,
                sr_3_5m=None,
                oracle_sr_1_5m=None,
                oracle_sr_2_0m=None,
                spl_1_5m=None,
                spl_2_0m=None,
                soft_spl_1_5m=None,
                soft_spl_2_0m=None,
                false_positive=None,
                artifact_dir=str(run_dir),
            )
        ]

    start_raw = nav.get("start")
    if isinstance(start_raw, Sequence) and len(start_raw) >= 2:
        start_xy = (float(start_raw[0]), float(start_raw[1]))
    elif motion_rows:
        start_xy = (float(motion_rows[0]["x"]), float(motion_rows[0]["y"]))
    else:
        ds = geo.meta.get("default_start") or [4.0, 4.5, 0.48]
        start_xy = (float(ds[0]), float(ds[1]))

    depth_stats = dict(exp.get("depth_stats") or {})
    orbbec_glass = float(depth_stats["glass_fraction"]) if depth_stats.get("glass_fraction") is not None else None
    orbbec_hole = float(depth_stats["hole_fraction"]) if depth_stats.get("hole_fraction") is not None else None
    contact_steps = _extract_contact_steps(summary)
    contacts_by_geom = _extract_contacts_by_geom(summary)
    visual_search = dict(exp.get("visual_search") or {})
    explore_diag = dict(exp.get("explore_diagnostics") or {})
    scout_diag = dict(explore_diag.get("scout") or {})
    office_exp = dict(exp.get("office_exploration") or {})

    vlm_calls = int(exp.get("vlm_calls") or 0)
    fv_calls = int(visual_search.get("fast_vision_calls") or exp.get("fast_vision_calls") or 0)
    scout_steps = int(scout_diag.get("steps") or 0)
    scout_skips = int(scout_diag.get("think_skips") or 0)
    rooms_visited = int(office_exp.get("rooms_visited_count") or 0)
    mem_recall_hits = int(explore_diag.get("memory_recollection_hits") or exp.get("memory_recollection_hits") or 0)

    # Check for sequential multi-goal (GOAT-Bench) records emitted by rgbd_visual_explore_acceptance.py.
    exp_insts = tuple(
        str(s).strip()
        for s in (
            expected_instructions
            or nav.get("rgbd_visual_explore_instructions")
            or exp.get("goat_instructions")
            or ()
        )
        if str(s).strip()
    )
    exp_presets = tuple(
        str(s).strip()
        for s in (
            expected_target_presets
            or nav.get("rgbd_visual_explore_target_presets")
            or exp.get("goat_target_presets")
            or ()
        )
        if str(s).strip()
    )
    expected_goal_count = max(len(exp_insts), len(exp_presets))

    goat_records = (
        exp.get("sequential_goals")
        or exp.get("goat_goals")
        or summary.get("sequential_goals")
        or summary.get("goat_goals")
    )
    if isinstance(goat_records, list) and len(goat_records) >= 1:
        valid_records = [r for r in goat_records if isinstance(r, Mapping)]
        has_per_goal_fv = any(int(r.get("fast_vision_calls") or 0) > 0 for r in valid_records)
        has_per_goal_vlm = any(int(r.get("vlm_calls") or 0) > 0 for r in valid_records)
        results: list[GoalEvaluation] = []
        leg_start = start_xy
        for idx, rec in enumerate(valid_records):
            g_inst = str(rec.get("instruction") or (exp_insts[idx] if idx < len(exp_insts) else ""))
            g_preset = str(
                rec.get("target_preset")
                or rec.get("preset")
                or (exp_presets[idx] if idx < len(exp_presets) else "")
            )
            g_start_raw = rec.get("start_xy")
            if isinstance(g_start_raw, Sequence) and len(g_start_raw) >= 2:
                leg_start = (float(g_start_raw[0]), float(g_start_raw[1]))
            g_fin_raw = rec.get("final_xy") or rec.get("robot_final_xy")
            g_fin = (
                (float(g_fin_raw[0]), float(g_fin_raw[1]))
                if isinstance(g_fin_raw, Sequence) and len(g_fin_raw) >= 2
                else None
            )
            g_lexec = float(rec.get("path_length_m") or rec.get("l_exec_m") or 0.0)
            t0_s = rec.get("start_sim_time_s")
            t1_s = rec.get("end_sim_time_s")
            if g_lexec <= 0.0 and motion_rows and t0_s is not None and t1_s is not None:
                span = [
                    r for r in motion_rows
                    if float(t0_s) <= float(r.get("sim_time_s") or 0.0) <= float(t1_s)
                ]
                if len(span) >= 2:
                    g_lexec = _trajectory_length_m(span)
            g_found = bool(rec.get("found_verified", False))
            g_phase = str(rec.get("phase") or ("COMPLETED" if g_found else "FAILED"))
            g_d_fin = (
                float(rec["final_distance_to_target_surface_m"])
                if rec.get("final_distance_to_target_surface_m") is not None
                else None
            )
            g_d_min = (
                float(rec["min_distance_to_target_surface_m"])
                if rec.get("min_distance_to_target_surface_m") is not None
                else g_d_fin
            )
            g_targets = geo.targets_for_preset(g_preset, g_inst)
            g_nearest = str(rec.get("nearest_target_name") or "")
            if g_d_fin is None and g_fin is not None and g_targets:
                g_d_fin, g_nearest = _nearest_surface_dist_targets(g_fin[0], g_fin[1], g_targets)
                if g_d_min is None:
                    g_d_min = g_d_fin
            g_recall = bool(
                rec.get("memory_recall_used", False)
                or int(rec.get("memory_recollection_delta") or 0) > 0
                or int(rec.get("memory_recollection_hits") or 0) > 0
            )
            if rec.get("sim_elapsed_s") is not None:
                g_elapsed: float | None = round(max(0.0, float(rec["sim_elapsed_s"])), 2)
            elif t0_s is not None and t1_s is not None:
                g_elapsed = round(max(0.0, float(t1_s) - float(t0_s)), 2)
            elif rec.get("elapsed_s") is not None:
                g_elapsed = round(max(0.0, float(rec["elapsed_s"])), 2)
            else:
                g_elapsed = None
            raw_vlm = int(rec.get("vlm_calls") or 0) if "vlm_calls" in rec else 0
            raw_fv = int(rec.get("fast_vision_calls") or 0) if "fast_vision_calls" in rec else 0
            g_vlm = raw_vlm if has_per_goal_vlm else (raw_vlm or (vlm_calls if idx == 0 else 0))
            g_fv = raw_fv if has_per_goal_fv else (raw_fv or (fv_calls if idx == 0 else 0))
            leg_extra: dict[str, Any] = {"contacts_by_geom": contacts_by_geom}
            if rec.get("goal_timeout_triggered") is not None:
                leg_extra["goal_timeout_triggered"] = bool(rec["goal_timeout_triggered"])
            if rec.get("memory_recollection_delta") is not None:
                leg_extra["memory_recollection_delta"] = int(rec["memory_recollection_delta"])
            results.append(
                _score_single_goal_leg(
                    geo,
                    episode_id=ep_id,
                    goal_index=idx,
                    instruction=g_inst,
                    target_preset=g_preset,
                    start_xy=leg_start,
                    final_xy=g_fin,
                    l_exec_m=g_lexec,
                    found_verified=g_found,
                    phase=g_phase,
                    status="completed",
                    min_surface_dist_m=g_d_min,
                    final_surface_dist_m=g_d_fin,
                    nearest_target_id=g_nearest,
                    vlm_calls=g_vlm,
                    fast_vision_calls=g_fv,
                    scout_steps=scout_steps if idx == 0 else 0,
                    scout_think_skips=scout_skips if idx == 0 else 0,
                    orbbec_glass_fraction=orbbec_glass,
                    orbbec_hole_fraction=orbbec_hole,
                    contact_steps=contact_steps,
                    rooms_visited_count=rooms_visited,
                    elapsed_s=g_elapsed,
                    memory_recall_used=g_recall,
                    artifact_dir=str(run_dir),
                    extra=leg_extra,
                )
            )
            if g_fin is not None:
                leg_start = g_fin
        if results and expected_goal_count > len(results):
            results.extend(
                _pad_unstarted_goat_goals(
                    geo,
                    episode_id=ep_id,
                    start_index=len(results),
                    expected_instructions=exp_insts,
                    expected_target_presets=exp_presets,
                    anchor_xy=leg_start,
                    orbbec_glass_fraction=orbbec_glass,
                    orbbec_hole_fraction=orbbec_hole,
                    contact_steps=contact_steps,
                    rooms_visited_count=rooms_visited,
                    artifact_dir=str(run_dir),
                )
            )
        if results:
            return results

    instruction = str(
        exp.get("instruction")
        or nav.get("rgbd_visual_explore_instruction")
        or (exp_insts[0] if exp_insts else "")
    )
    target_preset = override_target_preset or str(
        exp.get("target_preset") or (exp_presets[0] if exp_presets else "")
    )
    if not target_preset:
        inferred = normalize_category("", instruction)
        target_preset = "absent" if inferred == "absent" else (f"office_{inferred}" if inferred else "")

    status = "completed" if has_report else "incomplete"
    phase = str(exp.get("phase") or ("INCOMPLETE" if not has_report else ""))
    disc_verified = any(
        str(d.get("status") or "").lower() == "verified"
        for d in list(exp.get("discovered_targets") or [])
    )
    found_verified = bool(exp.get("found_verified", False))
    if normalize_category(target_preset, instruction) == "absent":
        found_verified = bool(found_verified or exp.get("false_positive") or disc_verified)

    # Trim post-COMPLETED idle RL standing creep from L_exec, DTG, and elapsed time.
    eval_rows = motion_rows
    comp_t: float | None = None
    if found_verified and exp.get("completion_sim_time_s") is not None:
        try:
            cand_t = float(exp["completion_sim_time_s"])
            if math.isfinite(cand_t) and cand_t >= 0.0:
                comp_t = cand_t
        except (TypeError, ValueError):
            comp_t = None
    if comp_t is not None and motion_rows:
        sliced = [
            r for r in motion_rows
            if r.get("sim_time_s") is not None and float(r["sim_time_s"]) <= comp_t + 0.05
        ]
        if sliced:
            eval_rows = sliced

    l_exec_m = _trajectory_length_m(eval_rows) if eval_rows else float(office_exp.get("path_length_m") or 0.0)
    final_xy: tuple[float, float] | None = None
    comp_xy = exp.get("completion_robot_xy") if found_verified else None
    rf = exp.get("robot_final_xy")
    if (
        isinstance(comp_xy, Sequence)
        and len(comp_xy) >= 2
        and all(math.isfinite(float(v)) for v in comp_xy[:2])
    ):
        final_xy = (float(comp_xy[0]), float(comp_xy[1]))
    elif isinstance(rf, Sequence) and len(rf) >= 2:
        final_xy = (float(rf[0]), float(rf[1]))
    elif eval_rows:
        final_xy = (float(eval_rows[-1]["x"]), float(eval_rows[-1]["y"]))

    targets = geo.targets_for_preset(target_preset, instruction)
    d_min: float | None = (
        float(exp["min_distance_to_target_surface_m"])
        if exp.get("min_distance_to_target_surface_m") is not None
        else None
    )
    d_fin: float | None = (
        float(exp["final_distance_to_target_surface_m"])
        if exp.get("final_distance_to_target_surface_m") is not None
        else None
    )
    nearest_id = str(exp.get("nearest_target_name") or "")

    if targets and eval_rows:
        comp_min = math.inf
        comp_name = ""
        for r in eval_rows:
            d, n = _nearest_surface_dist_targets(float(r["x"]), float(r["y"]), targets)
            if d < comp_min:
                comp_min, comp_name = d, n
        if math.isfinite(comp_min):
            d_min = comp_min
        if final_xy is not None:
            d_fin, fn = _nearest_surface_dist_targets(final_xy[0], final_xy[1], targets)
            nearest_id = fn or comp_name or nearest_id

    elapsed_s: float | None = None
    if comp_t is not None:
        elapsed_s = round(comp_t, 2)
    elif eval_rows and "sim_time_s" in eval_rows[-1]:
        elapsed_s = round(float(eval_rows[-1]["sim_time_s"]), 2)

    single_results = [
        _score_single_goal_leg(
            geo,
            episode_id=ep_id,
            goal_index=0,
            instruction=instruction,
            target_preset=target_preset,
            start_xy=start_xy,
            final_xy=final_xy,
            l_exec_m=l_exec_m,
            found_verified=found_verified,
            phase=phase,
            status=status,
            min_surface_dist_m=d_min,
            final_surface_dist_m=d_fin,
            nearest_target_id=nearest_id,
            vlm_calls=vlm_calls,
            fast_vision_calls=fv_calls,
            scout_steps=scout_steps,
            scout_think_skips=scout_skips,
            orbbec_glass_fraction=orbbec_glass,
            orbbec_hole_fraction=orbbec_hole,
            contact_steps=contact_steps,
            rooms_visited_count=rooms_visited,
            elapsed_s=elapsed_s,
            memory_recall_used=mem_recall_hits > 0,
            artifact_dir=str(run_dir),
            extra={"contacts_by_geom": contacts_by_geom},
        )
    ]
    if has_report and expected_goal_count > 1:
        single_results.extend(
            _pad_unstarted_goat_goals(
                geo,
                episode_id=ep_id,
                start_index=1,
                expected_instructions=exp_insts,
                expected_target_presets=exp_presets,
                anchor_xy=final_xy or start_xy,
                orbbec_glass_fraction=orbbec_glass,
                orbbec_hole_fraction=orbbec_hole,
                contact_steps=contact_steps,
                rooms_visited_count=rooms_visited,
                artifact_dir=str(run_dir),
            )
        )
    return single_results


def build_suite_specs(suite: str) -> list[BenchmarkEpisodeSpec]:
    """Return curated academic evaluation episodes on 525-collider office_floor_3000m2."""
    quick = [
        BenchmarkEpisodeSpec(
            episode_id="quick_backpack_reception",
            suite="quick",
            start_pose=(14.5, 4.33, 0.48, 3.1416),
            instructions=("find the backpack",),
            target_presets=("office_backpack",),
            duration_s=180.0,
            approach_distance_m=1.5,
            difficulty="medium",
        ),
        BenchmarkEpisodeSpec(
            episode_id="quick_cone_corridor",
            suite="quick",
            start_pose=(17.5, 15.5, 0.48, 2.35),
            instructions=("find the orange traffic cone",),
            target_presets=("office_traffic_cone",),
            duration_s=180.0,
            approach_distance_m=1.5,
            difficulty="medium",
        ),
        BenchmarkEpisodeSpec(
            episode_id="quick_extinguisher_east",
            suite="quick",
            start_pose=(36.0, 15.5, 0.48, 0.0),
            instructions=("find the red fire extinguisher",),
            target_presets=("office_fire_extinguisher",),
            duration_s=180.0,
            approach_distance_m=1.5,
            difficulty="easy",
        ),
    ]
    standard_extra = [
        BenchmarkEpisodeSpec(
            episode_id="std_kettle_cafe",
            suite="standard",
            start_pose=(12.0, 15.5, 0.48, 2.1),
            instructions=("find the electric kettle",),
            target_presets=("office_kettle",),
            duration_s=210.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
        BenchmarkEpisodeSpec(
            episode_id="std_first_aid_reception",
            suite="standard",
            start_pose=(14.5, 11.5, 0.48, -2.2),
            instructions=("find the first aid kit",),
            target_presets=("office_first_aid_kit",),
            duration_s=180.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
        BenchmarkEpisodeSpec(
            episode_id="std_tool_chest_studio",
            suite="standard",
            start_pose=(42.25, 22.0, 0.48, 0.0),
            instructions=("find the metal tool chest",),
            target_presets=("office_tool_chest",),
            duration_s=210.0,
            approach_distance_m=1.5,
            difficulty="medium",
        ),
    ]
    goat = [
        BenchmarkEpisodeSpec(
            episode_id="goat_cone_then_backpack",
            suite="goat",
            start_pose=(17.5, 15.5, 0.48, 2.35),
            instructions=("find the orange traffic cone", "find the backpack"),
            target_presets=("office_traffic_cone", "office_backpack"),
            duration_s=260.0,
            per_goal_timeout_s=130.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
        BenchmarkEpisodeSpec(
            episode_id="goat_reception_3goal_chain",
            suite="goat",
            start_pose=(14.5, 4.33, 0.48, 3.1416),
            instructions=(
                "find the backpack",
                "find the orange traffic cone",
                "find the red fire extinguisher",
            ),
            target_presets=(
                "office_backpack",
                "office_traffic_cone",
                "office_fire_extinguisher",
            ),
            duration_s=360.0,
            per_goal_timeout_s=120.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
    ]
    absent = [
        BenchmarkEpisodeSpec(
            episode_id="absent_microwave",
            suite="absent",
            start_pose=(14.5, 4.33, 0.48, 3.1416),
            instructions=("find the microwave",),
            target_presets=("absent",),
            is_absent=True,
            duration_s=120.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
        BenchmarkEpisodeSpec(
            episode_id="absent_red_bicycle",
            suite="absent",
            start_pose=(17.5, 15.5, 0.48, 2.35),
            instructions=("find the red bicycle",),
            target_presets=("absent",),
            is_absent=True,
            duration_s=120.0,
            approach_distance_m=1.5,
            difficulty="hard",
        ),
    ]

    key = str(suite).strip().lower()
    if key == "quick":
        return quick
    if key == "standard":
        return [*quick, *standard_extra]
    if key == "goat":
        return goat
    if key == "absent":
        return absent
    raise ValueError(f"Unknown live suite: {suite!r}")


def _mean_or_none(vals: Sequence[float | None]) -> float | None:
    clean = [float(v) for v in vals if v is not None and math.isfinite(float(v))]
    return round(float(np.mean(clean)), 4) if clean else None


def aggregate_evaluations(rows: Sequence[GoalEvaluation]) -> dict[str, Any]:
    """Compute academic summary metrics across completed ObjectNav, GOAT, and Absent evaluations."""
    completed = [r for r in rows if r.status == "completed"]
    incomplete = [r for r in rows if r.status != "completed"]
    present = [r for r in completed if not r.is_absent]
    absent = [r for r in completed if r.is_absent]
    # Deduplicate episode-level contact_steps across sequential GOAT legs sharing one run dir.
    ep_contacts: dict[tuple[str, str], int] = {}
    for r in completed:
        if r.contact_steps is None:
            continue
        key = (r.episode_id, r.artifact_dir)
        ep_contacts[key] = max(ep_contacts.get(key, 0), int(r.contact_steps))
    contacts_known = list(ep_contacts.values())

    by_episode: dict[str, list[GoalEvaluation]] = {}
    for r in present:
        by_episode.setdefault(r.episode_id, []).append(r)
    goat_rows = [r for ep_rows in by_episode.values() if len(ep_rows) > 1 for r in ep_rows]

    return {
        "completed_goals": len(completed),
        "present_goals": len(present),
        "absent_goals": len(absent),
        "incomplete_runs": len(incomplete),
        "sr_1_5m": _mean_or_none([r.sr_1_5m for r in present]),
        "sr_2_0m": _mean_or_none([r.sr_2_0m for r in present]),
        "sr_3_5m_legacy": _mean_or_none([r.sr_3_5m for r in present]),
        "oracle_sr_1_5m": _mean_or_none([r.oracle_sr_1_5m for r in present]),
        "oracle_sr_2_0m": _mean_or_none([r.oracle_sr_2_0m for r in present]),
        "spl_1_5m": _mean_or_none([r.spl_1_5m for r in present]),
        "spl_2_0m": _mean_or_none([r.spl_2_0m for r in present]),
        "soft_spl_1_5m": _mean_or_none([r.soft_spl_1_5m for r in present]),
        "soft_spl_2_0m": _mean_or_none([r.soft_spl_2_0m for r in present]),
        "mean_l_star_1_5m": _mean_or_none([r.l_star_1_5m for r in present]),
        "mean_l_exec_m": _mean_or_none([r.l_exec_m for r in present]),
        "mean_final_dtg_m": _mean_or_none([r.final_surface_dist_m for r in present]),
        "mean_min_dtg_m": _mean_or_none([r.min_surface_dist_m for r in present]),
        "mean_final_geodesic_dtg_m": _mean_or_none([r.final_geodesic_dtg_1_5m for r in present]),
        "fpr": compute_fpr(absent),
        "mean_vlm_calls": _mean_or_none([float(r.vlm_calls) for r in completed]),
        "mean_fast_vision_calls": _mean_or_none([float(r.fast_vision_calls) for r in completed]),
        "mean_orbbec_glass_fraction": _mean_or_none([r.orbbec_glass_fraction for r in completed]),
        "total_contact_steps": int(sum(contacts_known)) if contacts_known else None,
        "collision_free_rate": (
            round(sum(1 for c in contacts_known if c == 0) / float(len(contacts_known)), 4)
            if contacts_known
            else None
        ),
        "goat": aggregate_goat_metrics(goat_rows) if goat_rows else None,
    }


def _fmt_pct(val: float | None) -> str:
    return f"{100.0 * val:.1f}%" if val is not None else "n/a"


def _fmt_f(val: float | None, digits: int = 3) -> str:
    return f"{val:.{digits}f}" if val is not None else "n/a"


def format_markdown_report(
    report: Mapping[str, Any],
) -> str:
    """Render a paper-ready Markdown evaluation report with summary and per-episode tables."""
    agg = report["aggregate"]
    episodes: list[dict[str, Any]] = list(report["episodes"])
    lines = [
        f"# Office 3000m² ObjectNav Benchmark (`{report['suite']}`)",
        "",
        f"- **World**: `{report['world']}` ({report['solid_collider_count']} solid colliders, "
        f"grid `{report['grid_res_m']:.2f}m`, robot radius `{report['robot_radius_m']:.2f}m`)",
        f"- **Depth Sensor**: `{report.get('depth_noise', 'orbbec_355')}`",
        "",
        "## Aggregate Metrics",
        "",
        "| Metric | Value |",
        "| --- | ---: |",
        f"| Completed Target Goals | {agg['present_goals']} (absent: {agg['absent_goals']}, incomplete: {agg['incomplete_runs']}) |",
        f"| **SR@1.5m** | **{_fmt_pct(agg['sr_1_5m'])}** |",
        f"| **SR@2.0m** | **{_fmt_pct(agg['sr_2_0m'])}** |",
        f"| SR@3.5m (legacy) / Oracle SR@2.0m | {_fmt_pct(agg['sr_3_5m_legacy'])} / {_fmt_pct(agg['oracle_sr_2_0m'])} |",
        f"| **SPL@1.5m** | **{_fmt_f(agg['spl_1_5m'], 4)}** |",
        f"| **SPL@2.0m** | **{_fmt_f(agg['spl_2_0m'], 4)}** |",
        f"| **SoftSPL@1.5m / @2.0m** | **{_fmt_f(agg['soft_spl_1_5m'], 4)}** / {_fmt_f(agg['soft_spl_2_0m'], 4)} |",
        f"| Mean L*@1.5m / L_exec (m) | {_fmt_f(agg['mean_l_star_1_5m'], 2)} / {_fmt_f(agg['mean_l_exec_m'], 2)} |",
        f"| Mean DTG Final / Min (m) | {_fmt_f(agg['mean_final_dtg_m'], 3)} / {_fmt_f(agg['mean_min_dtg_m'], 3)} |",
        f"| Absent-Target **FPR** | {_fmt_pct(agg['fpr'])} |",
        f"| Mean VLM / FastVision Calls | {_fmt_f(agg['mean_vlm_calls'], 1)} / {_fmt_f(agg['mean_fast_vision_calls'], 1)} |",
        f"| Mean Orbbec Glass Fraction | {_fmt_pct(agg['mean_orbbec_glass_fraction'])} |",
        f"| Collision-Free Rate / Contacts | {_fmt_pct(agg['collision_free_rate'])} / {agg['total_contact_steps'] if agg['total_contact_steps'] is not None else 'n/a'} |",
        "",
    ]

    goat = agg.get("goat")
    if isinstance(goat, Mapping):
        path_red = goat.get("path_reduction_pct")
        path_red_txt = f"{float(path_red):+.1f}%" if path_red is not None else "n/a"
        cold_ratio = goat.get("cold_path_ratio")
        rec_ratio = goat.get("recalled_path_ratio")
        cold_ratio_txt = f"{float(cold_ratio):.2f}x" if cold_ratio is not None else "n/a"
        rec_ratio_txt = f"{float(rec_ratio):.2f}x" if rec_ratio is not None else "n/a"
        lines.extend([
            "## GOAT-Bench Sequential Multi-Goal Summary",
            "",
            "| Cold SR / SPL@1.5m | Recalled SR / SPL@1.5m | SPL Gain | Cold Path Ratio | Recalled Path Ratio | Path Reduction | Direct Recall Hits |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
            f"| {_fmt_pct(goat.get('cold_sr'))} / {_fmt_f(goat.get('cold_spl'), 4)} "
            f"| {_fmt_pct(goat.get('memory_recalled_sr'))} / {_fmt_f(goat.get('memory_recalled_spl'), 4)} "
            f"| {_fmt_f(goat.get('spl_gain'), 4)} | {cold_ratio_txt} "
            f"| {rec_ratio_txt} "
            f"| {path_red_txt} "
            f"| {goat.get('direct_memory_recall_hits', 0)}/{goat.get('recalled_goals', 0)} |",
            "",
        ])

    lines.extend([
        "## Per-Episode Breakdown",
        "",
        "| Episode | Target | L*@1.5m | L_exec | Final DTG | Min DTG | SR@1.5 | SR@2.0 | SPL@1.5 | SPL@2.0 | SoftSPL@1.5 | VLM/FV | Glass | Contacts |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for ep in episodes:
        name = ep["episode_id"] + (f" (G{ep['goal_index'] + 1})" if ep.get("goal_index", 0) > 0 else "")
        if ep["status"] != "completed":
            lines.append(
                f"| `{name}` | `{ep['target_preset'] or '-'}` | {_fmt_f(ep['l_star_1_5m'], 2)} | {_fmt_f(ep['l_exec_m'], 2)} "
                f"| n/a | n/a | _inc_ | _inc_ | n/a | n/a | n/a | {ep['vlm_calls']}/{ep['fast_vision_calls']} | n/a | n/a |"
            )
            continue
        if ep["is_absent"]:
            fp_txt = "FP" if ep["false_positive"] else "TN"
            lines.append(
                f"| `{name}` | `absent` | - | {_fmt_f(ep['l_exec_m'], 2)} | - | - | {fp_txt} | - | - | - | - "
                f"| {ep['vlm_calls']}/{ep['fast_vision_calls']} | {_fmt_pct(ep['orbbec_glass_fraction'])} "
                f"| {ep['contact_steps'] if ep['contact_steps'] is not None else 'n/a'} |"
            )
            continue
        sr15 = "1" if ep["sr_1_5m"] and ep["sr_1_5m"] >= 0.5 else "0"
        sr20 = "1" if ep["sr_2_0m"] and ep["sr_2_0m"] >= 0.5 else "0"
        lines.append(
            f"| `{name}` | `{ep['target_preset']}` | {_fmt_f(ep['l_star_1_5m'], 2)} | {_fmt_f(ep['l_exec_m'], 2)} "
            f"| {_fmt_f(ep['final_surface_dist_m'], 3)} | {_fmt_f(ep['min_surface_dist_m'], 3)} "
            f"| {sr15} | {sr20} | {_fmt_f(ep['spl_1_5m'], 4)} | {_fmt_f(ep['spl_2_0m'], 4)} "
            f"| {_fmt_f(ep['soft_spl_1_5m'], 4)} | {ep['vlm_calls']}/{ep['fast_vision_calls']} "
            f"| {_fmt_pct(ep['orbbec_glass_fraction'])} "
            f"| {ep['contact_steps'] if ep['contact_steps'] is not None else 'n/a'} |"
        )
    lines.append("")
    seen_contact_eps: set[tuple[str, str]] = set()
    contact_notes: list[str] = []
    for ep in episodes:
        by_geom = (ep.get("extra") or {}).get("contacts_by_geom")
        if not isinstance(by_geom, Mapping) or not by_geom:
            continue
        key = (str(ep.get("episode_id") or ""), str(ep.get("artifact_dir") or ""))
        if key in seen_contact_eps:
            continue
        seen_contact_eps.add(key)
        parts = []
        for gname, stats in sorted(by_geom.items()):
            if not isinstance(stats, Mapping):
                continue
            bodies = ",".join(str(b) for b in (stats.get("robot_bodies") or []))
            parts.append(
                f"`{gname}` ({int(stats.get('steps') or 0)} steps, "
                f"min_d={float(stats.get('min_distance_m') or 0.0):.5f}m, "
                f"t={float(stats.get('first_sim_time_s') or 0.0):.2f}..{float(stats.get('last_sim_time_s') or 0.0):.2f}s"
                + (f", bodies={bodies}" if bodies else "")
                + ")"
            )
        if parts:
            contact_notes.append(f"- `{key[0]}`: " + "; ".join(parts))
    if contact_notes:
        lines.extend(["## Contact Breakdown", "", *contact_notes, ""])
    return "\n".join(lines)


def _run_live_episode(
    spec: BenchmarkEpisodeSpec,
    out_dir: Path,
    *,
    depth_noise: str,
    vlm_backend: str,
    fast_vision: bool,
    fast_vision_python: str,
    fast_vision_port: int,
    use_saved_map: bool,
    approach_distance_override: float | None,
    per_goal_timeout_override: float | None = None,
) -> int:
    sx, sy, sz, syaw = spec.start_pose
    eff_approach = approach_distance_override if approach_distance_override is not None else spec.approach_distance_m
    eff_per_goal = per_goal_timeout_override if per_goal_timeout_override is not None else spec.per_goal_timeout_s
    cmd = [
        sys.executable,
        str(ACCEPTANCE_SCRIPT),
        "--out-dir",
        str(out_dir),
        "--world-preset",
        "office_floor_3000m2",
        "--start",
        f"{sx},{sy},{sz},{syaw}",
        "--depth-noise",
        depth_noise,
        "--vlm-backend",
        vlm_backend,
        "--duration-s",
        str(float(spec.duration_s)),
        "--approach-distance",
        str(float(eff_approach)),
        "--fast-vision" if fast_vision else "--no-fast-vision",
        "--fast-vision-python",
        fast_vision_python,
        "--fast-vision-port",
        str(int(fast_vision_port)),
        "--use-saved-map" if use_saved_map else "--no-use-saved-map",
    ]
    if spec.is_goat:
        cmd.extend([
            "--instructions",
            "; ".join(spec.instructions),
            "--target-presets",
            ",".join(spec.target_presets),
        ])
        if eff_per_goal is not None and eff_per_goal > 0.0:
            cmd.extend(["--per-goal-timeout-s", str(float(eff_per_goal))])
    else:
        cmd.extend([
            "--instruction",
            spec.instructions[0],
            "--target-preset",
            spec.target_presets[0],
        ])
    proc = subprocess.run(cmd, cwd=str(ROOT), check=False)
    return int(proc.returncode)


def _discover_existing_dirs(artifacts_dir: Path, explicit: Sequence[Path], pattern: str) -> list[Path]:
    if explicit:
        return [Path(p).resolve() for p in explicit]
    if not artifacts_dir.is_dir():
        return []
    return sorted(p.resolve() for p in artifacts_dir.glob(pattern) if p.is_dir())


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--suite",
        choices=("quick", "standard", "goat", "absent", "score-existing"),
        default="score-existing",
    )
    parser.add_argument(
        "--eval-existing",
        nargs="*",
        type=Path,
        default=None,
        help="Retroactively score existing qa_explore_* run directories (pass paths or leave empty to glob artifacts/qa_explore_*).",
    )
    parser.add_argument("--artifacts-dir", type=Path, default=ROOT / "artifacts")
    parser.add_argument("--pattern", default="qa_explore_*")
    parser.add_argument("--out-dir", type=Path, default=ROOT / "build" / "office_objectnav_benchmark")
    parser.add_argument("--out-json", type=Path, default=None)
    parser.add_argument("--out-md", type=Path, default=None)
    parser.add_argument("--depth-noise", default="orbbec_355")
    parser.add_argument("--vlm-backend", default="kimi")
    parser.add_argument("--fast-vision", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fast-vision-python", default=sys.executable)
    parser.add_argument("--fast-vision-port", type=int, default=18765)
    parser.add_argument("--use-saved-map", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--approach-distance", type=float, default=None)
    parser.add_argument(
        "--per-goal-timeout-s",
        type=float,
        default=None,
        help="Override per-goal sim-time cap (seconds) forwarded to GOAT multi-goal episodes.",
    )
    parser.add_argument("--grid-res-m", type=float, default=DEFAULT_GRID_RES_M)
    parser.add_argument("--robot-radius-m", type=float, default=DEFAULT_ROBOT_RADIUS_M)
    parser.add_argument("--dry-run", action=argparse.BooleanOptionalAction, default=False)
    args = parser.parse_args(argv)

    t0 = time.perf_counter()
    geo = OfficeGeodesicMap(
        OFFICE_XML,
        OFFICE_META,
        resolution_m=float(args.grid_res_m),
        robot_radius_m=float(args.robot_radius_m),
    )

    score_existing_mode = args.eval_existing is not None or args.suite == "score-existing"
    suite_label = "score-existing" if score_existing_mode else args.suite

    evaluations: list[GoalEvaluation] = []
    if score_existing_mode:
        run_dirs = _discover_existing_dirs(args.artifacts_dir, args.eval_existing or [], args.pattern)
        for rdir in run_dirs:
            evaluations.extend(score_run_dir(rdir, geo))
    else:
        specs = build_suite_specs(args.suite)
        if args.dry_run:
            preview = []
            for spec in specs:
                cur_xy = (spec.start_pose[0], spec.start_pose[1])
                legs = []
                for idx, (inst, preset) in enumerate(zip(spec.instructions, spec.target_presets, strict=True)):
                    if preset == "absent":
                        legs.append({"goal_index": idx, "instruction": inst, "target_preset": preset, "l_star_1_5m": None})
                    else:
                        sol15 = geo.shortest_path_to_preset(cur_xy, preset, instruction=inst, success_radius_m=1.5)
                        sol20 = geo.shortest_path_to_preset(cur_xy, preset, instruction=inst, success_radius_m=2.0)
                        legs.append({
                            "goal_index": idx,
                            "instruction": inst,
                            "target_preset": preset,
                            "start_xy": [round(cur_xy[0], 2), round(cur_xy[1], 2)],
                            "start_navigable": geo.is_navigable(*cur_xy),
                            "l_star_1_5m": sol15.l_star_m,
                            "l_star_2_0m": sol20.l_star_m,
                            "nearest_target_id": sol15.nearest_target_id,
                            "vantage_xy": list(sol15.vantage_xy) if sol15.vantage_xy else None,
                        })
                        if sol15.vantage_xy is not None:
                            cur_xy = sol15.vantage_xy
                eff_per_goal = (
                    args.per_goal_timeout_s
                    if args.per_goal_timeout_s is not None
                    else spec.per_goal_timeout_s
                )
                preview.append({
                    "episode_id": spec.episode_id,
                    "suite": spec.suite,
                    "duration_s": spec.duration_s,
                    "per_goal_timeout_s": eff_per_goal if spec.is_goat else None,
                    "legs": legs,
                })
            print(json.dumps({"dry_run": True, "suite": suite_label, "solid_colliders": geo.solid_collider_count, "episodes": preview}, indent=2, ensure_ascii=False))
            return 0

        run_root = args.out_dir.resolve() / f"{args.suite}_{int(time.time())}"
        run_root.mkdir(parents=True, exist_ok=True)
        for spec in specs:
            ep_dir = run_root / spec.episode_id
            _run_live_episode(
                spec,
                ep_dir,
                depth_noise=args.depth_noise,
                vlm_backend=args.vlm_backend,
                fast_vision=bool(args.fast_vision),
                fast_vision_python=args.fast_vision_python,
                fast_vision_port=int(args.fast_vision_port),
                use_saved_map=bool(args.use_saved_map),
                approach_distance_override=args.approach_distance,
                per_goal_timeout_override=args.per_goal_timeout_s,
            )
            evaluations.extend(
                score_run_dir(
                    ep_dir,
                    geo,
                    episode_id=spec.episode_id,
                    override_target_preset=spec.target_presets[0] if not spec.is_goat else "",
                    expected_instructions=spec.instructions if spec.is_goat else (),
                    expected_target_presets=spec.target_presets if spec.is_goat else (),
                )
            )

    agg = aggregate_evaluations(evaluations)
    report: dict[str, Any] = {
        "benchmark": "office_objectnav_benchmark",
        "suite": suite_label,
        "world": str(OFFICE_XML.relative_to(ROOT)).replace("\\", "/"),
        "solid_collider_count": geo.solid_collider_count,
        "grid_res_m": geo.resolution_m,
        "robot_radius_m": geo.robot_radius_m,
        "depth_noise": args.depth_noise,
        "elapsed_eval_s": round(time.perf_counter() - t0, 3),
        "aggregate": agg,
        "episodes": [ev.to_dict() for ev in evaluations],
    }

    md_text = format_markdown_report(report)
    out_json = args.out_json or (args.out_dir / f"office_objectnav_{suite_label}.json")
    out_md = args.out_md or (args.out_dir / f"office_objectnav_{suite_label}.md")
    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    out_md.write_text(md_text, encoding="utf-8")

    print(md_text)
    print(f"JSON written to: {out_json}")
    print(f"Markdown written to: {out_md}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
