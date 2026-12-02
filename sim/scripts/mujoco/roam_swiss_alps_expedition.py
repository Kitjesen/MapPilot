#!/usr/bin/env python3
"""ROAM Swiss Alps ~2.0 km Mountain, Gravel & Cobble Expedition (Live Closed-Loop + Clean HUD).

Inspired by ROAM (arXiv:2611.25215: Seealpsee + Zermatt Gornergrat field deployments), this
end-to-end simulation builds an organic ~2.02 km sweeping alpine valley-to-ridge trail across
five distinct Swiss Alps environments (`~660 m x 620 m` corridor + `1.7 km x 1.5 km` massif):

  - Zone 1 (s =    0.. 420 m): Seealpsee lakeside pale-gravel trail beside emerald alpine lake
  - Zone 2 (s =  420.. 820 m): Sun-dappled conifer forest road with mossy shrubs & 3D crater
  - Zone 3 (s =  820..1260 m): High pasture coarse cobble/gravel stone field ("石子地") + 3D pit
  - Zone 4 (s = 1260..1660 m): Glacial tarn lake, dark-gray talus scree & dual muddy puddles
  - Zone 5 (s = 1660..2020 m): Zermatt rocky scree ridge with 3D "DANGER" sign facing Matterhorn peak

Runs real MuJoCo ThunderV4 RL locomotion + native DDS `mapd`/`navd` (OctoPlanner3D + SCAN) + live
Kimi VLM + cloud RTX 5090 SAN-ViT-B/16, using verified PolyHaven CC0 2K PBR textures & HDRI.

Usage (inside worktree d:\\inovxio\\brain\\lingtu\\.claude\\worktrees\\feat-terrain-semantics):
  python -u sim/scripts/mujoco/roam_swiss_alps_expedition.py --smoke
  python -u sim/scripts/mujoco/roam_swiss_alps_expedition.py --sanity-hard
  python -u sim/scripts/mujoco/roam_swiss_alps_expedition.py --run-full
  python -u sim/scripts/mujoco/roam_swiss_alps_expedition.py --render-only
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pickle
import shutil
import struct
import subprocess
import sys
import threading
import time
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

for _fn in ("SimHei", "Microsoft YaHei", "Noto Sans CJK SC", "DejaVu Sans"):
    if _fn in matplotlib.font_manager.fontManager.ttflist or any(
        _fn.lower() in f.name.lower() for f in matplotlib.font_manager.fontManager.ttflist
    ):
        plt.rcParams["font.sans-serif"] = [_fn, "DejaVu Sans"]
        break
plt.rcParams["axes.unicode_minus"] = False

WT_ROOT = Path(r"d:\inovxio\brain\lingtu\.claude\worktrees\feat-terrain-semantics")
for _p in (WT_ROOT, WT_ROOT / "src", WT_ROOT / "sim", WT_ROOT / "sim" / "scripts" / "mujoco"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from message.generated.cdr_messages import (  # noqa: E402
    DriverControlState,
    FinalVelocityCommand,
    NavigationCommandRequest,
    NavigationGoalStatus,
    Odometry,
    Path as CdrPath,
    Point,
    Pose,
    PoseWithCovariance,
    Quaternion,
    TFMessage,
    Transform,
    TransformStamped,
    Twist,
    TwistWithCovariance,
    Vector3,
)
from message.generated.enums import (  # noqa: E402
    NavigationCommandKind,
    NavigationControlMode,
    NavigationGoalState,
)
from perception.roam_terrain import (  # noqa: E402
    DEFAULT_ROAM_VLM_MODEL,
    RoamSanClient,
    RoamSanResult,
    RoamTerrainPipeline,
    RoamVlmConfig,
    RoamVlmLabeler,
)
from perception.terrain_semantics import (  # noqa: E402
    TerrainSample,
    TerrainSemanticsPublisher,
)
from sim.compat.engine.core.engine import VelocityCommand  # noqa: E402
from sim.compat.engine.core.robot import RobotConfig  # noqa: E402
from sim.compat.engine.core.sensor import CameraConfig, LidarConfig  # noqa: E402
from sim.compat.engine.core.world import WorldConfig  # noqa: E402
from sim.compat.engine.mujoco.engine import MuJoCoEngine  # noqa: E402
from sim.scripts.mujoco.alpine_2km_expedition import (  # noqa: E402
    AlpineHazard,
    TileSlice,
    _compress_img_bytes,
    _create_alpine_engine,
    _decompress_img_bytes,
    _ensure_blender_scene,
    _hash_noise_xy,
    _quat_to_euler_rpy,
    _rot_contour_xy,
    _save_bundle,
    _slice_local_cloud,
)
from sim.scripts.mujoco.blender_photoreal_bridge import (  # noqa: E402
    DEFAULT_BLENDER_EXE,
    BlenderPhotorealClient,
    extract_robot_body_transforms,
)
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform  # noqa: E402
from sim.scripts.mujoco.roam_live_acceptance import _puddle_lobe  # noqa: E402
from sim.scripts.mujoco.roam_multiscene_acceptance import (  # noqa: E402
    MAPCTL_EXE,
    _signed_contour_clearance,
    _write_binary_pcd,
)
from sim.scripts.mujoco.terrain_semantics_acceptance import (  # noqa: E402
    MAPD_EXE,
    NAVD_EXE,
    ROBOT_RADIUS_M,
    _encode_pointcloud2,
    _header,
    _quat_from_yaw_xyzw,
    _rotate_world_to_body_xy,
    _stop_process,
    _wait_json,
    _yaw_from_quat_xyzw,
)
from sim.scripts.mujoco.wilderness_roam_showcase import (  # noqa: E402
    POLYHAVEN_DIR,
    THUNDER_MESH_DIR,
    _PALETTE,
    _common_blender_pbr_paths,
    _load_font,
    _make_outdoor_root,
    _prepare_shared_assets,
    _sample_cylinder_pcd,
    _smoothstep,
)
from transport.zenoh_client import QosProfile, ZenohSession  # noqa: E402

ARTIFACT_DIR_DEFAULT = Path(r"C:\Users\99563\.gemini\antigravity\brain\76ce399c-8d7b-4b05-b760-ab3000aa965d")
WORK_DIR_DEFAULT = ARTIFACT_DIR_DEFAULT / "scratch" / "roam_alpine_meadow"

# Two scenic alpine lake basins positioned visibly alongside trail corridors (`d_norm >= 1.15`).
LAKE_1_CENTER = (195.0, 38.0)
LAKE_1_RADII = (95.0, 37.0)
LAKE_1_Z = 2.60

LAKE_2_CENTER = (288.0, 438.0)
LAKE_2_RADII = (48.0, 22.0)
LAKE_2_Z = 33.50


# ---------------------------------------------------------------------------
# PolyHaven CC0 2K PBR & HDRI Cache (with Safe Local Fallback)
# ---------------------------------------------------------------------------

def _download_file(url: str, dst: Path, timeout_s: float = 25.0) -> bool:
    if dst.exists() and dst.stat().st_size > 10_000:
        return True
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_suffix(dst.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": "LingTuSim/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp, tmp.open("wb") as fh:
            shutil.copyfileobj(resp, fh)
        if tmp.stat().st_size > 10_000:
            tmp.replace(dst)
            return True
        tmp.unlink(missing_ok=True)
    except Exception as exc:
        print(f"[polyhaven] warning: failed {url}: {exc}", flush=True)
        tmp.unlink(missing_ok=True)
    return False


def _prepare_roam_alps_assets(cache_dir: Path, shared_paths: dict[str, Path]) -> dict[str, Path]:
    """Fetch CC0 PolyHaven 2K sunny alpine HDRI, meadow grass, cliff rock, limestone gravel & cobbles."""
    pbr_dir = cache_dir.parent / "roam_swiss_alps" / "polyhaven_2k"
    pbr_dir.mkdir(parents=True, exist_ok=True)
    hdr = {"User-Agent": "LingTuSim/1.0"}

    spec_map: dict[str, dict[str, tuple[str, str, Path]]] = {
        "kloofendal_48d_partly_cloudy_puresky": {
            "hdri": ("2k", "exr", shared_paths["meadow_exr"]),
        },
        "alps_field": {
            "hdri": ("2k", "exr", shared_paths["meadow_exr"]),
        },
        "grass_medium_01": {
            "Diffuse": ("2k", "jpg", shared_paths["grass_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["grass_nor"]),
            "Rough": ("2k", "jpg", shared_paths["grass_rough"]),
        },
        "aerial_grass_rock": {
            "Diffuse": ("2k", "jpg", shared_paths["grass_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["grass_nor"]),
            "Rough": ("2k", "jpg", shared_paths["grass_rough"]),
        },
        "rock_face": {
            "Diffuse": ("2k", "jpg", shared_paths["mountainside_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["mountainside_nor"]),
            "Rough": ("2k", "jpg", shared_paths["mountainside_arm"]),
        },
        "rocks_ground_02": {
            "Diffuse": ("2k", "jpg", shared_paths["rocky_trail_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["rocky_trail_nor"]),
            "Rough": ("2k", "jpg", shared_paths["rocky_trail_rough"]),
        },
        "gravel_road": {
            "Diffuse": ("2k", "jpg", shared_paths["rocky_trail_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["rocky_trail_nor"]),
            "Rough": ("2k", "jpg", shared_paths["rocky_trail_rough"]),
        },
        "dry_river_pebbles": {
            "Diffuse": ("2k", "jpg", shared_paths["rock_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["rock_nor"]),
            "Rough": ("2k", "jpg", shared_paths["rock_arm"]),
        },
        "rock_boulder_dry": {
            "Diffuse": ("2k", "jpg", shared_paths["mountainside_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["mountainside_nor"]),
            "Rough": ("2k", "jpg", shared_paths["mountainside_arm"]),
        },
        "leafy_grass": {
            "Diffuse": ("2k", "jpg", shared_paths["grass_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["grass_nor"]),
            "Rough": ("2k", "jpg", shared_paths["grass_rough"]),
        },
        "forest_ground_04": {
            "Diffuse": ("2k", "jpg", shared_paths["rocky_trail_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["rocky_trail_nor"]),
            "Rough": ("2k", "jpg", shared_paths["rocky_trail_rough"]),
        },
        "brown_mud_rocks_01": {
            "Diffuse": ("2k", "jpg", shared_paths["rocky_trail_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["rocky_trail_nor"]),
            "Rough": ("2k", "jpg", shared_paths["rocky_trail_rough"]),
        },
    }

    out = dict(shared_paths)
    key_alias = {
        ("kloofendal_48d_partly_cloudy_puresky", "hdri"): "sunny_alps_exr",
        ("alps_field", "hdri"): "alps_field_exr",
        ("grass_medium_01", "Diffuse"): "meadow_grass_diff",
        ("grass_medium_01", "nor_gl"): "meadow_grass_nor",
        ("grass_medium_01", "Rough"): "meadow_grass_rough",
        ("aerial_grass_rock", "Diffuse"): "backdrop_meadow_diff",
        ("aerial_grass_rock", "nor_gl"): "backdrop_meadow_nor",
        ("aerial_grass_rock", "Rough"): "backdrop_meadow_rough",
        ("rock_face", "Diffuse"): "cliff_granite_diff",
        ("rock_face", "nor_gl"): "cliff_granite_nor",
        ("rock_face", "Rough"): "cliff_granite_rough",
        ("rocks_ground_02", "Diffuse"): "limestone_gravel_diff",
        ("rocks_ground_02", "nor_gl"): "limestone_gravel_nor",
        ("rocks_ground_02", "Rough"): "limestone_gravel_rough",
        ("gravel_road", "Diffuse"): "gravel_road_diff",
        ("gravel_road", "nor_gl"): "gravel_road_nor",
        ("gravel_road", "Rough"): "gravel_road_rough",
        ("dry_river_pebbles", "Diffuse"): "pebbles_diff",
        ("dry_river_pebbles", "nor_gl"): "pebbles_nor",
        ("dry_river_pebbles", "Rough"): "pebbles_rough",
        ("rock_boulder_dry", "Diffuse"): "alps_rock_diff",
        ("rock_boulder_dry", "nor_gl"): "alps_rock_nor",
        ("rock_boulder_dry", "Rough"): "alps_rock_rough",
        ("leafy_grass", "Diffuse"): "alps_grass_diff",
        ("leafy_grass", "nor_gl"): "alps_grass_nor",
        ("leafy_grass", "Rough"): "alps_grass_rough",
        ("forest_ground_04", "Diffuse"): "alps_forest_diff",
        ("forest_ground_04", "nor_gl"): "alps_forest_nor",
        ("forest_ground_04", "Rough"): "alps_forest_rough",
        ("brown_mud_rocks_01", "Diffuse"): "alps_mud_diff",
        ("brown_mud_rocks_01", "nor_gl"): "alps_mud_nor",
        ("brown_mud_rocks_01", "Rough"): "alps_mud_rough",
    }

    for aid, entries in spec_map.items():
        all_cached = all(
            (pbr_dir / f"{aid}_{k}_{res}.{ext}").exists()
            and (pbr_dir / f"{aid}_{k}_{res}.{ext}").stat().st_size > 10_000
            for k, (res, ext, _) in entries.items()
        )
        meta: dict[str, Any] = {}
        if not all_cached:
            try:
                req = urllib.request.Request(f"https://api.polyhaven.com/files/{aid}", headers=hdr)
                meta = json.loads(urllib.request.urlopen(req, timeout=15).read().decode())
            except Exception as exc:
                print(f"[polyhaven] api error for {aid}: {exc}", flush=True)
        for k, (res, ext, fallback_p) in entries.items():
            dst = pbr_dir / f"{aid}_{k}_{res}.{ext}"
            ok = dst.exists() and dst.stat().st_size > 10_000
            if not ok:
                url = ((meta.get(k) or {}).get(res) or {}).get(ext, {}).get("url")
                if url:
                    ok = _download_file(url, dst)
            out[key_alias[(aid, k)]] = dst if ok else fallback_p

    print(f"[polyhaven] ready 2K CC0 PBR & HDRI cache at {pbr_dir}", flush=True)
    return out


# ---------------------------------------------------------------------------
# Catmull-Rom 2.02 km Swiss Alps Trail, Terrain Field & Spatial Index
# ---------------------------------------------------------------------------

def _catmull_rom_chain(pts: np.ndarray, samples_per_seg: int = 36) -> np.ndarray:
    """Evaluate C1 centripetal/uniform Catmull-Rom curve through open control chain."""
    n = len(pts)
    ext = np.vstack([2 * pts[0] - pts[1], pts, 2 * pts[-1] - pts[-2]])
    out: list[np.ndarray] = []
    for i in range(n - 1):
        p0, p1, p2, p3 = ext[i], ext[i + 1], ext[i + 2], ext[i + 3]
        ts = np.linspace(0.0, 1.0, samples_per_seg, endpoint=False)[:, None]
        t2 = ts * ts
        t3 = t2 * ts
        seg = 0.5 * (
            (2.0 * p1)
            + (-p0 + p2) * ts
            + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2
            + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3
        )
        out.append(seg)
    out.append(pts[-1:].copy())
    return np.vstack(out)


class RoamAlpsRoute:
    """Organic 2.02 km Swiss Alps valley-to-ridge centerline, elevation & hazard specs."""

    def __init__(self) -> None:
        # 21 sweeping waypoints keeping >45 m clearance between every non-adjacent loop and lakes.
        ctrl = np.array([
            [70.0, 92.0],    # Zone 1: Seealpsee lakeside gravel trail
            [175.0, 82.0],
            [290.0, 88.0],
            [410.0, 128.0],  # Zone 2: Conifer woodland floor
            [520.0, 175.0],
            [580.0, 245.0],
            [485.0, 295.0],
            [365.0, 255.0],  # Zone 3: Open alpine pasture & coarse cobble slope
            [245.0, 232.0],
            [125.0, 258.0],
            [85.0, 325.0],
            [165.0, 378.0],  # Zone 4: Glacial tarn & dark talus scree
            [275.0, 385.0],
            [385.0, 368.0],
            [475.0, 348.0],
            [565.0, 368.0],  # Zone 5: Zermatt scree ridge + DANGER sign
            [625.0, 422.0],
            [575.0, 488.0],
            [512.0, 518.0],
            [556.0, 566.0],
            [625.0, 608.0],
        ], dtype=np.float64)

        dense = _catmull_rom_chain(ctrl, samples_per_seg=48)
        ds_raw = np.hypot(np.diff(dense[:, 0]), np.diff(dense[:, 1]))
        raw_s = np.concatenate([[0.0], np.cumsum(ds_raw)])
        self.s_total = float(raw_s[-1])

        self.ds_step = 0.50
        n_uni = int(math.ceil(self.s_total / self.ds_step)) + 1
        self.s_tab = np.linspace(0.0, self.s_total, n_uni)
        self.xy_tab = np.column_stack([
            np.interp(self.s_tab, raw_s, dense[:, 0]),
            np.interp(self.s_tab, raw_s, dense[:, 1]),
        ])
        dxy = np.gradient(self.xy_tab, axis=0)
        mag = np.maximum(np.hypot(dxy[:, 0], dxy[:, 1]), 1e-9)
        self.t_tab = dxy / mag[:, None]
        self.n_tab = np.column_stack([-self.t_tab[:, 1], self.t_tab[:, 0]])

        # Continuous C1 climb from 3.20 m (Seealpsee shore) -> +36.0 m (Glacial Tarn) -> +57.2 m (Scree ridge).
        s_grid = self.s_tab
        base_g = 0.0255 + 0.0085 * np.sin(s_grid / 135.0) + 0.0040 * np.cos(s_grid / 62.0)
        # Keep lakeside shoreline gentle near start and tarn edge flat (~36.2 m).
        flat_start = _smoothstep(4.0, 16.0, s_grid)
        tarn_dip = 1.0 - 0.65 * np.exp(-((s_grid - 1340.0) ** 2) / (55.0 ** 2))
        flat_end = 1.0 - _smoothstep(self.s_total - 16.0, self.s_total - 4.0, s_grid)
        g_eff = np.maximum(0.003, base_g) * flat_start * tarn_dip * flat_end
        z_raw = 3.20 + np.concatenate([[0.0], np.cumsum(0.5 * (g_eff[:-1] + g_eff[1:]) * np.diff(s_grid))])
        scale_z = 54.0 / max(float(z_raw[-1] - z_raw[0]), 1e-6)
        self.z_tab = 3.20 + (z_raw - 3.20) * scale_z

        # Spatial 12 m cell lookup for O(1) XY -> (s, u) projection.
        self.cell_size = 12.0
        self.cell_buckets: dict[tuple[int, int], np.ndarray] = {}
        pad_cells = 3
        raw_lists: dict[tuple[int, int], list[int]] = {}
        for idx, (px, py) in enumerate(self.xy_tab):
            gx = int(math.floor(px / self.cell_size))
            gy = int(math.floor(py / self.cell_size))
            for ox in range(-pad_cells, pad_cells + 1):
                for oy in range(-pad_cells, pad_cells + 1):
                    raw_lists.setdefault((gx + ox, gy + oy), []).append(idx)
        for k_cell, idxs in raw_lists.items():
            self.cell_buckets[k_cell] = np.asarray(sorted(set(idxs)), dtype=np.int32)

        # Partition spline cleanly into 42 overlapping rectangular `<hfield>` tiles (~49 m each).
        n_tiles = 42
        self.tiles: list[TileSlice] = []
        s_edges = np.linspace(0.0, self.s_total, n_tiles + 1)
        for ti in range(n_tiles):
            s0_r, s1_r = float(s_edges[ti]), float(s_edges[ti + 1])
            s0 = -10.0 if ti == 0 else s0_r
            s1 = (self.s_total + 10.0) if ti == n_tiles - 1 else s1_r
            pa = np.array(self.pose_at_s(s0_r)[:2], dtype=np.float64)
            pb = np.array(self.pose_at_s(s1_r)[:2], dtype=np.float64)
            pm = np.array(self.pose_at_s(0.5 * (s0_r + s1_r))[:2], dtype=np.float64)
            chord = pb - pa
            cyaw = math.atan2(float(chord[1]), float(chord[0]))
            c, s_sin = math.cos(cyaw), math.sin(cyaw)
            p_chord_mid = 0.5 * (pa + pb)
            mid_center = 0.5 * (p_chord_mid + pm)
            sag = float(np.linalg.norm(pm - p_chord_mid))
            # Measure exact local extent across corridor edges so sharp bends never clip a tile.
            max_lx, max_ly = 0.5 * float(np.linalg.norm(chord)), 11.0 + 0.5 * sag
            for ss in np.linspace(s0_r, s1_r, 17):
                px, py, _tx, _ty, nx, ny = self.pose_at_s(float(ss))
                for uu in (-5.0, 0.0, 5.0):
                    dx = (px + uu * nx) - float(mid_center[0])
                    dy = (py + uu * ny) - float(mid_center[1])
                    lx = dx * c + dy * s_sin
                    ly = -dx * s_sin + dy * c
                    max_lx = max(max_lx, abs(lx))
                    max_ly = max(max_ly, abs(ly))
            end_pad = 10.0 if ti in (0, n_tiles - 1) else 0.0
            self.tiles.append(TileSlice(
                index=ti,
                name=f"alps_t{ti:02d}",
                s0=s0,
                s1=s1,
                cx=float(mid_center[0]),
                cy=float(mid_center[1]),
                yaw_rad=cyaw,
                half_x=max_lx + 2.8 + end_pad,
                half_y=max(14.0, max_ly + 3.0),
            ))

        self.hazards = self._build_hazards()

    def _build_hazards(self) -> list[AlpineHazard]:
        # Every hazard leaves >= 2.38 m clean opposite bypass lane inside +/-3.25 m map walls.
        defs: tuple[tuple[Any, ...], ...] = (
            ("H01", "湖畔泥水洼", "puddle", 95.0, -0.45, (2.25, 1.30), (1.90, 1.10), 0.085, ()),
            ("H02", "湖岸滚落巨砾", "rockfall", 255.0, +0.45, (2.25, 1.30), (1.85, 1.08), 0.02, ((-1.0, -0.10, 0.98, 0.5), (+0.1, +0.30, 1.06, 1.9), (+1.0, +0.68, 0.84, 1.1))),
            ("H03", "湖尾湿滑泥塘", "puddle", 365.0, +0.44, (2.30, 1.30), (1.95, 1.10), 0.085, ()),
            ("H04", "林荫积水泥洼", "puddle", 525.0, -0.45, (2.35, 1.32), (1.95, 1.10), 0.09, ()),
            ("H05", "林道冲沟3D深坑", "pit", 685.0, +0.40, (1.38, 1.12), (1.14, 0.92), 0.48, ((-0.6, +0.55, 0.85, 1.1),)),
            ("H06", "石子坡滑坡乱石", "scree", 930.0, -0.44, (2.45, 1.28), (2.00, 1.06), 0.048, ((0.0, -0.50, 0.68, 0.8), (+1.0, -0.22, 0.58, 2.2))),
            ("H07", "砾石坡真3D塌坑", "pit", 1085.0, +0.40, (1.38, 1.12), (1.14, 0.92), 0.48, ((+0.6, +0.55, 0.85, 1.7),)),
            ("H08", "草甸落石阻塞带", "rockfall", 1205.0, -0.45, (2.30, 1.30), (1.85, 1.08), 0.025, ((-1.0, +0.10, 1.00, 0.4), (+0.1, -0.32, 1.08, 1.5), (+1.0, -0.70, 0.84, 2.3))),
            ("H09", "冰湖前泥水坑", "puddle", 1355.0, +0.45, (2.25, 1.30), (1.90, 1.10), 0.085, ()),
            ("H10", "碎石路双辙水潭", "puddle", 1515.0, -0.45, (2.40, 1.32), (2.00, 1.10), 0.09, ()),
            ("H11", "高谷塌方砾石堆", "scree", 1615.0, +0.44, (2.45, 1.28), (2.00, 1.06), 0.048, ((-0.2, +0.52, 0.66, 1.2), (+0.9, +0.25, 0.56, 2.5))),
            ("H12", "警示牌崩石封路带", "rockfall", 1770.0, +0.65, (2.35, 1.12), (1.95, 0.96), 0.025, ((-1.1, -0.30, 1.05, 0.7), (+0.2, +0.20, 1.12, 2.1), (+1.0, +1.00, 0.92, 1.2))),
            ("H13", "山脊雪水泥泞区", "puddle", 1915.0, -0.44, (2.35, 1.30), (1.95, 1.10), 0.085, ((+0.2, -0.58, 0.74, 1.3),)),
        )
        out: list[AlpineHazard] = []
        for zid, title, kind, sc, uoff, hsu, csu, depth, bspecs in defs:
            px, py, tx, ty, nx, ny = self.pose_at_s(sc)
            yaw = math.atan2(ty, tx)
            cx = px + uoff * nx
            cy = py + uoff * ny
            poly = _rot_contour_xy(cx, cy, hsu[0], hsu[1], yaw, organic=(kind in ("puddle", "pit")))
            out.append(AlpineHazard(
                zone_id=zid,
                title_cn=title,
                kind=kind,
                s_center=sc,
                u_offset=uoff,
                center_xy=(cx, cy),
                yaw_rad=yaw,
                half_su=hsu,
                core_su=csu,
                depth_m=depth,
                poly_xy=poly,
                boulder_specs=bspecs,
            ))
        return out

    def pose_at_s(self, s: float) -> tuple[float, float, float, float, float, float]:
        sc = float(np.clip(s, 0.0, self.s_total))
        x = float(np.interp(sc, self.s_tab, self.xy_tab[:, 0]))
        y = float(np.interp(sc, self.s_tab, self.xy_tab[:, 1]))
        tx = float(np.interp(sc, self.s_tab, self.t_tab[:, 0]))
        ty = float(np.interp(sc, self.s_tab, self.t_tab[:, 1]))
        m = max(math.hypot(tx, ty), 1e-9)
        tx /= m
        ty /= m
        return x, y, tx, ty, -ty, tx

    def z_road_at_s(self, s: np.ndarray | float) -> np.ndarray | float:
        res = np.interp(np.asarray(s, dtype=np.float64), self.s_tab, self.z_tab)
        return float(res) if np.isscalar(s) else res

    def project_xy_to_su(
        self,
        x: np.ndarray | float,
        y: np.ndarray | float,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        orig_shape = np.asarray(x).shape if not np.isscalar(x) else (1,)
        xs = np.asarray(x, dtype=np.float64).ravel()
        ys = np.asarray(y, dtype=np.float64).ravel()
        n = len(xs)
        best_idx = np.zeros(n, dtype=np.int32)
        best_d2 = np.full(n, 1e18, dtype=np.float64)

        gx_arr = np.floor(xs / self.cell_size).astype(np.int32)
        gy_arr = np.floor(ys / self.cell_size).astype(np.int32)
        groups: dict[tuple[int, int], list[int]] = {}
        for k_pt in range(n):
            groups.setdefault((int(gx_arr[k_pt]), int(gy_arr[k_pt])), []).append(k_pt)

        for key_cell, pt_ids in groups.items():
            cand = self.cell_buckets.get(key_cell)
            p_idx = np.asarray(pt_ids, dtype=np.int32)
            px = xs[p_idx][:, None]
            py = ys[p_idx][:, None]
            if cand is None or len(cand) == 0:
                d2 = (px - self.xy_tab[None, :, 0]) ** 2 + (py - self.xy_tab[None, :, 1]) ** 2
                loc = np.argmin(d2, axis=1)
                best_idx[p_idx] = loc
                best_d2[p_idx] = d2[np.arange(len(p_idx)), loc]
            else:
                cx = self.xy_tab[cand, 0][None, :]
                cy = self.xy_tab[cand, 1][None, :]
                d2 = (px - cx) ** 2 + (py - cy) ** 2
                loc = np.argmin(d2, axis=1)
                best_idx[p_idx] = cand[loc]
                best_d2[p_idx] = d2[np.arange(len(p_idx)), loc]

        i0 = np.clip(best_idx, 0, len(self.s_tab) - 2)
        p0 = self.xy_tab[i0]
        p1 = self.xy_tab[i0 + 1]
        seg = p1 - p0
        seg_l2 = np.maximum(np.sum(seg * seg, axis=1), 1e-12)
        t_frac = np.clip(((xs - p0[:, 0]) * seg[:, 0] + (ys - p0[:, 1]) * seg[:, 1]) / seg_l2, 0.0, 1.0)
        sx = p0[:, 0] + t_frac * seg[:, 0]
        sy = p0[:, 1] + t_frac * seg[:, 1]
        s_out = self.s_tab[i0] + t_frac * (self.s_tab[i0 + 1] - self.s_tab[i0])

        tx = np.interp(s_out, self.s_tab, self.t_tab[:, 0])
        ty = np.interp(s_out, self.s_tab, self.t_tab[:, 1])
        tm = np.maximum(np.hypot(tx, ty), 1e-9)
        tx /= tm
        ty /= tm
        nx = -ty
        ny = tx
        dx = xs - sx
        dy = ys - sy
        u_out = dx * nx + dy * ny
        d_out = np.hypot(dx, dy)
        if len(orig_shape) > 1:
            return (
                s_out.reshape(orig_shape),
                u_out.reshape(orig_shape),
                d_out.reshape(orig_shape),
                tx.reshape(orig_shape),
                ty.reshape(orig_shape),
            )
        return s_out, u_out, d_out, tx, ty

    def eval_terrain(
        self,
        x: np.ndarray | float,
        y: np.ndarray | float,
        *,
        include_bridge_deck: bool = True,
    ) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        del include_bridge_deck  # kept for duck-typed compatibility with bridge runners
        orig_shape = np.asarray(x).shape if not np.isscalar(x) else ()
        xs = np.asarray(x, dtype=np.float64).ravel()
        ys = np.asarray(y, dtype=np.float64).ravel()

        s, u, _, tx, ty = self.project_xy_to_su(xs, ys)
        zr = np.asarray(self.z_road_at_s(s), dtype=np.float64)
        noise = np.asarray(_hash_noise_xy(xs, ys), dtype=np.float64)

        nx, ny = -ty, tx
        # Valley slopes upward toward the northern ridge (+Y) and east/Matterhorn (+X), curving gently down to lakes.
        up_proj = nx * 0.25 + ny * 0.72
        up_sign = np.tanh(u * up_proj / 0.04)

        abs_u = np.abs(u)
        # Organic narrow pale limestone hiking path (`|u| ~ 1.35..1.85 m`) inside +/-3.65 m flat physical bed.
        in_path = 1.0 - _smoothstep(1.35, 1.85, abs_u - 0.22 * noise)
        in_flat = 1.0 - _smoothstep(3.30, 3.70, abs_u)

        # Subtle natural Swiss track crown + dual wheel ruts (`|u| ~ 0.68 m`).
        rut = -0.012 * np.exp(-((abs_u - 0.68) ** 2) / 0.12) * in_path
        micro = (0.011 * in_path + 0.020 * (in_flat - in_path)) * noise

        # Open rolling alpine meadow slopes strictly outside `|u| > 3.65 m` flat roadbed (`+0.40 m` safety buffer).
        d_bank = np.maximum(0.0, abs_u - 3.65)
        slope_gain = 0.08 + 0.14 * _smoothstep(1250.0, 1750.0, s)
        swell = 0.35 * np.sin(0.045 * xs + 0.030 * ys) * _smoothstep(4.5, 11.0, abs_u)
        uphill_h = (slope_gain * (d_bank ** 1.04) + 0.26 * np.maximum(noise, 0.0) * _smoothstep(0.6, 5.0, d_bank)) * np.maximum(0.0, up_sign)
        down_h = (0.14 * (d_bank ** 1.04) - 0.16 * noise * _smoothstep(0.6, 5.0, d_bank)) * np.maximum(0.0, -up_sign)
        bank_z = uphill_h - down_h + swell

        Z = zr + rut + micro + bank_z

        # Carve lakeside slopes & submerged lake beds cleanly outside corridor (`|u| > 3.85 m`).
        d_l1 = np.hypot((xs - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (ys - LAKE_1_CENTER[1]) / LAKE_1_RADII[1])
        w_l1 = (1.0 - _smoothstep(0.86, 1.18, d_l1)) * _smoothstep(3.85, 6.8, abs_u)
        Z = Z * (1.0 - w_l1) + np.minimum(Z, LAKE_1_Z - 3.0 + 0.30 * noise) * w_l1

        d_l2 = np.hypot((xs - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (ys - LAKE_2_CENTER[1]) / LAKE_2_RADII[1])
        w_l2 = (1.0 - _smoothstep(0.86, 1.18, d_l2)) * _smoothstep(3.85, 6.8, abs_u)
        Z = Z * (1.0 - w_l2) + np.minimum(Z, LAKE_2_Z - 2.8 + 0.30 * noise) * w_l2

        # Carve all 13 hazards `H01`..`H13` cleanly.
        wet_halo = np.zeros_like(Z)
        pit_core = np.zeros_like(Z)
        scree_mask = np.zeros_like(Z)
        for hz in self.hazards:
            ds = s - hz.s_center
            du = u - hz.u_offset
            gate = (np.abs(ds) < 4.5) & (np.abs(du) < 3.8)
            if not np.any(gate):
                continue
            ds_g, du_g = ds[gate], du[gate]
            hs, hu = hz.half_su
            nx_h, ny_h = ds_g / hs, du_g / hu
            if hz.kind in ("puddle", "pit"):
                d_norm = np.hypot(nx_h / 1.04, ny_h / 1.00) / _puddle_lobe(np.arctan2(-ny_h, nx_h))
                if hz.kind == "puddle":
                    dip = 1.0 - _smoothstep(0.65, 1.02, d_norm)
                    Z[gate] -= hz.depth_m * dip
                    halo = 1.0 - _smoothstep(0.95, 1.20, d_norm)
                    wet_halo[gate] = np.maximum(wet_halo[gate], halo)
                else:
                    pm = 1.0 - _smoothstep(0.55, 1.02, d_norm)
                    rim = np.exp(-((d_norm - 1.04) ** 2) / 0.014) * 0.045
                    Z[gate] = Z[gate] - hz.depth_m * pm + rim
                    pit_core[gate] = np.maximum(pit_core[gate], 1.0 - _smoothstep(0.88, 1.08, d_norm))
                    wet_halo[gate] = np.maximum(wet_halo[gate], 0.72 * (1.0 - _smoothstep(0.94, 1.18, d_norm)))
            elif hz.kind == "scree":
                d_norm = np.hypot(nx_h, ny_h)
                env = 1.0 - _smoothstep(0.45, 1.02, d_norm)
                rip = 0.036 * np.sin(ds_g * 5.8) * np.cos(du_g * 4.8) - 0.032 * (1.0 - _smoothstep(0.0, 0.7, d_norm))
                Z[gate] += env * rip
                scree_mask[gate] = np.maximum(scree_mask[gate], env)
            elif hz.kind == "rockfall":
                d_norm = np.hypot(nx_h, ny_h)
                env = 1.0 - _smoothstep(0.55, 1.05, d_norm)
                scree_mask[gate] = np.maximum(scree_mask[gate], 0.72 * env)

        # Biome splat channels across 5 ROAM environments:
        #   splat_r = pale Swiss gravel hiking path (`|u| <= 2.15 m`)
        #   splat_g = rocky cliff / scree / talus banks (`Zone 4/5` walls & scree patches)
        #   splat_b = wet dark puddle rim
        #   splat_a = coarse cobble/pebbles focused on Zone 3 alpine cobble pass (`935..1280 m`) & Zone 5 verge
        #   det_r   = deep pit mud interior
        #   det_g   = subtle alpine summit verge trace frost (`s > 1750`, strictly `|u| >= 3.25 m`)
        #   det_b   = rut contrast darkening
        #   det_a   = conifer forest leaf/needle loam (`Zone 2: 380..860 m` verges & outer trail)
        z_forest = _smoothstep(380.0, 445.0, s) * (1.0 - _smoothstep(795.0, 860.0, s))
        z_cobble = _smoothstep(935.0, 995.0, s) * (1.0 - _smoothstep(1220.0, 1280.0, s))
        z_talus = _smoothstep(1230.0, 1340.0, s)
        z_zermatt = _smoothstep(1640.0, 1720.0, s)

        shore_gravel = np.maximum(w_l1, w_l2)
        splat_r = np.clip(in_path * (1.0 - 0.32 * z_zermatt), 0.0, 1.0)
        bank_rock = _smoothstep(4.80, 9.50, abs_u) * (0.04 + 0.52 * z_talus) * np.maximum(0.15, up_sign)
        splat_g = np.clip(np.maximum(np.maximum(scree_mask, bank_rock), 0.62 * z_zermatt * (1.0 - 0.75 * in_path)) + 0.40 * shore_gravel, 0.0, 1.0)
        splat_b = np.clip(wet_halo, 0.0, 1.0)
        # Coarse cobble belt restricted cleanly to Zone 3 cobble pass & local scree so Zone 1/3b/4 stay lush green meadows.
        cobble_shoulder = z_cobble * _smoothstep(1.25, 2.05, abs_u) * (1.0 - _smoothstep(4.2, 6.8, abs_u))
        cobble_track = z_cobble * 0.35 * in_path + 0.55 * scree_mask
        splat_a = np.clip(np.maximum(np.maximum(cobble_shoulder, cobble_track), 0.25 * z_zermatt * (1.0 - in_path)), 0.0, 1.0)

        det_r = np.clip(pit_core, 0.0, 1.0)
        det_g = np.clip(_smoothstep(1750.0, 1960.0, s) * _smoothstep(3.25, 4.30, abs_u), 0.0, 0.55)
        det_b = np.clip(1.0 - 0.28 * np.exp(-((abs_u - 0.78) ** 2) / 0.10) * in_path - 0.30 * pit_core, 0.45, 1.0)
        det_a = np.clip(z_forest * (_smoothstep(1.65, 2.75, abs_u) + 0.25 * (1.0 - in_path)), 0.0, 0.92)

        masks = {
            "s": s,
            "u": u,
            "splat_r": splat_r,
            "splat_g": splat_g,
            "splat_b": splat_b,
            "splat_a": splat_a,
            "det_r": det_r,
            "det_g": det_g,
            "det_b": det_b,
            "det_a": det_a,
        }
        if orig_shape == ():
            return Z.reshape(()), {k: v.reshape(()) for k, v in masks.items()}
        return Z.reshape(orig_shape), {k: v.reshape(orig_shape) for k, v in masks.items()}

    def z_at(self, x: float, y: float) -> float:
        z, _ = self.eval_terrain(x, y)
        return float(z)

    def ground_at(self, x: float, y: float) -> float:
        return self.z_at(x, y)


class RoamAlpsField:
    """Adapter exposing `.z_at`, `.hazards`, `.start_xy`, `.goal_xy` for MuJoCo + navd."""

    def __init__(self, route: RoamAlpsRoute, scene_dir: Path, paths: dict[str, Path]) -> None:
        self.scene_id = "roam_swiss_alps_2km"
        self.title_cn = "ROAM 阿尔卑斯山地与石子地 2.0 km 穿越"
        self.domain_id = 261
        self.route = route
        self.scene_dir = scene_dir
        self.paths = paths
        self.start_s = 8.0
        self.goal_s = route.s_total - 8.0
        sx, sy, _, _, _, _ = route.pose_at_s(self.start_s)
        gx, gy, _, _, _, _ = route.pose_at_s(self.goal_s)
        self.start_xy = (sx, sy)
        self.goal_xy = (gx, gy)
        self.zones = route.hazards
        self.trail_ref_xy = route.xy_tab
        self.nav_xlim = (0.0, 720.0)
        self.nav_ylim = (0.0, 680.0)
        self.max_speed_mps = 1.48
        self.timeout_s = 2500.0
        self.vlm_refresh_s = 22.0
        self.z_bounds = (-6.0, 80.0)

        self.xml_path: Path | None = None
        self.collider_points = np.zeros((0, 3), dtype=np.float32)
        self.blender_spec: dict[str, Any] = {}
        self.minimap_base_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.minimap_bounds = (20.0, 675.0, 0.0, 645.0)
        self.map_albedo_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.map_bounds = (20.0, 675.0, 0.0, 645.0)

    def z_at(self, x: float, y: float) -> float:
        return self.route.z_at(x, y)

    def ground_at(self, x: float, y: float) -> float:
        return self.route.ground_at(x, y)


def _eval_alps_backdrop_z(route: RoamAlpsRoute, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Evaluate open Swiss Alpine grassland valley, nestled twin lakes & distant jagged Matterhorn spires."""
    slope_y = 0.040 * np.maximum(0.0, ys - 120.0) + 0.016 * np.maximum(0.0, xs - 160.0)
    west_rim = 0.28 * np.maximum(0.0, -35.0 - xs) ** 0.88
    south_wall = 0.24 * np.maximum(0.0, -75.0 - ys) ** 0.88
    north_ridge = 0.58 * np.maximum(0.0, ys - 750.0) ** 0.90
    east_ridge = 0.52 * np.maximum(0.0, xs - 770.0) ** 0.90

    def _pyramidal_peak(cx_p: float, cy_p: float, rx_p: float, ry_p: float, h_p: float, ang_off: float) -> np.ndarray:
        dx_p = (xs - cx_p) / rx_p
        dy_p = (ys - cy_p) / ry_p
        r_p = np.hypot(dx_p, dy_p)
        ang_p = np.arctan2(dy_p, dx_p)
        arete = 0.30 * (np.abs(np.cos(2.0 * (ang_p - ang_off))) ** 1.3)
        return h_p * (np.maximum(0.0, 1.0 - r_p) ** 1.25) * (1.0 + arete)

    # 4 distant alpine spires proportioned so sky + white clouds occupy >50% of every shot.
    north_matterhorn = _pyramidal_peak(110.0, 1130.0, 340.0, 300.0, 275.0, 0.25)
    east_matterhorn = _pyramidal_peak(1110.0, 170.0, 340.0, 300.0, 285.0, 0.40)
    glaciated_ene = _pyramidal_peak(1160.0, 560.0, 320.0, 280.0, 265.0, 0.15)
    summit_ne = _pyramidal_peak(930.0, 1060.0, 350.0, 310.0, 295.0, 0.35)

    # Crisp 3-octave ridged multifractal granite crests instead of smooth round domes.
    r1 = (1.0 - np.abs(np.sin(0.0062 * xs + 0.0048 * ys + 0.3))) ** 2.2
    r2 = (1.0 - np.abs(np.sin(0.0145 * xs - 0.0112 * ys + 1.2))) ** 2.2
    r3 = (1.0 - np.abs(np.sin(0.0310 * xs + 0.0250 * ys - 0.7))) ** 2.0
    ridge_amp = 4.5 + 88.0 * _smoothstep(65.0, 220.0, slope_y + north_ridge + east_ridge + north_matterhorn * 0.4 + east_matterhorn * 0.4)
    ridge_detail = (0.52 * r1 + 0.31 * r2 + 0.17 * r3) * ridge_amp

    z = slope_y + west_rim + south_wall + north_ridge + east_ridge + north_matterhorn + east_matterhorn + glaciated_ene + summit_ne + ridge_detail

    # Smoothly stitch beneath the 2.02 km road corridor inside valley bounds BEFORE carving lakes.
    d_road_all = np.full_like(xs, 999.0)
    box_m = (xs >= 15.0) & (xs <= 685.0) & (ys >= -10.0) & (ys <= 655.0)
    if np.any(box_m):
        bx_s, by_s = xs[box_m], ys[box_m]
        _, _, d_road, _, _ = route.project_xy_to_su(bx_s, by_s)
        d_road_all[box_m] = d_road
        z_cor_ref, _ = route.eval_terrain(bx_s, by_s)
        z_stitch = z_cor_ref - 0.32 - 3.20 * (1.0 - _smoothstep(8.2, 10.8, d_road))
        w_cor = 1.0 - _smoothstep(10.8, 26.0, d_road)
        z[box_m] = z[box_m] * (1.0 - w_cor) + z_stitch * w_cor

    # Raise natural shoreline bowl rim & carve submerged lake basins cleanly (zero floating edges).
    off_road = _smoothstep(4.2, 7.5, d_road_all)
    for center, radii, z_surf in (
        (LAKE_1_CENTER, LAKE_1_RADII, LAKE_1_Z),
        (LAKE_2_CENTER, LAKE_2_RADII, LAKE_2_Z),
    ):
        d_l = np.hypot((xs - center[0]) / radii[0], (ys - center[1]) / radii[1])
        w_rim = _smoothstep(0.92, 1.03, d_l) * (1.0 - _smoothstep(1.22, 1.65, d_l)) * off_road
        z = z * (1.0 - w_rim) + np.maximum(z, z_surf + 1.85) * w_rim
        w_in = (1.0 - _smoothstep(0.72, 0.98, d_l)) * off_road
        z = z * (1.0 - w_in) + np.minimum(z, z_surf - 3.20) * w_in
    return z


def _write_lake_sheet_obj(out_obj: Path, cx: float, cy: float, rx: float, ry: float, z_surf: float) -> None:
    """Write a polar elliptical lake sheet mesh so zero rectangular corners poke out of shorelines."""
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    n_rings = 14
    n_seg = 48
    rx_e, ry_e = rx * 1.03, ry * 1.03
    lines = ["# Alpine glacial lake water elliptical disc\n"]
    # Vertex 1: lake center; vertices 2..: concentric elliptical rings.
    lines.append(f"v {cx:.3f} {cy:.3f} {z_surf:.3f}\n")
    for ir in range(1, n_rings + 1):
        rr = ir / n_rings
        for iseg in range(n_seg):
            ang = 2.0 * math.pi * iseg / n_seg
            lines.append(f"v {cx + rx_e * rr * math.cos(ang):.3f} {cy + ry_e * rr * math.sin(ang):.3f} {z_surf:.3f}\n")
    lines.append("vt 0.5000 0.5000\n")
    for ir in range(1, n_rings + 1):
        rr = ir / n_rings
        for iseg in range(n_seg):
            ang = 2.0 * math.pi * iseg / n_seg
            lines.append(f"vt {0.5 + 0.5 * rr * math.cos(ang):.4f} {0.5 + 0.5 * rr * math.sin(ang):.4f}\n")
    lines.append("vn 0.0 0.0 1.0\n")
    for iseg in range(n_seg):
        v1 = 2 + iseg
        v2 = 2 + ((iseg + 1) % n_seg)
        lines.append(f"f 1/1/1 {v1}/{v1}/1 {v2}/{v2}/1\n")
    for ir in range(1, n_rings):
        r0 = 2 + (ir - 1) * n_seg
        r1 = 2 + ir * n_seg
        for iseg in range(n_seg):
            nxt = (iseg + 1) % n_seg
            a, b, c, d = r0 + iseg, r1 + iseg, r1 + nxt, r0 + nxt
            lines.append(f"f {a}/{a}/1 {b}/{b}/1 {c}/{c}/1 {d}/{d}/1\n")
    out_obj.write_text("".join(lines), encoding="utf-8")


def _append_box_mesh(verts: list[tuple[float, float, float]], uvs: list[tuple[float, float]], faces: list[tuple[int, int, int, int]], corners: list[tuple[float, float, float]]) -> None:
    """Append an 8-corner hexahedron to OBJ lists (`corners`: bottom 4 CCW, top 4 CCW)."""
    b = len(verts) + 1
    verts.extend(corners)
    uv_b = len(uvs) + 1
    uvs.extend([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)])
    quads = [
        (b, b + 1, b + 2, b + 3), (b + 4, b + 7, b + 6, b + 5),
        (b, b + 4, b + 5, b + 1), (b + 1, b + 5, b + 6, b + 2),
        (b + 2, b + 6, b + 7, b + 3), (b + 3, b + 7, b + 4, b),
    ]
    for q in quads:
        faces.append(q)
    del uv_b


def _write_pasture_fence_obj(
    out_obj: Path,
    route: RoamAlpsRoute,
    s_start: float,
    s_end: float,
    u_offset: float,
    step_m: float = 3.2,
) -> None:
    """Build rustic Swiss split-rail timber pasture fence strictly outside the navigable roadbed."""
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    s_pts = np.arange(s_start, s_end + 1e-6, step_m)
    verts: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    faces: list[tuple[int, int, int, int]] = []
    p_centers: list[tuple[float, float, float, float, float]] = []
    for ss in s_pts:
        px, py, tx, ty, nx, ny = route.pose_at_s(float(ss))
        fx, fy = px + u_offset * nx, py + u_offset * ny
        fz = route.ground_at(fx, fy)
        p_centers.append((fx, fy, fz, tx, ty))
        # Upright post (`0.12 m` square, `-0.10 .. +1.12 m`)
        hr = 0.06
        pts_b = [(fx - hr * tx - hr * nx, fy - hr * ty - hr * ny, fz - 0.12),
                 (fx + hr * tx - hr * nx, fy + hr * ty - hr * ny, fz - 0.12),
                 (fx + hr * tx + hr * nx, fy + hr * ty + hr * ny, fz - 0.12),
                 (fx - hr * tx + hr * nx, fy - hr * ty + hr * ny, fz - 0.12)]
        pts_t = [(p[0], p[1], fz + 1.12) for p in pts_b]
        _append_box_mesh(verts, uvs, faces, pts_b + pts_t)

    for i in range(len(p_centers) - 1):
        x0, y0, z0, tx0, ty0 = p_centers[i]
        x1, y1, z1, tx1, ty1 = p_centers[i + 1]
        dx, dy = x1 - x0, y1 - y0
        L = max(math.hypot(dx, dy), 1e-6)
        nx_r, ny_r = -dy / L, dx / L
        hr = 0.032
        for hz_r in (0.52, 0.94):
            _append_box_mesh(
                verts, uvs, faces,
                [
                    (x0 - hr * nx_r, y0 - hr * ny_r, z0 + hz_r - hr),
                    (x1 - hr * nx_r, y1 - hr * ny_r, z1 + hz_r - hr),
                    (x1 + hr * nx_r, y1 + hr * ny_r, z1 + hz_r - hr),
                    (x0 + hr * nx_r, y0 + hr * ny_r, z0 + hz_r - hr),
                    (x0 - hr * nx_r, y0 - hr * ny_r, z0 + hz_r + hr),
                    (x1 - hr * nx_r, y1 - hr * ny_r, z1 + hz_r + hr),
                    (x1 + hr * nx_r, y1 + hr * ny_r, z1 + hz_r + hr),
                    (x0 + hr * nx_r, y0 + hr * ny_r, z0 + hz_r + hr),
                ],
            )
    lines = ["# Swiss alpine pasture timber fence\n"]
    lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in uvs)
    lines.append("vn 0.0 0.0 1.0\n")
    for idx_q, (a, b, c, d) in enumerate(faces):
        u0 = (idx_q // 6) * 4 + 1
        lines.append(f"f {a}/{u0}/1 {b}/{u0+1}/1 {c}/{u0+2}/1 {d}/{u0+3}/1\n")
    out_obj.write_text("".join(lines), encoding="utf-8")


def _write_swiss_chalet_objs(scene_dir: Path, cx: float, cy: float, z_base: float, yaw_rad: float) -> tuple[Path, Path]:
    """Build scenic Swiss Alpine timber chalet & dark slate pitched roof overlooking meadow valley."""
    scene_dir.mkdir(parents=True, exist_ok=True)
    wall_obj = scene_dir / "alpine_chalet_walls.obj"
    roof_obj = scene_dir / "alpine_chalet_roof.obj"
    ca, sa = math.cos(yaw_rad), math.sin(yaw_rad)

    def _w(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        return (cx + lx * ca - ly * sa, cy + lx * sa + ly * ca, z_base + lz)

    hx, hy, h_eave, h_ridge = 3.4, 2.6, 3.1, 5.0
    w_verts = [
        _w(-hx, -hy, -0.8), _w(+hx, -hy, -0.8), _w(+hx, +hy, -0.8), _w(-hx, +hy, -0.8),
        _w(-hx, -hy, h_eave), _w(+hx, -hy, h_eave), _w(+hx, +hy, h_eave), _w(-hx, +hy, h_eave),
        _w(-hx, 0.0, h_ridge), _w(+hx, 0.0, h_ridge),
    ]
    w_lines = ["# Swiss chalet timber body\n"]
    w_lines.extend(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n" for v in w_verts)
    w_lines.extend(["vt 0 0\n", "vt 1 0\n", "vt 1 1\n", "vt 0 1\n", "vn 0 0 1\n"])
    for a, b, c, d in ((1, 2, 6, 5), (3, 4, 8, 7), (1, 4, 8, 5), (2, 3, 7, 6)):
        w_lines.append(f"f {a}/1/1 {b}/2/1 {c}/3/1 {d}/4/1\n")
    w_lines.append("f 5/1/1 8/2/1 9/3/1\nf 6/1/1 7/2/1 10/3/1\n")
    wall_obj.write_text("".join(w_lines), encoding="utf-8")

    rx, ry = 4.0, 3.3
    r_verts = [
        _w(-rx, -ry, h_eave - 0.35), _w(+rx, -ry, h_eave - 0.35),
        _w(+rx, 0.0, h_ridge + 0.12), _w(-rx, 0.0, h_ridge + 0.12),
        _w(-rx, +ry, h_eave - 0.35), _w(+rx, +ry, h_eave - 0.35),
        _w(-rx, -ry, h_eave - 0.15), _w(+rx, -ry, h_eave - 0.15),
        _w(+rx, 0.0, h_ridge + 0.32), _w(-rx, 0.0, h_ridge + 0.32),
        _w(-rx, +ry, h_eave - 0.15), _w(+rx, +ry, h_eave - 0.15),
    ]
    r_lines = ["# Swiss chalet slate gable roof\n"]
    r_lines.extend(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n" for v in r_verts)
    r_lines.extend(["vt 0 0\n", "vt 1 0\n", "vt 1 1\n", "vt 0 1\n", "vn 0 0 1\n"])
    for a, b, c, d in (
        (7, 8, 9, 10), (10, 9, 12, 11), (1, 2, 3, 4), (4, 3, 6, 5),
        (1, 2, 8, 7), (5, 6, 12, 11), (1, 4, 10, 7), (4, 5, 11, 10), (2, 3, 9, 8), (3, 6, 12, 9),
    ):
        r_lines.append(f"f {a}/1/1 {b}/2/1 {c}/3/1 {d}/4/1\n")
    roof_obj.write_text("".join(r_lines), encoding="utf-8")
    return wall_obj, roof_obj


def _write_danger_sign_assets(
    scene_dir: Path,
    sx: float,
    sy: float,
    sz: float,
    tx: float,
    ty: float,
) -> tuple[Path, Path, Path]:
    """Build crisp 3D Swiss 'DANGER / ROCKFALL' mountain trail warning sign (ROAM Fig. 2O)."""
    tex_p = scene_dir / "danger_sign_tex.png"
    img = Image.new("RGB", (512, 384), (242, 240, 236))
    dr = ImageDraw.Draw(img)
    dr.rectangle((10, 10, 502, 374), outline=(195, 28, 28), width=16)
    # Red warning triangle on top half.
    tri = [(256, 36), (176, 178), (336, 178)]
    dr.polygon(tri, outline=(210, 25, 25), fill=(252, 248, 244))
    dr.line(tri + [tri[0]], fill=(210, 25, 25), width=16)
    dr.rectangle((248, 86, 264, 134), fill=(24, 24, 24))
    dr.ellipse((247, 144, 265, 162), fill=(24, 24, 24))
    font_big = _load_font(56, bold=True)
    font_sub = _load_font(30, bold=True)
    dr.text((256, 235), "DANGER", fill=(195, 22, 22), font=font_big, anchor="mm")
    dr.text((256, 305), "ROCKFALL AHEAD", fill=(28, 28, 28), font=font_sub, anchor="mm")
    img.save(tex_p)

    # Panel faces BACKWARD toward approaching robot (`-tx, -ty`) with upright readable UVs.
    hw, hh = 0.58, 0.42
    zc = sz + 1.02
    nx, ny = -ty, tx
    p_ll = (sx + hw * nx, sy + hw * ny, zc - hh)
    p_lr = (sx - hw * nx, sy - hw * ny, zc - hh)
    p_ur = (sx - hw * nx, sy - hw * ny, zc + hh)
    p_ul = (sx + hw * nx, sy + hw * ny, zc + hh)

    panel_obj = scene_dir / "danger_sign_panel.obj"
    # Back slightly offset behind the panel along `+tx, +ty` so posts sit strictly behind.
    bx, by = 0.04 * tx, 0.04 * ty
    verts = [
        p_ll, p_lr, p_ur, p_ul,
        (p_ll[0] + bx, p_ll[1] + by, p_ll[2]),
        (p_lr[0] + bx, p_lr[1] + by, p_lr[2]),
        (p_ur[0] + bx, p_ur[1] + by, p_ur[2]),
        (p_ul[0] + bx, p_ul[1] + by, p_ul[2]),
    ]
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    plines = ["# Swiss mountain danger sign board\n"]
    plines.extend(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n" for v in verts)
    plines.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in uvs)
    plines.append(f"vn {-tx:.4f} {-ty:.4f} 0.0\n")
    plines.append(f"vn {tx:.4f} {ty:.4f} 0.0\n")
    plines.append("f 1/1/1 2/2/1 3/3/1 4/4/1\n")
    plines.append("f 6/1/2 5/2/2 8/3/2 7/4/2\n")
    plines.append("f 1/1/1 5/1/2 6/2/2 2/2/1\n")
    plines.append("f 4/4/1 3/3/1 7/3/2 8/4/2\n")
    plines.append("f 1/1/1 4/4/1 8/4/2 5/1/2\n")
    plines.append("f 2/2/1 6/2/2 7/3/2 3/3/1\n")
    panel_obj.write_text("".join(plines), encoding="utf-8")

    # Twin timber posts placed cleanly BEHIND the panel (`+0.075 * tx`).
    post_obj = scene_dir / "danger_sign_posts.obj"
    pverts, pfaces = [], []
    for side in (-0.30, +0.30):
        px, py = sx + side * nx + 0.075 * tx, sy + side * ny + 0.075 * ty
        r = 0.032
        z0, z1 = sz - 0.12, zc + 0.10
        b0 = len(pverts) + 1
        for zz in (z0, z1):
            for dxp, dyp in ((-r, -r), (r, -r), (r, r), (-r, r)):
                pverts.append((px + dxp, py + dyp, zz))
        pfaces.extend([
            (b0, b0 + 1, b0 + 5, b0 + 4),
            (b0 + 1, b0 + 2, b0 + 6, b0 + 5),
            (b0 + 2, b0 + 3, b0 + 7, b0 + 6),
            (b0 + 3, b0, b0 + 4, b0 + 7),
        ])
    p_txt = ["# Sign wooden posts\n"]
    p_txt.extend(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n" for v in pverts)
    p_txt.append("vn 0.0 0.0 1.0\n")
    p_txt.extend(f"f {a}//1 {b}//1 {c}//1 {d}//1\n" for a, b, c, d in pfaces)
    post_obj.write_text("".join(p_txt), encoding="utf-8")
    return panel_obj, post_obj, tex_p


def _write_rotated_puddle_water_obj(out_obj: Path, route: RoamAlpsRoute, hz: AlpineHazard) -> None:
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    cx, cy = hz.center_xy
    hs, hu = hz.half_su
    ct, st = math.cos(hz.yaw_rad), math.sin(hz.yaw_rad)
    rim_zs = []
    for ds_r, du_r in ((-1.12 * hs, 0.0), (1.12 * hs, 0.0), (0.0, -1.12 * hu), (0.0, 1.12 * hu)):
        rim_zs.append(route.ground_at(cx + ct * ds_r - st * du_r, cy + st * ds_r + ct * du_r))
    is_pit = hz.kind == "pit"
    z_c = 0.25 * sum(rim_zs) - (0.16 if is_pit else 0.014)
    s_fill = 0.78 if is_pit else 0.98
    u_fill = 0.76 if is_pit else 0.97
    slope_s = (rim_zs[1] - rim_zs[0]) / (2.24 * hs)
    slope_u = (rim_zs[3] - rim_zs[2]) / (2.24 * hu)

    n_rad, n_ang = 9, 44
    angs = np.linspace(0.0, 2.0 * math.pi, n_ang, endpoint=False)
    verts, uvs, norms, faces = [], [], [], []
    for ir in range(n_rad + 1):
        rr = ir / n_rad
        for a in angs:
            lobe = float(_puddle_lobe(-float(a)))
            ls = rr * lobe * s_fill * hs * math.cos(float(a))
            lu = rr * lobe * u_fill * hu * math.sin(float(a))
            wx = cx + ct * ls - st * lu
            wy = cy + st * ls + ct * lu
            wz = z_c + 0.90 * (slope_s * ls + slope_u * lu) - 0.014 * (rr ** 3)
            verts.append((wx, wy, wz))
            uvs.append((0.5 + 0.5 * ls / hs, 0.5 + 0.5 * lu / hu))
            norms.append((0.0, 0.0, 1.0))
    for ir in range(n_rad):
        for ia in range(n_ang):
            ib = (ia + 1) % n_ang
            a = ir * n_ang + ia + 1
            b = (ir + 1) * n_ang + ia + 1
            c = (ir + 1) * n_ang + ib + 1
            d = ir * n_ang + ib + 1
            faces.append((a, b, c))
            faces.append((a, c, d))
    lines = ["# Rotated alpine puddle sheet\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _build_topdown_alps_raster(
    route: RoamAlpsRoute,
    width: int = 1024,
    height: int = 980,
) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    """Precompute sunlit 0.65 m/px top-down Swiss Alps map showing lakes, cobble meadows & trail."""
    x0, x1, y0, y1 = 20.0, 675.0, 0.0, 645.0
    xs = np.linspace(x0, x1, width)
    ys = np.linspace(y0, y1, height)
    XX, YY = np.meshgrid(xs, ys)
    Z, m = route.eval_terrain(XX, YY)
    dy_s, dx_s = (y1 - y0) / (height - 1), (x1 - x0) / (width - 1)
    gy, gx = np.gradient(Z, dy_s, dx_s)
    nx, ny, nz = -gx, -gy, np.ones_like(gx)
    inv_n = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
    ndotl = np.clip((nx * (-0.42) + ny * (-0.38) + nz * 0.82) * inv_n, 0.0, 1.0)

    meadow = np.array([72.0, 114.0, 56.0])[None, None, :]
    forest = np.array([42.0, 74.0, 38.0])[None, None, :]
    cobble = np.array([138.0, 134.0, 126.0])[None, None, :]
    rock_c = np.array([112.0, 108.0, 102.0])[None, None, :]
    road_c = np.array([178.0, 162.0, 138.0])[None, None, :]
    lake_c = np.array([28.0, 108.0, 122.0])[None, None, :]

    rgb = meadow * (1.0 - m["det_a"][:, :, None]) + forest * m["det_a"][:, :, None]
    rgb = rgb * (1.0 - m["splat_a"][:, :, None]) + cobble * m["splat_a"][:, :, None]
    rgb = rgb * (1.0 - m["splat_g"][:, :, None]) + rock_c * m["splat_g"][:, :, None]
    rgb = rgb * (1.0 - m["splat_r"][:, :, None]) + road_c * m["splat_r"][:, :, None]

    # Mark Seealpsee & Glacial Tarn lakes crisply.
    w1 = 1.0 - _smoothstep(0.84, 1.00, np.hypot((XX - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (YY - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]))
    w2 = 1.0 - _smoothstep(0.84, 1.00, np.hypot((XX - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (YY - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]))
    lake_w = np.clip(np.maximum(w1, w2), 0.0, 1.0)
    rgb = rgb * (1.0 - 0.88 * lake_w[:, :, None]) + lake_c * (0.88 * lake_w[:, :, None])

    shaded = np.clip(np.rint(rgb * (0.58 + 0.50 * ndotl)[:, :, None]), 0, 255).astype(np.uint8)
    return shaded[::-1, :, :].copy(), (x0, x1, y0, y1)


def _build_minimap_from_raster(
    raster_rgb: np.ndarray,
    bounds: tuple[float, float, float, float],
    field: RoamAlpsField,
    baseline_xy: np.ndarray | None,
    width: int = 308,
    height: int = 192,
) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    base_rgb = np.asarray(Image.fromarray(raster_rgb).resize((width, height), Image.Resampling.BILINEAR), dtype=np.uint8)
    bgr = cv2.cvtColor(base_rgb, cv2.COLOR_RGB2BGR)
    x0, x1, y0, y1 = bounds

    def _w2px(xy: np.ndarray) -> np.ndarray:
        px = np.rint((xy[:, 0] - x0) / (x1 - x0) * (width - 1)).astype(np.int32)
        py = np.rint((y1 - xy[:, 1]) / (y1 - y0) * (height - 1)).astype(np.int32)
        return np.column_stack([px, py])

    cv2.polylines(bgr, [_w2px(field.trail_ref_xy)], False, (235, 235, 235), 1, cv2.LINE_AA)
    for hz in field.zones:
        col = (40, 80, 240) if hz.kind in ("pit", "puddle") else (30, 175, 245)
        cv2.circle(bgr, tuple(_w2px(np.asarray([hz.center_xy]))[0]), 3, col, -1, cv2.LINE_AA)
    if baseline_xy is not None and len(baseline_xy) >= 2:
        pts_b = _w2px(baseline_xy[::max(1, len(baseline_xy) // 180)])
        for i in range(0, len(pts_b) - 1, 2):
            cv2.line(bgr, tuple(pts_b[i]), tuple(pts_b[i + 1]), (85, 110, 255), 1, cv2.LINE_AA)
    spx = tuple(_w2px(np.asarray([field.start_xy]))[0])
    gpx = tuple(_w2px(np.asarray([field.goal_xy]))[0])
    cv2.circle(bgr, spx, 4, (50, 220, 80), -1, cv2.LINE_AA)
    cv2.circle(bgr, gpx, 5, (40, 40, 245), -1, cv2.LINE_AA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), bounds


def _build_blender_alps_assets(
    scene_dir: Path,
    route: RoamAlpsRoute,
    paths: dict[str, Path],
) -> tuple[Path, Path, dict[str, list[Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    # 1) Corridor `.npz` (`0.20 m` dense around craters/puddles, `0.34 m` hazards, `1.15 m` straights) with 8-channel attrs.
    s_pts: list[float] = []
    s_cur = -4.0
    while s_cur <= route.s_total + 4.0:
        s_pts.append(s_cur)
        near_crater = any(hz.kind in ("puddle", "pit") and abs(s_cur - hz.s_center) <= 4.5 for hz in route.hazards)
        near_feat = any(abs(s_cur - hz.s_center) <= 7.0 for hz in route.hazards)
        s_cur += 0.20 if near_crater else (0.34 if near_feat else 1.15)
    s_arr = np.asarray(s_pts, dtype=np.float64)
    u_arr = np.array([
        -12.5, -10.0, -8.0, -6.2, -4.6, -3.65, -3.25, -2.75, -2.25, -1.85, -1.45, -1.10,
        -0.78, -0.48, -0.24, 0.0, 0.24, 0.48, 0.78, 1.10, 1.45, 1.85, 2.25, 2.75,
        3.25, 3.65, 4.6, 6.2, 8.0, 10.0, 12.5,
    ], dtype=np.float64)

    nr, nc = len(s_arr), len(u_arr)
    px = np.interp(s_arr, route.s_tab, route.xy_tab[:, 0])
    py = np.interp(s_arr, route.s_tab, route.xy_tab[:, 1])
    nx = np.interp(s_arr, route.s_tab, route.n_tab[:, 0])
    ny = np.interp(s_arr, route.s_tab, route.n_tab[:, 1])
    nm = np.maximum(np.hypot(nx, ny), 1e-6)
    nx /= nm
    ny /= nm

    WX = px[:, None] + nx[:, None] * u_arr[None, :]
    WY = py[:, None] + ny[:, None] * u_arr[None, :]
    Z_cor, m_cor = route.eval_terrain(WX.ravel(), WY.ravel())
    Z_cor = Z_cor.reshape(nr, nc)

    verts = np.column_stack([WX.ravel(), WY.ravel(), Z_cor.ravel()]).astype(np.float32)
    idx_grid = np.arange(nr * nc, dtype=np.int32).reshape(nr, nc)
    faces = np.column_stack([
        idx_grid[:-1, :-1].ravel(), idx_grid[:-1, 1:].ravel(), idx_grid[1:, 1:].ravel(), idx_grid[1:, :-1].ravel(),
    ]).astype(np.int32)

    splat_rgba = np.column_stack([m_cor["splat_r"], m_cor["splat_g"], m_cor["splat_b"], m_cor["splat_a"]]).astype(np.float32)
    detail_rgba = np.column_stack([m_cor["det_r"], m_cor["det_g"], m_cor["det_b"], m_cor["det_a"]]).astype(np.float32)
    corridor_npz = scene_dir / "roam_alps_corridor.npz"
    np.savez(corridor_npz, verts=verts, faces=faces, splat_rgba=splat_rgba, detail_rgba=detail_rgba)

    # 2) Macro 360-degree Swiss Alps grassland valley & towering snow peaks (`-600..1360 x -480..1250`).
    bx_w = 20.0 - 620.0 * (np.linspace(1.0, 0.0, 54, endpoint=False) ** 2.0)
    bx_m = np.linspace(20.0, 675.0, 92)
    bx_e = 675.0 + 685.0 * (np.linspace(0.0, 1.0, 54)[1:] ** 1.9)
    bxs = np.concatenate([bx_w, bx_m, bx_e])

    by_s = -10.0 - 470.0 * (np.linspace(1.0, 0.0, 54, endpoint=False) ** 2.0)
    by_m = np.linspace(-10.0, 650.0, 90)
    by_n = 650.0 + 600.0 * (np.linspace(0.0, 1.0, 54)[1:] ** 1.9)
    bys = np.concatenate([by_s, by_m, by_n])

    BXX, BYY = np.meshgrid(bxs, bys)
    BZZ = _eval_alps_backdrop_z(route, BXX, BYY)
    b_verts = np.column_stack([BXX.ravel(), BYY.ravel(), BZZ.ravel()]).astype(np.float32)
    b_idx = np.arange(BXX.size, dtype=np.int32).reshape(BXX.shape)
    b_faces = np.column_stack([
        b_idx[:-1, :-1].ravel(), b_idx[:-1, 1:].ravel(), b_idx[1:, 1:].ravel(), b_idx[1:, :-1].ravel(),
    ]).astype(np.int32)
    backdrop_npz = scene_dir / "roam_alps_backdrop.npz"
    np.savez(backdrop_npz, verts=b_verts, faces=b_faces)

    # 3) Twin emerald lakes, rustic wooden pasture fences, distant Swiss chalet & Zone 5 "DANGER" sign.
    l1_obj = scene_dir / "lake_seealpsee.obj"
    l2_obj = scene_dir / "lake_tarn.obj"
    _write_lake_sheet_obj(l1_obj, LAKE_1_CENTER[0], LAKE_1_CENTER[1], LAKE_1_RADII[0], LAKE_1_RADII[1], LAKE_1_Z)
    _write_lake_sheet_obj(l2_obj, LAKE_2_CENTER[0], LAKE_2_CENTER[1], LAKE_2_RADII[0], LAKE_2_RADII[1], LAKE_2_Z)

    fence_1_obj = scene_dir / "pasture_fence_zone1.obj"
    fence_3_obj = scene_dir / "pasture_fence_zone3.obj"
    _write_pasture_fence_obj(fence_1_obj, route, 55.0, 210.0, +5.8, step_m=3.2)
    _write_pasture_fence_obj(fence_3_obj, route, 860.0, 1040.0, -6.0, step_m=3.2)

    chalet_z = float(_eval_alps_backdrop_z(route, np.array([255.0]), np.array([165.0]))[0])
    chalet_wall_obj, chalet_roof_obj = _write_swiss_chalet_objs(scene_dir, 255.0, 165.0, chalet_z, -0.35)

    sx_d, sy_d, tx_d, ty_d, nx_d, ny_d = route.pose_at_s(1765.0)
    sign_x, sign_y = sx_d + 1.85 * nx_d, sy_d + 1.85 * ny_d
    sign_z = route.ground_at(sign_x, sign_y)
    panel_obj, post_obj, sign_tex = _write_danger_sign_assets(scene_dir, sign_x, sign_y, sign_z, tx_d, ty_d)

    extra_meshes: list[dict[str, Any]] = [
        {"obj": str(l1_obj.resolve()), "mat": "alpine_lake", "shadow": False},
        {"obj": str(l2_obj.resolve()), "mat": "alpine_lake", "shadow": False},
        {"obj": str(fence_1_obj.resolve()), "mat": "timber", "shadow": True},
        {"obj": str(fence_3_obj.resolve()), "mat": "timber", "shadow": True},
        {"obj": str(chalet_wall_obj.resolve()), "mat": "chalet_wood", "shadow": True},
        {"obj": str(chalet_roof_obj.resolve()), "mat": "chalet_roof", "shadow": True},
        {"obj": str(panel_obj.resolve()), "mat": "textured_sign", "tex": str(sign_tex.resolve()), "shadow": True},
        {"obj": str(post_obj.resolve()), "mat": "bark", "shadow": True},
    ]

    # 4) Feathered Norway spruces, sunlit Zone 2 woodland, 52k fine 3D grass tufts, 14k wildflowers, 9k cobbles.
    rng = np.random.default_rng(2611)
    trees: list[dict[str, Any]] = []
    for _ in range(2200):
        st_t = float(rng.uniform(0.0, route.s_total + 25.0))
        if 400.0 <= st_t <= 820.0:
            keep_p = 0.94  # Zone 2 sunlit alpine woodland + shrubs
        elif st_t < 400.0:
            keep_p = 0.42  # Keep Zone 1 lakeside panoramic meadow & Seealpsee open
        elif 820.0 <= st_t <= 1650.0:
            keep_p = 0.16  # Sweeping open alpine pastures & Matterhorn sightlines in Zone 3/4
        else:
            keep_p = 0.12
        if rng.random() > keep_p:
            continue
        side = -1.0 if rng.random() < 0.5 else 1.0
        if st_t < 330.0 and side < 0.0 and rng.random() < 0.78:
            continue
        dist_u = float(rng.uniform(6.0, 23.0))
        # Leave clear sky reflection directly behind H09 (s=1355m) so SAN sees crisp water puddle reflection.
        if 1345.0 <= st_t <= 1380.0 and dist_u <= 7.5:
            continue
        px_t, py_t, _, _, nx_t, ny_t = route.pose_at_s(st_t)
        tx_w, ty_w = px_t + side * dist_u * nx_t, py_t + side * dist_u * ny_t
        if np.hypot((tx_w - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (ty_w - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) < 1.15:
            continue
        if np.hypot((tx_w - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (ty_w - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) < 1.15:
            continue
        _, _, d_near, _, _ = route.project_xy_to_su(tx_w, ty_w)
        if float(d_near[0]) < 5.8:
            continue
        z_t = route.ground_at(tx_w, ty_w)
        if dist_u > 9.5 or rng.random() < 0.78:
            if 400.0 <= st_t <= 820.0 and rng.random() < 0.38:
                kind = "tree_airy"
                sc = float(rng.uniform(0.90, 1.45))
                z_t -= 0.55  # Bury urban trunk support stakes below alpine forest floor.
            else:
                kind = "tree_spruce"
                sc = float(rng.uniform(1.05, 1.95))
        else:
            kind = "shrub"
            sc = float(rng.uniform(0.85, 1.45))
        trees.append({"kind": kind, "pos": [tx_w, ty_w, z_t], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": sc})

    # Valley/hillside spruce clusters flanking Seealpsee north shore & Zone 2 woodland (~260 trees).
    for _ in range(260):
        tx_w = float(rng.uniform(50.0, 620.0))
        ty_w = float(rng.uniform(15.0, 420.0))
        if np.hypot((tx_w - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (ty_w - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) < 1.18:
            continue
        if np.hypot((tx_w - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (ty_w - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) < 1.18:
            continue
        _, _, d_near, _, _ = route.project_xy_to_su(tx_w, ty_w)
        if float(d_near[0]) < 15.0:
            continue
        trees.append({"kind": "tree_spruce", "pos": [tx_w, ty_w, float(_eval_alps_backdrop_z(route, np.array([tx_w]), np.array([ty_w]))[0])], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": float(rng.uniform(1.25, 2.15))})

    # 52,000 lush fine 9-blade 3D meadow grass tufts densely bordering all grassy pasture corridors (`u = ±1.48..±6.4 m`).
    s_mg: list[float] = []
    u_mg: list[float] = []
    sc_mg: list[float] = []
    for _ in range(52000):
        st_g = float(rng.uniform(0.0, 1710.0))
        if 430.0 <= st_g <= 790.0 and rng.random() < 0.45:
            st_g = float(rng.uniform(1270.0, 1620.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        ug = side * (float(rng.uniform(1.48, 3.80)) if rng.random() < 0.72 else float(rng.uniform(3.80, 6.40)))
        if 950.0 <= st_g <= 1230.0 and abs(ug) < 3.4:
            continue
        if any(abs(st_g - hz.s_center) < 3.6 and abs(ug - hz.u_offset) < 2.2 for hz in route.hazards):
            continue
        s_mg.append(st_g)
        u_mg.append(ug)
        sc_mg.append(float(rng.uniform(0.72, 1.32)))
    s_mga = np.asarray(s_mg, dtype=np.float64)
    u_mga = np.asarray(u_mg, dtype=np.float64)
    g_px = np.interp(s_mga, route.s_tab, route.xy_tab[:, 0]) + u_mga * np.interp(s_mga, route.s_tab, route.n_tab[:, 0])
    g_py = np.interp(s_mga, route.s_tab, route.xy_tab[:, 1]) + u_mga * np.interp(s_mga, route.s_tab, route.n_tab[:, 1])
    g_pz, _ = route.eval_terrain(g_px, g_py)
    in_lk1 = np.hypot((g_px - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (g_py - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) < 1.04
    in_lk2 = np.hypot((g_px - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (g_py - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) < 1.04
    keep_mg = (~in_lk1) & (~in_lk2)
    yaw_mga = rng.uniform(0.0, 2.0 * math.pi, size=len(s_mga))
    meadow_grass_xyz = np.column_stack([g_px[keep_mg], g_py[keep_mg], g_pz[keep_mg], np.asarray(sc_mg)[keep_mg], yaw_mga[keep_mg]]).tolist()

    # 14,000 delicate alpine wildflowers nestled in Zone 1, early Zone 3 & Zone 4 meadow grass tufts.
    s_wf: list[float] = []
    u_wf: list[float] = []
    for _ in range(14000):
        r_wf = rng.random()
        if r_wf < 0.42:
            st_w = float(rng.uniform(0.0, 410.0))
        elif r_wf < 0.62:
            st_w = float(rng.uniform(800.0, 945.0))
        else:
            st_w = float(rng.uniform(1270.0, 1620.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        uw = side * float(rng.uniform(1.62, 5.20))
        if any(abs(st_w - hz.s_center) < 3.6 and abs(uw - hz.u_offset) < 2.2 for hz in route.hazards):
            continue
        s_wf.append(st_w)
        u_wf.append(uw)
    s_wfa = np.asarray(s_wf, dtype=np.float64)
    u_wfa = np.asarray(u_wf, dtype=np.float64)
    w_px = np.interp(s_wfa, route.s_tab, route.xy_tab[:, 0]) + u_wfa * np.interp(s_wfa, route.s_tab, route.n_tab[:, 0])
    w_py = np.interp(s_wfa, route.s_tab, route.xy_tab[:, 1]) + u_wfa * np.interp(s_wfa, route.s_tab, route.n_tab[:, 1])
    w_pz, _ = route.eval_terrain(w_px, w_py)
    keep_wf = (
        (np.hypot((w_px - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (w_py - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) >= 1.05)
        & (np.hypot((w_px - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (w_py - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) >= 1.05)
    )
    wf_cids = rng.integers(0, 3, size=len(s_wfa))
    wf_scs = rng.uniform(0.70, 1.18, size=len(s_wfa))
    wildflower_xyz = np.column_stack([w_px[keep_wf], w_py[keep_wf], w_pz[keep_wf], wf_cids[keep_wf], wf_scs[keep_wf]]).tolist()

    scree_xyz: list[list[float]] = []
    for _ in range(900):
        st_r = float(rng.uniform(800.0, route.s_total + 15.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        ur = side * float(rng.uniform(2.90, 6.40))
        px_r, py_r, _, _, nx_r, ny_r = route.pose_at_s(st_r)
        rx, ry = px_r + ur * nx_r, py_r + ur * ny_r
        scree_xyz.append([rx, ry, route.ground_at(rx, ry)])

    # 9,000 crisp angular limestone & granite cobbles ("石子地") focused in Zone 3 cobble pass & Zone 5 ridge scree!
    cobble_xyz: list[list[float]] = []
    for _ in range(9000):
        r_pick = rng.random()
        if r_pick < 0.58:
            st_c = float(rng.uniform(930.0, 1260.0))  # Zone 3 alpine cobble pass ("石子地")
        elif r_pick < 0.88:
            st_c = float(rng.uniform(1650.0, route.s_total + 8.0))  # Zermatt ridge scree stones
        else:
            st_c = float(rng.uniform(0.0, 1650.0))  # Subtle trail-edge gravel stones
        side = -1.0 if rng.random() < 0.5 else 1.0
        if rng.random() < 0.80:
            uc = side * float(rng.uniform(1.42, 4.90))
            sc_c = float(rng.uniform(0.075, 0.23))
        else:
            uc = side * float(rng.uniform(0.95, 1.42))
            sc_c = float(rng.uniform(0.042, 0.080))
        if any(abs(st_c - hz.s_center) < 3.6 and abs(uc - hz.u_offset) < 1.8 for hz in route.hazards):
            continue
        px_c, py_c, _, _, nx_c, ny_c = route.pose_at_s(st_c)
        cx_p, cy_p = px_c + uc * nx_c, py_c + uc * ny_c
        cobble_xyz.append([cx_p, cy_p, route.ground_at(cx_p, cy_p), sc_c])

    return (
        corridor_npz,
        backdrop_npz,
        {
            "meadow_grass_xyz": meadow_grass_xyz,
            "wildflower_xyz": wildflower_xyz,
            "scree_xyz": scree_xyz,
            "cobble_xyz": cobble_xyz,
        },
        trees,
        extra_meshes,
    )


def build_roam_alps_field(scene_dir: Path, paths: dict[str, Path]) -> RoamAlpsField:
    scene_dir.mkdir(parents=True, exist_ok=True)
    hf_dir = scene_dir / "hfields"
    hf_dir.mkdir(parents=True, exist_ok=True)

    route = RoamAlpsRoute()
    field = RoamAlpsField(route, scene_dir, paths)

    root, asset, wb = _make_outdoor_root(
        scene_dir,
        sky_rgb1="0.28 0.54 0.88",
        sky_rgb2="0.88 0.94 1.00",
        haze_rgba="0.68 0.78 0.89 1",
        sun_pos="260 -120 340",
        sun_dir="-0.44 0.28 -0.80",
        skybox_png=paths["skybox_meadow"],
        fogstart="140",
        fogend="1600",
    )
    for el in root.findall("size"):
        el.set("memory", "512M")
    for el in root.findall("statistic"):
        el.set("center", "340 320 30")
        el.set("extent", "450")

    ET.SubElement(asset, "texture", {"name": "tex_hf_alps", "type": "2d", "file": str(paths["rocky_trail"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_hf_alps", "texture": "tex_hf_alps", "texrepeat": "8 3", "shininess": "0.08", "specular": "0.06"})
    ET.SubElement(asset, "mesh", {"name": "mesh_boulder_med", "file": str(paths["boulder_med_obj"].resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_boulder_med", "type": "2d", "file": str(paths["rock_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_boulder_med", "texture": "tex_boulder_med", "shininess": "0.10", "specular": "0.08"})
    ET.SubElement(asset, "mesh", {"name": "mesh_scree_slab", "file": str(paths["scree_slab_obj"].resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_water_mtn", "type": "2d", "file": str(paths["water_mountain_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_water_mtn", "texture": "tex_water_mtn", "shininess": "0.95", "specular": "0.85", "reflectance": "0.48"})

    # 1) Compile 42 tangent-aligned overlapping `<hfield>` tiles with 0.000 m seam error.
    for tile in route.tiles:
        dx_m = 0.13
        ncol = max(65, int(math.ceil((2.0 * tile.half_x) / dx_m)) + 1)
        nrow = max(65, int(math.ceil((2.0 * tile.half_y) / dx_m)) + 1)
        lx = np.linspace(-tile.half_x, tile.half_x, ncol)
        ly = np.linspace(-tile.half_y, tile.half_y, nrow)
        LX, LY = np.meshgrid(lx, ly)
        ct, st = math.cos(tile.yaw_rad), math.sin(tile.yaw_rad)
        WX = tile.cx + ct * LX - st * LY
        WY = tile.cy + st * LX + ct * LY

        Z_eval, masks = route.eval_terrain(WX, WY)
        s_tile = masks["s"]
        d_out = np.maximum(0.0, np.maximum(tile.s0 - s_tile, s_tile - tile.s1))
        Z_tile = np.where(d_out > 0.0, Z_eval - 0.015 - 0.085 * _smoothstep(0.0, 0.90, d_out), Z_eval)

        z_min, z_max = float(Z_tile.min()), float(Z_tile.max())
        elev = max(z_max - z_min, 0.25)
        Z_norm = ((Z_tile - z_min) / elev).astype("<f4")
        bin_p = hf_dir / f"hf_{tile.name}.bin"
        bin_p.write_bytes(struct.pack("<ii", nrow, ncol) + Z_norm.tobytes())

        hf_name = f"hf_{tile.name}"
        ET.SubElement(asset, "hfield", {
            "name": hf_name, "file": str(bin_p.resolve()),
            "content_type": "image/vnd.mujoco.hfield",
            "size": f"{tile.half_x:.4f} {tile.half_y:.4f} {elev:.6f} 1.5",
        })
        ET.SubElement(wb, "geom", {
            "name": f"geom_{hf_name}", "type": "hfield", "hfield": hf_name,
            "pos": f"{tile.cx:.4f} {tile.cy:.4f} {z_min:.6f}",
            "euler": f"0 0 {tile.yaw_rad:.6f}",
            "material": "mat_hf_alps", "group": "1", "contype": "1", "conaffinity": "1",
            "condim": "3", "friction": "1.0 0.02 0.001",
        })

    # 2) Physical rockfall boulders + same-source PCD cylinders + H12 "DANGER" sign box collider.
    collider_pts: list[np.ndarray] = []
    bl_props: list[dict[str, Any]] = []
    for hz in route.hazards:
        if not hz.boulder_specs:
            continue
        _, _, tx, ty, nx, ny = route.pose_at_s(hz.s_center)
        for bi, (ds_b, du_b, sc_b, yaw_b) in enumerate(hz.boulder_specs):
            bx = hz.center_xy[0] + ds_b * tx + du_b * nx
            by = hz.center_xy[1] + ds_b * ty + du_b * ny
            bz = route.ground_at(bx, by) - 0.05
            ET.SubElement(wb, "geom", {
                "name": f"boulder_{hz.zone_id}_{bi}", "type": "mesh",
                "mesh": "mesh_boulder_med", "material": "mat_boulder_med",
                "pos": f"{bx:.3f} {by:.3f} {bz:.3f}", "euler": f"0 0 {yaw_b:.3f}",
                "group": "1", "contype": "1", "conaffinity": "1",
            })
            bl_props.append({
                "key": "boulder_med",
                "obj": str(paths["boulder_med_obj"].resolve()),
                "tex": str(paths["rock_tex"].resolve()),
                "pos": [bx, by, bz],
                "euler": [0.0, 0.0, yaw_b],
                "scale": [sc_b, sc_b, sc_b * 0.92],
            })
            collider_pts.append(_sample_cylinder_pcd(bx, by, bz, 0.58 * sc_b, 0.92 * sc_b, step=0.14))

    # Add physical + map.pcd collider points for the H12 "DANGER" sign board/posts (`s = 1765.0, u = +1.85`).
    sx_d, sy_d, tx_d, ty_d, nx_d, ny_d = route.pose_at_s(1765.0)
    sign_x, sign_y = sx_d + 1.85 * nx_d, sy_d + 1.85 * ny_d
    sign_z = route.ground_at(sign_x, sign_y)
    collider_pts.append(_sample_cylinder_pcd(sign_x, sign_y, sign_z, 0.44, 1.35, step=0.14))
    ET.SubElement(wb, "geom", {
        "name": "danger_sign_geom", "type": "box", "size": "0.08 0.58 0.72",
        "pos": f"{sign_x:.3f} {sign_y:.3f} {sign_z + 0.72:.3f}",
        "euler": f"0 0 {math.atan2(ty_d, tx_d):.4f}",
        "rgba": "0.85 0.12 0.12 1", "group": "1", "contype": "1", "conaffinity": "1",
    })

    # 3) Water sheets for puddle zones & deep pit rainwater pools.
    water_objs: list[str] = []
    for hz in route.hazards:
        if hz.kind not in ("puddle", "pit"):
            continue
        wobj = scene_dir / f"water_{hz.zone_id}.obj"
        _write_rotated_puddle_water_obj(wobj, route, hz)
        water_objs.append(str(wobj.resolve()))
        ET.SubElement(asset, "mesh", {"name": f"mesh_water_{hz.zone_id}", "file": str(wobj.resolve())})
        ET.SubElement(wb, "geom", {
            "name": f"water_{hz.zone_id}", "type": "mesh", "mesh": f"mesh_water_{hz.zone_id}",
            "material": "mat_water_mtn", "group": "2", "contype": "0", "conaffinity": "0",
        })

    field.collider_points = np.vstack(collider_pts) if collider_pts else np.zeros((0, 3), dtype=np.float32)
    out_xml = scene_dir / "scene_roam_swiss_alps.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field.xml_path = out_xml

    corridor_npz, backdrop_npz, scatter_dict, tree_list, extra_meshes = _build_blender_alps_assets(scene_dir, route, paths)
    pbr_base = _common_blender_pbr_paths(paths)
    pbr_base["hdri_exr_path"] = str(paths["sunny_alps_exr"].resolve())
    field.blender_spec = {
        **pbr_base,
        "scene_id": field.scene_id,
        "terrain_mode": "alpine_multi",
        "corridor_npz": str(corridor_npz.resolve()),
        "backdrop_npz": str(backdrop_npz.resolve()),
        "hdri_rot_deg": 165.0,
        "hdri_strength": 1.05,
        "sky_sat": 1.38,
        "sun_dir": [-0.46, 0.34, -0.80],
        "sun_energy": 3.85,
        "sun_angle_deg": 0.75,
        "exposure": 0.04,
        "agx_look": "AgX - Punchy",
        "leaf_val": 2.05,
        "ribbon_scale": 0.65,
        "ribbon_emission": 0.72,
        "clip_end": 5500.0,
        "normal_strength": 0.85,
        "micro_pebble_bump": True,
        "layers": {
            "base": {
                "diff": str(paths["backdrop_meadow_diff"].resolve()),
                "nor": str(paths["backdrop_meadow_nor"].resolve()),
                "rough": str(paths["backdrop_meadow_rough"].resolve()),
                "tile_m": 3.6,
                "sat": 1.38,
                "val": 1.18,
                "tint": [0.56, 1.00, 0.34],
            },
            "path": {
                "diff": str(paths["gravel_road_diff"].resolve()),
                "nor": str(paths["gravel_road_nor"].resolve()),
                "rough": str(paths["gravel_road_rough"].resolve()),
                "tile_m": 2.2,
                "sat": 0.56,
                "val": 1.16,
                "tint": [0.96, 0.93, 0.86],
            },
            "rock": {
                "diff": str(paths["cliff_granite_diff"].resolve()),
                "nor": str(paths["cliff_granite_nor"].resolve()),
                "rough": str(paths["cliff_granite_rough"].resolve()),
                "tile_m": 5.0,
                "sat": 0.75,
                "val": 0.72,
                "tint": [0.80, 0.82, 0.86],
            },
            "cobble": {
                "diff": str(paths["limestone_gravel_diff"].resolve()),
                "nor": str(paths["limestone_gravel_nor"].resolve()),
                "rough": str(paths["limestone_gravel_rough"].resolve()),
                "tile_m": 1.85,
                "sat": 0.68,
                "val": 0.94,
                "tint": [0.90, 0.89, 0.86],
            },
            "forest": {
                "diff": str(paths["alps_forest_diff"].resolve()),
                "nor": str(paths["alps_forest_nor"].resolve()),
                "rough": str(paths["alps_forest_rough"].resolve()),
                "tile_m": 3.6,
                "sat": 1.05,
                "val": 0.82,
                "tint": [0.84, 0.80, 0.72],
            },
            "treeline_z": 112.0,
            "snow_z": 168.0,
            "snow_slope_min": 0.54,
            "snow_slope_max": 0.78,
        },
        "backdrop_layers": {
            "mist_start": 540.0,
            "mist_max": 0.28,
            "forest": {
                "diff": str(paths["backdrop_meadow_diff"].resolve()),
                "nor": str(paths["backdrop_meadow_nor"].resolve()),
                "rough": str(paths["backdrop_meadow_rough"].resolve()),
                "tile_m": 14.0,
                "sat": 1.42,
                "val": 1.15,
                "tint": [0.54, 1.00, 0.32],
            },
            "cliff": {
                "diff": str(paths["cliff_granite_diff"].resolve()),
                "nor": str(paths["cliff_granite_nor"].resolve()),
                "rough": str(paths["cliff_granite_rough"].resolve()),
                "tile_m": 24.0,
                "sat": 0.68,
                "val": 0.48,
                "tint": [0.70, 0.74, 0.80],
            },
        },
        "water_meshes": water_objs,
        "water_cfg": {"base_color": [0.018, 0.032, 0.048], "roughness": 0.012, "transmission": 0.08, "ior": 1.36, "specular": 0.92, "bump": 0.010},
        "extra_meshes": extra_meshes,
        "trees": tree_list,
        "props": bl_props,
        "scree_slab_obj": str(paths["scree_slab_obj"].resolve()),
        "boxes": [],
        "benches": [],
        "scatter": scatter_dict,
    }

    raster_rgb, r_bounds = _build_topdown_alps_raster(route)
    field.map_albedo_rgb = raster_rgb
    field.map_bounds = r_bounds
    field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(raster_rgb, r_bounds, field, None)
    return field


# ---------------------------------------------------------------------------
# Same-Source Native 3D Map + Live ROAM Perception & Closed-Loop Navigation
# ---------------------------------------------------------------------------

def _prepare_alps_native_map(field: RoamAlpsField, case_dir: Path) -> tuple[Path, Path, dict[tuple[int, int], np.ndarray]]:
    map_id = f"{field.scene_id}_map"
    map_root = case_dir / "map_root"
    map_pcd = map_root / map_id / "map.pcd"
    route = field.route

    t0 = time.perf_counter()
    s_samp = np.arange(0.0, route.s_total + 1e-6, 0.24)
    us = np.arange(-3.36, 3.37, 0.24)
    nr, nc = len(s_samp), len(us)

    px = np.interp(s_samp, route.s_tab, route.xy_tab[:, 0])
    py = np.interp(s_samp, route.s_tab, route.xy_tab[:, 1])
    nx = np.interp(s_samp, route.s_tab, route.n_tab[:, 0])
    ny = np.interp(s_samp, route.s_tab, route.n_tab[:, 1])
    nm = np.maximum(np.hypot(nx, ny), 1e-6)
    nx /= nm
    ny /= nm

    PX = px[:, None] + nx[:, None] * us[None, :]
    PY = py[:, None] + ny[:, None] * us[None, :]
    PZ, _ = route.eval_terrain(PX.ravel(), PY.ravel())
    PZ = PZ.reshape(nr, nc)

    keep = np.broadcast_to(np.abs(us[None, :]) <= 3.27, PZ.shape).copy()
    # Negative-obstacle cliff void around deep eroded pits (`H05, H07`) so 3D support stays clear of rim.
    for hz in route.hazards:
        if hz.kind != "pit":
            continue
        ds_m = s_samp[:, None] - hz.s_center
        du_m = us[None, :] - hz.u_offset
        hs, hu = hz.half_su
        nx_h, ny_h = ds_m / hs, du_m / hu
        d_pit = np.hypot(nx_h / 1.04, ny_h / 1.00) / _puddle_lobe(np.arctan2(-ny_h, nx_h))
        keep &= (d_pit >= 1.22)

    ground_pts = np.column_stack([
        PX[keep].astype(np.float32),
        PY[keep].astype(np.float32),
        PZ[keep].astype(np.float32),
    ])

    s_wall = np.arange(0.0, route.s_total + 1e-6, 0.30)
    w_px = np.interp(s_wall, route.s_tab, route.xy_tab[:, 0])
    w_py = np.interp(s_wall, route.s_tab, route.xy_tab[:, 1])
    w_nx = np.interp(s_wall, route.s_tab, route.n_tab[:, 0])
    w_ny = np.interp(s_wall, route.s_tab, route.n_tab[:, 1])
    w_nm = np.maximum(np.hypot(w_nx, w_ny), 1e-6)
    w_nx /= w_nm
    w_ny /= w_nm
    wz = np.asarray(route.z_road_at_s(s_wall), dtype=np.float32)
    wall_list: list[np.ndarray] = []
    for sign in (-3.25, 3.25):
        wx = w_px + sign * w_nx
        wy = w_py + sign * w_ny
        for dz in np.arange(0.15, 1.50, 0.25):
            wall_list.append(np.column_stack([wx.astype(np.float32), wy.astype(np.float32), (wz + dz).astype(np.float32)]))

    parts = [ground_pts, *wall_list]
    if len(field.collider_points) > 0:
        parts.append(field.collider_points)
    all_pts = np.vstack(parts).astype(np.float32)
    _write_binary_pcd(map_pcd, all_pts)

    cmd = [
        str(MAPCTL_EXE), "build", map_id, "--map-root", str(map_root),
        "--resolution", "0.25", "--support-dilation-cells", "0",
        "--free-layers-above", "3", "--free-dilation-cells", "1",
        "--frame", "map", "--source-profile", "roam_alps_2km",
        "--data-source", "mujoco", "--slam-source", "none",
        "--localization-source", "mujoco_ground_truth_pose",
        "--mapping-source", "roam_swiss_alps_expedition",
    ]
    res = subprocess.run(cmd, cwd=WT_ROOT, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"lingtu-mapctl build failed: {res.stdout}\n{res.stderr}")
    print(f"[map] compiled {len(all_pts):,} pts -> {map_pcd.name} ({time.perf_counter() - t0:.2f}s)", flush=True)

    gxs = np.floor(all_pts[:, 0] / 10.0).astype(np.int32)
    gys = np.floor(all_pts[:, 1] / 10.0).astype(np.int32)
    keys = gxs.astype(np.int64) * 100003 + gys.astype(np.int64)
    order = np.argsort(keys, kind="mergesort")
    sk = keys[order]
    cuts = np.flatnonzero(np.diff(sk)) + 1
    starts = np.concatenate([[0], cuts])
    ends = np.concatenate([cuts, [len(all_pts)]])
    cloud_buckets = {
        (int(gxs[order[st]]), int(gys[order[st]])): all_pts[order[st:en]]
        for st, en in zip(starts, ends)
    }
    return map_root, map_pcd, cloud_buckets


def _merge_alps_hazards(vlm_labels: dict[str, dict[str, float]]) -> dict[str, dict[str, float]]:
    merged = {str(k): dict(v) for k, v in vlm_labels.items()}
    if "gravel_path" not in merged and "dirt_path" not in merged:
        merged["gravel_path"] = {"risk": 0.05, "steppable": 1.0, "preferred_area": 1.0}
    elif "gravel_path" not in merged:
        merged["gravel_path"] = {"risk": 0.05, "steppable": 1.0, "preferred_area": 1.0}
    if "dirt_path" not in merged:
        merged["dirt_path"] = {"risk": 0.08, "steppable": 1.0, "preferred_area": 0.9}
    if "grass" not in merged:
        merged["grass"] = {"risk": 0.22, "steppable": 1.0, "preferred_area": 0.45}
    for h_key in ("water_puddle", "rock", "boulder", "warning_sign"):
        if h_key not in merged:
            merged[h_key] = {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0}
    return merged


def _process_alps_rgbd(
    pipe: RoamTerrainPipeline,
    rgb: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
    c2w: np.ndarray,
    field: RoamAlpsField,
    *,
    stride: int = 4,
    min_depth: float = 0.45,
    max_depth: float = 10.5,
    weight: int = 220,
) -> tuple[RoamSanResult, list[TerrainSample]]:
    d_clean = np.where(np.isfinite(depth) & (depth > 0.05), depth, 0.0).astype(np.float32)
    dx = np.abs(np.diff(d_clean, axis=1, prepend=d_clean[:, :1]))
    dy = np.abs(np.diff(d_clean, axis=0, prepend=d_clean[:1, :]))
    rel_lim_x = np.maximum(0.18, 0.06 * d_clean)
    rel_lim_y = np.maximum(0.24, 0.12 * d_clean)
    edge_mask = ((dx > rel_lim_x) | (dy > rel_lim_y) | (d_clean <= 0.0)).astype(np.uint8)
    dilated = cv2.dilate(edge_mask, np.ones((5, 5), np.uint8)) > 0
    filtered_depth = np.where(dilated, 0.0, d_clean).astype(np.float32)

    san_res, raw_samples = pipe.process_rgbd_frame(
        rgb, filtered_depth, K, c2w,
        stride=stride, min_depth=min_depth, max_depth=max_depth,
        z_min=field.z_bounds[0], z_max=field.z_bounds[1],
        weight=weight, publish=False,
    )
    x0, x1 = field.nav_xlim
    y0, y1 = field.nav_ylim
    if raw_samples:
        pts_xyz = np.array([[s.x, s.y, s.z] for s in raw_samples], dtype=np.float64)
        z_ref, _ = field.route.eval_terrain(pts_xyz[:, 0], pts_xyz[:, 1])
        ok = (
            (pts_xyz[:, 0] >= x0) & (pts_xyz[:, 0] <= x1)
            & (pts_xyz[:, 1] >= y0) & (pts_xyz[:, 1] <= y1)
            & (np.abs(pts_xyz[:, 2] - z_ref) <= 0.25)
        )
        ground_samples = [s for s, flag in zip(raw_samples, ok) if flag]
    else:
        ground_samples = []
    return san_res, ground_samples


def _compute_alps_chase_view(
    route: RoamAlpsRoute,
    pos: np.ndarray,
    s_cur: float,
    *,
    smooth_lookat: np.ndarray | None,
    smooth_az: float | None,
    smooth_el: float | None,
    az_step_max: float = 2.6,
) -> tuple[np.ndarray, float, float, float]:
    px, py, tx, ty, nx, ny = route.pose_at_s(s_cur + 2.5)
    tx2, ty2 = route.pose_at_s(s_cur + 9.0)[2:4]
    trail_yaw = math.atan2(0.55 * ty + 0.45 * ty2, 0.55 * tx + 0.45 * tx2)
    out_sign = -1.0 if (nx * 0.25 + ny * 0.72) >= 0.0 else 1.0
    target_az = math.degrees(trail_yaw) + out_sign * 16.0
    if smooth_az is None:
        new_az = target_az
    else:
        d_az = ((target_az - smooth_az + 180.0) % 360.0) - 180.0
        new_az = smooth_az + max(-az_step_max, min(az_step_max, 0.14 * d_az))

    # Eye-level horizon framing showing 35-42% cerulean sky, clouds & snow peaks above robot.
    target_lz = float(pos[2]) + 0.62
    new_lz = target_lz if smooth_lookat is None else (0.65 * float(smooth_lookat[2]) + 0.35 * target_lz)
    new_look = np.array([
        float(pos[0]) + 1.05 * math.cos(trail_yaw),
        float(pos[1]) + 1.05 * math.sin(trail_yaw),
        new_lz,
    ], dtype=np.float64)

    dist = 3.25
    az_rad = math.radians(new_az)
    el_probe = math.radians(-3.5)
    for _ in range(3):
        ex = float(new_look[0]) - dist * math.cos(el_probe) * math.cos(az_rad)
        ey = float(new_look[1]) - dist * math.cos(el_probe) * math.sin(az_rad)
        g_eye = route.z_at(ex, ey) + 0.48
        if g_eye > float(new_look[2]) - dist * math.sin(el_probe):
            req_sin = max(0.0, min(0.84, (g_eye - float(new_look[2])) / max(dist, 0.5)))
            el_probe = max(math.radians(-10.5), min(el_probe, -math.asin(req_sin)))
    target_el = math.degrees(el_probe)
    new_el = target_el if smooth_el is None else (0.85 * smooth_el + 0.15 * target_el)
    return new_look, new_az, new_el, dist


# ---------------------------------------------------------------------------
# Stage A: 5-Landmark Static Smoke Check (Seealpsee, Forest, Cobble, Tarn, Danger Sign)
# ---------------------------------------------------------------------------

def run_smoke(
    field: RoamAlpsField,
    out_dir: Path,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    blender_client: BlenderPhotorealClient,
    samples: int = 16,
) -> int:
    smoke_dir = out_dir / "smoke"
    smoke_dir.mkdir(parents=True, exist_ok=True)
    vlm = RoamVlmLabeler(RoamVlmConfig(model=vlm_model))
    san = RoamSanClient(base_url=san_url, softmax_temperature=softmax_temp, timeout_s=30.0)
    print(f"[roam_alps_smoke] SAN health: {san.health()}", flush=True)

    _ensure_blender_scene(blender_client, field)
    engine = _create_alpine_engine(field, pitch_deg=10.0)
    cid = engine._cameras["front_camera"]._cam_id
    route = field.route

    landmarks = (
        ("L1_Seealpsee湖畔碎石", 88.0),
        ("L2_阿尔卑斯密林石子道", 518.0),
        ("L3_石子坡真3D塌坑", 1077.0),
        ("L4_冰碛湖双辙泥水", 1347.0),
        ("L5_采尔马特碎岩警示牌", 1757.0),
    )
    rows_vis: list[tuple[str, np.ndarray, np.ndarray, RoamSanResult, dict[str, dict[str, float]], float]] = []
    try:
        for title_cn, s_v in landmarks:
            px, py, tx, ty, _, _ = route.pose_at_s(s_v)
            yaw = math.atan2(ty, tx)
            gz = route.z_at(px, py)
            engine._robot_cfg.init_position = [px, py, gz + 0.56]
            engine._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
            for _ in range(28):
                engine.step(VelocityCommand(0.0, 0.0, 0.0)) if _ > 0 else engine.reset()

            c2w_op = camera_optical_transform(engine.data, cid)
            rgb = blender_client.render_onboard(c2w_op, width=640, height=480, fovy_deg=60.0, samples=samples)
            bxf = extract_robot_body_transforms(engine.model, engine.data)
            look, az, el, dist_v = _compute_alps_chase_view(route, np.array([px, py, gz + 0.45]), s_v, smooth_lookat=None, smooth_az=None, smooth_el=None)
            chase_rgb = blender_client.render_chase(
                bxf,
                lookat=tuple(float(v) for v in look),
                distance=float(dist_v),
                azimuth_deg=float(az),
                elevation_deg=float(el),
                fovy_deg=52.0,
                ribbons={},
                width=640,
                height=480,
                samples=max(10, samples // 2),
            )

            _, raw_lbls, vms = vlm.analyze(rgb)
            merged_lbls = _merge_alps_hazards(raw_lbls)
            sr = san.segment(rgb, merged_lbls, softmax_temperature=softmax_temp)
            print(f"[roam_alps_smoke] {title_cn}: vlm={vms:.0f}ms san={sr.infer_ms:.1f}ms pct={sr.argmax_pct}", flush=True)
            rows_vis.append((title_cn, chase_rgb, rgb, sr, merged_lbls, vms))
    finally:
        engine.close()

    fig, axs = plt.subplots(5, 4, figsize=(21, 20), dpi=120, gridspec_kw={"wspace": 0.06, "hspace": 0.16})
    for row, (title_cn, chase_rgb, rgb, sr, lbls, vms) in enumerate(rows_vis):
        axs[row, 0].imshow(chase_rgb)
        axs[row, 0].set_title(f"{title_cn} | Cycles", fontsize=11, fontweight="bold")
        axs[row, 0].axis("off")

        axs[row, 1].imshow(rgb)
        axs[row, 1].set_title(f"前视 RGB + Kimi VLM ({vms:.0f}ms)", fontsize=10.5, fontweight="bold")
        axs[row, 1].axis("off")

        arg_ov = cv2.addWeighted(rgb, 0.35, cv2.cvtColor(cv2.applyColorMap((sr.argmax.astype(np.float32) / max(len(sr.vocab), 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB), 0.65, 0)
        axs[row, 2].imshow(arg_ov)
        top_items = ", ".join(f"{k}:{v:.0f}%" for k, v in sorted(sr.argmax_pct.items(), key=lambda kv: -kv[1])[:4])
        axs[row, 2].set_title(f"SAN Argmax ({sr.infer_ms:.1f}ms)\n{top_items}", fontsize=9.5, fontweight="bold")
        axs[row, 2].axis("off")

        hm = cv2.addWeighted(rgb, 0.42, cv2.cvtColor(cv2.applyColorMap(sr.risk, cv2.COLORMAP_JET), cv2.COLOR_BGR2RGB), 0.58, 0)
        axs[row, 3].imshow(hm)
        axs[row, 3].set_title(f"风险图 max={float(sr.risk.max()) / 255.0:.2f}", fontsize=10.5, fontweight="bold")
        axs[row, 3].axis("off")

    out_png = smoke_dir / "smoke_roam_alps.png"
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[roam_alps_smoke] saved {out_png}", flush=True)
    return 0


# ---------------------------------------------------------------------------
# Stage B / C: Closed-Loop 3-Segment Hard Gates & Full 2.02 km Expedition
# ---------------------------------------------------------------------------

def _query_baseline_path(
    field: RoamAlpsField,
    map_root: Path,
    map_pcd: Path,
    cloud_buckets: dict[tuple[int, int], np.ndarray],
    case_dir: Path,
    settled_rel_z: float,
    goal_s: float,
    *,
    start_s: float | None = None,
) -> np.ndarray:
    domain_id = field.domain_id + 10
    navd_stop, mapd_stop = case_dir / "base_navd.stop", case_dir / "base_mapd.stop"
    navd_status, mapd_status = case_dir / "base_navd.status.json", case_dir / "base_mapd.status.json"
    env = os.environ.copy()
    env["LINGTU_DDS_DOMAIN_ID"] = str(domain_id)
    env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "false"

    mapd_log = (case_dir / "base_mapd.log").open("wb")
    navd_log = (case_dir / "base_navd.log").open("wb")
    mapd_proc = subprocess.Popen([
        str(MAPD_EXE), "--domain-id", str(domain_id), "--map-root", str(map_root),
        "--status-file", str(mapd_status), "--stop-file", str(mapd_stop),
        "--state-hz", "5.0", "--map-hz", "5.0", "--cloud-hz", "5.0", "--scene-hz", "1.0",
    ], stdout=mapd_log, stderr=subprocess.STDOUT, env=env)
    navd_proc = subprocess.Popen([
        str(NAVD_EXE), "--domain-id", str(domain_id), "--control-mode", "autonomy", "--tick-hz", "30",
        "--status-s", "0.15", "--max-speed-mps", f"{field.max_speed_mps:.2f}", "--map", str(map_pcd),
        "--map-id", f"{field.scene_id}_map", "--map-frame", "map",
        "--require-localization-health", "false",
        "--octo-search-resolution-m", "0.25", "--octo-max-iterations", "1500000",
        "--octo-support-height-m", f"{settled_rel_z:.4f}",
        "--octo-support-height-tolerance-m", "0.24", "--octo-max-step-height-m", "0.28",
        "--status-file", str(navd_status), "--stop-file", str(navd_stop),
    ], stdout=navd_log, stderr=subprocess.STDOUT, env=env)

    session = ZenohSession(domain_id=domain_id)
    try:
        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=15.0)
        _wait_json(mapd_status, lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")), timeout_s=15.0)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        drv_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)
        gp_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)

        s_init = field.start_s if start_s is None else float(start_s)
        sx, sy, tx0, ty0, _, _ = field.route.pose_at_s(s_init)
        yaw0 = math.atan2(ty0, tx0)
        sz = field.z_at(sx, sy) + settled_rel_z
        gx, gy, _, _, _, _ = field.route.pose_at_s(goal_s)
        gz = field.z_at(gx, gy) + settled_rel_z

        def _pump() -> None:
            odom_pub.publish_bytes(Odometry(
                header=_header("map"), child_frame_id="body",
                pose=PoseWithCovariance(pose=Pose(position=Point(x=sx, y=sy, z=sz), orientation=_quat_from_yaw_xyzw(yaw0))),
                twist=TwistWithCovariance(twist=Twist(linear=Vector3(0.0, 0.0, 0.0), angular=Vector3(0.0, 0.0, 0.0))),
            ).encode_cdr())
            tf_pub.publish_bytes(TFMessage(transforms=[TransformStamped(
                header=_header("map"), child_frame_id="odom",
                transform=Transform(translation=Vector3(0.0, 0.0, 0.0), rotation=Quaternion(0.0, 0.0, 0.0, 1.0)),
            )]).encode_cdr())
            drv_pub.publish_bytes(DriverControlState(
                header=_header("body"), connected=True, ready=True, motors_enabled=True,
                control_assured=True, lease_valid=True, lease_remaining_ms=5000,
                zero_output=False, fsm="walking", owner="autonomous", owner_id="navd",
            ).encode_cdr())
            lp = _slice_local_cloud(cloud_buckets, sx, sy, radius_m=8.0, max_pts=1400)
            if len(lp) > 0:
                cloud_pub.publish_bytes(_encode_pointcloud2(lp))

        for _ in range(15):
            _pump()
            time.sleep(0.03)
        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=10.0)

        cmd_pub.publish_bytes(NavigationCommandRequest(
            header=_header("map"), client_id="roam_alps_baseline", task_id="base-global",
            request_id="base-global-1", kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=gx, y=gy, z=gz), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=field.max_speed_mps, acceptance_radius_m=0.55,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd), map_id=f"{field.scene_id}_map", map_frame="map",
        ).encode_cdr())

        t_req = time.perf_counter()
        baseline_pts = np.zeros((0, 3), dtype=np.float64)
        while time.perf_counter() - t_req < 25.0:
            _pump()
            while (s := gp_sub.take()) is not None:
                gp = CdrPath.decode_cdr(s.payload)
                if len(gp.poses) >= 2:
                    baseline_pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in gp.poses], dtype=np.float64)
            if len(baseline_pts) >= 2:
                break
            time.sleep(0.03)
        dt_b = time.perf_counter() - t_req
        plen = float(np.sum(np.linalg.norm(np.diff(baseline_pts, axis=0), axis=1))) if len(baseline_pts) >= 2 else 0.0
        print(f"[baseline_proof] s={s_init:.1f}->{goal_s:.1f}m: dt={dt_b:.2f}s poses={len(baseline_pts)} path_len={plen:.1f}m", flush=True)
        return baseline_pts
    finally:
        _stop_process(navd_proc, navd_stop)
        _stop_process(mapd_proc, mapd_stop)
        session.close()
        navd_log.close()
        mapd_log.close()


def run_closed_loop(
    field: RoamAlpsField,
    out_dir: Path,
    *,
    goal_s: float,
    run_tag: str,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    blender_client: BlenderPhotorealClient,
    start_s: float | None = None,
    cycles_samples: int = 8,
    save_bundle: bool = True,
) -> dict[str, Any]:
    s_init = field.start_s if start_s is None else float(start_s)
    case_dir = out_dir / run_tag
    if case_dir.exists():
        shutil.rmtree(case_dir, ignore_errors=True)
    case_dir.mkdir(parents=True, exist_ok=True)
    map_root, map_pcd, cloud_buckets = _prepare_alps_native_map(field, case_dir)
    map_id = f"{field.scene_id}_map"

    engine = _create_alpine_engine(field, start_s=s_init, max_linear_vel=2.2, pitch_deg=7.0)
    blender_lock = threading.Lock()
    with blender_lock:
        _ensure_blender_scene(blender_client, field)

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    mapd_log: Any = None
    navd_log: Any = None
    session: ZenohSession | None = None
    navd_stop, mapd_stop = case_dir / "navd.stop", case_dir / "mapd.stop"
    navd_status, mapd_status = case_dir / "navd.status.json", case_dir / "mapd.status.json"

    records: list[dict[str, Any]] = []
    san_events: list[dict[str, Any]] = []
    san_infer_times: list[float] = []
    terrain_pub: TerrainSemanticsPublisher | None = None
    san_thread: threading.Thread | None = None
    vlm_thread: threading.Thread | None = None
    stop_event = threading.Event()

    try:
        st = engine.reset()
        for _ in range(45):
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
        settled_rel_z = max(0.32, float(st.position[2]) - field.z_at(float(st.position[0]), float(st.position[1])))

        baseline_xyz = _query_baseline_path(field, map_root, map_pcd, cloud_buckets, case_dir, settled_rel_z, goal_s, start_s=s_init)
        if (goal_s - s_init) > 500.0 and len(baseline_xyz) < 10:
            raise RuntimeError("Baseline full 2.0 km OctoPlanner3D route proof failed")

        field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(
            field.map_albedo_rgb, field.map_bounds, field, baseline_xyz[:, :2] if len(baseline_xyz) >= 2 else None
        )

        cid = engine._cameras["front_camera"]._cam_id
        vlm = RoamVlmLabeler(RoamVlmConfig(model=vlm_model))
        san = RoamSanClient(base_url=san_url, softmax_temperature=softmax_temp, timeout_s=10.0)
        pipe = RoamTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=9999.0, voxel_size_m=0.20)
        init_frame = engine.get_camera_data("front_camera")
        assert init_frame is not None
        init_c2w = camera_optical_transform(engine.data, cid).copy()
        with blender_lock:
            init_rgb = blender_client.render_onboard(init_c2w, width=640, height=480, fovy_deg=60.0, samples=cycles_samples)
        init_labels = _merge_alps_hazards(pipe.refresh_labels(init_rgb))
        pipe.labels = init_labels
        print(f"[{run_tag}] Init VLM ({vlm_model}, {pipe.last_vlm_latency_ms:.0f}ms) labels={list(init_labels.keys())} rel_z={settled_rel_z:.3f}m", flush=True)

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(field.domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "24"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_rel_z:.4f}"

        mapd_log = (case_dir / "mapd.log").open("wb")
        mapd_proc = subprocess.Popen([
            str(MAPD_EXE), "--domain-id", str(field.domain_id), "--map-root", str(map_root),
            "--status-file", str(mapd_status), "--stop-file", str(mapd_stop),
            "--state-hz", "5.0", "--map-hz", "10.0", "--cloud-hz", "10.0", "--scene-hz", "1.0",
        ], stdout=mapd_log, stderr=subprocess.STDOUT, env=env)

        navd_log = (case_dir / "navd.log").open("wb")
        navd_proc = subprocess.Popen([
            str(NAVD_EXE), "--domain-id", str(field.domain_id), "--control-mode", "autonomy",
            "--tick-hz", "30", "--status-s", "0.20",
            "--max-speed-mps", f"{field.max_speed_mps:.2f}", "--max-accel-mps2", "1.6",
            "--path-follower-max-yaw-rate-rad-s", "0.95",
            "--path-follower-heading-align-enter-rad", "1.15",
            "--goal-reached-m", "0.55", "--collision-clearance-below-m", "0.14",
            "--map", str(map_pcd), "--map-id", map_id, "--map-frame", "map",
            "--require-localization-health", "false",
            "--octo-search-resolution-m", "0.25", "--octo-max-iterations", "1500000",
            "--octo-support-height-m", f"{settled_rel_z:.4f}",
            "--octo-support-height-tolerance-m", "0.24", "--octo-max-step-height-m", "0.28",
            "--status-file", str(navd_status), "--stop-file", str(navd_stop),
        ], stdout=navd_log, stderr=subprocess.STDOUT, env=env)

        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=15.0)
        _wait_json(mapd_status, lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")), timeout_s=15.0)

        session = ZenohSession(domain_id=field.domain_id)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        driver_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_req_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)
        cmd_vel_sub = session.declare_subscriber("rt/nav/cmd_vel", QosProfile.FINAL_VELOCITY_COMMAND)
        goal_status_sub = session.declare_subscriber("rt/nav/goal/status", QosProfile.COMMAND_ACK)
        global_path_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)
        terrain_pub = TerrainSemanticsPublisher(domain_id=field.domain_id, session=session)

        def publish_sensors(st_cur: Any, s_idx: int) -> None:
            yaw = _yaw_from_quat_xyzw(st_cur.orientation)
            vx_b, vy_b = _rotate_world_to_body_xy(float(st_cur.linear_velocity[0]), float(st_cur.linear_velocity[1]), yaw)
            odom_pub.publish_bytes(Odometry(
                header=_header("map"), child_frame_id="body",
                pose=PoseWithCovariance(pose=Pose(
                    position=Point(x=float(st_cur.position[0]), y=float(st_cur.position[1]), z=float(st_cur.position[2])),
                    orientation=_quat_from_yaw_xyzw(yaw),
                )),
                twist=TwistWithCovariance(twist=Twist(
                    linear=Vector3(x=vx_b, y=vy_b, z=0.0),
                    angular=Vector3(x=0.0, y=0.0, z=float(st_cur.angular_velocity[2])),
                )),
            ).encode_cdr())
            tf_pub.publish_bytes(TFMessage(transforms=[TransformStamped(
                header=_header("map"), child_frame_id="odom",
                transform=Transform(translation=Vector3(0.0, 0.0, 0.0), rotation=Quaternion(0.0, 0.0, 0.0, 1.0)),
            )]).encode_cdr())
            if s_idx % 5 == 0:
                driver_pub.publish_bytes(DriverControlState(
                    header=_header("body"), connected=True, ready=True, motors_enabled=True,
                    control_assured=True, lease_valid=True, lease_remaining_ms=5000,
                    zero_output=False, fsm="walking", owner="autonomous", owner_id="navd",
                ).encode_cdr())
                lp = _slice_local_cloud(cloud_buckets, float(st_cur.position[0]), float(st_cur.position[1]), radius_m=8.5, max_pts=2000)
                if len(lp) > 0:
                    cloud_pub.publish_bytes(_encode_pointcloud2(lp))

        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)
        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=10.0)

        for _init_try in range(2):
            try:
                init_san_res, init_samples = _process_alps_rgbd(pipe, init_rgb, init_frame.depth, init_frame.K, init_c2w, field)
                break
            except (OSError, TimeoutError):
                if _init_try == 1:
                    raise
        if init_samples:
            terrain_pub.publish_samples(init_samples, voxel_size_m=0.20)
        san_infer_times.append(init_san_res.infer_ms)
        san_events.append({
            "s_m": s_init, "t": 0.0,
            "rgb_jpg": _compress_img_bytes(init_rgb, is_rgb=True),
            "risk_png": _compress_img_bytes(init_san_res.risk, is_rgb=False),
            "vocab": init_san_res.vocab, "pct": init_san_res.argmax_pct,
            "argmax_png": _compress_img_bytes(init_san_res.argmax, is_rgb=False),
            "vlm_labels": dict(pipe.labels), "samples_n": len(init_samples),
        })
        last_sem_pub_s = time.monotonic()

        gx, gy, _, _, _, _ = field.route.pose_at_s(goal_s)
        gz = field.z_at(gx, gy) + settled_rel_z
        goal_req = NavigationCommandRequest(
            header=_header("map"), client_id="roam_alps", task_id=f"task-{run_tag}",
            request_id=f"goal-{run_tag}-1", kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=gx, y=gy, z=gz), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=field.max_speed_mps, acceptance_radius_m=0.55,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd), map_id=map_id, map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        pending_lock = threading.Lock()
        pending_item: tuple[float, float, np.ndarray, RoamSanResult, list[TerrainSample], dict[str, Any]] | None = None
        labels_lock = threading.Lock()
        pending_vlm_update: tuple[dict[str, dict[str, float]], str, float] | None = None
        last_vlm_launch_s = time.monotonic()
        vlm_call_count = 1

        def _vlm_worker(v_rgb: np.ndarray) -> None:
            nonlocal pending_vlm_update, vlm_call_count
            if stop_event.is_set():
                return
            try:
                v_desc, v_lbls, v_ms = vlm.analyze(v_rgb)
                if stop_event.is_set():
                    return
                has_walkable = any(float(v.get("risk", 1.0)) <= 0.45 and float(v.get("steppable", 0.0)) >= 0.5 for v in v_lbls.values())
                if v_lbls and has_walkable:
                    with labels_lock:
                        pending_vlm_update = (_merge_alps_hazards(v_lbls), v_desc, float(v_ms))
                vlm_call_count += 1
            except Exception as exc:
                if not stop_event.is_set():
                    print(f"[{run_tag}] Async VLM refresh skipped: {exc}", flush=True)

        def _san_worker(s_trig: float, t_trig: float, w_depth: np.ndarray, w_K: np.ndarray, w_c2w: np.ndarray, want_vlm: bool) -> None:
            nonlocal pending_item, pending_vlm_update, vlm_thread
            if stop_event.is_set():
                return
            try:
                with blender_lock:
                    if stop_event.is_set():
                        return
                    w_rgb = blender_client.render_onboard(w_c2w, width=640, height=480, fovy_deg=60.0, samples=cycles_samples)
                if stop_event.is_set():
                    return
                if want_vlm and (vlm_thread is None or not vlm_thread.is_alive()):
                    vlm_thread = threading.Thread(target=_vlm_worker, args=(w_rgb.copy(),), daemon=True)
                    vlm_thread.start()
                with labels_lock:
                    upd = pending_vlm_update
                    pending_vlm_update = None
                if upd is not None:
                    pipe.labels, pipe.last_description, pipe.last_vlm_latency_ms = upd
                for _att in range(3):
                    try:
                        s_res, g_samples = _process_alps_rgbd(pipe, w_rgb, w_depth, w_K, w_c2w, field)
                        break
                    except (OSError, TimeoutError):
                        if stop_event.is_set() or _att == 2:
                            raise
                        time.sleep(0.35 * (_att + 1))
                if not stop_event.is_set():
                    with pending_lock:
                        pending_item = (s_trig, t_trig, w_rgb, s_res, g_samples, dict(pipe.labels))
            except (OSError, TimeoutError) as exc:
                if not stop_event.is_set():
                    print(f"[{run_tag}] SAN frame skipped at s={s_trig:.1f}m: {exc}", flush=True)

        t0 = time.monotonic()
        next_tick = t0
        step_idx = 0
        last_goal_send = 0.0
        goal_active = False
        goal_reached = False
        goal_state_name = "INIT"
        global_path_full = np.zeros((0, 3), dtype=np.float64)
        cmd_vel = VelocityCommand(0.0, 0.0, 0.0)
        cmd_rx_count = 0
        reached_hold_steps = 0
        max_roll = 0.0
        max_pitch = 0.0
        next_log_s = s_init + (50.0 if (goal_s - s_init) < 500.0 else 100.0)
        next_ckpt_s = s_init + 500.0
        cur_s = s_init
        last_san_s = s_init
        timeout_run = 360.0 if (goal_s - s_init) < 500.0 else field.timeout_s

        while time.monotonic() - t0 < timeout_run:
            now_m = time.monotonic()
            with pending_lock:
                item = pending_item
                pending_item = None
            if item is not None:
                s_tr, t_tr, p_rgb, sr, g_samples, v_lbls = item
                if g_samples:
                    terrain_pub.publish_samples(g_samples, voxel_size_m=0.20)
                san_infer_times.append(sr.infer_ms)
                san_events.append({
                    "s_m": s_tr, "t": t_tr,
                    "rgb_jpg": _compress_img_bytes(p_rgb, is_rgb=True),
                    "risk_png": _compress_img_bytes(sr.risk, is_rgb=False),
                    "vocab": sr.vocab, "pct": sr.argmax_pct,
                    "argmax_png": _compress_img_bytes(sr.argmax, is_rgb=False),
                    "vlm_labels": v_lbls, "samples_n": len(g_samples),
                })
                last_sem_pub_s = now_m

            if not goal_active and now_m - last_goal_send > 0.40:
                cmd_req_pub.publish_bytes(goal_bytes)
                last_goal_send = now_m

            while (s := goal_status_sub.take()) is not None:
                gs = NavigationGoalStatus.decode_cdr(s.payload)
                if gs.task_id == goal_req.task_id:
                    goal_active = True
                    try:
                        goal_state_name = NavigationGoalState(gs.state).name
                    except ValueError:
                        goal_state_name = str(gs.state)
                    if gs.state == int(NavigationGoalState.REACHED):
                        goal_reached = True
                    elif gs.state in (int(NavigationGoalState.FAILED), int(NavigationGoalState.CANCELLED)):
                        raise RuntimeError(f"navd terminated early: {goal_state_name} ({gs.reason}) at s={cur_s:.1f}m")

            while (s := global_path_sub.take()) is not None:
                gp = CdrPath.decode_cdr(s.payload)
                if len(gp.poses) >= 2:
                    global_path_full = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in gp.poses], dtype=np.float64)

            while (s := cmd_vel_sub.take()) is not None:
                msg = FinalVelocityCommand.decode_cdr(s.payload)
                cmd_vel = VelocityCommand(float(msg.twist.linear.x), float(msg.twist.linear.y), float(msg.twist.angular.z))
                cmd_rx_count += 1

            st = engine.step(cmd_vel)
            publish_sensors(st, step_idx)

            pos_xy = np.array([float(st.position[0]), float(st.position[1]), float(st.position[2])], dtype=np.float64)
            s_arr, u_arr, _, _, _ = field.route.project_xy_to_su(pos_xy[0], pos_xy[1])
            cur_s, cur_u = float(s_arr[0]), float(u_arr[0])
            rpy = _quat_to_euler_rpy(st.orientation)
            max_roll, max_pitch = max(max_roll, abs(rpy[0])), max(max_pitch, abs(rpy[1]))

            if abs(rpy[0]) > 1.25 or float(pos_xy[2]) < field.route.z_road_at_s(cur_s) - 2.5:
                raise RuntimeError(f"Robot stability violation at s={cur_s:.1f}m pos={pos_xy.tolist()} roll={math.degrees(rpy[0]):.1f}deg")

            t_rel = now_m - t0
            if step_idx % 5 == 0:
                gp_local = np.zeros((0, 2), dtype=np.float32)
                if len(global_path_full) >= 2:
                    dists_gp = np.hypot(global_path_full[:, 0] - pos_xy[0], global_path_full[:, 1] - pos_xy[1])
                    gp_local = global_path_full[dists_gp <= 55.0, :2].astype(np.float32)
                    if len(gp_local) > 64:
                        gp_local = gp_local[:: max(1, len(gp_local) // 64)]
                records.append({
                    "t": float(t_rel), "s_m": cur_s, "u_m": cur_u, "pos": pos_xy.copy(),
                    "yaw": float(_yaw_from_quat_xyzw(st.orientation)),
                    "speed": float(math.hypot(float(st.linear_velocity[0]), float(st.linear_velocity[1]))),
                    "qpos": engine.data.qpos.copy().astype(np.float32),
                    "san_idx": len(san_events) - 1, "global_path": gp_local,
                })

            san_busy = san_thread is not None and san_thread.is_alive()
            if (not san_busy) and ((now_m - last_sem_pub_s) >= 0.15 or (cur_s - last_san_s) >= 1.0):
                cam_f = engine.get_camera_data("front_camera")
                if cam_f is not None:
                    c2w = camera_optical_transform(engine.data, cid).copy()
                    want_vlm = (now_m - last_vlm_launch_s) >= field.vlm_refresh_s
                    if want_vlm:
                        last_vlm_launch_s = now_m
                    last_san_s = cur_s
                    san_thread = threading.Thread(target=_san_worker, args=(cur_s, t_rel, cam_f.depth.copy(), cam_f.K.copy(), c2w, want_vlm), daemon=True)
                    san_thread.start()

            if cur_s >= next_log_s:
                pct_done = 100.0 * max(0.0, cur_s - s_init) / max(goal_s - s_init, 1.0)
                v_now = float(math.hypot(float(st.linear_velocity[0]), float(st.linear_velocity[1])))
                mean_ms = float(np.mean(san_infer_times)) if san_infer_times else 0.0
                print(
                    f"[{run_tag}] s={cur_s:6.1f}/{goal_s:.1f}m ({pct_done:5.1f}%) z={pos_xy[2]:5.2f}m u={cur_u:+.2f}m "
                    f"v={v_now:.2f}m/s san={len(san_events)}({mean_ms:.1f}ms) vlm={vlm_call_count} t={t_rel:.0f}s",
                    flush=True,
                )
                next_log_s += 50.0 if (goal_s - s_init) < 500.0 else 100.0

            if save_bundle and cur_s >= next_ckpt_s:
                _save_bundle(case_dir.parent / f"{run_tag}_ckpt.pkl", field, records, san_events, baseline_xyz)
                next_ckpt_s += 500.0

            if goal_reached or (goal_active and math.hypot(gx - pos_xy[0], gy - pos_xy[1]) <= 0.65 and cmd_rx_count > 10):
                reached_hold_steps += 1
                if reached_hold_steps >= 20:
                    goal_reached = True
                    break
            else:
                reached_hold_steps = 0

            step_idx += 1
            next_tick += 0.02
            rem = next_tick - time.monotonic()
            if rem > 0.0:
                time.sleep(rem)

        navd_final: dict[str, Any] = {}
        try:
            navd_final = json.loads(navd_status.read_text(encoding="utf-8"))
        except Exception:
            pass

        traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)
        trav_dist = float(np.sum(np.linalg.norm(np.diff(traj, axis=0), axis=1))) if len(traj) >= 2 else 0.0
        clearances: dict[str, float] = {}
        s_rec = np.array([r["s_m"] for r in records], dtype=np.float64) if records else np.zeros(0)
        for hz in field.zones:
            if (s_init - 5.0) <= hz.s_center <= (goal_s + 5.0) and len(traj) >= 2:
                sub_t = traj[np.abs(s_rec - hz.s_center) <= 8.5]
                if len(sub_t) > 0:
                    clearances[hz.zone_id] = round(min(_signed_contour_clearance(float(p[0]), float(p[1]), hz.poly_xy) for p in sub_t) - ROBOT_RADIUS_M, 3)

        max_abs_u = max((abs(float(r["u_m"])) for r in records), default=0.0)
        metrics = {
            "run_tag": run_tag, "start_s": round(s_init, 2), "goal_s": round(goal_s, 2),
            "goal_reached": bool(goal_reached), "goal_state": goal_state_name,
            "final_s_m": round(cur_s, 2), "traveled_dist_m": round(trav_dist, 2),
            "climb_m": round(float(records[-1]["pos"][2] - records[0]["pos"][2]) if records else 0.0, 2),
            "wall_duration_s": round(time.monotonic() - t0, 2),
            "san_count": len(san_events), "san_mean_ms": round(float(np.mean(san_infer_times)), 1) if san_infer_times else 0.0,
            "vlm_calls": vlm_call_count,
            "recoveries": int((navd_final.get("counters") or {}).get("recoveries", 0)),
            "replans": int((navd_final.get("counters") or {}).get("replans", 0)),
            "max_abs_u_m": round(max_abs_u, 2),
            "max_roll_deg": round(math.degrees(max_roll), 2),
            "max_pitch_deg": round(math.degrees(max_pitch), 2),
            "clearances_m": clearances,
        }
        (out_dir / f"{run_tag}_metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
        if save_bundle:
            _save_bundle(out_dir / f"{run_tag}_bundle.pkl", field, records, san_events, baseline_xyz, metrics=metrics)
        print(f"[{run_tag}] DONE: {json.dumps(metrics, ensure_ascii=False)}", flush=True)
        return metrics
    finally:
        stop_event.set()
        if san_thread is not None and san_thread.is_alive():
            san_thread.join(timeout=2.5)
        if vlm_thread is not None and vlm_thread.is_alive():
            vlm_thread.join(timeout=2.0)
        _stop_process(navd_proc, navd_stop)
        _stop_process(mapd_proc, mapd_stop)
        if navd_log is not None:
            navd_log.close()
        if mapd_log is not None:
            mapd_log.close()
        if session is not None:
            session.close()
        engine.close()


# ---------------------------------------------------------------------------
# Stage D: Clean-HUD Adaptive-Speed 720p Cycles Showcase, GIF & Analysis Map
# ---------------------------------------------------------------------------

def _select_adaptive_frame_indices(records: list[dict[str, Any]]) -> tuple[int, np.ndarray]:
    start_ridx = 0
    for idx_r, r_rec in enumerate(records):
        if float(r_rec["speed"]) >= 0.12 and float(r_rec["s_m"]) >= 12.0 and int(r_rec.get("san_idx", -1)) >= 0:
            start_ridx = idx_r
            break

    s_vals = np.array([r["s_m"] for r in records[start_ridx:]], dtype=np.float64)
    hero_centers = [95.0, 255.0, 365.0, 525.0, 685.0, 930.0, 1085.0, 1205.0, 1355.0, 1515.0, 1615.0, 1770.0, 1915.0]
    w = np.full(len(s_vals), 0.85, dtype=np.float64)
    for hc in hero_centers:
        w = np.maximum(w, np.where((s_vals >= hc - 10.0) & (s_vals <= hc + 5.0), 4.8, 0.0))

    w_smooth = np.convolve(w, np.ones(19, dtype=np.float64) / 19.0, mode="same")
    cum_w = np.concatenate([[0.0], np.cumsum(0.5 * (w_smooth[:-1] + w_smooth[1:]))])
    n_frames = 960
    targets = np.linspace(0.0, float(cum_w[-1]), n_frames)
    rel_idxs = np.clip(np.searchsorted(cum_w, targets, side="left"), 0, len(s_vals) - 1)
    return start_ridx, start_ridx + rel_idxs


def render_expedition_visuals(
    field: RoamAlpsField,
    bundle_path: Path,
    art_dir: Path,
    blender_client: BlenderPhotorealClient,
    *,
    cycles_samples: int = 10,
    fps: int = 18,
) -> dict[str, Any]:
    with bundle_path.open("rb") as fh:
        bundle = pickle.load(fh)
    records: list[dict[str, Any]] = bundle["records"]
    san_events: list[dict[str, Any]] = bundle["san_events"]
    baseline_xyz: np.ndarray = bundle["baseline_xyz"]
    metrics: dict[str, Any] = bundle.get("metrics", {})
    minimap_base: np.ndarray = bundle["minimap_base_rgb"]
    mm_x0, mm_x1, mm_y0, mm_y1 = bundle["minimap_bounds"]

    _ensure_blender_scene(blender_client, field)
    engine = _create_alpine_engine(field, pitch_deg=10.0)
    model, data = engine.model, engine.data
    route = field.route

    _, rec_idxs = _select_adaptive_frame_indices(records)
    n_vid_frames = len(rec_idxs)
    font_small = _load_font(14, bold=False)

    out_mp4 = art_dir / "roam_alpine_meadow_motion.mp4"
    out_gif = art_dir / "roam_alpine_meadow_preview.gif"
    out_storyboard = art_dir / "roam_alpine_meadow_keyframes.png"
    out_analysis = art_dir / "roam_alpine_meadow_analysis.png"

    ff_cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(fps),
        "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "19",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_mp4),
    ]
    proc = subprocess.Popen(ff_cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    s_all_sel = np.array([records[int(ri)]["s_m"] for ri in rec_idxs], dtype=np.float64)
    milestone_s = [22.0, 92.0, 250.0, 520.0, 680.0, 926.0, 1082.0, 1352.0, 1764.0]
    key_indices = {int(np.argmin(np.abs(s_all_sel - ms))): ms for ms in milestone_s}
    key_captures: list[tuple[str, np.ndarray]] = []

    smooth_lookat: np.ndarray | None = None
    smooth_az: float | None = None
    smooth_el: float | None = None
    san_cursor = -1
    cached_san_pip: np.ndarray | None = None

    full_traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)
    full_s = np.array([r["s_m"] for r in records], dtype=np.float64)
    bs_s = route.project_xy_to_su(baseline_xyz[:, 0], baseline_xyz[:, 1])[0] if len(baseline_xyz) >= 2 else np.zeros(0)

    def _lift_slice(pts_xy: np.ndarray, z_lift: float, max_pts: int = 75) -> list[list[float]]:
        if len(pts_xy) < 2:
            return []
        arr = np.asarray(pts_xy, dtype=np.float64)[:, :2]
        if len(arr) > max_pts:
            arr = arr[np.linspace(0, len(arr) - 1, max_pts).astype(np.int64)]
        zs, _ = route.eval_terrain(arr[:, 0], arr[:, 1])
        return [[float(p[0]), float(p[1]), float(z) + z_lift] for p, z in zip(arr, zs)]

    try:
        for fi, ridx in enumerate(rec_idxs):
            rec = records[int(ridx)]
            data.qpos[:] = rec["qpos"]
            mujoco.mj_forward(model, data)

            pos = rec["pos"]
            s_cur = float(rec["s_m"])
            smooth_lookat, smooth_az, smooth_el, dist_val = _compute_alps_chase_view(
                route, pos, s_cur, smooth_lookat=smooth_lookat, smooth_az=smooth_az, smooth_el=smooth_el,
            )

            m_tr = (full_s >= s_cur - 55.0) & (full_s <= s_cur + 1.0)
            trav_local = full_traj[: int(ridx) + 1]
            m_bs = (bs_s >= s_cur - 40.0) & (bs_s <= s_cur + 55.0)
            ribbons = {
                "baseline": _lift_slice(baseline_xyz[m_bs, :2] if np.any(m_bs) else np.zeros((0, 2)), 0.045, 55),
                "global": _lift_slice(rec.get("global_path", np.zeros((0, 2))), 0.055, 55),
                "traveled": _lift_slice(full_traj[m_tr], 0.068, 70),
            }
            bxf = extract_robot_body_transforms(model, data)
            frame_rgb = blender_client.render_chase(
                bxf,
                lookat=tuple(float(v) for v in smooth_lookat),
                distance=float(dist_val),
                azimuth_deg=float(smooth_az),
                elevation_deg=float(smooth_el),
                fovy_deg=52.0,
                ribbons=ribbons,
                width=1280,
                height=720,
                samples=cycles_samples,
            )

            # Update top-right SAN risk heatmap PiP (NO bottom-left description card, NO minimap header text).
            s_ev_idx = min(max(0, int(rec.get("san_idx", 0))), max(0, len(san_events) - 1))
            if san_events and (cached_san_pip is None or s_ev_idx != san_cursor):
                san_cursor = s_ev_idx
                ev = san_events[s_ev_idx]
                ev_rgb = _decompress_img_bytes(ev["rgb_jpg"], is_rgb=True)
                ev_risk = _decompress_img_bytes(ev["risk_png"], is_rgb=False)
                ov_bgr = cv2.addWeighted(
                    cv2.cvtColor(ev_rgb, cv2.COLOR_RGB2BGR), 0.44,
                    cv2.applyColorMap(ev_risk, cv2.COLORMAP_JET), 0.56, 0,
                )
                cached_san_pip = cv2.cvtColor(cv2.resize(ov_bgr, (284, 212), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)

            pil_im = Image.fromarray(frame_rgb)
            draw = ImageDraw.Draw(pil_im, "RGBA")
            if cached_san_pip is not None:
                px0, py0 = 1280 - 284 - 16, 16
                draw.rounded_rectangle((px0 - 4, py0 - 4, px0 + 284 + 4, py0 + 212 + 4), radius=8, fill=(10, 14, 22, 185), outline=(72, 180, 235, 220), width=2)
                pil_im.paste(Image.fromarray(cached_san_pip), (px0, py0))
                draw.rounded_rectangle((px0, py0, px0 + 132, py0 + 24), radius=4, fill=(10, 14, 22, 185))
                draw.text((px0 + 8, py0 + 3), "前视语义风险", fill=(235, 245, 255), font=font_small)

            # Bottom-right minimap (border + trails + active position dot ONLY, zero text header).
            mm_h, mm_w = minimap_base.shape[:2]
            mx0, my0 = 1280 - mm_w - 16, 720 - mm_h - 16
            mm_img = minimap_base.copy()
            mm_bgr = cv2.cvtColor(mm_img, cv2.COLOR_RGB2BGR)
            if len(trav_local) >= 2:
                pts_sub = trav_local[:: max(1, len(trav_local) // 240)]
                px_arr = np.rint((pts_sub[:, 0] - mm_x0) / (mm_x1 - mm_x0) * (mm_w - 1)).astype(np.int32)
                py_arr = np.rint((mm_y1 - pts_sub[:, 1]) / (mm_y1 - mm_y0) * (mm_h - 1)).astype(np.int32)
                cv2.polylines(mm_bgr, [np.column_stack([px_arr, py_arr])], False, (55, 235, 95), 2, cv2.LINE_AA)
            rx_p = int(np.rint((float(pos[0]) - mm_x0) / (mm_x1 - mm_x0) * (mm_w - 1)))
            ry_p = int(np.rint((mm_y1 - float(pos[1])) / (mm_y1 - mm_y0) * (mm_h - 1)))
            cv2.circle(mm_bgr, (rx_p, ry_p), 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(mm_bgr, (rx_p, ry_p), 3, (55, 235, 95), -1, cv2.LINE_AA)
            mm_fin = cv2.cvtColor(mm_bgr, cv2.COLOR_BGR2RGB)
            draw.rounded_rectangle((mx0 - 4, my0 - 4, mx0 + mm_w + 4, my0 + mm_h + 4), radius=8, fill=(10, 14, 22, 185), outline=(72, 180, 235, 220), width=2)
            pil_im.paste(Image.fromarray(mm_fin), (mx0, my0))

            final_rgb = np.asarray(pil_im, dtype=np.uint8)
            proc.stdin.write(final_rgb.tobytes())
            if fi in key_indices:
                key_captures.append((f"s = {s_cur:.0f} m | z = +{float(pos[2]) - 3.2:.1f} m", final_rgb.copy()))
            if fi == 0 or (fi + 1) % 100 == 0 or fi + 1 == n_vid_frames:
                print(f"[blender_video] frame {fi + 1}/{n_vid_frames} (s={s_cur:.0f}m)", flush=True)

        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError("ffmpeg encoding failed for roam_swiss_alps_motion.mp4")
    finally:
        engine.close()

    subprocess.run([
        "ffmpeg", "-y", "-loglevel", "error", "-i", str(out_mp4),
        "-vf", "fps=10,scale=640:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse",
        "-loop", "0", str(out_gif),
    ], check=True)

    fig_k, ax_k = plt.subplots(3, 3, figsize=(18, 12.2), dpi=130, gridspec_kw={"wspace": 0.04, "hspace": 0.14})
    for idx_k in range(min(9, len(key_captures))):
        r, c = divmod(idx_k, 3)
        lbl_k, im_k = key_captures[idx_k]
        ax_k[r, c].imshow(im_k)
        ax_k[r, c].set_title(lbl_k, fontsize=11, fontweight="bold")
        ax_k[r, c].axis("off")
    fig_k.suptitle(f"ROAM 阿尔卑斯草原山地与石子地 2.0 km 穿越关键帧 ({metrics.get('traveled_dist_m', 0):.0f} m, +{metrics.get('climb_m', 0):.1f} m)", fontsize=14.5, fontweight="bold")
    fig_k.savefig(out_storyboard)
    plt.close(fig_k)

    _render_alps_analysis_figure(field, bundle, out_analysis)
    return {"mp4": str(out_mp4), "gif": str(out_gif), "keyframes": str(out_storyboard), "analysis": str(out_analysis)}


def _render_alps_analysis_figure(field: RoamAlpsField, bundle: dict[str, Any], out_png: Path) -> None:
    records: list[dict[str, Any]] = bundle["records"]
    san_events: list[dict[str, Any]] = bundle["san_events"]
    baseline_xyz: np.ndarray = bundle["baseline_xyz"]
    metrics: dict[str, Any] = bundle.get("metrics", {})
    albedo: np.ndarray = bundle["map_albedo_rgb"]
    x0, x1, y0, y1 = bundle["map_bounds"]

    fig = plt.figure(figsize=(19, 10.6), dpi=140, constrained_layout=True)
    gs = fig.add_gridspec(3, 4, height_ratios=[2.2, 2.0, 1.15], width_ratios=[1.15, 1.15, 1.0, 1.0])

    ax_map = fig.add_subplot(gs[:2, :2])
    ax_map.imshow(albedo, extent=[x0, x1, y0, y1], origin="upper")
    if len(baseline_xyz) >= 2:
        ax_map.plot(baseline_xyz[:, 0], baseline_xyz[:, 1], "--", color="#fb7185", lw=1.6, alpha=0.85, label="无语义全局规划路线")
    traj = np.array([[r["pos"][0], r["pos"][1], r["pos"][2]] for r in records], dtype=np.float64)
    ax_map.plot(traj[:, 0], traj[:, 1], color="#22c55e", lw=2.8, label=f"ROAM 实走全长 ({metrics.get('traveled_dist_m', 0):.1f} m)")
    for hz in field.zones:
        ax_map.plot(hz.poly_xy[:, 0], hz.poly_xy[:, 1], color="#f97316" if hz.kind in ("scree", "rockfall") else "#ef4444", lw=1.6)
        ax_map.text(hz.center_xy[0], hz.center_xy[1] + 5.0, hz.zone_id, color="white", fontsize=8.5, fontweight="bold", ha="center", va="bottom",
                    bbox=dict(boxstyle="round,pad=0.14", facecolor="#0f172a", alpha=0.82, edgecolor="none"))
    ax_map.text(LAKE_1_CENTER[0], LAKE_1_CENTER[1], "Seealpsee\n高山湖泊", color="#e0f2fe", fontsize=9, fontweight="bold", ha="center", va="center")
    ax_map.text(LAKE_2_CENTER[0], LAKE_2_CENTER[1], "冰碛湖", color="#e0f2fe", fontsize=8.5, fontweight="bold", ha="center", va="center")
    ax_map.scatter([field.start_xy[0]], [field.start_xy[1]], s=90, color="#22c55e", edgecolors="white", lw=1.5, zorder=6, label="起点")
    ax_map.scatter([field.goal_xy[0]], [field.goal_xy[1]], s=110, marker="*", color="#ef4444", edgecolors="white", lw=1.2, zorder=6, label="山脊终点")
    ax_map.set_title("2.02 km ROAM 瑞士草原谷地→密林→石子花坡→冰碛湖→雪峰山脊全要素拓扑", fontsize=12.5, fontweight="bold")
    ax_map.set_xlabel("World X (m)")
    ax_map.set_ylabel("World Y (m)")
    ax_map.legend(loc="lower right", fontsize=8.5, framealpha=0.92)

    s_ev_arr = np.array([e["s_m"] for e in san_events], dtype=np.float64)
    hero_s_show = [
        (90.0, "Seealpsee 湖畔碎石小径 (H01)"),
        (518.0, "阿尔卑斯密林石子林道 (H04)"),
        (925.0, "高山牧场粗砾石子坡 (H06)"),
        (1762.0, "采尔马特碎岩与 DANGER 警示牌 (H12)"),
    ]
    for slot, (ms, stitle) in enumerate(hero_s_show):
        rr, cc = divmod(slot, 2)
        ax_s = fig.add_subplot(gs[rr, 2 + cc])
        ei = int(np.argmin(np.abs(s_ev_arr - ms)))
        ev = san_events[ei]
        ov = cv2.addWeighted(
            cv2.cvtColor(_decompress_img_bytes(ev["rgb_jpg"], is_rgb=True), cv2.COLOR_RGB2BGR), 0.45,
            cv2.applyColorMap(_decompress_img_bytes(ev["risk_png"], is_rgb=False), cv2.COLORMAP_JET), 0.55, 0,
        )
        ax_s.imshow(cv2.cvtColor(ov, cv2.COLOR_BGR2RGB))
        ax_s.set_title(f"{stitle} | s={ev['s_m']:.0f} m", fontsize=10.2, fontweight="bold")
        ax_s.axis("off")

    ax_prof = fig.add_subplot(gs[2, :2])
    s_rec = np.array([r["s_m"] for r in records], dtype=np.float64)
    ax_prof.plot(s_rec, traj[:, 2] - traj[0, 2], color="#0284c7", lw=2.0, label="实际累计爬升 (m)")
    ax_prof.fill_between(s_rec, 0.0, np.maximum(0.0, traj[:, 2] - traj[0, 2]), color="#bae6fd", alpha=0.45)
    ax_prof.set_xlim(0.0, field.route.s_total)
    ax_prof.set_xlabel("路线里程 Arc Length s (m)")
    ax_prof.set_ylabel("相对爬升 (m)")
    ax_prof.set_title(f"连续高程剖面 (+{metrics.get('climb_m', 0):.1f} m | {metrics.get('san_count', 0)} 帧 SAN | {metrics.get('vlm_calls', 0)} 次 VLM)", fontsize=11, fontweight="bold")
    ax_prof.grid(True, linestyle="--", alpha=0.45)
    ax_prof.legend(loc="upper left", fontsize=8.5)

    ax_txt = fig.add_subplot(gs[2, 2:])
    ax_txt.axis("off")
    cls = list((metrics.get("clearances_m") or {}).items())
    cl1 = ", ".join(f"{k}:{v:+.2f}m" for k, v in cls[:7])
    cl2 = ", ".join(f"{k}:{v:+.2f}m" for k, v in cls[7:])
    summary = (
        f"实测全程闭环: goal_reached={metrics.get('goal_reached')}  |  实际路程={metrics.get('traveled_dist_m', 0):.1f} m  |  "
        f"爬升=+{metrics.get('climb_m', 0):.1f} m  |  耗时={metrics.get('wall_duration_s', 0)/60.0:.1f} min\n"
        f"在线感知与规划: live SAN={metrics.get('san_count', 0)} 帧 ({metrics.get('san_mean_ms', 0):.1f} ms)  |  "
        f"VLM={metrics.get('vlm_calls', 0)} 次  |  重规划={metrics.get('replans', 0)} 次  |  恢复={metrics.get('recoveries', 0)} 次\n"
        f"姿态安全包络: max_roll={metrics.get('max_roll_deg', 0):.1f}°  max_pitch={metrics.get('max_pitch_deg', 0):.1f}°  max_u={metrics.get('max_abs_u_m', 0):.2f} m\n"
        f"13 处隐患最小轮廓净距: {cl1}\n"
        f"                      {cl2}"
    )
    ax_txt.text(0.02, 0.52, summary, va="center", ha="left", fontsize=9.8,
                bbox=dict(boxstyle="round,pad=0.6", facecolor="#f8fafc", edgecolor="#cbd5e1", lw=1.2))
    fig.suptitle("LingTu + ROAM 阿尔卑斯草原山地与石子地 2.0 km 全程闭环实测分析", fontsize=14.0, fontweight="bold")
    fig.savefig(out_png)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Entry Point
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, default=WORK_DIR_DEFAULT)
    parser.add_argument("--artifact-dir", type=Path, default=ARTIFACT_DIR_DEFAULT)
    parser.add_argument("--san-url", type=str, default=os.environ.get("LINGTU_ROAM_SAN_URL", "http://127.0.0.1:18088"))
    parser.add_argument("--vlm-model", type=str, default=DEFAULT_ROAM_VLM_MODEL)
    parser.add_argument("--softmax-temp", type=float, default=0.15)
    parser.add_argument("--blender-exe", type=Path, default=DEFAULT_BLENDER_EXE)
    parser.add_argument("--samples", type=int, default=10)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--sanity-hard", action="store_true")
    parser.add_argument("--run-full", action="store_true")
    parser.add_argument("--render-only", action="store_true")
    args = parser.parse_args()

    args.work_dir.mkdir(parents=True, exist_ok=True)
    args.artifact_dir.mkdir(parents=True, exist_ok=True)
    shared_paths = _prepare_shared_assets(args.work_dir.parent / "alpine_2km_expedition" / "shared_assets")
    paths = _prepare_roam_alps_assets(args.work_dir, shared_paths)
    field = build_roam_alps_field(args.work_dir / "scene_roam_alps", paths)

    blender_client: BlenderPhotorealClient | None = None
    try:
        blender_client = BlenderPhotorealClient(args.blender_exe)
        if args.smoke:
            run_smoke(field, args.work_dir, args.san_url, args.vlm_model, args.softmax_temp, blender_client, samples=max(12, args.samples))
        if args.sanity_hard:
            for seg_start, seg_goal, seg_tag, req_hz in (
                (40.0, 165.0, "sanity_lake", "H01"),
                (1030.0, 1150.0, "sanity_cobble", "H07"),
                (1715.0, 1835.0, "sanity_sign", "H12"),
            ):
                m_seg = run_closed_loop(
                    field, args.work_dir, start_s=seg_start, goal_s=seg_goal, run_tag=seg_tag,
                    san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                    blender_client=blender_client, cycles_samples=2, save_bundle=False,
                )
                if not m_seg.get("goal_reached"):
                    raise RuntimeError(f"{seg_tag} failed to reach goal: {m_seg}")
                if m_seg.get("recoveries", 0) != 0 or m_seg.get("max_roll_deg", 99.0) >= 15.0 or m_seg.get("max_abs_u_m", 99.0) >= 3.1:
                    raise RuntimeError(f"{seg_tag} stability/corridor failed: {m_seg}")
                cl_hz = (m_seg.get("clearances_m") or {}).get(req_hz, -99.0)
                if cl_hz <= 0.0:
                    raise RuntimeError(f"{seg_tag} clearance on {req_hz} not positive: {m_seg}")
                print(f"[sanity_hard] {seg_tag} PASSED: {m_seg}", flush=True)
        if args.run_full:
            run_closed_loop(
                field, args.work_dir, goal_s=field.goal_s, run_tag="full_alps",
                san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                blender_client=blender_client, cycles_samples=2, save_bundle=True,
            )
        if args.render_only:
            render_expedition_visuals(
                field, args.work_dir / "full_alps_bundle.pkl", args.artifact_dir, blender_client,
                cycles_samples=args.samples, fps=18,
            )
    finally:
        if blender_client is not None:
            blender_client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
