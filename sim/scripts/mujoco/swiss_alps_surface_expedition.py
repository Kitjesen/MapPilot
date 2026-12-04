#!/usr/bin/env python3
"""SURFACE Swiss Alps ~2.0 km Mountain, Gravel & Cobble Expedition (Live Closed-Loop + Clean HUD).

Inspired by SURFACE (arXiv:2611.25215: Seealpsee + Zermatt Gornergrat field deployments), this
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
  python -u sim/scripts/mujoco/swiss_alps_surface_expedition.py --smoke
  python -u sim/scripts/mujoco/swiss_alps_surface_expedition.py --sanity-hard
  python -u sim/scripts/mujoco/swiss_alps_surface_expedition.py --run-full
  python -u sim/scripts/mujoco/swiss_alps_surface_expedition.py --render-only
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
from sim.scripts.mujoco.surface_sim_client import (  # noqa: E402
    DEFAULT_SURFACE_VLM_MODEL,
    SurfaceSanClient,
    SurfaceSanResult,
    SurfaceTerrainPipeline,
    SurfaceVlmConfig,
    SurfaceVlmLabeler,
)
from perception.terrain_semantics import (  # noqa: E402
    TERRAIN_SEMANTICS_FILENAME,
    TerrainSample,
    TerrainSemanticsPublisher,
    read_terrain_semantics_bin,
    write_terrain_semantics_bin,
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
from sim.scripts.mujoco.surface_live_acceptance import _puddle_lobe  # noqa: E402
from sim.scripts.mujoco.surface_multiscene_acceptance import (  # noqa: E402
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
from sim.scripts.mujoco.wilderness_surface_showcase import (  # noqa: E402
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
WORK_DIR_DEFAULT = ARTIFACT_DIR_DEFAULT / "scratch" / "surface_alpine_forks"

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

def _download_file(url: str, dst: Path, timeout_s: float = 25.0, *, min_bytes: int = 10_000) -> bool:
    if dst.exists() and dst.stat().st_size > min_bytes:
        return True
    dst.parent.mkdir(parents=True, exist_ok=True)
    tmp = dst.with_suffix(dst.suffix + ".part")
    req = urllib.request.Request(url, headers={"User-Agent": "LingTuSim/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp, tmp.open("wb") as fh:
            shutil.copyfileobj(resp, fh)
        if tmp.stat().st_size > min_bytes:
            tmp.replace(dst)
            return True
        tmp.unlink(missing_ok=True)
    except Exception as exc:
        print(f"[polyhaven] warning: failed {url}: {exc}", flush=True)
        tmp.unlink(missing_ok=True)
    return False


def _prepare_surface_alps_assets(cache_dir: Path, shared_paths: dict[str, Path]) -> dict[str, Path]:
    """Fetch CC0 PolyHaven 2K sunny alpine HDRI, meadow grass, cliff rock, limestone gravel & cobbles."""
    pbr_dir = cache_dir.parent / "surface_swiss_alps" / "polyhaven_2k"
    pbr_dir.mkdir(parents=True, exist_ok=True)
    hdr = {"User-Agent": "LingTuSim/1.0"}

    hdri_2k_cache = pbr_dir / "kloofendal_48d_partly_cloudy_puresky_hdri_2k.exr"
    spec_map: dict[str, dict[str, tuple[str, str, Path]]] = {
        "kloofendal_48d_partly_cloudy_puresky": {
            "hdri": ("4k", "exr", hdri_2k_cache if hdri_2k_cache.exists() else shared_paths["meadow_exr"]),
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
        "grass_ground": {
            "Diffuse": ("2k", "jpg", shared_paths["grass_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["grass_nor"]),
            "Rough": ("2k", "jpg", shared_paths["grass_rough"]),
        },
        "cliff_side": {
            "Diffuse": ("2k", "jpg", shared_paths["mountainside_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["mountainside_nor"]),
            "Rough": ("2k", "jpg", shared_paths["mountainside_arm"]),
        },
        "bark_brown_01": {
            "Diffuse": ("2k", "jpg", shared_paths["pine_bark_diff"]),
            "nor_gl": ("2k", "jpg", shared_paths["pine_bark_nor"]),
            "Rough": ("2k", "jpg", shared_paths["pine_bark_arm"]),
        },
        "brown_mud_03": {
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
        ("grass_ground", "Diffuse"): "grass_ground_diff",
        ("grass_ground", "nor_gl"): "grass_ground_nor",
        ("grass_ground", "Rough"): "grass_ground_rough",
        ("cliff_side", "Diffuse"): "cliff_side_diff",
        ("cliff_side", "nor_gl"): "cliff_side_nor",
        ("cliff_side", "Rough"): "cliff_side_rough",
        ("bark_brown_01", "Diffuse"): "bark_brown_diff",
        ("bark_brown_01", "nor_gl"): "bark_brown_nor",
        ("bark_brown_01", "Rough"): "bark_brown_rough",
        ("brown_mud_03", "Diffuse"): "mud_wet_diff",
        ("brown_mud_03", "nor_gl"): "mud_wet_nor",
        ("brown_mud_03", "Rough"): "mud_wet_rough",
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

    out["gltf_models"] = {}
    models_dir = cache_dir.parent / "surface_swiss_alps" / "polyhaven_models_1k"
    models_dir.mkdir(parents=True, exist_ok=True)
    gltf_ids = (
        "fir_sapling",
        "grass_medium_01",
        "grass_medium_02",
        "fern_02",
        "dandelion_01",
        "shrub_02",
        "shrub_03",
        "dead_tree_trunk",
        "boulder_01",
        "rock_moss_set_01",
        "rock_face_01",
        "stone_01",
    )
    for gid in gltf_ids:
        mdir = models_dir / gid
        gpath = mdir / f"{gid}.gltf"
        marker = mdir / ".complete"
        if marker.exists() and gpath.exists() and gpath.stat().st_size > 256:
            out["gltf_models"][gid] = str(gpath.resolve())
            continue
        try:
            req = urllib.request.Request(f"https://api.polyhaven.com/files/{gid}", headers=hdr)
            gmeta = json.loads(urllib.request.urlopen(req, timeout=20).read().decode())
            gentry = ((gmeta.get("gltf") or {}).get("1k") or {}).get("gltf") or {}
            gurl = gentry.get("url")
            if not gurl:
                continue
            ok_g = _download_file(gurl, gpath, timeout_s=45.0, min_bytes=256)
            if ok_g:
                all_inc_ok = True
                for rel_p, finfo in (gentry.get("include") or {}).items():
                    furl = finfo.get("url")
                    if furl and not _download_file(furl, mdir / rel_p, timeout_s=60.0, min_bytes=256):
                        all_inc_ok = False
                if all_inc_ok:
                    marker.write_text("ok\n", encoding="utf-8")
                    out["gltf_models"][gid] = str(gpath.resolve())
        except Exception as exc:
            print(f"[polyhaven] glTF warning for {gid}: {exc}", flush=True)

    print(f"[polyhaven] ready 2K CC0 PBR & {len(out['gltf_models'])} 1K glTF models at {pbr_dir}", flush=True)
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


@dataclass(frozen=True)
class AlpineFork:
    """Topological Y-fork where shorter Branch A suffers a sudden blockage and Branch B offers an alpine detour."""

    fork_id: str
    title_cn: str
    kind: str  # "flood" | "fallen_tree" | "landslide" | "washout"
    s_split: float
    s_merge: float
    u_peak: float
    ramp_m: float
    block_s: float
    block_half_su: tuple[float, float]
    block_depth_m: float
    block_poly_xy: np.ndarray

    def branch_u(self, s: np.ndarray | float) -> np.ndarray | float:
        rise = _smoothstep(self.s_split, self.s_split + self.ramp_m, s)
        fall = 1.0 - _smoothstep(self.s_merge - self.ramp_m, self.s_merge, s)
        return self.u_peak * rise * fall


class SurfaceAlpsRoute:
    """Organic 2.02 km Swiss Alps valley-to-ridge centerline, 4 Y-forks, elevation & hazard specs."""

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

        self.forks = self._build_forks()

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
            # Measure exact local extent across Branch A + any overlapping Branch B fork corridor.
            ov_forks = [fk for fk in self.forks if (fk.s_merge + 4.0) >= s0_r and (fk.s_split - 4.0) <= s1_r]
            max_lx, max_ly = 0.5 * float(np.linalg.norm(chord)), 11.5 + 0.5 * sag
            for ss in np.linspace(s0_r, s1_r, 21):
                px, py, _tx, _ty, nx, ny = self.pose_at_s(float(ss))
                u_probes = [-5.0, 0.0, 5.0]
                for fk in ov_forks:
                    ub = float(fk.branch_u(float(ss)))
                    if abs(ub) > 0.05:
                        u_probes.extend([ub - 4.5, ub, ub + 4.5])
                for uu in u_probes:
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
                half_y=max(16.0, max_ly + 3.5),
            ))

        self.hazards = self._build_hazards()

    def _build_forks(self) -> list[AlpineFork]:
        specs = (
            ("F1_Flood", "山溪突涨泥水淹道", "flood", 218.0, 282.0, +7.8, 13.0, 228.0, (3.10, 3.10), 0.048),
            ("F2_FallenTree", "林道倒伏巨型冷杉", "fallen_tree", 610.0, 675.0, -7.8, 13.0, 619.5, (1.85, 3.35), 0.04),
            ("F3_Landslide", "碎石坡山体塌方封路", "landslide", 1090.0, 1158.0, +7.4, 13.0, 1100.0, (2.15, 2.95), 0.03),
            ("F4_Washout", "冰融泥泞塌陷警示封路", "washout", 1715.0, 1782.0, -7.8, 13.0, 1725.0, (2.45, 2.95), 0.15),
        )
        out: list[AlpineFork] = []
        for fid, title, kind, s0, s1, upk, ramp, bs, hsu, depth in specs:
            px, py, tx, ty, _, _ = self.pose_at_s(bs)
            yaw = math.atan2(ty, tx)
            poly = _rot_contour_xy(px, py, hsu[0], hsu[1], yaw, organic=(kind in ("flood", "washout")))
            out.append(AlpineFork(
                fork_id=fid,
                title_cn=title,
                kind=kind,
                s_split=s0,
                s_merge=s1,
                u_peak=upk,
                ramp_m=ramp,
                block_s=bs,
                block_half_su=hsu,
                block_depth_m=depth,
                block_poly_xy=poly,
            ))
        return out

    def fork_branch_u_at(self, s: np.ndarray | float) -> tuple[np.ndarray, np.ndarray]:
        """Return `(in_fork_mask, signed_branch_b_u)` vectorized over all 4 Y-forks."""
        sa = np.asarray(s, dtype=np.float64)
        scalar = sa.ndim == 0
        s1d = sa.ravel()
        in_fk = np.zeros(len(s1d), dtype=bool)
        u_b = np.zeros(len(s1d), dtype=np.float64)
        for fk in self.forks:
            m = (s1d >= fk.s_split) & (s1d <= fk.s_merge)
            if np.any(m):
                in_fk[m] = True
                u_b[m] = fk.branch_u(s1d[m])
        if scalar:
            return in_fk[0], float(u_b[0])
        return in_fk.reshape(sa.shape), u_b.reshape(sa.shape)

    def nearest_trail_offset(self, s: np.ndarray | float, u: np.ndarray | float) -> np.ndarray | float:
        """Signed-free distance to nearest active gravel trail centerline (Branch A or Branch B)."""
        ua = np.asarray(u, dtype=np.float64)
        sa = np.asarray(s, dtype=np.float64)
        d = np.abs(ua)
        for fk in self.forks:
            m = (sa >= fk.s_split - 1.0) & (sa <= fk.s_merge + 1.0)
            if np.any(m):
                ub = fk.branch_u(np.where(m, sa, fk.s_split))
                d = np.where(m, np.minimum(d, np.abs(ua - ub)), d)
        return float(d) if (np.isscalar(s) and np.isscalar(u)) else d

    def _build_hazards(self) -> list[AlpineHazard]:
        # 11 mid-trail hazards placed to one side of trail (`±1.02 m` puddles / `±0.88 m` scree) leaving a dry gravel bypass lane.
        defs: tuple[tuple[Any, ...], ...] = (
            ("H01", "湖畔泥水洼", "puddle", 95.0, -1.02, (2.10, 0.94), (1.75, 0.78), 0.090, ()),
            ("H03", "湖尾湿滑泥塘", "puddle", 365.0, +1.02, (2.10, 0.94), (1.75, 0.78), 0.090, ()),
            ("H04", "林荫积水泥洼", "puddle", 525.0, -1.02, (2.15, 0.94), (1.80, 0.78), 0.092, ()),
            ("H05", "林道冲沟3D深坑", "pit", 745.0, +0.44, (1.38, 1.12), (1.14, 0.92), 0.48, ((-0.6, +0.55, 0.85, 1.1),)),
            ("H06", "石子坡滑坡乱石", "scree", 930.0, -1.02, (2.15, 0.94), (1.80, 0.78), 0.052, ((-1.1, -0.40, 0.62, 0.5), (-0.3, +0.15, 0.72, 1.4), (+0.5, -0.28, 0.68, 2.2), (+1.2, +0.22, 0.58, 0.9), (0.0, -0.65, 0.56, 2.8))),
            ("H07", "砾石坡真3D塌坑", "pit", 1015.0, +0.44, (1.38, 1.12), (1.14, 0.92), 0.48, ((+0.6, +0.55, 0.85, 1.7),)),
            ("H08", "草甸落石阻塞带", "rockfall", 1205.0, -0.82, (2.30, 1.15), (1.85, 0.95), 0.025, ((-1.0, +0.10, 1.00, 0.4), (+0.1, -0.32, 1.08, 1.5), (+1.0, -0.70, 0.84, 2.3))),
            ("H09", "冰湖前泥水坑", "puddle", 1355.0, +1.02, (2.10, 0.94), (1.75, 0.78), 0.090, ()),
            ("H10", "碎石路双辙水潭", "puddle", 1515.0, -1.02, (2.15, 0.94), (1.80, 0.78), 0.092, ()),
            ("H11", "高谷塌方砾石堆", "scree", 1615.0, +1.02, (2.15, 0.94), (1.80, 0.78), 0.052, ((-1.1, +0.42, 0.64, 1.1), (-0.3, -0.18, 0.70, 2.0), (+0.5, +0.26, 0.66, 0.4), (+1.2, -0.20, 0.58, 2.6), (0.0, +0.62, 0.56, 1.7))),
            ("H13", "山脊雪水泥泞区", "puddle", 1915.0, -1.02, (2.15, 0.94), (1.80, 0.78), 0.090, ()),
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
        include_sudden_hazards: bool = True,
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
        # Main Branch A gravel trail (`|u| ~ 1.35..1.85 m`) inside +/-3.65 m flat physical bed.
        in_path_A = 1.0 - _smoothstep(1.35, 1.85, abs_u - 0.22 * noise)
        in_flat_A = 1.0 - _smoothstep(3.30, 3.70, abs_u)

        # Dual Y-fork Branch B gravel detour & separating vegetated island.
        in_path_B = np.zeros_like(abs_u)
        in_flat_B = np.zeros_like(abs_u)
        island_mound = np.zeros_like(abs_u)
        d_nearest = abs_u.copy()
        for fk in self.forks:
            w_s = _smoothstep(fk.s_split - 1.5, fk.s_split + 2.5, s) * (1.0 - _smoothstep(fk.s_merge - 2.5, fk.s_merge + 1.5, s))
            if not np.any(w_s > 0.01):
                continue
            ub = fk.branch_u(s)
            abs_ub = np.abs(u - ub)
            pb = (1.0 - _smoothstep(1.30, 1.80, abs_ub - 0.20 * noise)) * w_s
            fb = (1.0 - _smoothstep(2.75, 3.30, abs_ub)) * w_s
            in_path_B = np.maximum(in_path_B, pb)
            in_flat_B = np.maximum(in_flat_B, fb)
            d_nearest = np.where(w_s > 0.15, np.minimum(d_nearest, abs_ub + 0.30 * (1.0 - w_s)), d_nearest)
            # Natural grassy separating island inside `[s_split + 11.5, s_merge - 11.5]` between Branch A and B.
            sgn = 1.0 if fk.u_peak > 0.0 else -1.0
            u_mid = 0.5 * ub
            hw_isl = np.maximum(0.0, 0.5 * np.abs(ub) - 2.05)
            w_isl_s = _smoothstep(fk.s_split + 10.5, fk.s_split + 14.0, s) * (1.0 - _smoothstep(fk.s_merge - 14.0, fk.s_merge - 10.5, s))
            e0_isl = 0.45 * hw_isl
            e1_isl = np.maximum(0.65, hw_isl)
            t_isl = np.clip((np.abs(u - u_mid) - e0_isl) / np.maximum(e1_isl - e0_isl, 1e-4), 0.0, 1.0)
            w_isl_u = 1.0 - (t_isl * t_isl * (3.0 - 2.0 * t_isl))
            # Gate strictly inside the inner corridor side (`u * sgn > 1.85` and `|u| < |ub| - 1.85`).
            side_ok = (u * sgn > 1.80) & (u * sgn < (np.abs(ub) - 1.80))
            island_mound = np.maximum(island_mound, np.where(side_ok, w_isl_s * w_isl_u * (hw_isl > 0.45), 0.0))

        in_path = np.maximum(in_path_A, in_path_B) * (1.0 - 0.92 * island_mound)
        in_flat = np.maximum(in_flat_A, in_flat_B)

        # Subtle natural Swiss track crown + dual wheel ruts (`|u| ~ 0.68 m`).
        rut = -0.012 * np.exp(-((abs_u - 0.68) ** 2) / 0.12) * in_path_A
        micro = (0.011 * in_path + 0.020 * np.maximum(0.0, in_flat - in_path)) * noise

        # Open rolling alpine meadow slopes outside nearest trail roadbed (`d_nearest > 3.65 m`).
        d_bank = np.maximum(0.0, d_nearest - 3.65)
        slope_gain = 0.08 + 0.14 * _smoothstep(1250.0, 1750.0, s)
        swell = 0.35 * np.sin(0.045 * xs + 0.030 * ys) * _smoothstep(4.5, 11.0, d_nearest)
        uphill_h = (slope_gain * (d_bank ** 1.04) + 0.26 * np.maximum(noise, 0.0) * _smoothstep(0.6, 5.0, d_bank)) * np.maximum(0.0, up_sign)
        down_h = (0.14 * (d_bank ** 1.04) - 0.16 * noise * _smoothstep(0.6, 5.0, d_bank)) * np.maximum(0.0, -up_sign)
        bank_z = uphill_h - down_h + swell + (0.38 + 0.09 * noise) * island_mound

        Z = zr + rut + micro + bank_z

        # Carve lakeside slopes & submerged lake beds cleanly outside active trail roadbed.
        d_l1 = np.hypot((xs - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (ys - LAKE_1_CENTER[1]) / LAKE_1_RADII[1])
        w_l1 = (1.0 - _smoothstep(0.86, 1.18, d_l1)) * _smoothstep(3.85, 6.8, d_nearest)
        Z = Z * (1.0 - w_l1) + np.minimum(Z, LAKE_1_Z - 3.0 + 0.30 * noise) * w_l1

        d_l2 = np.hypot((xs - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (ys - LAKE_2_CENTER[1]) / LAKE_2_RADII[1])
        w_l2 = (1.0 - _smoothstep(0.86, 1.18, d_l2)) * _smoothstep(3.85, 6.8, d_nearest)
        Z = Z * (1.0 - w_l2) + np.minimum(Z, LAKE_2_Z - 2.8 + 0.30 * noise) * w_l2

        # Carve static mid-trail hazards H01..H13 cleanly.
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

        # Carve sudden full-width Branch A fork blockages (omitted when baking static map.pcd).
        if include_sudden_hazards:
            for fk in self.forks:
                ds = s - fk.block_s
                du = u
                gate = (np.abs(ds) < 6.0) & (np.abs(du) < 4.5)
                if not np.any(gate):
                    continue
                ds_g, du_g = ds[gate], du[gate]
                hs, hu = fk.block_half_su
                nx_h, ny_h = ds_g / hs, du_g / hu
                if fk.kind in ("flood", "washout"):
                    d_norm = np.hypot(nx_h / 1.05, ny_h / 1.00) / _puddle_lobe(np.arctan2(-ny_h, nx_h))
                    dip = 1.0 - _smoothstep(0.58, 1.04, d_norm)
                    Z[gate] -= fk.block_depth_m * dip
                    halo_ext = 1.38 if fk.kind == "flood" else 1.24
                    halo = 1.0 - _smoothstep(0.92, halo_ext, d_norm)
                    wet_halo[gate] = np.maximum(wet_halo[gate], halo)
                    if fk.kind == "washout":
                        pit_core[gate] = np.maximum(pit_core[gate], 0.85 * (1.0 - _smoothstep(0.70, 1.05, d_norm)))
                elif fk.kind == "fallen_tree":
                    d_norm = np.hypot(nx_h, ny_h)
                    halo = 0.65 * (1.0 - _smoothstep(0.50, 1.10, d_norm))
                    wet_halo[gate] = np.maximum(wet_halo[gate], halo)
                elif fk.kind == "landslide":
                    d_norm = np.hypot(nx_h, ny_h)
                    env = 1.0 - _smoothstep(0.45, 1.08, d_norm)
                    scree_mask[gate] = np.maximum(scree_mask[gate], 0.90 * env)

        # Biome splat channels across 5 SURFACE environments:
        z_forest = _smoothstep(380.0, 445.0, s) * (1.0 - _smoothstep(795.0, 860.0, s))
        z_cobble = _smoothstep(935.0, 995.0, s) * (1.0 - _smoothstep(1220.0, 1280.0, s))
        z_talus = _smoothstep(1230.0, 1340.0, s)
        z_zermatt = _smoothstep(1640.0, 1720.0, s)

        shore_gravel = np.maximum(w_l1, w_l2)
        splat_r = np.clip(in_path * (1.0 - 0.32 * z_zermatt), 0.0, 1.0)
        bank_rock = _smoothstep(4.80, 9.50, d_nearest) * (0.04 + 0.52 * z_talus) * np.maximum(0.15, up_sign)
        splat_g = np.clip(np.maximum(np.maximum(scree_mask, bank_rock), 0.62 * z_zermatt * (1.0 - 0.75 * in_path)) + 0.40 * shore_gravel, 0.0, 1.0)
        splat_b = np.clip(wet_halo, 0.0, 1.0)
        cobble_shoulder = z_cobble * _smoothstep(1.25, 2.05, d_nearest) * (1.0 - _smoothstep(4.2, 6.8, d_nearest))
        cobble_track = z_cobble * 0.35 * in_path + 0.55 * scree_mask
        splat_a = np.clip(np.maximum(np.maximum(cobble_shoulder, cobble_track), 0.25 * z_zermatt * (1.0 - in_path)), 0.0, 1.0)

        det_r = np.clip(pit_core, 0.0, 1.0)
        det_g = np.clip(_smoothstep(1820.0, 1980.0, s) * _smoothstep(3.8, 5.4, d_nearest) * np.maximum(0.0, 0.35 + 0.85 * noise), 0.0, 0.32)
        det_b = np.clip(1.0 - 0.28 * np.exp(-((d_nearest - 0.78) ** 2) / 0.10) * in_path - 0.30 * pit_core, 0.45, 1.0)
        det_a = np.clip(z_forest * (_smoothstep(1.65, 2.75, d_nearest) + 0.25 * (1.0 - in_path)), 0.0, 0.92)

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


class SurfaceAlpsField:
    """Adapter exposing `.z_at`, `.hazards`, `.start_xy`, `.goal_xy` for MuJoCo + navd."""

    def __init__(self, route: SurfaceAlpsRoute, scene_dir: Path, paths: dict[str, Path]) -> None:
        self.scene_id = "surface_swiss_alps_2km"
        self.title_cn = "SURFACE 阿尔卑斯山地与石子地 2.0 km 穿越"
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
        self.max_speed_mps = 0.85
        self.timeout_s = 4500.0
        self.vlm_refresh_s = 22.0
        self.z_bounds = (-6.0, 80.0)

        self.xml_path: Path | None = None
        self.collider_points = np.zeros((0, 3), dtype=np.float32)
        self.sudden_collider_points = np.zeros((0, 3), dtype=np.float32)
        self.blender_spec: dict[str, Any] = {}
        self.minimap_base_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.minimap_bounds = (20.0, 675.0, 0.0, 645.0)
        self.map_albedo_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.map_bounds = (20.0, 675.0, 0.0, 645.0)

    def z_at(self, x: float, y: float) -> float:
        return self.route.z_at(x, y)

    def ground_at(self, x: float, y: float) -> float:
        return self.route.ground_at(x, y)


def _eval_alps_backdrop_z(route: SurfaceAlpsRoute, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Evaluate open Swiss Alpine valley, lakes, eroded mountain ridges & tangential corridor stitch."""
    slope_y = 0.042 * np.maximum(0.0, ys - 120.0) + 0.018 * np.maximum(0.0, xs - 160.0)
    west_rim = 0.30 * np.maximum(0.0, -35.0 - xs) ** 0.88
    south_wall = 0.28 * np.maximum(0.0, -75.0 - ys) ** 0.88
    north_ridge = 0.62 * np.maximum(0.0, ys - 740.0) ** 0.90
    east_ridge = 0.56 * np.maximum(0.0, xs - 760.0) ** 0.90

    # Domain-warped coordinates give organic sinuous glacial arêtes & hydraulic erosion gullies.
    wx_w = xs + 42.0 * np.sin(0.0046 * ys + 0.4) + 18.0 * np.cos(0.011 * xs - 0.007 * ys)
    wy_w = ys + 42.0 * np.cos(0.0044 * xs - 0.3) + 18.0 * np.sin(0.010 * xs + 0.008 * ys)

    def _pyramidal_peak(cx_p: float, cy_p: float, rx_p: float, ry_p: float, h_p: float, ang_off: float) -> np.ndarray:
        dx_p = (wx_w - cx_p) / rx_p
        dy_p = (wy_w - cy_p) / ry_p
        r_p = np.hypot(dx_p, dy_p)
        ang_p = np.arctan2(dy_p, dx_p)
        arete = 0.36 * (np.abs(np.cos(2.0 * (ang_p - ang_off))) ** 1.45)
        couloir = 0.14 * (np.abs(np.sin(5.0 * (ang_p - ang_off) + 2.4 * r_p)) ** 1.4) * _smoothstep(0.10, 0.85, r_p)
        env = np.maximum(0.0, 1.0 - r_p)
        return h_p * (env ** 1.32) * np.maximum(0.35, 1.0 + arete - couloir)

    north_matterhorn = _pyramidal_peak(115.0, 1135.0, 355.0, 315.0, 295.0, 0.25)
    east_matterhorn = _pyramidal_peak(1120.0, 175.0, 355.0, 315.0, 305.0, 0.40)
    glaciated_ene = _pyramidal_peak(1165.0, 575.0, 335.0, 295.0, 285.0, 0.15)
    summit_ne = _pyramidal_peak(935.0, 1065.0, 365.0, 325.0, 315.0, 0.35)
    west_shoulder = _pyramidal_peak(-220.0, 620.0, 300.0, 280.0, 165.0, 0.55)

    # 4-octave domain-warped ridged multifractal mountain relief.
    r1 = (1.0 - np.abs(np.sin(0.0064 * wx_w + 0.0049 * wy_w + 0.3))) ** 2.1
    r2 = (1.0 - np.abs(np.sin(0.0152 * wx_w - 0.0118 * wy_w + 1.2))) ** 2.1
    r3 = (1.0 - np.abs(np.sin(0.0320 * wx_w + 0.0255 * wy_w - 0.7))) ** 1.9
    r4 = (1.0 - np.abs(np.sin(0.0680 * wx_w - 0.0520 * wy_w + 2.1))) ** 1.7
    foothill_swell = 1.6 * np.sin(0.014 * xs + 0.011 * ys) * np.cos(0.019 * xs - 0.013 * ys)
    peaks_sum = north_matterhorn + east_matterhorn + glaciated_ene + summit_ne + west_shoulder
    raw_relief = slope_y + north_ridge + east_ridge + 0.42 * peaks_sum
    ridge_amp = 5.5 + 104.0 * _smoothstep(52.0, 210.0, raw_relief)
    ridge_detail = (0.44 * r1 + 0.28 * r2 + 0.18 * r3 + 0.10 * r4) * ridge_amp + foothill_swell

    z = slope_y + west_rim + south_wall + north_ridge + east_ridge + peaks_sum + ridge_detail

    # Tangentially stitch under the visual corridor mesh BEFORE carving lakes (zero outer trench lip).
    d_road_all = np.full_like(xs, 999.0)
    box_m = (xs >= 5.0) & (xs <= 700.0) & (ys >= -25.0) & (ys <= 670.0)
    if np.any(box_m):
        bx_s, by_s = xs[box_m], ys[box_m]
        s_b, u_b, d_road, _, _ = route.project_xy_to_su(bx_s, by_s)
        in_fk, _ = route.fork_branch_u_at(s_b)
        d_eff = np.where(in_fk, route.nearest_trail_offset(s_b, u_b), d_road)
        d_road_all[box_m] = d_eff
        z_cor_ref, _ = route.eval_terrain(bx_s, by_s)
        z_under = z_cor_ref - 0.18 * (1.0 - _smoothstep(8.0, 12.0, d_eff))
        w_cor = 1.0 - _smoothstep(12.0, 44.0, d_eff)
        z[box_m] = z[box_m] * (1.0 - w_cor) + z_under * w_cor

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
    route: SurfaceAlpsRoute,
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


def _write_swiss_chalet_objs(
    scene_dir: Path,
    cx: float,
    cy: float,
    z_base: float,
    yaw_rad: float,
    *,
    tag: str = "main",
    scale: float = 1.0,
) -> list[tuple[Path, str]]:
    """Build scenic Swiss Alpine chalet with stone foundation, timber cabin, deep eaves, chimney & windows."""
    scene_dir.mkdir(parents=True, exist_ok=True)
    stone_obj = scene_dir / f"alpine_chalet_{tag}_stone.obj"
    wall_obj = scene_dir / f"alpine_chalet_{tag}_walls.obj"
    roof_obj = scene_dir / f"alpine_chalet_{tag}_roof.obj"
    win_obj = scene_dir / f"alpine_chalet_{tag}_windows.obj"
    ca, sa = math.cos(yaw_rad), math.sin(yaw_rad)

    def _w(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        rx, ry = lx * scale, ly * scale
        return (cx + rx * ca - ry * sa, cy + rx * sa + ry * ca, z_base + lz * scale)

    def _emit_boxes(path_out: Path, hdr: str, box_specs: list[tuple[tuple[float, float, float], tuple[float, float, float]]]) -> None:
        v_all: list[tuple[float, float, float]] = []
        uv_all: list[tuple[float, float]] = []
        f_all: list[tuple[int, int, int, int]] = []
        for (bx0, by0, bz0), (bx1, by1, bz1) in box_specs:
            corners = [
                _w(bx0, by0, bz0), _w(bx1, by0, bz0), _w(bx1, by1, bz0), _w(bx0, by1, bz0),
                _w(bx0, by0, bz1), _w(bx1, by0, bz1), _w(bx1, by1, bz1), _w(bx0, by1, bz1),
            ]
            _append_box_mesh(v_all, uv_all, f_all, corners)
        ls = [f"# {hdr}\n"]
        ls.extend(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n" for v in v_all)
        ls.extend(f"vt {u:.2f} {vv:.2f}\n" for u, vv in uv_all)
        ls.append("vn 0 0 1\n")
        for iq, (a, b, c, d) in enumerate(f_all):
            u0 = (iq // 6) * 4 + 1
            ls.append(f"f {a}/{u0}/1 {b}/{u0+1}/1 {c}/{u0+2}/1 {d}/{u0+3}/1\n")
        path_out.write_text("".join(ls), encoding="utf-8")

    hx, hy, h_stone, h_eave, h_ridge = 3.55, 2.75, 1.05, 3.25, 5.25
    # Deep masonry plinth grounded `-2.2 m` beneath `z_base` + stone chimney rising through roof.
    _emit_boxes(
        stone_obj,
        f"Swiss chalet stone masonry {tag}",
        [
            ((-hx - 0.12, -hy - 0.12, -2.20), (+hx + 0.12, +hy + 0.12, h_stone)),
            ((1.15, -0.65, h_eave), (1.75, -0.05, h_ridge + 0.85)),
        ],
    )

    # Main larch timber cabin + upper balcony deck.
    w_verts = [
        _w(-hx, -hy, h_stone), _w(+hx, -hy, h_stone), _w(+hx, +hy, h_stone), _w(-hx, +hy, h_stone),
        _w(-hx, -hy, h_eave), _w(+hx, -hy, h_eave), _w(+hx, +hy, h_eave), _w(-hx, +hy, h_eave),
        _w(-hx, 0.0, h_ridge), _w(+hx, 0.0, h_ridge),
    ]
    w_lines = [f"# Swiss chalet timber walls {tag}\n"]
    w_lines.extend(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n" for v in w_verts)
    w_lines.extend(["vt 0 0\n", "vt 2 0\n", "vt 2 2\n", "vt 0 2\n", "vn 0 0 1\n"])
    for a, b, c, d in ((1, 2, 6, 5), (3, 4, 8, 7), (1, 4, 8, 5), (2, 3, 7, 6)):
        w_lines.append(f"f {a}/1/1 {b}/2/1 {c}/3/1 {d}/4/1\n")
    w_lines.append("f 5/1/1 8/2/1 9/3/1\nf 6/1/1 7/2/1 10/3/1\n")
    wall_obj.write_text("".join(w_lines), encoding="utf-8")

    # Deep overhanging Alpine pitched slate roof.
    rx, ry = 4.35, 3.65
    r_verts = [
        _w(-rx, -ry, h_eave - 0.48), _w(+rx, -ry, h_eave - 0.48),
        _w(+rx, 0.0, h_ridge + 0.14), _w(-rx, 0.0, h_ridge + 0.14),
        _w(-rx, +ry, h_eave - 0.48), _w(+rx, +ry, h_eave - 0.48),
        _w(-rx, -ry, h_eave - 0.24), _w(+rx, -ry, h_eave - 0.24),
        _w(+rx, 0.0, h_ridge + 0.36), _w(-rx, 0.0, h_ridge + 0.36),
        _w(-rx, +ry, h_eave - 0.24), _w(+rx, +ry, h_eave - 0.24),
    ]
    r_lines = [f"# Swiss chalet slate gable roof {tag}\n"]
    r_lines.extend(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n" for v in r_verts)
    r_lines.extend(["vt 0 0\n", "vt 2 0\n", "vt 2 2\n", "vt 0 2\n", "vn 0 0 1\n"])
    for a, b, c, d in (
        (7, 8, 9, 10), (10, 9, 12, 11), (1, 2, 3, 4), (4, 3, 6, 5),
        (1, 2, 8, 7), (5, 6, 12, 11), (1, 4, 10, 7), (4, 5, 11, 10), (2, 3, 9, 8), (3, 6, 12, 9),
    ):
        r_lines.append(f"f {a}/1/1 {b}/2/1 {c}/3/1 {d}/4/1\n")
    roof_obj.write_text("".join(r_lines), encoding="utf-8")

    # Warm window recesses on all facades so chalets look inhabited & crisp at mid/far distance.
    win_boxes = [
        ((-1.6, -hy - 0.04, 1.75), (-0.8, -hy + 0.04, 2.45)),
        ((+0.8, -hy - 0.04, 1.75), (+1.6, -hy + 0.04, 2.45)),
        ((-1.6, +hy - 0.04, 1.75), (-0.8, +hy + 0.04, 2.45)),
        ((+0.8, +hy - 0.04, 1.75), (+1.6, +hy + 0.04, 2.45)),
        ((-hx - 0.04, -0.45, 2.95), (-hx + 0.04, +0.45, 3.65)),
        ((+hx - 0.04, -0.45, 2.95), (+hx + 0.04, +0.45, 3.65)),
    ]
    _emit_boxes(win_obj, f"Swiss chalet warm windows {tag}", win_boxes)
    return [
        (stone_obj, "chalet_stone"),
        (wall_obj, "chalet_wood"),
        (roof_obj, "chalet_roof"),
        (win_obj, "chalet_window"),
    ]


def _write_danger_sign_assets(
    scene_dir: Path,
    sx: float,
    sy: float,
    sz: float,
    tx: float,
    ty: float,
    *,
    tag: str = "danger",
    title: str = "DANGER",
    subtitle: str = "TRAIL WASHOUT",
    accent_rgb: tuple[int, int, int] = (195, 22, 22),
) -> tuple[Path, Path, Path]:
    """Build crisp 3D Swiss mountain trail warning/closure sign facing approaching robot."""
    tex_p = scene_dir / f"{tag}_sign_tex.png"
    img = Image.new("RGB", (512, 384), (242, 240, 236))
    dr = ImageDraw.Draw(img)
    dr.rectangle((10, 10, 502, 374), outline=accent_rgb, width=16)
    tri = [(256, 36), (176, 178), (336, 178)]
    dr.polygon(tri, outline=accent_rgb, fill=(252, 248, 244))
    dr.line(tri + [tri[0]], fill=accent_rgb, width=16)
    dr.rectangle((248, 86, 264, 134), fill=(24, 24, 24))
    dr.ellipse((247, 144, 265, 162), fill=(24, 24, 24))
    font_big = _load_font(48 if len(title) > 7 else 56, bold=True)
    font_sub = _load_font(30, bold=True)
    dr.text((256, 235), title, fill=accent_rgb, font=font_big, anchor="mm")
    dr.text((256, 305), subtitle, fill=(28, 28, 28), font=font_sub, anchor="mm")
    img.save(tex_p)

    # Panel faces BACKWARD toward approaching robot (`-tx, -ty`) with upright readable UVs.
    hw, hh = 0.58, 0.42
    zc = sz + 1.02
    nx, ny = -ty, tx
    p_ll = (sx + hw * nx, sy + hw * ny, zc - hh)
    p_lr = (sx - hw * nx, sy - hw * ny, zc - hh)
    p_ur = (sx - hw * nx, sy - hw * ny, zc + hh)
    p_ul = (sx + hw * nx, sy + hw * ny, zc + hh)

    panel_obj = scene_dir / f"{tag}_sign_panel.obj"
    bx, by = 0.04 * tx, 0.04 * ty
    verts = [
        p_ll, p_lr, p_ur, p_ul,
        (p_ll[0] + bx, p_ll[1] + by, p_ll[2]),
        (p_lr[0] + bx, p_lr[1] + by, p_lr[2]),
        (p_ur[0] + bx, p_ur[1] + by, p_ur[2]),
        (p_ul[0] + bx, p_ul[1] + by, p_ul[2]),
    ]
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    plines = [f"# Swiss mountain {tag} sign board\n"]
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
    post_obj = scene_dir / f"{tag}_sign_posts.obj"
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


def _write_swiss_fork_signpost_assets(
    scene_dir: Path,
    fk: AlpineFork,
    route: SurfaceAlpsRoute,
) -> tuple[Path, Path, Path, tuple[float, float, float]]:
    """Build bright yellow Swiss Wanderweg fork signpost standing cleanly on the Y-split wedge."""
    s_pos = fk.s_split + 8.5
    px, py, tx, ty, nx, ny = route.pose_at_s(s_pos)
    u_sign = 0.50 * float(fk.branch_u(s_pos))
    sx = px + u_sign * nx
    sy = py + u_sign * ny
    sz = route.ground_at(sx, sy)

    tex_p = scene_dir / f"{fk.fork_id}_wanderweg_tex.png"
    img = Image.new("RGB", (512, 256), (242, 198, 22))
    dr = ImageDraw.Draw(img)
    dr.rectangle((6, 6, 506, 250), outline=(58, 38, 18), width=6)
    dr.line([(6, 128), (506, 128)], fill=(58, 38, 18), width=6)
    # Top band: Bergweg white-red-white tip pointing to open Branch B (`ALPINE TRAIL`).
    arrow_b = "<" if fk.u_peak > 0.0 else ">"
    arrow_a = ">" if fk.u_peak > 0.0 else "<"
    dr.rectangle((430, 14, 498, 120), fill=(242, 240, 236))
    dr.rectangle((430, 48, 498, 86), fill=(205, 28, 28))
    f_lbl = _load_font(34, bold=True)
    dr.text((222, 68), f"{arrow_b} ALPINE TRAIL", fill=(45, 28, 14), font=f_lbl, anchor="mm")
    dr.text((256, 190), f"DIRECT PATH {arrow_a}", fill=(45, 28, 14), font=f_lbl, anchor="mm")
    img.save(tex_p)

    # Wide Swiss signpost panel facing approaching robot (`-tx, -ty`).
    hw, hh = 0.48, 0.24
    zc = sz + 1.24
    p_ll = (sx + hw * nx, sy + hw * ny, zc - hh)
    p_lr = (sx - hw * nx, sy - hw * ny, zc - hh)
    p_ur = (sx - hw * nx, sy - hw * ny, zc + hh)
    p_ul = (sx + hw * nx, sy + hw * ny, zc + hh)
    panel_obj = scene_dir / f"{fk.fork_id}_wanderweg_panel.obj"
    bx, by = 0.035 * tx, 0.035 * ty
    verts = [
        p_ll, p_lr, p_ur, p_ul,
        (p_ll[0] + bx, p_ll[1] + by, p_ll[2]),
        (p_lr[0] + bx, p_lr[1] + by, p_lr[2]),
        (p_ur[0] + bx, p_ur[1] + by, p_ur[2]),
        (p_ul[0] + bx, p_ul[1] + by, p_ul[2]),
    ]
    uvs = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    plines = [f"# Swiss Wanderweg signpost {fk.fork_id}\n"]
    plines.extend(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n" for v in verts)
    plines.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in uvs)
    plines.extend([f"vn {-tx:.4f} {-ty:.4f} 0.0\n", f"vn {tx:.4f} {ty:.4f} 0.0\n"])
    plines.extend([
        "f 1/1/1 2/2/1 3/3/1 4/4/1\n",
        "f 6/1/2 5/2/2 8/3/2 7/4/2\n",
        "f 1/1/1 5/1/2 6/2/2 2/2/1\n",
        "f 4/4/1 3/3/1 7/3/2 8/4/2\n",
        "f 1/1/1 4/4/1 8/4/2 5/1/2\n",
        "f 2/2/1 6/2/2 7/3/2 3/3/1\n",
    ])
    panel_obj.write_text("".join(plines), encoding="utf-8")

    post_obj = scene_dir / f"{fk.fork_id}_wanderweg_post.obj"
    r = 0.042
    bx_p, by_p = sx + 0.055 * tx, sy + 0.055 * ty
    corners = [
        (bx_p - r * tx - r * nx, by_p - r * ty - r * ny, sz - 0.12),
        (bx_p + r * tx - r * nx, by_p + r * ty - r * ny, sz - 0.12),
        (bx_p + r * tx + r * nx, by_p + r * ty + r * ny, sz - 0.12),
        (bx_p - r * tx + r * nx, by_p - r * ty + r * ny, sz - 0.12),
        (bx_p - r * tx - r * nx, by_p - r * ty - r * ny, sz + 1.56),
        (bx_p + r * tx - r * nx, by_p + r * ty - r * ny, sz + 1.56),
        (bx_p + r * tx + r * nx, by_p + r * ty + r * ny, sz + 1.56),
        (bx_p - r * tx + r * nx, by_p - r * ty + r * ny, sz + 1.56),
    ]
    pv, puv, pf = [], [], []
    _append_box_mesh(pv, puv, pf, corners)
    pl2 = [f"# Wanderweg post {fk.fork_id}\n"]
    pl2.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in pv)
    pl2.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in puv)
    pl2.append("vn 0.0 0.0 1.0\n")
    for idx_q, (a, b, c, d) in enumerate(pf):
        u0 = (idx_q // 6) * 4 + 1
        pl2.append(f"f {a}/{u0}/1 {b}/{u0+1}/1 {c}/{u0+2}/1 {d}/{u0+3}/1\n")
    post_obj.write_text("".join(pl2), encoding="utf-8")
    return panel_obj, post_obj, tex_p, (sx, sy, sz)


def _write_fallen_tree_obj(
    scene_dir: Path,
    tag: str,
    cx: float,
    cy: float,
    z_g: float,
    yaw_rad: float,
    *,
    length_m: float = 6.6,
    r_base: float = 0.34,
    r_tip: float = 0.16,
) -> tuple[Path, Path]:
    """Build organic bowed fallen Norway spruce trunk + root spurs + needle bough clusters."""
    out_obj = scene_dir / f"{tag}_fallen_spruce.obj"
    needle_obj = scene_dir / f"{tag}_fallen_needles.obj"
    ca, sa = math.cos(yaw_rad), math.sin(yaw_rad)
    nx, ny = -sa, ca
    verts, uvs, norms, faces = [], [], [], []

    def _add_tapered_limb(
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float,
        n_rings: int = 10,
        n_sec: int = 14,
        *,
        bow_z: float = 0.0,
        root_flare: bool = False,
    ) -> None:
        v0 = np.asarray(p0, dtype=np.float64)
        ax = np.asarray(p1, dtype=np.float64) - v0
        L = max(float(np.linalg.norm(ax)), 1e-6)
        u_vec = ax / L
        ref = np.array([0.0, 0.0, 1.0]) if abs(u_vec[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        b1 = np.cross(u_vec, ref)
        b1 /= max(float(np.linalg.norm(b1)), 1e-6)
        b2 = np.cross(u_vec, b1)
        base_idx = len(verts) + 1
        for ir in range(n_rings + 1):
            t = ir / n_rings
            flare = (1.0 + 0.55 * math.exp(-t / 0.09)) if root_flare else 1.0
            rad = (r0 * (1.0 - t) + r1 * t) * flare
            c_pt = v0 + ax * t + np.array([0.0, 0.0, bow_z * math.sin(math.pi * t)])
            for j in range(n_sec + 1):
                ang = 2.0 * math.pi * j / n_sec
                n_vec = math.cos(ang) * b1 + math.sin(ang) * b2
                flute = 1.0 + 0.09 * math.sin(6.0 * ang + 4.5 * t) + 0.04 * math.cos(3.0 * ang - 7.0 * t)
                pt = c_pt + (rad * flute) * n_vec
                verts.append((float(pt[0]), float(pt[1]), float(pt[2])))
                uvs.append((t * 4.5, j / n_sec * 1.5))
                norms.append((float(n_vec[0]), float(n_vec[1]), float(n_vec[2])))
        stride = n_sec + 1
        for ir in range(n_rings):
            for j in range(n_sec):
                a = base_idx + ir * stride + j
                b = a + 1
                c = base_idx + (ir + 1) * stride + j + 1
                d = c - 1
                faces.append((a, b, c))
                faces.append((a, c, d))

    # Main gnarled trunk arched subtly across the trail with flared uprooted butt.
    half_l = 0.5 * length_m
    z_axis = z_g + 0.25
    _add_tapered_limb(
        (cx - half_l * ca, cy - half_l * sa, z_axis + 0.08),
        (cx + half_l * ca, cy + half_l * sa, z_axis - 0.05),
        r_base, r_tip, n_rings=24, n_sec=18, bow_z=0.10, root_flare=True,
    )
    # 4 gnarled uprooted root spurs flaring from base end (`-half_l`).
    rx0, ry0, rz0 = cx - (half_l - 0.12) * ca, cy - (half_l - 0.12) * sa, z_axis + 0.08
    for r_ang, r_len, r_dz in ((-2.3, 0.85, 0.32), (2.2, 0.78, 0.26), (-1.5, 0.68, -0.08), (1.4, 0.72, -0.05)):
        dir_x = math.cos(yaw_rad + r_ang)
        dir_y = math.sin(yaw_rad + r_ang)
        _add_tapered_limb((rx0, ry0, rz0), (rx0 + r_len * dir_x, ry0 + r_len * dir_y, rz0 + r_dz), 0.15, 0.035, n_rings=6, n_sec=10)

    # 8 organic broken branch limbs jutting naturally along upper trunk & crown end.
    stubs = (
        (-1.9, +0.28, +0.42, 0.95),
        (-1.1, -0.34, +0.22, 1.05),
        (-0.3, +0.36, +0.38, 1.15),
        (+0.5, -0.32, +0.44, 1.25),
        (+1.2, +0.38, +0.32, 1.35),
        (+1.8, -0.28, +0.52, 1.15),
        (+2.4, +0.30, +0.38, 1.10),
        (+2.9, -0.22, +0.28, 0.95),
    )
    n_verts, n_faces = [], []
    for s_idx, (dl, sgn_u, dz_s, blen) in enumerate(stubs):
        bx = cx + dl * ca
        by = cy + dl * sa
        bz = z_axis + 0.07 + 0.08 * math.sin(math.pi * (dl + half_l) / length_m)
        ax_d = 0.52 * ca + sgn_u * nx
        ay_d = 0.52 * sa + sgn_u * ny
        am = max(math.hypot(ax_d, ay_d), 1e-6)
        ex = bx + blen * (ax_d / am)
        ey = by + blen * (ay_d / am)
        ez = bz + dz_s
        _add_tapered_limb((bx, by, bz), (ex, ey, ez), 0.095, 0.025, n_rings=6, n_sec=9, bow_z=-0.04)

        # Attach feathered spruce needle chevron sprays on crown branches (`dl >= +0.5 m`).
        if dl >= 0.4:
            fx_dir, fy_dir = ax_d / am, ay_d / am
            fnx, fny = -fy_dir, fx_dir
            for frac in (0.45, 0.78):
                sx_n = bx + frac * blen * fx_dir
                sy_n = by + frac * blen * fy_dir
                sz_n = bz + frac * dz_s + 0.03
                f_l = 0.62 - 0.14 * frac
                f_w = 0.28
                b0 = len(n_verts) + 1
                n_verts.extend([
                    (sx_n, sy_n, sz_n + 0.02),
                    (sx_n + 0.55 * f_l * fx_dir + f_w * fnx, sy_n + 0.55 * f_l * fy_dir + f_w * fny, sz_n - 0.04),
                    (sx_n + f_l * fx_dir, sy_n + f_l * fy_dir, sz_n + 0.05),
                    (sx_n + 0.55 * f_l * fx_dir - f_w * fnx, sy_n + 0.55 * f_l * fy_dir - f_w * fny, sz_n - 0.04),
                ])
                n_faces.extend([(b0, b0 + 1, b0 + 2), (b0, b0 + 2, b0 + 3)])

    lines = [f"# Fallen spruce tree {tag}\n"]
    lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.3f} {v:.3f}\n" for u, v in uvs)
    lines.extend(f"vn {nx_v:.4f} {ny_v:.4f} {nz_v:.4f}\n" for nx_v, ny_v, nz_v in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")

    n_lines = [f"# Fallen spruce needles {tag}\n", "vn 0 0 1\n"]
    n_lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in n_verts)
    n_lines.extend(f"f {a}//1 {b}//1 {c}//1\n" for a, b, c in n_faces)
    needle_obj.write_text("".join(n_lines), encoding="utf-8")
    return out_obj, needle_obj


def _write_barricade_assets(
    scene_dir: Path,
    tag: str,
    cx: float,
    cy: float,
    z_g: float,
    tx: float,
    ty: float,
    *,
    width_m: float = 2.55,
) -> tuple[Path, Path, Path]:
    """Build crisp orange-white diagonal striped alpine trail closure barricade + timber legs."""
    tex_p = scene_dir / f"{tag}_barricade_tex.png"
    if not tex_p.is_file():
        img = Image.new("RGB", (512, 128), (242, 240, 234))
        dr = ImageDraw.Draw(img)
        for sx_p in range(-128, 640, 72):
            dr.polygon([(sx_p, 128), (sx_p + 36, 128), (sx_p + 100, 0), (sx_p + 64, 0)], fill=(232, 82, 18))
        dr.rectangle((0, 0, 511, 127), outline=(38, 38, 38), width=4)
        img.save(tex_p)

    nx, ny = -ty, tx
    hw = 0.5 * width_m
    board_obj = scene_dir / f"{tag}_barricade_boards.obj"
    bv, buv, bf = [], [], []
    # Two striped horizontal rails facing approaching robot (`-tx, -ty`) with crisp width=U, height=V mapping.
    for zc in (z_g + 0.50, z_g + 0.90):
        hh, hd = 0.11, 0.028
        f_ll = (cx + hw * nx - hd * tx, cy + hw * ny - hd * ty, zc - hh)
        f_lr = (cx - hw * nx - hd * tx, cy - hw * ny - hd * ty, zc - hh)
        f_ur = (cx - hw * nx - hd * tx, cy - hw * ny - hd * ty, zc + hh)
        f_ul = (cx + hw * nx - hd * tx, cy + hw * ny - hd * ty, zc + hh)
        b_ll = (f_ll[0] + 2 * hd * tx, f_ll[1] + 2 * hd * ty, f_ll[2])
        b_lr = (f_lr[0] + 2 * hd * tx, f_lr[1] + 2 * hd * ty, f_lr[2])
        b_ur = (f_ur[0] + 2 * hd * tx, f_ur[1] + 2 * hd * ty, f_ur[2])
        b_ul = (f_ul[0] + 2 * hd * tx, f_ul[1] + 2 * hd * ty, f_ul[2])
        b0 = len(bv) + 1
        bv.extend([f_ll, f_lr, f_ur, f_ul, b_ll, b_lr, b_ur, b_ul])
        bf.extend([
            (b0 + 0, b0 + 1, b0 + 2, b0 + 3),
            (b0 + 5, b0 + 4, b0 + 7, b0 + 6),
            (b0 + 0, b0 + 4, b0 + 5, b0 + 1),
            (b0 + 3, b0 + 2, b0 + 6, b0 + 7),
            (b0 + 0, b0 + 3, b0 + 7, b0 + 4),
            (b0 + 1, b0 + 5, b0 + 6, b0 + 2),
        ])
    del buv
    b_lines = [f"# Striped barricade boards {tag}\n"]
    b_lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in bv)
    b_lines.extend(["vt 0.00 0.00\n", "vt 1.00 0.00\n", "vt 1.00 1.00\n", "vt 0.00 1.00\n", "vn 0.0 0.0 1.0\n"])
    for a, b, c, d in bf:
        b_lines.append(f"f {a}/1/1 {b}/2/1 {c}/3/1 {d}/4/1\n")
    board_obj.write_text("".join(b_lines), encoding="utf-8")

    legs_obj = scene_dir / f"{tag}_barricade_legs.obj"
    lv, luv, lf = [], [], []
    for side_u in (-hw + 0.18, +hw - 0.18):
        for sgn_t in (-1.0, +1.0):
            lx = cx + side_u * nx
            ly = cy + side_u * ny
            foot_off = 0.24 * sgn_t
            top_off = 0.02 * sgn_t
            r = 0.032
            pts_b = [
                (lx + (foot_off - r) * tx - r * nx, ly + (foot_off - r) * ty - r * ny, z_g - 0.08),
                (lx + (foot_off + r) * tx - r * nx, ly + (foot_off + r) * ty - r * ny, z_g - 0.08),
                (lx + (foot_off + r) * tx + r * nx, ly + (foot_off + r) * ty + r * ny, z_g - 0.08),
                (lx + (foot_off - r) * tx + r * nx, ly + (foot_off - r) * ty + r * ny, z_g - 0.08),
            ]
            pts_t = [
                (lx + (top_off - r) * tx - r * nx, ly + (top_off - r) * ty - r * ny, z_g + 1.08),
                (lx + (top_off + r) * tx - r * nx, ly + (top_off + r) * ty - r * ny, z_g + 1.08),
                (lx + (top_off + r) * tx + r * nx, ly + (top_off + r) * ty + r * ny, z_g + 1.08),
                (lx + (top_off - r) * tx + r * nx, ly + (top_off - r) * ty + r * ny, z_g + 1.08),
            ]
            _append_box_mesh(lv, luv, lf, pts_b + pts_t)
    llines = [f"# Barricade timber legs {tag}\n"]
    llines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in lv)
    llines.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in luv)
    llines.append("vn 0.0 0.0 1.0\n")
    for idx_q, (a, b, c, d) in enumerate(lf):
        u0 = (idx_q // 6) * 4 + 1
        llines.append(f"f {a}/{u0}/1 {b}/{u0+1}/1 {c}/{u0+2}/1 {d}/{u0+3}/1\n")
    legs_obj.write_text("".join(llines), encoding="utf-8")
    return board_obj, legs_obj, tex_p


def _write_stone_cairn_obj(scene_dir: Path, tag: str, cx: float, cy: float, z_g: float, seed: int) -> Path:
    """Build traditional Swiss alpine trail cairn (4 tapering stacked angular stones)."""
    out_obj = scene_dir / f"{tag}_cairn.obj"
    rng = np.random.default_rng(seed)
    verts, uvs, norms, faces = [], [], [], []
    z_cur = z_g - 0.05
    for tier, (rx, ry, rz) in enumerate(((0.40, 0.36, 0.24), (0.31, 0.28, 0.20), (0.22, 0.20, 0.16), (0.14, 0.13, 0.13))):
        ox = float(rng.uniform(-0.03, 0.03))
        oy = float(rng.uniform(-0.03, 0.03))
        rings, sectors = 7, 10
        base_idx = len(verts) + 1
        ph = float(rng.uniform(0.0, 2.0 * math.pi))
        for i in range(rings + 1):
            phi = (i / rings) * math.pi
            for j in range(sectors + 1):
                theta = (j / sectors) * 2.0 * math.pi
                sx = math.sin(phi) * math.cos(theta)
                sy = math.sin(phi) * math.sin(theta)
                sz = math.cos(phi)
                fac = 1.0 + 0.16 * math.sin(3.0 * theta + ph) * math.cos(2.0 * phi)
                verts.append((cx + ox + rx * sx * fac, cy + oy + ry * sy * fac, z_cur + rz * (0.5 + 0.5 * sz)))
                uvs.append((j / sectors, i / rings))
                norms.append((sx, sy, sz))
        stride = sectors + 1
        for i in range(rings):
            for j in range(sectors):
                a = base_idx + i * stride + j
                b = a + 1
                c = base_idx + (i + 1) * stride + j + 1
                d = c - 1
                faces.extend([(a, b, c), (a, c, d)])
        z_cur += rz * 0.78
    lines = [f"# Swiss alpine cairn {tag}\n"]
    lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.2f} {v:.2f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.3f} {ny:.3f} {nz:.3f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")
    return out_obj


def _write_puddle_disc_obj(
    out_obj: Path,
    route: SurfaceAlpsRoute,
    cx: float,
    cy: float,
    hs: float,
    hu: float,
    yaw_rad: float,
    *,
    is_pit: bool = False,
    z_sink: float = 0.014,
) -> None:
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    ct, st = math.cos(yaw_rad), math.sin(yaw_rad)
    rim_zs = []
    for ds_r, du_r in ((-1.12 * hs, 0.0), (1.12 * hs, 0.0), (0.0, -1.12 * hu), (0.0, 1.12 * hu)):
        rim_zs.append(route.ground_at(cx + ct * ds_r - st * du_r, cy + st * ds_r + ct * du_r))
    z_c = 0.25 * sum(rim_zs) - (0.16 if is_pit else z_sink)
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


def _write_rotated_puddle_water_obj(out_obj: Path, route: SurfaceAlpsRoute, hz: AlpineHazard) -> None:
    _write_puddle_disc_obj(
        out_obj, route, hz.center_xy[0], hz.center_xy[1], hz.half_su[0], hz.half_su[1], hz.yaw_rad,
        is_pit=(hz.kind == "pit"),
    )


def _build_topdown_alps_raster(
    route: SurfaceAlpsRoute,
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
    field: SurfaceAlpsField,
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
    for fk in field.route.forks:
        sf = np.linspace(fk.s_split, fk.s_merge, 48)
        pxf = np.interp(sf, field.route.s_tab, field.route.xy_tab[:, 0]) + fk.branch_u(sf) * np.interp(sf, field.route.s_tab, field.route.n_tab[:, 0])
        pyf = np.interp(sf, field.route.s_tab, field.route.xy_tab[:, 1]) + fk.branch_u(sf) * np.interp(sf, field.route.s_tab, field.route.n_tab[:, 1])
        cv2.polylines(bgr, [_w2px(np.column_stack([pxf, pyf]))], False, (235, 235, 235), 1, cv2.LINE_AA)
        b_pt = field.route.pose_at_s(fk.block_s)[:2]
        cv2.circle(bgr, tuple(_w2px(np.asarray([b_pt]))[0]), 4, (0, 145, 255), -1, cv2.LINE_AA)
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
    route: SurfaceAlpsRoute,
    paths: dict[str, Path],
) -> tuple[Path, Path, dict[str, list[Any]], list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]]]:
    # 1) Corridor `.npz` (`0.20 m` dense around craters/puddles/forks, `0.36 m` features, `1.15 m` straights) with seamless outer-skirt stitch.
    s_pts: list[float] = []
    s_cur = -4.0
    while s_cur <= route.s_total + 4.0:
        s_pts.append(s_cur)
        near_crater = any(hz.kind in ("puddle", "pit") and abs(s_cur - hz.s_center) <= 4.5 for hz in route.hazards) or any(
            abs(s_cur - fk.block_s) <= 5.5 for fk in route.forks
        )
        near_feat = any(abs(s_cur - hz.s_center) <= 7.0 for hz in route.hazards) or any(
            (fk.s_split - 3.0) <= s_cur <= (fk.s_merge + 3.0) for fk in route.forks
        )
        s_cur += 0.22 if near_crater else (0.36 if near_feat else 1.15)
    s_arr = np.asarray(s_pts, dtype=np.float64)
    u_arr = np.array([
        -17.0, -14.5, -12.2, -10.5, -9.2, -8.3, -7.8, -7.1, -6.3, -5.5, -4.7, -3.9, -3.3, -2.75,
        -2.25, -1.85, -1.45, -1.10, -0.78, -0.48, -0.24, 0.0,
        0.24, 0.48, 0.78, 1.10, 1.45, 1.85, 2.25, 2.75, 3.3, 3.9, 4.7, 5.5, 6.3, 7.1, 7.8, 8.3, 9.2, 10.5, 12.2, 14.5, 17.0,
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

    # Smoothly tuck ONLY non-navigable outer skirts (`d_nearest > 9.5 m` & extreme s caps) into backdrop elevation.
    s_grid = np.broadcast_to(s_arr[:, None], (nr, nc))
    u_grid = np.broadcast_to(u_arr[None, :], (nr, nc))
    d_cor_eff = route.nearest_trail_offset(s_grid, u_grid)
    z_bd_cor = _eval_alps_backdrop_z(route, WX.ravel(), WY.ravel()).reshape(nr, nc)
    w_tuck = _smoothstep(9.5, 16.5, d_cor_eff)
    end_tuck = np.maximum(1.0 - _smoothstep(-1.5, 0.2, s_grid), _smoothstep(route.s_total - 0.2, route.s_total + 1.5, s_grid))
    w_skirt = np.maximum(w_tuck, end_tuck * _smoothstep(3.8, 7.5, d_cor_eff))
    Z_cor = Z_cor * (1.0 - w_skirt) + (z_bd_cor - 0.14) * w_skirt
    Z_cor[0, :] -= 0.35
    Z_cor[-1, :] -= 0.35

    verts = np.column_stack([WX.ravel(), WY.ravel(), Z_cor.ravel()]).astype(np.float32)
    idx_grid = np.arange(nr * nc, dtype=np.int32).reshape(nr, nc)
    faces = np.column_stack([
        idx_grid[:-1, :-1].ravel(), idx_grid[:-1, 1:].ravel(), idx_grid[1:, 1:].ravel(), idx_grid[1:, :-1].ravel(),
    ]).astype(np.int32)

    splat_rgba = np.column_stack([m_cor["splat_r"], m_cor["splat_g"], m_cor["splat_b"], m_cor["splat_a"]]).astype(np.float32)
    detail_rgba = np.column_stack([m_cor["det_r"], m_cor["det_g"], m_cor["det_b"], m_cor["det_a"]]).astype(np.float32)
    corridor_npz = scene_dir / "surface_alps_corridor.npz"
    np.savez(corridor_npz, verts=verts, faces=faces, splat_rgba=splat_rgba, detail_rgba=detail_rgba)

    # 2) High-resolution 385x365 Swiss Alps valley & sculpted mountain peaks (`-600..1360 x -480..1250`).
    bx_w = 20.0 - 620.0 * (np.linspace(1.0, 0.0, 90, endpoint=False) ** 2.0)
    bx_m = np.linspace(20.0, 675.0, 205)
    bx_e = 675.0 + 685.0 * (np.linspace(0.0, 1.0, 91)[1:] ** 1.9)
    bxs = np.concatenate([bx_w, bx_m, bx_e])

    by_s = -10.0 - 470.0 * (np.linspace(1.0, 0.0, 85, endpoint=False) ** 2.0)
    by_m = np.linspace(-10.0, 650.0, 195)
    by_n = 650.0 + 600.0 * (np.linspace(0.0, 1.0, 86)[1:] ** 1.9)
    bys = np.concatenate([by_s, by_m, by_n])

    BXX, BYY = np.meshgrid(bxs, bys)
    BZZ = _eval_alps_backdrop_z(route, BXX, BYY)
    b_verts = np.column_stack([BXX.ravel(), BYY.ravel(), BZZ.ravel()]).astype(np.float32)
    b_idx = np.arange(BXX.size, dtype=np.int32).reshape(BXX.shape)
    b_faces = np.column_stack([
        b_idx[:-1, :-1].ravel(), b_idx[:-1, 1:].ravel(), b_idx[1:, 1:].ravel(), b_idx[1:, :-1].ravel(),
    ]).astype(np.int32)
    backdrop_npz = scene_dir / "surface_alps_backdrop.npz"
    np.savez(backdrop_npz, verts=b_verts, faces=b_faces)

    # 3) Twin lakes, pasture fences, 4 alpine chalets, Wanderweg signposts, stone cairns & fork props.
    l1_obj = scene_dir / "lake_seealpsee.obj"
    l2_obj = scene_dir / "lake_tarn.obj"
    _write_lake_sheet_obj(l1_obj, LAKE_1_CENTER[0], LAKE_1_CENTER[1], LAKE_1_RADII[0], LAKE_1_RADII[1], LAKE_1_Z)
    _write_lake_sheet_obj(l2_obj, LAKE_2_CENTER[0], LAKE_2_CENTER[1], LAKE_2_RADII[0], LAKE_2_RADII[1], LAKE_2_Z)

    fence_1_obj = scene_dir / "pasture_fence_zone1.obj"
    fence_3_obj = scene_dir / "pasture_fence_zone3.obj"
    fence_4_obj = scene_dir / "pasture_fence_zone4.obj"
    _write_pasture_fence_obj(fence_1_obj, route, 38.0, 204.0, +5.8, step_m=3.2)
    _write_pasture_fence_obj(fence_3_obj, route, 845.0, 1040.0, -6.0, step_m=3.2)
    _write_pasture_fence_obj(fence_4_obj, route, 1265.0, 1342.0, -6.0, step_m=3.2)

    extra_meshes: list[dict[str, Any]] = [
        {"obj": str(l1_obj.resolve()), "mat": "alpine_lake", "shadow": False},
        {"obj": str(l2_obj.resolve()), "mat": "alpine_lake", "shadow": False},
        {"obj": str(fence_1_obj.resolve()), "mat": "timber", "shadow": True},
        {"obj": str(fence_3_obj.resolve()), "mat": "timber", "shadow": True},
        {"obj": str(fence_4_obj.resolve()), "mat": "timber", "shadow": True},
    ]

    chalet_specs = (
        ("ch1", 255.0, 165.0, -0.35, 1.08),
        ("ch2", 345.0, 192.0, +0.24, 0.94),
        ("ch3", 122.0, 178.0, -0.18, 0.88),
        ("ch4", 448.0, 446.0, -2.55, 1.00),
    )
    for ctag, cx_c, cy_c, cyaw_c, csc_c in chalet_specs:
        s_chk, u_chk, d_chk, _, _ = route.project_xy_to_su(cx_c, cy_c)
        d_nt_c = float(route.nearest_trail_offset(float(s_chk[0]), float(u_chk[0])))
        d_lk1 = math.hypot((cx_c - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (cy_c - LAKE_1_CENTER[1]) / LAKE_1_RADII[1])
        d_lk2 = math.hypot((cx_c - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (cy_c - LAKE_2_CENTER[1]) / LAKE_2_RADII[1])
        if min(d_nt_c, float(d_chk[0])) < 18.0 or d_lk1 < 1.20 or d_lk2 < 1.20:
            continue
        cz_c = float(_eval_alps_backdrop_z(route, np.array([cx_c]), np.array([cy_c]))[0])
        for obj_p, mat_k in _write_swiss_chalet_objs(scene_dir, cx_c, cy_c, cz_c, cyaw_c, tag=ctag, scale=csc_c):
            extra_meshes.append({"obj": str(obj_p.resolve()), "mat": mat_k, "shadow": mat_k != "chalet_window"})

    # Yellow Swiss hiking Wanderweg fork signposts at all 4 fork Y-wedges.
    for fk in route.forks:
        sp_panel, sp_post, sp_tex, _ = _write_swiss_fork_signpost_assets(scene_dir, fk, route)
        extra_meshes.append({"obj": str(sp_panel.resolve()), "mat": "textured_sign", "tex": str(sp_tex.resolve()), "shadow": True})
        extra_meshes.append({"obj": str(sp_post.resolve()), "mat": "timber", "shadow": True})

    # Rustic stacked stone cairns beside Zone 3 & Zone 5 alpine trails (`|u| = 4.2 m`).
    for idx_c, (sc_c, uc_c) in enumerate(((910.0, +4.2), (1060.0, -4.2), (1680.0, +4.2), (1840.0, -4.2))):
        px_c, py_c, _, _, nx_c, ny_c = route.pose_at_s(sc_c)
        cx_w, cy_w = px_c + uc_c * nx_c, py_c + uc_c * ny_c
        cairn_obj = _write_stone_cairn_obj(scene_dir, f"cairn_{idx_c}", cx_w, cy_w, route.ground_at(cx_w, cy_w), seed=510 + idx_c * 17)
        extra_meshes.append({"obj": str(cairn_obj.resolve()), "mat": "stone_cairn", "shadow": True})

    # Sudden Branch A closure props: F1 twin flood barricades+sign, F2 giant fallen spruce, F3 twin landslide barricades+sign, F4 twin washout barricades+DANGER sign.
    f1 = route.forks[0]
    p1x, p1y, t1x, t1y, n1x, n1y = route.pose_at_s(f1.block_s - 2.0)
    for b_idx, u_off in enumerate((-1.45, +1.45)):
        bx1, by1 = p1x + u_off * n1x, p1y + u_off * n1y
        b1_board, b1_legs, b1_tex = _write_barricade_assets(scene_dir, f"f1_{b_idx}", bx1, by1, route.ground_at(bx1, by1), t1x, t1y, width_m=2.60)
        extra_meshes.append({"obj": str(b1_board.resolve()), "mat": "textured_barricade", "tex": str(b1_tex.resolve()), "shadow": True})
        extra_meshes.append({"obj": str(b1_legs.resolve()), "mat": "timber", "shadow": True})
    s1x, s1y = p1x - 0.35 * t1x, p1y - 0.35 * t1y
    s1_p, s1_post, s1_tex = _write_danger_sign_assets(
        scene_dir, s1x, s1y, route.ground_at(s1x, s1y),
        t1x, t1y, tag="f1_flood", title="TRAIL CLOSED", subtitle="FLOODED AHEAD", accent_rgb=(210, 52, 24),
    )
    extra_meshes.append({"obj": str(s1_p.resolve()), "mat": "textured_sign", "tex": str(s1_tex.resolve()), "shadow": True})
    extra_meshes.append({"obj": str(s1_post.resolve()), "mat": "bark", "shadow": True})

    gltf_models = paths.get("gltf_models") or {}
    gltf_instances: list[list[Any]] = []

    f2 = route.forks[1]
    p2x, p2y, t2x, t2y, _, _ = route.pose_at_s(f2.block_s)
    f2_yaw = math.atan2(t2y, t2x) + math.pi * 0.5 + 0.12
    if "dead_tree_trunk" in gltf_models:
        gltf_instances.append([
            "dead_tree_trunk", p2x, p2y, route.ground_at(p2x, p2y) - 0.04,
            0.0, 0.02, f2_yaw, 2.45, 1.55, 1.55,
        ])
    else:
        log_obj, _ = _write_fallen_tree_obj(scene_dir, "f2", p2x, p2y, route.ground_at(p2x, p2y), f2_yaw, length_m=7.4)
        extra_meshes.append({"obj": str(log_obj.resolve()), "mat": "fallen_spruce", "shadow": True})

    f3 = route.forks[2]
    p3x, p3y, t3x, t3y, n3x, n3y = route.pose_at_s(f3.block_s - 2.0)
    for b_idx, u_off in enumerate((-1.40, +1.40)):
        bx3, by3 = p3x + u_off * n3x, p3y + u_off * n3y
        b3_board, b3_legs, b3_tex = _write_barricade_assets(scene_dir, f"f3_{b_idx}", bx3, by3, route.ground_at(bx3, by3), t3x, t3y, width_m=2.55)
        extra_meshes.append({"obj": str(b3_board.resolve()), "mat": "textured_barricade", "tex": str(b3_tex.resolve()), "shadow": True})
        extra_meshes.append({"obj": str(b3_legs.resolve()), "mat": "timber", "shadow": True})
    s3x, s3y = p3x - 0.35 * t3x, p3y - 0.35 * t3y
    s3_p, s3_post, s3_tex = _write_danger_sign_assets(
        scene_dir, s3x, s3y, route.ground_at(s3x, s3y),
        t3x, t3y, tag="f3_landslide", title="TRAIL CLOSED", subtitle="LANDSLIDE AHEAD", accent_rgb=(215, 78, 12),
    )
    extra_meshes.append({"obj": str(s3_p.resolve()), "mat": "textured_sign", "tex": str(s3_tex.resolve()), "shadow": True})
    extra_meshes.append({"obj": str(s3_post.resolve()), "mat": "bark", "shadow": True})

    f4 = route.forks[3]
    p4x, p4y, t4x, t4y, n4x, n4y = route.pose_at_s(f4.block_s - 2.2)
    for b_idx, u_off in enumerate((-1.55, +1.55)):
        bx4, by4 = p4x + u_off * n4x, p4y + u_off * n4y
        b4_board, b4_legs, b4_tex = _write_barricade_assets(scene_dir, f"f4_{b_idx}", bx4, by4, route.ground_at(bx4, by4), t4x, t4y, width_m=2.60)
        extra_meshes.append({"obj": str(b4_board.resolve()), "mat": "textured_barricade", "tex": str(b4_tex.resolve()), "shadow": True})
        extra_meshes.append({"obj": str(b4_legs.resolve()), "mat": "timber", "shadow": True})
    s4x, s4y = p4x - 0.35 * t4x, p4y - 0.35 * t4y
    s4_p, s4_post, s4_tex = _write_danger_sign_assets(
        scene_dir, s4x, s4y, route.ground_at(s4x, s4y),
        t4x, t4y, tag="f4_washout", title="DANGER", subtitle="TRAIL WASHOUT", accent_rgb=(195, 22, 22),
    )
    extra_meshes.append({"obj": str(s4_p.resolve()), "mat": "textured_sign", "tex": str(s4_tex.resolve()), "shadow": True})
    extra_meshes.append({"obj": str(s4_post.resolve()), "mat": "bark", "shadow": True})

    # 4) Rich multi-species forests (pine + Norway spruce + golden alpine larch + shrubs), crags & boulders.
    rng = np.random.default_rng(2611)
    trees: list[dict[str, Any]] = []
    extra_props: list[dict[str, Any]] = []

    has_shrub_gltf = "shrub_02" in gltf_models or "shrub_03" in gltf_models

    def _pick_shrub_kind() -> tuple[str, float, float]:
        if has_shrub_gltf:
            if ("shrub_02" in gltf_models and rng.random() < 0.50) or ("shrub_03" not in gltf_models):
                return "shrub_02", float(rng.uniform(0.58, 0.95)), -0.05
            return "shrub_03", float(rng.uniform(1.60, 2.65)), -0.04
        return "shrub", float(rng.uniform(0.85, 1.48)), -0.06

    def _pick_tree_kind(r_val: float, pine_p: float, *, allow_sapling: bool = False) -> tuple[str, float, float]:
        if allow_sapling and "fir_sapling" in gltf_models and rng.random() < 0.24:
            return "tree_fir", float(rng.uniform(1.85, 3.10)), -0.06
        if r_val < pine_p:
            sc_v = float(rng.uniform(0.95, 1.55))
            return "tree_pine", sc_v, -0.18
        sc_v = float(rng.uniform(1.00, 1.88))
        return "tree_spruce", sc_v, -0.18

    def _ground_surface_z(tx: float, ty: float, d_eff_val: float) -> float:
        """Exact ground Z matching rendered corridor skirt + backdrop stitch so trees never float."""
        z_bd = float(_eval_alps_backdrop_z(route, np.array([tx]), np.array([ty]))[0])
        if d_eff_val >= 16.5:
            return z_bd
        z_cor = float(route.ground_at(tx, ty))
        if d_eff_val <= 9.5:
            return z_cor
        w_s = float(_smoothstep(9.5, 16.5, np.array([d_eff_val]))[0])
        return z_cor * (1.0 - w_s) + (z_bd - 0.14) * w_s

    # Roadside woodland & framing groves with camera-side clearance so no branch pokes into lens.
    for _ in range(2300):
        st_t = float(rng.uniform(0.0, route.s_total + 25.0))
        if 385.0 <= st_t <= 835.0:
            keep_p = 0.96
        elif st_t < 385.0:
            keep_p = 0.46
        elif 835.0 <= st_t <= 1650.0:
            keep_p = 0.28
        else:
            keep_p = 0.18
        if rng.random() > keep_p:
            continue
        side = -1.0 if rng.random() < 0.5 else 1.0
        if st_t < 340.0 and side < 0.0 and rng.random() < 0.78:
            continue
        dist_u = float(rng.uniform(5.2, 24.0))
        if 1345.0 <= st_t <= 1380.0 and dist_u <= 8.5:
            continue
        px_t, py_t, _, _, nx_t, ny_t = route.pose_at_s(st_t)
        out_sign = -1.0 if (nx_t * 0.25 + ny_t * 0.72) >= 0.0 else 1.0
        tx_w, ty_w = px_t + side * dist_u * nx_t, py_t + side * dist_u * ny_t
        if np.hypot((tx_w - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (ty_w - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) < 1.12:
            continue
        if np.hypot((tx_w - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (ty_w - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) < 1.12:
            continue
        s_near, u_near, d_near, _, _ = route.project_xy_to_su(tx_w, ty_w)
        d_nt = float(route.nearest_trail_offset(float(s_near[0]), float(u_near[0])))
        d_eff = min(d_nt, float(d_near[0]))
        if d_eff < 5.2:
            continue
        if dist_u > 7.8 or rng.random() < 0.76:
            min_clear = 8.4 if (side * out_sign < 0.0) else 6.8
            if d_eff < min_clear:
                continue
            if any((fk.s_split - 12.0) <= float(s_near[0]) <= (fk.s_merge + 8.0) for fk in route.forks) and d_eff < 8.4:
                continue
            kind, sc, z_sink = _pick_tree_kind(rng.random(), 0.44, allow_sapling=False)
        else:
            if any((fk.s_split - 10.0) <= float(s_near[0]) <= (fk.s_merge + 8.0) for fk in route.forks) and d_eff < 6.5:
                continue
            kind, sc, z_sink = _pick_shrub_kind()
        z_t = _ground_surface_z(tx_w, ty_w, d_eff) + z_sink
        trees.append({"kind": kind, "pos": [tx_w, ty_w, z_t], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": sc})

    # Fork separating islands: Norway spruces, alpine stone pines & shrubs.
    for fk in route.forks:
        n_isl_trees = 4 if fk.fork_id != "F4_Washout" else 2
        for idx_i, s_it in enumerate(np.linspace(fk.s_split + 15.5, fk.s_merge - 15.5, n_isl_trees)):
            px_i, py_i, _, _, nx_i, ny_i = route.pose_at_s(float(s_it))
            u_isl = 0.50 * float(fk.branch_u(float(s_it))) + float(rng.uniform(-0.32, 0.32))
            tx_i, ty_i = px_i + u_isl * nx_i, py_i + u_isl * ny_i
            z_i = route.ground_at(tx_i, ty_i)
            tkind = "tree_pine" if idx_i % 2 == 0 else "tree_spruce"
            sc_i = float(rng.uniform(0.88, 1.24))
            z_sk = -0.16
            trees.append({"kind": tkind, "pos": [tx_i, ty_i, z_i + z_sk], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": sc_i})
            skind, s_sc, s_sk = _pick_shrub_kind()
            trees.append({"kind": skind, "pos": [tx_i + float(rng.uniform(-0.85, 0.85)), ty_i + float(rng.uniform(-0.85, 0.85)), z_i + s_sk], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": s_sc * 0.90})

    # Vectorized broad-valley timberline forest groves (`~1,750` instances on foothills, far shores & slopes).
    cand_x: list[float] = []
    cand_y: list[float] = []
    for _ in range(145):
        cx_g = float(rng.uniform(-240.0, 820.0))
        cy_g = float(rng.uniform(-180.0, 680.0))
        n_mem = int(rng.integers(10, 18))
        pts_c = rng.normal(loc=(cx_g, cy_g), scale=(12.5, 12.5), size=(n_mem, 2))
        cand_x.extend(pts_c[:, 0].tolist())
        cand_y.extend(pts_c[:, 1].tolist())
    # Extra lakeside shore groves & far-east / west pasture groves facing camera across valleys.
    for _ in range(44):
        if rng.random() < 0.60:
            ang_l = float(rng.uniform(0.0, 2.0 * math.pi))
            rad_m = float(rng.uniform(1.10, 1.75))
            cx_l = LAKE_1_CENTER[0] + LAKE_1_RADII[0] * rad_m * math.cos(ang_l)
            cy_l = LAKE_1_CENTER[1] + LAKE_1_RADII[1] * rad_m * math.sin(ang_l)
        else:
            cx_l = float(rng.uniform(180.0, 740.0))
            cy_l = float(rng.uniform(-140.0, 130.0))
        pts_l = rng.normal(loc=(cx_l, cy_l), scale=(9.0, 8.0), size=(10, 2))
        cand_x.extend(pts_l[:, 0].tolist())
        cand_y.extend(pts_l[:, 1].tolist())

    cx_a = np.asarray(cand_x, dtype=np.float64)
    cy_a = np.asarray(cand_y, dtype=np.float64)
    ok_lake = (
        (np.hypot((cx_a - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (cy_a - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) >= 1.09)
        & (np.hypot((cx_a - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (cy_a - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) >= 1.11)
    )
    cx_a, cy_a = cx_a[ok_lake], cy_a[ok_lake]
    s_cn, u_cn, d_cn, _, _ = route.project_xy_to_su(cx_a, cy_a)
    d_nt_c = route.nearest_trail_offset(s_cn, u_cn)
    d_eff_c = np.minimum(d_nt_c, d_cn)
    ok_road = d_eff_c >= 11.5
    cx_a, cy_a, d_eff_a = cx_a[ok_road], cy_a[ok_road], d_eff_c[ok_road]
    cz_a = _eval_alps_backdrop_z(route, cx_a, cy_a)
    for tx_w, ty_w, tz_w, d_ev in zip(cx_a, cy_a, cz_a, d_eff_a):
        if tz_w > 72.0:
            continue
        if tz_w > 44.0 and rng.random() > (1.0 - _smoothstep(44.0, 72.0, float(tz_w))):
            continue
        r_sp = rng.random()
        if r_sp < 0.14:
            kind, sc, z_sink = "shrub", float(rng.uniform(0.9, 1.75)), -0.10
        else:
            kind, sc, z_sink = _pick_tree_kind(rng.random(), 0.42)
            sc *= float(rng.uniform(0.95, 1.32))
            z_sink = -0.32
        z_surf = _ground_surface_z(float(tx_w), float(ty_w), float(d_ev)) if float(d_ev) < 16.5 else float(tz_w)
        trees.append({"kind": kind, "pos": [float(tx_w), float(ty_w), z_surf + z_sink], "yaw": float(rng.uniform(0.0, 2.0 * math.pi)), "scale": sc})

    # Scattered hillside limestone crags (`220` large rock outcrops) breaking up smooth green slopes!
    crag_x = rng.uniform(-160.0, 820.0, size=480)
    crag_y = rng.uniform(-90.0, 680.0, size=480)
    ok_c_lk = (
        (np.hypot((crag_x - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (crag_y - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) >= 1.10)
        & (np.hypot((crag_x - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (crag_y - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) >= 1.12)
    )
    crag_x, crag_y = crag_x[ok_c_lk], crag_y[ok_c_lk]
    sc_cg, uc_cg, dc_cg, _, _ = route.project_xy_to_su(crag_x, crag_y)
    ok_c_rd = np.minimum(route.nearest_trail_offset(sc_cg, uc_cg), dc_cg) >= 15.5
    crag_x, crag_y = crag_x[ok_c_rd][:220], crag_y[ok_c_rd][:220]
    crag_z = _eval_alps_backdrop_z(route, crag_x, crag_y)
    for px_c, py_c, pz_c in zip(crag_x, crag_y, crag_z):
        sc_cr = float(rng.uniform(2.6, 8.8))
        extra_props.append({
            "key": "crag_large",
            "obj": str(paths["crag_large_obj"].resolve()),
            "tex": str(paths["rock_tex"].resolve()),
            "pos": [float(px_c), float(py_c), float(pz_c) - 0.42 * sc_cr],
            "euler": [float(rng.uniform(-0.14, 0.14)), float(rng.uniform(-0.14, 0.14)), float(rng.uniform(0.0, 2.0 * math.pi))],
            "scale": [sc_cr, sc_cr * float(rng.uniform(0.80, 1.25)), sc_cr * float(rng.uniform(0.55, 0.95))],
        })

    # Natural lakeside granite boulders along Seealpsee & Glacial Tarn shorelines (`~110` boulders).
    for center, radii, z_surf, n_sh in ((LAKE_1_CENTER, LAKE_1_RADII, LAKE_1_Z, 78), (LAKE_2_CENTER, LAKE_2_RADII, LAKE_2_Z, 36)):
        ang_sh = rng.uniform(0.0, 2.0 * math.pi, size=n_sh)
        rad_sh = rng.uniform(0.95, 1.07, size=n_sh)
        bx_sh = center[0] + radii[0] * rad_sh * np.cos(ang_sh)
        by_sh = center[1] + radii[1] * rad_sh * np.sin(ang_sh)
        s_sh, u_sh, d_sh, _, _ = route.project_xy_to_su(bx_sh, by_sh)
        ok_sh = np.minimum(route.nearest_trail_offset(s_sh, u_sh), d_sh) >= 5.2
        bx_sh, by_sh = bx_sh[ok_sh], by_sh[ok_sh]
        bz_sh = _eval_alps_backdrop_z(route, bx_sh, by_sh)
        for px_b, py_b, pz_b in zip(bx_sh, by_sh, bz_sh):
            sc_b = float(rng.uniform(0.65, 1.95))
            extra_props.append({
                "key": "boulder_med",
                "obj": str(paths["boulder_med_obj"].resolve()),
                "tex": str(paths["rock_tex"].resolve()),
                "pos": [float(px_b), float(py_b), max(z_surf - 0.18, float(pz_b)) - 0.22 * sc_b],
                "euler": [float(rng.uniform(-0.18, 0.18)), float(rng.uniform(-0.18, 0.18)), float(rng.uniform(0.0, 2.0 * math.pi))],
                "scale": [sc_b * float(rng.uniform(0.9, 1.3)), sc_b, sc_b * float(rng.uniform(0.55, 0.85))],
            })

    # 90,000+ dense backlit 3D meadow grass tufts & lakeside reeds bordering trail & shoreline.
    s_mg: list[float] = []
    u_mg: list[float] = []
    sc_mg: list[float] = []
    for _ in range(72000):
        st_g = float(rng.uniform(0.0, 1715.0))
        if 430.0 <= st_g <= 790.0 and rng.random() < 0.42:
            st_g = float(rng.uniform(1270.0, 1620.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        ug = side * (float(rng.uniform(1.42, 4.10)) if rng.random() < 0.72 else float(rng.uniform(4.10, 7.60)))
        if 950.0 <= st_g <= 1230.0 and abs(ug) < 3.4:
            continue
        if float(route.nearest_trail_offset(st_g, ug)) < 1.42:
            continue
        if any(abs(st_g - hz.s_center) < 3.6 and abs(ug - hz.u_offset) < 2.2 for hz in route.hazards):
            continue
        if any(abs(st_g - fk.block_s) < 4.5 and abs(ug) < 3.5 for fk in route.forks):
            continue
        s_mg.append(st_g)
        u_mg.append(ug)
        sc_mg.append(float(rng.uniform(0.76, 1.38)))

    for fk in route.forks:
        if fk.fork_id == "F4_Washout":
            continue
        for _ in range(1600):
            st_f = float(rng.uniform(fk.s_split, fk.s_merge))
            ub = float(fk.branch_u(st_f))
            if rng.random() < 0.48:
                uf = 0.50 * ub + float(rng.uniform(-1.68, +1.68))
            else:
                uf = ub + (-1.0 if rng.random() < 0.5 else 1.0) * float(rng.uniform(1.44, 3.80))
            if float(route.nearest_trail_offset(st_f, uf)) < 1.44:
                continue
            s_mg.append(st_f)
            u_mg.append(uf)
            sc_mg.append(float(rng.uniform(0.72, 1.32)))

    for _ in range(4200):
        st_e = float(rng.uniform(0.0, 1700.0))
        if 950.0 <= st_e <= 1230.0:
            continue
        ue = (-1.0 if rng.random() < 0.5 else 1.0) * float(rng.uniform(1.28, 1.56))
        if float(route.nearest_trail_offset(st_e, ue)) < 1.28:
            continue
        if any(abs(st_e - hz.s_center) < 3.6 and abs(ue - hz.u_offset) < 2.2 for hz in route.hazards):
            continue
        s_mg.append(st_e)
        u_mg.append(ue)
        sc_mg.append(float(rng.uniform(0.45, 0.82)))

    s_mga = np.asarray(s_mg, dtype=np.float64)
    u_mga = np.asarray(u_mg, dtype=np.float64)
    g_px = np.interp(s_mga, route.s_tab, route.xy_tab[:, 0]) + u_mga * np.interp(s_mga, route.s_tab, route.n_tab[:, 0])
    g_py = np.interp(s_mga, route.s_tab, route.xy_tab[:, 1]) + u_mga * np.interp(s_mga, route.s_tab, route.n_tab[:, 1])
    g_pz, _ = route.eval_terrain(g_px, g_py)
    in_lk1 = np.hypot((g_px - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (g_py - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) < 1.04
    in_lk2 = np.hypot((g_px - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (g_py - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) < 1.04
    keep_mg = (~in_lk1) & (~in_lk2)
    yaw_mga = rng.uniform(0.0, 2.0 * math.pi, size=len(s_mga))

    # Add 10,000 lush lakeshore grass clumps hugging Seealpsee & Glacial Tarn shorelines.
    lk_g_pts: list[np.ndarray] = []
    for center, radii, z_surf, n_lg in ((LAKE_1_CENTER, LAKE_1_RADII, LAKE_1_Z, 6800), (LAKE_2_CENTER, LAKE_2_RADII, LAKE_2_Z, 3200)):
        ang_lg = rng.uniform(0.0, 2.0 * math.pi, size=n_lg)
        rad_lg = rng.uniform(1.01, 1.15, size=n_lg)
        lx = center[0] + radii[0] * rad_lg * np.cos(ang_lg)
        ly = center[1] + radii[1] * rad_lg * np.sin(ang_lg)
        s_lg, u_lg, d_lg, _, _ = route.project_xy_to_su(lx, ly)
        ok_lg = np.minimum(route.nearest_trail_offset(s_lg, u_lg), d_lg) >= 1.55
        lx, ly = lx[ok_lg], ly[ok_lg]
        lz = _eval_alps_backdrop_z(route, lx, ly)
        keep_z = lz >= (z_surf - 0.05)
        lx, ly, lz = lx[keep_z], ly[keep_z], lz[keep_z]
        sc_l = rng.uniform(0.85, 1.65, size=len(lx))
        yw_l = rng.uniform(0.0, 2.0 * math.pi, size=len(lx))
        lk_g_pts.append(np.column_stack([lx, ly, lz, sc_l, yw_l]))
    corr_mg = np.column_stack([g_px[keep_mg], g_py[keep_mg], g_pz[keep_mg], np.asarray(sc_mg)[keep_mg], yaw_mga[keep_mg]])
    meadow_grass_xyz = np.vstack([corr_mg, *lk_g_pts]).tolist()

    # 36,000 vibrant 4-palette backlit alpine wildflowers in Zone 1, early Zone 3, Zone 4 & islands.
    s_wf: list[float] = []
    u_wf: list[float] = []
    for _ in range(36000):
        r_wf = rng.random()
        if r_wf < 0.44:
            st_w = float(rng.uniform(0.0, 415.0))
        elif r_wf < 0.65:
            st_w = float(rng.uniform(800.0, 945.0))
        else:
            st_w = float(rng.uniform(1270.0, 1625.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        uw = side * float(rng.uniform(1.56, 5.80))
        if float(route.nearest_trail_offset(st_w, uw)) < 1.56:
            continue
        if any(abs(st_w - hz.s_center) < 3.6 and abs(uw - hz.u_offset) < 2.2 for hz in route.hazards):
            continue
        if any(abs(st_w - fk.block_s) < 4.5 and abs(uw) < 3.5 for fk in route.forks):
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
    wf_cids = rng.integers(0, 4, size=len(s_wfa))
    wf_scs = rng.uniform(0.75, 1.25, size=len(s_wfa))
    wildflower_xyz = np.column_stack([w_px[keep_wf], w_py[keep_wf], w_pz[keep_wf], wf_cids[keep_wf], wf_scs[keep_wf]]).tolist()

    scree_xyz: list[list[float]] = []
    for _ in range(1350):
        st_r = float(rng.uniform(800.0, route.s_total + 15.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        ur = side * float(rng.uniform(2.85, 6.80))
        if float(route.nearest_trail_offset(st_r, ur)) < 2.15:
            continue
        px_r, py_r, _, _, nx_r, ny_r = route.pose_at_s(st_r)
        rx, ry = px_r + ur * nx_r, py_r + ur * ny_r
        scree_xyz.append([rx, ry, route.ground_at(rx, ry)])

    # 20,000 crisp angular limestone & granite cobbles ("石子地") focused in Zone 3 cobble pass & Zone 5 scree.
    cobble_xyz: list[list[float]] = []
    for _ in range(20000):
        r_pick = rng.random()
        if r_pick < 0.54:
            st_c = float(rng.uniform(925.0, 1265.0))
        elif r_pick < 0.85:
            st_c = float(rng.uniform(1645.0, route.s_total + 8.0))
        else:
            st_c = float(rng.uniform(0.0, 1645.0))
        side = -1.0 if rng.random() < 0.5 else 1.0
        if rng.random() < 0.82:
            uc = side * float(rng.uniform(1.65, 5.20))
            sc_c = float(rng.uniform(0.070, 0.24))
        else:
            uc = side * float(rng.uniform(1.65, 2.35))
            sc_c = float(rng.uniform(0.042, 0.082))
        if any(abs(st_c - hz.s_center) < 9.5 and abs(uc) < 3.0 for hz in route.hazards):
            continue
        if any(abs(st_c - fk.block_s) < 4.5 and abs(uc) < 3.5 for fk in route.forks):
            continue
        if 1090.0 <= st_c <= 1158.0 and abs(uc - route.forks[2].branch_u(st_c)) < 1.55:
            continue
        px_c, py_c, _, _, nx_c, ny_c = route.pose_at_s(st_c)
        cx_p, cy_p = px_c + uc * nx_c, py_c + uc * ny_c
        cobble_xyz.append([cx_p, cy_p, route.ground_at(cx_p, cy_p), sc_c])

    # Hero 1K photogrammetry PolyHaven botanicals & rocks (`~2,400` GPU instances along corridor & lakes).
    def _is_clear_corridor(s_v: float, u_v: float, min_off: float) -> bool:
        if float(route.nearest_trail_offset(s_v, u_v)) < min_off:
            return False
        if any(abs(s_v - hz.s_center) < 3.6 and abs(u_v - hz.u_offset) < 2.2 for hz in route.hazards):
            return False
        if any(abs(s_v - fk.block_s) < 4.5 and abs(u_v) < 3.5 for fk in route.forks):
            return False
        return True

    def _add_su_gltf_batch(
        keys_and_probs: tuple[tuple[str, float, float, float], ...],
        n_tries: int,
        s_ranges: tuple[tuple[float, float], ...],
        u_band: tuple[float, float],
        min_off: float,
        z_sink: float,
    ) -> None:
        avail = [item for item in keys_and_probs if item[0] in gltf_models]
        if not avail:
            return
        pts_su: list[tuple[str, float, float, float, float]] = []
        probs = np.array([it[1] for it in avail], dtype=np.float64)
        probs /= probs.sum()
        for _ in range(n_tries):
            s0, s1 = s_ranges[int(rng.integers(0, len(s_ranges)))]
            sv = float(rng.uniform(s0, s1))
            side = -1.0 if rng.random() < 0.5 else 1.0
            uv = side * float(rng.uniform(u_band[0], u_band[1]))
            if not _is_clear_corridor(sv, uv, min_off):
                continue
            pick = avail[int(rng.choice(len(avail), p=probs))]
            pts_su.append((pick[0], sv, uv, float(rng.uniform(pick[2], pick[3])), float(rng.uniform(0.0, 2.0 * math.pi))))
        if not pts_su:
            return
        sa = np.array([p[1] for p in pts_su], dtype=np.float64)
        ua = np.array([p[2] for p in pts_su], dtype=np.float64)
        gx = np.interp(sa, route.s_tab, route.xy_tab[:, 0]) + ua * np.interp(sa, route.s_tab, route.n_tab[:, 0])
        gy = np.interp(sa, route.s_tab, route.xy_tab[:, 1]) + ua * np.interp(sa, route.s_tab, route.n_tab[:, 1])
        gz, _ = route.eval_terrain(gx, gy)
        ok_lk = (
            (np.hypot((gx - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (gy - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) >= 1.05)
            & (np.hypot((gx - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (gy - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) >= 1.05)
        )
        for idx_p, (gk, _, _, sc_v, yw) in enumerate(pts_su):
            if not ok_lk[idx_p]:
                continue
            gltf_instances.append([gk, float(gx[idx_p]), float(gy[idx_p]), float(gz[idx_p]) + z_sink * sc_v, 0.0, 0.0, yw, sc_v, sc_v, sc_v])

    _add_su_gltf_batch(
        (("grass_medium_02", 0.70, 1.12, 1.80), ("grass_medium_01", 0.30, 1.15, 1.75)),
        n_tries=2400,
        s_ranges=((0.0, 420.0), (780.0, 1650.0)),
        u_band=(1.32, 3.60),
        min_off=1.32,
        z_sink=-0.02,
    )
    _add_su_gltf_batch(
        (("fern_02", 1.0, 0.95, 1.52),),
        n_tries=720,
        s_ranges=((390.0, 840.0),),
        u_band=(1.40, 5.20),
        min_off=1.40,
        z_sink=-0.02,
    )
    _add_su_gltf_batch(
        (("dandelion_01", 1.0, 1.40, 2.20),),
        n_tries=650,
        s_ranges=((0.0, 415.0), (800.0, 945.0), (1270.0, 1625.0)),
        u_band=(1.35, 3.40),
        min_off=1.35,
        z_sink=-0.015,
    )
    _add_su_gltf_batch(
        (("rock_moss_set_01", 1.0, 0.45, 0.75),),
        n_tries=120,
        s_ranges=((0.0, route.s_total),),
        u_band=(4.80, 12.50),
        min_off=4.80,
        z_sink=-0.16,
    )
    if "rock_face_01" in gltf_models:
        rf_x = rng.uniform(-160.0, 820.0, size=340)
        rf_y = rng.uniform(-90.0, 680.0, size=340)
        ok_rf_lk = (
            (np.hypot((rf_x - LAKE_1_CENTER[0]) / LAKE_1_RADII[0], (rf_y - LAKE_1_CENTER[1]) / LAKE_1_RADII[1]) >= 1.12)
            & (np.hypot((rf_x - LAKE_2_CENTER[0]) / LAKE_2_RADII[0], (rf_y - LAKE_2_CENTER[1]) / LAKE_2_RADII[1]) >= 1.12)
        )
        rf_x, rf_y = rf_x[ok_rf_lk], rf_y[ok_rf_lk]
        s_rf, u_rf, d_rf, _, _ = route.project_xy_to_su(rf_x, rf_y)
        ok_rf = np.minimum(route.nearest_trail_offset(s_rf, u_rf), d_rf) >= 15.5
        rf_x, rf_y = rf_x[ok_rf][:140], rf_y[ok_rf][:140]
        rf_z = _eval_alps_backdrop_z(route, rf_x, rf_y)
        for px_r, py_r, pz_r in zip(rf_x, rf_y, rf_z):
            sc_rf = float(rng.uniform(0.85, 1.85))
            gltf_instances.append([
                "rock_face_01", float(px_r), float(py_r), float(pz_r) - 0.35 * sc_rf,
                float(rng.uniform(-0.12, 0.12)), float(rng.uniform(-0.12, 0.12)), float(rng.uniform(0.0, 2.0 * math.pi)),
                sc_rf, sc_rf * float(rng.uniform(0.82, 1.18)), sc_rf * float(rng.uniform(0.75, 1.05)),
            ])
    if "boulder_01" in gltf_models:
        for center, radii, z_surf, n_b in ((LAKE_1_CENTER, LAKE_1_RADII, LAKE_1_Z, 54), (LAKE_2_CENTER, LAKE_2_RADII, LAKE_2_Z, 26)):
            ang_b = rng.uniform(0.0, 2.0 * math.pi, size=n_b)
            rad_b = rng.uniform(0.96, 1.08, size=n_b)
            bx_g = center[0] + radii[0] * rad_b * np.cos(ang_b)
            by_g = center[1] + radii[1] * rad_b * np.sin(ang_b)
            s_bg, u_bg, d_bg, _, _ = route.project_xy_to_su(bx_g, by_g)
            ok_bg = np.minimum(route.nearest_trail_offset(s_bg, u_bg), d_bg) >= 5.2
            bx_g, by_g = bx_g[ok_bg], by_g[ok_bg]
            bz_g = _eval_alps_backdrop_z(route, bx_g, by_g)
            for px_b, py_b, pz_b in zip(bx_g, by_g, bz_g):
                sc_b = float(rng.uniform(0.85, 1.85))
                gltf_instances.append([
                    "boulder_01", float(px_b), float(py_b), max(z_surf - 0.18, float(pz_b)) - 0.22 * sc_b,
                    float(rng.uniform(-0.16, 0.16)), float(rng.uniform(-0.16, 0.16)), float(rng.uniform(0.0, 2.0 * math.pi)),
                    sc_b, sc_b * float(rng.uniform(0.85, 1.20)), sc_b * float(rng.uniform(0.68, 0.98)),
                ])

    return (
        corridor_npz,
        backdrop_npz,
        {
            "meadow_grass_xyz": meadow_grass_xyz,
            "wildflower_xyz": wildflower_xyz,
            "scree_xyz": scree_xyz,
            "cobble_xyz": cobble_xyz,
            "gltf_instances": gltf_instances,
        },
        trees,
        extra_meshes,
        extra_props,
    )


def build_surface_alps_field(scene_dir: Path, paths: dict[str, Path]) -> SurfaceAlpsField:
    scene_dir.mkdir(parents=True, exist_ok=True)
    hf_dir = scene_dir / "hfields"
    hf_dir.mkdir(parents=True, exist_ok=True)

    route = SurfaceAlpsRoute()
    field = SurfaceAlpsField(route, scene_dir, paths)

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

    # 2) Physical rockfall boulders + cairns + Wanderweg posts (static) vs sudden F1..F4 blockages (live only).
    collider_pts: list[np.ndarray] = []
    sudden_pts: list[np.ndarray] = []
    bl_props: list[dict[str, Any]] = []

    def _add_boulder(bx: float, by: float, sc_b: float, yaw_b: float, name: str, *, sudden: bool) -> None:
        bz = route.ground_at(bx, by) - 0.05
        ET.SubElement(wb, "geom", {
            "name": name, "type": "mesh", "mesh": "mesh_boulder_med", "material": "mat_boulder_med",
            "pos": f"{bx:.3f} {by:.3f} {bz:.3f}", "euler": f"0 0 {yaw_b:.3f}",
            "group": "1", "contype": "1", "conaffinity": "1",
        })
        bl_props.append({
            "key": "boulder_med", "obj": str(paths["boulder_med_obj"].resolve()), "tex": str(paths["rock_tex"].resolve()),
            "pos": [bx, by, bz], "euler": [0.0, 0.0, yaw_b], "scale": [sc_b, sc_b, sc_b * 0.92],
        })
        pts_cyl = _sample_cylinder_pcd(bx, by, bz, 0.58 * sc_b, 0.92 * sc_b, step=0.14)
        (sudden_pts if sudden else collider_pts).append(pts_cyl)

    for hz in route.hazards:
        if not hz.boulder_specs:
            continue
        _, _, tx, ty, nx, ny = route.pose_at_s(hz.s_center)
        for bi, (ds_b, du_b, sc_b, yaw_b) in enumerate(hz.boulder_specs):
            _add_boulder(hz.center_xy[0] + ds_b * tx + du_b * nx, hz.center_xy[1] + ds_b * ty + du_b * ny, sc_b, yaw_b, f"boulder_{hz.zone_id}_{bi}", sudden=False)

    # Static physical colliders for stone cairns and Wanderweg fork signpost posts.
    for idx_c, (sc_c, uc_c) in enumerate(((910.0, +4.2), (1060.0, -4.2), (1680.0, +4.2), (1840.0, -4.2))):
        px_c, py_c, _, _, nx_c, ny_c = route.pose_at_s(sc_c)
        cx_w, cy_w = px_c + uc_c * nx_c, py_c + uc_c * ny_c
        zc_w = route.ground_at(cx_w, cy_w)
        ET.SubElement(wb, "geom", {
            "name": f"cairn_geom_{idx_c}", "type": "cylinder", "size": "0.42 0.35",
            "pos": f"{cx_w:.3f} {cy_w:.3f} {zc_w + 0.35:.3f}", "group": "1", "contype": "1", "conaffinity": "1",
        })
        collider_pts.append(_sample_cylinder_pcd(cx_w, cy_w, zc_w, 0.44, 0.72, step=0.14))

    for fk in route.forks:
        s_wp = fk.s_split + 8.5
        px_w, py_w, tx_w, ty_w, nx_w, ny_w = route.pose_at_s(s_wp)
        ux_w = 0.50 * float(fk.branch_u(s_wp))
        wx, wy = px_w + ux_w * nx_w, py_w + ux_w * ny_w
        wz = route.ground_at(wx, wy)
        ET.SubElement(wb, "geom", {
            "name": f"wanderweg_{fk.fork_id}", "type": "box", "size": "0.08 0.45 0.78",
            "pos": f"{wx:.3f} {wy:.3f} {wz + 0.78:.3f}", "euler": f"0 0 {math.atan2(ty_w, tx_w):.4f}",
            "rgba": "0.95 0.78 0.08 1", "group": "1", "contype": "1", "conaffinity": "1",
        })
        collider_pts.append(_sample_cylinder_pcd(wx, wy, wz, 0.32, 1.50, step=0.14))

    # Sudden Branch A F1..F4 physical obstacles (MuJoCo + live LiDAR + Blender ONLY; NOT in static map.pcd!).
    # F1: 8 overlapping driftwood/scree boulders spanning `-2.85..+3.15` + flood barricade across flash-flooded Branch A.
    p1x, p1y, t1x, t1y, n1x, n1y = route.pose_at_s(route.forks[0].block_s)
    f1_specs = (
        (-0.3, -2.85, 0.96, 0.4), (+0.2, -1.90, 1.04, 1.2), (-0.2, -0.95, 1.08, 2.0), (+0.3, 0.00, 1.12, 0.7),
        (-0.2, +0.95, 1.06, 1.8), (+0.2, +1.95, 1.02, 2.5), (-0.1, +2.95, 0.96, 0.9), (+2.2, +3.15, 0.95, 1.6),
    )
    for bi, (ds_b, du_b, sc_b, yb) in enumerate(f1_specs):
        _add_boulder(p1x + ds_b * t1x + du_b * n1x, p1y + ds_b * t1y + du_b * n1y, sc_b, yb, f"sudden_F1_boulder_{bi}", sudden=True)
    b1x, b1y, t1xb, t1yb, n1xb, n1yb = route.pose_at_s(route.forks[0].block_s - 2.0)
    for b_idx, u_off in enumerate((-1.45, +1.45)):
        bx1, by1 = b1x + u_off * n1xb, b1y + u_off * n1yb
        bz1 = route.ground_at(bx1, by1)
        ET.SubElement(wb, "geom", {
            "name": f"sudden_F1_barricade_{b_idx}", "type": "box", "size": "0.18 1.32 0.56",
            "pos": f"{bx1:.3f} {by1:.3f} {bz1 + 0.56:.3f}", "euler": f"0 0 {math.atan2(t1yb, t1xb):.4f}",
            "rgba": "0.92 0.24 0.10 1", "group": "1", "contype": "1", "conaffinity": "1",
        })
    for du_bar in np.linspace(-2.85, 2.85, 13):
        bx_s, by_s = b1x + float(du_bar) * n1xb, b1y + float(du_bar) * n1yb
        sudden_pts.append(_sample_cylinder_pcd(bx_s, by_s, route.ground_at(bx_s, by_s), 0.28, 1.25, step=0.14))

    # F2: Giant fallen Norway spruce log spanning Branch A wall-to-wall (`u = -3.4..+3.4`) + end root boulders.
    p2x, p2y, t2x, t2y, n2x, n2y = route.pose_at_s(route.forks[1].block_s)
    z2 = route.ground_at(p2x, p2y)
    log_yaw = math.atan2(t2y, t2x) + math.pi * 0.5 + 0.12
    cl, sl = math.cos(log_yaw), math.sin(log_yaw)
    ET.SubElement(wb, "geom", {
        "name": "sudden_F2_fallen_log", "type": "box", "size": "3.65 0.36 0.38",
        "pos": f"{p2x:.3f} {p2y:.3f} {z2 + 0.24:.3f}", "euler": f"0 0 {log_yaw:.4f}",
        "rgba": "0.34 0.24 0.14 1", "group": "1", "contype": "1", "conaffinity": "1",
    })
    for dl in np.linspace(-3.4, 3.4, 15):
        lx, ly = p2x + float(dl) * cl, p2y + float(dl) * sl
        sudden_pts.append(_sample_cylinder_pcd(lx, ly, route.ground_at(lx, ly), 0.38, 0.80, step=0.14))
    for bi, (ds_b, du_b, sc_b, yb) in enumerate(((-0.2, -2.75, 0.86, 0.7), (+0.2, +2.75, 0.88, 2.1))):
        _add_boulder(p2x + ds_b * t2x + du_b * n2x, p2y + ds_b * t2y + du_b * n2y, sc_b, yb, f"sudden_F2_root_{bi}", sudden=True)

    # F3: 7 overlapping rockslide boulders across full width (`u = -2.85..+2.85`) + twin barricades + TRAIL CLOSED sign.
    p3x, p3y, t3x, t3y, n3x, n3y = route.pose_at_s(route.forks[2].block_s)
    f3_specs = (
        (-0.2, -2.82, 0.94, 0.4), (+0.2, -1.85, 1.04, 1.4), (-0.1, -0.90, 1.12, 2.2),
        (+0.3, +0.05, 1.15, 0.8), (-0.2, +1.00, 1.08, 1.9), (+0.2, +1.95, 1.00, 0.2), (-0.1, +2.85, 0.92, 2.6),
        (+1.5, +3.20, 0.95, 1.5),
    )
    for bi, (ds_b, du_b, sc_b, yb) in enumerate(f3_specs):
        _add_boulder(p3x + ds_b * t3x + du_b * n3x, p3y + ds_b * t3y + du_b * n3y, sc_b, yb, f"sudden_F3_boulder_{bi}", sudden=True)
    b3x, b3y, t3xb, t3yb, n3xb, n3yb = route.pose_at_s(route.forks[2].block_s - 2.0)
    for b_idx, u_off in enumerate((-1.40, +1.40)):
        bx3, by3 = b3x + u_off * n3xb, b3y + u_off * n3yb
        bz3 = route.ground_at(bx3, by3)
        ET.SubElement(wb, "geom", {
            "name": f"sudden_F3_barricade_{b_idx}", "type": "box", "size": "0.18 1.30 0.56",
            "pos": f"{bx3:.3f} {by3:.3f} {bz3 + 0.56:.3f}", "euler": f"0 0 {math.atan2(t3yb, t3xb):.4f}",
            "rgba": "0.92 0.36 0.08 1", "group": "1", "contype": "1", "conaffinity": "1",
        })
    for du_bar in np.linspace(-2.85, 2.75, 13):
        bx_s, by_s = b3x + float(du_bar) * n3xb, b3y + float(du_bar) * n3yb
        sudden_pts.append(_sample_cylinder_pcd(bx_s, by_s, route.ground_at(bx_s, by_s), 0.28, 1.25, step=0.14))

    # F4: Twin washout barricades + DANGER sign + 6 overlapping frost boulders across full width (`u = -2.80..+2.80`).
    p4x, p4y, t4x, t4y, n4x, n4y = route.pose_at_s(route.forks[3].block_s)
    f4_specs = (
        (-0.2, -2.80, 0.90, 0.7), (+0.2, -1.70, 0.98, 1.8), (-0.1, -0.60, 1.02, 0.3),
        (+0.3, +0.50, 1.04, 2.1), (-0.2, +1.60, 0.96, 1.1), (+0.2, +2.75, 0.88, 2.4),
        (+1.5, -3.20, 0.92, 1.4),
    )
    for bi, (ds_b, du_b, sc_b, yb) in enumerate(f4_specs):
        _add_boulder(p4x + ds_b * t4x + du_b * n4x, p4y + ds_b * t4y + du_b * n4y, sc_b, yb, f"sudden_F4_boulder_{bi}", sudden=True)
    b4x, b4y, t4xb, t4yb, n4xb, n4yb = route.pose_at_s(route.forks[3].block_s - 2.2)
    for b_idx, u_off in enumerate((-1.55, +1.55)):
        bx4, by4 = b4x + u_off * n4xb, b4y + u_off * n4yb
        bz4 = route.ground_at(bx4, by4)
        ET.SubElement(wb, "geom", {
            "name": f"sudden_F4_barricade_{b_idx}", "type": "box", "size": "0.18 1.32 0.56",
            "pos": f"{bx4:.3f} {by4:.3f} {bz4 + 0.56:.3f}", "euler": f"0 0 {math.atan2(t4yb, t4xb):.4f}",
            "rgba": "0.92 0.22 0.12 1", "group": "1", "contype": "1", "conaffinity": "1",
        })
    for du_bar in np.linspace(-2.75, 2.85, 13):
        bx_s, by_s = b4x + float(du_bar) * n4xb, b4y + float(du_bar) * n4yb
        sudden_pts.append(_sample_cylinder_pcd(bx_s, by_s, route.ground_at(bx_s, by_s), 0.28, 1.30, step=0.14))

    corridor_npz, backdrop_npz, scatter_dict, tree_list, extra_meshes, extra_props = _build_blender_alps_assets(scene_dir, route, paths)
    bl_props.extend(extra_props)

    # 3) Water sheets for puddle zones, deep pit rainwater pools & sudden F1/F4 full-width floods.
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
    for fk in route.forks:
        if fk.kind not in ("flood", "washout"):
            continue
        wobj = scene_dir / f"water_{fk.fork_id}.obj"
        fx, fy, ftx, fty, _, _ = route.pose_at_s(fk.block_s)
        _write_puddle_disc_obj(
            wobj, route, fx, fy, fk.block_half_su[0], fk.block_half_su[1], math.atan2(fty, ftx),
            is_pit=False, z_sink=0.022 if fk.kind == "washout" else 0.002,
        )
        if fk.kind == "flood":
            extra_meshes.append({"obj": str(wobj.resolve()), "mat": "flood_water", "shadow": False})
        else:
            water_objs.append(str(wobj.resolve()))
        ET.SubElement(asset, "mesh", {"name": f"mesh_water_{fk.fork_id}", "file": str(wobj.resolve())})
        ET.SubElement(wb, "geom", {
            "name": f"water_{fk.fork_id}", "type": "mesh", "mesh": f"mesh_water_{fk.fork_id}",
            "material": "mat_water_mtn", "group": "2", "contype": "0", "conaffinity": "0",
        })

    field.collider_points = np.vstack(collider_pts) if collider_pts else np.zeros((0, 3), dtype=np.float32)
    field.sudden_collider_points = np.vstack(sudden_pts) if sudden_pts else np.zeros((0, 3), dtype=np.float32)
    out_xml = scene_dir / "scene_surface_swiss_alps.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field.xml_path = out_xml

    pbr_base = _common_blender_pbr_paths(paths)
    pbr_base["hdri_exr_path"] = str(paths["sunny_alps_exr"].resolve())
    pbr_base["bark_brown_diff"] = str(paths["bark_brown_diff"].resolve())
    pbr_base["bark_brown_nor"] = str(paths["bark_brown_nor"].resolve())
    pbr_base["bark_brown_rough"] = str(paths["bark_brown_rough"].resolve())
    field.blender_spec = {
        **pbr_base,
        "scene_id": field.scene_id,
        "terrain_mode": "alpine_multi",
        "procedural_alpine_trees": True,
        "corridor_npz": str(corridor_npz.resolve()),
        "backdrop_npz": str(backdrop_npz.resolve()),
        "hdri_rot_deg": 136.0,
        "hdri_strength": 0.96,
        "sky_sat": 1.28,
        "sun_dir": [-0.56, 0.46, -0.60],
        "sun_color": [1.0, 0.91, 0.77],
        "sun_energy": 5.10,
        "sun_angle_deg": 0.62,
        "exposure": 0.08,
        "agx_look": "AgX - Punchy",
        "enable_compositor": True,
        "leaf_val": 2.25,
        "botanical_leaf_val": 4.65,
        "airy_hue_shift": 0.478,
        "ribbon_scale": 0.48,
        "ribbon_emission": 0.72,
        "clip_end": 5500.0,
        "normal_strength": 0.88,
        "organic_path_edge": True,
        "micro_pebble_bump": True,
        "pebble_scale": 20.0,
        "pebble_bump_strength": 0.34,
        "layers": {
            "base": {
                "diff": str(paths["grass_ground_diff"].resolve()),
                "nor": str(paths["grass_ground_nor"].resolve()),
                "rough": str(paths["grass_ground_rough"].resolve()),
                "tile_m": 2.6,
                "sat": 1.48,
                "val": 1.12,
                "tint": [0.58, 0.98, 0.34],
            },
            "path": {
                "diff": str(paths["gravel_road_diff"].resolve()),
                "nor": str(paths["gravel_road_nor"].resolve()),
                "rough": str(paths["gravel_road_rough"].resolve()),
                "tile_m": 2.0,
                "sat": 0.62,
                "val": 1.12,
                "tint": [0.95, 0.92, 0.85],
            },
            "rock": {
                "diff": str(paths["cliff_side_diff"].resolve()),
                "nor": str(paths["cliff_side_nor"].resolve()),
                "rough": str(paths["cliff_side_rough"].resolve()),
                "tile_m": 4.6,
                "sat": 0.34,
                "val": 0.72,
                "tint": [0.76, 0.80, 0.88],
            },
            "cobble": {
                "diff": str(paths["limestone_gravel_diff"].resolve()),
                "nor": str(paths["limestone_gravel_nor"].resolve()),
                "rough": str(paths["limestone_gravel_rough"].resolve()),
                "tile_m": 1.75,
                "sat": 0.72,
                "val": 0.96,
                "tint": [0.90, 0.89, 0.86],
            },
            "forest": {
                "diff": str(paths["alps_forest_diff"].resolve()),
                "nor": str(paths["alps_forest_nor"].resolve()),
                "rough": str(paths["alps_forest_rough"].resolve()),
                "tile_m": 3.4,
                "sat": 1.05,
                "val": 0.84,
                "tint": [0.84, 0.80, 0.72],
            },
            "mud": {
                "diff": str(paths["mud_wet_diff"].resolve()),
                "nor": str(paths["mud_wet_nor"].resolve()),
                "rough": str(paths["mud_wet_rough"].resolve()),
                "tile_m": 1.5,
                "sat": 0.92,
                "val": 0.68,
                "tint": [0.88, 0.82, 0.76],
            },
            "treeline_z": 106.0,
            "snow_z": 132.0,
            "snow_band_m": 15.0,
            "snow_slope_min": 0.58,
            "snow_slope_max": 0.71,
        },
        "backdrop_layers": {
            "mist_start": 340.0,
            "mist_max": 0.36,
            "crag_bump_strength": 1.45,
            "forest": {
                "diff": str(paths["backdrop_meadow_diff"].resolve()),
                "nor": str(paths["backdrop_meadow_nor"].resolve()),
                "rough": str(paths["backdrop_meadow_rough"].resolve()),
                "tile_m": 13.0,
                "sat": 1.46,
                "val": 1.04,
                "tint": [0.46, 0.92, 0.28],
            },
            "cliff": {
                "diff": str(paths["cliff_side_diff"].resolve()),
                "nor": str(paths["cliff_side_nor"].resolve()),
                "rough": str(paths["cliff_side_rough"].resolve()),
                "tile_m": 22.0,
                "sat": 0.28,
                "val": 0.62,
                "tint": [0.72, 0.77, 0.86],
            },
        },
        "water_meshes": water_objs,
        "water_cfg": {"mode": "puddle", "roughness": 0.014, "ripple_scale": 7.5, "bump": 0.012},
        "flood_water_cfg": {"mode": "flood", "roughness": 0.038, "ripple_scale": 18.0, "bump": 0.042},
        "lake_water_cfg": {"mode": "alpine_lake", "base_color": [0.022, 0.165, 0.165], "roughness": 0.036, "transmission": 0.30, "ior": 1.333, "specular": 0.58, "coat": 0.08, "swell_scale": 0.95, "ripple_scale": 11.0, "bump": 0.030},
        "extra_meshes": extra_meshes,
        "trees": tree_list,
        "props": bl_props,
        "scree_slab_obj": str(paths["scree_slab_obj"].resolve()),
        "boxes": [],
        "benches": [],
        "gltf_models": {k: v for k, v in (paths.get("gltf_models") or {}).items() if k not in ("fir_sapling", "stone_01")},
        "scatter": scatter_dict,
    }

    raster_rgb, r_bounds = _build_topdown_alps_raster(route)
    field.map_albedo_rgb = raster_rgb
    field.map_bounds = r_bounds
    field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(raster_rgb, r_bounds, field, None)
    return field


# ---------------------------------------------------------------------------
# Same-Source Native 3D Map + Live SURFACE Perception & Closed-Loop Navigation
# ---------------------------------------------------------------------------

def _bucket_point_cloud(pts: np.ndarray) -> dict[tuple[int, int], np.ndarray]:
    gxs = np.floor(pts[:, 0] / 10.0).astype(np.int32)
    gys = np.floor(pts[:, 1] / 10.0).astype(np.int32)
    keys = gxs.astype(np.int64) * 100003 + gys.astype(np.int64)
    order = np.argsort(keys, kind="mergesort")
    sk = keys[order]
    cuts = np.flatnonzero(np.diff(sk)) + 1
    starts = np.concatenate([[0], cuts])
    ends = np.concatenate([cuts, [len(pts)]])
    return {
        (int(gxs[order[st]]), int(gys[order[st]])): pts[order[st:en]]
        for st, en in zip(starts, ends)
    }


def _prepare_alps_native_map(
    field: SurfaceAlpsField,
    case_dir: Path,
) -> tuple[Path, Path, dict[tuple[int, int], np.ndarray], dict[tuple[int, int], np.ndarray]]:
    map_id = f"{field.scene_id}_map"
    map_root = case_dir / "map_root"
    map_pcd = map_root / map_id / "map.pcd"
    map_sem_bin = map_root / map_id / TERRAIN_SEMANTICS_FILENAME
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
    PZ, _ = route.eval_terrain(PX.ravel(), PY.ravel(), include_sudden_hazards=False)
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
        keep &= (d_pit >= 1.38)

    S_a = np.broadcast_to(s_samp[:, None], PZ.shape)[keep]
    U_a = np.broadcast_to(us[None, :], PZ.shape)[keep]
    ground_a = np.column_stack([PX[keep], PY[keep], PZ[keep]]).astype(np.float32)

    # Branch B walkable ground points across all 4 forks (`include_sudden_hazards=False`).
    b_pts_list: list[np.ndarray] = [ground_a]
    b_s_list: list[np.ndarray] = [S_a]
    b_u_list: list[np.ndarray] = [U_a]
    u_b_off = np.arange(-2.64, 2.65, 0.24)
    for fk in route.forks:
        sf = np.arange(fk.s_split - 1.5, fk.s_merge + 1.5 + 1e-6, 0.24)
        ub_c = fk.branch_u(sf)
        pxf = np.interp(sf, route.s_tab, route.xy_tab[:, 0])
        pyf = np.interp(sf, route.s_tab, route.xy_tab[:, 1])
        nxf = np.interp(sf, route.s_tab, route.n_tab[:, 0])
        nyf = np.interp(sf, route.s_tab, route.n_tab[:, 1])
        nmf = np.maximum(np.hypot(nxf, nyf), 1e-6)
        nxf /= nmf
        nyf /= nmf
        UU_b = ub_c[:, None] + u_b_off[None, :]
        BX = pxf[:, None] + nxf[:, None] * UU_b
        BY = pyf[:, None] + nyf[:, None] * UU_b
        BZ, _ = route.eval_terrain(BX.ravel(), BY.ravel(), include_sudden_hazards=False)
        SS_b = np.broadcast_to(sf[:, None], BX.shape)
        # Keep Branch B cells distinct outside the separating island overlap window.
        sgn = 1.0 if fk.u_peak > 0.0 else -1.0
        keep_b = ((UU_b - ub_c[:, None]) * sgn >= -2.50) | (np.abs(UU_b) >= 3.00)
        b_pts_list.append(np.column_stack([BX.ravel()[keep_b.ravel()], BY.ravel()[keep_b.ravel()], BZ[keep_b.ravel()]]).astype(np.float32))
        b_s_list.append(SS_b.ravel()[keep_b.ravel()])
        b_u_list.append(UU_b.ravel()[keep_b.ravel()])

    all_g_pts = np.vstack(b_pts_list).astype(np.float32)
    all_g_s = np.concatenate(b_s_list)
    all_g_u = np.concatenate(b_u_list)

    # Write static `<map_dir>/terrain_semantics.bin` with gentle centerline crown so OctoPlanner3D
    # tracks trail center around bends instead of apex-cutting into the inside gutter (`|u|~1.35 m`).
    d_trail_static = route.nearest_trail_offset(all_g_s, all_g_u)
    crown_t = np.clip((d_trail_static - 0.25) / 1.40, 0.0, 1.0)
    pref_arr = np.where(d_trail_static <= 1.65, np.round(255.0 - 135.0 * crown_t), 0.0).astype(np.int32)
    risk_arr = np.where(d_trail_static <= 1.65, np.round(10.0 + 14.0 * crown_t), 58.0).astype(np.int32)
    static_pit_rim = np.zeros(len(all_g_pts), dtype=bool)
    for hz in route.hazards:
        bypass_sgn = -1.0 if hz.u_offset >= 0.0 else +1.0
        bypass_m = (np.abs(all_g_s - hz.s_center) <= 8.5) & (all_g_u * bypass_sgn >= 0.40) & (np.abs(all_g_u) <= 2.65)
        pref_arr = np.where(bypass_m, np.maximum(pref_arr, 195), pref_arr)
        risk_arr = np.where(bypass_m, np.minimum(risk_arr, 16), risk_arr)
        if hz.kind == "pit":
            ds_p = all_g_s - hz.s_center
            du_p = all_g_u - hz.u_offset
            hs_p, hu_p = hz.half_su
            nx_p, ny_p = ds_p / hs_p, du_p / hu_p
            d_pit_s = np.hypot(nx_p / 1.04, ny_p / 1.00) / _puddle_lobe(np.arctan2(-ny_p, nx_p))
            static_pit_rim |= d_pit_s < 1.55
    sem_samples = [
        TerrainSample(
            x=float(all_g_pts[i, 0]),
            y=float(all_g_pts[i, 1]),
            z=float(all_g_pts[i, 2]),
            risk=255 if static_pit_rim[i] else int(risk_arr[i]),
            steppable=0 if static_pit_rim[i] else 255,
            preferred=0 if static_pit_rim[i] else int(pref_arr[i]),
            weight=200,
        )
        for i in range(len(all_g_pts))
    ]
    write_terrain_semantics_bin(map_sem_bin, sem_samples, resolution_m=0.25)

    # Static corridor containment walls: flared cleanly at Branch B + separating islands.
    s_wall = np.arange(0.0, route.s_total + 1e-6, 0.30)
    w_px = np.interp(s_wall, route.s_tab, route.xy_tab[:, 0])
    w_py = np.interp(s_wall, route.s_tab, route.xy_tab[:, 1])
    w_nx = np.interp(s_wall, route.s_tab, route.n_tab[:, 0])
    w_ny = np.interp(s_wall, route.s_tab, route.n_tab[:, 1])
    w_nm = np.maximum(np.hypot(w_nx, w_ny), 1e-6)
    w_nx /= w_nm
    w_ny /= w_nm
    wz = np.asarray(route.z_road_at_s(s_wall), dtype=np.float32)

    u_left = np.full(len(s_wall), +3.25, dtype=np.float64)
    u_right = np.full(len(s_wall), -3.25, dtype=np.float64)
    for fk in route.forks:
        m_fk = (s_wall >= fk.s_split - 1.5) & (s_wall <= fk.s_merge + 1.5)
        if not np.any(m_fk):
            continue
        ub_w = fk.branch_u(s_wall[m_fk])
        if fk.u_peak > 0.0:
            u_left[m_fk] = np.maximum(u_left[m_fk], ub_w + 2.80)
        else:
            u_right[m_fk] = np.minimum(u_right[m_fk], ub_w - 2.80)

    wall_list: list[np.ndarray] = []
    for u_arr_w in (u_right, u_left):
        wx = w_px + u_arr_w * w_nx
        wy = w_py + u_arr_w * w_ny
        for dz in np.arange(0.15, 1.50, 0.25):
            wall_list.append(np.column_stack([wx.astype(np.float32), wy.astype(np.float32), (wz + dz).astype(np.float32)]))

    # Separating island obstacle wall (`s ∈ [s_split + 10.5, s_merge - 14.0]`) dividing Branch A and Branch B.
    for fk in route.forks:
        s_isl = np.arange(fk.s_split + 10.5, fk.s_merge - 14.0 + 1e-6, 0.35)
        ipx = np.interp(s_isl, route.s_tab, route.xy_tab[:, 0])
        ipy = np.interp(s_isl, route.s_tab, route.xy_tab[:, 1])
        inx = np.interp(s_isl, route.s_tab, route.n_tab[:, 0])
        iny = np.interp(s_isl, route.s_tab, route.n_tab[:, 1])
        inm = np.maximum(np.hypot(inx, iny), 1e-6)
        inx /= inm
        iny /= inm
        iz = np.asarray(route.z_road_at_s(s_isl), dtype=np.float32) + 0.30
        u_mid = 0.50 * fk.branch_u(s_isl)
        for u_off_i in (-0.35, 0.0, +0.35):
            wx = ipx + (u_mid + u_off_i) * inx
            wy = ipy + (u_mid + u_off_i) * iny
            for dz in np.arange(0.15, 1.40, 0.28):
                wall_list.append(np.column_stack([wx.astype(np.float32), wy.astype(np.float32), (iz + dz).astype(np.float32)]))

    parts = [all_g_pts, *wall_list]
    if len(field.collider_points) > 0:
        parts.append(field.collider_points)
    all_static_pts = np.vstack(parts).astype(np.float32)
    _write_binary_pcd(map_pcd, all_static_pts)

    cmd = [
        str(MAPCTL_EXE), "build", map_id, "--map-root", str(map_root),
        "--resolution", "0.25", "--support-dilation-cells", "0",
        "--free-layers-above", "3", "--free-dilation-cells", "1",
        "--frame", "map", "--source-profile", "surface_alps_2km",
        "--data-source", "mujoco", "--slam-source", "none",
        "--localization-source", "mujoco_ground_truth_pose",
        "--mapping-source", "swiss_alps_surface_expedition",
    ]
    res = subprocess.run(cmd, cwd=WT_ROOT, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"lingtu-mapctl build failed: {res.stdout}\n{res.stderr}")
    print(f"[map] compiled {len(all_static_pts):,} static pts + {len(sem_samples):,} sem voxels ({time.perf_counter() - t0:.2f}s)", flush=True)

    static_buckets = _bucket_point_cloud(all_static_pts)
    live_pts = np.vstack([all_static_pts, field.sudden_collider_points]) if len(field.sudden_collider_points) > 0 else all_static_pts
    live_buckets = _bucket_point_cloud(live_pts)
    return map_root, map_pcd, static_buckets, live_buckets


def _merge_alps_hazards(vlm_labels: dict[str, dict[str, float]]) -> dict[str, dict[str, float]]:
    merged = {str(k): dict(v) for k, v in vlm_labels.items()}
    merged["gravel_path"] = {"risk": 0.04, "steppable": 1.0, "preferred_area": 1.0}
    merged["dirt_path"] = {"risk": 0.05, "steppable": 1.0, "preferred_area": 1.0}
    merged["gravel"] = {"risk": 0.06, "steppable": 1.0, "preferred_area": 0.90}
    # Force off-trail grass non-preferred so live observations align with static trail-following cost.
    merged["grass"] = {"risk": max(0.22, float(merged.get("grass", {}).get("risk", 0.22))), "steppable": 1.0, "preferred_area": 0.0}
    for h_key in ("water_puddle", "puddle", "mud", "pothole", "loose_rocks", "scree", "fallen_tree", "rock", "barrier", "warning_sign"):
        merged[h_key] = {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0}
    return merged


def _process_alps_rgbd(
    pipe: SurfaceTerrainPipeline,
    rgb: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
    c2w: np.ndarray,
    field: SurfaceAlpsField,
    *,
    stride: int = 4,
    min_depth: float = 0.45,
    max_depth: float = 12.0,
    depth_far: float = 20.0,
    weight: int = 64,
) -> tuple[SurfaceSanResult, list[TerrainSample]]:
    far_clip = min(float(max_depth), float(depth_far) - 0.25)
    d_clean = np.where(np.isfinite(depth) & (depth > 0.05) & (depth < far_clip), depth, 0.0).astype(np.float32)
    dx = np.abs(np.diff(d_clean, axis=1, prepend=d_clean[:, :1]))
    dy = np.abs(np.diff(d_clean, axis=0, prepend=d_clean[:1, :]))
    rel_lim_x = np.maximum(0.18, 0.06 * d_clean)
    rel_lim_y = np.maximum(0.24, 0.12 * d_clean)
    edge_mask = ((dx > rel_lim_x) | (dy > rel_lim_y) | (d_clean <= 0.0)).astype(np.uint8)
    dilated = cv2.dilate(edge_mask, np.ones((3, 3), np.uint8)) > 0
    sil_mask = ((dx > np.maximum(0.80, 0.25 * d_clean)) | (dy > np.maximum(0.80, 0.25 * d_clean)) | (d_clean <= 0.0)).astype(np.uint8)
    sil_dilated = cv2.dilate(sil_mask, np.ones((5, 5), np.uint8)) > 0
    filtered_depth = np.where(dilated | sil_dilated, 0.0, d_clean).astype(np.float32)

    san_res, raw_samples = pipe.process_rgbd_frame(
        rgb, filtered_depth, K, c2w,
        stride=stride, min_depth=min_depth, max_depth=max_depth,
        z_min=field.z_bounds[0], z_max=field.z_bounds[1],
        weight=weight, publish=False,
    )
    x0, x1 = field.nav_xlim
    y0, y1 = field.nav_ylim
    ground_samples: list[TerrainSample] = []
    if raw_samples:
        cam_x, cam_y = float(c2w[0, 3]), float(c2w[1, 3])
        pts_xyz = np.array([[s.x, s.y, s.z] for s in raw_samples], dtype=np.float64)
        z_ref, m_ref = field.route.eval_terrain(pts_xyz[:, 0], pts_xyz[:, 1])
        s_pts, u_pts, _, _, _ = field.route.project_xy_to_su(pts_xyz[:, 0], pts_xyz[:, 1])
        z_road_pts = np.asarray(field.route.z_road_at_s(s_pts), dtype=np.float64)
        d_trail = field.route.nearest_trail_offset(s_pts, u_pts)
        dz = pts_xyz[:, 2] - z_ref
        in_box = (pts_xyz[:, 0] >= x0) & (pts_xyz[:, 0] <= x1) & (pts_xyz[:, 1] >= y0) & (pts_xyz[:, 1] <= y1) & (d_trail <= 12.0)
        del m_ref
        for idx_s, s in enumerate(raw_samples):
            if not in_box[idx_s]:
                continue
            dist_cam = math.hypot(s.x - cam_x, s.y - cam_y)
            if d_trail[idx_s] <= 3.0 and (float(pts_xyz[idx_s, 2]) - float(z_road_pts[idx_s])) <= -0.11:
                z_rim = float(z_road_pts[idx_s])
                for ox, oy in ((0.0, 0.0), (-0.35, 0.0), (0.35, 0.0), (0.0, -0.35), (0.0, 0.35)):
                    ground_samples.append(TerrainSample(
                        x=s.x + ox, y=s.y + oy, z=z_rim,
                        risk=255, steppable=0, preferred=0, weight=s.weight,
                    ))
                continue
            d_z = float(dz[idx_s])
            if abs(d_z) <= 0.25:
                if dist_cam > 10.0:
                    continue
                if s.risk >= 165 and s.steppable <= 96 and d_trail[idx_s] <= 2.35:
                    # Bridge sub-voxel stride gaps (0.22 m); full 0.48 m body radius is enforced natively in Rust nav_rt.
                    z_rim = float(z_ref[idx_s])
                    r_eff = 255 if s.risk >= 185 else s.risk
                    s_eff = 0 if s.steppable <= 70 else s.steppable
                    for ox, oy in ((0.0, 0.0), (-0.22, 0.0), (0.22, 0.0), (0.0, -0.22), (0.0, 0.22)):
                        ground_samples.append(TerrainSample(
                            x=s.x + ox, y=s.y + oy, z=z_rim,
                            risk=r_eff,
                            steppable=s_eff,
                            preferred=0,
                            weight=140,
                        ))
                else:
                    ground_samples.append(s)
            elif (0.25 < d_z <= 1.50) and s.risk >= 180 and s.steppable <= 64 and dist_cam <= 11.5:
                # Project vertical hazard faces (fallen log, boulders, barricades) back along camera ray.
                dx_v = s.x - cam_x
                dy_v = s.y - cam_y
                z_g = float(z_ref[idx_s])
                offsets = (0.0, 0.25, 0.50) if dist_cam > 1e-6 else (0.0,)
                rx = dx_v / dist_cam if dist_cam > 1e-6 else 0.0
                ry = dy_v / dist_cam if dist_cam > 1e-6 else 0.0
                for back_m in offsets:
                    ground_samples.append(TerrainSample(
                        x=s.x + back_m * rx, y=s.y + back_m * ry, z=z_g,
                        risk=s.risk, steppable=s.steppable, preferred=s.preferred, weight=140,
                    ))
    return san_res, ground_samples


def _compute_alps_chase_view(
    route: SurfaceAlpsRoute,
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
    f_tx = 0.55 * tx + 0.45 * tx2
    f_ty = 0.55 * ty + 0.45 * ty2

    # When approaching or traversing a Y-fork detour, pull back slightly & pan gently toward Branch B.
    near_split = any((fk.s_split - 7.0) <= s_cur <= (fk.s_merge + 4.0) for fk in route.forks)
    s_u, u_cur, _, _, _ = route.project_xy_to_su(float(pos[0]), float(pos[1]))
    dist = 3.25
    if near_split:
        for fk in route.forks:
            if (fk.s_split - 7.0) <= s_cur <= (fk.s_merge + 4.0):
                in_junction = (fk.s_split - 6.0) <= s_cur <= (fk.s_split + 20.0)
                if in_junction:
                    dist = 3.68
                if abs(float(u_cur[0])) > 1.8 and (fk.s_split <= s_cur <= fk.s_merge):
                    du_ds = (float(fk.branch_u(min(fk.s_merge, s_cur + 2.0))) - float(fk.branch_u(max(fk.s_split, s_cur - 2.0)))) / 4.0
                    bx_t = tx + du_ds * nx
                    by_t = ty + du_ds * ny
                    bm = max(math.hypot(bx_t, by_t), 1e-6)
                    f_tx = 0.45 * f_tx + 0.55 * (bx_t / bm)
                    f_ty = 0.45 * f_ty + 0.55 * (by_t / bm)
                break

    trail_yaw = math.atan2(f_ty, f_tx)
    out_sign = -1.0 if (nx * 0.25 + ny * 0.72) >= 0.0 else 1.0
    target_az = math.degrees(trail_yaw) + out_sign * 16.0
    if smooth_az is None:
        new_az = target_az
    else:
        d_az = ((target_az - smooth_az + 180.0) % 360.0) - 180.0
        new_az = smooth_az + max(-az_step_max, min(az_step_max, 0.14 * d_az))

    target_lz = float(pos[2]) + 0.62
    new_lz = target_lz if smooth_lookat is None else (0.65 * float(smooth_lookat[2]) + 0.35 * target_lz)
    new_look = np.array([
        float(pos[0]) + 1.05 * math.cos(trail_yaw),
        float(pos[1]) + 1.05 * math.sin(trail_yaw),
        new_lz,
    ], dtype=np.float64)

    az_rad = math.radians(new_az)
    el_probe = math.radians(-4.2 if dist > 3.4 else -3.5)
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
    field: SurfaceAlpsField,
    out_dir: Path,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    blender_client: BlenderPhotorealClient,
    samples: int = 16,
) -> int:
    smoke_dir = out_dir / "smoke"
    smoke_dir.mkdir(parents=True, exist_ok=True)
    vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
    san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp, timeout_s=30.0)
    print(f"[surface_alps_smoke] SAN health: {san.health()}", flush=True)

    _ensure_blender_scene(blender_client, field)
    engine = _create_alpine_engine(field, pitch_deg=14.0)
    cid = engine._cameras["front_camera"]._cam_id
    route = field.route

    landmarks = (
        ("F1_山溪泥水淹道分岔口", 217.0),
        ("F2_林道倒伏冷杉分岔口", 610.0),
        ("H07_石子坡真3D塌坑", 1007.0),
        ("F3_碎石坡塌方封路分岔", 1090.0),
        ("F4_雪山冰融封路警示牌", 1715.0),
    )
    rows_vis: list[tuple[str, np.ndarray, np.ndarray, SurfaceSanResult, dict[str, dict[str, float]], float]] = []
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
            print(f"[surface_alps_smoke] {title_cn}: vlm={vms:.0f}ms san={sr.infer_ms:.1f}ms pct={sr.argmax_pct}", flush=True)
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

    out_png = smoke_dir / "smoke_surface_alps.png"
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[surface_alps_smoke] saved {out_png}", flush=True)
    return 0


# ---------------------------------------------------------------------------
# Stage B / C: Closed-Loop 3-Segment Hard Gates & Full 2.02 km Expedition
# ---------------------------------------------------------------------------

def _query_baseline_path(
    field: SurfaceAlpsField,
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
    env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
    env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "24"
    env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_rel_z:.4f}"
    env["LINGTU_TERRAIN_SEMANTICS_NON_PREF_WEIGHT"] = "2.8"
    env["LINGTU_TERRAIN_SEMANTICS_UNSTEPPABLE_BONUS"] = "65.0"
    env["LINGTU_TERRAIN_SEMANTICS_BSPLINE_WEIGHT"] = "0.45"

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
            header=_header("map"), client_id="surface_alps_baseline", task_id="base-global",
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


def _pick_rolling_subgoal(cur_s: float, goal_s: float, route: SurfaceAlpsRoute, horizon_m: float = 160.0) -> float:
    """Pick an intermediate sub-goal ~160 m ahead, clear of Y-forks and hazard centers."""
    if goal_s - cur_s <= 205.0:
        return goal_s
    cand = min(goal_s, cur_s + horizon_m)
    for _ in range(4):
        shifted = False
        for fk in route.forks:
            if fk.s_split - 22.0 <= cand <= fk.s_merge + 15.0:
                cand = min(goal_s, fk.s_merge + 18.0)
                shifted = True
        for hz in route.hazards:
            if hz.s_center - 16.0 <= cand <= hz.s_center + 16.0:
                cand = min(goal_s, hz.s_center + 18.0)
                shifted = True
        if not shifted:
            break
    if goal_s - cand < 45.0:
        return goal_s
    return cand


def run_closed_loop(
    field: SurfaceAlpsField,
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
    map_root, map_pcd, static_buckets, live_buckets = _prepare_alps_native_map(field, case_dir)
    map_id = f"{field.scene_id}_map"

    engine = _create_alpine_engine(field, start_s=s_init, max_linear_vel=2.2, pitch_deg=14.0)
    engine._cameras["front_camera"]._config.depth_far = 20.0
    cam_depth_far = float(engine._cameras["front_camera"]._config.depth_far)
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

        baseline_xyz = _query_baseline_path(field, map_root, map_pcd, static_buckets, case_dir, settled_rel_z, goal_s, start_s=s_init)
        if (goal_s - s_init) > 500.0 and len(baseline_xyz) < 10:
            raise RuntimeError("Baseline full 2.0 km OctoPlanner3D route proof failed")

        field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(
            field.map_albedo_rgb, field.map_bounds, field, baseline_xyz[:, :2] if len(baseline_xyz) >= 2 else None
        )

        cid = engine._cameras["front_camera"]._cam_id
        vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
        san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp, timeout_s=10.0)
        pipe = SurfaceTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=9999.0, voxel_size_m=0.25)
        init_frame = engine.get_camera_data("front_camera")
        assert init_frame is not None
        init_c2w = camera_optical_transform(engine.data, cid).copy()
        with blender_lock:
            init_rgb_sm = blender_client.render_onboard(init_c2w, width=224, height=168, fovy_deg=60.0, samples=max(2, cycles_samples))
        init_rgb = cv2.resize(init_rgb_sm, (640, 480), interpolation=cv2.INTER_LINEAR)
        init_labels = _merge_alps_hazards(pipe.refresh_labels(init_rgb))
        pipe.labels = init_labels
        print(f"[{run_tag}] Init VLM ({vlm_model}, {pipe.last_vlm_latency_ms:.0f}ms) labels={list(init_labels.keys())} rel_z={settled_rel_z:.3f}m", flush=True)

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(field.domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "24"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_rel_z:.4f}"
        env["LINGTU_TERRAIN_SEMANTICS_NON_PREF_WEIGHT"] = "1.2"
        env["LINGTU_TERRAIN_SEMANTICS_UNSTEPPABLE_BONUS"] = "65.0"
        env["LINGTU_TERRAIN_SEMANTICS_BSPLINE_WEIGHT"] = "0.85"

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
                lp = _slice_local_cloud(live_buckets, float(st_cur.position[0]), float(st_cur.position[1]), radius_m=13.0, max_pts=2600)
                if len(lp) > 0:
                    cloud_pub.publish_bytes(_encode_pointcloud2(lp))

        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)
        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=10.0)

        for _init_try in range(2):
            try:
                init_san_res, init_samples = _process_alps_rgbd(pipe, init_rgb, init_frame.depth, init_frame.K, init_c2w, field, depth_far=cam_depth_far)
                break
            except (OSError, TimeoutError):
                if _init_try == 1:
                    raise
        if init_samples:
            terrain_pub.publish_samples(init_samples, voxel_size_m=0.25)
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

        final_gx, final_gy, _, _, _, _ = field.route.pose_at_s(goal_s)

        def _build_goal_req(target_s: float, seq_idx: int, continue_motion: bool) -> tuple[NavigationCommandRequest, bytes]:
            tx_g, ty_g, tdx, tdy, _, _ = field.route.pose_at_s(target_s)
            tz_g = field.z_at(tx_g, ty_g) + settled_rel_z
            yaw_g = math.atan2(tdy, tdx)
            req = NavigationCommandRequest(
                header=_header("map"),
                client_id="surface_alps",
                task_id=f"task-{run_tag}-{seq_idx}",
                request_id=f"goal-{run_tag}-{seq_idx}",
                kind=int(NavigationCommandKind.GOAL),
                goal=Pose(position=Point(x=tx_g, y=ty_g, z=tz_g), orientation=_quat_from_yaw_xyzw(yaw_g)),
                max_speed_mps=field.max_speed_mps,
                acceptance_radius_m=0.55,
                continue_motion=continue_motion,
                control_mode=int(NavigationControlMode.AUTONOMY),
                map_path=str(map_pcd),
                map_id=map_id,
                map_frame="map",
            )
            return req, req.encode_cdr()

        rolling_enabled = (goal_s - s_init) > 220.0
        sub_seq = 1
        active_sub_s = _pick_rolling_subgoal(s_init, goal_s, field.route) if rolling_enabled else goal_s
        goal_req, goal_bytes = _build_goal_req(active_sub_s, sub_seq, continue_motion=False)
        active_task_id = goal_req.task_id
        pending_task_id: str | None = None
        pending_sub_s = active_sub_s
        pending_goal_bytes = b""
        pending_acked = False
        last_pending_send = 0.0

        pending_lock = threading.Lock()
        pending_item: tuple[float, float, np.ndarray, SurfaceSanResult, list[TerrainSample], dict[str, Any]] | None = None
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
                    w_rgb_sm = blender_client.render_onboard(w_c2w, width=224, height=168, fovy_deg=60.0, samples=max(2, cycles_samples))
                w_rgb = cv2.resize(w_rgb_sm, (640, 480), interpolation=cv2.INTER_LINEAR)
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
                        s_res, g_samples = _process_alps_rgbd(pipe, w_rgb, w_depth, w_K, w_c2w, field, depth_far=cam_depth_far)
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
                    terrain_pub.publish_samples(g_samples, voxel_size_m=0.25)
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

            if rolling_enabled and goal_active and pending_task_id is None and active_sub_s < goal_s - 0.5:
                in_fork_win = any((fk.s_split - 10.0) <= cur_s <= (fk.s_merge + 4.0) for fk in field.route.forks)
                if (active_sub_s - cur_s) <= (32.0 if in_fork_win else 85.0):
                    next_sub_s = _pick_rolling_subgoal(cur_s, goal_s, field.route)
                    if next_sub_s > active_sub_s + 5.0:
                        sub_seq += 1
                        p_req, p_bytes = _build_goal_req(next_sub_s, sub_seq, continue_motion=True)
                        pending_task_id = p_req.task_id
                        pending_sub_s = next_sub_s
                        pending_goal_bytes = p_bytes
                        pending_acked = False
                        last_pending_send = 0.0

            if pending_task_id is not None and not pending_acked and (now_m - last_pending_send) > 0.50:
                cmd_req_pub.publish_bytes(pending_goal_bytes)
                last_pending_send = now_m

            while (s := goal_status_sub.take()) is not None:
                gs = NavigationGoalStatus.decode_cdr(s.payload)
                if pending_task_id is not None and gs.task_id == pending_task_id:
                    if gs.state == int(NavigationGoalState.PLANNING):
                        pending_acked = True
                    elif gs.state == int(NavigationGoalState.PATH_ACTIVE):
                        active_task_id = pending_task_id
                        active_sub_s = pending_sub_s
                        pending_task_id = None
                        pending_acked = False
                        goal_active = True
                        goal_state_name = "PATH_ACTIVE"
                    elif gs.state == int(NavigationGoalState.REACHED):
                        active_task_id = pending_task_id
                        active_sub_s = pending_sub_s
                        pending_task_id = None
                        pending_acked = False
                        goal_state_name = "REACHED"
                        if active_sub_s >= goal_s - 0.5:
                            goal_reached = True
                    elif gs.state == int(NavigationGoalState.FAILED):
                        raise RuntimeError(f"navd pending sub-goal failed ({gs.reason}) at s={cur_s:.1f}m")
                elif gs.task_id == active_task_id:
                    goal_active = True
                    try:
                        goal_state_name = NavigationGoalState(gs.state).name
                    except ValueError:
                        goal_state_name = str(gs.state)
                    if gs.state == int(NavigationGoalState.REACHED):
                        if active_sub_s >= goal_s - 0.5:
                            goal_reached = True
                    elif gs.state == int(NavigationGoalState.CANCELLED) and gs.reason == "superseded_by_new_goal":
                        pass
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
            if (not san_busy) and (now_m - last_sem_pub_s) >= 0.02:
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

            if goal_reached or (
                goal_active
                and active_sub_s >= goal_s - 0.5
                and math.hypot(final_gx - pos_xy[0], final_gy - pos_xy[1]) <= 0.65
                and cmd_rx_count > 10
            ):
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
        u_rec = np.array([r["u_m"] for r in records], dtype=np.float64) if records else np.zeros(0)
        for hz in field.zones:
            if (s_init - 5.0) <= hz.s_center <= (goal_s + 5.0) and len(traj) >= 2:
                sub_t = traj[np.abs(s_rec - hz.s_center) <= 8.5]
                if len(sub_t) > 0:
                    clearances[hz.zone_id] = round(min(_signed_contour_clearance(float(p[0]), float(p[1]), hz.poly_xy) for p in sub_t) - ROBOT_RADIUS_M, 3)

        forks_taken: dict[str, bool] = {}
        baseline_forks_branch_a: dict[str, bool] = {}
        if len(baseline_xyz) >= 2:
            b_dense = [baseline_xyz[:1, :2]]
            for _bi in range(len(baseline_xyz) - 1):
                p0, p1 = baseline_xyz[_bi, :2], baseline_xyz[_bi + 1, :2]
                seg_len = float(np.hypot(p1[0] - p0[0], p1[1] - p0[1]))
                if seg_len > 1.0:
                    _n_sub = int(math.ceil(seg_len / 1.0))
                    _ts = np.linspace(0.0, 1.0, _n_sub + 1)[1:, None]
                    b_dense.append(p0[None, :] + (p1 - p0)[None, :] * _ts)
                else:
                    b_dense.append(p1[None, :])
            b_xy_dense = np.vstack(b_dense)
            bs_s, bs_u = field.route.project_xy_to_su(b_xy_dense[:, 0], b_xy_dense[:, 1])[:2]
        else:
            bs_s, bs_u = np.zeros(0), np.zeros(0)
        for fk in field.route.forks:
            if (s_init - 5.0) <= fk.s_split and fk.s_merge <= (goal_s + 5.0):
                sub_f = traj[(s_rec >= fk.block_s - 6.0) & (s_rec <= fk.block_s + 6.0)]
                if len(sub_f) > 0:
                    clearances[fk.fork_id] = round(min(_signed_contour_clearance(float(p[0]), float(p[1]), fk.block_poly_xy) for p in sub_f) - ROBOT_RADIUS_M, 3)
                in_win = (s_rec >= fk.s_split + 14.0) & (s_rec <= fk.s_merge - 14.0)
                sgn = 1.0 if fk.u_peak > 0.0 else -1.0
                forks_taken[fk.fork_id] = bool(np.any(in_win) and bool(np.any(u_rec[in_win] * sgn >= 5.0)))
                in_bwin = (bs_s >= fk.s_split + 14.0) & (bs_s <= fk.s_merge - 14.0)
                baseline_forks_branch_a[fk.fork_id] = bool(np.any(in_bwin) and float(np.max(np.abs(bs_u[in_bwin]))) < 2.2)

        d_trail_rec = field.route.nearest_trail_offset(s_rec, u_rec) if len(s_rec) > 0 else np.zeros(0)
        trail_adherence_pct = round(float(100.0 * np.mean(d_trail_rec <= 1.85)) if len(d_trail_rec) > 0 else 0.0, 1)
        max_trail_dev_m = round(float(np.max(d_trail_rec)) if len(d_trail_rec) > 0 else 0.0, 2)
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
            "max_trail_dev_m": max_trail_dev_m,
            "trail_adherence_pct": trail_adherence_pct,
            "forks_taken": forks_taken,
            "baseline_forks_branch_a": baseline_forks_branch_a,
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

def _select_adaptive_frame_indices(records: list[dict[str, Any]], route: SurfaceAlpsRoute) -> tuple[int, np.ndarray]:
    start_ridx = 0
    for idx_r, r_rec in enumerate(records):
        if float(r_rec["speed"]) >= 0.12 and float(r_rec["s_m"]) >= 12.0 and int(r_rec.get("san_idx", -1)) >= 0:
            start_ridx = idx_r
            break

    s_vals = np.array([r["s_m"] for r in records[start_ridx:]], dtype=np.float64)
    w = np.full(len(s_vals), 0.85, dtype=np.float64)
    for fk in route.forks:
        w = np.maximum(w, np.where((s_vals >= fk.s_split - 8.0) & (s_vals <= fk.s_split + 24.0), 6.2, 0.0))
    for hz in route.hazards:
        w = np.maximum(w, np.where((s_vals >= hz.s_center - 10.0) & (s_vals <= hz.s_center + 5.0), 4.2, 0.0))

    w_smooth = np.convolve(w, np.ones(19, dtype=np.float64) / 19.0, mode="same")
    cum_w = np.concatenate([[0.0], np.cumsum(0.5 * (w_smooth[:-1] + w_smooth[1:]))])
    n_frames = 1020
    targets = np.linspace(0.0, float(cum_w[-1]), n_frames)
    rel_idxs = np.clip(np.searchsorted(cum_w, targets, side="left"), 0, len(s_vals) - 1)
    return start_ridx, start_ridx + rel_idxs


def render_expedition_visuals(
    field: SurfaceAlpsField,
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
    engine = _create_alpine_engine(field, pitch_deg=14.0)
    model, data = engine.model, engine.data
    route = field.route

    _, rec_idxs = _select_adaptive_frame_indices(records, route)
    n_vid_frames = len(rec_idxs)
    font_small = _load_font(14, bold=False)

    out_mp4 = art_dir / "surface_alpine_forks_motion.mp4"
    out_gif = art_dir / "surface_alpine_forks_preview.gif"
    out_storyboard = art_dir / "surface_alpine_forks_keyframes.png"
    out_analysis = art_dir / "surface_alpine_forks_analysis.png"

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
    milestone_s = [22.0, 92.0, 220.0, 520.0, 612.0, 926.0, 1093.0, 1352.0, 1718.0]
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

            m_tr = (np.arange(len(full_s)) <= int(ridx)) & (full_s >= s_cur - 55.0)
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
            raise RuntimeError("ffmpeg encoding failed for surface_swiss_alps_motion.mp4")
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
    fig_k.suptitle(f"SURFACE 阿尔卑斯草原山地与石子地 2.0 km 穿越关键帧 ({metrics.get('traveled_dist_m', 0):.0f} m, +{metrics.get('climb_m', 0):.1f} m)", fontsize=14.5, fontweight="bold")
    fig_k.savefig(out_storyboard)
    plt.close(fig_k)

    _render_alps_analysis_figure(field, bundle, out_analysis)
    return {"mp4": str(out_mp4), "gif": str(out_gif), "keyframes": str(out_storyboard), "analysis": str(out_analysis)}


def _render_alps_analysis_figure(field: SurfaceAlpsField, bundle: dict[str, Any], out_png: Path) -> None:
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
    ax_map.plot(traj[:, 0], traj[:, 1], color="#22c55e", lw=2.8, label=f"SURFACE 实走全长 ({metrics.get('traveled_dist_m', 0):.1f} m)")
    for fk in field.route.forks:
        ax_map.plot(fk.block_poly_xy[:, 0], fk.block_poly_xy[:, 1], color="#facc15", lw=2.0)
        b_px, b_py = field.route.pose_at_s(fk.block_s)[:2]
        ax_map.text(b_px, b_py + 7.5, fk.fork_id.split("_")[0], color="#fef08a", fontsize=9.0, fontweight="bold", ha="center", va="bottom",
                    bbox=dict(boxstyle="round,pad=0.16", facecolor="#7c2d12", alpha=0.88, edgecolor="none"))
    for hz in field.zones:
        ax_map.plot(hz.poly_xy[:, 0], hz.poly_xy[:, 1], color="#f97316" if hz.kind in ("scree", "rockfall") else "#ef4444", lw=1.6)
        ax_map.text(hz.center_xy[0], hz.center_xy[1] + 5.0, hz.zone_id, color="white", fontsize=8.5, fontweight="bold", ha="center", va="bottom",
                    bbox=dict(boxstyle="round,pad=0.14", facecolor="#0f172a", alpha=0.82, edgecolor="none"))
    ax_map.text(LAKE_1_CENTER[0], LAKE_1_CENTER[1], "Seealpsee\n高山湖泊", color="#e0f2fe", fontsize=9, fontweight="bold", ha="center", va="center")
    ax_map.text(LAKE_2_CENTER[0], LAKE_2_CENTER[1], "冰碛湖", color="#e0f2fe", fontsize=8.5, fontweight="bold", ha="center", va="center")
    ax_map.scatter([field.start_xy[0]], [field.start_xy[1]], s=90, color="#22c55e", edgecolors="white", lw=1.5, zorder=6, label="起点")
    ax_map.scatter([field.goal_xy[0]], [field.goal_xy[1]], s=110, marker="*", color="#ef4444", edgecolors="white", lw=1.2, zorder=6, label="山脊终点")
    ax_map.set_title("2.02 km SURFACE 阿尔卑斯草原山地 4 大分岔路口与突发阻断动态改道拓扑", fontsize=12.5, fontweight="bold")
    ax_map.set_xlabel("World X (m)")
    ax_map.set_ylabel("World Y (m)")
    ax_map.legend(loc="lower right", fontsize=8.5, framealpha=0.92)

    s_ev_arr = np.array([e["s_m"] for e in san_events], dtype=np.float64)
    hero_s_show = [
        (218.0, "F1 分岔突发泥水淹道改道"),
        (610.0, "F2 分岔林道倒伏冷杉改道"),
        (1090.0, "F3 分岔滑坡巨石与封路护栏"),
        (1715.0, "F4 分岔雪山冰融 DANGER 封路"),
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
    ax_prof.set_title(f"连续高程剖面 (+{metrics.get('climb_m', 0):.1f} m | 循路率={metrics.get('trail_adherence_pct', 0):.1f}% | {metrics.get('san_count', 0)} 帧 SAN)", fontsize=11, fontweight="bold")
    ax_prof.grid(True, linestyle="--", alpha=0.45)
    ax_prof.legend(loc="upper left", fontsize=8.5)

    ax_txt = fig.add_subplot(gs[2, 2:])
    ax_txt.axis("off")
    cls = list((metrics.get("clearances_m") or {}).items())
    cl1 = ", ".join(f"{k}:{v:+.2f}m" for k, v in cls[:8])
    cl2 = ", ".join(f"{k}:{v:+.2f}m" for k, v in cls[8:])
    fk_ok = sum(1 for v in (metrics.get("forks_taken") or {}).values() if v)
    fk_tot = len(metrics.get("forks_taken") or {})
    summary = (
        f"实测全程闭环: goal_reached={metrics.get('goal_reached')}  |  实际路程={metrics.get('traveled_dist_m', 0):.1f} m  |  "
        f"爬升=+{metrics.get('climb_m', 0):.1f} m  |  循碎石路={metrics.get('trail_adherence_pct', 0):.1f}%\n"
        f"在线感知与规划: live SAN={metrics.get('san_count', 0)} 帧 ({metrics.get('san_mean_ms', 0):.1f} ms)  |  "
        f"分岔动态改道={fk_ok}/{fk_tot}  |  重规划={metrics.get('replans', 0)} 次  |  恢复={metrics.get('recoveries', 0)} 次\n"
        f"姿态安全包络: max_roll={metrics.get('max_roll_deg', 0):.1f}°  max_pitch={metrics.get('max_pitch_deg', 0):.1f}°  max_trail_dev={metrics.get('max_trail_dev_m', 0):.2f} m\n"
        f"全路线及分岔阻断净距: {cl1}\n"
        f"                      {cl2}"
    )
    ax_txt.text(0.02, 0.52, summary, va="center", ha="left", fontsize=9.8,
                bbox=dict(boxstyle="round,pad=0.6", facecolor="#f8fafc", edgecolor="#cbd5e1", lw=1.2))
    fig.suptitle("LingTu + SURFACE 阿尔卑斯草原山地与石子地 2.0 km 全程闭环实测分析", fontsize=14.0, fontweight="bold")
    fig.savefig(out_png)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Entry Point
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--work-dir", type=Path, default=WORK_DIR_DEFAULT)
    parser.add_argument("--artifact-dir", type=Path, default=ARTIFACT_DIR_DEFAULT)
    parser.add_argument("--san-url", type=str, default=os.environ.get("LINGTU_SURFACE_SAN_URL", "http://127.0.0.1:18088"))
    parser.add_argument("--vlm-model", type=str, default=DEFAULT_SURFACE_VLM_MODEL)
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
    paths = _prepare_surface_alps_assets(args.work_dir, shared_paths)
    field = build_surface_alps_field(args.work_dir / "scene_surface_alps", paths)

    blender_client: BlenderPhotorealClient | None = None
    try:
        blender_client = BlenderPhotorealClient(args.blender_exe)
        if args.smoke:
            run_smoke(field, args.work_dir, args.san_url, args.vlm_model, args.softmax_temp, blender_client, samples=max(12, args.samples))
        if args.sanity_hard:
            for seg_start, seg_goal, seg_tag, fork_id in (
                (185.0, 305.0, "sanity_f1_flood", "F1_Flood"),
                (575.0, 695.0, "sanity_f2_tree", "F2_FallenTree"),
                (1055.0, 1180.0, "sanity_f3_landslide", "F3_Landslide"),
                (1680.0, 1805.0, "sanity_f4_washout", "F4_Washout"),
            ):
                m_seg = run_closed_loop(
                    field, args.work_dir, start_s=seg_start, goal_s=seg_goal, run_tag=seg_tag,
                    san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                    blender_client=blender_client, cycles_samples=2, save_bundle=False,
                )
                if not m_seg.get("goal_reached"):
                    raise RuntimeError(f"{seg_tag} failed to reach goal: {m_seg}")
                if m_seg.get("recoveries", 0) != 0 or m_seg.get("max_roll_deg", 99.0) >= 15.0 or m_seg.get("max_trail_dev_m", 99.0) >= 3.1:
                    raise RuntimeError(f"{seg_tag} stability/corridor failed: {m_seg}")
                if not (m_seg.get("baseline_forks_branch_a") or {}).get(fork_id, False):
                    raise RuntimeError(f"{seg_tag} static baseline did NOT pick Branch A on {fork_id}: {m_seg}")
                if not (m_seg.get("forks_taken") or {}).get(fork_id, False):
                    raise RuntimeError(f"{seg_tag} live SURFACE did NOT replan onto Branch B on {fork_id}: {m_seg}")
                if m_seg.get("trail_adherence_pct", 0.0) < 75.0:
                    raise RuntimeError(f"{seg_tag} trail adherence below 75%: {m_seg}")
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
