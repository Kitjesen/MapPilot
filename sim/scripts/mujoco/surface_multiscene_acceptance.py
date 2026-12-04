#!/usr/bin/env python3
"""Multi-scene photorealistic MuJoCo closed-loop acceptance for LingTu + SURFACE."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import threading
import time
from typing import Any
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
from matplotlib.colors import ListedColormap, Normalize
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

WT_ROOT = Path(__file__).resolve().parents[3]
SRC_ROOT = WT_ROOT / "src"
for _p in (str(SRC_ROOT), str(WT_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

ZENOH_DLL = WT_ROOT / "build" / "cargo-target" / "release" / "lingtu_zenoh_bus.dll"
if ZENOH_DLL.is_file():
    os.environ.setdefault("LINGTU_ZENOH_BUS_LIB", str(ZENOH_DLL))

MAPCTL_EXE = WT_ROOT / "build" / "maps-windows" / "Release" / "lingtu-mapctl.exe"
CAMPUS_XML = WT_ROOT / "sim" / "packages" / "worlds" / "factory_workshop" / "2.0.0" / "physics" / "campus.xml"
CAMPUS_NATIVE_DIR = WT_ROOT / "sim" / "packages" / "worlds" / "factory_workshop" / "2.0.0" / "visual" / "native"
CAMPUS_SOURCE_PCD = Path(r"C:\Users\99563\data\lingtu\maps\factory_workshop_v2\map.pcd")
POLYHAVEN_DIR = WT_ROOT / "sim" / "library" / "sources" / "polyhaven"
SURFACE_DIR = WT_ROOT / "sim" / "packages" / "worlds" / "factory_park_hf" / "visual" / "surfaces"
INDUSTRIAL_LIB = WT_ROOT / "sim" / "library" / "industrial"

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
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform  # noqa: E402
from sim.scripts.mujoco.surface_live_acceptance import (  # noqa: E402
    _extract_glb_to_obj_and_tex,
    _prepare_pbr_png,
    _puddle_lobe,
)
from sim.scripts.mujoco.terrain_semantics_acceptance import (  # noqa: E402
    MAPD_EXE,
    NAVD_EXE,
    ROBOT_RADIUS_M,
    _encode_pointcloud2,
    _header,
    _quat_from_yaw_xyzw,
    _read_json,
    _rotate_world_to_body_xy,
    _stop_process,
    _wait_json,
    _yaw_from_quat_xyzw,
)
from transport.zenoh_client import QosProfile, ZenohSession  # noqa: E402


@dataclass(frozen=True)
class SceneSpec:
    scene_id: str
    title_cn: str
    group: str  # "campus" or "standalone"
    hazard_style: str
    hazard_cn: str
    start_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    hazard_xy: tuple[float, float]
    hazard_half_xy: tuple[float, float]
    hazard_core_half_xy: tuple[float, float]
    ground_z: float
    domain_id: int


SCENES: tuple[SceneSpec, ...] = (
    SceneSpec(
        scene_id="campus_south_puddle",
        title_cn="厂区南大道积水 (factory_workshop)",
        group="campus",
        hazard_style="campus_puddle",
        hazard_cn="沥青积水真值区",
        start_xy=(33.0, 16.5),
        goal_xy=(43.0, 16.5),
        hazard_xy=(38.0, 16.5),
        hazard_half_xy=(1.05, 0.78),
        hazard_core_half_xy=(0.82, 0.58),
        ground_z=0.02,
        domain_id=241,
    ),
    SceneSpec(
        scene_id="campus_freight_oil",
        title_cn="北货运区油污 (factory_workshop)",
        group="campus",
        hazard_style="campus_oil",
        hazard_cn="货运油污真值区",
        start_xy=(42.0, 72.5),
        goal_xy=(52.0, 72.5),
        hazard_xy=(47.0, 72.5),
        hazard_half_xy=(1.05, 0.78),
        hazard_core_half_xy=(0.82, 0.58),
        ground_z=0.02,
        domain_id=242,
    ),
    SceneSpec(
        scene_id="campus_cnc_coolant",
        title_cn="CNC 室内车间冷却液泄漏 (factory_workshop)",
        group="campus",
        hazard_style="campus_coolant",
        hazard_cn="冷却液泄漏真值区",
        start_xy=(35.0, 64.0),
        goal_xy=(45.0, 64.0),
        hazard_xy=(40.0, 64.0),
        hazard_half_xy=(1.05, 0.78),
        hazard_core_half_xy=(0.82, 0.58),
        ground_z=0.0,
        domain_id=243,
    ),
    SceneSpec(
        scene_id="forest_mud_trail",
        title_cn="户外林间泥泞土路 (standalone)",
        group="standalone",
        hazard_style="forest_mud",
        hazard_cn="深泥坑真值区",
        start_xy=(22.0, 6.5),
        goal_xy=(32.0, 6.5),
        hazard_xy=(27.0, 6.5),
        hazard_half_xy=(1.15, 0.85),
        hazard_core_half_xy=(0.88, 0.64),
        ground_z=0.0,
        domain_id=244,
    ),
    SceneSpec(
        scene_id="construction_wet_concrete",
        title_cn="施工路段湿水泥砂浆坑 (standalone)",
        group="standalone",
        hazard_style="construction_slurry",
        hazard_cn="湿水泥坑真值区",
        start_xy=(22.0, 6.5),
        goal_xy=(32.0, 6.5),
        hazard_xy=(27.0, 6.5),
        hazard_half_xy=(1.15, 0.85),
        hazard_core_half_xy=(0.88, 0.64),
        ground_z=0.0,
        domain_id=245,
    ),
)

_PALETTE = [
    (0.95, 0.78, 0.15),
    (0.12, 0.45, 0.95),
    (0.30, 0.78, 0.30),
    (0.85, 0.25, 0.20),
    (0.55, 0.40, 0.25),
    (0.75, 0.35, 0.85),
    (0.15, 0.75, 0.80),
    (0.55, 0.55, 0.65),
]


def _contour_xy(cx: float, cy: float, hx: float, hy: float, n: int = 160) -> np.ndarray:
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    r = _puddle_lobe(ang)
    nx = r * 1.04 * np.cos(ang)
    ny = r * 1.00 * np.sin(ang)
    return np.column_stack([cx + nx * hx, cy - ny * hy])


def _signed_contour_clearance(x: float, y: float, poly: np.ndarray) -> float:
    p_next = np.roll(poly, -1, axis=0)
    vx = p_next[:, 0] - poly[:, 0]
    vy = p_next[:, 1] - poly[:, 1]
    seg_len_sq = vx * vx + vy * vy
    t = np.clip(((x - poly[:, 0]) * vx + (y - poly[:, 1]) * vy) / np.maximum(seg_len_sq, 1e-12), 0.0, 1.0)
    dx = x - (poly[:, 0] + t * vx)
    dy = y - (poly[:, 1] + t * vy)
    min_dist = float(np.sqrt(np.min(dx * dx + dy * dy)))
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = float(poly[i, 0]), float(poly[i, 1])
        x2, y2 = float(poly[(i + 1) % n, 0]), float(poly[(i + 1) % n, 1])
        if (y1 > y) != (y2 > y):
            x_int = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_int:
                inside = not inside
    return -min_dist if inside else min_dist


def _recenter_baked_obj(
    src_obj: Path,
    src_png: Path,
    out_obj: Path,
    out_png: Path,
    max_tex_px: int = 1024,
) -> None:
    if out_obj.is_file() and out_png.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    lines = src_obj.read_text(encoding="utf-8", errors="ignore").splitlines(keepends=True)
    verts = []
    for line in lines:
        if line.startswith("v "):
            p = line.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
    arr = np.asarray(verts, dtype=np.float64)
    cx = 0.5 * float(arr[:, 0].min() + arr[:, 0].max())
    cy = 0.5 * float(arr[:, 1].min() + arr[:, 1].max())
    zmin = float(arr[:, 2].min())

    shifted: list[str] = []
    for line in lines:
        if line.startswith("v "):
            p = line.split()
            shifted.append(
                f"v {float(p[1]) - cx:.5f} {float(p[2]) - cy:.5f} {float(p[3]) - zmin:.5f}\n"
            )
        else:
            shifted.append(line)
    out_obj.write_text("".join(shifted), encoding="utf-8")
    _prepare_pbr_png(src_png, out_png, max_px=max_tex_px)


def _write_boulder_obj(out_obj: Path, rx: float = 0.62, ry: float = 0.50, rz: float = 0.42) -> None:
    if out_obj.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    rings, sectors = 20, 28
    verts, uvs, norms, faces = [], [], [], []
    for i in range(rings + 1):
        v = i / rings
        phi = v * math.pi
        for j in range(sectors + 1):
            u = j / sectors
            theta = u * 2.0 * math.pi
            sx = math.sin(phi) * math.cos(theta)
            sy = math.sin(phi) * math.sin(theta)
            sz = math.cos(phi)
            bump = (
                1.0
                + 0.14 * math.sin(3.0 * theta + 0.4) * math.sin(2.0 * phi)
                + 0.09 * math.cos(5.0 * phi - 2.0 * theta)
                + 0.06 * math.sin(7.0 * theta + 3.0 * phi)
            )
            px, py, pz = rx * sx * bump, ry * sy * bump, max(-0.22 * rz, rz * sz * bump)
            verts.append((px, py, pz))
            uvs.append((u * 2.0, v))
            n_len = max(math.sqrt(sx * sx + sy * sy + sz * sz), 1e-6)
            norms.append((sx / n_len, sy / n_len, sz / n_len))
    zmin = min(p[2] for p in verts)
    verts = [(x, y, z - zmin) for x, y, z in verts]

    stride = sectors + 1
    for i in range(rings):
        for j in range(sectors):
            a = i * stride + j + 1
            b = (i + 1) * stride + j + 1
            c = (i + 1) * stride + (j + 1) + 1
            d = i * stride + (j + 1) + 1
            faces.append((a, b, c))
            faces.append((a, c, d))

    lines = ["# Procedural displaced boulder\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _write_jersey_barrier_obj(
    out_obj: Path,
    length: float = 2.0,
    w_bot: float = 0.58,
    w_mid: float = 0.28,
    w_top: float = 0.18,
    h_foot: float = 0.16,
    h_tot: float = 0.84,
) -> None:
    if out_obj.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    hx = 0.5 * length
    profile = [
        (-0.5 * w_bot, 0.0),
        (-0.5 * w_mid, h_foot),
        (-0.5 * w_top, h_tot),
        (0.5 * w_top, h_tot),
        (0.5 * w_mid, h_foot),
        (0.5 * w_bot, 0.0),
    ]
    lines = ["# Tapered concrete Jersey road barrier\n"]
    v_idx = 1
    vt_idx = 1
    face_lines: list[str] = []

    def add_quad(p0: tuple[float, float, float], p1: tuple[float, float, float], p2: tuple[float, float, float], p3: tuple[float, float, float], uv_scale: tuple[float, float]) -> None:
        nonlocal v_idx, vt_idx
        for p in (p0, p1, p2, p3):
            lines.append(f"v {p[0]:.5f} {p[1]:.5f} {p[2]:.5f}\n")
        for u, v in ((0.0, 0.0), (uv_scale[0], 0.0), (uv_scale[0], uv_scale[1]), (0.0, uv_scale[1])):
            lines.append(f"vt {u:.5f} {v:.5f}\n")
        a, b, c, d = v_idx, v_idx + 1, v_idx + 2, v_idx + 3
        ta, tb, tc, td = vt_idx, vt_idx + 1, vt_idx + 2, vt_idx + 3
        face_lines.append(f"f {a}/{ta} {b}/{tb} {c}/{tc}\n")
        face_lines.append(f"f {a}/{ta} {c}/{tc} {d}/{td}\n")
        v_idx += 4
        vt_idx += 4

    for i in range(len(profile)):
        y0, z0 = profile[i]
        y1, z1 = profile[(i + 1) % len(profile)]
        add_quad((-hx, y0, z0), (hx, y0, z0), (hx, y1, z1), (-hx, y1, z1), (1.0, 0.5))

    for sx in (-hx, hx):
        c0, c1, c2, c3 = (sx, profile[0][0], profile[0][1]), (sx, profile[1][0], profile[1][1]), (sx, profile[4][0], profile[4][1]), (sx, profile[5][0], profile[5][1])
        u0, u1, u2, u3 = (sx, profile[1][0], profile[1][1]), (sx, profile[2][0], profile[2][1]), (sx, profile[3][0], profile[3][1]), (sx, profile[4][0], profile[4][1])
        if sx < 0:
            add_quad(c3, c2, c1, c0, (0.4, 0.2))
            add_quad(u3, u2, u1, u0, (0.4, 0.6))
        else:
            add_quad(c0, c1, c2, c3, (0.4, 0.2))
            add_quad(u0, u1, u2, u3, (0.4, 0.6))

    lines.extend(face_lines)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _generate_corridor_strip_png(
    style: str,
    tile_path: Path,
    strip_size_xy: tuple[float, float],
    haz_half_xy: tuple[float, float],
    out_png: Path,
    *,
    tile_scale_m: float = 3.6,
    albedo_gain: float = 1.0,
) -> None:
    """Build seamless 2048x512 corridor road/trail strip with an organic hazard at center."""
    if out_png.is_file():
        return
    out_png.parent.mkdir(parents=True, exist_ok=True)
    h, w = 512, 2048
    rng = np.random.default_rng(abs(hash(style)) % 100_000)

    tile_sq = Image.open(tile_path).convert("RGB").resize((512, 512), Image.Resampling.BILINEAR)
    tile_arr = np.asarray(tile_sq, dtype=np.float64)
    # Mirror-tile along X so seams at every tile boundary disappear completely.
    mir_x = np.concatenate([tile_arr, tile_arr[:, ::-1, :]], axis=1)
    n_rep_x = max(1, int(math.ceil(strip_size_xy[0] / tile_scale_m)))
    tiled = np.tile(mir_x, (1, n_rep_x, 1))[:, :w, :]
    base = np.asarray(
        Image.fromarray(np.clip(tiled, 0, 255).astype(np.uint8)).resize((w, h), Image.Resampling.BILINEAR),
        dtype=np.float64,
    ) * albedo_gain

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    wx_rel = (xx / (w - 1) - 0.5) * strip_size_xy[0]
    wy_rel = -(yy / (h - 1) - 0.5) * strip_size_xy[1]

    if style == "forest_mud":
        # Uniform earthy brown-tan footpath from desaturated rocky_terrain (no green moss bias).
        gray = base.mean(axis=2, keepdims=True)
        base = gray * np.array([1.08, 0.90, 0.66]) + np.array([18.0, 10.0, 2.0]) + rng.normal(0.0, 2.5, (h, w, 1))
    elif style == "campus_coolant":
        # Concrete expansion joints and yellow industrial aisle safety stripes.
        seam = (np.abs(((wx_rel + 1.5) % 3.0) - 1.5) < 0.025) | (np.abs(wy_rel) < 0.02)
        base[seam] *= 0.72
        stripe = np.abs(np.abs(wy_rel) - 1.55) < 0.07
        base[stripe] = np.array([196.0, 156.0, 28.0])
    else:
        # Subtle dashed white road centerline outside the central hazard region.
        dash = (np.abs(wy_rel) < 0.055) & (((wx_rel + 0.6) % 2.4) < 1.1)
        base[dash] = np.clip(base[dash] * 0.35 + 135.0, 0.0, 235.0)

    nx = wx_rel / haz_half_xy[0]
    ny = -wy_rel / haz_half_xy[1]
    dist = np.hypot(nx / 1.04, ny / 1.00) / _puddle_lobe(np.arctan2(ny, nx))
    core_mask = np.clip((1.0 - dist) * 14.0, 0.0, 1.0)
    halo_ring = np.clip((1.12 - dist) * 9.0, 0.0, 1.0) * (1.0 - core_mask)

    sky_ref = np.clip(0.62 - 0.38 * ny, 0.0, 1.0)
    shimmer = np.sin(wx_rel * 5.0) * 4.0 + np.cos(wy_rel * 11.0) * 3.0 + rng.normal(0.0, 1.8, (h, w))

    if style == "campus_puddle":
        haz = np.stack(
            [36.0 + 62.0 * sky_ref + shimmer, 72.0 + 74.0 * sky_ref + shimmer, 112.0 + 92.0 * sky_ref + shimmer],
            axis=-1,
        )
        ring = base * 0.52
    elif style == "campus_oil":
        # Dark glossy oil-water spill: deep black-blue liquid body with sky glint & subtle iridescence.
        phase = 4.2 * np.hypot(nx * 0.85, ny * 1.1) + 1.5 * np.sin(2.5 * nx - 2.0 * ny)
        swirl = 0.5 + 0.5 * np.sin(phase)
        haz = np.stack(
            [32.0 + 70.0 * sky_ref + 14.0 * np.sin(phase) + shimmer,
             58.0 + 82.0 * sky_ref + 10.0 * np.sin(phase + 2.1) + shimmer,
             92.0 + 106.0 * sky_ref + 18.0 * np.sin(phase + 4.2) + shimmer],
            axis=-1,
        )
        haz = haz * (0.78 + 0.22 * swirl[:, :, None])
        ring = base * 0.40
    elif style == "campus_coolant":
        # Deep reflective blue-teal industrial coolant spill with crisp dark wet rim on concrete.
        haz = np.stack(
            [24.0 + 62.0 * sky_ref + shimmer, 96.0 + 70.0 * sky_ref + shimmer, 138.0 + 78.0 * sky_ref + shimmer],
            axis=-1,
        )
        ring = base * 0.44
    elif style == "forest_mud":
        # Standing muddy rainwater bog on packed dirt trail: reflects blue-grey sky inside muddy brown banks.
        swirl = 0.5 + 0.5 * np.sin(3.2 * nx + 2.4 * ny)
        haz = np.stack(
            [54.0 + 58.0 * sky_ref - 14.0 * swirl + shimmer,
             66.0 + 64.0 * sky_ref - 10.0 * swirl + shimmer,
             62.0 + 86.0 * sky_ref - 20.0 * swirl + shimmer],
            axis=-1,
        )
        ring = base * 0.44
    else:
        raise ValueError(f"Unsupported strip style: {style}")

    blended = (
        base * (1.0 - np.maximum(core_mask, halo_ring))[:, :, None]
        + ring * halo_ring[:, :, None]
        + haz * core_mask[:, :, None]
    )
    Image.fromarray(np.clip(np.rint(blended), 0, 255).astype(np.uint8), mode="RGB").save(out_png)


def _generate_hazard_png(style: str, bg_source: Path | tuple[int, int, int], out_png: Path) -> None:
    if out_png.is_file():
        return
    out_png.parent.mkdir(parents=True, exist_ok=True)
    h, w = 512, 512
    rng = np.random.default_rng(abs(hash(style)) % 100_000)

    if isinstance(bg_source, tuple):
        base = np.empty((h, w, 3), dtype=np.float64)
        base[:, :] = np.asarray(bg_source, dtype=np.float64) + rng.normal(0.0, 5.5, (h, w, 1))
    else:
        base = np.asarray(
            Image.open(bg_source).convert("RGB").resize((w, h), Image.Resampling.BILINEAR),
            dtype=np.float64,
        )

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    nx = (xx / (w - 1) - 0.5) * 2.0
    ny = (yy / (h - 1) - 0.5) * 2.0
    dist = np.hypot(nx / 1.04, ny / 1.00) / _puddle_lobe(np.arctan2(ny, nx))
    core_mask = np.clip((1.0 - dist) * 14.0, 0.0, 1.0)
    halo_ring = np.clip((1.12 - dist) * 9.0, 0.0, 1.0) * (1.0 - core_mask)

    trowel = np.sin(nx * 14.0 + 0.8 * np.sin(ny * 6.0)) * 7.0 + rng.normal(0.0, 2.5, (h, w))
    wet_sheen = np.exp(-((nx - 0.10) ** 2 + (ny + 0.12) ** 2) / 0.25) * 36.0
    haz = np.stack([68.0 + wet_sheen + trowel, 74.0 + wet_sheen + trowel, 79.0 + wet_sheen * 1.1 + trowel], axis=-1)
    mortar_ring = np.empty_like(base)
    mortar_ring[:, :] = np.array([158.0, 155.0, 146.0])
    ring = mortar_ring * 0.72 + base * 0.28

    blended = (
        base * (1.0 - np.maximum(core_mask, halo_ring))[:, :, None]
        + ring * halo_ring[:, :, None]
        + haz * core_mask[:, :, None]
    )
    Image.fromarray(np.clip(np.rint(blended), 0, 255).astype(np.uint8), mode="RGB").save(out_png)


def _prepare_all_assets(cache_dir: Path) -> dict[str, Path]:
    cache_dir.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}

    pbr_sources = {
        "asphalt": SURFACE_DIR / "asphalt_02_base.jpg",
        "grass": SURFACE_DIR / "aerial_grass_rock_base.jpg",
        "concrete": SURFACE_DIR / "concrete_floor_worn_001_base.jpg",
        "hangar_concrete": POLYHAVEN_DIR / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_diff_4k.jpg",
        "rocky_trail": POLYHAVEN_DIR / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_diff_2k.jpg",
        "rock_tex": POLYHAVEN_DIR / "rock_09" / "2k" / "textures" / "rock_09_diff_2k.jpg",
        "barrier_tex": POLYHAVEN_DIR / "concrete_road_barrier" / "2k" / "textures" / "concrete_road_barrier_diff_2k.jpg",
    }
    for key, src in pbr_sources.items():
        dst = cache_dir / f"{key}.png"
        _prepare_pbr_png(src, dst, max_px=1024)
        paths[key] = dst

    for name, rel_glb, height_m in (
        ("forklift", "forklift/1.0.0/model.glb", 2.05),
        ("barrel", "ph_barrel/1.0.0/model.glb", 0.88),
        ("waste_container", "waste_container/1.0.0/model.glb", 1.25),
        ("fire_hydrant", "fire_hydrant/1.0.0/model.glb", 0.82),
        ("storage_cart", "ph_storage_cart/1.0.0/model.glb", 1.38),
        ("electrical_cabinet", "electrical_cabinet/1.0.0/model.glb", 1.55),
        ("hvac", "hvac/1.0.0/model.glb", 1.35),
    ):
        obj_p = cache_dir / f"{name}.obj"
        tex_p = cache_dir / f"{name}_tex.png"
        _extract_glb_to_obj_and_tex(INDUSTRIAL_LIB / rel_glb, obj_p, tex_p, height_m)
        paths[f"{name}_obj"] = obj_p
        paths[f"{name}_tex"] = tex_p

    for key, stem in (
        ("tree_pine", "exterior_tree_0"),
        ("tree_airy", "exterior_tree_airy_0"),
        ("shrub", "exterior_shrub_0"),
        ("delivery_truck", "exterior_delivery_truck_0"),
        ("parked_car", "exterior_parked_car_0"),
        ("pallet_cargo", "exterior_pallet_cargo_0"),
    ):
        obj_p = cache_dir / f"{key}.obj"
        tex_p = cache_dir / f"{key}_tex.png"
        _recenter_baked_obj(
            CAMPUS_NATIVE_DIR / f"{stem}.obj",
            CAMPUS_NATIVE_DIR / f"{stem}.png",
            obj_p,
            tex_p,
        )
        paths[f"{key}_obj"] = obj_p
        paths[f"{key}_tex"] = tex_p

    boulder_obj = cache_dir / "boulder.obj"
    _write_boulder_obj(boulder_obj)
    paths["boulder_obj"] = boulder_obj

    barrier_obj = cache_dir / "road_barrier.obj"
    _write_jersey_barrier_obj(barrier_obj)
    paths["road_barrier_obj"] = barrier_obj

    _generate_corridor_strip_png("campus_puddle", paths["asphalt"], (14.0, 3.6), (1.05, 0.78), cache_dir / "strip_campus_puddle.png", albedo_gain=0.80)
    _generate_corridor_strip_png("campus_oil", paths["asphalt"], (14.0, 3.6), (1.05, 0.78), cache_dir / "strip_campus_oil.png", albedo_gain=0.80)
    _generate_corridor_strip_png("campus_coolant", paths["concrete"], (14.0, 3.6), (1.05, 0.78), cache_dir / "strip_campus_coolant.png", albedo_gain=0.84)
    _generate_corridor_strip_png("forest_mud", paths["rocky_trail"], (14.0, 4.4), (1.15, 0.85), cache_dir / "strip_forest_mud.png", albedo_gain=1.00)
    _generate_hazard_png("construction_slurry", paths["asphalt"], cache_dir / "haz_construction_slurry.png")
    paths["strip_campus_puddle"] = cache_dir / "strip_campus_puddle.png"
    paths["strip_campus_oil"] = cache_dir / "strip_campus_oil.png"
    paths["strip_campus_coolant"] = cache_dir / "strip_campus_coolant.png"
    paths["strip_forest_mud"] = cache_dir / "strip_forest_mud.png"
    paths["haz_construction_slurry"] = cache_dir / "haz_construction_slurry.png"
    return paths


def _write_binary_pcd(dst_pcd: Path, pts: np.ndarray) -> None:
    dst_pcd.parent.mkdir(parents=True, exist_ok=True)
    pts_f32 = np.ascontiguousarray(pts[:, :3], dtype="<f4")
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {len(pts_f32)}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(pts_f32)}\n"
        "DATA binary\n"
    ).encode("ascii")
    with dst_pcd.open("wb") as f:
        f.write(header)
        f.write(pts_f32.tobytes())


def _crop_binary_pcd_xyz(
    src_pcd: Path,
    dst_pcd: Path,
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    zlim: tuple[float, float] = (-0.5, 4.5),
) -> int:
    with src_pcd.open("rb") as f:
        n_pts = 0
        while True:
            line = f.readline().decode("ascii", errors="replace").strip()
            if line.startswith("POINTS "):
                n_pts = int(line.split()[1])
            elif line.startswith("DATA "):
                break
        pts = np.fromfile(f, dtype="<f4", count=n_pts * 3).reshape(-1, 3)

    mask = (
        (pts[:, 0] >= xlim[0]) & (pts[:, 0] <= xlim[1])
        & (pts[:, 1] >= ylim[0]) & (pts[:, 1] <= ylim[1])
        & (pts[:, 2] >= zlim[0]) & (pts[:, 2] <= zlim[1])
    )
    cropped = pts[mask]
    _write_binary_pcd(dst_pcd, cropped)
    return int(len(cropped))


def _write_flat_corridor_pcd(
    dst_pcd: Path,
    xlim: tuple[float, float] = (14.0, 40.0),
    ylim: tuple[float, float] = (-1.0, 14.0),
    z_ground: float = 0.0,
    wall_height: float = 3.0,
    step: float = 0.18,
) -> int:
    xs = np.arange(xlim[0], xlim[1] + 1e-6, step, dtype=np.float32)
    ys = np.arange(ylim[0], ylim[1] + 1e-6, step, dtype=np.float32)
    zs = np.arange(z_ground, wall_height + 1e-6, step, dtype=np.float32)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    ground = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, z_ground, dtype=np.float32)])

    walls: list[np.ndarray] = []
    for y_wall in (ylim[0], ylim[1]):
        wx, wz = np.meshgrid(xs, zs, indexing="ij")
        walls.append(np.column_stack([wx.ravel(), np.full(wx.size, y_wall, dtype=np.float32), wz.ravel()]))
    for x_wall in (xlim[0], xlim[1]):
        wy, wz = np.meshgrid(ys, zs, indexing="ij")
        walls.append(np.column_stack([np.full(wy.size, x_wall, dtype=np.float32), wy.ravel(), wz.ravel()]))

    pts = np.vstack([ground, *walls]).astype(np.float32)
    _write_binary_pcd(dst_pcd, pts)
    return int(len(pts))


def _prepare_native_map(spec: SceneSpec, case_dir: Path) -> tuple[Path, Path]:
    map_id = f"{spec.scene_id}_map"
    map_root = case_dir / "map_root"
    map_dir = map_root / map_id
    map_pcd = map_dir / "map.pcd"

    if spec.group == "campus":
        _crop_binary_pcd_xyz(
            CAMPUS_SOURCE_PCD,
            map_pcd,
            xlim=(spec.start_xy[0] - 8.0, spec.goal_xy[0] + 8.0),
            ylim=(spec.start_xy[1] - 7.0, spec.start_xy[1] + 7.0),
            zlim=(-0.5, 4.5),
        )
    else:
        _write_flat_corridor_pcd(map_pcd, xlim=(14.0, 40.0), ylim=(-1.0, 14.0), z_ground=spec.ground_z)

    cmd = [
        str(MAPCTL_EXE),
        "build",
        map_id,
        "--map-root",
        str(map_root),
        "--resolution",
        "0.15",
        "--support-dilation-cells",
        "1",
        "--free-layers-above",
        "3",
        "--free-dilation-cells",
        "1",
        "--frame",
        "map",
        "--source-profile",
        f"surface_{spec.scene_id}",
        "--data-source",
        "mujoco",
        "--slam-source",
        "none",
        "--localization-source",
        "mujoco_ground_truth_pose",
        "--mapping-source",
        "surface_multiscene_acceptance",
    ]
    res = subprocess.run(cmd, cwd=WT_ROOT, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"lingtu-mapctl build failed for {map_id}: {res.stdout}\n{res.stderr}")
    return map_root, map_pcd


def _build_campus_multi_xml(out_dir: Path, paths: dict[str, Path]) -> Path:
    tree = ET.parse(CAMPUS_XML)
    root = tree.getroot()
    asset = root.find("asset")
    worldbody = root.find("worldbody")
    assert asset is not None and worldbody is not None

    base_dir = CAMPUS_XML.parent
    for tag in ("mesh", "texture"):
        for el in asset.findall(tag):
            fval = el.attrib.get("file")
            if fval and not Path(fval).is_absolute():
                el.attrib["file"] = str((base_dir / fval).resolve())

    # Raise outdoor strips above visual_site_mark lane stripes (~0.025m) so stripes don't slice hazards.
    campus_hazards = [
        ("campus_south_puddle", paths["strip_campus_puddle"], "38.0 16.5 0.028", "7.0 1.80 0.002", "0.52"),
        ("campus_freight_oil", paths["strip_campus_oil"], "47.0 72.5 0.028", "7.0 1.80 0.002", "0.52"),
        ("campus_cnc_coolant", paths["strip_campus_coolant"], "40.0 64.0 0.009", "7.0 1.80 0.002", "0.52"),
    ]
    for hname, tex_p, pos_str, size_str, emis in campus_hazards:
        ET.SubElement(asset, "texture", {"name": f"tex_{hname}", "type": "2d", "file": str(tex_p)})
        ET.SubElement(
            asset,
            "material",
            {
                "name": f"mat_{hname}",
                "texture": f"tex_{hname}",
                "emission": emis,
                "specular": "0.14",
                "shininess": "0.25",
            },
        )
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": f"visual_{hname}",
                "type": "box",
                "pos": pos_str,
                "size": size_str,
                "material": f"mat_{hname}",
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            },
        )

    # Place a chemical/oil barrel at the edge of the north freight oil zone for clear industrial context.
    ET.SubElement(asset, "mesh", {"name": "mesh_campus_barrel", "file": str(paths["barrel_obj"].resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_campus_barrel", "type": "2d", "file": str(paths["barrel_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_campus_barrel", "texture": "tex_campus_barrel", "emission": "0.58", "specular": "0.12"})
    ET.SubElement(
        worldbody,
        "geom",
        {"name": "visual_freight_barrel", "type": "mesh", "mesh": "mesh_campus_barrel", "material": "mat_campus_barrel", "pos": "47.8 76.4 0.02", "group": "2", "contype": "0", "conaffinity": "0"},
    )

    out_xml = out_dir / "campus_surface_multi.xml"
    tree.write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def _make_standalone_root(paths: dict[str, Path], sky_rgb1: str, sky_rgb2: str, ground_mat: str) -> tuple[ET.Element, ET.Element, ET.Element]:
    root = ET.Element("mujoco", {"model": "lingtu_surface_scene"})
    ET.SubElement(root, "compiler", {"angle": "radian", "autolimits": "true"})
    ET.SubElement(root, "option", {"gravity": "0 0 -9.81", "timestep": "0.005", "integrator": "Euler", "solver": "Newton", "iterations": "100"})
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "headlight", {"diffuse": "0.52 0.54 0.56", "ambient": "0.34 0.36 0.38", "specular": "0.10 0.10 0.10"})
    ET.SubElement(vis, "rgba", {"haze": "0.74 0.84 0.94 1"})
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", {"name": "tex_sky", "type": "skybox", "builtin": "gradient", "rgb1": sky_rgb1, "rgb2": sky_rgb2, "width": "512", "height": "512"})
    worldbody = ET.SubElement(root, "worldbody")

    ET.SubElement(
        worldbody,
        "geom",
        {"name": "ground_main", "type": "box", "pos": "27.0 6.5 -0.05", "size": "16.0 10.0 0.05", "material": ground_mat, "conaffinity": "1", "condim": "3"},
    )
    # Matching perimeter boundary walls (match _write_flat_corridor_pcd).
    for wname, wpos, wsize in (
        ("wall_south", "27.0 -1.0 1.5", "13.2 0.12 1.5"),
        ("wall_north", "27.0 14.0 1.5", "13.2 0.12 1.5"),
        ("wall_west", "14.0 6.5 1.5", "0.12 7.6 1.5"),
        ("wall_east", "40.0 6.5 1.5", "0.12 7.6 1.5"),
    ):
        ET.SubElement(worldbody, "geom", {"name": wname, "type": "box", "pos": wpos, "size": wsize, "rgba": "0.35 0.38 0.35 0.0", "conaffinity": "1"})

    robot = ET.SubElement(worldbody, "body", {"name": "robot_placeholder", "pos": "22.0 6.5 0.50"})
    ET.SubElement(robot, "freejoint", {"name": "robot_root"})
    ET.SubElement(robot, "geom", {"name": "chassis", "type": "box", "size": "0.42 0.28 0.10", "rgba": "0.2 0.4 0.7 1", "mass": "22", "conaffinity": "1"})
    ET.SubElement(robot, "inertial", {"pos": "0 0 0", "mass": "22", "diaginertia": "0.78 1.18 1.18"})

    ET.SubElement(worldbody, "light", {"name": "sun", "pos": "18 -6 22", "dir": "0.25 0.15 -1", "diffuse": "0.95 0.92 0.84", "specular": "0.25 0.25 0.22", "castshadow": "true"})
    ET.SubElement(worldbody, "light", {"name": "sky_fill", "pos": "28 6 12", "dir": "0 0 -1", "diffuse": "0.36 0.40 0.44", "specular": "0.05 0.05 0.05"})
    return root, asset, worldbody


def _add_mesh_asset(asset: ET.Element, name: str, obj_p: Path, tex_p: Path, shin: str = "0.10", spec: str = "0.12") -> None:
    ET.SubElement(asset, "mesh", {"name": f"mesh_{name}", "file": str(obj_p.resolve())})
    ET.SubElement(asset, "texture", {"name": f"tex_{name}", "type": "2d", "file": str(tex_p.resolve())})
    ET.SubElement(asset, "material", {"name": f"mat_{name}", "texture": f"tex_{name}", "shininess": shin, "specular": spec})


def _add_tex_mat(asset: ET.Element, name: str, img_p: Path, repeat: str = "1 1", shin: str = "0.05", spec: str = "0.05") -> None:
    ET.SubElement(asset, "texture", {"name": f"tex_{name}", "type": "2d", "file": str(img_p.resolve())})
    ET.SubElement(asset, "material", {"name": f"mat_{name}", "texture": f"tex_{name}", "texrepeat": repeat, "shininess": shin, "specular": spec})


def _build_forest_mud_xml(case_dir: Path, paths: dict[str, Path]) -> Path:
    root, asset, wb = _make_standalone_root(paths, "0.34 0.64 0.94", "0.84 0.92 0.98", "mat_grass")
    _add_tex_mat(asset, "grass", paths["grass"], repeat="16 10", shin="0.02", spec="0.02")
    _add_tex_mat(asset, "trail_strip", paths["strip_forest_mud"], repeat="1 1", shin="0.35", spec="0.25")

    _add_mesh_asset(asset, "tree_pine", paths["tree_pine_obj"], paths["tree_pine_tex"])
    _add_mesh_asset(asset, "tree_airy", paths["tree_airy_obj"], paths["tree_airy_tex"])
    _add_mesh_asset(asset, "shrub", paths["shrub_obj"], paths["shrub_tex"])
    _add_mesh_asset(asset, "boulder", paths["boulder_obj"], paths["rock_tex"])

    ET.SubElement(wb, "geom", {"name": "dirt_trail_strip", "type": "box", "pos": "27.0 6.5 0.003", "size": "7.0 2.20 0.002", "material": "mat_trail_strip", "contype": "0", "conaffinity": "0"})

    props = [
        ("tree_n1", "tree_pine", "26.2 10.8 0.00", "0 0 0.4"),
        ("tree_n2", "tree_airy", "30.8 10.5 0.00", "0 0 -0.8"),
        ("tree_n3", "tree_pine", "35.0 10.2 0.00", "0 0 1.2"),
        ("tree_s1", "tree_airy", "27.4 2.2 0.00", "0 0 0.2"),
        ("tree_s2", "tree_pine", "32.5 2.4 0.00", "0 0 -0.6"),
        ("tree_s3", "tree_pine", "36.2 3.8 0.00", "0 0 0.9"),
        ("tree_e1", "tree_airy", "38.2 7.8 0.00", "0 0 0.3"),
        ("shrub_n1", "shrub", "25.4 9.5 0.00", "0 0 0.1"),
        ("shrub_n2", "shrub", "29.0 9.6 0.00", "0 0 1.4"),
        ("shrub_n3", "shrub", "33.4 9.5 0.00", "0 0 0.7"),
        ("shrub_s1", "shrub", "26.0 3.4 0.00", "0 0 2.0"),
        ("shrub_s2", "shrub", "29.8 3.4 0.00", "0 0 0.5"),
        ("shrub_s3", "shrub", "33.8 3.5 0.00", "0 0 1.1"),
        ("rock_1", "boulder", "25.2 3.7 0.00", "0 0 0.3"),
        ("rock_2", "boulder", "28.8 9.4 0.00", "0 0 1.9"),
        ("rock_3", "boulder", "31.4 3.6 0.00", "0 0 2.6"),
        ("rock_4", "boulder", "34.6 9.3 0.00", "0 0 0.8"),
    ]
    for gname, pname, pos_str, euler_str in props:
        ET.SubElement(wb, "geom", {"name": gname, "type": "mesh", "mesh": f"mesh_{pname}", "material": f"mat_{pname}", "pos": pos_str, "euler": euler_str, "group": "2", "contype": "0", "conaffinity": "0"})

    out_xml = case_dir / "scene_forest_mud.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def _build_construction_xml(case_dir: Path, paths: dict[str, Path]) -> Path:
    root, asset, wb = _make_standalone_root(paths, "0.38 0.63 0.92", "0.86 0.93 0.99", "mat_hangar")
    _add_tex_mat(asset, "hangar", paths["hangar_concrete"], repeat="8 5", shin="0.04", spec="0.05")
    _add_tex_mat(asset, "asphalt", paths["asphalt"], repeat="14 2", shin="0.06", spec="0.08")
    _add_tex_mat(asset, "concrete", paths["concrete"], repeat="12 1", shin="0.04", spec="0.05")
    _add_tex_mat(asset, "slurry_pit", paths["haz_construction_slurry"], repeat="1 1", shin="0.48", spec="0.38")

    _add_mesh_asset(asset, "road_barrier", paths["road_barrier_obj"], paths["barrier_tex"])
    _add_mesh_asset(asset, "forklift", paths["forklift_obj"], paths["forklift_tex"])
    _add_mesh_asset(asset, "elec_cab", paths["electrical_cabinet_obj"], paths["electrical_cabinet_tex"])
    _add_mesh_asset(asset, "hvac", paths["hvac_obj"], paths["hvac_tex"])
    _add_mesh_asset(asset, "barrel", paths["barrel_obj"], paths["barrel_tex"])
    _add_mesh_asset(asset, "waste", paths["waste_container_obj"], paths["waste_container_tex"])
    _add_mesh_asset(asset, "truck", paths["delivery_truck_obj"], paths["delivery_truck_tex"])

    ET.SubElement(wb, "geom", {"name": "work_road", "type": "box", "pos": "27.0 6.5 0.002", "size": "14.5 1.90 0.002", "material": "mat_asphalt", "contype": "0", "conaffinity": "0"})
    for cname, cy in (("curb_s", 4.52), ("curb_n", 8.48)):
        ET.SubElement(wb, "geom", {"name": cname, "type": "box", "pos": f"27.0 {cy:.2f} 0.035", "size": "14.5 0.12 0.035", "material": "mat_concrete", "contype": "0", "conaffinity": "0"})

    ET.SubElement(wb, "geom", {"name": "visual_wet_concrete", "type": "box", "pos": "27.0 6.5 0.006", "size": "1.15 0.85 0.003", "material": "mat_slurry_pit", "contype": "0", "conaffinity": "0"})

    props = [
        ("bar_n1", "road_barrier", "25.4 9.05 0.00", "0 0 0.0"),
        ("bar_n2", "road_barrier", "28.6 9.05 0.00", "0 0 0.05"),
        ("bar_s1", "road_barrier", "26.2 3.95 0.00", "0 0 -0.04"),
        ("bar_s2", "road_barrier", "30.4 3.95 0.00", "0 0 0.0"),
        ("cab_n", "elec_cab", "31.5 9.80 0.00", "0 0 -1.57"),
        ("hvac_s", "hvac", "28.2 3.20 0.00", "0 0 0.4"),
        ("barrel_1", "barrel", "26.8 4.42 0.00", "0 0 0.0"),
        ("barrel_2", "barrel", "27.5 8.58 0.00", "0 0 0.8"),
        ("waste_s", "waste", "32.4 3.40 0.00", "0 0 0.45"),
        ("fork_n", "forklift", "33.5 9.80 0.00", "0 0 -1.0"),
        ("truck_end", "truck", "36.8 6.50 0.00", "0 0 1.57"),
    ]
    for gname, pname, pos_str, euler_str in props:
        ET.SubElement(wb, "geom", {"name": gname, "type": "mesh", "mesh": f"mesh_{pname}", "material": f"mat_{pname}", "pos": pos_str, "euler": euler_str, "contype": "0", "conaffinity": "0"})

    out_xml = case_dir / "scene_construction.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def _create_standalone_engine(scene_xml: Path, start_xy: tuple[float, float], ground_z: float, *, with_camera: bool = True) -> MuJoCoEngine:
    cfg = RobotConfig.default_thunder_v4()
    cfg.init_position = [start_xy[0], start_xy[1], ground_z + 0.50]
    cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
    cam_cfgs = [CameraConfig(name="front_camera", width=640, height=480, fovy=60.0, render_depth=True)] if with_camera else []
    eng = MuJoCoEngine(
        robot_config=cfg,
        world_config=WorldConfig(scene_xml=str(scene_xml)),
        lidar_config=LidarConfig(),
        camera_configs=cam_cfgs,
        drive_mode="kinematic",
        headless=True,
    )
    eng.load(str(scene_xml))
    return eng


def _run_smoke_all(
    specs: list[SceneSpec],
    out_dir: Path,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
) -> int:
    smoke_dir = out_dir / "smoke"
    if smoke_dir.exists():
        shutil.rmtree(smoke_dir, ignore_errors=True)
    smoke_dir.mkdir(parents=True, exist_ok=True)
    paths = _prepare_all_assets(out_dir / "_asset_cache")

    vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
    san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
    print(f"[smoke_multi] SAN health: {san.health()}", flush=True)

    campus_eng: MuJoCoEngine | None = None
    if any(s.group == "campus" for s in specs):
        campus_xml = _build_campus_multi_xml(smoke_dir, paths)
        campus_eng = _create_standalone_engine(campus_xml, specs[0].start_xy, specs[0].ground_z, with_camera=True)

    records: list[dict[str, Any]] = []
    try:
        for spec in specs:
            if spec.group == "campus":
                assert campus_eng is not None
                eng = campus_eng
                cam_x = spec.hazard_xy[0] - 2.9
                eng._robot_cfg.init_position = [cam_x, spec.start_xy[1], spec.ground_z + 0.50]
                eng._robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
                own_eng = False
            else:
                xml_p = (
                    _build_forest_mud_xml(smoke_dir, paths)
                    if spec.scene_id == "forest_mud_trail"
                    else _build_construction_xml(smoke_dir, paths)
                )
                cam_x = spec.hazard_xy[0] - 2.9
                eng = _create_standalone_engine(xml_p, (cam_x, spec.start_xy[1]), spec.ground_z, with_camera=True)
                own_eng = True

            try:
                eng.reset()
                for _ in range(5):
                    eng.step(VelocityCommand(0.0, 0.0, 0.0))
                frame = eng.get_camera_data("front_camera")
                assert frame is not None
                rgb = frame.rgb.copy()
                depth = frame.depth.copy()
                cam_id = eng._cameras["front_camera"].cam_id
                cam_to_world = camera_optical_transform(eng._data, cam_id)
                K = frame.K.copy()
            finally:
                if own_eng:
                    eng.close()

            desc, labels, vlm_ms = vlm.analyze(rgb)
            san_res = san.segment(rgb, labels, softmax_temperature=softmax_temp)
            pipe = SurfaceTerrainPipeline(vlm=vlm, san=san)
            pipe.labels = labels
            _, samples = pipe.process_rgbd_frame(
                rgb, depth, K, cam_to_world, stride=6, min_depth=0.35, max_depth=5.5,
                z_min=spec.ground_z - 0.25, z_max=spec.ground_z + 0.50, publish=False,
            )
            hx, hy = spec.hazard_xy
            cx_h, cy_h = spec.hazard_core_half_xy
            in_haz = [s for s in samples if (hx - cx_h) <= s.x <= (hx + cx_h) and (hy - cy_h) <= s.y <= (hy + cy_h)]
            out_haz = [s for s in samples if not ((hx - cx_h - 0.35) <= s.x <= (hx + cx_h + 0.35) and (hy - cy_h - 0.35) <= s.y <= (hy + cy_h + 0.35))]
            r_in = float(np.mean([s.risk / 255.0 for s in in_haz])) if in_haz else -1.0
            r_out = float(np.mean([s.risk / 255.0 for s in out_haz])) if out_haz else -1.0
            print(
                f"[smoke_multi] {spec.scene_id:26s} VLM({vlm_ms:.0f}ms) SAN({san_res.infer_ms:.1f}ms) "
                f"in_haz={len(in_haz)}(risk={r_in:.3f}) out={len(out_haz)}(risk={r_out:.3f}) desc={desc!r}",
                flush=True,
            )
            print(f"             labels={json.dumps(labels)}", flush=True)
            print(f"             pct={san_res.argmax_pct}", flush=True)
            records.append({"spec": spec, "rgb": rgb, "san_res": san_res, "labels": labels, "vlm_ms": vlm_ms, "desc": desc, "r_in": r_in, "r_out": r_out})
    finally:
        if campus_eng is not None:
            campus_eng.close()

    n = len(records)
    fig, axs = plt.subplots(n, 4, figsize=(20.0, 4.1 * n), dpi=150, constrained_layout=True)
    if n == 1:
        axs = np.asarray([axs])
    for row, rec in enumerate(records):
        spec = rec["spec"]
        rgb = rec["rgb"]
        san_res = rec["san_res"]
        axs[row, 0].imshow(rgb)
        lbl_str = "\n".join(f"{k}: r={v['risk']:.1f} p={v['preferred_area']:.1f}" for k, v in list(rec["labels"].items())[:6])
        axs[row, 0].text(0.02, 0.96, f"{vlm_model} ({rec['vlm_ms']:.0f}ms)\n{lbl_str}", transform=axs[row, 0].transAxes, va="top", fontsize=6.5, bbox=dict(boxstyle="round,pad=0.25", facecolor="white", alpha=0.88))
        axs[row, 0].set_title(f"{spec.title_cn} | RGB", fontsize=10, fontweight="bold")
        axs[row, 0].axis("off")

        n_cls = max(1, len(san_res.vocab))
        cols = [_PALETTE[i % len(_PALETTE)] for i in range(n_cls)]
        axs[row, 1].imshow(rgb)
        axs[row, 1].imshow(san_res.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
        handles = [patches.Patch(facecolor=cols[i], edgecolor="black", lw=0.4, label=f"{name} ({san_res.argmax_pct.get(name, 0.0):.1f}%)") for i, name in enumerate(san_res.vocab)]
        axs[row, 1].legend(handles=handles, loc="upper left", fontsize=6.2, framealpha=0.88, ncol=2)
        axs[row, 1].set_title(f"SAN Argmax ({san_res.infer_ms:.1f} ms)", fontsize=10, fontweight="bold")
        axs[row, 1].axis("off")

        for col_i, (arr, t_lbl) in enumerate(((san_res.risk / 255.0, f"SAN risk (in={rec['r_in']:.2f}, out={rec['r_out']:.2f})"), (san_res.preferred / 255.0, "SAN preferred_area")), start=2):
            axs[row, col_i].imshow(rgb)
            im = axs[row, col_i].imshow(arr, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
            axs[row, col_i].set_title(t_lbl, fontsize=10, fontweight="bold")
            axs[row, col_i].axis("off")
            fig.colorbar(im, ax=axs[row, col_i], fraction=0.046, pad=0.02)

    out_png = smoke_dir / "smoke_all_scenes.png"
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[smoke_multi] saved {out_png}", flush=True)
    return 0


def _run_scene_closed_loop(
    spec: SceneSpec,
    out_dir: Path,
    paths: dict[str, Path],
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    timeout_s: float,
    shared_campus_engine: MuJoCoEngine | None,
) -> tuple[dict[str, Any], dict[str, Any], Path]:
    print(f"[surface_multi] === starting '{spec.scene_id}' (domain={spec.domain_id}) ===", flush=True)
    case_dir = out_dir / spec.scene_id
    if case_dir.exists():
        shutil.rmtree(case_dir, ignore_errors=True)
    case_dir.mkdir(parents=True, exist_ok=True)

    map_root, map_pcd = _prepare_native_map(spec, case_dir)
    map_id = f"{spec.scene_id}_map"

    if shared_campus_engine is not None:
        engine = shared_campus_engine
        own_engine = False
        engine._robot_cfg.init_position = [spec.start_xy[0], spec.start_xy[1], spec.ground_z + 0.50]
        engine._robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
    else:
        xml_p = (
            _build_forest_mud_xml(case_dir, paths)
            if spec.scene_id == "forest_mud_trail"
            else _build_construction_xml(case_dir, paths)
        )
        engine = _create_standalone_engine(xml_p, spec.start_xy, spec.ground_z, with_camera=True)
        own_engine = True

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    session: ZenohSession | None = None
    terrain_pub: TerrainSemanticsPublisher | None = None
    navd_stop = case_dir / "navd.stop"
    mapd_stop = case_dir / "mapd.stop"
    navd_status = case_dir / "navd.status.json"
    mapd_status = case_dir / "mapd.status.json"

    collected_samples: list[TerrainSample] = []
    viz_capture: dict[str, Any] = {}
    san_thread: threading.Thread | None = None

    try:
        init_state = engine.reset()
        settled_z = float(init_state.position[2])
        goal_xyz = [spec.goal_xy[0], spec.goal_xy[1], settled_z]

        for _ in range(5):
            init_state = engine.step(VelocityCommand(0.0, 0.0, 0.0))
        init_frame = engine.get_camera_data("front_camera")
        assert init_frame is not None

        vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
        san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
        pipe = SurfaceTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=0.0)
        init_labels = pipe.refresh_labels(init_frame.rgb)
        print(
            f"[surface_multi] [{spec.scene_id}] Start VLM ({vlm_model}, {pipe.last_vlm_latency_ms:.0f}ms) "
            f"desc={pipe.last_description!r} labels={list(init_labels.keys())}",
            flush=True,
        )

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(spec.domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "32"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_z:.4f}"

        mapd_log = (case_dir / "mapd.log").open("wb")
        mapd_proc = subprocess.Popen(
            [
                str(MAPD_EXE),
                "--domain-id", str(spec.domain_id),
                "--map-root", str(map_root),
                "--status-file", str(mapd_status),
                "--stop-file", str(mapd_stop),
                "--state-hz", "5.0",
                "--map-hz", "10.0",
                "--cloud-hz", "10.0",
                "--scene-hz", "1.0",
            ],
            stdout=mapd_log,
            stderr=subprocess.STDOUT,
            env=env,
        )

        navd_log = (case_dir / "navd.log").open("wb")
        navd_proc = subprocess.Popen(
            [
                str(NAVD_EXE),
                "--domain-id", str(spec.domain_id),
                "--control-mode", "autonomy",
                "--tick-hz", "30",
                "--status-s", "0.15",
                "--max-speed-mps", "1.0",
                "--max-accel-mps2", "2.0",
                "--goal-reached-m", "0.30",
                "--map", str(map_pcd),
                "--map-id", map_id,
                "--map-frame", "map",
                "--require-localization-health", "false",
                "--octo-support-height-m", f"{settled_z:.4f}",
                "--status-file", str(navd_status),
                "--stop-file", str(navd_stop),
            ],
            stdout=navd_log,
            stderr=subprocess.STDOUT,
            env=env,
        )

        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=12.0)
        _wait_json(mapd_status, lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")), timeout_s=12.0)

        session = ZenohSession(domain_id=spec.domain_id)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        driver_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_req_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)

        cmd_vel_sub = session.declare_subscriber("rt/nav/cmd_vel", QosProfile.FINAL_VELOCITY_COMMAND)
        goal_status_sub = session.declare_subscriber("rt/nav/goal/status", QosProfile.COMMAND_ACK)
        global_path_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)
        terrain_pub = TerrainSemanticsPublisher(domain_id=spec.domain_id, session=session)

        def publish_sensors(st_cur: Any, s_idx: int) -> None:
            yaw = _yaw_from_quat_xyzw(st_cur.orientation)
            vx_b, vy_b = _rotate_world_to_body_xy(float(st_cur.linear_velocity[0]), float(st_cur.linear_velocity[1]), yaw)
            odom_pub.publish_bytes(
                Odometry(
                    header=_header("map"),
                    child_frame_id="body",
                    pose=PoseWithCovariance(
                        pose=Pose(
                            position=Point(x=float(st_cur.position[0]), y=float(st_cur.position[1]), z=float(st_cur.position[2])),
                            orientation=_quat_from_yaw_xyzw(yaw),
                        )
                    ),
                    twist=TwistWithCovariance(
                        twist=Twist(
                            linear=Vector3(x=vx_b, y=vy_b, z=0.0),
                            angular=Vector3(x=0.0, y=0.0, z=float(st_cur.angular_velocity[2])),
                        )
                    ),
                ).encode_cdr()
            )
            tf_pub.publish_bytes(
                TFMessage(
                    transforms=[
                        TransformStamped(
                            header=_header("map"),
                            child_frame_id="odom",
                            transform=Transform(translation=Vector3(0.0, 0.0, 0.0), rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)),
                        )
                    ]
                ).encode_cdr()
            )
            if s_idx % 5 == 0:
                driver_pub.publish_bytes(
                    DriverControlState(
                        header=_header("body"),
                        connected=True,
                        ready=True,
                        motors_enabled=True,
                        control_assured=True,
                        lease_valid=True,
                        lease_remaining_ms=5000,
                        zero_output=False,
                        fsm="walking",
                        owner="autonomous",
                        owner_id="navd",
                    ).encode_cdr()
                )
                pts = engine.get_lidar_points(sample_count=4000)
                if len(pts) > 0:
                    cloud_pub.publish_bytes(_encode_pointcloud2(pts))

        st = init_state
        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)

        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=10.0)

        goal_req = NavigationCommandRequest(
            header=_header("map"),
            client_id="mujoco_surface_multi",
            task_id=f"task-{spec.scene_id}",
            request_id=f"goal-{spec.scene_id}-1",
            kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=goal_xyz[0], y=goal_xyz[1], z=goal_xyz[2]), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=1.0,
            acceptance_radius_m=0.30,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd),
            map_id=map_id,
            map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        last_goal_send = 0.0
        goal_active = False
        goal_reached = False
        goal_state_name = "INIT"
        global_path_xy: list[list[float]] = []
        trajectory: list[list[float]] = [[float(st.position[0]), float(st.position[1]), float(st.position[2])]]
        cmd_vel = VelocityCommand(0.0, 0.0, 0.0)
        cmd_rx_count = 0

        cam_id = engine._cameras["front_camera"].cam_id
        san_infer_times: list[float] = []
        live_trigger_x: float | None = None
        last_sem_pub_s = 0.0
        best_haz_pct = -1.0
        pending_lock = threading.Lock()
        pending_result: tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, SurfaceSanResult, list[TerrainSample]] | None = None

        def _san_worker(trig_x: float, w_rgb: np.ndarray, w_depth: np.ndarray, w_K: np.ndarray, w_c2w: np.ndarray) -> None:
            nonlocal pending_result
            s_res, g_samples = pipe.process_rgbd_frame(
                w_rgb, w_depth, w_K, w_c2w, stride=6, min_depth=0.40, max_depth=5.4,
                z_min=spec.ground_z - 0.25, z_max=spec.ground_z + 0.45, weight=220, publish=False,
            )
            with pending_lock:
                pending_result = (trig_x, w_rgb, w_depth, w_K, w_c2w, s_res, g_samples)

        def _drain_pending() -> None:
            nonlocal pending_result, live_trigger_x, best_haz_pct, viz_capture, last_sem_pub_s
            with pending_lock:
                item = pending_result
                pending_result = None
            if item is None:
                return
            trig_x, p_rgb, p_depth, p_K, p_c2w, san_res, ground_samples = item
            if terrain_pub is not None and ground_samples:
                terrain_pub.publish_samples(ground_samples, voxel_size_m=0.15)
            san_infer_times.append(san_res.infer_ms)
            collected_samples.extend(ground_samples)
            haz_pct = sum(
                san_res.argmax_pct.get(lbl.replace("_", " "), san_res.argmax_pct.get(lbl, 0.0))
                for lbl, vals in pipe.labels.items()
                if vals["risk"] >= 0.7 and lbl not in ("wall", "building", "ceiling", "fence")
            )
            if live_trigger_x is None:
                live_trigger_x = trig_x
                print(
                    f"[surface_multi] [{spec.scene_id}] First live SAN ({san_res.infer_ms:.1f}ms) at x={trig_x:.2f}m: "
                    f"pct={san_res.argmax_pct} samples={len(ground_samples)}",
                    flush=True,
                )
            if not viz_capture or (trig_x <= spec.hazard_xy[0] - 1.3 and haz_pct > best_haz_pct):
                best_haz_pct = haz_pct
                viz_capture = {
                    "trigger_x": trig_x,
                    "first_trigger_x": live_trigger_x,
                    "rgb": p_rgb,
                    "depth": p_depth,
                    "K": p_K,
                    "cam_to_world": p_c2w,
                    "san_res": san_res,
                    "first_samples": ground_samples,
                    "vlm_desc": pipe.last_description,
                    "vlm_labels": pipe.labels,
                    "vlm_latency_ms": pipe.last_vlm_latency_ms,
                }
            last_sem_pub_s = time.monotonic()

        t0 = time.monotonic()
        next_tick = t0
        step_idx = 0
        reached_hold_steps = 0
        san_x_min = spec.start_xy[0] + 0.8
        san_x_max = spec.hazard_xy[0] - 0.5

        while time.monotonic() - t0 < timeout_s:
            now_m = time.monotonic()
            _drain_pending()

            if not goal_active and now_m - last_goal_send > 0.35:
                cmd_req_pub.publish_bytes(goal_bytes)
                last_goal_send = now_m

            while (s := goal_status_sub.take()) is not None:
                gs = NavigationGoalStatus.decode_cdr(s.payload)
                if gs.task_id == goal_req.task_id:
                    goal_active = True
                    goal_state_name = (
                        NavigationGoalState(gs.state).name
                        if gs.state in NavigationGoalState._value2member_map_
                        else str(gs.state)
                    )
                    if gs.state == int(NavigationGoalState.REACHED):
                        goal_reached = True

            while (s := global_path_sub.take()) is not None:
                path_msg = CdrPath.decode_cdr(s.payload)
                if path_msg.poses:
                    global_path_xy = [[p.pose.position.x, p.pose.position.y] for p in path_msg.poses]
                    goal_active = True

            while (s := cmd_vel_sub.take()) is not None:
                fvc = FinalVelocityCommand.decode_cdr(s.payload)
                cmd_vel = VelocityCommand(linear_x=float(fvc.twist.linear.x), linear_y=float(fvc.twist.linear.y), angular_z=float(fvc.twist.angular.z))
                cmd_rx_count += 1

            if (
                (san_thread is None or not san_thread.is_alive())
                and len(san_infer_times) < 14
                and (now_m - last_sem_pub_s >= 0.22)
            ):
                cur_x = float(st.position[0])
                cur_yaw = _yaw_from_quat_xyzw(st.orientation)
                if san_x_min <= cur_x <= san_x_max and abs(cur_yaw) <= 0.18:
                    frame = engine.get_camera_data("front_camera")
                    if frame is not None:
                        cam_to_world = camera_optical_transform(engine._data, cam_id)
                        san_thread = threading.Thread(
                            target=_san_worker,
                            args=(cur_x, frame.rgb.copy(), frame.depth.copy(), frame.K.copy(), cam_to_world.copy()),
                            daemon=True,
                        )
                        san_thread.start()

            st = engine.step(cmd_vel)
            step_idx += 1
            publish_sensors(st, step_idx)

            px, py, pz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            if (px - trajectory[-1][0]) ** 2 + (py - trajectory[-1][1]) ** 2 >= 0.04 ** 2:
                trajectory.append([px, py, pz])

            dist_goal = math.hypot(px - spec.goal_xy[0], py - spec.goal_xy[1])
            reached_hold_steps = reached_hold_steps + 1 if dist_goal <= 0.35 else 0
            if goal_reached or reached_hold_steps >= 15:
                goal_reached = True
                for _ in range(10):
                    st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                    publish_sensors(st, step_idx)
                    time.sleep(0.02)
                break

            next_tick += 0.02
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()

        final_nav_status = _read_json(navd_status)
        final_map_status = _read_json(mapd_status)

        poly = _contour_xy(spec.hazard_xy[0], spec.hazard_xy[1], spec.hazard_half_xy[0], spec.hazard_half_xy[1])
        clearances = [_signed_contour_clearance(pt[0], pt[1], poly) for pt in trajectory]
        min_center_clearance = min(clearances)
        crossed_hazard = min_center_clearance < 0.0
        max_lat_offset = max(abs(pt[1] - spec.start_xy[1]) for pt in trajectory)
        end_xy = trajectory[-1][:2]
        goal_err_m = math.hypot(end_xy[0] - spec.goal_xy[0], end_xy[1] - spec.goal_xy[1])

        sem_bin = case_dir / "collected_semantics.bin"
        write_terrain_semantics_bin(sem_bin, collected_samples, resolution_m=0.15)

        res: dict[str, Any] = {
            "scene_id": spec.scene_id,
            "title_cn": spec.title_cn,
            "group": spec.group,
            "domain_id": spec.domain_id,
            "settled_z": round(settled_z, 4),
            "goal_reached": bool(goal_reached),
            "goal_state": goal_state_name,
            "goal_err_m": round(goal_err_m, 3),
            "elapsed_s": round(time.monotonic() - t0, 2),
            "trajectory_points": len(trajectory),
            "trajectory_xy": [[round(p[0], 3), round(p[1], 3)] for p in trajectory],
            "global_path_xy": [[round(p[0], 3), round(p[1], 3)] for p in global_path_xy],
            "crossed_hazard": bool(crossed_hazard),
            "min_center_clearance_m": round(min_center_clearance, 3),
            "min_body_clearance_m": round(min_center_clearance - ROBOT_RADIUS_M, 3),
            "max_lateral_offset_m": round(max_lat_offset, 3),
            "cmd_rx_count": cmd_rx_count,
            "live_trigger_x_m": round(live_trigger_x, 3) if live_trigger_x is not None else None,
            "san_frames": len(san_infer_times),
            "san_mean_ms": round(float(np.mean(san_infer_times)), 2) if san_infer_times else None,
            "total_surface_samples": len(collected_samples),
            "navd_live_cells": int(final_nav_status.get("terrain_semantics_live_cells", 0)),
            "mapd_live_cells": int(final_map_status.get("terrain_live_cells", 0)),
            "safety_brakes": int((final_nav_status.get("counters") or {}).get("safety_brakes", 0)),
            "vlm_model": vlm_model,
            "vlm_latency_ms": viz_capture.get("vlm_latency_ms", pipe.last_vlm_latency_ms),
            "vlm_description": viz_capture.get("vlm_desc", pipe.last_description),
            "vlm_labels": viz_capture.get("vlm_labels", pipe.labels),
        }
        print(
            f"[surface_multi] '{spec.scene_id}' done: reached={res['goal_reached']} err={res['goal_err_m']}m "
            f"crossed={res['crossed_hazard']} min_clr={res['min_center_clearance_m']}m "
            f"lat={res['max_lateral_offset_m']}m live={res['navd_live_cells']} san={res['san_frames']}",
            flush=True,
        )
        return res, viz_capture, sem_bin
    finally:
        if san_thread is not None and san_thread.is_alive():
            san_thread.join(timeout=3.0)
        try:
            if terrain_pub is not None:
                terrain_pub.close()
        except Exception:
            pass
        try:
            if session is not None:
                session.close()
        except Exception:
            pass
        _stop_process(navd_proc, navd_stop)
        _stop_process(mapd_proc, mapd_stop)
        if own_engine:
            try:
                engine.close()
            except Exception:
                pass


def _draw_voxel_overlay(ax: Any, spec: SceneSpec, voxels: list[Any], res_m: float, poly: np.ndarray, first_samples: list[TerrainSample], *, show_colorbar: bool = True, fig: Any = None) -> None:
    ax.set_facecolor("#F1F5F9")
    cmap_cost = plt.get_cmap("YlOrRd")
    norm_cost = Normalize(vmin=1.0, vmax=21.0)
    x0, x1 = spec.start_xy[0] - 0.5, spec.goal_xy[0] - 0.5
    y0, y1 = spec.start_xy[1] - 2.0, spec.start_xy[1] + 2.0
    for c in voxels:
        cx, cy, cz = c.ix * res_m, c.iy * res_m, (c.iz + 0.5) * res_m
        if not (x0 <= cx <= x1 and y0 <= cy <= y1) or abs(cz - spec.ground_z) > 0.35 or c.observed < 32:
            continue
        r, s, p = c.risk / 255.0, c.steppable / 255.0, c.preferred / 255.0
        mult = max(1.0, 1.0 + 6.0 * r + 2.0 * (1.0 - p) + (12.0 if s < 0.25 and r > 0.70 else 0.0))
        ax.add_patch(patches.Rectangle((cx, cy), res_m, res_m, facecolor=cmap_cost(norm_cost(mult)), edgecolor="none", alpha=0.92, zorder=2))
    if show_colorbar and fig is not None:
        sm = plt.cm.ScalarMappable(cmap=cmap_cost, norm=norm_cost)
        sm.set_array([])
        fig.colorbar(sm, ax=ax, fraction=0.046, pad=0.02).set_label("体素代价倍率 cost_multiplier")
    ax.add_patch(patches.Polygon(poly, closed=True, facecolor="none", edgecolor="#0284C7", ls="--", lw=1.6, zorder=4, label=spec.hazard_cn))
    pts = np.array([[s.x, s.y] for s in first_samples if s.risk >= 140], dtype=np.float64)
    if len(pts) > 0:
        ax.scatter(pts[:, 0], pts[:, 1], s=8, c="#7C2D12", alpha=0.82, zorder=5, label=f"高风险 3D 点 ({len(pts)})")
    ax.set_xlim(spec.start_xy[0], spec.goal_xy[0] - 0.8)
    ax.set_ylim(spec.start_xy[1] - 1.8, spec.start_xy[1] + 1.8)
    ax.set_aspect("equal", adjustable="box")


def _draw_trajectory(ax: Any, spec: SceneSpec, res: dict[str, Any], poly: np.ndarray) -> None:
    ax.set_facecolor("#F8FAFC")
    tr = np.asarray(res["trajectory_xy"], dtype=np.float64)
    y_lo = min(spec.start_xy[1] - 2.0, float(tr[:, 1].min()) - 0.6)
    y_hi = max(spec.start_xy[1] + 2.0, float(tr[:, 1].max()) + 0.6)
    ax.add_patch(patches.Rectangle((spec.start_xy[0] - 1.0, y_lo), 12.0, y_hi - y_lo, facecolor="#E2E8F0", edgecolor="#CBD5E1", lw=0.8, zorder=1))
    ax.add_patch(patches.Polygon(poly, closed=True, facecolor="#EF4444", alpha=0.28, edgecolor="#DC2626", lw=1.6, zorder=2, label=spec.hazard_cn))
    ax.plot([spec.start_xy[0], spec.goal_xy[0]], [spec.start_xy[1], spec.goal_xy[1]], ":", color="#64748B", lw=1.6, zorder=3, label="无语义直线")
    ax.plot(tr[:, 0], tr[:, 1], "-", color="#059669", lw=2.5, zorder=5, label=f"SURFACE 实走 (clr={res['min_center_clearance_m']:.2f}m)")
    if res.get("live_trigger_x_m") is not None:
        idx = int(np.argmin(np.abs(tr[:, 0] - float(res["live_trigger_x_m"]))))
        ax.scatter([tr[idx, 0]], [tr[idx, 1]], s=65, marker="^", color="#F59E0B", edgecolor="#111827", zorder=6, label="SAN 触发点")
    ax.scatter([spec.start_xy[0]], [spec.start_xy[1]], s=65, color="#16A34A", edgecolor="#064E3B", zorder=6)
    ax.scatter([spec.goal_xy[0]], [spec.goal_xy[1]], s=85, marker="*", color="#DC2626", edgecolor="#7F1D1D", zorder=6)
    ax.set_xlim(spec.start_xy[0] - 0.5, spec.goal_xy[0] + 0.5)
    ax.set_ylim(y_lo, y_hi)
    ax.set_aspect("equal", adjustable="box")


def _render_scene_6panel(spec: SceneSpec, viz: dict[str, Any], sem_bin: Path, res: dict[str, Any], out_png: Path) -> None:
    res_m, voxels = read_terrain_semantics_bin(sem_bin)
    rgb = viz["rgb"]
    san_res: SurfaceSanResult = viz["san_res"]
    vlm_labels: dict[str, dict[str, float]] = viz["vlm_labels"]
    poly = _contour_xy(spec.hazard_xy[0], spec.hazard_xy[1], spec.hazard_half_xy[0], spec.hazard_half_xy[1])

    fig, axes = plt.subplots(2, 3, figsize=(18.0, 10.2), dpi=170, constrained_layout=True)
    ax = axes[0, 0]
    ax.imshow(rgb)
    lbl_lines = "\n".join(f"  {k}: risk={v['risk']:.2f}, step={v['steppable']:.2f}, pref={v['preferred_area']:.2f}" for k, v in list(vlm_labels.items())[:7])
    ax.text(0.02, 0.97, f"VLM ({res['vlm_model']}, {viz['vlm_latency_ms']:.0f} ms):\n{lbl_lines}", transform=ax.transAxes, va="top", fontsize=7.4, bbox=dict(boxstyle="round,pad=0.35", facecolor="white", alpha=0.90, edgecolor="#94A3B8"))
    ax.set_title(f"(a) MuJoCo 实景 + Kimi VLM (x={viz['trigger_x']:.2f}m)", fontsize=10.8, fontweight="bold")
    ax.axis("off")

    ax = axes[0, 1]
    n_cls = max(1, len(san_res.vocab))
    cols = [_PALETTE[i % len(_PALETTE)] for i in range(n_cls)]
    ax.imshow(rgb)
    ax.imshow(san_res.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
    handles = [patches.Patch(facecolor=cols[i], edgecolor="black", lw=0.5, label=f"{name} ({san_res.argmax_pct.get(name, 0.0):.1f}%)") for i, name in enumerate(san_res.vocab)]
    ax.legend(handles=handles, loc="upper left", fontsize=7.0, framealpha=0.88, ncol=2)
    ax.set_title(f"(b) RTX 5090 SAN 分割 ({san_res.infer_ms:.1f} ms)", fontsize=10.8, fontweight="bold")
    ax.axis("off")

    for a, title, arr, cb_lbl in (
        (axes[0, 2], "(c) SAN 风险图层 risk", san_res.risk / 255.0, "risk (0~1)"),
        (axes[1, 0], "(d) SAN 偏好区域 preferred_area", san_res.preferred / 255.0, "preferred_area (0~1)"),
    ):
        a.imshow(rgb)
        im = a.imshow(arr, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
        fig.colorbar(im, ax=a, fraction=0.046, pad=0.02).set_label(cb_lbl)
        a.set_title(title, fontsize=10.8, fontweight="bold")
        a.axis("off")

    ax = axes[1, 1]
    _draw_voxel_overlay(ax, spec, voxels, res_m, poly, viz["first_samples"], show_colorbar=True, fig=fig)
    ax.set_title(f"(e) 3D RGB-D 反投影 + {res_m:.2f}m 体素融合 ({len(voxels)} 体素)", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("世界 X (m)")
    ax.set_ylabel("世界 Y (m)")
    ax.legend(loc="lower left", fontsize=7.4, framealpha=0.92)

    ax = axes[1, 2]
    _draw_trajectory(ax, spec, res, poly)
    ax.set_title("(f) 真实 SURFACE -> OctoPlanner3D + SCAN 避障轨迹", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("世界 X (m)")
    ax.set_ylabel("世界 Y (m)")
    ax.legend(loc="lower right", fontsize=7.2, framealpha=0.92, ncol=2)

    fig.suptitle(f"{spec.title_cn} | SURFACE ({res['vlm_model']} + RTX 5090 SAN) 闭环验证", fontsize=13.0, fontweight="bold")
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def _render_showcase(entries: list[tuple[SceneSpec, dict[str, Any], Path, dict[str, Any]]], out_png: Path) -> None:
    n = len(entries)
    fig, axs = plt.subplots(n, 4, figsize=(21.0, 3.9 * n), dpi=165, constrained_layout=True)
    if n == 1:
        axs = np.asarray([axs])

    for row, (spec, viz, sem_bin, res) in enumerate(entries):
        rgb = viz["rgb"]
        san_res: SurfaceSanResult = viz["san_res"]
        vlm_labels: dict[str, dict[str, float]] = viz["vlm_labels"]
        res_m, voxels = read_terrain_semantics_bin(sem_bin)
        poly = _contour_xy(spec.hazard_xy[0], spec.hazard_xy[1], spec.hazard_half_xy[0], spec.hazard_half_xy[1])

        axs[row, 0].imshow(rgb)
        lbl_txt = "\n".join(f"{k}: r={v['risk']:.1f}, p={v['preferred_area']:.1f}" for k, v in list(vlm_labels.items())[:6])
        axs[row, 0].text(0.02, 0.96, f"{res['vlm_model']} ({viz['vlm_latency_ms']:.0f}ms)\n{lbl_txt}", transform=axs[row, 0].transAxes, va="top", fontsize=6.4, bbox=dict(boxstyle="round,pad=0.25", facecolor="white", alpha=0.88))
        axs[row, 0].set_title(f"{spec.title_cn}", fontsize=10.2, fontweight="bold")
        axs[row, 0].axis("off")

        n_cls = max(1, len(san_res.vocab))
        cols = [_PALETTE[i % len(_PALETTE)] for i in range(n_cls)]
        axs[row, 1].imshow(rgb)
        axs[row, 1].imshow(san_res.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
        handles = [patches.Patch(facecolor=cols[i], edgecolor="black", lw=0.4, label=f"{nm} ({san_res.argmax_pct.get(nm, 0.0):.1f}%)") for i, nm in enumerate(san_res.vocab)]
        axs[row, 1].legend(handles=handles, loc="upper left", fontsize=6.2, framealpha=0.88, ncol=2)
        axs[row, 1].set_title(f"SAN Argmax ({san_res.infer_ms:.1f} ms)", fontsize=10.2, fontweight="bold")
        axs[row, 1].axis("off")

        axs[row, 2].imshow(rgb)
        im = axs[row, 2].imshow(san_res.risk / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
        fig.colorbar(im, ax=axs[row, 2], fraction=0.046, pad=0.02)
        axs[row, 2].set_title(f"SAN 风险热力图 risk | voxels={res['navd_live_cells']}", fontsize=10.2, fontweight="bold")
        axs[row, 2].axis("off")

        _draw_trajectory(axs[row, 3], spec, res, poly)
        axs[row, 3].set_title(f"闭环避障轨迹 | err={res['goal_err_m']:.2f}m, clr={res['min_center_clearance_m']:.2f}m", fontsize=10.2, fontweight="bold")
        axs[row, 3].legend(loc="lower right", fontsize=6.6, framealpha=0.90)

    fig.suptitle(
        "LingTu + 真实 SURFACE (Kimi 3.1 + RTX 5090 SAN ViT-B/16) 多场景多区域 MuJoCo 闭环全景验证",
        fontsize=14.0,
        fontweight="bold",
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", type=str, default="all", help="Comma-separated scene IDs or 'all'")
    parser.add_argument("--smoke-only", action="store_true")
    parser.add_argument("--vlm-model", type=str, default=os.environ.get("LINGTU_SURFACE_VLM_MODEL", DEFAULT_SURFACE_VLM_MODEL))
    parser.add_argument("--san-url", type=str, default=os.environ.get("LINGTU_SURFACE_SAN_URL", "http://127.0.0.1:18088"))
    parser.add_argument("--softmax-temp", type=float, default=0.15)
    parser.add_argument("--timeout-s", type=float, default=135.0)
    parser.add_argument("--out-dir", type=Path, default=WT_ROOT / "build" / "surface_multiscene")
    parser.add_argument("--artifact-dir", type=Path, default=None)
    args = parser.parse_args(argv)

    by_id = {s.scene_id: s for s in SCENES}
    if args.scenes.strip().lower() == "all":
        selected = list(SCENES)
    else:
        selected = []
        for token in args.scenes.split(","):
            sid = token.strip()
            if sid not in by_id:
                raise ValueError(f"Unknown scene_id {sid!r}; valid={list(by_id.keys())}")
            selected.append(by_id[sid])

    if args.smoke_only:
        return _run_smoke_all(selected, args.out_dir, args.san_url, args.vlm_model, args.softmax_temp)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    paths = _prepare_all_assets(args.out_dir / "_asset_cache")

    campus_eng: MuJoCoEngine | None = None
    if any(s.group == "campus" for s in selected):
        campus_xml = _build_campus_multi_xml(args.out_dir, paths)
        first_c = next(s for s in selected if s.group == "campus")
        campus_eng = _create_standalone_engine(campus_xml, first_c.start_xy, first_c.ground_z, with_camera=True)

    entries: list[tuple[SceneSpec, dict[str, Any], Path, dict[str, Any]]] = []
    results: list[dict[str, Any]] = []
    failures: list[str] = []

    try:
        for spec in selected:
            res, viz, sem_bin = _run_scene_closed_loop(
                spec,
                args.out_dir,
                paths,
                args.san_url,
                args.vlm_model,
                args.softmax_temp,
                args.timeout_s,
                shared_campus_engine=campus_eng if spec.group == "campus" else None,
            )
            scene_png = args.out_dir / spec.scene_id / f"e2e_{spec.scene_id}.png"
            _render_scene_6panel(spec, viz, sem_bin, res, scene_png)
            res["plot_png"] = str(scene_png)
            entries.append((spec, viz, sem_bin, res))
            results.append(res)
            if args.artifact_dir is not None:
                args.artifact_dir.mkdir(parents=True, exist_ok=True)
                shutil.copy2(scene_png, args.artifact_dir / f"mujoco_surface_{spec.scene_id}.png")

            if not res["goal_reached"]:
                failures.append(f"{spec.scene_id}: goal_not_reached ({res['goal_err_m']}m)")
            if res["crossed_hazard"] or res["min_center_clearance_m"] <= 0.0:
                failures.append(f"{spec.scene_id}: crossed_hazard (min_clr={res['min_center_clearance_m']}m)")
            if res["san_frames"] <= 0 or res["navd_live_cells"] <= 0 or res["mapd_live_cells"] <= 0:
                failures.append(f"{spec.scene_id}: missing live SURFACE semantics (san={res['san_frames']}, live={res['navd_live_cells']})")
    finally:
        if campus_eng is not None:
            campus_eng.close()

    showcase_png = args.out_dir / "mujoco_surface_multiscene_showcase.png"
    _render_showcase(entries, showcase_png)
    if args.artifact_dir is not None:
        args.artifact_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(showcase_png, args.artifact_dir / "mujoco_surface_multiscene_showcase.png")

    summary = {"ok": len(failures) == 0, "failures": failures, "showcase_plot": str(showcase_png), "scenes": results}
    (args.out_dir / "report.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[surface_multi] ok={summary['ok']} failures={failures} showcase={showcase_png}", flush=True)
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
