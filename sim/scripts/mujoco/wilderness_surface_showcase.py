#!/usr/bin/env python3
"""Photorealistic 3D `<hfield>` MuJoCo + LingTu + SURFACE showcase with RL policy video recording.

Supports:
  --smoke         Render onboard RGB + 3rd-person shots & run Kimi VLM + SAN audit.
  --record-video  Run closed-loop ThunderV4 RL policy (`drive_mode="policy"`) with
                  native `mapd` + `navd` (`OctoPlanner3D + SCAN`) and render 720p H.264
                  MP4 videos, looping GIF preview, and visual analysis artifacts.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import pickle
import shutil
import struct
import subprocess
import sys
import threading
import time
from typing import Any
import xml.etree.ElementTree as ET

os.environ.setdefault("OPENCV_IO_ENABLE_OPENEXR", "1")
import cv2
import matplotlib

matplotlib.use("Agg")
from matplotlib.colors import ListedColormap, Normalize
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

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
CAMPUS_NATIVE_DIR = (
    WT_ROOT / "sim" / "packages" / "worlds" / "factory_workshop" / "2.0.0" / "visual" / "native"
)
POLYHAVEN_DIR = WT_ROOT / "sim" / "library" / "sources" / "polyhaven"
SURFACE_DIR = WT_ROOT / "sim" / "packages" / "worlds" / "factory_park_hf" / "visual" / "surfaces"
INDUSTRIAL_LIB = WT_ROOT / "sim" / "library" / "industrial"
THUNDER_MESH_DIR = WT_ROOT / "sim" / "packages" / "robots" / "doso" / "thunder_v4" / "meshes"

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
from sim.scripts.mujoco.blender_photoreal_bridge import (  # noqa: E402
    DEFAULT_BLENDER_EXE,
    BlenderPhotorealClient,
    extract_robot_body_transforms,
)
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform  # noqa: E402
from sim.scripts.mujoco.surface_live_acceptance import (  # noqa: E402
    _extract_glb_to_obj_and_tex,
    _prepare_pbr_png,
    _puddle_lobe,
)
from sim.scripts.mujoco.surface_multiscene_acceptance import (  # noqa: E402
    _contour_xy,
    _recenter_baked_obj,
    _signed_contour_clearance,
    _write_binary_pcd,
    _write_jersey_barrier_obj,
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


@dataclass(frozen=True)
class HazardZone:
    """Ground truth geometry & expected planner behavior for one terrain hazard zone."""

    zone_id: str
    title_cn: str
    kind: str  # "puddle" | "scree" | "pit" | "meadow"
    center_xy: tuple[float, float]
    half_xy: tuple[float, float]
    core_half_xy: tuple[float, float]
    poly_xy: np.ndarray
    depth_m: float
    expect_surface_avoid: bool = True
    expect_baseline_avoid: bool = False


@dataclass
class TerrainField:
    """Compiled 3D `<hfield>` terrain, baked PBR albedo, props, and same-source PCD."""

    scene_id: str
    title_cn: str
    subtitle_cn: str
    domain_id: int
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    nrow: int
    ncol: int
    xs: np.ndarray
    ys: np.ndarray
    XX: np.ndarray
    YY: np.ndarray
    Z: np.ndarray
    z_min: float
    elev: float
    start_xy: tuple[float, float]
    goal_xy: tuple[float, float]
    nav_xlim: tuple[float, float]
    nav_ylim: tuple[float, float]
    zones: list[HazardZone] = field(default_factory=list)
    trail_ref_xy: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))
    albedo_sn_rgb: np.ndarray = field(default_factory=lambda: np.zeros((16, 16, 3), dtype=np.uint8))
    hfield_path: Path | None = None
    texture_path: Path | None = None
    xml_path: Path | None = None
    collider_points: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=np.float32))
    timeout_s: float = 135.0
    max_speed_mps: float = 0.78
    vlm_refresh_s: float = 8.0
    blender_spec: dict[str, Any] = field(default_factory=dict)

    def z_at(self, x: float, y: float) -> float:
        """Bilinearly interpolate world terrain elevation Z(x, y)."""
        u = float(np.clip((x - self.x_min) / (self.x_max - self.x_min), 0.0, 1.0)) * (self.ncol - 1)
        v = float(np.clip((y - self.y_min) / (self.y_max - self.y_min), 0.0, 1.0)) * (self.nrow - 1)
        j0 = min(self.ncol - 2, max(0, int(math.floor(u))))
        i0 = min(self.nrow - 2, max(0, int(math.floor(v))))
        du = u - j0
        dv = v - i0
        z00 = float(self.Z[i0, j0])
        z10 = float(self.Z[i0, j0 + 1])
        z01 = float(self.Z[i0 + 1, j0])
        z11 = float(self.Z[i0 + 1, j0 + 1])
        return (1.0 - dv) * ((1.0 - du) * z00 + du * z10) + dv * ((1.0 - du) * z01 + du * z11)


# ---------------------------------------------------------------------------
# Procedural Noise, Meshes & PBR Texture Baking
# ---------------------------------------------------------------------------

def _value_noise_2d(h: int, w: int, grid_res: tuple[int, int], seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    base = rng.random((grid_res[0], grid_res[1]), dtype=np.float32)
    img = Image.fromarray((base * 255.0).astype(np.uint8), mode="L").resize((w, h), Image.Resampling.BICUBIC)
    return np.asarray(img, dtype=np.float64) / 255.0


def _fbm_2d(h: int, w: int, seed: int, octaves: tuple[tuple[int, float], ...]) -> np.ndarray:
    acc = np.zeros((h, w), dtype=np.float64)
    w_sum = 0.0
    for idx, (res, weight) in enumerate(octaves):
        gy = max(4, int(round(res * h / max(w, 1))))
        acc += weight * _value_noise_2d(h, w, (gy, res), seed + idx * 97)
        w_sum += weight
    return acc / max(w_sum, 1e-6)


def _sample_pbr_layer(
    tex_path: Path,
    XX: np.ndarray,
    YY: np.ndarray,
    tile_size_m: float = 4.0,
    max_px: int = 2048,
) -> np.ndarray:
    """Bilinearly sample a 2D diffuse texture across world XX/YY using mirror wrapping."""
    bgr = cv2.imread(str(tex_path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(f"Failed to load PBR texture: {tex_path}")
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    th, tw = rgb.shape[:2]
    if max(th, tw) > max_px:
        scale = max_px / float(max(th, tw))
        nw, nh = max(64, int(round(tw * scale))), max(64, int(round(th * scale)))
        rgb = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_AREA)
        th, tw = nh, nw
    u = (np.abs(((XX / tile_size_m) % 2.0) - 1.0) * (tw - 1)).astype(np.float32)
    v = (np.abs(((YY / tile_size_m) % 2.0) - 1.0) * (th - 1)).astype(np.float32)
    sampled = cv2.remap(rgb, u, v, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return sampled.astype(np.float64)


def _sample_normal_layer(
    nor_path: Path,
    XX: np.ndarray,
    YY: np.ndarray,
    tile_size_m: float = 4.0,
    max_px: int = 2048,
) -> tuple[np.ndarray, np.ndarray]:
    """Bilinearly sample an OpenGL normal map (R->+X, G->+Y) with mirror-parity correction."""
    bgr = cv2.imread(str(nor_path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(f"Failed to load normal map: {nor_path}")
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    th, tw = rgb.shape[:2]
    if max(th, tw) > max_px:
        scale = max_px / float(max(th, tw))
        nw, nh = max(64, int(round(tw * scale))), max(64, int(round(th * scale)))
        rgb = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_AREA)
        th, tw = nh, nw
    u = (np.abs(((XX / tile_size_m) % 2.0) - 1.0) * (tw - 1)).astype(np.float32)
    v = (np.abs(((YY / tile_size_m) % 2.0) - 1.0) * (th - 1)).astype(np.float32)
    sampled = cv2.remap(rgb, u, v, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    nx = (sampled[:, :, 0].astype(np.float64) / 255.0) * 2.0 - 1.0
    ny = (sampled[:, :, 1].astype(np.float64) / 255.0) * 2.0 - 1.0
    sx = np.where((XX / tile_size_m) % 2.0 >= 1.0, 1.0, -1.0)
    sy = np.where((YY / tile_size_m) % 2.0 >= 1.0, -1.0, 1.0)
    return nx * sx, ny * sy


def _aces_tonemap_u8(hdr_rgb: np.ndarray, exposure: float) -> np.ndarray:
    c = np.maximum(0.0, hdr_rgb * exposure)
    tm = (c * (2.51 * c + 0.03)) / (c * (2.43 * c + 0.59) + 0.14)
    gamma = np.power(np.clip(tm, 0.0, 1.0), 1.0 / 2.2)
    return np.clip(np.rint(gamma * 255.0), 0, 255).astype(np.uint8)


def _bake_exr_to_mujoco_skybox(
    exr_path: Path,
    out_png: Path,
    *,
    face_px: int = 512,
    exposure: float = 0.90,
    yaw_offset_deg: float = 0.0,
) -> None:
    """Convert an equirectangular EXR HDRI into MuJoCo's 3x4 `.U..LFRB.D..` skybox atlas."""
    if out_png.is_file():
        return
    out_png.parent.mkdir(parents=True, exist_ok=True)
    hdr_bgr = cv2.imread(str(exr_path), cv2.IMREAD_ANYCOLOR | cv2.IMREAD_ANYDEPTH)
    if hdr_bgr is None:
        raise FileNotFoundError(f"Failed to read EXR skybox: {exr_path}")
    hdr_rgb = cv2.cvtColor(hdr_bgr, cv2.COLOR_BGR2RGB).astype(np.float32)
    eq_h, eq_w = hdr_rgb.shape[:2]

    uu, vv = np.meshgrid(
        np.linspace(-1.0, 1.0, face_px, dtype=np.float32),
        np.linspace(-1.0, 1.0, face_px, dtype=np.float32),
    )
    ones = np.ones_like(uu)
    faces = {
        (0, 1): (-ones, -uu, vv),   # L (-X)
        (1, 1): (uu, -ones, vv),    # F (-Y)
        (2, 1): (ones, uu, vv),     # R (+X)
        (3, 1): (-uu, ones, vv),    # B (+Y)
        (1, 0): (uu, -vv, ones),    # U (+Z)
        (1, 2): (uu, vv, -ones),    # D (-Z)
    }
    yaw_rad = math.radians(yaw_offset_deg)
    atlas = np.zeros((3 * face_px, 4 * face_px, 3), dtype=np.uint8)
    for (col, row), (dx, dy, dz) in faces.items():
        norm = np.sqrt(dx * dx + dy * dy + dz * dz)
        nx, ny, nz = dx / norm, dy / norm, dz / norm
        u_eq = (((np.arctan2(ny, nx) + yaw_rad) / (2.0 * math.pi)) % 1.0) * (eq_w - 1)
        v_eq = (0.5 - np.arcsin(np.clip(nz, -1.0, 1.0)) / math.pi) * (eq_h - 1)
        face_hdr = cv2.remap(
            hdr_rgb,
            u_eq.astype(np.float32),
            v_eq.astype(np.float32),
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_WRAP,
        )
        atlas[row * face_px : (row + 1) * face_px, col * face_px : (col + 1) * face_px] = _aces_tonemap_u8(
            face_hdr, exposure
        )
    Image.fromarray(atlas, mode="RGB").save(out_png)


def _smoothstep(edge0: float, edge1: float, x: Any) -> Any:
    span = edge1 - edge0
    if abs(span) < 1e-9:
        return np.zeros_like(x, dtype=np.float64)
    t = np.clip((np.asarray(x) - edge0) / span, 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _shade_terrain_albedo(
    albedo: np.ndarray,
    Z_hr: np.ndarray,
    dx: float,
    dy: float,
    *,
    sun_dir: tuple[float, float, float] = (-0.52, -0.44, 0.73),
    tangent_xy: tuple[np.ndarray, np.ndarray] | None = None,
    normal_strength: float = 0.45,
    puddle_ao_mask: np.ndarray | None = None,
) -> np.ndarray:
    """Bake normal-mapped directional sunlight, sky fill, and crevice AO into terrain albedo."""
    gy, gx = np.gradient(Z_hr, dy, dx)
    nx, ny, nz = -gx, -gy, np.ones_like(gx)
    inv_n = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
    nx *= inv_n
    ny *= inv_n
    nz *= inv_n

    if tangent_xy is not None:
        nx = nx + normal_strength * tangent_xy[0]
        ny = ny + normal_strength * tangent_xy[1]
        inv_n2 = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
        nx *= inv_n2
        ny *= inv_n2
        nz *= inv_n2

    sx, sy, sz = sun_dir
    sn = math.sqrt(sx * sx + sy * sy + sz * sz)
    sx, sy, sz = sx / sn, sy / sn, sz / sn
    ndotl = np.clip(nx * sx + ny * sy + nz * sz, 0.0, 1.0)
    sky = 0.5 + 0.5 * nz

    z_smooth = cv2.GaussianBlur(Z_hr.astype(np.float32), (0, 0), sigmaX=4.0, sigmaY=4.0).astype(np.float64)
    concavity = np.clip((z_smooth - Z_hr) * 3.2, 0.0, 0.50)
    if puddle_ao_mask is not None:
        concavity = concavity * (1.0 - 0.85 * np.clip(puddle_ao_mask, 0.0, 1.0))
    ao = 1.0 - concavity

    light = (0.46 + 0.48 * ndotl + 0.14 * sky) * ao
    shaded = albedo * light[:, :, None]
    warm = 0.05 * ndotl[:, :, None] * np.array([1.15, 1.02, 0.82])
    out = shaded * (1.0 + warm)
    return np.clip(np.rint(out), 0, 255).astype(np.uint8)


def _add_park_bench_geoms(
    wb: ET.Element,
    prefix: str,
    cx: float,
    cy: float,
    cz: float,
    yaw: float = 0.0,
) -> None:
    """Place a visual-only wooden slat and cast-iron park bench outside the walkway."""
    body = ET.SubElement(
        wb,
        "body",
        {"name": prefix, "pos": f"{cx:.3f} {cy:.3f} {cz:.3f}", "euler": f"0 0 {yaw:.3f}"},
    )
    common = {"group": "2", "contype": "0", "conaffinity": "0"}
    iron_rgba = "0.15 0.17 0.19 1"
    wood_rgba = "0.46 0.28 0.15 1"
    for li, lx in enumerate((-0.56, 0.56)):
        ET.SubElement(body, "geom", {**common, "name": f"{prefix}_leg_{li}", "type": "box", "size": "0.04 0.22 0.21", "pos": f"{lx:.2f} 0 0.21", "rgba": iron_rgba})
        ET.SubElement(body, "geom", {**common, "name": f"{prefix}_post_{li}", "type": "box", "size": "0.035 0.035 0.22", "pos": f"{lx:.2f} 0.22 0.58", "euler": "-0.20 0 0", "rgba": iron_rgba})
    for si, sy in enumerate((-0.14, 0.0, 0.14)):
        ET.SubElement(body, "geom", {**common, "name": f"{prefix}_seat_{si}", "type": "box", "size": "0.70 0.055 0.020", "pos": f"0 {sy:.2f} 0.43", "rgba": wood_rgba})
    for bi, (by, bz) in enumerate(((0.20, 0.62), (0.24, 0.76))):
        ET.SubElement(body, "geom", {**common, "name": f"{prefix}_back_{bi}", "type": "box", "size": "0.70 0.020 0.055", "pos": f"0 {by:.2f} {bz:.2f}", "euler": "-0.20 0 0", "rgba": wood_rgba})


def _save_blender_masks(
    scene_dir: Path,
    prefix: str,
    *,
    splat_r: np.ndarray,
    splat_g: np.ndarray,
    splat_b: np.ndarray,
    det_r: np.ndarray,
    det_g: np.ndarray,
    det_b: np.ndarray,
) -> tuple[Path, Path]:
    """Save 6 Blender shader channels as two flipped RGB PNGs (`v=0` south, `v=1` north)."""
    splat_u8 = np.clip(np.rint(np.stack([splat_r, splat_g, splat_b], axis=-1) * 255.0), 0, 255).astype(np.uint8)
    det_u8 = np.clip(np.rint(np.stack([det_r, det_g, det_b], axis=-1) * 255.0), 0, 255).astype(np.uint8)
    sp = scene_dir / f"{prefix}_splat_rgb.png"
    dp = scene_dir / f"{prefix}_detail_rgb.png"
    Image.fromarray(splat_u8[::-1, :, :], mode="RGB").save(sp)
    Image.fromarray(det_u8[::-1, :, :], mode="RGB").save(dp)
    return sp, dp


def _common_blender_pbr_paths(paths: dict[str, Path]) -> dict[str, str]:
    """Return shared asset paths expected by `blender_photoreal_bridge.py`."""
    return {
        "thunder_mesh_dir": str(THUNDER_MESH_DIR.resolve()),
        "tree_pine_obj": str(paths["tree_pine_rich_obj"].resolve()),
        "tree_pine_tex": str(paths["tree_pine_rich_tex"].resolve()),
        "tree_airy_obj": str(paths["tree_airy_rich_obj"].resolve()),
        "tree_airy_tex": str(paths["tree_airy_rich_tex"].resolve()),
        "shrub_obj": str(paths["shrub_rich_obj"].resolve()),
        "shrub_tex": str(paths["shrub_rich_tex"].resolve()),
        "pine_bark_diff": str(paths["pine_bark_diff"].resolve()),
        "pine_bark_nor": str(paths["pine_bark_nor"].resolve()),
        "pine_bark_arm": str(paths["pine_bark_arm"].resolve()),
        "rock_diff": str(paths["rock_diff"].resolve()),
        "rock_nor": str(paths["rock_nor"].resolve()),
        "rock_arm": str(paths["rock_arm"].resolve()),
        "mountainside_diff": str(paths["mountainside_diff"].resolve()),
        "mountainside_nor": str(paths["mountainside_nor"].resolve()),
        "mountainside_arm": str(paths["mountainside_arm"].resolve()),
        "barrier_diff": str(paths["barrier_diff"].resolve()),
        "barrier_nor": str(paths["barrier_nor"].resolve()),
        "barrier_arm": str(paths["barrier_arm"].resolve()),
    }


def _write_rock_obj(
    out_obj: Path,
    *,
    seed: int,
    radii: tuple[float, float, float],
    roughness: float = 0.24,
) -> None:
    if out_obj.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    phases = rng.uniform(0.0, 2.0 * math.pi, size=10)
    rings, sectors = 18, 26
    rx, ry, rz = radii
    verts: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    norms: list[tuple[float, float, float]] = []
    for i in range(rings + 1):
        v = i / rings
        phi = v * math.pi
        for j in range(sectors + 1):
            u = j / sectors
            theta = u * 2.0 * math.pi
            sx = math.sin(phi) * math.cos(theta)
            sy = math.sin(phi) * math.sin(theta)
            sz = math.cos(phi)
            facet = (
                1.0
                + roughness * 0.55 * math.sin(2.0 * theta + phases[0]) * math.sin(2.0 * phi + phases[1])
                + roughness * 0.35 * math.cos(4.0 * phi - 3.0 * theta + phases[2])
                + roughness * 0.22 * math.sin(6.0 * theta + 5.0 * phi + phases[3])
            )
            # Flatten bottom slightly so rock seats heavily into slope.
            pz = max(-0.28 * rz, rz * sz * facet)
            verts.append((rx * sx * facet, ry * sy * facet, pz))
            uvs.append((u * 2.0, v))
            nlen = max(math.sqrt(sx * sx + sy * sy + sz * sz), 1e-6)
            norms.append((sx / nlen, sy / nlen, sz / nlen))

    zmin = min(p[2] for p in verts)
    verts = [(x, y, z - zmin) for x, y, z in verts]
    stride = sectors + 1
    faces: list[tuple[int, int, int]] = []
    for i in range(rings):
        for j in range(sectors):
            a = i * stride + j + 1
            b = (i + 1) * stride + j + 1
            c = (i + 1) * stride + (j + 1) + 1
            d = i * stride + (j + 1) + 1
            faces.append((a, b, c))
            faces.append((a, c, d))

    lines = [f"# Procedural alpine rock seed={seed}\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _write_cylinder_obj(
    out_obj: Path,
    *,
    length: float,
    radius: float,
    axis: str = "x",
    sectors: int = 14,
) -> None:
    if out_obj.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    rings = 6
    verts, uvs, norms, faces = [], [], [], []
    for i in range(rings + 1):
        u_len = i / rings
        pos_l = (u_len - 0.5) * length if axis == "x" else u_len * length
        for j in range(sectors + 1):
            v_ang = j / sectors
            ang = v_ang * 2.0 * math.pi
            ca, sa = math.cos(ang), math.sin(ang)
            r_mod = radius * (1.0 + 0.04 * math.sin(5.0 * ang + 3.0 * u_len))
            if axis == "x":
                verts.append((pos_l, r_mod * ca, r_mod * sa + r_mod))
                norms.append((0.0, ca, sa))
            else:
                verts.append((r_mod * ca, r_mod * sa, pos_l))
                norms.append((ca, sa, 0.0))
            uvs.append((u_len * 2.0, v_ang * 2.0))
    stride = sectors + 1
    for i in range(rings):
        for j in range(sectors):
            a = i * stride + j + 1
            b = (i + 1) * stride + j + 1
            c = (i + 1) * stride + (j + 1) + 1
            d = i * stride + (j + 1) + 1
            if axis == "x":
                faces.append((a, c, b))
                faces.append((a, d, c))
            else:
                faces.append((a, b, c))
                faces.append((a, c, d))
    lines = [f"# Procedural timber cylinder {axis}\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _write_water_patch_obj(
    out_obj: Path,
    field: TerrainField,
    center_xy: tuple[float, float],
    half_xy: tuple[float, float],
    *,
    z_offset_m: float = -0.028,
) -> None:
    """Build an organic contoured water sheet mesh tangent to the surrounding ground rim."""
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    cx, cy = center_xy
    hx, hy = half_xy
    n_rad = 10
    n_ang = 48
    verts: list[tuple[float, float, float]] = []
    uvs: list[tuple[float, float]] = []
    norms: list[tuple[float, float, float]] = []
    # Estimate smooth background plane slope at basin rim (avoid sampling the dug dip itself).
    z_xm = field.z_at(cx - hx * 1.15, cy)
    z_xp = field.z_at(cx + hx * 1.15, cy)
    z_ym = field.z_at(cx, cy - hy * 1.15)
    z_yp = field.z_at(cx, cy + hy * 1.15)
    z_center = 0.25 * (z_xm + z_xp + z_ym + z_yp) + z_offset_m
    slope_x = (z_xp - z_xm) / (2.3 * hx)
    slope_y = (z_yp - z_ym) / (2.3 * hy)

    angs = np.linspace(0.0, 2.0 * math.pi, n_ang, endpoint=False)
    for ir in range(n_rad + 1):
        rr = ir / n_rad
        for ia, a in enumerate(angs):
            # Counter-clockwise around +Z (`wy = cy + ly`); evaluate `_puddle_lobe(-a)` to match `_contour_xy`.
            lobe = float(_puddle_lobe(-a))
            lx = rr * lobe * 0.96 * hx * math.cos(a)
            ly = rr * lobe * 0.94 * hy * math.sin(a)
            wx, wy = cx + lx, cy + ly
            wz = z_center + 0.92 * (slope_x * lx + slope_y * ly) - 0.018 * (rr ** 3)
            verts.append((wx, wy, wz))
            uvs.append((0.5 + 0.5 * lx / hx, 0.5 + 0.5 * ly / hy))
            norms.append((0.0, 0.0, 1.0))

    faces: list[tuple[int, int, int]] = []
    for ir in range(n_rad):
        for ia in range(n_ang):
            ib = (ia + 1) % n_ang
            a = ir * n_ang + ia + 1
            b = (ir + 1) * n_ang + ia + 1
            c = (ir + 1) * n_ang + ib + 1
            d = ir * n_ang + ib + 1
            faces.append((a, b, c))
            faces.append((a, c, d))

    lines = ["# Organic sloped puddle water sheet\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in verts)
    lines.extend(f"vt {u:.5f} {v:.5f}\n" for u, v in uvs)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in norms)
    lines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in faces)
    out_obj.write_text("".join(lines), encoding="utf-8")


def _generate_realistic_water_tex(
    exr_path: Path,
    out_png: Path,
    *,
    tint_rgb: tuple[float, float, float] = (46.0, 52.0, 48.0),
    sky_weight: float = 0.72,
    exposure: float = 0.95,
    sky_tint: tuple[float, float, float] = (0.90, 0.98, 1.10),
    lat_range: tuple[float, float] = (0.04, 0.28),
    size: int = 512,
) -> None:
    """Bake natural Fresnel sky-dome reflection + wind-rippled murky puddle water from a real EXR HDRI."""
    if out_png.is_file():
        return
    out_png.parent.mkdir(parents=True, exist_ok=True)
    hdr_bgr = cv2.imread(str(exr_path), cv2.IMREAD_ANYCOLOR | cv2.IMREAD_ANYDEPTH)
    if hdr_bgr is None:
        raise FileNotFoundError(f"Failed to read EXR for water texture: {exr_path}")
    hdr_rgb = cv2.cvtColor(hdr_bgr, cv2.COLOR_BGR2RGB).astype(np.float32)
    eq_h, eq_w = hdr_rgb.shape[:2]

    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    nx = (xx / (size - 1) - 0.5) * 2.0
    ny = (yy / (size - 1) - 0.5) * 2.0
    rad = np.sqrt(nx * nx + ny * ny)
    ripple = (
        0.045 * np.sin(nx * 18.0 + ny * 9.0)
        + 0.032 * np.cos(ny * 26.0 - nx * 7.0)
        + 0.018 * np.sin((nx + ny) * 34.0)
    )
    # Sample upper sky dome (blue sky + white clouds, avoiding horizon treeline & haze band).
    lat_mid = 0.5 * (lat_range[0] + lat_range[1])
    lat_half = 0.5 * (lat_range[1] - lat_range[0])
    az = (0.35 + 0.35 * nx + 0.14 * ripple) * eq_w
    lat = np.clip(lat_mid + lat_half * ny + 0.05 * np.abs(ripple), lat_range[0], lat_range[1]) * eq_h
    sky_patch = cv2.remap(
        hdr_rgb,
        az.astype(np.float32),
        lat.astype(np.float32),
        interpolation=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_WRAP,
    )
    sky_u8 = np.clip(
        _aces_tonemap_u8(sky_patch, exposure).astype(np.float64) * np.array(sky_tint, dtype=np.float64)[None, None, :],
        0.0,
        255.0,
    )
    fresnel = np.clip(sky_weight - 0.22 * np.clip(rad, 0.0, 1.0) ** 1.5 + 0.10 * ripple, 0.30, 0.84)[:, :, None]
    base_mud = np.array(tint_rgb, dtype=np.float64)[None, None, :]
    img = base_mud * (1.0 - fresnel) + sky_u8 * fresnel
    Image.fromarray(np.clip(np.rint(img), 0, 255).astype(np.uint8), mode="RGB").save(out_png)


def _recenter_and_thin_foliage_obj(
    src_obj: Path,
    src_png: Path,
    out_obj: Path,
    out_png: Path,
    *,
    keep_z_below: float,
    keep_r_below: float,
    canopy_stride: int,
    leaf_scale: float,
    max_tex_px: int = 1024,
) -> None:
    """Recenter foliage OBJ to base z=0 while preserving 100% trunk and striding canopy cards."""
    if out_obj.is_file() and out_png.is_file():
        return
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    raw_lines = src_obj.read_text(encoding="utf-8", errors="ignore").splitlines()
    verts: list[tuple[float, float, float]] = []
    vts: list[str] = []
    vns: list[str] = []
    faces: list[list[tuple[int, int, int]]] = []

    def _parse_tri_tok(tok: str) -> tuple[int, int, int]:
        parts = tok.split("/")
        vi = int(parts[0]) - 1
        ti = (int(parts[1]) - 1) if len(parts) > 1 and parts[1] else -1
        ni = (int(parts[2]) - 1) if len(parts) > 2 and parts[2] else -1
        return vi, ti, ni

    for line in raw_lines:
        s = line.strip()
        if not s:
            continue
        if s.startswith("v "):
            p = s.split()
            verts.append((float(p[1]), float(p[2]), float(p[3])))
        elif s.startswith("vt "):
            vts.append(s)
        elif s.startswith("vn "):
            vns.append(s)
        elif s.startswith("f "):
            toks = s.split()[1:]
            if len(toks) < 3:
                continue
            parsed = [_parse_tri_tok(t) for t in toks]
            for k in range(1, len(parsed) - 1):
                faces.append([parsed[0], parsed[k], parsed[k + 1]])

    arr = np.asarray(verts, dtype=np.float64)
    arr[:, 0] -= 0.5 * float(arr[:, 0].min() + arr[:, 0].max())
    arr[:, 1] -= 0.5 * float(arr[:, 1].min() + arr[:, 1].max())
    arr[:, 2] -= float(arr[:, 2].min())

    out_verts: list[str] = []
    out_vts: list[str] = []
    out_vns: list[str] = []
    v_map: dict[int, int] = {}
    vt_map: dict[int, int] = {}
    vn_map: dict[int, int] = {}
    out_faces: list[str] = []

    def _map_idx(idx: int, src_list: list[str], out_list: list[str], cache: dict[int, int]) -> int:
        if idx < 0 or idx >= len(src_list):
            return -1
        if idx not in cache:
            cache[idx] = len(out_list) + 1
            out_list.append(src_list[idx])
        return cache[idx]

    for fidx, tri in enumerate(faces):
        pts = [arr[vi] for vi, _, _ in tri]
        is_trunk = any(p[2] < keep_z_below or math.hypot(float(p[0]), float(p[1])) < keep_r_below for p in pts)
        if not is_trunk and ((fidx // 2) % canopy_stride != 0):
            continue
        f_toks: list[str] = []
        cent = ((pts[0] + pts[1] + pts[2]) / 3.0) if not is_trunk else None
        for p, (vi, ti, ni) in zip(pts, tri):
            if is_trunk or abs(leaf_scale - 1.0) < 1e-4:
                if vi not in v_map:
                    v_map[vi] = len(out_verts) + 1
                    out_verts.append(f"v {p[0]:.5f} {p[1]:.5f} {p[2]:.5f}")
                new_vi = v_map[vi]
            else:
                assert cent is not None
                sp = cent + leaf_scale * (p - cent)
                new_vi = len(out_verts) + 1
                out_verts.append(f"v {sp[0]:.5f} {sp[1]:.5f} {sp[2]:.5f}")
            new_ti = _map_idx(ti, vts, out_vts, vt_map)
            new_ni = _map_idx(ni, vns, out_vns, vn_map)
            if new_ti > 0 or new_ni > 0:
                f_toks.append(f"{new_vi}/{new_ti if new_ti > 0 else ''}/{new_ni if new_ni > 0 else ''}")
            else:
                f_toks.append(str(new_vi))
        out_faces.append("f " + " ".join(f_toks))

    out_obj.write_text("\n".join(out_verts + out_vts + out_vns + out_faces) + "\n", encoding="utf-8")
    _prepare_pbr_png(src_png, out_png, max_px=max_tex_px)


def _prepare_shared_assets(cache_dir: Path) -> dict[str, Path]:
    cache_dir.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}

    pbr_sources = {
        "asphalt": SURFACE_DIR / "asphalt_02_base.jpg",
        "grass": SURFACE_DIR / "aerial_grass_rock_base.jpg",
        "concrete": SURFACE_DIR / "concrete_floor_worn_001_base.jpg",
        "hangar_concrete": POLYHAVEN_DIR / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_diff_4k.jpg",
        "rocky_trail": POLYHAVEN_DIR / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_diff_2k.jpg",
        "mountainside": POLYHAVEN_DIR / "mountainside" / "2k" / "textures" / "mountainside_diff_2k.jpg",
        "rock_tex": POLYHAVEN_DIR / "rock_09" / "2k" / "textures" / "rock_09_diff_2k.jpg",
        "bark_tex": POLYHAVEN_DIR / "pine_tree_01" / "2k" / "textures" / "pine_tree_01_bark_diff_2k.jpg",
        "barrier_tex": POLYHAVEN_DIR / "concrete_road_barrier" / "2k" / "textures" / "concrete_road_barrier_diff_2k.jpg",
    }
    for key, src in pbr_sources.items():
        dst = cache_dir / f"{key}_v2.png"
        _prepare_pbr_png(src, dst, max_px=2048)
        paths[key] = dst

    normal_sources = {
        "grass_diff": SURFACE_DIR / "aerial_grass_rock_base.jpg",
        "grass_nor": SURFACE_DIR / "aerial_grass_rock_normal.png",
        "grass_rough": SURFACE_DIR / "aerial_grass_rock_rough.jpg",
        "rocky_trail_diff": POLYHAVEN_DIR / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_diff_2k.jpg",
        "rocky_trail_nor": POLYHAVEN_DIR / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_nor_gl_2k.jpg",
        "rocky_trail_rough": POLYHAVEN_DIR / "textures" / "rocky_terrain_02" / "2k" / "rocky_terrain_02_rough_2k.jpg",
        "mountainside_diff": POLYHAVEN_DIR / "mountainside" / "2k" / "textures" / "mountainside_diff_2k.jpg",
        "mountainside_nor": POLYHAVEN_DIR / "mountainside" / "2k" / "textures" / "mountainside_nor_gl_2k.jpg",
        "mountainside_arm": POLYHAVEN_DIR / "mountainside" / "2k" / "textures" / "mountainside_arm_2k.jpg",
        "rock_diff": POLYHAVEN_DIR / "rock_09" / "2k" / "textures" / "rock_09_diff_2k.jpg",
        "rock_nor": POLYHAVEN_DIR / "rock_09" / "2k" / "textures" / "rock_09_nor_gl_2k.jpg",
        "rock_arm": POLYHAVEN_DIR / "rock_09" / "2k" / "textures" / "rock_09_arm_2k.jpg",
        "hangar_concrete_diff": POLYHAVEN_DIR / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_diff_4k.jpg",
        "hangar_concrete_nor": POLYHAVEN_DIR / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_nor_gl_4k.jpg",
        "hangar_concrete_rough": POLYHAVEN_DIR / "textures" / "hangar_concrete_floor" / "4k" / "hangar_concrete_floor_rough_4k.jpg",
        "concrete_diff": POLYHAVEN_DIR / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_diff_2k.jpg",
        "concrete_nor": POLYHAVEN_DIR / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_nor_gl_2k.jpg",
        "concrete_rough": POLYHAVEN_DIR / "textures" / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_rough_2k.jpg",
        "barrier_diff": POLYHAVEN_DIR / "concrete_road_barrier" / "2k" / "textures" / "concrete_road_barrier_diff_2k.jpg",
        "barrier_nor": POLYHAVEN_DIR / "concrete_road_barrier" / "2k" / "textures" / "concrete_road_barrier_nor_gl_2k.jpg",
        "barrier_arm": POLYHAVEN_DIR / "concrete_road_barrier" / "2k" / "textures" / "concrete_road_barrier_arm_2k.jpg",
        "pine_bark_diff": POLYHAVEN_DIR / "pine_tree_01" / "2k" / "textures" / "pine_tree_01_bark_diff_2k.jpg",
        "pine_bark_nor": POLYHAVEN_DIR / "pine_tree_01" / "2k" / "textures" / "pine_tree_01_bark_nor_gl_2k.jpg",
        "pine_bark_arm": POLYHAVEN_DIR / "pine_tree_01" / "2k" / "textures" / "pine_tree_01_bark_arm_2k.jpg",
        "meadow_exr": POLYHAVEN_DIR / "hdris" / "meadow" / "4k" / "meadow_4k.exr",
        "factory_exr": POLYHAVEN_DIR / "hdris" / "factory_yard" / "4k" / "factory_yard_4k.exr",
    }
    for key, src in normal_sources.items():
        if not src.is_file():
            raise FileNotFoundError(f"Missing PBR/HDRI asset: {src}")
        paths[key] = src

    meadow_exr = paths["meadow_exr"]
    factory_exr = paths["factory_exr"]
    skybox_meadow = cache_dir / "skybox_meadow.png"
    skybox_factory = cache_dir / "skybox_factory_yard.png"
    _bake_exr_to_mujoco_skybox(meadow_exr, skybox_meadow, face_px=512, exposure=0.85, yaw_offset_deg=35.0)
    _bake_exr_to_mujoco_skybox(factory_exr, skybox_factory, face_px=512, exposure=0.95, yaw_offset_deg=-25.0)
    paths["skybox_meadow"] = skybox_meadow
    paths["skybox_factory_yard"] = skybox_factory

    water_mtn = cache_dir / "water_mountain_v4.png"
    water_con = cache_dir / "water_construction_v3.png"
    _generate_realistic_water_tex(
        meadow_exr,
        water_mtn,
        tint_rgb=(52.0, 46.0, 38.0),
        sky_weight=0.68,
        exposure=0.80,
        sky_tint=(0.88, 0.96, 1.12),
        lat_range=(0.04, 0.17),
    )
    _generate_realistic_water_tex(
        factory_exr, water_con, tint_rgb=(24.0, 38.0, 54.0), sky_weight=0.64, exposure=0.72, sky_tint=(0.82, 0.95, 1.16)
    )
    paths["water_mountain_tex"] = water_mtn
    paths["water_construction_tex"] = water_con

    for key, stem, kz, kr, stride, lscale in (
        ("tree_pine", "exterior_tree_0", 2.1, 0.35, 20, 1.55),
        ("tree_airy", "exterior_tree_airy_0", 2.1, 0.35, 20, 1.55),
        ("shrub", "exterior_shrub_0", 0.0, 0.0, 4, 1.20),
    ):
        obj_p = cache_dir / f"{key}_lite.obj"
        tex_p = cache_dir / f"{key}_lite_tex.png"
        _recenter_and_thin_foliage_obj(
            CAMPUS_NATIVE_DIR / f"{stem}.obj",
            CAMPUS_NATIVE_DIR / f"{stem}.png",
            obj_p,
            tex_p,
            keep_z_below=kz,
            keep_r_below=kr,
            canopy_stride=stride,
            leaf_scale=lscale,
            max_tex_px=1024,
        )
        paths[f"{key}_obj"] = obj_p
        paths[f"{key}_tex"] = tex_p

    # Rich dense-canopy meshes specifically for Blender Cycles GPU ray tracing.
    for key, stem, kz, kr, stride, lscale in (
        ("tree_pine_rich", "exterior_tree_0", 2.1, 0.35, 4, 1.22),
        ("tree_airy_rich", "exterior_tree_airy_0", 2.1, 0.35, 4, 1.20),
        ("shrub_rich", "exterior_shrub_0", 0.0, 0.0, 1, 1.05),
    ):
        obj_p = cache_dir / f"{key}.obj"
        tex_p = cache_dir / f"{key}_tex.png"
        _recenter_and_thin_foliage_obj(
            CAMPUS_NATIVE_DIR / f"{stem}.obj",
            CAMPUS_NATIVE_DIR / f"{stem}.png",
            obj_p,
            tex_p,
            keep_z_below=kz,
            keep_r_below=kr,
            canopy_stride=stride,
            leaf_scale=lscale,
            max_tex_px=2048,
        )
        paths[f"{key}_obj"] = obj_p
        paths[f"{key}_tex"] = tex_p

    for key, stem in (
        ("street_light", "exterior_street_light_0"),
        ("shipping_container", "exterior_shipping_container_0"),
        ("delivery_truck", "exterior_delivery_truck_0"),
        ("pallet_cargo", "exterior_pallet_cargo_0"),
        ("guardhouse", "exterior_guardhouse_0"),
    ):
        obj_p = cache_dir / f"{key}_recentered.obj"
        tex_p = cache_dir / f"{key}_tex.png"
        _recenter_baked_obj(
            CAMPUS_NATIVE_DIR / f"{stem}.obj",
            CAMPUS_NATIVE_DIR / f"{stem}.png",
            obj_p,
            tex_p,
            max_tex_px=1024,
        )
        paths[f"{key}_obj"] = obj_p
        paths[f"{key}_tex"] = tex_p

    for name, rel_glb, height_m in (
        ("forklift", "forklift/1.0.0/model.glb", 2.05),
        ("barrel", "ph_barrel/1.0.0/model.glb", 0.88),
        ("waste_container", "waste_container/1.0.0/model.glb", 1.25),
        ("electrical_cabinet", "electrical_cabinet/1.0.0/model.glb", 1.55),
    ):
        obj_p = cache_dir / f"{name}.obj"
        tex_p = cache_dir / f"{name}_tex.png"
        _extract_glb_to_obj_and_tex(INDUSTRIAL_LIB / rel_glb, obj_p, tex_p, height_m)
        paths[f"{name}_obj"] = obj_p
        paths[f"{name}_tex"] = tex_p

    _write_rock_obj(cache_dir / "crag_large.obj", seed=11, radii=(1.35, 1.05, 0.95), roughness=0.30)
    _write_rock_obj(cache_dir / "boulder_med.obj", seed=23, radii=(0.68, 0.54, 0.44), roughness=0.26)
    _write_rock_obj(cache_dir / "scree_slab.obj", seed=37, radii=(0.24, 0.19, 0.11), roughness=0.22)
    _write_cylinder_obj(cache_dir / "fallen_log_v2.obj", length=2.4, radius=0.14, axis="x")
    _write_cylinder_obj(cache_dir / "trail_post_v2.obj", length=1.1, radius=0.06, axis="z")
    _write_jersey_barrier_obj(cache_dir / "road_barrier.obj")

    paths["crag_large_obj"] = cache_dir / "crag_large.obj"
    paths["boulder_med_obj"] = cache_dir / "boulder_med.obj"
    paths["scree_slab_obj"] = cache_dir / "scree_slab.obj"
    paths["fallen_log_obj"] = cache_dir / "fallen_log_v2.obj"
    paths["trail_post_obj"] = cache_dir / "trail_post_v2.obj"
    paths["road_barrier_obj"] = cache_dir / "road_barrier.obj"
    return paths


# ---------------------------------------------------------------------------
# Scene 1: Wilderness Mountain Trail (Flagship 3D Alpine Mountain + Potholes)
# ---------------------------------------------------------------------------

def _mountain_trail_y(x: Any) -> Any:
    return 20.0 + 0.55 * np.sin((np.asarray(x) - 12.0) / 5.2)


def _eval_mountain_elevation(XX: np.ndarray, YY: np.ndarray, fbm_large: np.ndarray, fbm_detail: np.ndarray) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    trail_y = _mountain_trail_y(XX)
    dy = YY - trail_y

    # Gentle uphill trail profile: flat staging near start (x<=13.8) -> +0.78 m summit -> ridge roll.
    up_t = _smoothstep(13.8, 25.0, XX)
    down_t = _smoothstep(25.5, 31.8, XX)
    z_trail = 0.78 * up_t - 0.22 * down_t

    # Gently sloping alpine meadow & rocky valley flanks + distant peaks wrapping the horizon.
    trail_w = (1.0 - _smoothstep(2.0, 3.2, np.abs(dy))) * (1.0 - _smoothstep(32.5, 41.0, XX))
    north_dist = np.maximum(0.0, dy - 2.50)
    south_dist = np.maximum(0.0, -dy - 2.50)
    north_hill = 0.28 * (north_dist ** 1.15) * (0.65 + 0.70 * fbm_large)
    south_knoll = 0.16 * (south_dist ** 1.08) * (0.65 + 0.70 * fbm_large)
    south_ridge = 1.25 * (_smoothstep(8.0, 16.5, south_dist) ** 1.3) * (0.65 + 0.70 * fbm_large)

    # Distant alpine ridge ring strictly outside the playable valley [8..33.5, 8..32].
    edge_x = np.maximum(_smoothstep(8.0, 0.5, XX), _smoothstep(33.5, 51.0, XX))
    edge_y = np.maximum(_smoothstep(8.0, 0.5, YY), _smoothstep(32.0, 39.5, YY))
    ring_peaks = 7.2 * (np.maximum(edge_x, edge_y) ** 1.35) * (0.55 + 0.90 * fbm_large)

    Z = z_trail + (1.0 - trail_w) * (north_hill + south_knoll + south_ridge + ring_peaks + 0.35 * (fbm_detail - 0.5))
    # Tiny natural micro-texture outside puddles (<= 1.2 cm) on dirt path.
    Z += trail_w * 0.014 * (fbm_detail - 0.5)

    # Zone 1: Mountain Muddy Puddle at x=17.0 (shallow -0.09 m basin)
    z1x, z1y = 17.0, float(_mountain_trail_y(17.0))
    nx1 = (XX - z1x) / 1.05
    ny1 = (YY - z1y) / 0.78
    d1 = np.hypot(nx1 / 1.04, ny1 / 1.00) / _puddle_lobe(np.arctan2(-ny1, nx1))
    m1_dip = np.clip((1.0 - d1) / 0.35, 0.0, 1.0)
    m1_dip = m1_dip * m1_dip * (3.0 - 2.0 * m1_dip)
    Z -= 0.095 * m1_dip

    # Zone 2: Landslide Loose Scree & Shallow Corrugated Potholes at x=22.2, dy=-0.15
    z2x, z2y = 22.2, float(_mountain_trail_y(22.2)) - 0.15
    nx2 = (XX - z2x) / 1.45
    ny2 = (YY - z2y) / 0.92
    d2 = np.hypot(nx2, ny2)
    env2 = 1.0 - _smoothstep(0.45, 1.02, d2)
    ripple2 = 0.042 * np.sin((XX - z2x) * 6.5) * np.cos((YY - z2y) * 5.0) - 0.055 * (1.0 - _smoothstep(0.0, 0.7, d2))
    Z += env2 * ripple2

    # Zone 3: Real 3D Deep Eroded Washout Pit at x=26.8 (-0.58 m sheer steep-walled crater)
    z3x, z3y = 26.8, float(_mountain_trail_y(26.8))
    nx3 = (XX - z3x) / 1.05
    ny3 = (YY - z3y) / 0.78
    d3 = np.hypot(nx3 / 1.04, ny3 / 1.00) / _puddle_lobe(np.arctan2(-ny3, nx3))
    pit_mask = 1.0 - _smoothstep(0.86, 0.94, d3)
    rim_ridge = np.exp(-((d3 - 1.03) ** 2) / 0.012) * 0.045
    Z = Z - 0.58 * pit_mask + rim_ridge

    masks = {
        "dy": dy,
        "trail_w": trail_w,
        "d1": d1,
        "m1_core": np.clip((1.0 - d1) * 14.0, 0.0, 1.0),
        "m1_halo": np.clip((1.14 - d1) * 9.0, 0.0, 1.0) * (1.0 - np.clip((1.0 - d1) * 14.0, 0.0, 1.0)),
        "d2": d2,
        "m2_scree": env2,
        "d3": d3,
        "m3_pit": pit_mask,
        "m3_rim": np.clip((1.22 - d3) * 7.0, 0.0, 1.0) * (1.0 - pit_mask),
    }
    return Z, masks


def build_wilderness_mountain_field(scene_dir: Path, paths: dict[str, Path]) -> TerrainField:
    scene_dir.mkdir(parents=True, exist_ok=True)
    x_min, x_max, y_min, y_max = 0.0, 52.0, 0.0, 40.0
    nrow, ncol = 384, 512
    xs = np.linspace(x_min, x_max, ncol)
    ys = np.linspace(y_min, y_max, nrow)
    XX, YY = np.meshgrid(xs, ys)

    fbm_l = _fbm_2d(nrow, ncol, 101, ((10, 0.55), (22, 0.30), (44, 0.15)))
    fbm_d = _fbm_2d(nrow, ncol, 202, ((48, 0.55), (96, 0.30), (192, 0.15)))
    Z, _ = _eval_mountain_elevation(XX, YY, fbm_l, fbm_d)
    z_min, z_max = float(Z.min()), float(Z.max())
    elev = max(z_max - z_min, 1e-3)
    Z_norm = ((Z - z_min) / elev).astype("<f4")
    hf_path = scene_dir / "mountain_hf.bin"
    hf_path.write_bytes(struct.pack("<ii", nrow, ncol) + Z_norm.tobytes())

    # 3072x2304 normal-mapped PBR terrain texture on identical world coordinate grid.
    tex_w, tex_h = 3072, 2304
    txs = np.linspace(x_min, x_max, tex_w)
    tys = np.linspace(y_min, y_max, tex_h)
    TXX, TYY = np.meshgrid(txs, tys)
    fbm_l_t = _fbm_2d(tex_h, tex_w, 101, ((10, 0.55), (22, 0.30), (44, 0.15)))
    fbm_d_t = _fbm_2d(tex_h, tex_w, 202, ((48, 0.55), (96, 0.30), (192, 0.15)))
    TZ_hr, m_t = _eval_mountain_elevation(TXX, TYY, fbm_l_t, fbm_d_t)

    grass_t = _sample_pbr_layer(paths["grass"], TXX, TYY, tile_size_m=5.2, max_px=2048)
    dirt_raw = _sample_pbr_layer(paths["rocky_trail"], TXX, TYY, tile_size_m=3.8, max_px=2048)
    mtn_rock = _sample_pbr_layer(paths["mountainside"], TXX, TYY, tile_size_m=7.5, max_px=2048)
    granite = _sample_pbr_layer(paths["rock_tex"], TXX, TYY, tile_size_m=3.2, max_px=2048)

    grass_nx, grass_ny = _sample_normal_layer(paths["grass_nor"], TXX, TYY, tile_size_m=5.2, max_px=2048)
    dirt_nx, dirt_ny = _sample_normal_layer(paths["rocky_trail_nor"], TXX, TYY, tile_size_m=3.8, max_px=2048)
    mtn_nx, mtn_ny = _sample_normal_layer(paths["mountainside_nor"], TXX, TYY, tile_size_m=7.5, max_px=2048)

    # Warm highland brown dirt path (distinct hue from lush alpine green grass for VLM/SAN).
    dirt_gray = dirt_raw.mean(axis=2, keepdims=True)
    dirt_t = np.clip(
        dirt_gray * np.array([1.14, 0.90, 0.64]) + np.array([22.0, 10.0, 0.0]),
        0.0,
        245.0,
    )
    grass_t = np.clip(grass_t * np.array([0.88, 1.06, 0.80]), 0.0, 240.0)

    # Blend trail dirt into alpine meadow grass using organic fBm-modulated boundary.
    trail_edge = np.abs(m_t["dy"]) + 0.32 * (fbm_l_t - 0.5)
    trail_alpha = 1.0 - _smoothstep(1.90, 2.55, trail_edge)
    albedo = grass_t * (1.0 - trail_alpha[:, :, None]) + dirt_t * trail_alpha[:, :, None]

    # Subtle dual footpath / wheel-rut darkening along the mountain dirt track.
    rut_mask = np.exp(-((np.abs(m_t["dy"]) - 0.42) ** 2) / 0.020) * trail_alpha
    albedo = albedo * (1.0 - 0.14 * rut_mask[:, :, None])

    # Blend steep alpine rock faces & high ridge crests onto mountain walls.
    gy, gx = np.gradient(TZ_hr, (y_max - y_min) / (tex_h - 1), (x_max - x_min) / (tex_w - 1))
    slope_mag = np.hypot(gx, gy)
    rock_blend = np.clip(_smoothstep(0.32, 0.62, slope_mag) * (1.0 - trail_alpha), 0.0, 0.92)
    albedo = albedo * (1.0 - rock_blend[:, :, None]) + mtn_rock * rock_blend[:, :, None]

    tan_nx = (grass_nx * (1.0 - trail_alpha) + dirt_nx * trail_alpha) * (1.0 - rock_blend) + mtn_nx * rock_blend
    tan_ny = (grass_ny * (1.0 - trail_alpha) + dirt_ny * trail_alpha) * (1.0 - rock_blend) + mtn_ny * rock_blend

    crest_snow = np.clip(_smoothstep(4.2, 7.6, TZ_hr + 0.9 * fbm_l_t) * (1.0 - _smoothstep(0.42, 0.85, slope_mag)), 0.0, 0.72)
    snow_rgb = np.array([216.0, 222.0, 228.0])
    albedo = albedo * (1.0 - crest_snow[:, :, None]) + snow_rgb * crest_snow[:, :, None]

    # Zone 1: Soft natural wet-mud bank transition under the sky-reflecting puddle sheet.
    m1_halo = np.clip((1.22 - m_t["d1"]) * 5.0, 0.0, 1.0)[:, :, None]
    m1_core = m_t["m1_core"][:, :, None]
    albedo = albedo * (1.0 - m1_halo * 0.24) * (1.0 - m1_core * 0.34)

    # Zone 2: Bright pale dusty granite landslide scree + dark shadowed pothole troughs.
    scree_col = np.clip(granite * np.array([1.28, 1.25, 1.20]) + 18.0, 0.0, 248.0)
    m2 = np.clip(m_t["m2_scree"] * (0.88 + 0.25 * (fbm_d_t - 0.5)), 0.0, 1.0)[:, :, None]
    albedo = albedo * (1.0 - m2) + scree_col * m2

    # Zone 3: Deep dark earthy eroded washout pit + rocky gravel rim.
    m3_rim = m_t["m3_rim"][:, :, None]
    m3_pit = m_t["m3_pit"][:, :, None]
    albedo = albedo * (1.0 - m3_rim * 0.35) + granite * (m3_rim * 0.35)
    pit_floor = np.clip(granite * np.array([0.28, 0.23, 0.19]), 12.0, 85.0)
    albedo = albedo * (1.0 - m3_pit) + pit_floor * m3_pit

    puddle_ao_mask = np.clip(m_t["m1_core"] + 0.55 * m1_halo[:, :, 0], 0.0, 1.0)
    shaded_sn = _shade_terrain_albedo(
        albedo,
        TZ_hr,
        (x_max - x_min) / (tex_w - 1),
        (y_max - y_min) / (tex_h - 1),
        tangent_xy=(tan_nx, tan_ny),
        normal_strength=0.45,
        puddle_ao_mask=puddle_ao_mask,
    )
    tex_path = scene_dir / "mountain_albedo.png"
    # Flip rows vertically: MuJoCo hfield row 0 is South (-Y), while PNG row 0 maps to North (+Y).
    Image.fromarray(shaded_sn[::-1, :, :], mode="RGB").save(tex_path)
    m_wet = np.clip(m1_halo[:, :, 0] * 0.90 + m_t["m1_core"] + m_t["m3_rim"] * 0.45, 0.0, 1.0)
    det_b = np.clip(1.0 - 0.30 * rut_mask - 0.25 * m2[:, :, 0] * (1.0 - fbm_d_t), 0.30, 1.0)
    splat_path, detail_path = _save_blender_masks(
        scene_dir,
        "mountain",
        splat_r=trail_alpha,
        splat_g=np.clip(rock_blend + 0.85 * m2[:, :, 0], 0.0, 1.0),
        splat_b=m_wet,
        det_r=m_t["m3_pit"],
        det_g=np.zeros_like(trail_alpha),
        det_b=det_b,
    )

    z1_xy = (17.0, float(_mountain_trail_y(17.0)))
    z2_xy = (22.2, float(_mountain_trail_y(22.2)) - 0.15)
    z3_xy = (26.8, float(_mountain_trail_y(26.8)))
    zones = [
        HazardZone("mud_puddle", "山道积水泥坑", "puddle", z1_xy, (1.05, 0.78), (0.82, 0.58), _contour_xy(*z1_xy, 1.05, 0.78), 0.095, True, False),
        HazardZone("scree_potholes", "滑坡碎石浅坑", "scree", z2_xy, (1.35, 0.85), (1.05, 0.65), _contour_xy(*z2_xy, 1.35, 0.85), 0.085, True, False),
        HazardZone("washout_pit", "真3D冲沟深坑", "pit", z3_xy, (1.05, 0.78), (0.85, 0.62), _contour_xy(*z3_xy, 1.05, 0.78), 0.58, True, True),
    ]

    xs_ref = np.linspace(11.0, 32.0, 120)
    trail_ref = np.column_stack([xs_ref, _mountain_trail_y(xs_ref)])

    field_obj = TerrainField(
        scene_id="wilderness_mountain_trail",
        title_cn="野外高山林道",
        subtitle_cn="坡度+积水泥坑+碎石浅坑+深坑",
        domain_id=251,
        x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
        nrow=nrow, ncol=ncol, xs=xs, ys=ys, XX=XX, YY=YY, Z=Z,
        z_min=z_min, elev=elev,
        start_xy=(12.0, float(_mountain_trail_y(12.0)) + 0.35),
        goal_xy=(30.5, float(_mountain_trail_y(30.5)) + 0.45),
        nav_xlim=(6.0, 38.0), nav_ylim=(10.0, 30.0),
        zones=zones, trail_ref_xy=trail_ref, albedo_sn_rgb=shaded_sn,
        hfield_path=hf_path, texture_path=tex_path,
        timeout_s=95.0, max_speed_mps=0.78, vlm_refresh_s=4.5,
    )

    # Organic contoured water puddle mesh hugging the mountain trail slope + rainwater at washout floor.
    water_obj = scene_dir / "mountain_puddle_water.obj"
    _write_water_patch_obj(water_obj, field_obj, z1_xy, (1.05, 0.78), z_offset_m=-0.032)
    pit_water_obj = scene_dir / "mountain_washout_water.obj"
    _write_water_patch_obj(pit_water_obj, field_obj, z3_xy, (0.72, 0.54), z_offset_m=0.16)

    # Build MJCF scene XML.
    root, asset, wb = _make_outdoor_root(
        scene_dir,
        sky_rgb1="0.28 0.56 0.90",
        sky_rgb2="0.86 0.92 0.98",
        haze_rgba="0.72 0.82 0.92 1",
        sun_pos="14 -8 24",
        sun_dir="0.32 0.28 -0.82",
        skybox_png=paths["skybox_meadow"],
    )
    ET.SubElement(
        asset,
        "hfield",
        {
            "name": "terrain_hf",
            "file": str(hf_path.resolve()),
            "content_type": "image/vnd.mujoco.hfield",
            "size": f"{0.5 * (x_max - x_min):.3f} {0.5 * (y_max - y_min):.3f} {elev:.6f} 1.5",
        },
    )
    ET.SubElement(asset, "texture", {"name": "tex_hf", "type": "2d", "file": str(tex_path.resolve())})
    ET.SubElement(asset, "material", {"name": "mat_hf", "texture": "tex_hf", "shininess": "0.06", "specular": "0.04"})
    ET.SubElement(
        wb,
        "geom",
        {
            "name": "mountain_terrain",
            "type": "hfield",
            "hfield": "terrain_hf",
            "pos": f"{0.5 * (x_min + x_max):.3f} {0.5 * (y_min + y_max):.3f} {z_min:.6f}",
            "material": "mat_hf",
            "group": "1",
            "contype": "1",
            "conaffinity": "1",
            "condim": "3",
            "friction": "1.0 0.02 0.001",
        },
    )

    # Water overlay meshes in group="2" (visible to RGB camera + 3rd person, transparent to LiDAR).
    ET.SubElement(asset, "mesh", {"name": "mesh_water_puddle", "file": str(water_obj.resolve())})
    ET.SubElement(asset, "mesh", {"name": "mesh_water_pit", "file": str(pit_water_obj.resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_water_puddle", "type": "2d", "file": str(paths["water_mountain_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_water_puddle", "texture": "tex_water_puddle", "shininess": "0.95", "specular": "0.80", "reflectance": "0.35"})
    ET.SubElement(wb, "geom", {"name": "water_sheet", "type": "mesh", "mesh": "mesh_water_puddle", "material": "mat_water_puddle", "group": "2", "contype": "0", "conaffinity": "0"})
    ET.SubElement(wb, "geom", {"name": "water_sheet_pit", "type": "mesh", "mesh": "mesh_water_pit", "material": "mat_water_puddle", "group": "2", "contype": "0", "conaffinity": "0"})

    # Register meshes & textures.
    mesh_assets = [
        ("tree_pine", paths["tree_pine_obj"], paths["tree_pine_tex"], "0.04", "0.05"),
        ("tree_airy", paths["tree_airy_obj"], paths["tree_airy_tex"], "0.04", "0.05"),
        ("shrub", paths["shrub_obj"], paths["shrub_tex"], "0.04", "0.04"),
        ("crag_large", paths["crag_large_obj"], paths["mountainside"], "0.08", "0.06"),
        ("boulder_med", paths["boulder_med_obj"], paths["rock_tex"], "0.08", "0.08"),
        ("scree_slab", paths["scree_slab_obj"], paths["rock_tex"], "0.08", "0.08"),
        ("fallen_log", paths["fallen_log_obj"], paths["bark_tex"], "0.05", "0.05"),
        ("trail_post", paths["trail_post_obj"], paths["bark_tex"], "0.05", "0.05"),
    ]
    for nm, mobj, mtex, shin, spec, emis in [
        (*item, "0.14" if item[0] in ("tree_pine", "tree_airy", "shrub") else "0.0")
        for item in mesh_assets
    ]:
        ET.SubElement(asset, "mesh", {"name": f"mesh_{nm}", "file": str(mobj.resolve())})
        ET.SubElement(asset, "texture", {"name": f"tex_{nm}", "type": "2d", "file": str(mtex.resolve())})
        ET.SubElement(asset, "material", {"name": f"mat_{nm}", "texture": f"tex_{nm}", "shininess": shin, "specular": spec, "emission": emis})

    # Place rich mountain flora (trees/shrubs on flanks, group=2) & boulders (some colliding in group=1).
    rng = np.random.default_rng(31415)
    collider_pts: list[np.ndarray] = []

    def _safe_prop_pos(px: float, py: float, min_trail_d: float) -> bool:
        ty = float(_mountain_trail_y(px))
        if abs(py - ty) < min_trail_d:
            return False
        if math.hypot(px - field_obj.start_xy[0], py - field_obj.start_xy[1]) < 3.0:
            return False
        if math.hypot(px - field_obj.goal_xy[0], py - field_obj.goal_xy[1]) < 3.0:
            return False
        return True

    # Alpine pine & birch grove framing north mountain wall & upper south crest (clear south & rear camera corridors).
    bl_trees: list[dict[str, Any]] = []
    bl_props: list[dict[str, Any]] = []
    tree_idx = 0
    for _ in range(180):
        tx = float(rng.uniform(3.0, 44.0))
        side = 1.0 if tree_idx % 3 != 0 else -1.0
        off_min = 6.2 if side > 0 else 7.5
        if tx < 13.5:
            off_min = max(off_min, 8.5)
        off_max = 15.5 if side > 0 else 16.5
        ty = float(_mountain_trail_y(tx)) + side * float(rng.uniform(off_min, off_max))
        if not (2.5 <= ty <= 37.5) or not _safe_prop_pos(tx, ty, 3.0):
            continue
        tz = field_obj.z_at(tx, ty) - 0.15
        kind = "tree_pine" if rng.random() < 0.68 else "tree_airy"
        yaw = float(rng.uniform(-math.pi, math.pi))
        ET.SubElement(wb, "geom", {
            "name": f"tree_{tree_idx}", "type": "mesh", "mesh": f"mesh_{kind}", "material": f"mat_{kind}",
            "pos": f"{tx:.2f} {ty:.2f} {tz:.2f}", "euler": f"0 0 {yaw:.2f}",
            "group": "2", "contype": "0", "conaffinity": "0",
        })
        bl_trees.append({"kind": kind, "pos": [tx, ty, tz], "yaw": yaw, "scale": 1.0})
        tree_idx += 1
        if tree_idx >= 18:
            break

    # Trailside mountain bushes & ferns kept outside the start/chase camera corridor.
    shrub_idx = 0
    for _ in range(180):
        sx = float(rng.uniform(11.5, 38.0))
        side = 1.0 if shrub_idx % 2 == 0 else -1.0
        s_off = (3.6, 9.5) if side > 0 else (3.8, 10.5)
        sy = float(_mountain_trail_y(sx)) + side * float(rng.uniform(*s_off))
        if not (2.0 <= sy <= 38.0) or not _safe_prop_pos(sx, sy, 2.3):
            continue
        sz = field_obj.z_at(sx, sy) - 0.08
        yaw = float(rng.uniform(-math.pi, math.pi))
        ET.SubElement(wb, "geom", {
            "name": f"shrub_{shrub_idx}", "type": "mesh", "mesh": "mesh_shrub", "material": "mat_shrub",
            "pos": f"{sx:.2f} {sy:.2f} {sz:.2f}", "euler": f"0 0 {yaw:.2f}",
            "group": "2", "contype": "0", "conaffinity": "0",
        })
        bl_trees.append({"kind": "shrub", "pos": [sx, sy, sz], "yaw": yaw, "scale": 1.0})
        shrub_idx += 1
        if shrub_idx >= 20:
            break

    # Flanking mountain boulders (physical group=1 + reflected in map.pcd so LiDAR + OctoPlanner see them).
    boulder_spots = [
        (14.5, 3.35, "boulder_med"), (18.4, -4.55, "crag_large"), (20.8, 3.55, "boulder_med"),
        (24.6, -5.00, "crag_large"), (28.2, 3.35, "boulder_med"), (29.8, -3.55, "boulder_med"),
        (16.2, -3.65, "boulder_med"), (25.5, 4.10, "crag_large"), (32.4, 3.25, "boulder_med"),
        (33.0, -3.75, "crag_large"), (13.4, 4.05, "crag_large"), (21.8, 3.25, "boulder_med"),
    ]
    for bi, (bx, bdy, bmesh) in enumerate(boulder_spots):
        by = float(_mountain_trail_y(bx)) + bdy
        bz = field_obj.z_at(bx, by) - 0.10
        yaw = float(rng.uniform(-math.pi, math.pi))
        ET.SubElement(wb, "geom", {
            "name": f"rock_{bi}", "type": "mesh", "mesh": f"mesh_{bmesh}", "material": f"mat_{bmesh}",
            "pos": f"{bx:.2f} {by:.2f} {bz:.2f}", "euler": f"0 0 {yaw:.2f}",
            "group": "1", "contype": "1", "conaffinity": "1",
        })
        bl_props.append({"key": bmesh, "obj": str(paths[f"{bmesh}_obj"].resolve()), "tex": "", "pos": [bx, by, bz], "euler": [0.0, 0.0, yaw]})
        r_approx = 1.45 if bmesh == "crag_large" else 0.72
        h_approx = 1.15 if bmesh == "crag_large" else 0.55
        collider_pts.append(_sample_cylinder_pcd(bx, by, bz + 0.05, r_approx, h_approx, step=0.14))

    # Small surface cobbles around landslide scree zone (visual only, <= 7 cm, so wheels roll unobstructed around rim).
    for si in range(9):
        ang = si * (2.0 * math.pi / 9.0) + 0.2
        cx = z2_xy[0] + 0.95 * math.cos(ang) * (0.75 + 0.25 * (si % 2))
        cy = z2_xy[1] + 0.62 * math.sin(ang) * (0.75 + 0.25 * ((si + 1) % 2))
        cz = field_obj.z_at(cx, cy) - 0.03
        ET.SubElement(wb, "geom", {
            "name": f"scree_cobble_{si}", "type": "mesh", "mesh": "mesh_scree_slab", "material": "mat_scree_slab",
            "pos": f"{cx:.2f} {cy:.2f} {cz:.2f}", "euler": f"0 0 {ang:.2f}",
            "group": "2", "contype": "0", "conaffinity": "0",
        })
        bl_props.append({"key": "scree_slab", "obj": str(paths["scree_slab_obj"].resolve()), "tex": "", "pos": [cx, cy, cz], "euler": [0.0, 0.0, ang]})

    # Fallen timber logs & wooden trail marker posts along outer meadow shoulders.
    for li, (lx, ldy, lyaw) in enumerate(((15.2, -3.2, 0.35), (24.0, 3.1, -0.45))):
        ly = float(_mountain_trail_y(lx)) + ldy
        lz = field_obj.z_at(lx, ly) - 0.06
        ET.SubElement(wb, "geom", {
            "name": f"log_{li}", "type": "mesh", "mesh": "mesh_fallen_log", "material": "mat_fallen_log",
            "pos": f"{lx:.2f} {ly:.2f} {lz:.2f}", "euler": f"0 0 {lyaw:.2f}",
            "group": "2", "contype": "0", "conaffinity": "0",
        })
        bl_props.append({"key": "fallen_log", "obj": str(paths["fallen_log_obj"].resolve()), "tex": "", "pos": [lx, ly, lz - 0.06], "euler": [0.0, 0.0, lyaw]})
    for pi, (px, pdy) in enumerate(((13.8, -2.15), (19.6, 2.20), (29.2, 2.15))):
        py = float(_mountain_trail_y(px)) + pdy
        pz = field_obj.z_at(px, py) - 0.12
        ET.SubElement(wb, "geom", {
            "name": f"post_{pi}", "type": "mesh", "mesh": "mesh_trail_post", "material": "mat_trail_post",
            "pos": f"{px:.2f} {py:.2f} {pz:.2f}",
            "group": "2", "contype": "0", "conaffinity": "0",
        })

    # Organic 3D grass tufts along trail meadow borders + dense loose granite stones on Zone 2 scree.
    grass_xy: list[list[float]] = []
    for _ in range(3200):
        gx_p = float(rng.uniform(7.5, 36.5))
        gy_p = float(rng.uniform(9.5, 31.0))
        d_tr = abs(gy_p - float(_mountain_trail_y(gx_p)))
        if 2.20 <= d_tr <= 9.5 and math.hypot(gx_p - 12.0, gy_p - 20.3) > 2.2:
            grass_xy.append([round(gx_p, 2), round(gy_p, 2)])
            if len(grass_xy) >= 1350:
                break
    scree_xy: list[list[float]] = []
    for _ in range(400):
        ax = float(rng.uniform(-1.05, 1.05))
        ay = float(rng.uniform(-0.68, 0.68))
        if (ax / 1.05) ** 2 + (ay / 0.68) ** 2 <= 1.0:
            scree_xy.append([round(z2_xy[0] + ax, 2), round(z2_xy[1] + ay, 2)])
            if len(scree_xy) >= 110:
                break

    field_obj.blender_spec = {
        **_common_blender_pbr_paths(paths),
        "scene_id": "wilderness_mountain_trail",
        "hf_bin_path": str(hf_path.resolve()),
        "x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max,
        "z_min": z_min, "elev": elev,
        "splat_rgb_path": str(splat_path.resolve()),
        "detail_rgb_path": str(detail_path.resolve()),
        "hdri_exr_path": str(paths["meadow_exr"].resolve()),
        "hdri_rot_deg": 35.0,
        "hdri_strength": 1.05,
        "exposure": -0.25,
        "sun_dir": [0.32, 0.28, -0.82],
        "normal_strength": 0.72,
        "layers": {
            "base": {"diff": str(paths["grass_diff"].resolve()), "nor": str(paths["grass_nor"].resolve()), "rough": str(paths["grass_rough"].resolve()), "tile_m": 4.8, "tint": [0.74, 1.12, 0.68]},
            "path": {"diff": str(paths["rocky_trail_diff"].resolve()), "nor": str(paths["rocky_trail_nor"].resolve()), "rough": str(paths["rocky_trail_rough"].resolve()), "tile_m": 3.2, "tint": [1.42, 1.16, 0.82]},
            "rock": {"diff": str(paths["mountainside_diff"].resolve()), "nor": str(paths["mountainside_nor"].resolve()), "arm": str(paths["mountainside_arm"].resolve()), "tile_m": 6.8},
            "snow_z": 4.3,
        },
        "water_meshes": [str(water_obj.resolve()), str(pit_water_obj.resolve())],
        "water_cfg": {"base_color": [0.042, 0.040, 0.032], "roughness": 0.025, "transmission": 0.28},
        "trees": bl_trees,
        "props": bl_props,
        "boxes": [],
        "benches": [],
        "scatter": {"grass_xy": grass_xy, "scree_xy": scree_xy},
    }

    # Perimeter virtual bounding walls in map.pcd only so OctoPlanner3D search stays inside valley.
    collider_pts.append(_sample_box_wall_ring(field_obj.nav_xlim, field_obj.nav_ylim, field_obj.z_at, wall_h=2.5))
    field_obj.collider_points = np.vstack(collider_pts) if collider_pts else np.zeros((0, 3), dtype=np.float32)

    out_xml = scene_dir / "scene_wilderness_mountain_trail.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field_obj.xml_path = out_xml
    return field_obj


# ---------------------------------------------------------------------------
# Scene 2: Park Curved Stone Walkway vs Meadow (`preferred_area` test)
# ---------------------------------------------------------------------------

def _park_path_y(x: Any) -> Any:
    x_arr = np.asarray(x)
    t = np.clip((x_arr - 10.5) / 11.0, 0.0, 1.0)
    return 12.0 + 2.05 * (np.sin(math.pi * t) ** 1.35)


def build_park_curved_meadow_field(scene_dir: Path, paths: dict[str, Path]) -> TerrainField:
    scene_dir.mkdir(parents=True, exist_ok=True)
    x_min, x_max, y_min, y_max = 0.0, 36.0, 0.0, 26.0
    nrow, ncol = 256, 360
    xs = np.linspace(x_min, x_max, ncol)
    ys = np.linspace(y_min, y_max, nrow)
    XX, YY = np.meshgrid(xs, ys)
    fbm_l = _fbm_2d(nrow, ncol, 404, ((8, 0.6), (18, 0.4)))

    # Subtle rolling meadow knoll at center (x=16, y=12.0, +0.12 m), while curved walkway stays flat z=0.02 m.
    knoll = 0.11 * np.exp(-(((XX - 16.0) / 3.2) ** 2 + ((YY - 12.0) / 1.8) ** 2))
    outer_berm = 1.6 * np.maximum(_smoothstep(5.5, 0.5, XX), _smoothstep(27.0, 35.5, XX)) ** 1.3 * (0.6 + 0.8 * fbm_l)
    outer_berm += 1.4 * np.maximum(_smoothstep(5.0, 0.5, YY), _smoothstep(20.5, 25.5, YY)) ** 1.3 * (0.6 + 0.8 * fbm_l)
    Z = 0.02 * np.sin(XX * 0.25) * np.cos(YY * 0.25) + knoll + outer_berm
    z_min, z_max = float(Z.min()), float(Z.max())
    elev = max(z_max - z_min, 1e-3)
    hf_path = scene_dir / "park_hf.bin"
    hf_path.write_bytes(struct.pack("<ii", nrow, ncol) + ((Z - z_min) / elev).astype("<f4").tobytes())

    tex_w, tex_h = 2560, 1792
    TXX, TYY = np.meshgrid(np.linspace(x_min, x_max, tex_w), np.linspace(y_min, y_max, tex_h))
    knoll_t = 0.11 * np.exp(-(((TXX - 16.0) / 3.2) ** 2 + ((TYY - 12.0) / 1.8) ** 2))
    fbm_t = _fbm_2d(tex_h, tex_w, 404, ((8, 0.6), (18, 0.4)))
    berm_t = 1.6 * np.maximum(_smoothstep(5.5, 0.5, TXX), _smoothstep(27.0, 35.5, TXX)) ** 1.3 * (0.6 + 0.8 * fbm_t)
    berm_t += 1.4 * np.maximum(_smoothstep(5.0, 0.5, TYY), _smoothstep(20.5, 25.5, TYY)) ** 1.3 * (0.6 + 0.8 * fbm_t)
    TZ_hr = 0.02 * np.sin(TXX * 0.25) * np.cos(TYY * 0.25) + knoll_t + berm_t

    grass_t = _sample_pbr_layer(paths["grass"], TXX, TYY, tile_size_m=4.6, max_px=2048) * np.array([0.86, 1.08, 0.77])
    stone_t = _sample_pbr_layer(paths["concrete"], TXX, TYY, tile_size_m=3.4, max_px=2048) * np.array([1.26, 1.24, 1.18])
    grass_nx, grass_ny = _sample_normal_layer(paths["grass_nor"], TXX, TYY, tile_size_m=4.6, max_px=2048)
    stone_nx, stone_ny = _sample_normal_layer(paths["concrete_nor"], TXX, TYY, tile_size_m=3.4, max_px=2048)

    # Staggered park sandstone-gray flagstone joints.
    row_id = np.floor(TYY / 0.55)
    x_stagger = TXX + 0.45 * (row_id % 2.0)
    seam = (np.abs((x_stagger % 0.90) - 0.45) < 0.016) | (np.abs((TYY % 0.55) - 0.275) < 0.014)
    stone_t[seam] *= 0.82

    d_path = np.abs(TYY - _park_path_y(TXX))
    walk_alpha = 1.0 - _smoothstep(0.95, 1.12, d_path)
    curb_band = (d_path >= 0.98) & (d_path <= 1.14)
    albedo = grass_t * (1.0 - walk_alpha[:, :, None]) + stone_t * walk_alpha[:, :, None]
    albedo[curb_band] = np.clip(albedo[curb_band] * 0.72 + np.array([68.0, 66.0, 62.0]), 0.0, 240.0)

    tan_nx = grass_nx * (1.0 - walk_alpha) + stone_nx * walk_alpha
    tan_ny = grass_ny * (1.0 - walk_alpha) + stone_ny * walk_alpha
    shaded_sn = _shade_terrain_albedo(
        albedo,
        TZ_hr,
        (x_max - x_min) / (tex_w - 1),
        (y_max - y_min) / (tex_h - 1),
        tangent_xy=(tan_nx, tan_ny),
        normal_strength=0.40,
    )
    tex_path = scene_dir / "park_albedo.png"
    Image.fromarray(shaded_sn[::-1, :, :], mode="RGB").save(tex_path)
    park_det_b = np.where(seam & (walk_alpha > 0.5), 0.65, np.where(curb_band, 0.82, 1.0))
    splat_path, detail_path = _save_blender_masks(
        scene_dir,
        "park",
        splat_r=walk_alpha,
        splat_g=np.where(curb_band, 0.78, 0.0),
        splat_b=np.zeros_like(walk_alpha),
        det_r=np.zeros_like(walk_alpha),
        det_g=np.zeros_like(walk_alpha),
        det_b=park_det_b,
    )

    meadow_xy = (16.0, 12.0)
    zones = [
        HazardZone("lawn_shortcut", "中央草坪 (非偏好区)", "meadow", meadow_xy, (2.4, 0.90), (2.0, 0.75), _contour_xy(*meadow_xy, 2.4, 0.90), 0.0, True, False),
    ]
    xs_ref = np.linspace(9.5, 22.5, 100)
    trail_ref = np.column_stack([xs_ref, _park_path_y(xs_ref)])

    field_obj = TerrainField(
        scene_id="park_curved_meadow",
        title_cn="公园弯道石板路与草坪",
        subtitle_cn="偏好区引导 (不抄近道踩草坪)",
        domain_id=252,
        x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
        nrow=nrow, ncol=ncol, xs=xs, ys=ys, XX=XX, YY=YY, Z=Z,
        z_min=z_min, elev=elev,
        start_xy=(10.0, 12.0), goal_xy=(22.0, 12.0),
        nav_xlim=(5.5, 27.0), nav_ylim=(6.0, 20.0),
        zones=zones, trail_ref_xy=trail_ref, albedo_sn_rgb=shaded_sn,
        hfield_path=hf_path, texture_path=tex_path,
        timeout_s=130.0, max_speed_mps=0.78, vlm_refresh_s=8.0,
    )

    root, asset, wb = _make_outdoor_root(
        scene_dir, sky_rgb1="0.34 0.64 0.94", sky_rgb2="0.88 0.94 0.99",
        haze_rgba="0.74 0.84 0.94 1", sun_pos="10 -6 20", sun_dir="0.30 0.25 -0.85",
        skybox_png=paths["skybox_meadow"],
    )
    ET.SubElement(asset, "hfield", {"name": "terrain_hf", "file": str(hf_path.resolve()), "content_type": "image/vnd.mujoco.hfield", "size": f"{0.5 * (x_max - x_min):.3f} {0.5 * (y_max - y_min):.3f} {elev:.6f} 1.2"})
    ET.SubElement(asset, "texture", {"name": "tex_hf", "type": "2d", "file": str(tex_path.resolve())})
    ET.SubElement(asset, "material", {"name": "mat_hf", "texture": "tex_hf", "shininess": "0.05", "specular": "0.04"})
    ET.SubElement(wb, "geom", {"name": "park_terrain", "type": "hfield", "hfield": "terrain_hf", "pos": f"{0.5 * (x_min + x_max):.3f} {0.5 * (y_min + y_max):.3f} {z_min:.6f}", "material": "mat_hf", "group": "1", "contype": "1", "conaffinity": "1", "condim": "3", "friction": "1.0 0.02 0.001"})

    for nm, mobj, mtex in (
        ("tree_pine", paths["tree_pine_obj"], paths["tree_pine_tex"]),
        ("tree_airy", paths["tree_airy_obj"], paths["tree_airy_tex"]),
        ("shrub", paths["shrub_obj"], paths["shrub_tex"]),
        ("boulder_med", paths["boulder_med_obj"], paths["rock_tex"]),
        ("street_light", paths["street_light_obj"], paths["street_light_tex"]),
    ):
        ET.SubElement(asset, "mesh", {"name": f"mesh_{nm}", "file": str(mobj.resolve())})
        ET.SubElement(asset, "texture", {"name": f"tex_{nm}", "type": "2d", "file": str(mtex.resolve())})
        ET.SubElement(asset, "material", {"name": f"mat_{nm}", "texture": f"tex_{nm}", "shininess": "0.05", "specular": "0.05", "emission": "0.14" if nm in ("tree_pine", "tree_airy", "shrub") else "0.0"})

    bl_trees: list[dict[str, Any]] = []
    bl_props: list[dict[str, Any]] = []
    bl_benches: list[list[float]] = []

    for li, (lx, ly) in enumerate(((11.8, 15.5), (16.0, 16.2), (20.2, 15.5))):
        lz = field_obj.z_at(lx, ly) - 0.04
        ET.SubElement(wb, "geom", {"name": f"park_lamp_{li}", "type": "mesh", "mesh": "mesh_street_light", "material": "mat_street_light", "pos": f"{lx:.2f} {ly:.2f} {lz:.2f}", "euler": "0 0 -1.57", "group": "2", "contype": "0", "conaffinity": "0"})
        bl_props.append({"key": "street_light", "obj": str(paths["street_light_obj"].resolve()), "tex": str(paths["street_light_tex"].resolve()), "pos": [lx, ly, lz], "euler": [0.0, 0.0, -1.57]})
    for bi, (bx, by) in enumerate(((13.8, 15.4), (18.2, 15.4))):
        bz_b = field_obj.z_at(bx, by) - 0.01
        _add_park_bench_geoms(wb, f"park_bench_{bi}", bx, by, bz_b, yaw=0.0)
        bl_benches.append([bx, by, bz_b, 0.0])

    collider_pts: list[np.ndarray] = []
    park_trees = [
        (11.5, 17.5, "tree_airy"), (15.8, 18.2, "tree_pine"), (20.2, 17.6, "tree_airy"),
        (12.2, 8.2, "tree_pine"), (17.0, 7.8, "tree_airy"), (21.5, 8.4, "tree_pine"),
        (25.2, 14.5, "tree_airy"), (25.5, 9.8, "tree_pine"), (7.5, 15.2, "tree_pine"),
    ]
    for ti, (tx, ty, tmesh) in enumerate(park_trees):
        tz = field_obj.z_at(tx, ty) - 0.12
        tyaw = 0.7 * ti
        ET.SubElement(wb, "geom", {"name": f"park_tree_{ti}", "type": "mesh", "mesh": f"mesh_{tmesh}", "material": f"mat_{tmesh}", "pos": f"{tx:.2f} {ty:.2f} {tz:.2f}", "euler": f"0 0 {tyaw:.2f}", "group": "2", "contype": "0", "conaffinity": "0"})
        bl_trees.append({"kind": tmesh, "pos": [tx, ty, tz], "yaw": tyaw, "scale": 1.0})
    for si, (sx, sy) in enumerate(((12.5, 9.8), (15.5, 9.4), (19.0, 9.8), (13.8, 16.4), (18.2, 16.2), (14.5, 12.4), (17.6, 12.3))):
        # Skip placing shrubs directly in front of start or inside narrow detour, keep scenic borders.
        if math.hypot(sx - 16.0, sy - 12.3) < 2.2:
            continue
        sz = field_obj.z_at(sx, sy) - 0.06
        syaw = si * 0.9
        ET.SubElement(wb, "geom", {"name": f"park_shrub_{si}", "type": "mesh", "mesh": "mesh_shrub", "material": "mat_shrub", "pos": f"{sx:.2f} {sy:.2f} {sz:.2f}", "euler": f"0 0 {syaw:.2f}", "group": "2", "contype": "0", "conaffinity": "0"})
        bl_trees.append({"kind": "shrub", "pos": [sx, sy, sz], "yaw": syaw, "scale": 1.0})
    park_rocks = ((13.2, 8.6), (18.8, 8.8), (14.2, 17.5), (18.5, 17.4))
    for bi, (bx, by) in enumerate(park_rocks):
        bz = field_obj.z_at(bx, by) - 0.08
        byaw = bi * 1.1
        ET.SubElement(wb, "geom", {"name": f"park_rock_{bi}", "type": "mesh", "mesh": "mesh_boulder_med", "material": "mat_boulder_med", "pos": f"{bx:.2f} {by:.2f} {bz:.2f}", "euler": f"0 0 {byaw:.2f}", "group": "1", "contype": "1", "conaffinity": "1"})
        bl_props.append({"key": "boulder_med", "obj": str(paths["boulder_med_obj"].resolve()), "tex": "", "pos": [bx, by, bz], "euler": [0.0, 0.0, byaw]})
        collider_pts.append(_sample_cylinder_pcd(bx, by, bz + 0.05, 0.48, 0.38, step=0.14))

    rng = np.random.default_rng(405)
    grass_xy: list[list[float]] = []
    for _ in range(4000):
        gx_p = float(rng.uniform(5.5, 26.5))
        gy_p = float(rng.uniform(6.5, 20.5))
        if abs(gy_p - float(_park_path_y(gx_p))) <= 1.24:
            continue
        if math.hypot(gx_p - 10.0, gy_p - 12.0) <= 1.5 or math.hypot(gx_p - 22.0, gy_p - 12.0) <= 1.5:
            continue
        if any(math.hypot(gx_p - rx, gy_p - ry) <= 1.0 for rx, ry in park_rocks):
            continue
        grass_xy.append([round(gx_p, 2), round(gy_p, 2)])
        if len(grass_xy) >= 1400:
            break

    field_obj.blender_spec = {
        **_common_blender_pbr_paths(paths),
        "scene_id": "park_curved_meadow",
        "hf_bin_path": str(hf_path.resolve()),
        "x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max,
        "z_min": z_min, "elev": elev,
        "splat_rgb_path": str(splat_path.resolve()),
        "detail_rgb_path": str(detail_path.resolve()),
        "hdri_exr_path": str(paths["meadow_exr"].resolve()),
        "hdri_rot_deg": 20.0,
        "hdri_strength": 1.05,
        "exposure": -0.20,
        "sun_dir": [0.30, 0.25, -0.85],
        "normal_strength": 0.65,
        "layers": {
            "base": {"diff": str(paths["grass_diff"].resolve()), "nor": str(paths["grass_nor"].resolve()), "rough": str(paths["grass_rough"].resolve()), "tile_m": 4.6, "tint": [0.86, 1.08, 0.77]},
            "path": {"diff": str(paths["concrete_diff"].resolve()), "nor": str(paths["concrete_nor"].resolve()), "rough": str(paths["concrete_rough"].resolve()), "tile_m": 3.4, "tint": [1.22, 1.20, 1.14]},
            "rock": {"diff": str(paths["rock_diff"].resolve()), "nor": str(paths["rock_nor"].resolve()), "arm": str(paths["rock_arm"].resolve()), "tile_m": 3.5},
            "snow_z": 999.0,
        },
        "water_meshes": [],
        "trees": bl_trees,
        "props": bl_props,
        "boxes": [],
        "benches": bl_benches,
        "scatter": {"grass_xy": grass_xy, "scree_xy": []},
    }

    collider_pts.append(_sample_box_wall_ring(field_obj.nav_xlim, field_obj.nav_ylim, field_obj.z_at, wall_h=2.5))
    field_obj.collider_points = np.vstack(collider_pts)
    out_xml = scene_dir / "scene_park_curved_meadow.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field_obj.xml_path = out_xml
    return field_obj


# ---------------------------------------------------------------------------
# Scene 3: Construction Trench + Shallow Potholes
# ---------------------------------------------------------------------------

def _eval_construction_elevation(XX: np.ndarray, YY: np.ndarray, fbm: np.ndarray) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    # Subtle road crown + rough outer construction berm.
    in_road = 1.0 - _smoothstep(1.9, 2.5, np.abs(YY - 13.0))
    outer_dirt = (1.0 - in_road) * (0.28 * (fbm - 0.35) + 0.8 * np.maximum(_smoothstep(5.5, 0.5, XX), _smoothstep(29.5, 35.5, XX)))
    Z = 0.02 * in_road + outer_dirt

    # Hazard 1: Shallow cracked muddy pothole at x=15.0, y=13.0 (-0.09 m)
    nx1 = (XX - 15.0) / 0.95
    ny1 = (YY - 13.0) / 0.68
    d1 = np.hypot(nx1 / 1.04, ny1 / 1.00) / _puddle_lobe(np.arctan2(-ny1, nx1))
    m1_dip = np.clip((1.0 - d1) / 0.32, 0.0, 1.0)
    m1_dip = m1_dip * m1_dip * (3.0 - 2.0 * m1_dip)
    Z -= 0.09 * m1_dip

    # Hazard 2: Deep excavated construction trench at x=19.8, y=13.0 (-0.55 m sheer rectangular pit)
    dx2 = np.abs(XX - 19.8) / 0.85
    dy2 = np.abs(YY - 13.0) / 0.72
    box_dist = np.maximum(dx2, dy2)
    trench_mask = 1.0 - _smoothstep(0.86, 0.94, box_dist)
    trench_rim = np.exp(-((box_dist - 1.04) ** 2) / 0.015) * 0.035
    Z = Z - 0.55 * trench_mask + trench_rim

    masks = {
        "in_road": in_road,
        "d1": d1,
        "m1_core": np.clip((1.0 - d1) * 14.0, 0.0, 1.0),
        "m1_halo": np.clip((1.14 - d1) * 9.0, 0.0, 1.0) * (1.0 - np.clip((1.0 - d1) * 14.0, 0.0, 1.0)),
        "trench": trench_mask,
        "trench_rim": np.clip((1.18 - box_dist) * 8.0, 0.0, 1.0) * (1.0 - trench_mask),
    }
    return Z, masks


def build_construction_trench_field(scene_dir: Path, paths: dict[str, Path]) -> TerrainField:
    scene_dir.mkdir(parents=True, exist_ok=True)
    x_min, x_max, y_min, y_max = 0.0, 36.0, 0.0, 26.0
    nrow, ncol = 260, 360
    xs = np.linspace(x_min, x_max, ncol)
    ys = np.linspace(y_min, y_max, nrow)
    XX, YY = np.meshgrid(xs, ys)
    fbm_l = _fbm_2d(nrow, ncol, 505, ((12, 0.6), (28, 0.4)))
    Z, _ = _eval_construction_elevation(XX, YY, fbm_l)
    z_min, z_max = float(Z.min()), float(Z.max())
    elev = max(z_max - z_min, 1e-3)
    hf_path = scene_dir / "construction_hf.bin"
    hf_path.write_bytes(struct.pack("<ii", nrow, ncol) + ((Z - z_min) / elev).astype("<f4").tobytes())

    tex_w, tex_h = 2560, 1792
    TXX, TYY = np.meshgrid(np.linspace(x_min, x_max, tex_w), np.linspace(y_min, y_max, tex_h))
    fbm_t = _fbm_2d(tex_h, tex_w, 505, ((12, 0.6), (28, 0.4)))
    TZ_hr, m_t = _eval_construction_elevation(TXX, TYY, fbm_t)

    road_t = _sample_pbr_layer(paths["hangar_concrete"], TXX, TYY, tile_size_m=4.0, max_px=2048) * np.array([1.22, 1.20, 1.16])
    earth_t = _sample_pbr_layer(paths["rocky_trail"], TXX, TYY, tile_size_m=4.2, max_px=2048) * np.array([1.05, 0.94, 0.78])
    road_nx, road_ny = _sample_normal_layer(paths["hangar_concrete_nor"], TXX, TYY, tile_size_m=4.0, max_px=2048)
    earth_nx, earth_ny = _sample_normal_layer(paths["rocky_trail_nor"], TXX, TYY, tile_size_m=4.2, max_px=2048)
    albedo = earth_t * (1.0 - m_t["in_road"][:, :, None]) + road_t * m_t["in_road"][:, :, None]

    # Subtle poured-concrete slab expansion joints & subtle job-site oil/damp patches.
    joint = ((np.abs((TXX % 3.0) - 1.5) < 0.028) | (np.abs(TYY - 13.0) < 0.022)) & (m_t["in_road"] > 0.65)
    albedo[joint] *= 0.76
    stains = (
        np.exp(-(((TXX - 13.4) / 0.85) ** 2 + ((TYY - 12.2) / 0.45) ** 2))
        + 0.75 * np.exp(-(((TXX - 17.6) / 0.95) ** 2 + ((TYY - 14.0) / 0.50) ** 2))
    ) * (m_t["in_road"] > 0.65)
    albedo = albedo * (1.0 - 0.16 * stains[:, :, None])

    # Shallow wet muddy pothole (15.0, 13.0) with soft rim transition (no dark outline).
    m1_halo = np.clip((1.20 - m_t["d1"]) * 5.0, 0.0, 1.0)[:, :, None]
    m1_core = m_t["m1_core"][:, :, None]
    albedo = albedo * (1.0 - m1_halo * 0.34) * (1.0 - m1_core * 0.42)
    # Deep construction trench (19.8, 13.0) dark raw earth interior + safety yellow/orange border strip.
    pit_dirt = np.clip(earth_t * 0.34, 15.0, 82.0)
    albedo = albedo * (1.0 - m_t["trench"][:, :, None]) + pit_dirt * m_t["trench"][:, :, None]
    stripe_band = m_t["trench_rim"] > 0.35
    hazard_stripe = np.where((((TXX + TYY) * 3.0) % 1.0) < 0.5, 220.0, 42.0)
    albedo[stripe_band, 0] = hazard_stripe[stripe_band]
    albedo[stripe_band, 1] = np.where(hazard_stripe[stripe_band] > 100.0, 155.0, 42.0)
    albedo[stripe_band, 2] = 28.0

    tan_nx = earth_nx * (1.0 - m_t["in_road"]) + road_nx * m_t["in_road"]
    tan_ny = earth_ny * (1.0 - m_t["in_road"]) + road_ny * m_t["in_road"]
    puddle_ao_mask = np.clip(m_t["m1_core"] + 0.55 * m1_halo[:, :, 0], 0.0, 1.0)
    shaded_sn = _shade_terrain_albedo(
        albedo,
        TZ_hr,
        (x_max - x_min) / (tex_w - 1),
        (y_max - y_min) / (tex_h - 1),
        tangent_xy=(tan_nx, tan_ny),
        normal_strength=0.40,
        puddle_ao_mask=puddle_ao_mask,
    )
    tex_path = scene_dir / "construction_albedo.png"
    Image.fromarray(shaded_sn[::-1, :, :], mode="RGB").save(tex_path)
    m_wet = np.clip(m1_halo[:, :, 0] * 0.90 + m_t["m1_core"] + m_t["trench_rim"] * 0.35, 0.0, 1.0)
    is_yellow = (((TXX + TYY) * 3.0) % 1.0) < 0.5
    base_det_b = np.clip(np.where(joint, 0.72, 1.0) * (1.0 - 0.18 * stains), 0.30, 1.0)
    det_g = np.where(stripe_band & is_yellow, 1.0, 0.0)
    det_b = np.where(stripe_band & (~is_yellow), 0.14, base_det_b)
    splat_path, detail_path = _save_blender_masks(
        scene_dir,
        "construction",
        splat_r=m_t["in_road"],
        splat_g=np.zeros_like(TXX),
        splat_b=m_wet,
        det_r=m_t["trench"],
        det_g=det_g,
        det_b=det_b,
    )

    z1_xy = (15.0, 13.0)
    z2_xy = (19.8, 13.0)
    zones = [
        HazardZone("shallow_pothole", "路面浅积水坑", "puddle", z1_xy, (0.95, 0.68), (0.76, 0.52), _contour_xy(*z1_xy, 0.95, 0.68), 0.09, True, False),
        HazardZone("excavated_trench", "真3D施工深沟", "pit", z2_xy, (0.85, 0.72), (0.72, 0.60), _contour_xy(*z2_xy, 0.85, 0.72), 0.55, True, True),
    ]
    xs_ref = np.linspace(9.5, 24.5, 100)
    trail_ref = np.column_stack([xs_ref, np.full_like(xs_ref, 13.0)])

    field_obj = TerrainField(
        scene_id="construction_trench_potholes",
        title_cn="施工路面深沟与坑洼",
        subtitle_cn="浅坑洼+真3D开挖深沟",
        domain_id=253,
        x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
        nrow=nrow, ncol=ncol, xs=xs, ys=ys, XX=XX, YY=YY, Z=Z,
        z_min=z_min, elev=elev,
        start_xy=(10.0, 13.0), goal_xy=(24.0, 13.0),
        nav_xlim=(5.5, 29.0), nav_ylim=(7.0, 19.0),
        zones=zones, trail_ref_xy=trail_ref, albedo_sn_rgb=shaded_sn,
        hfield_path=hf_path, texture_path=tex_path,
        timeout_s=95.0, max_speed_mps=0.78, vlm_refresh_s=4.5,
    )

    water_obj = scene_dir / "construction_puddle_water.obj"
    _write_water_patch_obj(water_obj, field_obj, z1_xy, (0.96, 0.68), z_offset_m=-0.016)
    trench_water_obj = scene_dir / "construction_trench_water.obj"
    _write_water_patch_obj(trench_water_obj, field_obj, z2_xy, (0.62, 0.48), z_offset_m=0.17)

    root, asset, wb = _make_outdoor_root(
        scene_dir, sky_rgb1="0.38 0.63 0.92", sky_rgb2="0.86 0.93 0.99",
        haze_rgba="0.74 0.84 0.94 1", sun_pos="10 -6 22", sun_dir="0.32 0.25 -0.85",
        skybox_png=paths["skybox_factory_yard"],
    )
    ET.SubElement(asset, "hfield", {"name": "terrain_hf", "file": str(hf_path.resolve()), "content_type": "image/vnd.mujoco.hfield", "size": f"{0.5 * (x_max - x_min):.3f} {0.5 * (y_max - y_min):.3f} {elev:.6f} 1.2"})
    ET.SubElement(asset, "texture", {"name": "tex_hf", "type": "2d", "file": str(tex_path.resolve())})
    ET.SubElement(asset, "material", {"name": "mat_hf", "texture": "tex_hf", "shininess": "0.06", "specular": "0.05"})
    ET.SubElement(wb, "geom", {"name": "construction_terrain", "type": "hfield", "hfield": "terrain_hf", "pos": f"{0.5 * (x_min + x_max):.3f} {0.5 * (y_min + y_max):.3f} {z_min:.6f}", "material": "mat_hf", "group": "1", "contype": "1", "conaffinity": "1", "condim": "3", "friction": "1.0 0.02 0.001"})

    ET.SubElement(asset, "mesh", {"name": "mesh_water_puddle", "file": str(water_obj.resolve())})
    ET.SubElement(asset, "mesh", {"name": "mesh_water_trench", "file": str(trench_water_obj.resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_water_puddle", "type": "2d", "file": str(paths["water_construction_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_water_puddle", "texture": "tex_water_puddle", "shininess": "0.95", "specular": "0.80", "reflectance": "0.45"})
    ET.SubElement(wb, "geom", {"name": "water_sheet", "type": "mesh", "mesh": "mesh_water_puddle", "material": "mat_water_puddle", "group": "2", "contype": "0", "conaffinity": "0"})
    ET.SubElement(wb, "geom", {"name": "water_sheet_trench", "type": "mesh", "mesh": "mesh_water_trench", "material": "mat_water_puddle", "group": "2", "contype": "0", "conaffinity": "0"})

    # Timber trench shoring planks along excavated trench rim (visual only, flush at inner upper lip).
    trench_z_lip = field_obj.z_at(19.8, 12.1) - 0.14
    bl_boxes: list[dict[str, Any]] = []
    for si, (px, py, sx, sy) in enumerate((
        (19.8, 12.18, 0.88, 0.045),
        (19.8, 13.82, 0.88, 0.045),
        (18.88, 13.0, 0.045, 0.78),
        (20.72, 13.0, 0.045, 0.78),
    )):
        ET.SubElement(wb, "geom", {
            "name": f"trench_shoring_{si}", "type": "box", "size": f"{sx:.3f} {sy:.3f} 0.16",
            "pos": f"{px:.2f} {py:.2f} {trench_z_lip:.3f}", "rgba": "0.44 0.30 0.18 1",
            "group": "2", "contype": "0", "conaffinity": "0",
        })
        bl_boxes.append({"pos": [px, py, trench_z_lip], "half_size": [sx, sy, 0.16]})

    for nm, mobj, mtex in (
        ("road_barrier", paths["road_barrier_obj"], paths["barrier_tex"]),
        ("barrel", paths["barrel_obj"], paths["barrel_tex"]),
        ("forklift", paths["forklift_obj"], paths["forklift_tex"]),
        ("waste_container", paths["waste_container_obj"], paths["waste_container_tex"]),
        ("electrical_cabinet", paths["electrical_cabinet_obj"], paths["electrical_cabinet_tex"]),
        ("shipping_container", paths["shipping_container_obj"], paths["shipping_container_tex"]),
        ("delivery_truck", paths["delivery_truck_obj"], paths["delivery_truck_tex"]),
        ("pallet_cargo", paths["pallet_cargo_obj"], paths["pallet_cargo_tex"]),
        ("guardhouse", paths["guardhouse_obj"], paths["guardhouse_tex"]),
        ("street_light", paths["street_light_obj"], paths["street_light_tex"]),
    ):
        ET.SubElement(asset, "mesh", {"name": f"mesh_{nm}", "file": str(mobj.resolve())})
        ET.SubElement(asset, "texture", {"name": f"tex_{nm}", "type": "2d", "file": str(mtex.resolve())})
        ET.SubElement(asset, "material", {"name": f"mat_{nm}", "texture": f"tex_{nm}", "shininess": "0.14", "specular": "0.14"})

    collider_pts: list[np.ndarray] = []
    props = [
        ("road_barrier", (14.5, 16.2), 0.0, True), ("road_barrier", (18.8, 16.2), 0.04, True),
        ("road_barrier", (15.2, 9.8), -0.03, True), ("road_barrier", (20.2, 9.8), 0.0, True),
        ("barrel", (17.2, 15.85), 0.0, False), ("barrel", (22.6, 15.85), 0.6, False),
        ("barrel", (18.6, 11.35), 0.3, False), ("forklift", (23.2, 16.8), -1.1, True),
        ("waste_container", (21.8, 9.2), 0.35, True), ("electrical_cabinet", (16.8, 16.9), -1.57, True),
        ("shipping_container", (28.5, 19.2), 0.05, False),
        ("delivery_truck", (27.5, 7.6), 2.95, False),
        ("guardhouse", (6.5, 19.6), -0.40, False),
        ("pallet_cargo", (15.2, 17.6), 0.20, False),
        ("pallet_cargo", (22.4, 8.1), -0.35, False),
        ("street_light", (12.5, 17.5), -1.57, False),
        ("street_light", (21.5, 17.5), -1.57, False),
    ]
    bl_props: list[dict[str, Any]] = []
    for pi, (pmesh, (px, py), yaw, coll) in enumerate(props):
        pz = field_obj.z_at(px, py) - 0.03
        ET.SubElement(wb, "geom", {
            "name": f"prop_{pi}", "type": "mesh", "mesh": f"mesh_{pmesh}", "material": f"mat_{pmesh}",
            "pos": f"{px:.2f} {py:.2f} {pz:.2f}", "euler": f"0 0 {yaw:.2f}",
            "group": "1" if coll else "2", "contype": "1" if coll else "0", "conaffinity": "1" if coll else "0",
        })
        bl_props.append({
            "key": pmesh,
            "obj": str(paths[f"{pmesh}_obj"].resolve()),
            "tex": "" if pmesh == "road_barrier" else str(paths[f"{pmesh}_tex"].resolve()),
            "pos": [px, py, pz],
            "euler": [0.0, 0.0, yaw],
        })
        if coll:
            collider_pts.append(_sample_cylinder_pcd(px, py, pz, 0.55, 1.25, step=0.14))

    field_obj.blender_spec = {
        **_common_blender_pbr_paths(paths),
        "scene_id": "construction_trench_potholes",
        "hf_bin_path": str(hf_path.resolve()),
        "x_min": x_min, "x_max": x_max, "y_min": y_min, "y_max": y_max,
        "z_min": z_min, "elev": elev,
        "splat_rgb_path": str(splat_path.resolve()),
        "detail_rgb_path": str(detail_path.resolve()),
        "hdri_exr_path": str(paths["factory_exr"].resolve()),
        "hdri_rot_deg": 155.0,
        "hdri_strength": 1.15,
        "exposure": -0.20,
        "sun_dir": [0.32, 0.25, -0.85],
        "normal_strength": 0.72,
        "layers": {
            "base": {"diff": str(paths["rocky_trail_diff"].resolve()), "nor": str(paths["rocky_trail_nor"].resolve()), "rough": str(paths["rocky_trail_rough"].resolve()), "tile_m": 4.2, "tint": [1.04, 0.93, 0.78]},
            "path": {"diff": str(paths["hangar_concrete_diff"].resolve()), "nor": str(paths["hangar_concrete_nor"].resolve()), "rough": str(paths["hangar_concrete_rough"].resolve()), "tile_m": 4.0, "tint": [1.16, 1.14, 1.10]},
            "rock": {"diff": str(paths["rock_diff"].resolve()), "nor": str(paths["rock_nor"].resolve()), "arm": str(paths["rock_arm"].resolve()), "tile_m": 4.0},
            "snow_z": 999.0,
        },
        "water_meshes": [str(water_obj.resolve()), str(trench_water_obj.resolve())],
        "water_cfg": {"base_color": [0.08, 0.12, 0.17], "roughness": 0.015, "transmission": 0.06, "ior": 1.55, "specular": 0.90},
        "trees": [],
        "props": bl_props,
        "boxes": bl_boxes,
        "benches": [],
        "scatter": {"grass_xy": [], "scree_xy": []},
    }

    collider_pts.append(_sample_box_wall_ring(field_obj.nav_xlim, field_obj.nav_ylim, field_obj.z_at, wall_h=2.5))
    field_obj.collider_points = np.vstack(collider_pts)
    out_xml = scene_dir / "scene_construction_trench_potholes.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field_obj.xml_path = out_xml
    return field_obj


# ---------------------------------------------------------------------------
# XML Root, Same-Source PCD & Model Visual Polish
# ---------------------------------------------------------------------------

def _make_outdoor_root(
    scene_dir: Path,
    *,
    sky_rgb1: str,
    sky_rgb2: str,
    haze_rgba: str,
    sun_pos: str,
    sun_dir: str,
    skybox_png: Path | None = None,
    fogstart: str = "0.65",
    fogend: str = "2.20",
) -> tuple[ET.Element, ET.Element, ET.Element]:
    root = ET.Element("mujoco", {"model": "lingtu_wilderness_scene"})
    ET.SubElement(root, "compiler", {"angle": "radian", "autolimits": "true"})
    ET.SubElement(root, "size", {"memory": "160M"})
    ET.SubElement(root, "option", {"gravity": "0 0 -9.81", "timestep": "0.005", "integrator": "Euler", "solver": "Newton", "iterations": "100"})
    ET.SubElement(root, "statistic", {"center": "24 18 2", "extent": "55"})
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", {"offwidth": "1280", "offheight": "720", "fovy": "52"})
    ET.SubElement(vis, "headlight", {"diffuse": "0.46 0.48 0.50", "ambient": "0.42 0.44 0.46", "specular": "0.06 0.06 0.06"})
    ET.SubElement(vis, "quality", {"shadowsize": "4096", "offsamples": "4"})
    ET.SubElement(vis, "map", {"znear": "0.0005", "zfar": "10", "shadowclip": "1.5", "fogstart": fogstart, "fogend": fogend})
    ET.SubElement(vis, "rgba", {"haze": haze_rgba})

    asset = ET.SubElement(root, "asset")
    if skybox_png is not None:
        ET.SubElement(
            asset,
            "texture",
            {
                "name": "tex_sky",
                "type": "skybox",
                "file": str(skybox_png.resolve()),
                "gridsize": "3 4",
                "gridlayout": ".U..LFRB.D..",
            },
        )
    else:
        ET.SubElement(asset, "texture", {"name": "tex_sky", "type": "skybox", "builtin": "gradient", "rgb1": sky_rgb1, "rgb2": sky_rgb2, "width": "512", "height": "512"})
    worldbody = ET.SubElement(root, "worldbody")

    robot = ET.SubElement(worldbody, "body", {"name": "robot_placeholder", "pos": "12 20 0.55"})
    ET.SubElement(robot, "freejoint", {"name": "robot_root"})
    ET.SubElement(robot, "geom", {"name": "chassis", "type": "box", "size": "0.42 0.28 0.10", "mass": "22", "conaffinity": "1"})

    ET.SubElement(worldbody, "light", {"name": "mountain_sun", "pos": sun_pos, "dir": sun_dir, "diffuse": "1.02 0.96 0.86", "specular": "0.28 0.26 0.22", "castshadow": "true"})
    ET.SubElement(worldbody, "light", {"name": "sky_fill", "pos": "24 20 26", "dir": "0 0 -1", "diffuse": "0.46 0.50 0.56", "specular": "0.04 0.04 0.04", "castshadow": "false"})
    return root, asset, worldbody


def _sample_cylinder_pcd(cx: float, cy: float, z0: float, r: float, h: float, step: float = 0.14) -> np.ndarray:
    pts: list[list[float]] = []
    n_ang = max(12, int(2.0 * math.pi * r / step))
    for z in np.arange(z0, z0 + h + 1e-6, step):
        for k in range(n_ang):
            a = k * (2.0 * math.pi / n_ang)
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a), float(z)])
    return np.asarray(pts, dtype=np.float32)


def _sample_box_wall_ring(
    xlim: tuple[float, float],
    ylim: tuple[float, float],
    z_at: Any,
    wall_h: float = 2.5,
    step: float = 0.18,
) -> np.ndarray:
    pts: list[list[float]] = []
    for wx in np.arange(xlim[0], xlim[1] + 1e-6, step):
        for wy in (ylim[0], ylim[1]):
            zb = float(z_at(float(wx), float(wy)))
            for wz in np.arange(zb, zb + wall_h, step):
                pts.append([float(wx), float(wy), float(wz)])
    for wy in np.arange(ylim[0], ylim[1] + 1e-6, step):
        for wx in (xlim[0], xlim[1]):
            zb = float(z_at(float(wx), float(wy)))
            for wz in np.arange(zb, zb + wall_h, step):
                pts.append([float(wx), float(wy), float(wz)])
    return np.asarray(pts, dtype=np.float32)


def _prepare_native_map_from_field(field: TerrainField, case_dir: Path) -> tuple[Path, Path, np.ndarray]:
    map_id = f"{field.scene_id}_map"
    map_root = case_dir / "map_root"
    map_dir = map_root / map_id
    map_pcd = map_dir / "map.pcd"

    xs = np.arange(field.nav_xlim[0], field.nav_xlim[1] + 1e-6, 0.12)
    ys = np.arange(field.nav_ylim[0], field.nav_ylim[1] + 1e-6, 0.12)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    gz = np.array([field.z_at(float(x), float(y)) for x, y in zip(gx.ravel(), gy.ravel())], dtype=np.float32)
    ground_pts = np.column_stack([gx.ravel().astype(np.float32), gy.ravel().astype(np.float32), gz])
    all_pts = np.vstack([ground_pts, field.collider_points]) if len(field.collider_points) > 0 else ground_pts
    _write_binary_pcd(map_pcd, all_pts)

    cmd = [
        str(MAPCTL_EXE),
        "build",
        map_id,
        "--map-root", str(map_root),
        "--resolution", "0.15",
        "--support-dilation-cells", "0",
        "--free-layers-above", "3",
        "--free-dilation-cells", "1",
        "--frame", "map",
        "--source-profile", f"wilderness_{field.scene_id}",
        "--data-source", "mujoco",
        "--slam-source", "none",
        "--localization-source", "mujoco_ground_truth_pose",
        "--mapping-source", "wilderness_surface_showcase",
    ]
    res = subprocess.run(cmd, cwd=WT_ROOT, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"lingtu-mapctl build failed for {map_id}: {res.stdout}\n{res.stderr}")
    return map_root, map_pcd, all_pts


def _configure_loaded_model(engine: MuJoCoEngine, *, camera_pitch_deg: float = 12.0) -> None:
    """Zero flat inherited robot lights, hide white trunk collision boxes, style STLs, pitch front_camera."""
    model = engine.model
    data = engine.data

    # Disable thunderv4.xml's first 2 flat top-down lights so scene sunlight & sky fill dominate cleanly.
    for lid in range(min(2, int(model.nlight))):
        model.light_diffuse[lid, :] = 0.0
        model.light_specular[lid, :] = 0.0
        model.light_ambient[lid, :] = 0.0

    # Hide opaque white collision box geoms on base_link while styling real visual STL materials.
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    if base_id >= 0:
        for gid in range(int(model.ngeom)):
            if int(model.geom_bodyid[gid]) == base_id and int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_BOX):
                model.geom_rgba[gid, 3] = 0.0

    mat_palette = {
        "body_shell_black": (0.24, 0.27, 0.31, 1.0, 0.35, 0.45),
        "joint_graphite": (0.14, 0.16, 0.19, 1.0, 0.25, 0.30),
        "limb_graphite": (0.19, 0.22, 0.26, 1.0, 0.30, 0.35),
        "sensor_black": (0.08, 0.09, 0.11, 1.0, 0.40, 0.50),
        "wheel_black": (0.05, 0.05, 0.06, 1.0, 0.10, 0.15),
    }
    for mname, (r, g, b, a, spec, shin) in mat_palette.items():
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, mname)
        if mid >= 0:
            model.mat_rgba[mid] = np.array([r, g, b, a], dtype=np.float32)
            model.mat_specular[mid] = float(spec)
            model.mat_shininess[mid] = float(shin)

    # Pitch front_camera down by camera_pitch_deg around its local +X axis.
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "front_camera")
    if cid >= 0 and camera_pitch_deg != 0.0:
        th = -math.radians(camera_pitch_deg)
        qx = np.array([math.cos(0.5 * th), math.sin(0.5 * th), 0.0, 0.0], dtype=np.float64)
        qout = np.zeros(4, dtype=np.float64)
        mujoco.mju_mulQuat(qout, model.cam_quat[cid].copy(), qx)
        model.cam_quat[cid] = qout

    mujoco.mj_forward(model, data)


def _create_policy_engine(field: TerrainField, *, pitch_deg: float = 12.0) -> MuJoCoEngine:
    assert field.xml_path is not None
    z0 = field.z_at(*field.start_xy)
    cfg = RobotConfig.default_thunder_v4()
    cfg.init_position = [field.start_xy[0], field.start_xy[1], z0 + 0.56]
    cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
    eng = MuJoCoEngine(
        robot_config=cfg,
        world_config=WorldConfig(scene_xml=str(field.xml_path)),
        lidar_config=LidarConfig(),
        camera_configs=[CameraConfig(name="front_camera", width=640, height=480, fovy=60.0, render_depth=True)],
        drive_mode="policy",
        headless=True,
    )
    eng.load(str(field.xml_path))
    _configure_loaded_model(eng, camera_pitch_deg=pitch_deg)
    return eng


# ---------------------------------------------------------------------------
# HUD & 720p HD Video / GIF / Keyframe Renderer (Stage 2)
# ---------------------------------------------------------------------------

def _load_font(size: int, *, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        ["C:/Windows/Fonts/msyhbd.ttc", "C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"]
        if bold
        else ["C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf"]
    )
    for fpath in candidates:
        if Path(fpath).is_file():
            try:
                return ImageFont.truetype(fpath, size)
            except OSError:
                continue
    return ImageFont.load_default()


def _add_path_ribbon(
    scene: Any,
    pts_xy: list[list[float]] | np.ndarray,
    field: TerrainField,
    rgba: tuple[float, float, float, float],
    *,
    radius: float = 0.022,
    z_lift: float = 0.065,
    max_segs: int = 80,
) -> None:
    if len(pts_xy) < 2:
        return
    arr = np.asarray(pts_xy, dtype=np.float64)[:, :2]
    if len(arr) > max_segs + 1:
        idx = np.linspace(0, len(arr) - 1, max_segs + 1).astype(np.int64)
        arr = arr[idx]
    rgba_f = np.asarray(rgba, dtype=np.float32)
    z_pts = [field.z_at(float(x), float(y)) + z_lift for x, y in arr]
    for i in range(len(arr) - 1):
        if int(scene.ngeom) >= int(scene.maxgeom):
            break
        p0 = np.array([arr[i, 0], arr[i, 1], z_pts[i]], dtype=np.float64)
        p1 = np.array([arr[i + 1, 0], arr[i + 1, 1], z_pts[i + 1]], dtype=np.float64)
        if float(np.linalg.norm(p1 - p0)) < 1e-3:
            continue
        geom = scene.geoms[int(scene.ngeom)]
        scene.ngeom += 1
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.asarray([radius, 0.0, 0.0], dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            np.eye(3, dtype=np.float64).reshape(-1),
            rgba_f,
        )
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, float(radius), p0, p1)
        geom.rgba[:] = rgba_f


def _build_minimap_base(
    field: TerrainField,
    baseline_xy: np.ndarray | None,
    width: int = 310,
    height: int = 195,
) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    """Pre-render crisp terrain + hazard contours + baseline dashed line minimap."""
    cx0 = field.start_xy[0] - 1.5
    cx1 = field.goal_xy[0] + 1.5
    ys_all = [field.start_xy[1], field.goal_xy[1]] + [z.center_xy[1] for z in field.zones]
    cy_mid = 0.5 * (min(ys_all) + max(ys_all))
    span_x = cx1 - cx0
    span_y = max(span_x * (height / width), (max(ys_all) - min(ys_all)) + 6.5)
    cy0, cy1 = cy_mid - 0.5 * span_y, cy_mid + 0.5 * span_y

    # Crop terrain albedo (note albedo_sn_rgb row 0 is y_min South).
    ah, aw, _ = field.albedo_sn_rgb.shape
    ix0 = int(np.clip((cx0 - field.x_min) / (field.x_max - field.x_min) * (aw - 1), 0, aw - 1))
    ix1 = int(np.clip((cx1 - field.x_min) / (field.x_max - field.x_min) * (aw - 1), ix0 + 2, aw))
    iy0 = int(np.clip((cy0 - field.y_min) / (field.y_max - field.y_min) * (ah - 1), 0, ah - 1))
    iy1 = int(np.clip((cy1 - field.y_min) / (field.y_max - field.y_min) * (ah - 1), iy0 + 2, ah))
    crop = field.albedo_sn_rgb[iy0:iy1, ix0:ix1][::-1, :, :]  # flip so +Y is up
    base_rgb = np.asarray(Image.fromarray(crop).resize((width, height), Image.Resampling.BILINEAR), dtype=np.uint8)
    bgr = cv2.cvtColor(base_rgb, cv2.COLOR_RGB2BGR)

    def _w2px(xy: np.ndarray) -> np.ndarray:
        px = np.rint((xy[:, 0] - cx0) / (cx1 - cx0) * (width - 1)).astype(np.int32)
        py = np.rint((cy1 - xy[:, 1]) / (cy1 - cy0) * (height - 1)).astype(np.int32)
        return np.column_stack([px, py])

    if len(field.trail_ref_xy) >= 2:
        cv2.polylines(bgr, [_w2px(field.trail_ref_xy)], False, (220, 220, 220), 1, cv2.LINE_AA)
    for z in field.zones:
        pts = _w2px(z.poly_xy)
        col = (40, 80, 240) if z.kind in ("pit", "puddle") else (30, 175, 245)
        cv2.polylines(bgr, [pts], True, col, 2, cv2.LINE_AA)
    if baseline_xy is not None and len(baseline_xy) >= 2:
        pts_b = _w2px(baseline_xy)
        for i in range(0, len(pts_b) - 1, 2):
            cv2.line(bgr, tuple(pts_b[i]), tuple(pts_b[i + 1]), (85, 110, 255), 1, cv2.LINE_AA)
    # Start & Goal markers.
    spx = tuple(_w2px(np.asarray([field.start_xy]))[0])
    gpx = tuple(_w2px(np.asarray([field.goal_xy]))[0])
    cv2.circle(bgr, spx, 4, (50, 220, 80), -1, cv2.LINE_AA)
    cv2.circle(bgr, gpx, 5, (40, 40, 245), -1, cv2.LINE_AA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (cx0, cx1, cy0, cy1)


def _ensure_blender_scene(
    blender_client: BlenderPhotorealClient,
    blender_state: dict[str, Any],
    field: TerrainField,
) -> None:
    if blender_state.get("scene_id") != field.scene_id:
        meta = blender_client.init_scene(field.blender_spec)
        blender_state["scene_id"] = field.scene_id
        print(f"[blender] initialized {field.scene_id} in {meta.get('init_s', 0.0):.2f}s", flush=True)


def _build_ribbons_3d(
    field: TerrainField,
    baseline_traj: np.ndarray | None,
    global_path: list[list[float]] | np.ndarray,
    trav: np.ndarray,
) -> dict[str, list[list[float]]]:
    def _lift(pts: Any, z_lift: float, max_pts: int) -> list[list[float]]:
        if pts is None or len(pts) < 2:
            return []
        arr = np.asarray(pts, dtype=np.float64)[:, :2]
        if len(arr) > max_pts:
            idx = np.linspace(0, len(arr) - 1, max_pts).astype(np.int64)
            arr = arr[idx]
        return [[float(p[0]), float(p[1]), float(field.z_at(float(p[0]), float(p[1])) + z_lift)] for p in arr]

    return {
        "baseline": _lift(baseline_traj, 0.045, 65),
        "global": _lift(global_path, 0.055, 60),
        "traveled": _lift(trav, 0.068, 90),
    }


def _render_motion_video_and_keyframes(
    field: TerrainField,
    records: list[dict[str, Any]],
    san_events: list[dict[str, Any]],
    baseline_traj: np.ndarray | None,
    out_mp4: Path,
    *,
    out_gif: Path | None = None,
    out_storyboard: Path | None = None,
    fps: int = 30,
    renderer_mode: str = "mujoco",
    blender_client: BlenderPhotorealClient | None = None,
    blender_state: dict[str, Any] | None = None,
    cycles_samples: int = 16,
) -> dict[str, Any]:
    """Replay recorded `qpos` at 720p via Blender Cycles or MuJoCo, pipe to H.264 MP4 + optional GIF."""
    if not records:
        raise RuntimeError(f"No recorded frames for {field.scene_id}")

    engine = _create_policy_engine(field, pitch_deg=12.0)
    model, data = engine.model, engine.data
    use_blender = renderer_mode == "blender"
    renderer: mujoco.Renderer | None = None
    opt: mujoco.MjvOption | None = None
    cam: mujoco.MjvCamera | None = None
    if use_blender:
        assert blender_client is not None and blender_state is not None
        _ensure_blender_scene(blender_client, blender_state, field)
    else:
        renderer = mujoco.Renderer(model, height=720, width=1280)
        opt = mujoco.MjvOption()
        opt.geomgroup[3] = 0  # hide leg collision capsules
        opt.geomgroup[5] = 1  # show ThunderV4 visual STL body, legs, wheels & sensors
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    font_small = _load_font(14, bold=False)

    minimap_base, mm_bounds = _build_minimap_base(field, baseline_traj, width=308, height=188)
    mm_x0, mm_x1, mm_y0, mm_y1 = mm_bounds

    times = np.array([r["t"] for r in records], dtype=np.float64)
    start_ridx = 0
    for idx_r, r_rec in enumerate(records):
        if float(r_rec["speed"]) >= 0.08 and (not san_events or int(r_rec.get("san_idx", -1)) >= 0):
            start_ridx = idx_r
            break
    else:
        for idx_r, r_rec in enumerate(records):
            if float(r_rec["speed"]) >= 0.08:
                start_ridx = idx_r
                break
    t_start = float(times[start_ridx])
    total_dur = max(float(times[-1]) - t_start, 1.0)
    n_vid_frames = max(int(round(total_dur * fps)), 30)
    vid_times = np.linspace(t_start, float(times[-1]), n_vid_frames)
    rec_idxs = np.searchsorted(times, vid_times, side="right") - 1
    rec_idxs = np.clip(rec_idxs, start_ridx, len(records) - 1)

    san_cursor = -1
    cached_san_pip: np.ndarray | None = None

    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    ff_cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(fps),
        "-i", "-",
        "-c:v", "libx264", "-preset", "medium", "-crf", "19",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(out_mp4),
    ]
    proc = subprocess.Popen(ff_cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    key_fractions = [0.08, 0.28, 0.48, 0.68, 0.84, 0.98]
    key_indices = [int(round(f * (n_vid_frames - 1))) for f in key_fractions]
    key_captures: list[tuple[str, np.ndarray]] = []

    smooth_lookat: np.ndarray | None = None
    smooth_az: float | None = None
    smooth_el: float | None = None
    max_az_step = 25.0 / max(fps, 1)
    full_traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)

    try:
        for fi, ridx in enumerate(rec_idxs):
            rec = records[int(ridx)]
            data.qpos[:] = rec["qpos"]
            mujoco.mj_forward(model, data)

            pos = rec["pos"]
            yaw = float(rec["yaw"])
            t_cur = float(rec["t"])

            # Steady chase camera decoupled from robot instant yaw along forward trail direction.
            t_end = max(0.0, min(1.0, (t_cur - (float(times[-1]) - 2.0)) / 2.0))
            ease_end = t_end * t_end * (3.0 - 2.0 * t_end)

            target_look = np.array([pos[0] + 0.50, pos[1], pos[2] + 0.08], dtype=np.float64)
            smooth_lookat = target_look if smooth_lookat is None else (0.90 * smooth_lookat + 0.10 * target_look)

            if len(field.trail_ref_xy) >= 2 and float(pos[0]) < float(field.trail_ref_xy[-1, 0]) - 0.30:
                x_ahead = min(float(field.trail_ref_xy[-1, 0]), float(pos[0]) + 1.5)
                y_here = float(np.interp(pos[0], field.trail_ref_xy[:, 0], field.trail_ref_xy[:, 1]))
                y_ahead = float(np.interp(x_ahead, field.trail_ref_xy[:, 0], field.trail_ref_xy[:, 1]))
                trail_yaw = math.atan2(y_ahead - y_here, max(0.30, x_ahead - float(pos[0])))
            else:
                trail_yaw = math.atan2(field.goal_xy[1] - field.start_xy[1], field.goal_xy[0] - field.start_xy[0])
            dyaw = math.atan2(math.sin(yaw - trail_yaw), math.cos(yaw - trail_yaw))
            cam_yaw = 0.85 * trail_yaw + 0.15 * (trail_yaw + dyaw)

            chase_az = math.degrees(cam_yaw) + 16.0
            target_az = chase_az - 20.0 * ease_end
            if smooth_az is None:
                smooth_az = target_az
            else:
                delta_az = ((target_az - smooth_az + 180.0) % 360.0) - 180.0
                smooth_az = smooth_az + max(-max_az_step, min(max_az_step, 0.08 * delta_az))

            dist_val = float(3.65 + 0.85 * ease_end)
            base_el = float(-20.0 - 2.0 * ease_end)
            az_rad = math.radians(smooth_az)
            el_probe = math.radians(base_el)
            for _ in range(2):
                ex = float(smooth_lookat[0]) - dist_val * math.cos(el_probe) * math.cos(az_rad)
                ey = float(smooth_lookat[1]) - dist_val * math.cos(el_probe) * math.sin(az_rad)
                req_sin = max(0.0, min(0.84, (field.z_at(ex, ey) + 1.10 - float(smooth_lookat[2])) / max(dist_val, 0.5)))
                el_probe = min(el_probe, -math.asin(req_sin))
            target_el = math.degrees(el_probe)
            smooth_el = target_el if smooth_el is None else min(target_el, 0.88 * smooth_el + 0.12 * target_el)

            trav = full_traj[: int(ridx) + 1]
            if use_blender:
                assert blender_client is not None
                bxf = extract_robot_body_transforms(model, data)
                ribbons = _build_ribbons_3d(field, baseline_traj, rec.get("global_path", []), trav)
                frame_rgb = blender_client.render_chase(
                    bxf,
                    lookat=(float(smooth_lookat[0]), float(smooth_lookat[1]), float(smooth_lookat[2])),
                    distance=dist_val,
                    azimuth_deg=float(smooth_az),
                    elevation_deg=float(smooth_el),
                    width=1280,
                    height=720,
                    fovy_deg=52.0,
                    samples=cycles_samples,
                    ribbons=ribbons,
                )
                if fi == 0 or (fi + 1) % 100 == 0 or (fi + 1) == n_vid_frames:
                    print(f"[blender_video] {field.scene_id} frame {fi + 1}/{n_vid_frames}", flush=True)
            else:
                assert renderer is not None and opt is not None and cam is not None
                cam.lookat[:] = smooth_lookat
                cam.azimuth = float(smooth_az)
                cam.distance = dist_val
                cam.elevation = float(smooth_el)

                renderer.update_scene(data, camera=cam, scene_option=opt)
                # Overlay crisp 3D trajectory ribbons directly in world scene.
                if baseline_traj is not None and len(baseline_traj) >= 2:
                    _add_path_ribbon(renderer.scene, baseline_traj, field, (0.96, 0.36, 0.24, 0.45), radius=0.015, z_lift=0.045, max_segs=65)
                if len(rec.get("global_path", [])) >= 2:
                    _add_path_ribbon(renderer.scene, rec["global_path"], field, (0.10, 0.78, 0.96, 0.72), radius=0.016, z_lift=0.055, max_segs=60)
                if len(trav) >= 2:
                    _add_path_ribbon(renderer.scene, trav, field, (0.12, 0.88, 0.42, 0.95), radius=0.024, z_lift=0.068, max_segs=90)

                frame_rgb = renderer.render().copy()

            # Update cached SAN onboard PiP image when simulation passes event timestamp.
            sidx = int(rec.get("san_idx", -1))
            if 0 <= sidx < len(san_events) and sidx != san_cursor:
                san_cursor = sidx
                ev = san_events[sidx]
                rgb_on = ev["rgb"].astype(np.float32)
                risk_u8 = ev["san_risk"]
                heat_bgr = cv2.applyColorMap(risk_u8, cv2.COLORMAP_JET)
                heat_rgb = cv2.cvtColor(heat_bgr, cv2.COLOR_BGR2RGB).astype(np.float32)
                alpha_m = (0.15 + 0.55 * (risk_u8.astype(np.float32) / 255.0))[:, :, None]
                blended = np.clip(rgb_on * (1.0 - alpha_m) + heat_rgb * alpha_m, 0, 255).astype(np.uint8)
                cached_san_pip = np.asarray(
                    Image.fromarray(blended).resize((308, 224), Image.Resampling.BILINEAR), dtype=np.uint8
                )

            # Composite minimalist PiP panels & short HUD labels via PIL.
            pil_img = Image.fromarray(frame_rgb, mode="RGB")
            if cached_san_pip is not None:
                pil_img.paste(Image.fromarray(cached_san_pip), (1280 - 308 - 18, 18))

            # Minimap with live trajectory & robot pose.
            mm = minimap_base.copy()
            mm_bgr = cv2.cvtColor(mm, cv2.COLOR_RGB2BGR)
            if len(trav) >= 2:
                pts_m = np.column_stack([
                    np.rint((trav[:, 0] - mm_x0) / (mm_x1 - mm_x0) * (308 - 1)).astype(np.int32),
                    np.rint((mm_y1 - trav[:, 1]) / (mm_y1 - mm_y0) * (188 - 1)).astype(np.int32),
                ])
                cv2.polylines(mm_bgr, [pts_m], False, (90, 240, 120), 2, cv2.LINE_AA)
            rx = int(np.rint((pos[0] - mm_x0) / (mm_x1 - mm_x0) * (308 - 1)))
            ry = int(np.rint((mm_y1 - pos[1]) / (mm_y1 - mm_y0) * (188 - 1)))
            hx = int(round(rx + 10.0 * math.cos(yaw)))
            hy = int(round(ry - 10.0 * math.sin(yaw)))
            cv2.circle(mm_bgr, (rx, ry), 4, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.line(mm_bgr, (rx, ry), (hx, hy), (0, 220, 255), 2, cv2.LINE_AA)
            pil_img.paste(Image.fromarray(cv2.cvtColor(mm_bgr, cv2.COLOR_BGR2RGB)), (1280 - 308 - 18, 720 - 188 - 18))

            draw = ImageDraw.Draw(pil_img, "RGBA")
            # Keep top-right SAN risk header and clean minimap border only.
            if cached_san_pip is not None:
                draw.rectangle((1280 - 308 - 20, 16, 1280 - 16, 18 + 224 + 2), outline=(226, 232, 240, 210), width=2)
                draw.rectangle((1280 - 308 - 18, 18, 1280 - 18, 44), fill=(15, 23, 42, 185))
                draw.text((1280 - 308 - 10, 21), "前视语义风险", font=font_small, fill=(248, 250, 252, 255))

            draw.rectangle((1280 - 308 - 20, 720 - 188 - 20, 1280 - 16, 720 - 16), outline=(226, 232, 240, 210), width=2)

            out_arr = np.asarray(pil_img, dtype=np.uint8)
            proc.stdin.write(out_arr.tobytes())

            if fi in key_indices:
                z_rel = float(pos[2]) - field.z_at(field.start_xy[0], field.start_xy[1])
                t_rel = max(0.0, t_cur - t_start)
                key_captures.append((f"t = {t_rel:.1f} s | z = {z_rel:+.2f} m", out_arr.copy()))

        proc.stdin.close()
        rc = proc.wait(timeout=30)
        if rc != 0:
            raise RuntimeError(f"ffmpeg failed with exit code {rc}")
    finally:
        if renderer is not None:
            renderer.close()
        engine.close()

    if out_gif is not None:
        gif_cmd = [
            "ffmpeg", "-y", "-loglevel", "error", "-i", str(out_mp4),
            "-vf", "setpts=0.40*PTS,fps=5,scale=512:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=112:stats_mode=diff[p];[s1][p]paletteuse=dither=bayer:bayer_scale=2",
            str(out_gif),
        ]
        subprocess.run(gif_cmd, check=True)

    if out_storyboard is not None and key_captures:
        fig, axes = plt.subplots(2, 3, figsize=(18.0, 10.2), dpi=160, constrained_layout=True)
        for ax, (cap_title, kimg) in zip(axes.ravel(), key_captures):
            ax.imshow(kimg)
            ax.set_title(cap_title, fontsize=11.0, fontweight="bold")
            ax.axis("off")
        fig.suptitle(f"{field.title_cn} | ThunderV4 运动关键帧回放", fontsize=14.0, fontweight="bold")
        out_storyboard.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_storyboard)
        plt.close(fig)

    return {
        "video": str(out_mp4),
        "gif": str(out_gif) if out_gif else None,
        "storyboard": str(out_storyboard) if out_storyboard else None,
        "video_frames": n_vid_frames,
        "video_duration_s": round(total_dur, 2),
    }


# ---------------------------------------------------------------------------
# Stage 1: Smoke Audit & Live Closed-Loop (`drive_mode="policy"`)
# ---------------------------------------------------------------------------

def _process_ground_rgbd(
    pipe: SurfaceTerrainPipeline,
    rgb: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
    c2w: np.ndarray,
    field: TerrainField,
    *,
    stride: int = 6,
    min_depth: float = 0.45,
    max_depth: float = 5.2,
    weight: int = 220,
) -> tuple[SurfaceSanResult, list[TerrainSample]]:
    """Run SAN + depth-edge masked, ground-filtered unprojection strictly onto navigable terrain."""
    d_clean = np.where(np.isfinite(depth) & (depth > 0.05), depth, 0.0).astype(np.float32)
    dx = np.abs(np.diff(d_clean, axis=1, prepend=d_clean[:, :1]))
    dy = np.abs(np.diff(d_clean, axis=0, prepend=d_clean[:1, :]))
    edge_mask = ((dx > 0.14) | (dy > 0.14) | (d_clean <= 0.0)).astype(np.uint8)
    dilated = cv2.dilate(edge_mask, np.ones((9, 9), np.uint8)) > 0
    filtered_depth = np.where(dilated, 0.0, d_clean).astype(np.float32)

    z_floor = float(field.Z.min()) - 0.5
    z_ceil = float(field.Z.max()) + 0.5
    san_res, raw_samples = pipe.process_rgbd_frame(
        rgb,
        filtered_depth,
        K,
        c2w,
        stride=stride,
        min_depth=min_depth,
        max_depth=max_depth,
        z_min=z_floor,
        z_max=z_ceil,
        weight=weight,
        publish=False,
    )
    x0, x1 = field.nav_xlim
    y0, y1 = field.nav_ylim
    ground_samples = [
        s
        for s in raw_samples
        if (x0 <= s.x <= x1)
        and (y0 <= s.y <= y1)
        and abs(float(s.z) - field.z_at(float(s.x), float(s.y))) <= 0.18
    ]
    return san_res, ground_samples


def _run_smoke(
    fields: list[TerrainField],
    out_dir: Path,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    *,
    renderer_mode: str = "mujoco",
    blender_client: BlenderPhotorealClient | None = None,
    blender_state: dict[str, Any] | None = None,
    cycles_samples: int = 16,
) -> int:
    smoke_dir = out_dir / "smoke"
    smoke_dir.mkdir(parents=True, exist_ok=True)
    use_blender = renderer_mode == "blender"
    vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
    san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
    print(f"[wilderness_smoke] renderer={renderer_mode} SAN health: {san.health()}", flush=True)

    records: list[dict[str, Any]] = []
    for fld in fields:
        if use_blender:
            assert blender_client is not None and blender_state is not None
            _ensure_blender_scene(blender_client, blender_state, fld)
        eng = _create_policy_engine(fld, pitch_deg=12.0)
        try:
            st = eng.reset()
            for _ in range(45):
                st = eng.step(VelocityCommand(0.0, 0.0, 0.0))
            settled_rel_z = float(st.position[2]) - fld.z_at(float(st.position[0]), float(st.position[1]))

            # Place robot overlooking first hazard zone (in park_curved_meadow, start at curved entry so stone path + meadow both appear).
            z1 = fld.zones[0]
            cam_x = 12.2 if fld.scene_id == "park_curved_meadow" else max(fld.start_xy[0], z1.center_xy[0] - 2.6)
            cam_y = 12.6 if fld.scene_id == "park_curved_meadow" else (float(np.interp(cam_x, fld.trail_ref_xy[:, 0], fld.trail_ref_xy[:, 1])) if len(fld.trail_ref_xy) > 0 else fld.start_xy[1])
            look_yaw = -0.15 if fld.scene_id == "park_curved_meadow" else math.atan2(z1.center_xy[1] - cam_y, z1.center_xy[0] - cam_x)
            eng._robot_cfg.init_position = [cam_x, cam_y, fld.z_at(cam_x, cam_y) + 0.56]
            eng._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * look_yaw), 0.0, 0.0, math.sin(0.5 * look_yaw)]
            st = eng.reset()
            for _ in range(30):
                st = eng.step(VelocityCommand(0.0, 0.0, 0.0))

            frame = eng.get_camera_data("front_camera")
            assert frame is not None
            depth = frame.depth.copy()
            cid = eng._cameras["front_camera"]._cam_id
            cam_to_world = camera_optical_transform(eng.data, cid)
            K = frame.K.copy()
            if use_blender:
                assert blender_client is not None
                t_b0 = time.perf_counter()
                rgb = blender_client.render_onboard(
                    cam_to_world, width=640, height=480, fovy_deg=60.0, samples=min(14, max(10, cycles_samples))
                )
                onboard_s = time.perf_counter() - t_b0
            else:
                rgb = frame.rgb.copy()

            # Also capture crisp 3rd-person establishing view of the full scene!
            mid_z = fld.z_at(fld.start_xy[0] + 5.5, cam_y)
            lookat_3p = (fld.start_xy[0] + 5.5, cam_y, mid_z + 0.3)
            az_3p = math.degrees(look_yaw) - 20.0
            if use_blender:
                assert blender_client is not None
                t_c0 = time.perf_counter()
                ext_rgb = blender_client.render_chase(
                    extract_robot_body_transforms(eng.model, eng.data),
                    lookat=lookat_3p,
                    distance=11.0,
                    azimuth_deg=az_3p,
                    elevation_deg=-24.0,
                    width=640,
                    height=480,
                    fovy_deg=52.0,
                    samples=cycles_samples,
                )
                chase_s = time.perf_counter() - t_c0
                print(f"[blender_smoke] {fld.scene_id:28s} onboard={onboard_s:.3f}s chase={chase_s:.3f}s", flush=True)
            else:
                renderer = mujoco.Renderer(eng.model, height=480, width=640)
                opt = mujoco.MjvOption()
                opt.geomgroup[3] = 0
                opt.geomgroup[5] = 1  # show ThunderV4 visual STL body, legs, wheels & sensors
                cam = mujoco.MjvCamera()
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                cam.lookat[:] = lookat_3p
                cam.distance = 11.0
                cam.azimuth = az_3p
                cam.elevation = -24.0
                renderer.update_scene(eng.data, camera=cam, scene_option=opt)
                ext_rgb = renderer.render().copy()
                renderer.close()

            extra_probes: list[tuple[HazardZone, np.ndarray, np.ndarray, np.ndarray, float]] = []
            if len(fld.zones) > 1:
                for zk in fld.zones[1:]:
                    px = max(fld.start_xy[0], zk.center_xy[0] - 2.6)
                    py = float(np.interp(px, fld.trail_ref_xy[:, 0], fld.trail_ref_xy[:, 1])) if len(fld.trail_ref_xy) > 0 else fld.start_xy[1]
                    pyaw = math.atan2(zk.center_xy[1] - py, zk.center_xy[0] - px)
                    eng._robot_cfg.init_position = [px, py, fld.z_at(px, py) + 0.56]
                    eng._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * pyaw), 0.0, 0.0, math.sin(0.5 * pyaw)]
                    stp = eng.reset()
                    for _ in range(25):
                        stp = eng.step(VelocityCommand(0.0, 0.0, 0.0))
                    fp = eng.get_camera_data("front_camera")
                    assert fp is not None
                    ec2w = camera_optical_transform(eng.data, cid)
                    if use_blender:
                        assert blender_client is not None
                        ep_rgb = blender_client.render_onboard(
                            ec2w, width=640, height=480, fovy_deg=60.0, samples=min(14, max(10, cycles_samples))
                        )
                    else:
                        ep_rgb = fp.rgb.copy()
                    extra_probes.append((zk, ep_rgb, fp.depth.copy(), ec2w, float(stp.position[2]) - settled_rel_z))
        finally:
            eng.close()

        desc, labels, vlm_ms = vlm.analyze(rgb)
        pipe = SurfaceTerrainPipeline(vlm=vlm, san=san)
        pipe.labels = labels
        san_res, samples = _process_ground_rgbd(
            pipe, rgb, depth, K, cam_to_world, fld, stride=6, min_depth=0.40, max_depth=5.2
        )
        zx, zy = z1.center_xy
        chx, chy = z1.core_half_xy
        in_z = [s for s in samples if (zx - chx) <= s.x <= (zx + chx) and (zy - chy) <= s.y <= (zy + chy)]
        out_z = [s for s in samples if not ((zx - chx - 0.4) <= s.x <= (zx + chx + 0.4) and (zy - chy - 0.4) <= s.y <= (zy + chy + 0.4))]
        r_in = float(np.mean([s.risk / 255.0 for s in in_z])) if in_z else -1.0
        r_out = float(np.mean([s.risk / 255.0 for s in out_z])) if out_z else -1.0
        print(
            f"[wilderness_smoke] {fld.scene_id:28s} rel_z={settled_rel_z:.3f}m VLM({vlm_ms:.0f}ms) SAN({san_res.infer_ms:.1f}ms) "
            f"in_z1={len(in_z)}(r={r_in:.3f}) out={len(out_z)}(r={r_out:.3f}) desc={desc!r}",
            flush=True,
        )
        print(f"                   labels={json.dumps(labels)}", flush=True)
        print(f"                   pct={san_res.argmax_pct}", flush=True)
        for zk, erGB, edep, ec2w, egcur in extra_probes:
            ed, elbl, evms = vlm.analyze(erGB)
            pipe.labels = elbl
            esan, esamp = _process_ground_rgbd(
                pipe, erGB, edep, K, ec2w, fld, stride=6, min_depth=0.40, max_depth=5.2
            )
            ekx, eky = zk.center_xy
            echx, echy = zk.core_half_xy
            ein = [s for s in esamp if (ekx - echx) <= s.x <= (ekx + echx) and (eky - echy) <= s.y <= (eky + echy)]
            eout = [s for s in esamp if not ((ekx - echx - 0.4) <= s.x <= (ekx + echx + 0.4) and (eky - echy - 0.4) <= s.y <= (eky + echy + 0.4))]
            erin = float(np.mean([s.risk / 255.0 for s in ein])) if ein else -1.0
            erout = float(np.mean([s.risk / 255.0 for s in eout])) if eout else -1.0
            print(f"    -> zone={zk.zone_id:16s} VLM({evms:.0f}ms) SAN({esan.infer_ms:.1f}ms) in={len(ein)}(r={erin:.3f}) out={len(eout)}(r={erout:.3f}) labels={list(elbl.keys())} pct={esan.argmax_pct}", flush=True)
        records.append({"field": fld, "ext_rgb": ext_rgb, "rgb": rgb, "san": san_res, "labels": labels, "vlm_ms": vlm_ms, "r_in": r_in, "r_out": r_out})

    n = len(records)
    fig, axs = plt.subplots(n, 4, figsize=(21.0, 4.2 * n), dpi=150, constrained_layout=True)
    if n == 1:
        axs = np.asarray([axs])
    for row, rec in enumerate(records):
        fld = rec["field"]
        san_res: SurfaceSanResult = rec["san"]
        axs[row, 0].imshow(rec["ext_rgb"])
        axs[row, 0].set_title(
            f"{fld.title_cn} | {'Blender Cycles 全景' if use_blender else 'MuJoCo 全景'}",
            fontsize=10.5,
            fontweight="bold",
        )
        axs[row, 0].axis("off")

        axs[row, 1].imshow(rec["rgb"])
        lbl_str = "\n".join(f"{k}: r={v['risk']:.1f} p={v['preferred_area']:.1f}" for k, v in list(rec["labels"].items())[:6])
        axs[row, 1].text(0.02, 0.96, f"{vlm_model} ({rec['vlm_ms']:.0f}ms)\n{lbl_str}", transform=axs[row, 1].transAxes, va="top", fontsize=6.5, bbox=dict(boxstyle="round,pad=0.25", facecolor="white", alpha=0.88))
        axs[row, 1].set_title("车端前视 RGB + VLM 先验", fontsize=10.5, fontweight="bold")
        axs[row, 1].axis("off")

        n_cls = max(1, len(san_res.vocab))
        cols = [_PALETTE[i % len(_PALETTE)] for i in range(n_cls)]
        axs[row, 2].imshow(rec["rgb"])
        axs[row, 2].imshow(san_res.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
        handles = [patches.Patch(facecolor=cols[i], edgecolor="black", lw=0.4, label=f"{nm} ({san_res.argmax_pct.get(nm, 0.0):.1f}%)") for i, nm in enumerate(san_res.vocab)]
        axs[row, 2].legend(handles=handles, loc="upper left", fontsize=6.0, framealpha=0.88, ncol=2)
        axs[row, 2].set_title(f"RTX 5090 SAN Argmax ({san_res.infer_ms:.1f}ms)", fontsize=10.5, fontweight="bold")
        axs[row, 2].axis("off")

        axs[row, 3].imshow(rec["rgb"])
        im = axs[row, 3].imshow(san_res.risk / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
        fig.colorbar(im, ax=axs[row, 3], fraction=0.046, pad=0.02)
        axs[row, 3].set_title(f"风险热力图 (区内={rec['r_in']:.2f}, 外={rec['r_out']:.2f})", fontsize=10.5, fontweight="bold")
        axs[row, 3].axis("off")

    out_png = smoke_dir / "smoke_wilderness_scenes.png"
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[wilderness_smoke] saved {out_png}", flush=True)
    return 0


def _run_closed_loop(
    field: TerrainField,
    out_dir: Path,
    *,
    enable_surface: bool,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    renderer_mode: str = "mujoco",
    blender_client: BlenderPhotorealClient | None = None,
    blender_state: dict[str, Any] | None = None,
    cycles_samples: int = 16,
) -> dict[str, Any]:
    mode_tag = "surface" if enable_surface else "baseline"
    domain_id = field.domain_id if enable_surface else (field.domain_id + 10)
    case_dir = out_dir / f"{field.scene_id}_{mode_tag}"
    if case_dir.exists():
        shutil.rmtree(case_dir, ignore_errors=True)
    case_dir.mkdir(parents=True, exist_ok=True)
    print(f"[run] === {field.scene_id} [{mode_tag}] (domain={domain_id}) ===", flush=True)

    map_root, map_pcd, world_cloud_xyz = _prepare_native_map_from_field(field, case_dir)
    map_id = f"{field.scene_id}_map"
    engine = _create_policy_engine(field, pitch_deg=12.0)

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    session: ZenohSession | None = None
    terrain_pub: TerrainSemanticsPublisher | None = None
    navd_stop = case_dir / "navd.stop"
    mapd_stop = case_dir / "mapd.stop"
    navd_status = case_dir / "navd.status.json"
    mapd_status = case_dir / "mapd.status.json"

    records: list[dict[str, Any]] = []
    san_events: list[dict[str, Any]] = []
    collected_samples: list[TerrainSample] = []
    san_thread: threading.Thread | None = None
    vlm_thread: threading.Thread | None = None
    blender_lock = threading.Lock()
    use_blender_surface = enable_surface and (renderer_mode == "blender")

    def _capture_onboard_rgb(mj_rgb: np.ndarray, c2w_op: np.ndarray) -> np.ndarray:
        if not use_blender_surface:
            return mj_rgb
        assert blender_client is not None
        with blender_lock:
            return blender_client.render_onboard(
                c2w_op, width=640, height=480, fovy_deg=60.0, samples=min(10, max(8, cycles_samples))
            )

    try:
        st = engine.reset()
        for _ in range(45):
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
        settled_z = float(st.position[2])
        start_gz = field.z_at(float(st.position[0]), float(st.position[1]))
        settled_rel_z = max(0.30, settled_z - start_gz)
        goal_gz = field.z_at(*field.goal_xy)
        goal_xyz = [field.goal_xy[0], field.goal_xy[1], goal_gz + settled_rel_z]

        pipe: SurfaceTerrainPipeline | None = None
        cid = engine._cameras["front_camera"]._cam_id
        init_frame: Any = None
        init_c2w: np.ndarray | None = None
        init_rgb: np.ndarray | None = None
        if enable_surface:
            if use_blender_surface:
                assert blender_client is not None and blender_state is not None
                with blender_lock:
                    _ensure_blender_scene(blender_client, blender_state, field)
            init_frame = engine.get_camera_data("front_camera")
            assert init_frame is not None
            vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
            san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
            pipe = SurfaceTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=9999.0)
            init_c2w = camera_optical_transform(engine.data, cid).copy()
            init_rgb = _capture_onboard_rgb(init_frame.rgb, init_c2w)
            init_labels = pipe.refresh_labels(init_rgb)
            print(
                f"[run] [{field.scene_id}] Init VLM ({vlm_model}, {pipe.last_vlm_latency_ms:.0f}ms) "
                f"labels={list(init_labels.keys())} rel_z={settled_rel_z:.3f}m",
                flush=True,
            )
            if field.scene_id == "park_curved_meadow":
                sweep_poses = (
                    (10.4, 12.1, 0.52),
                    (12.6, 13.3, 0.25),
                    (15.2, 14.0, -0.15),
                    (15.2, 13.7, -0.85),
                    (18.0, 13.7, -0.58),
                    (19.8, 12.7, -0.40),
                )
                mapping_samples: list[TerrainSample] = []
                for idx_m, (px, py, pyaw) in enumerate(sweep_poses):
                    engine._robot_cfg.init_position = [px, py, field.z_at(px, py) + 0.56]
                    engine._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * pyaw), 0.0, 0.0, math.sin(0.5 * pyaw)]
                    engine.reset()
                    for _ in range(25):
                        engine.step(VelocityCommand(0.0, 0.0, 0.0))
                    mf = engine.get_camera_data("front_camera")
                    assert mf is not None
                    c2w_m = camera_optical_transform(engine.data, cid)
                    m_rgb = _capture_onboard_rgb(mf.rgb, c2w_m)
                    if idx_m in (0, 3):
                        pipe.refresh_labels(m_rgb)
                    _, msamp = _process_ground_rgbd(
                        pipe, m_rgb, mf.depth, mf.K, c2w_m, field,
                        stride=6, min_depth=0.45, max_depth=5.5, weight=220,
                    )
                    mapping_samples.extend(msamp)
                sem_static_path = map_pcd.parent / TERRAIN_SEMANTICS_FILENAME
                write_terrain_semantics_bin(sem_static_path, mapping_samples, resolution_m=0.15)
                print(
                    f"[run] [{field.scene_id}] Wrote mapping-phase {sem_static_path.name} "
                    f"({len(mapping_samples)} ground samples across {len(sweep_poses)} views)",
                    flush=True,
                )
                engine._robot_cfg.init_position = [field.start_xy[0], field.start_xy[1], start_gz + 0.56]
                engine._robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
                st = engine.reset()
                for _ in range(45):
                    st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                pipe.labels = init_labels

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true" if enable_surface else "false"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "32"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_rel_z:.4f}"

        mapd_log = (case_dir / "mapd.log").open("wb")
        mapd_proc = subprocess.Popen(
            [
                str(MAPD_EXE),
                "--domain-id", str(domain_id),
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
                "--domain-id", str(domain_id),
                "--control-mode", "autonomy",
                "--tick-hz", "30",
                "--status-s", "0.15",
                "--max-speed-mps", f"{field.max_speed_mps:.2f}",
                "--max-accel-mps2", "1.4",
                "--path-follower-max-yaw-rate-rad-s", "0.85",
                "--path-follower-heading-align-enter-rad", "1.1",
                "--goal-reached-m", "0.40",
                "--collision-clearance-below-m", "0.14",
                "--map", str(map_pcd),
                "--map-id", map_id,
                "--map-frame", "map",
                "--require-localization-health", "false",
                "--octo-support-height-m", f"{settled_rel_z:.4f}",
                "--octo-support-height-tolerance-m", "0.15",
                "--octo-max-step-height-m", "0.20",
                "--status-file", str(navd_status),
                "--stop-file", str(navd_stop),
            ],
            stdout=navd_log,
            stderr=subprocess.STDOUT,
            env=env,
        )

        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=14.0)
        _wait_json(mapd_status, lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")), timeout_s=14.0)

        session = ZenohSession(domain_id=domain_id)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        driver_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_req_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)

        cmd_vel_sub = session.declare_subscriber("rt/nav/cmd_vel", QosProfile.FINAL_VELOCITY_COMMAND)
        goal_status_sub = session.declare_subscriber("rt/nav/goal/status", QosProfile.COMMAND_ACK)
        global_path_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)
        if enable_surface:
            terrain_pub = TerrainSemanticsPublisher(domain_id=domain_id, session=session)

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
                if len(world_cloud_xyz) > 0:
                    dx_c = world_cloud_xyz[:, 0] - float(st_cur.position[0])
                    dy_c = world_cloud_xyz[:, 1] - float(st_cur.position[1])
                    local_pts = world_cloud_xyz[(dx_c * dx_c + dy_c * dy_c) <= 72.25]
                    if len(local_pts) > 2200:
                        local_pts = local_pts[:: max(1, len(local_pts) // 2200)][:2200]
                    if len(local_pts) > 0:
                        cloud_pub.publish_bytes(_encode_pointcloud2(local_pts))

        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)

        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=10.0)

        san_infer_times: list[float] = []
        last_sem_pub_s = 0.0
        if enable_surface and pipe is not None and terrain_pub is not None:
            assert init_rgb is not None and init_frame is not None and init_c2w is not None
            init_san_res, init_samples = _process_ground_rgbd(
                pipe, init_rgb, init_frame.depth, init_frame.K, init_c2w, field, stride=6, min_depth=0.45, max_depth=5.2, weight=220
            )
            if init_samples:
                terrain_pub.publish_samples(init_samples, voxel_size_m=0.15)
                collected_samples.extend(init_samples)
            san_infer_times.append(init_san_res.infer_ms)
            san_events.append({
                "trigger_x": float(st.position[0]),
                "rgb": init_rgb,
                "san_res": init_san_res,
                "san_risk": init_san_res.risk,
                "samples": init_samples,
                "vlm_desc": pipe.last_description,
                "vlm_labels": dict(pipe.labels),
            })
            print(
                f"[run] [{field.scene_id}] First live SAN ({init_san_res.infer_ms:.1f}ms) at x={float(st.position[0]):.2f}m: "
                f"pct={init_san_res.argmax_pct} samples={len(init_samples)}",
                flush=True,
            )
            last_sem_pub_s = time.monotonic()
            for idx in range(12):
                publish_sensors(st, 25 + idx)
                st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                time.sleep(0.02)

        goal_req = NavigationCommandRequest(
            header=_header("map"),
            client_id="wilderness_showcase",
            task_id=f"task-{field.scene_id}-{mode_tag}",
            request_id=f"goal-{field.scene_id}-{mode_tag}-1",
            kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=goal_xyz[0], y=goal_xyz[1], z=goal_xyz[2]), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=field.max_speed_mps,
            acceptance_radius_m=0.40,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd),
            map_id=map_id,
            map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        pending_lock = threading.Lock()
        pending_item: tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, SurfaceSanResult, list[TerrainSample], str, dict[str, Any]] | None = None
        labels_lock = threading.Lock()
        pending_vlm_update: tuple[dict[str, dict[str, float]], str, float] | None = None
        last_vlm_launch_s = time.monotonic()

        def _vlm_worker(v_rgb: np.ndarray) -> None:
            nonlocal pending_vlm_update
            try:
                v_desc, v_lbls, v_ms = vlm.analyze(v_rgb)
                has_walkable = any(
                    float(v.get("risk", 1.0)) <= 0.45 and float(v.get("steppable", 0.0)) >= 0.5
                    for v in v_lbls.values()
                )
                if v_lbls and has_walkable:
                    with labels_lock:
                        pending_vlm_update = (dict(v_lbls), v_desc, float(v_ms))
            except Exception as exc:
                print(f"[run] [{field.scene_id}] Async VLM refresh skipped: {exc}", flush=True)

        def _san_worker(trig_x: float, g_cur: float, w_rgb: np.ndarray, w_depth: np.ndarray, w_K: np.ndarray, w_c2w: np.ndarray, want_vlm: bool) -> None:
            nonlocal pending_item, pending_vlm_update, vlm_thread
            assert pipe is not None
            w_rgb = _capture_onboard_rgb(w_rgb, w_c2w)
            if want_vlm and (vlm_thread is None or not vlm_thread.is_alive()):
                vlm_thread = threading.Thread(
                    target=_vlm_worker,
                    args=(w_rgb.copy(),),
                    daemon=True,
                )
                vlm_thread.start()
            with labels_lock:
                upd = pending_vlm_update
                pending_vlm_update = None
            if upd is not None:
                pipe.labels, pipe.last_description, pipe.last_vlm_latency_ms = upd
            s_res, g_samples = _process_ground_rgbd(
                pipe, w_rgb, w_depth, w_K, w_c2w, field, stride=6, min_depth=0.45, max_depth=5.2, weight=220
            )
            with pending_lock:
                pending_item = (trig_x, w_rgb, w_depth, w_K, w_c2w, s_res, g_samples, pipe.last_description, dict(pipe.labels))

        last_goal_send = 0.0
        goal_active = False
        goal_reached = False
        goal_state_name = "INIT"
        global_path_xy: list[list[float]] = []
        cmd_vel = VelocityCommand(0.0, 0.0, 0.0)
        cmd_rx_count = 0
        max_roll = 0.0
        max_pitch = 0.0

        def _drain_pending() -> None:
            nonlocal pending_item, last_sem_pub_s
            with pending_lock:
                item = pending_item
                pending_item = None
            if item is None:
                return
            trig_x, p_rgb, p_depth, p_K, p_c2w, san_res, ground_samples, v_desc, v_lbls = item
            if terrain_pub is not None and ground_samples:
                terrain_pub.publish_samples(ground_samples, voxel_size_m=0.15)
            san_infer_times.append(san_res.infer_ms)
            collected_samples.extend(ground_samples)
            san_events.append({
                "trigger_x": trig_x,
                "rgb": p_rgb,
                "san_res": san_res,
                "san_risk": san_res.risk,
                "samples": ground_samples,
                "vlm_desc": v_desc,
                "vlm_labels": v_lbls,
            })
            if len(san_events) == 1:
                print(
                    f"[run] [{field.scene_id}] First live SAN ({san_res.infer_ms:.1f}ms) at x={trig_x:.2f}m: "
                    f"pct={san_res.argmax_pct} samples={len(ground_samples)}",
                    flush=True,
                )
            last_sem_pub_s = time.monotonic()

        t0 = time.monotonic()
        next_tick = t0
        step_idx = 0
        reached_hold_steps = 0

        while time.monotonic() - t0 < field.timeout_s:
            now_m = time.monotonic()
            if enable_surface:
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
                cmd_vel = VelocityCommand(
                    linear_x=float(fvc.twist.linear.x),
                    linear_y=float(fvc.twist.linear.y),
                    angular_z=float(fvc.twist.angular.z),
                )
                cmd_rx_count += 1

            # Continuous live SURFACE semantic scanning across all mountain/park/construction zones.
            if (
                enable_surface
                and (san_thread is None or not san_thread.is_alive())
                and len(san_infer_times) < 65
                and (now_m - last_sem_pub_s >= 0.55)
                and abs(float(cmd_vel.angular_z)) < 0.45
            ):
                frame = engine.get_camera_data("front_camera")
                publish_sensors(st, step_idx)
                if frame is not None:
                    cam_to_world = camera_optical_transform(engine.data, cid)
                    g_cur = float(st.position[2]) - settled_rel_z
                    want_vlm = (vlm_thread is None or not vlm_thread.is_alive()) and (
                        now_m - last_vlm_launch_s >= max(6.0, field.vlm_refresh_s)
                    )
                    if want_vlm:
                        last_vlm_launch_s = now_m
                    san_thread = threading.Thread(
                        target=_san_worker,
                        args=(float(st.position[0]), g_cur, frame.rgb.copy(), frame.depth.copy(), frame.K.copy(), cam_to_world.copy(), want_vlm),
                        daemon=True,
                    )
                    san_thread.start()

            st = engine.step(cmd_vel)
            step_idx += 1
            publish_sensors(st, step_idx)

            qx, qy, qz, qw = (float(v) for v in st.orientation)
            roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
            sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
            pitch = math.asin(sinp)
            max_roll = max(max_roll, abs(roll))
            max_pitch = max(max_pitch, abs(pitch))
            yaw = _yaw_from_quat_xyzw(st.orientation)

            records.append({
                "t": step_idx * 0.02,
                "qpos": engine.data.qpos.copy(),
                "pos": [float(st.position[0]), float(st.position[1]), float(st.position[2])],
                "yaw": yaw,
                "speed": float(math.hypot(st.linear_velocity[0], st.linear_velocity[1])),
                "global_path": global_path_xy if step_idx % 10 == 1 else (records[-1]["global_path"] if records else []),
                "san_idx": len(san_events) - 1,
            })

            dist_goal = math.hypot(float(st.position[0]) - field.goal_xy[0], float(st.position[1]) - field.goal_xy[1])
            reached_hold_steps = reached_hold_steps + 1 if dist_goal <= 0.45 else 0
            if goal_reached or reached_hold_steps >= 15:
                goal_reached = True
                for _ in range(12):
                    st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                    step_idx += 1
                    publish_sensors(st, step_idx)
                    records.append({
                        "t": step_idx * 0.02,
                        "qpos": engine.data.qpos.copy(),
                        "pos": [float(st.position[0]), float(st.position[1]), float(st.position[2])],
                        "yaw": _yaw_from_quat_xyzw(st.orientation),
                        "speed": float(math.hypot(st.linear_velocity[0], st.linear_velocity[1])),
                        "global_path": global_path_xy,
                        "san_idx": len(san_events) - 1,
                    })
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
        traj_xyz = np.array([r["pos"] for r in records], dtype=np.float64)
        end_err = math.hypot(float(traj_xyz[-1, 0]) - field.goal_xy[0], float(traj_xyz[-1, 1]) - field.goal_xy[1])

        zone_clearances: dict[str, dict[str, Any]] = {}
        for z in field.zones:
            clr_vals = [_signed_contour_clearance(float(p[0]), float(p[1]), z.poly_xy) for p in traj_xyz]
            mc = min(clr_vals)
            zone_clearances[z.zone_id] = {
                "title_cn": z.title_cn,
                "kind": z.kind,
                "min_clearance_m": round(mc, 3),
                "crossed": bool(mc < 0.0),
                "expect_surface_avoid": z.expect_surface_avoid,
                "expect_baseline_avoid": z.expect_baseline_avoid,
            }

        path_devs = [
            float(np.min(np.hypot(field.trail_ref_xy[:, 0] - p[0], field.trail_ref_xy[:, 1] - p[1])))
            for p in traj_xyz[::5]
        ] if len(field.trail_ref_xy) > 0 else [0.0]

        sem_bin = case_dir / "collected_semantics.bin"
        if enable_surface and collected_samples:
            write_terrain_semantics_bin(sem_bin, collected_samples, resolution_m=0.15)

        summary = {
            "scene_id": field.scene_id,
            "mode": mode_tag,
            "renderer": renderer_mode,
            "goal_reached": bool(goal_reached),
            "goal_state": goal_state_name,
            "goal_err_m": round(end_err, 3),
            "elapsed_s": round(time.monotonic() - t0, 2),
            "sim_duration_s": round(records[-1]["t"], 2),
            "max_roll_deg": round(math.degrees(max_roll), 2),
            "max_pitch_deg": round(math.degrees(max_pitch), 2),
            "mean_trail_dev_m": round(float(np.mean(path_devs)), 3),
            "zone_clearances": zone_clearances,
            "san_frames": len(san_infer_times),
            "san_mean_ms": round(float(np.mean(san_infer_times)), 2) if san_infer_times else None,
            "navd_static_cells": int(final_nav_status.get("terrain_semantics_static_cells", 0)),
            "navd_live_cells": int(final_nav_status.get("terrain_semantics_live_cells", 0)),
            "mapd_live_cells": int(final_map_status.get("terrain_live_cells", 0)),
            "replans": int((final_nav_status.get("counters") or {}).get("replans", 0)),
            "recoveries": int((final_nav_status.get("counters") or {}).get("recoveries", 0)),
            "safety_brakes": int((final_nav_status.get("counters") or {}).get("safety_brakes", 0)),
            "cmd_rx_count": cmd_rx_count,
            "vlm_model": vlm_model if enable_surface else None,
            "vlm_latency_ms": pipe.last_vlm_latency_ms if pipe is not None else None,
            "vlm_labels": san_events[-1]["vlm_labels"] if san_events else {},
            "trajectory_xyz": traj_xyz,
            "global_path_xy": global_path_xy,
            "records": records,
            "san_events": san_events,
            "sem_bin": sem_bin if sem_bin.is_file() else None,
        }
        print(
            f"[run] {field.scene_id} [{mode_tag}] done: reached={summary['goal_reached']} err={summary['goal_err_m']}m "
            f"roll/pitch=({summary['max_roll_deg']}°,{summary['max_pitch_deg']}°) san={summary['san_frames']} "
            f"live={summary['navd_live_cells']} zones={ {k: v['min_clearance_m'] for k, v in zone_clearances.items()} }",
            flush=True,
        )
        return summary
    finally:
        if san_thread is not None and san_thread.is_alive():
            san_thread.join(timeout=3.0)
        if vlm_thread is not None and vlm_thread.is_alive():
            vlm_thread.join(timeout=0.5)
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
        engine.close()


# ---------------------------------------------------------------------------
# Multi-Terrain Comparison Analysis Plot
# ---------------------------------------------------------------------------

def _render_multiterrain_analysis(
    items: list[tuple[TerrainField, dict[str, Any], dict[str, Any] | None]],
    out_png: Path,
) -> None:
    n = len(items)
    fig, axs = plt.subplots(n, 3, figsize=(19.5, 4.6 * n), dpi=165, constrained_layout=True)
    if n == 1:
        axs = np.asarray([axs])

    for row, (fld, surface_res, base_res) in enumerate(items):
        san_evs = surface_res.get("san_events") or []
        best_ev = san_evs[min(len(san_evs) - 1, 1)] if san_evs else None
        if best_ev is not None:
            axs[row, 0].imshow(best_ev["rgb"])
            san_res: SurfaceSanResult = best_ev["san_res"]
            axs[row, 1].imshow(best_ev["rgb"])
            im = axs[row, 1].imshow(san_res.risk / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
            fig.colorbar(im, ax=axs[row, 1], fraction=0.046, pad=0.02)
            lbl_str = " | ".join(f"{k}:{v['risk']:.1f}" for k, v in list(best_ev["vlm_labels"].items())[:5])
            axs[row, 0].set_title(f"{fld.title_cn} | 前视相机 ({lbl_str})", fontsize=9.8, fontweight="bold")
            axs[row, 1].set_title(f"SURFACE SAN 风险热力图 (voxels={surface_res['navd_live_cells']})", fontsize=9.8, fontweight="bold")
        axs[row, 0].axis("off")
        axs[row, 1].axis("off")

        ax = axs[row, 2]
        # Top-down terrain albedo background matching world coordinates.
        ax.imshow(
            fld.albedo_sn_rgb,
            origin="lower",
            extent=[fld.x_min, fld.x_max, fld.y_min, fld.y_max],
            alpha=0.88,
            zorder=1,
        )
        for z in fld.zones:
            col = "#DC2626" if z.kind in ("pit", "puddle") else ("#D97706" if z.kind == "scree" else "#16A34A")
            ax.add_patch(patches.Polygon(z.poly_xy, closed=True, facecolor="none", edgecolor=col, ls="--", lw=1.8, zorder=3))
            ax.text(z.center_xy[0], z.center_xy[1] + z.half_xy[1] + 0.35, z.title_cn, fontsize=8.0, ha="center", color="white",
                    bbox=dict(boxstyle="round,pad=0.18", facecolor="#0F172A", alpha=0.80, lw=0), zorder=6)

        if base_res is not None:
            btr = base_res["trajectory_xyz"]
            ax.plot(btr[:, 0], btr[:, 1], "--", color="#FB7185", lw=2.2, zorder=4, label="无语义基线")
        rtr = surface_res["trajectory_xyz"]
        ax.plot(rtr[:, 0], rtr[:, 1], "-", color="#22C55E", lw=2.8, zorder=5, label="SURFACE 闭环轨迹")
        ax.scatter([fld.start_xy[0]], [fld.start_xy[1]], s=60, color="#22C55E", edgecolor="#064E3B", zorder=6)
        ax.scatter([fld.goal_xy[0]], [fld.goal_xy[1]], s=80, marker="*", color="#EF4444", edgecolor="#7F1D1D", zorder=6)

        ax.set_xlim(fld.start_xy[0] - 1.5, fld.goal_xy[0] + 1.5)
        ys_z = [fld.start_xy[1], fld.goal_xy[1]] + [z.center_xy[1] for z in fld.zones]
        ax.set_ylim(min(ys_z) - 3.6, max(ys_z) + 3.6)
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(f"实景俯视与基线对比 (err={surface_res['goal_err_m']:.2f}m)", fontsize=10.0, fontweight="bold")
        ax.legend(loc="lower right", fontsize=8.0, framealpha=0.92)

    fig.suptitle("LingTu + SURFACE 真实 3D 地形 (<hfield>) 闭环导航与基线对比", fontsize=13.5, fontweight="bold")
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Entrypoint
# ---------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    default_renderer = "blender" if DEFAULT_BLENDER_EXE.is_file() else "mujoco"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--smoke", "--smoke-only", dest="smoke", action="store_true")
    parser.add_argument("--record-video", action="store_true")
    parser.add_argument("--replay-only", action="store_true")
    parser.add_argument(
        "--scenes",
        type=str,
        default="wilderness_mountain_trail,park_curved_meadow,construction_trench_potholes",
    )
    parser.add_argument("--renderer", choices=("blender", "mujoco"), default=default_renderer)
    parser.add_argument("--video-fps", type=int, default=0)
    parser.add_argument("--cycles-samples", type=int, default=14)
    parser.add_argument("--vlm-model", type=str, default=os.environ.get("LINGTU_SURFACE_VLM_MODEL", DEFAULT_SURFACE_VLM_MODEL))
    parser.add_argument("--san-url", type=str, default=os.environ.get("LINGTU_SURFACE_SAN_URL", "http://127.0.0.1:18088"))
    parser.add_argument("--softmax-temp", type=float, default=0.15)
    parser.add_argument("--out-dir", type=Path, default=WT_ROOT / "build" / "wilderness_showcase")
    parser.add_argument("--artifact-dir", type=Path, default=None)
    args = parser.parse_args(argv)
    video_fps = args.video_fps if args.video_fps > 0 else (18 if args.renderer == "blender" else 30)

    assets = _prepare_shared_assets(args.out_dir / "_asset_cache")
    builders = {
        "wilderness_mountain_trail": build_wilderness_mountain_field,
        "park_curved_meadow": build_park_curved_meadow_field,
        "construction_trench_potholes": build_construction_trench_field,
    }
    tokens = list(builders.keys()) if args.scenes.strip().lower() == "all" else [t.strip() for t in args.scenes.split(",") if t.strip()]
    fields: list[TerrainField] = []
    for tok in tokens:
        if tok not in builders:
            raise ValueError(f"Unknown scene {tok!r}; valid={list(builders.keys())}")
        fields.append(builders[tok](args.out_dir / "_scenes" / tok, assets))

    blender_client = BlenderPhotorealClient() if args.renderer == "blender" else None
    blender_state: dict[str, Any] = {"scene_id": None}
    try:
        if args.smoke:
            return _run_smoke(
                fields,
                args.out_dir,
                args.san_url,
                args.vlm_model,
                args.softmax_temp,
                renderer_mode=args.renderer,
                blender_client=blender_client,
                blender_state=blender_state,
                cycles_samples=args.cycles_samples,
            )

        def _export_video(
            fld: TerrainField,
            records: list[dict[str, Any]],
            san_events: list[dict[str, Any]],
            base_traj: np.ndarray | None,
        ) -> dict[str, Any]:
            is_flagship = fld.scene_id == "wilderness_mountain_trail"
            mp4_name = "wilderness_mountain_surface_motion.mp4" if is_flagship else f"{fld.scene_id}_motion.mp4"
            mp4_p = args.out_dir / mp4_name
            gif_p = (args.out_dir / "wilderness_mountain_surface_preview.gif") if is_flagship else None
            sb_p = (args.out_dir / "wilderness_mountain_keyframes.png") if is_flagship else None
            vid_meta = _render_motion_video_and_keyframes(
                fld, records, san_events, base_traj, mp4_p, out_gif=gif_p, out_storyboard=sb_p,
                fps=video_fps, renderer_mode=args.renderer, blender_client=blender_client,
                blender_state=blender_state, cycles_samples=args.cycles_samples,
            )
            if args.artifact_dir is not None:
                args.artifact_dir.mkdir(parents=True, exist_ok=True)
                shutil.copy2(mp4_p, args.artifact_dir / mp4_name)
                if gif_p and gif_p.is_file():
                    shutil.copy2(gif_p, args.artifact_dir / gif_p.name)
                if sb_p and sb_p.is_file():
                    shutil.copy2(sb_p, args.artifact_dir / sb_p.name)
            return vid_meta

        if args.replay_only:
            for fld in fields:
                replay_p = args.out_dir / f"{fld.scene_id}_replay.pkl"
                if not replay_p.is_file():
                    raise FileNotFoundError(f"Missing cached replay bundle: {replay_p}")
                with replay_p.open("rb") as f:
                    bundle = pickle.load(f)
                _export_video(fld, bundle["records"], bundle["san_events"], bundle["baseline_traj"])
            return 0

        analysis_items: list[tuple[TerrainField, dict[str, Any], dict[str, Any] | None]] = []
        report_scenes: list[dict[str, Any]] = []
        scene_runs: list[tuple[TerrainField, dict[str, Any], dict[str, Any], dict[str, Any], bool]] = []
        failures: list[str] = []

        def _strip_heavy(d: dict[str, Any]) -> dict[str, Any]:
            return {k: v for k, v in d.items() if k not in ("trajectory_xyz", "records", "san_events", "sem_bin")}

        for fld in fields:
            base_res = _run_closed_loop(
                fld, args.out_dir, enable_surface=False,
                san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                renderer_mode=args.renderer, blender_client=blender_client, blender_state=blender_state,
                cycles_samples=args.cycles_samples,
            )
            surface_res = _run_closed_loop(
                fld, args.out_dir, enable_surface=True,
                san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                renderer_mode=args.renderer, blender_client=blender_client, blender_state=blender_state,
                cycles_samples=args.cycles_samples,
            )
            analysis_items.append((fld, surface_res, base_res))

            scene_ok = True
            if not surface_res["goal_reached"]:
                failures.append(f"{fld.scene_id}: goal_not_reached ({surface_res['goal_err_m']}m)")
                scene_ok = False
            if surface_res["san_frames"] <= 0 or surface_res["navd_live_cells"] <= 0:
                failures.append(f"{fld.scene_id}: missing live SURFACE semantics")
                scene_ok = False
            for zid, zinfo in surface_res["zone_clearances"].items():
                if zinfo["expect_surface_avoid"] and zinfo["crossed"]:
                    failures.append(f"{fld.scene_id}/{zid}: crossed hazard in SURFACE run (clr={zinfo['min_clearance_m']}m)")
                    scene_ok = False

            if scene_ok:
                replay_p = args.out_dir / f"{fld.scene_id}_replay.pkl"
                replay_p.parent.mkdir(parents=True, exist_ok=True)
                with replay_p.open("wb") as f:
                    pickle.dump(
                        {
                            "records": surface_res["records"],
                            "san_events": surface_res["san_events"],
                            "baseline_traj": base_res["trajectory_xyz"],
                        },
                        f,
                        protocol=pickle.HIGHEST_PROTOCOL,
                    )

            report_entry: dict[str, Any] = {
                "scene_id": fld.scene_id,
                "baseline": _strip_heavy(base_res),
                "surface": _strip_heavy(surface_res),
                "media": {},
            }
            report_scenes.append(report_entry)
            scene_runs.append((fld, surface_res, base_res, report_entry, scene_ok))

        if args.record_video:
            for fld, surface_res, base_res, report_entry, scene_ok in scene_runs:
                if not scene_ok:
                    print(f"[video] skipping {fld.scene_id} due to failed closed-loop", flush=True)
                    continue
                report_entry["media"] = _export_video(
                    fld, surface_res["records"], surface_res["san_events"], base_res["trajectory_xyz"]
                )

        analysis_png = args.out_dir / "wilderness_surface_multiterrain_analysis.png"
        _render_multiterrain_analysis(analysis_items, analysis_png)
        if args.artifact_dir is not None:
            args.artifact_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(analysis_png, args.artifact_dir / analysis_png.name)

        report = {
            "ok": len(failures) == 0,
            "renderer": args.renderer,
            "failures": failures,
            "analysis_png": str(analysis_png),
            "scenes": report_scenes,
        }
        (args.out_dir / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"[wilderness] ok={report['ok']} failures={failures} analysis={analysis_png}", flush=True)
        return 0 if report["ok"] else 1
    finally:
        if blender_client is not None:
            blender_client.close()


if __name__ == "__main__":
    raise SystemExit(main())
