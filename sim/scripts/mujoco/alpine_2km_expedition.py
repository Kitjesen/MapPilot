#!/usr/bin/env python3
"""2.2 km Compound Alpine Switchback Expedition: Multi-<hfield> MuJoCo + LingTu + SURFACE + Blender Cycles.

Features:
  - 6-leg, 5-hairpin mountain switchback road (~2,211 m, +68.5 m climb across 5 alpine biomes).
  - 45 seamlessly abutting MuJoCo `<hfield>` tiles + 3D timber-and-stone Gorge Bridge over a -16.5 m river canyon
    + physical rockfall boulders + same-source `map.pcd` compiled via `lingtu-mapctl.exe`.
  - 14 diverse ground hazards (mud/snowmelt puddles, true 3D washout craters, landslide boulders, granite scree).
  - Real-time ThunderV4 RL policy (`drive_mode="policy"`) + native `mapd`/`navd` (`OctoPlanner3D + SCAN`)
    + live `kimi-k3.1-pro` VLM + continuous cloud RTX 5090 `SAN` semantic fusion.
  - Clean-HUD 720p adaptive-speed Blender 5.2 Cycles OptiX showcase video, preview GIF, 9-panel storyboard,
    and full 2.2 km multi-zone route analysis map.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import io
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
from PIL import Image, ImageDraw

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
    TerrainSample,
    TerrainSemanticsPublisher,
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
from sim.scripts.mujoco.surface_live_acceptance import _puddle_lobe  # noqa: E402
from sim.scripts.mujoco.surface_multiscene_acceptance import (  # noqa: E402
    _contour_xy,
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
    MAPCTL_EXE,
    THUNDER_MESH_DIR,
    _PALETTE,
    _common_blender_pbr_paths,
    _configure_loaded_model,
    _fbm_2d,
    _load_font,
    _make_outdoor_root,
    _prepare_shared_assets,
    _sample_cylinder_pcd,
    _smoothstep,
)
from transport.zenoh_client import QosProfile, ZenohSession  # noqa: E402

ARTIFACT_DIR_DEFAULT = Path(r"C:\Users\99563\.gemini\antigravity\brain\76ce399c-8d7b-4b05-b760-ab3000aa965d")
WORK_DIR_DEFAULT = ARTIFACT_DIR_DEFAULT / "scratch" / "alpine_2km_expedition"

BRIDGE_S0 = 1277.0
BRIDGE_S1 = 1313.0
BRIDGE_X0 = 180.8
BRIDGE_X1 = 215.2
BRIDGE_Y0 = 215.0
BRIDGE_HALF_W = 2.20
CANYON_CX = 198.0
CANYON_CY = 215.0
BRIDGE_Z = 39.50


@dataclass(frozen=True)
class AlpineHazard:
    """Ground truth specification of one alpine hazard along the 2.2 km switchback route."""

    zone_id: str
    title_cn: str
    kind: str  # "puddle" | "pit" | "scree" | "rockfall"
    s_center: float
    u_offset: float
    center_xy: tuple[float, float]
    yaw_rad: float
    half_su: tuple[float, float]
    core_su: tuple[float, float]
    depth_m: float
    poly_xy: np.ndarray
    boulder_specs: tuple[tuple[float, float, float, float], ...] = ()  # (ds, du, scale, yaw)


@dataclass(frozen=True)
class TileSlice:
    """One rectangular MuJoCo `<hfield>` tile covering arc interval `[s0, s1]`."""

    index: int
    name: str
    s0: float
    s1: float
    cx: float
    cy: float
    yaw_rad: float
    half_x: float
    half_y: float


def _hash_noise_xy(x: np.ndarray | float, y: np.ndarray | float) -> np.ndarray | float:
    """Deterministic multi-octave trig terrain relief free of grid allocation."""
    x_a = np.asarray(x, dtype=np.float64)
    y_a = np.asarray(y, dtype=np.float64)
    n1 = np.sin(0.031 * x_a + 0.017 * y_a) * np.cos(0.023 * y_a - 0.019 * x_a)
    n2 = np.sin(0.095 * x_a - 0.071 * y_a + 1.3) * np.cos(0.083 * x_a + 0.11 * y_a - 0.7)
    n3 = np.sin(0.37 * x_a + 0.29 * y_a + 2.4) * np.cos(0.41 * y_a - 0.31 * x_a + 0.9)
    res = 0.55 * n1 + 0.30 * n2 + 0.15 * n3
    return float(res) if (np.isscalar(x) and np.isscalar(y)) else res


def _rot_contour_xy(
    cx: float,
    cy: float,
    hs: float,
    hu: float,
    yaw: float,
    *,
    organic: bool = True,
    n_pts: int = 28,
) -> np.ndarray:
    """Rotated world-space hazard perimeter polygon matching exact road-frame footprint."""
    ang = np.linspace(0.0, 2.0 * math.pi, n_pts, endpoint=False)
    lobe = _puddle_lobe(ang) if organic else np.ones_like(ang)
    ls = hs * lobe * np.cos(ang)
    lu = hu * lobe * np.sin(ang)
    ct, st = math.cos(yaw), math.sin(yaw)
    return np.column_stack([cx + ct * ls - st * lu, cy + st * ls + ct * lu])


class AlpineRoute:
    """Parametric 2.2 km 6-leg, 5-hairpin switchback centerline, elevation, and fast projection."""

    def __init__(self) -> None:
        self.x0 = 50.0
        self.x1 = 340.0
        self.y0 = 35.0
        self.R = 30.0
        self.n_legs = 6

        pts: list[tuple[float, float]] = []
        raw_tiles: list[dict[str, Any]] = []
        s_acc = 0.0
        meander_amps = (1.6, -1.8, 1.8, 0.0, -1.8, 1.5)

        for leg in range(self.n_legs):
            yc = self.y0 + leg * 2.0 * self.R
            east = (leg % 2 == 0)
            xs_dense = np.linspace(self.x0, self.x1, 581, endpoint=False) if east else np.linspace(self.x1, self.x0, 581, endpoint=False)
            amp = meander_amps[leg]
            leg_pts: list[tuple[float, float]] = []
            for x in xs_dense:
                u_norm = (float(x) - self.x0) / (self.x1 - self.x0)
                tau = max(0.0, min(1.0, (u_norm - 0.14) / 0.72))
                dy = amp * math.sin(2.0 * math.pi * tau) * (math.sin(math.pi * tau) ** 2)
                leg_pts.append((float(x), yc + dy))

            leg_arr = np.asarray(leg_pts, dtype=np.float64)
            end_pt = np.array([[self.x1 if east else self.x0, yc]], dtype=np.float64)
            seg_arr = np.vstack([leg_arr, end_pt])
            leg_ds = float(np.sum(np.hypot(np.diff(seg_arr[:, 0]), np.diff(seg_arr[:, 1]))))
            s_leg_start = s_acc
            s_leg_end = s_acc + leg_ds

            # Split each straight leg into 5 abutting `<hfield>` tiles (~58.2 m x 18 m).
            n_sub = 5
            for k in range(n_sub):
                ts0 = s_leg_start + (k / n_sub) * leg_ds
                ts1 = s_leg_start + ((k + 1) / n_sub) * leg_ds
                f0, f1 = k / n_sub, (k + 1) / n_sub
                xa = (self.x0 + f0 * (self.x1 - self.x0)) if east else (self.x1 - f0 * (self.x1 - self.x0))
                xb = (self.x0 + f1 * (self.x1 - self.x0)) if east else (self.x1 - f1 * (self.x1 - self.x0))
                raw_tiles.append({
                    "name": f"leg{leg}_t{k}",
                    "s0": ts0,
                    "s1": ts1,
                    "cx": 0.5 * (xa + xb),
                    "cy": yc,
                    "yaw_rad": 0.0,
                    "half_x": 0.5 * abs(xb - xa) + 1.30,
                    "half_y": 9.2,
                })

            pts.extend(leg_pts)
            s_acc = s_leg_end

            if leg < self.n_legs - 1:
                tcx = self.x1 if east else self.x0
                tcy = yc + self.R
                th_start = -0.5 * math.pi
                th_end = (0.5 * math.pi) if east else (-1.5 * math.pi)
                n_turn_pts = 180
                for th in np.linspace(th_start, th_end, n_turn_pts, endpoint=False):
                    pts.append((tcx + self.R * math.cos(th), tcy + self.R * math.sin(th)))
                turn_len = math.pi * self.R
                n_arc = 3
                for ak in range(n_arc):
                    a0 = th_start + (ak / n_arc) * (th_end - th_start)
                    a1 = th_start + ((ak + 1) / n_arc) * (th_end - th_start)
                    amid = 0.5 * (a0 + a1)
                    pa = np.array([tcx + self.R * math.cos(a0), tcy + self.R * math.sin(a0)])
                    pb = np.array([tcx + self.R * math.cos(a1), tcy + self.R * math.sin(a1)])
                    chord = pb - pa
                    cyaw = math.atan2(float(chord[1]), float(chord[0]))
                    sag = self.R * 0.5 * (1.0 - math.cos(abs(a1 - a0) * 0.5))
                    p_chord_mid = 0.5 * (pa + pb)
                    r_out = np.array([math.cos(amid), math.sin(amid)])
                    center_arc = p_chord_mid + sag * r_out
                    raw_tiles.append({
                        "name": f"turn{leg}_t{ak}",
                        "s0": s_acc + (ak / n_arc) * turn_len,
                        "s1": s_acc + ((ak + 1) / n_arc) * turn_len,
                        "cx": float(center_arc[0]),
                        "cy": float(center_arc[1]),
                        "yaw_rad": cyaw,
                        "half_x": 0.5 * float(np.linalg.norm(chord)) + 1.45,
                        "half_y": 11.4,
                    })
                s_acc += turn_len

        pts.append((self.x0, self.y0 + (self.n_legs - 1) * 2.0 * self.R))
        raw_xy = np.asarray(pts, dtype=np.float64)
        ds_raw = np.hypot(np.diff(raw_xy[:, 0]), np.diff(raw_xy[:, 1]))
        raw_s = np.concatenate([[0.0], np.cumsum(ds_raw)])
        self.s_total = float(raw_s[-1])

        # Uniform 0.5 m arc-length centerline table for fast O(1) projection.
        self.ds_step = 0.50
        n_uni = int(math.ceil(self.s_total / self.ds_step)) + 1
        self.s_tab = np.linspace(0.0, self.s_total, n_uni)
        self.xy_tab = np.column_stack([
            np.interp(self.s_tab, raw_s, raw_xy[:, 0]),
            np.interp(self.s_tab, raw_s, raw_xy[:, 1]),
        ])
        dxy = np.gradient(self.xy_tab, axis=0)
        mag = np.maximum(np.hypot(dxy[:, 0], dxy[:, 1]), 1e-9)
        self.t_tab = dxy / mag[:, None]
        self.n_tab = np.column_stack([-self.t_tab[:, 1], self.t_tab[:, 0]])

        # Precompute C1 elevation profile hitting BRIDGE_Z=39.50 across [1274, 1316] and +68.50 m summit.
        s_grid = self.s_tab
        g_raw = 0.0315 + 0.0085 * np.sin(s_grid / 95.0) + 0.0045 * np.cos(s_grid / 42.0)
        # Flat staging near start [0..8m] and flat gorge bridge span [1274..1316m].
        flat_start = _smoothstep(4.0, 14.0, s_grid)
        pre_bridge = 1.0 - _smoothstep(1262.0, 1274.0, s_grid)
        post_bridge = _smoothstep(1316.0, 1328.0, s_grid)
        flat_goal = 1.0 - _smoothstep(self.s_total - 14.0, self.s_total - 4.0, s_grid)
        g_raw = g_raw * flat_start * flat_goal

        g1 = np.where(s_grid < 1295.0, g_raw * pre_bridge, 0.0)
        z1 = np.concatenate([[0.0], np.cumsum(0.5 * (g1[:-1] + g1[1:]) * np.diff(s_grid))])
        scale1 = BRIDGE_Z / max(float(z1[np.searchsorted(s_grid, 1274.0)]), 1e-6)
        z1 = z1 * scale1

        g2 = np.where(s_grid > 1295.0, g_raw * post_bridge, 0.0)
        z2 = np.concatenate([[0.0], np.cumsum(0.5 * (g2[:-1] + g2[1:]) * np.diff(s_grid))])
        z2_end = float(z2[-1])
        scale2 = (68.50 - BRIDGE_Z) / max(z2_end, 1e-6)
        self.z_tab = np.where(s_grid <= 1295.0, z1, BRIDGE_Z + z2 * scale2)

        # Build coarse 12 m spatial cell bucket table -> nearest segment indices within <= 26 m.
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

        # Tile list with clean disjoint intervals (first/last extend slightly past 0 / s_total).
        self.tiles: list[TileSlice] = []
        n_tot = len(raw_tiles)
        for ti, rt in enumerate(raw_tiles):
            s0 = -10.0 if ti == 0 else float(rt["s0"])
            s1 = (self.s_total + 10.0) if ti == n_tot - 1 else float(rt["s1"])
            self.tiles.append(TileSlice(
                index=ti,
                name=rt["name"],
                s0=s0,
                s1=s1,
                cx=float(rt["cx"]),
                cy=float(rt["cy"]),
                yaw_rad=float(rt["yaw_rad"]),
                half_x=float(rt["half_x"]),
                half_y=float(rt["half_y"]),
            ))

        self.hazards = self._build_hazards()

    def _build_hazards(self) -> list[AlpineHazard]:
        defs: tuple[tuple[Any, ...], ...] = (
            ("H01", "松林积水泥坑", "puddle", 58.0, +0.45, (2.25, 1.32), (1.90, 1.12), 0.09, ()),
            ("H02", "冲沟真3D深坑", "pit", 168.0, -0.42, (1.38, 1.12), (1.14, 0.92), 0.48, ((-0.7, -0.55, 0.56, 0.7),)),
            ("H03", "一弯碎石散落带", "scree", 336.0, +0.45, (2.35, 1.28), (1.95, 1.05), 0.045, ((0.0, +0.45, 0.58, 0.6),)),
            ("H04", "岩崖崩落巨石阵", "rockfall", 475.0, +0.45, (2.30, 1.32), (1.85, 1.10), 0.02, ((-0.4, +0.20, 1.02, 0.4), (+0.8, +0.70, 0.80, 1.7), (-1.1, +0.10, 0.72, 2.5))),
            ("H05", "山泉渗流泥洼", "puddle", 615.0, -0.45, (2.40, 1.32), (2.00, 1.12), 0.09, ()),
            ("H06", "二弯滑坡碎石堆", "scree", 720.0, -0.42, (2.35, 1.28), (1.95, 1.06), 0.048, ((-0.2, -0.55, 0.62, 1.3), (+0.9, -0.25, 0.52, 2.2))),
            ("H07", "涵洞垮塌3D深坑", "pit", 900.0, +0.40, (1.38, 1.12), (1.14, 0.92), 0.49, ((+0.6, +0.55, 0.58, 1.4),)),
            ("H08", "三弯落石阻断段", "rockfall", 1105.0, +0.45, (2.25, 1.30), (1.80, 1.08), 0.02, ((-0.3, +0.25, 1.05, 0.8), (+1.0, +0.60, 0.78, 2.1))),
            ("H09", "峡桥水雾积水区", "puddle", 1365.0, -0.45, (2.25, 1.30), (1.90, 1.10), 0.09, ()),
            ("H10", "四弯塌方巨砾带", "rockfall", 1495.0, +0.42, (2.50, 1.32), (2.05, 1.10), 0.03, ((-0.6, +0.20, 1.08, 1.2), (+0.7, +0.72, 0.86, 2.4), (+1.4, +0.05, 0.74, 0.3))),
            ("H11", "高寒花岗碎砾坡", "scree", 1605.0, -0.45, (2.60, 1.30), (2.10, 1.08), 0.05, ((0.1, -0.50, 0.65, 0.8), (-1.1, -0.20, 0.54, 1.9))),
            ("H12", "滑塌真3D深陷坑", "pit", 1715.0, +0.40, (1.38, 1.12), (1.14, 0.92), 0.48, ((-0.6, +0.55, 0.58, 2.1),)),
            ("H13", "雪线融水泥泞潭", "puddle", 1925.0, -0.45, (2.45, 1.32), (2.05, 1.12), 0.09, ()),
            ("H14", "垭口落石融水带", "puddle", 2075.0, +0.45, (2.30, 1.30), (1.95, 1.08), 0.08, ((+0.3, +0.60, 0.84, 0.9), (-0.9, +0.05, 0.70, 2.0))),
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
        """Project arbitrary world points onto nearest alpine switchback centerline `(s, u, ds_tan, tx, ty)`."""
        xs = np.atleast_1d(np.asarray(x, dtype=np.float64))
        ys = np.atleast_1d(np.asarray(y, dtype=np.float64))
        n = len(xs)
        best_idx = np.zeros(n, dtype=np.int32)
        best_d2 = np.full(n, 1e18, dtype=np.float64)

        gxs = np.floor(xs / self.cell_size).astype(np.int32)
        gys = np.floor(ys / self.cell_size).astype(np.int32)
        order = np.argsort(gxs * 100003 + gys, kind="mergesort")
        keys_sorted = (gxs[order].astype(np.int64) << 32) | (gys[order].astype(np.int64) & 0xFFFFFFFF)
        cuts = np.flatnonzero(np.diff(keys_sorted)) + 1
        starts = np.concatenate([[0], cuts])
        ends = np.concatenate([cuts, [n]])

        for st, en in zip(starts, ends):
            sl = order[st:en]
            k = (int(gxs[sl[0]]), int(gys[sl[0]]))
            cands = self.cell_buckets.get(k)
            if cands is None:
                cands = np.arange(0, len(self.s_tab), 8, dtype=np.int32)
            dx = xs[sl, None] - self.xy_tab[cands, 0][None, :]
            dy = ys[sl, None] - self.xy_tab[cands, 1][None, :]
            d2 = dx * dx + dy * dy
            loc = np.argmin(d2, axis=1)
            best_idx[sl] = cands[loc]
            best_d2[sl] = d2[np.arange(len(sl)), loc]

        # Fine projection onto local segment tangent around nearest vertex.
        px = self.xy_tab[best_idx, 0]
        py = self.xy_tab[best_idx, 1]
        tx = self.t_tab[best_idx, 0]
        ty = self.t_tab[best_idx, 1]
        nx = self.n_tab[best_idx, 0]
        ny = self.n_tab[best_idx, 1]
        vx = xs - px
        vy = ys - py
        along = vx * tx + vy * ty
        s_out = np.clip(self.s_tab[best_idx] + along, -5.0, self.s_total + 5.0)
        u_out = vx * nx + vy * ny
        return s_out, u_out, np.sqrt(best_d2), tx, ty

    def eval_terrain(
        self,
        x: np.ndarray | float,
        y: np.ndarray | float,
        *,
        include_bridge_deck: bool = False,
    ) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """Evaluate exact alpine terrain elevation `(Z, channel_masks)` in one vectorized pass."""
        scalar = np.isscalar(x) and np.isscalar(y)
        xs = np.atleast_1d(np.asarray(x, dtype=np.float64)).ravel()
        ys = np.atleast_1d(np.asarray(y, dtype=np.float64)).ravel()

        s, u, _, tx, ty = self.project_xy_to_su(xs, ys)
        zr = np.asarray(self.z_road_at_s(s), dtype=np.float64)
        noise = np.asarray(_hash_noise_xy(xs, ys), dtype=np.float64)

        nx = -ty
        ny = tx
        # Smooth massif uphill normal sign: uphill climbs +Y and slightly inward toward X=195.
        up_proj = nx * (-0.0012 * (xs - 195.0)) + ny * 0.24
        up_sign = np.tanh(u * up_proj / 0.04)  # +1 uphill cut-bank, -1 downhill cliff

        abs_u = np.abs(u)
        in_road = 1.0 - _smoothstep(3.25, 3.65, abs_u)

        # Gentle natural road crown + subtle tire ruts (`|u| ~ 0.78 m`).
        rut = -0.014 * np.exp(-((abs_u - 0.78) ** 2) / 0.12) * in_road
        micro = 0.013 * noise * in_road

        # Banks outside flat drivable roadbed `|u| > 3.65 m` (+0.40 m margin beyond +/-3.25 m map walls).
        d_bank = np.maximum(0.0, abs_u - 3.65)
        uphill_h = (0.64 * (d_bank ** 1.06) + 0.45 * np.maximum(noise, 0.0) * _smoothstep(0.5, 4.0, d_bank)) * np.maximum(0.0, up_sign)
        down_h = (0.56 * (d_bank ** 1.08) - 0.30 * noise * _smoothstep(0.5, 4.0, d_bank)) * np.maximum(0.0, -up_sign)
        bank_z = uphill_h - down_h

        Z = zr + rut + micro + bank_z

        # Hazard carvings (`H01`..`H14`): shallow mud puddles (-0.09 m), 3D craters (-0.48 m), scree ripples.
        wet_halo = np.zeros_like(Z)
        pit_core = np.zeros_like(Z)
        scree_mask = np.zeros_like(Z)
        for hz in self.hazards:
            ds = s - hz.s_center
            du = u - hz.u_offset
            # Quick bounding gate keeps cost negligible across 500k points.
            gate = (np.abs(ds) < 4.5) & (np.abs(du) < 3.8)
            if not np.any(gate):
                continue
            ds_g = ds[gate]
            du_g = du[gate]
            hs, hu = hz.half_su
            nx_h = ds_g / hs
            ny_h = du_g / hu
            if hz.kind in ("puddle", "pit"):
                d_norm = np.hypot(nx_h / 1.04, ny_h / 1.00) / _puddle_lobe(np.arctan2(-ny_h, nx_h))
                if hz.kind == "puddle":
                    dip = 1.0 - _smoothstep(0.65, 1.02, d_norm)
                    Z[gate] -= hz.depth_m * dip
                    halo = (1.0 - _smoothstep(0.95, 1.20, d_norm))
                    wet_halo[gate] = np.maximum(wet_halo[gate], halo)
                else:
                    pm = 1.0 - _smoothstep(0.86, 0.96, d_norm)
                    rim = np.exp(-((d_norm - 1.04) ** 2) / 0.014) * 0.045
                    Z[gate] = Z[gate] - hz.depth_m * pm + rim
                    pit_core[gate] = np.maximum(pit_core[gate], 1.0 - _smoothstep(0.88, 1.08, d_norm))
                    wet_halo[gate] = np.maximum(wet_halo[gate], 0.72 * (1.0 - _smoothstep(0.94, 1.18, d_norm)))
            elif hz.kind == "scree":
                d_norm = np.hypot(nx_h, ny_h)
                env = 1.0 - _smoothstep(0.45, 1.02, d_norm)
                rip = 0.036 * np.sin(ds_g * 5.8) * np.cos(du_g * 4.8) - 0.035 * (1.0 - _smoothstep(0.0, 0.7, d_norm))
                Z[gate] += env * rip
                scree_mask[gate] = np.maximum(scree_mask[gate], env)
            elif hz.kind == "rockfall":
                d_norm = np.hypot(nx_h, ny_h)
                env = 1.0 - _smoothstep(0.55, 1.05, d_norm)
                scree_mask[gate] = np.maximum(scree_mask[gate], 0.72 * env)

        # Carve dramatic -16.5 m Glacial River Gorge strictly inside [181.8..214.2] (1.0 m under flush abutments).
        canyon_x = 1.0 - _smoothstep(10.2, 16.2, np.abs(xs - CANYON_CX))
        canyon_y = 1.0 - _smoothstep(12.0, 23.5, np.abs(ys - CANYON_CY))
        canyon_w = canyon_x * canyon_y
        if np.any(canyon_w > 1e-4):
            Z = Z * (1.0 - canyon_w) + (BRIDGE_Z - 16.5 + 0.55 * noise) * canyon_w

        if include_bridge_deck:
            on_deck = (xs >= BRIDGE_X0) & (xs <= BRIDGE_X1) & (np.abs(ys - BRIDGE_Y0) <= BRIDGE_HALF_W)
            Z = np.where(on_deck, BRIDGE_Z, Z)

        # Bridge approaches keep packed brown dirt right up to timber planks (`|x - 198| <= 15.8` is chasm).
        bridge_gap = (1.0 - _smoothstep(13.8, 15.8, np.abs(xs - CANYON_CX))) * (1.0 - _smoothstep(4.5, 11.5, np.abs(ys - CANYON_CY)))
        in_road_clean = in_road * (1.0 - bridge_gap)
        splat_r = in_road_clean
        splat_g = np.clip(np.maximum(scree_mask, _smoothstep(3.35, 4.55, abs_u) * np.maximum(0.25, up_sign)) + 0.9 * bridge_gap, 0.0, 1.0)
        splat_b = np.clip(wet_halo, 0.0, 1.0)
        det_r = np.clip(pit_core, 0.0, 1.0)
        # Keep roadside snowdrifts off driven gravel tracks (`|u| >= 2.85 m`) so road stays warm dirt_path!
        det_g = np.clip(_smoothstep(1760.0, 2080.0, s) * _smoothstep(2.85, 3.65, abs_u), 0.0, 0.88)
        det_b = np.clip(1.0 - 0.30 * np.exp(-((abs_u - 0.78) ** 2) / 0.10) * in_road_clean - 0.32 * pit_core, 0.40, 1.0)

        masks = {
            "s": s,
            "u": u,
            "splat_r": splat_r,
            "splat_g": splat_g,
            "splat_b": splat_b,
            "det_r": det_r,
            "det_g": det_g,
            "det_b": det_b,
            "canyon_w": canyon_w,
        }
        if scalar:
            return float(Z[0]), {k: float(v[0]) for k, v in masks.items()}
        out_shape = np.asarray(x).shape
        return Z.reshape(out_shape), {k: v.reshape(out_shape) for k, v in masks.items()}

    def z_at(self, x: float, y: float) -> float:
        z, _ = self.eval_terrain(x, y, include_bridge_deck=True)
        return float(z)

    def ground_at(self, x: float, y: float) -> float:
        z, _ = self.eval_terrain(x, y, include_bridge_deck=False)
        return float(z)


class AlpineField:
    """Adapter exposing `.z_at`, `.hazards`, `.start_xy`, `.goal_xy`, etc. cleanly across loops."""

    def __init__(self, route: AlpineRoute, scene_dir: Path, paths: dict[str, Path]) -> None:
        self.scene_id = "alpine_switchback_2km"
        self.title_cn = "2.2 km 复合盘山高原穿越"
        self.domain_id = 259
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
        self.nav_xlim = (0.0, 415.0)
        self.nav_ylim = (0.0, 380.0)
        self.max_speed_mps = 1.48
        self.timeout_s = 2500.0
        self.vlm_refresh_s = 22.0
        self.z_bounds = (-8.0, 85.0)

        self.xml_path: Path | None = None
        self.collider_points = np.zeros((0, 3), dtype=np.float32)
        self.blender_spec: dict[str, Any] = {}
        self.minimap_base_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.minimap_bounds = (-12.0, 405.0, -5.0, 375.0)
        self.map_albedo_rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        self.map_bounds = (-12.0, 405.0, -5.0, 375.0)

    def z_at(self, x: float, y: float) -> float:
        return self.route.z_at(x, y)

    def ground_at(self, x: float, y: float) -> float:
        return self.route.ground_at(x, y)


def _eval_backdrop_z(route: AlpineRoute, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Evaluate 3.1 km x 3.1 km alpine massif with +110..+390 m snow peaks and flush corridor stitch."""
    slope_z = 0.215 * (ys - 35.0) - 0.00018 * ((xs - 195.0) ** 2)
    ridge_north = 1.95 * np.maximum(0.0, ys - 420.0) ** 0.92
    ridge_east = 0.85 * np.maximum(0.0, xs - 510.0) ** 0.92
    ridge_west = 0.85 * np.maximum(0.0, -90.0 - xs) ** 0.92
    valley_south = -0.35 * np.maximum(0.0, -10.0 - ys) ** 0.85

    n1 = np.abs(np.sin(0.0042 * xs + 0.0031 * ys + 0.4))
    n2 = np.abs(np.cos(0.0095 * xs - 0.0072 * ys + 1.1))
    n3 = np.sin(0.022 * xs + 0.019 * ys) * np.cos(0.018 * ys - 0.015 * xs)
    peaks_detail = (n1 * 0.55 + n2 * 0.30 + 0.15 * n3) * (
        8.0 + 185.0 * _smoothstep(430.0, 1050.0, np.maximum(ys, np.maximum(xs - 150.0, 280.0 - xs)))
    )

    z = slope_z + ridge_north + ridge_east + ridge_west + valley_south + peaks_detail
    canyon_river_x = 198.0 + 38.0 * np.sin((ys - 215.0) / 140.0)
    in_canyon = (1.0 - _smoothstep(18.0, 56.0, np.abs(xs - canyon_river_x))) * (1.0 - _smoothstep(238.0, 290.0, ys))
    z -= (18.0 + 12.0 * _smoothstep(200.0, 0.0, ys)) * in_canyon

    # Smoothly tuck beneath road corridor (`d_road <= 9.5 m`) and stitch cleanly onto outer rim (`11..24 m`).
    box_m = (xs >= -15.0) & (xs <= 415.0) & (ys >= -15.0) & (ys <= 390.0)
    if np.any(box_m):
        bx_s = xs[box_m]
        by_s = ys[box_m]
        _, _, d_road, _, _ = route.project_xy_to_su(bx_s, by_s)
        z_cor_ref, _ = route.eval_terrain(bx_s, by_s, include_bridge_deck=False)
        z_stitch = z_cor_ref - 0.35 - 3.60 * (1.0 - _smoothstep(8.0, 10.6, d_road))
        w_cor = 1.0 - _smoothstep(10.8, 25.0, d_road)
        z[box_m] = z[box_m] * (1.0 - w_cor) + z_stitch * w_cor
    return z


def _write_bridge_and_river_objs(scene_dir: Path) -> dict[str, Path]:
    """Generate 3D timber-and-stone Gorge Bridge deck, piers, railings, cliff posts & glacial river OBJ meshes."""
    out: dict[str, Path] = {}
    bx0, bx1 = BRIDGE_X0 - 0.4, BRIDGE_X1 + 0.4
    by_mid = BRIDGE_Y0
    bw = BRIDGE_HALF_W

    def _write_boxes_obj(path: Path, boxes: list[tuple[float, float, float, float, float, float]]) -> None:
        verts: list[tuple[float, float, float]] = []
        norms: list[tuple[float, float, float]] = []
        uvs: list[tuple[float, float]] = []
        faces: list[tuple[int, int, int, int]] = []
        quad_defs = [
            ((0, 0, 1), ((-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1))),
            ((0, 0, -1), ((-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1))),
            ((0, 1, 0), ((-1, 1, -1), (-1, 1, 1), (1, 1, 1), (1, 1, -1))),
            ((0, -1, 0), ((1, -1, -1), (1, -1, 1), (-1, -1, 1), (-1, -1, -1))),
            ((1, 0, 0), ((1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1))),
            ((-1, 0, 0), ((-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1))),
        ]
        for cx, cy, cz, hx, hy, hz in boxes:
            for nvec, corners in quad_defs:
                base_v = len(verts) + 1
                norms.append(nvec)
                n_idx = len(norms)
                for ci, (sx, sy, sz) in enumerate(corners):
                    vx, vy, vz = cx + sx * hx, cy + sy * hy, cz + sz * hz
                    verts.append((vx, vy, vz))
                    uvs.append(((vx + vz) * 0.35, (vy + vz) * 0.35))
                faces.append((base_v, base_v + 1, base_v + 2, base_v + 3))
        lines = ["# Procedural timber/stone bridge components\n"]
        lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in verts)
        lines.extend(f"vt {u:.4f} {v:.4f}\n" for u, v in uvs)
        lines.extend(f"vn {nx:.1f} {ny:.1f} {nz:.1f}\n" for nx, ny, nz in norms)
        for fi, (a, b, c, d) in enumerate(faces):
            ni = fi + 1
            lines.append(f"f {a}/{a}/{ni} {b}/{b}/{ni} {c}/{c}/{ni} {d}/{d}/{ni}\n")
        path.write_text("".join(lines), encoding="utf-8")

    # 1) Timber bridge deck + cross-ties + railing posts & beams.
    timber_boxes: list[tuple[float, float, float, float, float, float]] = []
    # Main planked deck (40 transverse plank strips for visible joints!).
    n_planks = 56
    pxs = np.linspace(bx0, bx1, n_planks + 1)
    for i in range(n_planks):
        mx = 0.5 * (pxs[i] + pxs[i + 1])
        hx = 0.46 * (pxs[i + 1] - pxs[i])
        timber_boxes.append((mx, by_mid, BRIDGE_Z - 0.14, hx, bw, 0.14))
    # Heavy under-deck stringer beams.
    for sy_off in (-1.75, 0.0, +1.75):
        timber_boxes.append((0.5 * (bx0 + bx1), by_mid + sy_off, BRIDGE_Z - 0.46, 0.5 * (bx1 - bx0), 0.22, 0.22))
    # Bridge safety curbs, vertical posts & double side rails.
    for side in (-1.0, +1.0):
        ry = by_mid + side * (bw + 0.08)
        timber_boxes.append((0.5 * (bx0 + bx1), ry - side * 0.06, BRIDGE_Z + 0.12, 0.5 * (bx1 - bx0), 0.10, 0.12))
        timber_boxes.append((0.5 * (bx0 + bx1), ry, BRIDGE_Z + 0.56, 0.5 * (bx1 - bx0), 0.065, 0.055))
        timber_boxes.append((0.5 * (bx0 + bx1), ry, BRIDGE_Z + 0.94, 0.5 * (bx1 - bx0), 0.075, 0.06))
        for px in np.linspace(bx0 + 0.5, bx1 - 0.5, 13):
            timber_boxes.append((float(px), ry, BRIDGE_Z + 0.48, 0.09, 0.09, 0.52))
    timber_obj = scene_dir / "bridge_timber.obj"
    _write_boxes_obj(timber_obj, timber_boxes)
    out["bridge_timber"] = timber_obj

    # 2) Stone masonry piers & abutments descending cleanly into -16.5 m chasm.
    stone_boxes: list[tuple[float, float, float, float, float, float]] = [
        (bx0 + 0.5, by_mid, BRIDGE_Z - 8.5, 1.4, bw + 0.5, 8.5),
        (bx1 - 0.5, by_mid, BRIDGE_Z - 8.5, 1.4, bw + 0.5, 8.5),
        (190.5, by_mid, BRIDGE_Z - 9.2, 1.1, bw + 0.3, 8.9),
        (205.5, by_mid, BRIDGE_Z - 9.2, 1.1, bw + 0.3, 8.9),
    ]
    stone_obj = scene_dir / "bridge_masonry.obj"
    _write_boxes_obj(stone_obj, stone_boxes)
    out["bridge_masonry"] = stone_obj

    # 3) Glacial alpine river water sheet winding at z ~ 24.4 m under the gorge canyon.
    river_obj = scene_dir / "gorge_river_water.obj"
    r_verts, r_uvs, r_norms, r_faces = [], [], [], []
    ys_r = np.linspace(185.0, 248.0, 40)
    xs_rel = np.linspace(-13.5, 13.5, 18)
    for iy, yr in enumerate(ys_r):
        cx_r = CANYON_CX + 3.2 * math.sin((float(yr) - CANYON_CY) / 15.0)
        zr = BRIDGE_Z - 15.1 + 0.08 * math.sin(float(yr) * 0.25)
        for ix, xr in enumerate(xs_rel):
            r_verts.append((cx_r + float(xr), float(yr), zr))
            r_uvs.append((ix / 17.0, iy / 10.0))
            r_norms.append((0.0, 0.0, 1.0))
    for iy in range(len(ys_r) - 1):
        for ix in range(len(xs_rel) - 1):
            a = iy * len(xs_rel) + ix + 1
            b = a + 1
            c = (iy + 1) * len(xs_rel) + ix + 2
            d = c - 1
            r_faces.append((a, b, c))
            r_faces.append((a, c, d))
    rlines = ["# Gorge river sheet\n"]
    rlines.extend(f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y, z in r_verts)
    rlines.extend(f"vt {u:.4f} {v:.4f}\n" for u, v in r_uvs)
    rlines.extend(f"vn {nx:.1f} {ny:.1f} {nz:.1f}\n" for nx, ny, nz in r_norms)
    rlines.extend(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n" for a, b, c in r_faces)
    river_obj.write_text("".join(rlines), encoding="utf-8")
    out["gorge_river"] = river_obj
    return out


def _build_topdown_raster(route: AlpineRoute, field: AlpineField, width: int = 1024, height: int = 920) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    """Precompute an accurate 0.4 m/px top-down sunlit terrain raster for minimap & 2.2 km analysis figure."""
    x0, x1, y0, y1 = -12.0, 405.0, -5.0, 375.0
    xs = np.linspace(x0, x1, width)
    ys = np.linspace(y0, y1, height)
    XX, YY = np.meshgrid(xs, ys)
    Z, m = route.eval_terrain(XX, YY, include_bridge_deck=True)
    # Approximate normal lighting.
    dy_step = (y1 - y0) / (height - 1)
    dx_step = (x1 - x0) / (width - 1)
    gy, gx = np.gradient(Z, dy_step, dx_step)
    nx, ny, nz = -gx, -gy, np.ones_like(gx)
    inv_n = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-12)
    ndotl = np.clip((nx * (-0.52) + ny * (-0.42) + nz * 0.74) * inv_n, 0.0, 1.0)

    # Compose natural alpine palette (forest green -> granite scree -> dusty mountain switchback road -> snow -> turquoise river).
    alt = _smoothstep(18.0, 72.0, Z)
    forest = np.stack([52.0 + 38.0 * alt, 88.0 + 18.0 * alt, 44.0 + 32.0 * alt], axis=-1)
    rock_col = np.array([124.0, 120.0, 115.0])[None, None, :]
    road_col = np.array([154.0, 130.0, 102.0])[None, None, :]
    snow_col = np.array([225.0, 232.0, 240.0])[None, None, :]

    rgb = forest * (1.0 - m["splat_g"][:, :, None]) + rock_col * m["splat_g"][:, :, None]
    rgb = rgb * (1.0 - m["splat_r"][:, :, None]) + road_col * m["splat_r"][:, :, None]
    rgb = rgb * (1.0 - 0.75 * m["det_g"][:, :, None]) + snow_col * (0.75 * m["det_g"][:, :, None])
    # Highlight gorge canyon & glacial river.
    river_band = m["canyon_w"] * (1.0 - _smoothstep(6.0, 11.0, np.abs(XX - CANYON_CX)))
    rgb = rgb * (1.0 - 0.75 * river_band[:, :, None]) + np.array([42.0, 126.0, 150.0])[None, None, :] * (0.75 * river_band[:, :, None])
    # Mark bridge deck clearly in warm timber.
    on_br = (XX >= BRIDGE_X0) & (XX <= BRIDGE_X1) & (np.abs(YY - BRIDGE_Y0) <= BRIDGE_HALF_W)
    rgb = np.where(on_br[:, :, None], np.array([168.0, 124.0, 78.0])[None, None, :], rgb)
    # Wetness & pit markers.
    rgb = rgb * (1.0 - 0.45 * m["splat_b"][:, :, None]) + np.array([48.0, 86.0, 118.0])[None, None, :] * (0.45 * m["splat_b"][:, :, None])
    rgb = rgb * (1.0 - 0.70 * m["det_r"][:, :, None]) + np.array([62.0, 44.0, 34.0])[None, None, :] * (0.70 * m["det_r"][:, :, None])

    light = 0.56 + 0.54 * ndotl
    shaded = np.clip(np.rint(rgb * light[:, :, None]), 0, 255).astype(np.uint8)
    # Flip Y so row 0 is North (+Y_max) ready for image display/PIL/CV2.
    return shaded[::-1, :, :].copy(), (x0, x1, y0, y1)


def _build_minimap_from_raster(
    raster_rgb: np.ndarray,
    bounds: tuple[float, float, float, float],
    field: AlpineField,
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

    cv2.polylines(bgr, [_w2px(field.trail_ref_xy)], False, (230, 230, 230), 1, cv2.LINE_AA)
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


def build_alpine_2km_field(scene_dir: Path, paths: dict[str, Path]) -> AlpineField:
    """Build synchronized 45-tile MuJoCo XML, Blender corridor/backdrop `.npz`, water/bridge OBJs, and props."""
    scene_dir.mkdir(parents=True, exist_ok=True)
    hf_dir = scene_dir / "hfields"
    hf_dir.mkdir(parents=True, exist_ok=True)

    route = AlpineRoute()
    field = AlpineField(route, scene_dir, paths)

    # Uniform mountain trail & granite rock textures baked onto `<hfield>` tiles for fast MuJoCo preview & physics.
    tex_road = paths["rocky_trail"]
    tex_mtn = paths["mountainside"]

    root, asset, wb = _make_outdoor_root(
        scene_dir,
        sky_rgb1="0.34 0.58 0.88",
        sky_rgb2="0.88 0.94 1.00",
        haze_rgba="0.68 0.79 0.90 1",
        sun_pos="180 -90 220",
        sun_dir="-0.42 0.25 -0.82",
        skybox_png=paths["skybox_meadow"],
        fogstart="120",
        fogend="1400",
    )
    # Increase MuJoCo arena size memory cleanly for 45 tiles + boulders + robot.
    for el in root.findall("size"):
        el.set("memory", "512M")
    for el in root.findall("statistic"):
        el.set("center", "195 185 35")
        el.set("extent", "350")

    ET.SubElement(asset, "texture", {"name": "tex_hf_mtn", "type": "2d", "file": str(tex_road.resolve())})
    ET.SubElement(asset, "material", {"name": "mat_hf_mtn", "texture": "tex_hf_mtn", "texrepeat": "8 3", "shininess": "0.08", "specular": "0.06"})
    ET.SubElement(asset, "mesh", {"name": "mesh_boulder_med", "file": str(paths["boulder_med_obj"].resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_boulder_med", "type": "2d", "file": str(paths["rock_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_boulder_med", "texture": "tex_boulder_med", "shininess": "0.10", "specular": "0.08"})
    ET.SubElement(asset, "mesh", {"name": "mesh_scree_slab", "file": str(paths["scree_slab_obj"].resolve())})
    ET.SubElement(asset, "texture", {"name": "tex_water_mtn", "type": "2d", "file": str(paths["water_mountain_tex"].resolve())})
    ET.SubElement(asset, "material", {"name": "mat_water_mtn", "texture": "tex_water_mtn", "shininess": "0.95", "specular": "0.85", "reflectance": "0.48"})

    # 1) Compile 45 aligned overlapping `<hfield>` tiles with 0.000 m seam error.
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

        Z_eval, masks = route.eval_terrain(WX, WY, include_bridge_deck=False)
        s_tile = masks["s"]
        d_out = np.maximum(0.0, np.maximum(tile.s0 - s_tile, s_tile - tile.s1))
        # Tuck tile edges cleanly below adjoining tile (`0.0 m` inside `[s0, s1]`, smoothly dips `-0.015..-0.10 m` past seam).
        Z_tile = np.where(d_out > 0.0, Z_eval - 0.015 - 0.085 * _smoothstep(0.0, 0.90, d_out), Z_eval)

        z_min = float(Z_tile.min())
        z_max = float(Z_tile.max())
        elev = max(z_max - z_min, 0.25)
        Z_norm = ((Z_tile - z_min) / elev).astype("<f4")
        bin_p = hf_dir / f"hf_{tile.name}.bin"
        bin_p.write_bytes(struct.pack("<ii", nrow, ncol) + Z_norm.tobytes())

        hf_name = f"hf_{tile.name}"
        ET.SubElement(asset, "hfield", {
            "name": hf_name,
            "file": str(bin_p.resolve()),
            "content_type": "image/vnd.mujoco.hfield",
            "size": f"{tile.half_x:.4f} {tile.half_y:.4f} {elev:.6f} 1.5",
        })
        ET.SubElement(wb, "geom", {
            "name": f"geom_{hf_name}",
            "type": "hfield",
            "hfield": hf_name,
            "pos": f"{tile.cx:.4f} {tile.cy:.4f} {z_min:.6f}",
            "euler": f"0 0 {tile.yaw_rad:.6f}",
            "material": "mat_hf_mtn",
            "group": "1",
            "contype": "1",
            "conaffinity": "1",
            "condim": "3",
            "friction": "1.0 0.02 0.001",
        })

    # 2) Physical Gorge Bridge deck + safety guardrails (`group="1"` collision geoms).
    br_len = BRIDGE_X1 - BRIDGE_X0
    ET.SubElement(wb, "geom", {
        "name": "gorge_bridge_deck",
        "type": "box",
        "size": f"{0.5 * br_len:.4f} {BRIDGE_HALF_W:.4f} 0.2200",
        "pos": f"{0.5 * (BRIDGE_X0 + BRIDGE_X1):.4f} {BRIDGE_Y0:.4f} {BRIDGE_Z - 0.22:.4f}",
        "rgba": "0.34 0.23 0.14 1",
        "group": "1",
        "contype": "1",
        "conaffinity": "1",
        "condim": "3",
        "friction": "1.0 0.02 0.001",
    })
    for side_idx, sy in enumerate((BRIDGE_Y0 - BRIDGE_HALF_W - 0.09, BRIDGE_Y0 + BRIDGE_HALF_W + 0.09)):
        ET.SubElement(wb, "geom", {
            "name": f"gorge_bridge_rail_{side_idx}",
            "type": "box",
            "size": f"{0.5 * br_len:.4f} 0.09 0.48",
            "pos": f"{0.5 * (BRIDGE_X0 + BRIDGE_X1):.4f} {sy:.4f} {BRIDGE_Z + 0.48:.4f}",
            "rgba": "0.38 0.26 0.16 1",
            "group": "1",
            "contype": "1",
            "conaffinity": "1",
        })

    # 3) Physical Rockfall Boulders (`group="1"`) + Same-Source PCD Cylinders (`H04, H08, H10, H14`).
    collider_pts: list[np.ndarray] = []
    bl_props: list[dict[str, Any]] = []
    for hz in route.hazards:
        if not hz.boulder_specs:
            continue
        px, py, tx, ty, nx, ny = route.pose_at_s(hz.s_center)
        for bi, (ds_b, du_b, sc_b, yaw_b) in enumerate(hz.boulder_specs):
            bx = hz.center_xy[0] + ds_b * tx + du_b * nx
            by = hz.center_xy[1] + ds_b * ty + du_b * ny
            bz = route.ground_at(bx, by) - 0.05
            ET.SubElement(wb, "geom", {
                "name": f"boulder_{hz.zone_id}_{bi}",
                "type": "mesh",
                "mesh": "mesh_boulder_med",
                "material": "mat_boulder_med",
                "pos": f"{bx:.3f} {by:.3f} {bz:.3f}",
                "euler": f"0 0 {yaw_b:.3f}",
                "group": "1",
                "contype": "1",
                "conaffinity": "1",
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

    # Bridge guardrail collision points in same-source `map.pcd` so global planner never steps off bridge.
    for x_r in np.arange(BRIDGE_X0, BRIDGE_X1 + 1e-6, 0.25):
        for sy in (BRIDGE_Y0 - BRIDGE_HALF_W - 0.08, BRIDGE_Y0 + BRIDGE_HALF_W + 0.08):
            for wz in np.arange(BRIDGE_Z, BRIDGE_Z + 1.0, 0.22):
                collider_pts.append(np.array([[float(x_r), float(sy), float(wz)]], dtype=np.float32))

    # 4) Water patch `.obj` meshes for puddle zones & deep crater rainwater pools.
    water_objs: list[str] = []
    for wi, hz in enumerate(route.hazards):
        if hz.kind not in ("puddle", "pit"):
            continue
        wobj = scene_dir / f"water_{hz.zone_id}.obj"
        # `_write_water_patch_obj` builds world-axis aligned oval; write rotated road-aligned puddle sheet.
        _write_rotated_puddle_water_obj(wobj, route, hz)
        water_objs.append(str(wobj.resolve()))
        ET.SubElement(asset, "mesh", {"name": f"mesh_water_{hz.zone_id}", "file": str(wobj.resolve())})
        ET.SubElement(wb, "geom", {
            "name": f"water_{hz.zone_id}",
            "type": "mesh",
            "mesh": f"mesh_water_{hz.zone_id}",
            "material": "mat_water_mtn",
            "group": "2",
            "contype": "0",
            "conaffinity": "0",
        })

    field.collider_points = np.vstack(collider_pts) if collider_pts else np.zeros((0, 3), dtype=np.float32)
    out_xml = scene_dir / "scene_alpine_2km.xml"
    ET.ElementTree(root).write(out_xml, encoding="utf-8", xml_declaration=True)
    field.xml_path = out_xml

    # 5) Export high-res Blender corridor `.npz`, 3.4 km macro massif `.npz`, bridge/river OBJs & trees/scatter!
    corridor_npz, backdrop_npz, scatter_dict, tree_list, extra_meshes = _build_blender_alpine_assets(
        scene_dir, route, paths
    )
    field.blender_spec = {
        **_common_blender_pbr_paths(paths),
        "scene_id": field.scene_id,
        "terrain_mode": "alpine_multi",
        "corridor_npz": str(corridor_npz.resolve()),
        "backdrop_npz": str(backdrop_npz.resolve()),
        "x_min": -12.0,
        "x_max": 405.0,
        "y_min": -5.0,
        "y_max": 375.0,
        "clip_end": 5500.0,
        "hdri_exr_path": str(paths["meadow_exr"].resolve()),
        "hdri_rot_deg": 42.0,
        "hdri_strength": 1.15,
        "sun_energy": 3.1,
        "exposure": -0.18,
        "sun_dir": [-0.42, 0.25, -0.82],
        "normal_strength": 0.72,
        "layers": {
            "base": {"diff": str(paths["grass_diff"].resolve()), "nor": str(paths["grass_nor"].resolve()), "rough": str(paths["grass_rough"].resolve()), "tile_m": 5.2, "tint": [0.58, 0.86, 0.44]},
            "path": {"diff": str(paths["rocky_trail_diff"].resolve()), "nor": str(paths["rocky_trail_nor"].resolve()), "rough": str(paths["rocky_trail_rough"].resolve()), "tile_m": 3.8, "sat": 0.15, "val": 1.15, "tint": [0.82, 0.56, 0.33]},
            "rock": {"diff": str(paths["mountainside_diff"].resolve()), "nor": str(paths["mountainside_nor"].resolve()), "arm": str(paths["mountainside_arm"].resolve()), "tile_m": 6.8, "tint": [0.92, 0.92, 0.94]},
            "snow_z": 168.0,
        },
        "backdrop_layers": {
            "forest": {"diff": str(paths["grass_diff"].resolve()), "nor": str(paths["grass_nor"].resolve()), "rough": str(paths["grass_rough"].resolve()), "tile_m": 22.0, "tint": [0.44, 0.68, 0.38]},
            "cliff": {"diff": str(paths["mountainside_diff"].resolve()), "nor": str(paths["mountainside_nor"].resolve()), "arm": str(paths["mountainside_arm"].resolve()), "tile_m": 26.0, "tint": [0.88, 0.88, 0.90]},
        },
        "water_meshes": water_objs,
        "water_cfg": {"base_color": [0.024, 0.034, 0.044], "roughness": 0.016, "transmission": 0.10, "ior": 1.35, "specular": 0.85, "bump": 0.012},
        "extra_meshes": extra_meshes,
        "trees": tree_list,
        "props": bl_props,
        "scree_slab_obj": str(paths["scree_slab_obj"].resolve()),
        "boxes": [],
        "benches": [],
        "scatter": scatter_dict,
    }

    # Pre-render 2.2 km top-down relief raster for minimap & final multi-zone analysis map.
    raster_rgb, r_bounds = _build_topdown_raster(route, field)
    field.map_albedo_rgb = raster_rgb
    field.map_bounds = r_bounds
    field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(raster_rgb, r_bounds, field, None)
    return field


def _write_rotated_puddle_water_obj(out_obj: Path, route: AlpineRoute, hz: AlpineHazard) -> None:
    """Write contoured water sheet aligned with the mountain road frame tangent."""
    out_obj.parent.mkdir(parents=True, exist_ok=True)
    cx, cy = hz.center_xy
    hs, hu = hz.half_su
    ct, st = math.cos(hz.yaw_rad), math.sin(hz.yaw_rad)
    # Sample surrounding rim elevation excluding inner crater.
    rim_zs = []
    for ds_r, du_r in ((-1.12 * hs, 0.0), (1.12 * hs, 0.0), (0.0, -1.12 * hu), (0.0, 1.12 * hu)):
        rim_zs.append(route.ground_at(cx + ct * ds_r - st * du_r, cy + st * ds_r + ct * du_r))
    is_pit = hz.kind == "pit"
    z_c = 0.25 * sum(rim_zs) - (0.34 if is_pit else 0.014)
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


def _build_blender_alpine_assets(
    scene_dir: Path,
    route: AlpineRoute,
    paths: dict[str, Path],
) -> tuple[Path, Path, dict[str, list[list[float]]], list[dict[str, Any]], list[dict[str, Any]]]:
    """Export adaptive-resolution road corridor `.npz`, 3.4 km backdrop `.npz`, foliage, scatter & bridge/river."""
    # 1) Adaptive arc-length samples (`0.32 m` across hazards/craters/bridge, `1.15 m` along straights).
    s_pts: list[float] = []
    s_cur = -4.0
    while s_cur <= route.s_total + 4.0:
        s_pts.append(s_cur)
        near_feat = any(abs(s_cur - hz.s_center) <= 7.0 for hz in route.hazards) or (1272.0 <= s_cur <= 1320.0)
        s_cur += 0.34 if near_feat else 1.15
    s_arr = np.asarray(s_pts, dtype=np.float64)
    u_arr = np.array([
        -11.0, -9.2, -7.4, -5.6, -4.4, -3.65, -3.25, -2.85, -2.45, -2.05, -1.70, -1.35, -1.00,
        -0.75, -0.48, -0.24, 0.0, 0.24, 0.48, 0.75, 1.00, 1.35, 1.70, 2.05, 2.45,
        2.85, 3.25, 3.65, 4.4, 5.6, 7.4, 9.2, 11.0,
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
    Z_cor, m_cor = route.eval_terrain(WX.ravel(), WY.ravel(), include_bridge_deck=False)
    Z_cor = Z_cor.reshape(nr, nc)

    verts = np.column_stack([WX.ravel(), WY.ravel(), Z_cor.ravel()]).astype(np.float32)
    idx_grid = np.arange(nr * nc, dtype=np.int32).reshape(nr, nc)
    f0 = idx_grid[:-1, :-1].ravel()
    f1 = idx_grid[:-1, 1:].ravel()
    f2 = idx_grid[1:, 1:].ravel()
    f3 = idx_grid[1:, :-1].ravel()
    faces = np.column_stack([f0, f1, f2, f3]).astype(np.int32)

    splat_rgba = np.column_stack([
        m_cor["splat_r"], m_cor["splat_g"], m_cor["splat_b"], np.ones(nr * nc),
    ]).astype(np.float32)
    detail_rgba = np.column_stack([
        m_cor["det_r"], m_cor["det_g"], m_cor["det_b"], np.ones(nr * nc),
    ]).astype(np.float32)
    corridor_npz = scene_dir / "alpine_corridor.npz"
    np.savez(corridor_npz, verts=verts, faces=faces, splat_rgba=splat_rgba, detail_rgba=detail_rgba)

    # 2) 3.1 km x 3.1 km Macro Backdrop Mountain Massif `.npz` (dense 4.8 m resolution around switchbacks).
    bx_left = 0.0 - 1350.0 * (np.linspace(1.0, 0.0, 66, endpoint=False) ** 2.1)
    bx_mid = np.linspace(0.0, 405.0, 85)
    bx_right = 405.0 + 1350.0 * (np.linspace(0.0, 1.0, 67)[1:] ** 2.1)
    bxs = np.concatenate([bx_left, bx_mid, bx_right])

    by_south = 0.0 - 1250.0 * (np.linspace(1.0, 0.0, 66, endpoint=False) ** 2.1)
    by_mid = np.linspace(0.0, 375.0, 80)
    by_north = 375.0 + 1475.0 * (np.linspace(0.0, 1.0, 72)[1:] ** 2.1)
    bys = np.concatenate([by_south, by_mid, by_north])

    BXX, BYY = np.meshgrid(bxs, bys)
    nr_b, nc_b = BXX.shape
    BZZ = _eval_backdrop_z(route, BXX, BYY)
    b_verts = np.column_stack([BXX.ravel(), BYY.ravel(), BZZ.ravel()]).astype(np.float32)
    b_idx = np.arange(nr_b * nc_b, dtype=np.int32).reshape(nr_b, nc_b)
    b_faces = np.column_stack([
        b_idx[:-1, :-1].ravel(), b_idx[:-1, 1:].ravel(), b_idx[1:, 1:].ravel(), b_idx[1:, :-1].ravel(),
    ]).astype(np.int32)
    backdrop_npz = scene_dir / "alpine_backdrop.npz"
    np.savez(backdrop_npz, verts=b_verts, faces=b_faces)

    # 3) Bridge deck, stone abutments, glacial river & timber guardrails.
    bridge_objs = _write_bridge_and_river_objs(scene_dir)
    extra_meshes = [
        {"obj": str(bridge_objs["bridge_timber"].resolve()), "mat": "timber", "shadow": True},
        {"obj": str(bridge_objs["bridge_masonry"].resolve()), "mat": "masonry", "shadow": True},
        {"obj": str(bridge_objs["gorge_river"].resolve()), "mat": "river_water", "shadow": False},
    ]

    # 4) Rich instanced conifer forest, shrubs, alpine grass tufts, and roadside scree stones.
    rng = np.random.default_rng(2026)
    trees: list[dict[str, Any]] = []
    # Dense forested flanks along switchbacks (thinning above treeline s > 1650 m!).
    for _ in range(950):
        st_tree = float(rng.uniform(0.0, route.s_total + 40.0))
        treeline_prob = max(0.08, 1.0 - max(0.0, st_tree - 1550.0) / 700.0)
        if rng.random() > treeline_prob:
            continue
        side = -1.0 if rng.random() < 0.62 else 1.0  # more lush trees down downhill slopes
        u_tree = side * float(rng.uniform(5.8, 22.0))
        px_t, py_t, _, _, nx_t, ny_t = route.pose_at_s(min(max(st_tree, 0.0), route.s_total))
        tx = px_t + u_tree * nx_t
        ty = py_t + u_tree * ny_t
        # Keep trees off canyon chasm and adjacent road legs (`|u_nearest| >= 5.2 m`).
        if abs(tx - CANYON_CX) < 19.0 and abs(ty - CANYON_CY) < 25.0:
            continue
        _, u_near, _, _, _ = route.project_xy_to_su(tx, ty)
        if abs(float(u_near[0])) < 5.0:
            continue
        tz = route.ground_at(tx, ty) - 0.12
        r_pick = rng.random()
        if st_tree > 1200.0:
            kind = "tree_pine" if r_pick < 0.72 else "shrub"
        else:
            kind = "tree_pine" if r_pick < 0.62 else ("tree_airy" if r_pick < 0.82 else "shrub")
        trees.append({
            "kind": kind,
            "pos": [tx, ty, tz],
            "yaw": float(rng.uniform(0.0, 2.0 * math.pi)),
            "scale": float(rng.uniform(0.95, 1.65)),
        })

    grass_xyz: list[list[float]] = []
    for _ in range(1800):
        sg = float(rng.uniform(0.0, min(1950.0, route.s_total)))
        side = -1.0 if rng.random() < 0.5 else 1.0
        ug = side * float(rng.uniform(3.15, 6.2))
        px_g, py_g, _, _, nx_g, ny_g = route.pose_at_s(sg)
        gx, gy = px_g + ug * nx_g, py_g + ug * ny_g
        if BRIDGE_S0 - 3.0 <= sg <= BRIDGE_S1 + 3.0:
            continue
        grass_xyz.append([gx, gy, route.ground_at(gx, gy)])

    scree_xyz: list[list[float]] = []
    # Dense scattered alpine granite stones near scree zones & rocky bends + outer shoulders.
    for hz in route.hazards:
        if hz.kind in ("scree", "rockfall"):
            px_h, py_h, txh, tyh, nxh, nyh = route.pose_at_s(hz.s_center)
            for _ in range(28):
                ds_r = float(rng.uniform(-hz.half_su[0] * 1.1, hz.half_su[0] * 1.1))
                du_r = hz.u_offset + float(rng.uniform(-hz.half_su[1] * 1.05, hz.half_su[1] * 1.05))
                rx = px_h + ds_r * txh + du_r * nxh
                ry = py_h + ds_r * tyh + du_r * nyh
                scree_xyz.append([rx, ry, route.ground_at(rx, ry)])
    for _ in range(700):
        ss_r = float(rng.uniform(350.0, route.s_total))
        side = 1.0 if rng.random() < 0.55 else -1.0
        us_r = side * float(rng.uniform(3.10, 5.20))
        px_r, py_r, _, _, nx_r, ny_r = route.pose_at_s(ss_r)
        rx, ry = px_r + us_r * nx_r, py_r + us_r * ny_r
        if BRIDGE_S0 - 4.0 <= ss_r <= BRIDGE_S1 + 4.0:
            continue
        scree_xyz.append([rx, ry, route.ground_at(rx, ry)])

    return corridor_npz, backdrop_npz, {"grass_xyz": grass_xyz, "scree_xyz": scree_xyz}, trees, extra_meshes


def _corridor_half_w(s_vals: np.ndarray) -> np.ndarray:
    """Drivable map corridor half-width: 3.25 m on road (inside 3.65 m flat bed), 2.22 m across bridge."""
    bridge_win = _smoothstep(BRIDGE_S0 - 10.0, BRIDGE_S0 - 1.0, s_vals) * (1.0 - _smoothstep(BRIDGE_S1 + 1.0, BRIDGE_S1 + 10.0, s_vals))
    return 3.25 - (3.25 - (BRIDGE_HALF_W + 0.02)) * bridge_win


def _prepare_native_map(field: AlpineField, case_dir: Path) -> tuple[Path, Path, dict[tuple[int, int], np.ndarray]]:
    """Sample exact same-source 2.2 km mountain corridor into `map.pcd` + `lingtu-mapctl.exe` `.nav/`."""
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
    PZ, _ = route.eval_terrain(PX.ravel(), PY.ravel(), include_bridge_deck=True)
    PZ = PZ.reshape(nr, nc)

    # Keep only ground/deck points strictly inside corridor half-width `w_corridor(s)`.
    w_row = _corridor_half_w(s_samp)
    keep = np.abs(us[None, :]) <= (w_row[:, None] + 0.02)
    # Carve true 3D negative-obstacle voids for deep washout pits (`H02, H07, H12`) so OctoPlanner stays clear of cliff rims.
    for hz in route.hazards:
        if hz.kind != "pit":
            continue
        ds_m = s_samp[:, None] - hz.s_center
        du_m = us[None, :] - hz.u_offset
        hs, hu = hz.half_su
        nx_h = ds_m / hs
        ny_h = du_m / hu
        d_pit = np.hypot(nx_h / 1.04, ny_h / 1.00) / _puddle_lobe(np.arctan2(-ny_h, nx_h))
        keep &= (d_pit >= 1.22)

    ground_pts = np.column_stack([
        PX[keep].astype(np.float32),
        PY[keep].astype(np.float32),
        PZ[keep].astype(np.float32),
    ])

    # Corridor wall ring strictly inside flat roadbed shoulder (`w_corridor(s)` <= 3.25 m vs 3.65 m flat bed).
    s_wall = np.arange(0.0, route.s_total + 1e-6, 0.30)
    w_px = np.interp(s_wall, route.s_tab, route.xy_tab[:, 0])
    w_py = np.interp(s_wall, route.s_tab, route.xy_tab[:, 1])
    w_nx = np.interp(s_wall, route.s_tab, route.n_tab[:, 0])
    w_ny = np.interp(s_wall, route.s_tab, route.n_tab[:, 1])
    w_nm = np.maximum(np.hypot(w_nx, w_ny), 1e-6)
    w_nx /= w_nm
    w_ny /= w_nm
    w_wall = _corridor_half_w(s_wall)
    wz = np.asarray(route.z_road_at_s(s_wall), dtype=np.float32)
    wall_list: list[np.ndarray] = []
    for sign in (-1.0, 1.0):
        wx = w_px + sign * w_wall * w_nx
        wy = w_py + sign * w_wall * w_ny
        for dz in np.arange(0.15, 1.50, 0.25):
            wall_list.append(np.column_stack([wx.astype(np.float32), wy.astype(np.float32), (wz + dz).astype(np.float32)]))

    parts = [ground_pts, *wall_list]
    if len(field.collider_points) > 0:
        parts.append(field.collider_points)
    all_pts = np.vstack(parts).astype(np.float32)

    _write_binary_pcd(map_pcd, all_pts)
    cmd = [
        str(MAPCTL_EXE),
        "build",
        map_id,
        "--map-root", str(map_root),
        "--resolution", "0.25",
        "--support-dilation-cells", "0",
        "--free-layers-above", "3",
        "--free-dilation-cells", "1",
        "--frame", "map",
        "--source-profile", "alpine_2km",
        "--data-source", "mujoco",
        "--slam-source", "none",
        "--localization-source", "mujoco_ground_truth_pose",
        "--mapping-source", "alpine_2km_expedition",
    ]
    res = subprocess.run(cmd, cwd=WT_ROOT, capture_output=True, text=True, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"lingtu-mapctl build failed for {map_id}: {res.stdout}\n{res.stderr}")
    print(f"[map] compiled {len(all_pts):,} pts -> {map_pcd.name} ({time.perf_counter() - t0:.2f}s)", flush=True)

    # Spatial 10 m grid buckets for O(1) live LiDAR local slice lookup.
    buckets: dict[tuple[int, int], list[np.ndarray]] = {}
    gxs = np.floor(all_pts[:, 0] / 10.0).astype(np.int32)
    gys = np.floor(all_pts[:, 1] / 10.0).astype(np.int32)
    keys = gxs.astype(np.int64) * 100003 + gys.astype(np.int64)
    order = np.argsort(keys, kind="mergesort")
    sk = keys[order]
    cuts = np.flatnonzero(np.diff(sk)) + 1
    starts = np.concatenate([[0], cuts])
    ends = np.concatenate([cuts, [len(all_pts)]])
    cloud_buckets: dict[tuple[int, int], np.ndarray] = {}
    for st, en in zip(starts, ends):
        idx0 = order[st]
        cloud_buckets[(int(gxs[idx0]), int(gys[idx0]))] = all_pts[order[st:en]]

    return map_root, map_pcd, cloud_buckets


def _slice_local_cloud(buckets: dict[tuple[int, int], np.ndarray], x: float, y: float, radius_m: float = 8.5, max_pts: int = 2000) -> np.ndarray:
    gx = int(math.floor(x / 10.0))
    gy = int(math.floor(y / 10.0))
    chunks = [buckets[(gx + ox, gy + oy)] for ox in (-1, 0, 1) for oy in (-1, 0, 1) if (gx + ox, gy + oy) in buckets]
    if not chunks:
        return np.zeros((0, 3), dtype=np.float32)
    cand = np.vstack(chunks) if len(chunks) > 1 else chunks[0]
    dx = cand[:, 0] - float(x)
    dy = cand[:, 1] - float(y)
    local = cand[(dx * dx + dy * dy) <= (radius_m * radius_m)]
    if len(local) > max_pts:
        local = local[:: max(1, len(local) // max_pts)][:max_pts]
    return local


def _merge_alpine_hazards(vlm_labels: dict[str, dict[str, float]]) -> dict[str, dict[str, float]]:
    """Retain core alpine ground hazard detectors & dirt_path while incorporating live biome labels."""
    merged = {str(k): dict(v) for k, v in vlm_labels.items()}
    if "dirt_path" not in merged:
        merged["dirt_path"] = {"risk": 0.05, "steppable": 1.0, "preferred_area": 1.0}
    for h_key in ("water_puddle", "pothole", "rock"):
        if h_key not in merged:
            merged[h_key] = {"risk": 1.0, "steppable": 0.0, "preferred_area": 0.0}
    return merged


def _create_alpine_engine(
    field: AlpineField,
    *,
    start_s: float | None = None,
    max_linear_vel: float = 2.2,
    pitch_deg: float = 7.0,
) -> MuJoCoEngine:
    assert field.xml_path is not None
    s_init = field.start_s if start_s is None else float(start_s)
    sx, sy, tx0, ty0, _, _ = field.route.pose_at_s(s_init)
    yaw0 = math.atan2(ty0, tx0)
    z0 = field.z_at(sx, sy)
    cfg = RobotConfig.default_thunder_v4()
    cfg.max_linear_vel = float(max_linear_vel)
    cfg.init_position = [sx, sy, z0 + 0.56]
    cfg.init_orientation_wxyz = [math.cos(0.5 * yaw0), 0.0, 0.0, math.sin(0.5 * yaw0)]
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


def _process_alpine_rgbd(
    pipe: SurfaceTerrainPipeline,
    rgb: np.ndarray,
    depth: np.ndarray,
    K: np.ndarray,
    c2w: np.ndarray,
    field: AlpineField,
    *,
    stride: int = 4,
    min_depth: float = 0.45,
    max_depth: float = 10.5,
    weight: int = 220,
) -> tuple[SurfaceSanResult, list[TerrainSample]]:
    d_clean = np.where(np.isfinite(depth) & (depth > 0.05), depth, 0.0).astype(np.float32)
    dx = np.abs(np.diff(d_clean, axis=1, prepend=d_clean[:, :1]))
    dy = np.abs(np.diff(d_clean, axis=0, prepend=d_clean[:1, :]))
    rel_lim_x = np.maximum(0.18, 0.06 * d_clean)
    rel_lim_y = np.maximum(0.24, 0.12 * d_clean)
    edge_mask = ((dx > rel_lim_x) | (dy > rel_lim_y) | (d_clean <= 0.0)).astype(np.uint8)
    dilated = cv2.dilate(edge_mask, np.ones((5, 5), np.uint8)) > 0
    filtered_depth = np.where(dilated, 0.0, d_clean).astype(np.float32)

    san_res, raw_samples = pipe.process_rgbd_frame(
        rgb,
        filtered_depth,
        K,
        c2w,
        stride=stride,
        min_depth=min_depth,
        max_depth=max_depth,
        z_min=field.z_bounds[0],
        z_max=field.z_bounds[1],
        weight=weight,
        publish=False,
    )
    x0, x1 = field.nav_xlim
    y0, y1 = field.nav_ylim
    if raw_samples:
        pts_xyz = np.array([[s.x, s.y, s.z] for s in raw_samples], dtype=np.float64)
        z_ref, _ = field.route.eval_terrain(pts_xyz[:, 0], pts_xyz[:, 1], include_bridge_deck=True)
        ok = (
            (pts_xyz[:, 0] >= x0)
            & (pts_xyz[:, 0] <= x1)
            & (pts_xyz[:, 1] >= y0)
            & (pts_xyz[:, 1] <= y1)
            & (np.abs(pts_xyz[:, 2] - z_ref) <= 0.25)
        )
        ground_samples = [s for s, flag in zip(raw_samples, ok) if flag]
    else:
        ground_samples = []
    return san_res, ground_samples


def _ensure_blender_scene(blender_client: BlenderPhotorealClient, field: AlpineField) -> None:
    if not getattr(field, "_blender_loaded", False):
        meta = blender_client.init_scene(field.blender_spec)
        setattr(field, "_blender_loaded", True)
        print(f"[blender] initialized {field.scene_id} in {meta.get('init_s', 0.0):.2f}s", flush=True)


def _compute_chase_view(
    route: AlpineRoute,
    pos: np.ndarray,
    s_cur: float,
    yaw: float,
    *,
    smooth_lookat: np.ndarray | None,
    smooth_az: float | None,
    smooth_el: float | None,
    az_step_max: float = 2.5,
    extra_dist: float = 0.0,
) -> tuple[np.ndarray, float, float, float]:
    px, py, tx, ty, nx, ny = route.pose_at_s(s_cur + 2.2)
    tx2, ty2 = route.pose_at_s(s_cur + 8.5)[2:4]
    trail_yaw = math.atan2(0.55 * ty + 0.45 * ty2, 0.55 * tx + 0.45 * tx2)
    # Bias azimuth subtly toward downhill/open side so camera never hides behind tall cut-bank rock.
    out_sign = -1.0 if (nx * (-0.0012 * (px - 195.0)) + ny * 0.24) >= 0.0 else 1.0
    target_az = math.degrees(trail_yaw) + out_sign * 15.0
    if smooth_az is None:
        new_az = target_az
    else:
        d_az = ((target_az - smooth_az + 180.0) % 360.0) - 180.0
        new_az = smooth_az + max(-az_step_max, min(az_step_max, 0.14 * d_az))

    target_look = np.array([
        float(pos[0]) + 0.65 * math.cos(trail_yaw),
        float(pos[1]) + 0.65 * math.sin(trail_yaw),
        float(pos[2]) + 0.14,
    ], dtype=np.float64)
    new_look = target_look if smooth_lookat is None else (0.86 * smooth_lookat + 0.14 * target_look)

    dist = float(4.05 + extra_dist)
    base_el = -18.5
    az_rad = math.radians(new_az)
    el_probe = math.radians(base_el)
    for _ in range(3):
        ex = float(new_look[0]) - dist * math.cos(el_probe) * math.cos(az_rad)
        ey = float(new_look[1]) - dist * math.cos(el_probe) * math.sin(az_rad)
        req_sin = max(0.0, min(0.84, (route.z_at(ex, ey) + 1.05 - float(new_look[2])) / max(dist, 0.5)))
        el_probe = min(el_probe, -math.asin(req_sin))
    target_el = math.degrees(el_probe)
    new_el = target_el if smooth_el is None else (0.85 * smooth_el + 0.15 * target_el)
    return new_look, new_az, new_el, dist


def _compress_img_bytes(arr: np.ndarray, *, is_rgb: bool = True) -> bytes:
    buf = io.BytesIO()
    if is_rgb:
        Image.fromarray(arr, mode="RGB").save(buf, format="JPEG", quality=88)
    else:
        Image.fromarray(arr, mode="L").save(buf, format="PNG")
    return buf.getvalue()


def _decompress_img_bytes(data: bytes, *, is_rgb: bool = True) -> np.ndarray:
    im = Image.open(io.BytesIO(data))
    return np.asarray(im.convert("RGB" if is_rgb else "L"), dtype=np.uint8)


# ---------------------------------------------------------------------------
# Stage A: 5-Landmark Static Blender Photoreal + VLM + SAN Smoke Verification
# ---------------------------------------------------------------------------

def run_smoke(
    field: AlpineField,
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
    san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
    print(f"[alpine_smoke] SAN health: {san.health()}", flush=True)

    _ensure_blender_scene(blender_client, field)
    engine = _create_alpine_engine(field, pitch_deg=10.0)
    cid = engine._cameras["front_camera"]._cam_id
    route = field.route

    landmarks = (
        ("L1_松林泥水坑", 52.0, "H01 Valley Puddle"),
        ("L2_弯道碎石坡", 329.0, "H03 Hairpin 1 Scree"),
        ("L3_千仞峡谷桥", 1277.0, "Gorge Bridge & Canyon"),
        ("L4_塌方巨砾带", 1485.0, "H10 Landslide Rockfall"),
        ("L5_雪线垭口雪融", 1918.0, "H13 Snowline Melt"),
    )

    records: list[dict[str, Any]] = []
    try:
        for title_cn, s_view, desc_tag in landmarks:
            px, py, tx, ty, nx, ny = route.pose_at_s(s_view)
            # Nudge laterally away from any boulder sitting near center.
            yaw = math.atan2(ty, tx)
            gz = route.z_at(px, py)
            engine._robot_cfg.init_position = [px, py, gz + 0.56]
            engine._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw)]
            st = engine.reset()
            for _ in range(30):
                st = engine.step(VelocityCommand(0.0, 0.0, 0.0))

            c2w_op = camera_optical_transform(engine.data, cid)
            rgb = blender_client.render_onboard(c2w_op, width=640, height=480, fovy_deg=60.0, samples=samples)
            bxf = extract_robot_body_transforms(engine.model, engine.data)
            look, az, el, dist = _compute_chase_view(
                route, st.position, s_view, yaw,
                smooth_lookat=None, smooth_az=None, smooth_el=None, extra_dist=1.4,
            )
            ext_rgb = blender_client.render_chase(
                bxf, lookat=tuple(look), distance=dist, azimuth_deg=az, elevation_deg=el,
                width=1280, height=720, fovy_deg=54.0, samples=samples,
            )
            _, lbls, vlm_ms = vlm.analyze(rgb)
            san_res = san.segment(rgb, lbls)
            print(
                f"[alpine_smoke] {title_cn:12s} s={s_view:6.1f}m z={gz:5.1f}m VLM({vlm_ms:.0f}ms)={list(lbls.keys())} "
                f"SAN({san_res.infer_ms:.1f}ms) pct={san_res.argmax_pct}",
                flush=True,
            )
            records.append({"title": title_cn, "ext_rgb": ext_rgb, "rgb": rgb, "san": san_res, "labels": lbls, "vlm_ms": vlm_ms})
    finally:
        engine.close()

    n = len(records)
    fig, axs = plt.subplots(n, 4, figsize=(21.5, 4.2 * n), dpi=150, constrained_layout=True)
    for row, rec in enumerate(records):
        sr: SurfaceSanResult = rec["san"]
        axs[row, 0].imshow(rec["ext_rgb"])
        axs[row, 0].set_title(f"{rec['title']} | Blender Cycles 全景", fontsize=10.5, fontweight="bold")
        axs[row, 0].axis("off")

        axs[row, 1].imshow(rec["rgb"])
        lbl_txt = "\n".join(f"{k}: r={v['risk']:.1f} p={v['preferred_area']:.1f}" for k, v in list(rec["labels"].items())[:6])
        axs[row, 1].text(0.02, 0.96, f"{vlm_model} ({rec['vlm_ms']:.0f}ms)\n{lbl_txt}", transform=axs[row, 1].transAxes, va="top", fontsize=6.5, bbox=dict(boxstyle="round,pad=0.25", facecolor="white", alpha=0.88))
        axs[row, 1].set_title("车端前视 RGB + VLM 先验", fontsize=10.5, fontweight="bold")
        axs[row, 1].axis("off")

        n_cls = max(1, len(sr.vocab))
        cols = [_PALETTE[i % len(_PALETTE)] for i in range(n_cls)]
        axs[row, 2].imshow(rec["rgb"])
        axs[row, 2].imshow(sr.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
        handles = [patches.Patch(facecolor=cols[i], edgecolor="black", lw=0.4, label=f"{nm} ({sr.argmax_pct.get(nm, 0.0):.1f}%)") for i, nm in enumerate(sr.vocab)]
        axs[row, 2].legend(handles=handles, loc="upper left", fontsize=6.0, framealpha=0.88, ncol=2)
        axs[row, 2].set_title(f"RTX 5090 SAN Argmax ({sr.infer_ms:.1f}ms)", fontsize=10.5, fontweight="bold")
        axs[row, 2].axis("off")

        axs[row, 3].imshow(rec["rgb"])
        im = axs[row, 3].imshow(sr.risk / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
        fig.colorbar(im, ax=axs[row, 3], fraction=0.046, pad=0.02)
        axs[row, 3].set_title(f"语义风险热力图 (max={float(sr.risk.max()) / 255.0:.2f})", fontsize=10.5, fontweight="bold")
        axs[row, 3].axis("off")

    out_png = smoke_dir / "smoke_alpine_2km.png"
    fig.savefig(out_png)
    plt.close(fig)
    print(f"[alpine_smoke] saved {out_png}", flush=True)
    return 0


# ---------------------------------------------------------------------------
# Stage B / C: Closed-Loop 150 m Sanity Check & Full 2.2 km Live Expedition
# ---------------------------------------------------------------------------

def _query_baseline_path(
    field: AlpineField,
    map_root: Path,
    map_pcd: Path,
    cloud_buckets: dict[tuple[int, int], np.ndarray],
    case_dir: Path,
    settled_rel_z: float,
    goal_s: float,
    *,
    start_s: float | None = None,
) -> np.ndarray:
    """Capture true SURFACE-OFF OctoPlanner3D global path (`~0.6 s`) for baseline comparison & plan proof."""
    domain_id = field.domain_id + 10
    navd_stop = case_dir / "base_navd.stop"
    mapd_stop = case_dir / "base_mapd.stop"
    navd_status = case_dir / "base_navd.status.json"
    mapd_status = case_dir / "base_mapd.status.json"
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
        "--octo-support-height-tolerance-m", "0.24",
        "--octo-max-step-height-m", "0.28",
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

        req_bytes = NavigationCommandRequest(
            header=_header("map"), client_id="alpine_baseline", task_id="base-global",
            request_id="base-global-1", kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=gx, y=gy, z=gz), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=field.max_speed_mps, acceptance_radius_m=0.55,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd), map_id=f"{field.scene_id}_map", map_frame="map",
        ).encode_cdr()

        t_req = time.perf_counter()
        cmd_pub.publish_bytes(req_bytes)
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
    field: AlpineField,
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
    map_root, map_pcd, cloud_buckets = _prepare_native_map(field, case_dir)
    map_id = f"{field.scene_id}_map"

    # Measure settled height cleanly first so Baseline Proof and SURFACE run share identical support height.
    engine = _create_alpine_engine(field, start_s=s_init, max_linear_vel=2.2, pitch_deg=7.0)
    blender_lock = threading.Lock()
    with blender_lock:
        _ensure_blender_scene(blender_client, field)

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    mapd_log: Any = None
    navd_log: Any = None
    session: ZenohSession | None = None
    navd_stop = case_dir / "navd.stop"
    mapd_stop = case_dir / "mapd.stop"
    navd_status = case_dir / "navd.status.json"
    mapd_status = case_dir / "mapd.status.json"

    records: list[dict[str, Any]] = []
    san_events: list[dict[str, Any]] = []
    san_infer_times: list[float] = []
    terrain_pub: TerrainSemanticsPublisher | None = None
    san_thread: threading.Thread | None = None
    vlm_thread: threading.Thread | None = None

    try:
        st = engine.reset()
        for _ in range(45):
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
        settled_z = float(st.position[2])
        start_gz = field.z_at(float(st.position[0]), float(st.position[1]))
        settled_rel_z = max(0.32, settled_z - start_gz)

        # Capture Baseline (SURFACE OFF) global plan path before starting SURFACE.
        baseline_xyz = _query_baseline_path(field, map_root, map_pcd, cloud_buckets, case_dir, settled_rel_z, goal_s, start_s=s_init)
        if (goal_s - s_init) > 500.0 and len(baseline_xyz) < 10:
            raise RuntimeError("Baseline full 2.2 km OctoPlanner3D route proof failed")

        # Update pre-rendered minimap with baseline dashed trajectory.
        field.minimap_base_rgb, field.minimap_bounds = _build_minimap_from_raster(
            field.map_albedo_rgb, field.map_bounds, field, baseline_xyz[:, :2] if len(baseline_xyz) >= 2 else None
        )

        # Initial VLM + Blender onboard frame.
        cid = engine._cameras["front_camera"]._cam_id
        vlm = SurfaceVlmLabeler(SurfaceVlmConfig(model=vlm_model))
        san = SurfaceSanClient(base_url=san_url, softmax_temperature=softmax_temp)
        pipe = SurfaceTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=9999.0, voxel_size_m=0.20)
        init_frame = engine.get_camera_data("front_camera")
        assert init_frame is not None
        init_c2w = camera_optical_transform(engine.data, cid).copy()
        with blender_lock:
            init_rgb = blender_client.render_onboard(init_c2w, width=640, height=480, fovy_deg=60.0, samples=cycles_samples)
        init_labels = _merge_alpine_hazards(pipe.refresh_labels(init_rgb))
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
            "--goal-reached-m", "0.55",
            "--collision-clearance-below-m", "0.14",
            "--map", str(map_pcd), "--map-id", map_id, "--map-frame", "map",
            "--require-localization-health", "false",
            "--octo-search-resolution-m", "0.25",
            "--octo-max-iterations", "1500000",
            "--octo-support-height-m", f"{settled_rel_z:.4f}",
            "--octo-support-height-tolerance-m", "0.24",
            "--octo-max-step-height-m", "0.28",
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

        # Publish initial SAN semantics before dispatching GOAL.
        init_san_res, init_samples = _process_alpine_rgbd(pipe, init_rgb, init_frame.depth, init_frame.K, init_c2w, field)
        if init_samples:
            terrain_pub.publish_samples(init_samples, voxel_size_m=0.20)
        san_infer_times.append(init_san_res.infer_ms)
        san_events.append({
            "s_m": s_init,
            "t": 0.0,
            "rgb_jpg": _compress_img_bytes(init_rgb, is_rgb=True),
            "risk_png": _compress_img_bytes(init_san_res.risk, is_rgb=False),
            "vocab": init_san_res.vocab,
            "pct": init_san_res.argmax_pct,
            "argmax_png": _compress_img_bytes(init_san_res.argmax, is_rgb=False),
            "vlm_labels": dict(pipe.labels),
            "samples_n": len(init_samples),
        })
        last_sem_pub_s = time.monotonic()

        gx, gy, _, _, _, _ = field.route.pose_at_s(goal_s)
        gz = field.z_at(gx, gy) + settled_rel_z
        goal_req = NavigationCommandRequest(
            header=_header("map"), client_id="alpine_expedition", task_id=f"task-{run_tag}",
            request_id=f"goal-{run_tag}-1", kind=int(NavigationCommandKind.GOAL),
            goal=Pose(position=Point(x=gx, y=gy, z=gz), orientation=_quat_from_yaw_xyzw(0.0)),
            max_speed_mps=field.max_speed_mps, acceptance_radius_m=0.55,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd), map_id=map_id, map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        pending_lock = threading.Lock()
        pending_item: tuple[float, float, np.ndarray, SurfaceSanResult, list[TerrainSample], dict[str, Any]] | None = None
        labels_lock = threading.Lock()
        pending_vlm_update: tuple[dict[str, dict[str, float]], str, float] | None = None
        last_vlm_launch_s = time.monotonic()
        vlm_call_count = 1
        stop_event = threading.Event()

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
                        pending_vlm_update = (_merge_alpine_hazards(v_lbls), v_desc, float(v_ms))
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
                s_res, g_samples = _process_alpine_rgbd(pipe, w_rgb, w_depth, w_K, w_c2w, field)
                if not stop_event.is_set():
                    with pending_lock:
                        pending_item = (s_trig, t_trig, w_rgb, s_res, g_samples, dict(pipe.labels))
            except OSError:
                if not stop_event.is_set():
                    raise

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
                    "s_m": s_tr,
                    "t": t_tr,
                    "rgb_jpg": _compress_img_bytes(p_rgb, is_rgb=True),
                    "risk_png": _compress_img_bytes(sr.risk, is_rgb=False),
                    "vocab": sr.vocab,
                    "pct": sr.argmax_pct,
                    "argmax_png": _compress_img_bytes(sr.argmax, is_rgb=False),
                    "vlm_labels": v_lbls,
                    "samples_n": len(g_samples),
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
            cur_s = float(s_arr[0])
            cur_u = float(u_arr[0])
            rpy = _quat_to_euler_rpy(st.orientation)
            max_roll = max(max_roll, abs(rpy[0]))
            max_pitch = max(max_pitch, abs(rpy[1]))

            # Guard against falling off bridge or catastrophic roll.
            if abs(rpy[0]) > 1.25 or float(pos_xy[2]) < field.route.z_road_at_s(cur_s) - 2.5:
                raise RuntimeError(f"Robot stability violation at s={cur_s:.1f}m pos={pos_xy.tolist()} roll={math.degrees(rpy[0]):.1f}deg")

            t_rel = now_m - t0
            if step_idx % 5 == 0:
                # Store compact local slice of global path (+/- 50 m ahead) to keep bundle size small.
                gp_local = np.zeros((0, 2), dtype=np.float32)
                if len(global_path_full) >= 2:
                    dists_gp = np.hypot(global_path_full[:, 0] - pos_xy[0], global_path_full[:, 1] - pos_xy[1])
                    gp_local = global_path_full[dists_gp <= 55.0, :2].astype(np.float32)
                    if len(gp_local) > 64:
                        gp_local = gp_local[:: max(1, len(gp_local) // 64)]
                records.append({
                    "t": float(t_rel),
                    "s_m": cur_s,
                    "u_m": cur_u,
                    "pos": pos_xy.copy(),
                    "yaw": float(_yaw_from_quat_xyzw(st.orientation)),
                    "speed": float(math.hypot(float(st.linear_velocity[0]), float(st.linear_velocity[1]))),
                    "qpos": engine.data.qpos.copy().astype(np.float32),
                    "san_idx": len(san_events) - 1,
                    "global_path": gp_local,
                })

            # Trigger async SAN continuously (~0.85 s / ~1.15 m cadence at 1.48 m/s).
            san_busy = san_thread is not None and san_thread.is_alive()
            if (not san_busy) and ((now_m - last_sem_pub_s) >= 0.15 or (cur_s - last_san_s) >= 1.0):
                cam_f = engine.get_camera_data("front_camera")
                if cam_f is not None:
                    c2w = camera_optical_transform(engine.data, cid).copy()
                    want_vlm = (now_m - last_vlm_launch_s) >= field.vlm_refresh_s
                    if want_vlm:
                        last_vlm_launch_s = now_m
                    last_san_s = cur_s
                    san_thread = threading.Thread(
                        target=_san_worker,
                        args=(cur_s, t_rel, cam_f.depth.copy(), cam_f.K.copy(), c2w, want_vlm),
                        daemon=True,
                    )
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

            dist_goal = math.hypot(gx - pos_xy[0], gy - pos_xy[1])
            if goal_reached or (goal_active and dist_goal <= 0.65 and cmd_rx_count > 10):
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

        if san_thread is not None and san_thread.is_alive():
            san_thread.join(timeout=4.0)
        if vlm_thread is not None and vlm_thread.is_alive():
            vlm_thread.join(timeout=4.0)

        navd_final: dict[str, Any] = {}
        try:
            navd_final = json.loads(navd_status.read_text(encoding="utf-8"))
        except Exception:
            pass

        traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)
        trav_dist = float(np.sum(np.linalg.norm(np.diff(traj, axis=0), axis=1))) if len(traj) >= 2 else 0.0
        clearances: dict[str, float] = {}
        for hz in field.zones:
            if (s_init - 5.0) <= hz.s_center <= (goal_s + 5.0) and len(traj) >= 2:
                # Filter trajectory near hazard s_center before exact signed polygon clearance.
                s_rec = np.array([r["s_m"] for r in records], dtype=np.float64)
                sub_t = traj[np.abs(s_rec - hz.s_center) <= 8.5]
                if len(sub_t) > 0:
                    clearances[hz.zone_id] = round(min(_signed_contour_clearance(float(p[0]), float(p[1]), hz.poly_xy) for p in sub_t) - ROBOT_RADIUS_M, 3)

        max_abs_u = max((abs(float(r["u_m"])) for r in records), default=0.0)
        metrics = {
            "run_tag": run_tag,
            "start_s": round(s_init, 2),
            "goal_s": round(goal_s, 2),
            "goal_reached": bool(goal_reached),
            "goal_state": goal_state_name,
            "final_s_m": round(cur_s, 2),
            "traveled_dist_m": round(trav_dist, 2),
            "climb_m": round(float(records[-1]["pos"][2] - records[0]["pos"][2]) if records else 0.0, 2),
            "wall_duration_s": round(time.monotonic() - t0, 2),
            "san_count": len(san_events),
            "san_mean_ms": round(float(np.mean(san_infer_times)), 1) if san_infer_times else 0.0,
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


def _quat_to_euler_rpy(q_xyzw: Any) -> tuple[float, float, float]:
    x, y, z, w = float(q_xyzw[0]), float(q_xyzw[1]), float(q_xyzw[2]), float(q_xyzw[3])
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _save_bundle(
    path: Path,
    field: AlpineField,
    records: list[dict[str, Any]],
    san_events: list[dict[str, Any]],
    baseline_xyz: np.ndarray,
    *,
    metrics: dict[str, Any] | None = None,
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "records": records,
        "san_events": san_events,
        "baseline_xyz": baseline_xyz,
        "metrics": metrics or {},
        "minimap_base_rgb": field.minimap_base_rgb,
        "minimap_bounds": field.minimap_bounds,
        "map_albedo_rgb": field.map_albedo_rgb,
        "map_bounds": field.map_bounds,
    }
    tmp = path.with_suffix(".tmp.pkl")
    with tmp.open("wb") as fh:
        pickle.dump(payload, fh, protocol=pickle.HIGHEST_PROTOCOL)
    tmp.replace(path)


# ---------------------------------------------------------------------------
# Stage D: Adaptive-Speed Clean-HUD Blender Cycles Video, GIF & Analysis Map
# ---------------------------------------------------------------------------

def _select_adaptive_frame_indices(route: AlpineRoute, records: list[dict[str, Any]]) -> tuple[int, np.ndarray]:
    """Select ~1,080 adaptive-speed frame indices (real-pace on hero hazards/bridge, hyperlapse on straights)."""
    start_ridx = 0
    for idx_r, r_rec in enumerate(records):
        if float(r_rec["speed"]) >= 0.12 and float(r_rec["s_m"]) >= 12.0 and int(r_rec.get("san_idx", -1)) >= 0:
            start_ridx = idx_r
            break

    s_vals = np.array([r["s_m"] for r in records[start_ridx:]], dtype=np.float64)
    hero_centers = [58.0, 168.0, 336.0, 475.0, 720.0, 900.0, 1105.0, 1495.0, 1715.0, 1925.0, 2075.0, 2200.0]
    w = np.full(len(s_vals), 0.85, dtype=np.float64)  # scenic hyperlapse cruise base weight

    for hc in hero_centers:
        w = np.maximum(w, np.where((s_vals >= hc - 10.0) & (s_vals <= hc + 5.0), 4.6, 0.0))
    # Full attention across Gorge Bridge [1274..1316].
    w = np.maximum(w, np.where((s_vals >= 1272.0) & (s_vals <= 1318.0), 5.2, 0.0))
    # Hairpin sweeps (~4x cruise pace).
    for ts in (290.0, 384.0, 674.0, 768.0, 1058.0, 1152.0, 1442.0, 1537.0, 1827.0, 1921.0):
        pass
    for turn_mid in (337.0, 721.0, 1105.0, 1490.0, 1874.0):
        w = np.maximum(w, np.where(np.abs(s_vals - turn_mid) <= 45.0, 2.3, 0.0))

    # Smooth weights slightly for silky speed ramping into/out of hyperlapse segments.
    kernel = np.ones(19, dtype=np.float64) / 19.0
    w_smooth = np.convolve(w, kernel, mode="same")
    cum_w = np.concatenate([[0.0], np.cumsum(0.5 * (w_smooth[:-1] + w_smooth[1:]))])
    n_frames = 960
    targets = np.linspace(0.0, float(cum_w[-1]), n_frames)
    rel_idxs = np.searchsorted(cum_w, targets, side="left")
    rel_idxs = np.clip(rel_idxs, 0, len(s_vals) - 1)
    return start_ridx, start_ridx + rel_idxs


def render_expedition_visuals(
    field: AlpineField,
    bundle_path: Path,
    art_dir: Path,
    blender_client: BlenderPhotorealClient,
    *,
    cycles_samples: int = 11,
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

    start_ridx, rec_idxs = _select_adaptive_frame_indices(route, records)
    n_vid_frames = len(rec_idxs)
    font_small = _load_font(14, bold=False)

    out_mp4 = art_dir / "alpine_2km_expedition_motion.mp4"
    out_gif = art_dir / "alpine_2km_expedition_preview.gif"
    out_storyboard = art_dir / "alpine_2km_keyframes.png"
    out_analysis = art_dir / "alpine_2km_analysis.png"

    ff_cmd = [
        "ffmpeg", "-y", "-loglevel", "error",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-pix_fmt", "rgb24", "-s", "1280x720", "-r", str(fps),
        "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "19",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out_mp4),
    ]
    proc = subprocess.Popen(ff_cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    # Capture 9 milestone frames for storyboard matching major expedition landmarks.
    s_all_sel = np.array([records[int(ri)]["s_m"] for ri in rec_idxs], dtype=np.float64)
    milestone_s = [20.0, 56.0, 332.0, 472.0, 1285.0, 1492.0, 1712.0, 1920.0, float(s_all_sel[-1]) - 3.0]
    key_indices = {int(np.argmin(np.abs(s_all_sel - ms))): ms for ms in milestone_s}
    key_captures: list[tuple[str, np.ndarray]] = []

    smooth_lookat: np.ndarray | None = None
    smooth_az: float | None = None
    smooth_el: float | None = None
    san_cursor = -1
    cached_san_pip: np.ndarray | None = None

    full_traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)
    full_s = np.array([r["s_m"] for r in records], dtype=np.float64)
    if len(baseline_xyz) >= 2:
        bs_s, _, _, _, _ = route.project_xy_to_su(baseline_xyz[:, 0], baseline_xyz[:, 1])
    else:
        bs_s = np.zeros(0, dtype=np.float64)

    def _lift_slice(pts_xy: np.ndarray, z_lift: float, max_pts: int = 75) -> list[list[float]]:
        if len(pts_xy) < 2:
            return []
        arr = np.asarray(pts_xy, dtype=np.float64)[:, :2]
        if len(arr) > max_pts:
            arr = arr[np.linspace(0, len(arr) - 1, max_pts).astype(np.int64)]
        zs, _ = route.eval_terrain(arr[:, 0], arr[:, 1], include_bridge_deck=True)
        return [[float(p[0]), float(p[1]), float(z) + z_lift] for p, z in zip(arr, zs)]

    try:
        for fi, ridx in enumerate(rec_idxs):
            rec = records[int(ridx)]
            data.qpos[:] = rec["qpos"]
            mujoco.mj_forward(model, data)

            pos = rec["pos"]
            s_cur = float(rec["s_m"])
            yaw = float(rec["yaw"])
            t_cur = float(rec["t"])

            smooth_lookat, smooth_az, smooth_el, dist_val = _compute_chase_view(
                route, pos, s_cur, yaw,
                smooth_lookat=smooth_lookat, smooth_az=smooth_az, smooth_el=smooth_el,
                az_step_max=2.8,
            )

            # Local +-55 m ribbons in world scene so curves remain crisp and unobtrusive.
            m_tr = (full_s >= s_cur - 55.0) & (full_s <= s_cur + 1.0)
            trav_local = full_traj[: int(ridx) + 1]
            trav_rib = full_traj[m_tr]
            m_bs = (bs_s >= s_cur - 40.0) & (bs_s <= s_cur + 55.0)
            base_rib = baseline_xyz[m_bs, :2] if np.any(m_bs) else np.zeros((0, 2))
            gp_rib = rec.get("global_path", np.zeros((0, 2)))

            ribbons = {
                "baseline": _lift_slice(base_rib, 0.045, 55),
                "global": _lift_slice(gp_rib, 0.055, 55),
                "traveled": _lift_slice(trav_rib, 0.068, 70),
            }
            bxf = extract_robot_body_transforms(model, data)
            frame_rgb = blender_client.render_chase(
                bxf, lookat=tuple(smooth_lookat), distance=dist_val,
                azimuth_deg=float(smooth_az), elevation_deg=float(smooth_el),
                width=1280, height=720, fovy_deg=52.0, samples=cycles_samples, ribbons=ribbons,
            )
            if fi == 0 or (fi + 1) % 100 == 0 or (fi + 1) == n_vid_frames:
                print(f"[blender_video] frame {fi + 1}/{n_vid_frames} (s={s_cur:.0f}m)", flush=True)

            sidx = int(rec.get("san_idx", -1))
            if 0 <= sidx < len(san_events) and sidx != san_cursor:
                san_cursor = sidx
                ev = san_events[sidx]
                rgb_on = _decompress_img_bytes(ev["rgb_jpg"], is_rgb=True).astype(np.float32)
                risk_u8 = _decompress_img_bytes(ev["risk_png"], is_rgb=False)
                heat_rgb = cv2.cvtColor(cv2.applyColorMap(risk_u8, cv2.COLORMAP_JET), cv2.COLOR_BGR2RGB).astype(np.float32)
                alpha_m = (0.15 + 0.55 * (risk_u8.astype(np.float32) / 255.0))[:, :, None]
                blended = np.clip(rgb_on * (1.0 - alpha_m) + heat_rgb * alpha_m, 0, 255).astype(np.uint8)
                cached_san_pip = np.asarray(Image.fromarray(blended).resize((308, 224), Image.Resampling.BILINEAR), dtype=np.uint8)

            # CLEAN HUD: top-right live SAN PiP + clean border-only bottom-right minimap (NO bottom-left box, NO minimap title text).
            pil_img = Image.fromarray(frame_rgb, mode="RGB")
            if cached_san_pip is not None:
                pil_img.paste(Image.fromarray(cached_san_pip), (1280 - 308 - 18, 18))

            mm_bgr = cv2.cvtColor(minimap_base.copy(), cv2.COLOR_RGB2BGR)
            if len(trav_local) >= 2:
                pts_sub = trav_local[:: max(1, len(trav_local) // 320)]
                pts_m = np.column_stack([
                    np.rint((pts_sub[:, 0] - mm_x0) / (mm_x1 - mm_x0) * (308 - 1)).astype(np.int32),
                    np.rint((mm_y1 - pts_sub[:, 1]) / (mm_y1 - mm_y0) * (192 - 1)).astype(np.int32),
                ])
                cv2.polylines(mm_bgr, [pts_m], False, (90, 240, 120), 2, cv2.LINE_AA)
            rx = int(np.rint((pos[0] - mm_x0) / (mm_x1 - mm_x0) * (308 - 1)))
            ry = int(np.rint((mm_y1 - pos[1]) / (mm_y1 - mm_y0) * (192 - 1)))
            hx = int(round(rx + 10.0 * math.cos(yaw)))
            hy = int(round(ry - 10.0 * math.sin(yaw)))
            cv2.circle(mm_bgr, (rx, ry), 4, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.line(mm_bgr, (rx, ry), (hx, hy), (0, 220, 255), 2, cv2.LINE_AA)
            pil_img.paste(Image.fromarray(cv2.cvtColor(mm_bgr, cv2.COLOR_BGR2RGB)), (1280 - 308 - 18, 720 - 192 - 18))

            draw = ImageDraw.Draw(pil_img, "RGBA")
            if cached_san_pip is not None:
                draw.rectangle((1280 - 308 - 20, 16, 1280 - 16, 18 + 224 + 2), outline=(226, 232, 240, 210), width=2)
                draw.rectangle((1280 - 308 - 18, 18, 1280 - 18, 44), fill=(15, 23, 42, 185))
                draw.text((1280 - 308 - 10, 21), "前视语义风险", font=font_small, fill=(248, 250, 252, 255))
            draw.rectangle((1280 - 308 - 20, 720 - 192 - 20, 1280 - 16, 720 - 16), outline=(226, 232, 240, 210), width=2)

            out_arr = np.asarray(pil_img, dtype=np.uint8)
            proc.stdin.write(out_arr.tobytes())

            if fi in key_indices:
                z_rel = float(pos[2]) - route.z_at(*field.start_xy)
                key_captures.append((f"s = {s_cur:.0f} m | z = {z_rel:+.1f} m", out_arr.copy()))

        proc.stdin.close()
        if proc.wait(timeout=30) != 0:
            raise RuntimeError("ffmpeg failed")
    finally:
        engine.close()

    # GIF preview (under 10 MB).
    subprocess.run([
        "ffmpeg", "-y", "-loglevel", "error", "-i", str(out_mp4),
        "-vf", "setpts=0.28*PTS,fps=5,scale=512:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=96:stats_mode=diff[p];[s1][p]paletteuse=dither=bayer:bayer_scale=2",
        str(out_gif),
    ], check=True)

    # 9-panel milestone storyboard.
    if key_captures:
        fig, axes = plt.subplots(3, 3, figsize=(18.5, 13.5), dpi=150, constrained_layout=True)
        for ax, (cap_t, kimg) in zip(axes.ravel(), key_captures[:9]):
            ax.imshow(kimg)
            ax.set_title(cap_t, fontsize=11.0, fontweight="bold")
            ax.axis("off")
        fig.suptitle(f"2.2 km 复合盘山高原穿越 | 全程闭环关键帧 ({metrics.get('traveled_dist_m', 0):.0f} m, +{metrics.get('climb_m', 0):.1f} m)", fontsize=14.0, fontweight="bold")
        fig.savefig(out_storyboard)
        plt.close(fig)

    # Comprehensive 2.2 km multi-zone route analysis map.
    _save_analysis_map(field, records, san_events, baseline_xyz, metrics, out_analysis)
    return {
        "video": str(out_mp4),
        "gif": str(out_gif),
        "storyboard": str(out_storyboard),
        "analysis": str(out_analysis),
        "frames": n_vid_frames,
    }


def _save_analysis_map(
    field: AlpineField,
    records: list[dict[str, Any]],
    san_events: list[dict[str, Any]],
    baseline_xyz: np.ndarray,
    metrics: dict[str, Any],
    out_png: Path,
) -> None:
    fig = plt.figure(figsize=(20.0, 11.5), dpi=160, constrained_layout=True)
    gs = fig.add_gridspec(3, 3, width_ratios=[1.55, 1.0, 1.0], height_ratios=[1.0, 1.0, 0.72])

    ax_map = fig.add_subplot(gs[:2, 0])
    x0, x1, y0, y1 = field.map_bounds
    ax_map.imshow(field.map_albedo_rgb, extent=[x0, x1, y0, y1], origin="upper", aspect="equal")
    for hz in field.zones:
        col = "#ef4444" if hz.kind in ("pit", "puddle") else "#f59e0b"
        poly = patches.Polygon(hz.poly_xy, closed=True, facecolor="none", edgecolor=col, lw=1.6)
        ax_map.add_patch(poly)
        ax_map.text(hz.center_xy[0], hz.center_xy[1] + 5.2, hz.zone_id, fontsize=7.5, fontweight="bold", color="white",
                    ha="center", bbox=dict(boxstyle="round,pad=0.14", facecolor="#0f172a", alpha=0.72, lw=0))

    ax_map.text(0.5 * (BRIDGE_X0 + BRIDGE_X1), BRIDGE_Y0 + 7.5, "峡谷木石桥", fontsize=8.0, fontweight="bold",
                color="#fef08a", ha="center", bbox=dict(boxstyle="round,pad=0.18", facecolor="#0f172a", alpha=0.78, lw=0))

    if len(baseline_xyz) >= 2:
        ax_map.plot(baseline_xyz[:, 0], baseline_xyz[:, 1], "--", color="#ff6b4a", lw=1.7, alpha=0.88, label="Baseline 无语义全局路网")
    traj = np.array([[r["pos"][0], r["pos"][1]] for r in records], dtype=np.float64)
    ax_map.plot(traj[:, 0], traj[:, 1], "-", color="#22c55e", lw=2.3, label=f"SURFACE 实走全长 ({metrics.get('traveled_dist_m', 0):.1f} m)")
    ax_map.scatter([field.start_xy[0]], [field.start_xy[1]], c="#22c55e", s=70, edgecolor="white", zorder=8, label="起点 (0 m)")
    ax_map.scatter([field.goal_xy[0]], [field.goal_xy[1]], c="#ef4444", s=85, marker="*", edgecolor="white", zorder=8, label="垭口终点 (2.21 km)")
    ax_map.legend(loc="lower right", fontsize=8.5, framealpha=0.88)
    ax_map.set_title("2.2 km 盘山全程拓扑与 14 处地形避障分布 (415 m × 380 m)", fontsize=11.5, fontweight="bold")
    ax_map.set_xlabel("World X (m)")
    ax_map.set_ylabel("World Y (m)")

    # Elevation profile across 0 -> 2.2 km.
    ax_prof = fig.add_subplot(gs[2, 0])
    s_rec = np.array([r["s_m"] for r in records], dtype=np.float64)
    z_rec = np.array([r["pos"][2] - field.z_at(*field.start_xy) for r in records], dtype=np.float64)
    ax_prof.plot(s_rec, z_rec, color="#0ea5e9", lw=2.2, label="实际爬升海拔 (m)")
    ax_prof.fill_between(s_rec, 0.0, z_rec, color="#0ea5e9", alpha=0.16)
    ax_prof.axvspan(BRIDGE_S0, BRIDGE_S1, color="#f59e0b", alpha=0.22, label="36 m 峡谷木桥")
    ax_prof.set_xlim(0.0, field.route.s_total)
    ax_prof.set_xlabel("盘山里程 Arc Length s (m)")
    ax_prof.set_ylabel("相对爬升 Elevation (m)")
    ax_prof.set_title(f"海拔连续爬升剖面 (+{metrics.get('climb_m', 0):.1f} m | {metrics.get('san_count', 0)} 次 live SAN | {metrics.get('vlm_calls', 0)} 次 Kimi VLM)", fontsize=10.5, fontweight="bold")
    ax_prof.grid(alpha=0.28)
    ax_prof.legend(loc="upper left", fontsize=8.5)

    # Pick 4 representative live onboard SAN captures spread across the 5 biomes.
    pick_targets = [55.0, 470.0, 1280.0, 1922.0]
    ev_s = np.array([ev["s_m"] for ev in san_events], dtype=np.float64)
    slots = [gs[0, 1], gs[0, 2], gs[1, 1], gs[1, 2]]
    titles_s = ["低谷松林泥洼 (H01)", "岩崖落石路段 (H04)", "千仞峡谷木石桥", "高寒雪线融水区 (H13)"]
    for sl, ms, st_t in zip(slots, pick_targets, titles_s):
        ax_i = fig.add_subplot(sl)
        idx_ev = int(np.argmin(np.abs(ev_s - ms)))
        ev = san_events[idx_ev]
        rgb_on = _decompress_img_bytes(ev["rgb_jpg"], is_rgb=True).astype(np.float32)
        risk_u8 = _decompress_img_bytes(ev["risk_png"], is_rgb=False)
        heat = cv2.cvtColor(cv2.applyColorMap(risk_u8, cv2.COLORMAP_JET), cv2.COLOR_BGR2RGB).astype(np.float32)
        al = (0.15 + 0.55 * (risk_u8.astype(np.float32) / 255.0))[:, :, None]
        blend = np.clip(rgb_on * (1.0 - al) + heat * al, 0, 255).astype(np.uint8)
        ax_i.imshow(blend)
        ax_i.set_title(f"{st_t} | s={ev['s_m']:.0f} m SAN", fontsize=10.0, fontweight="bold")
        ax_i.axis("off")

    # Summary strip bottom-right.
    ax_txt = fig.add_subplot(gs[2, 1:])
    ax_txt.axis("off")
    cl_items = ", ".join(f"{k}:{v:+.2f}m" for k, v in list((metrics.get("clearances_m") or {}).items())[:8])
    cl_items2 = ", ".join(f"{k}:{v:+.2f}m" for k, v in list((metrics.get("clearances_m") or {}).items())[8:])
    summary = (
        f"实测全程闭环结果: goal_reached={metrics.get('goal_reached')}  |  实际路程={metrics.get('traveled_dist_m', 0):.1f} m  |  "
        f"累计爬升=+{metrics.get('climb_m', 0):.1f} m  |  耗时={metrics.get('wall_duration_s', 0)/60.0:.1f} min\n"
        f"感知与规划指标: live SAN={metrics.get('san_count', 0)} 帧 (平均 {metrics.get('san_mean_ms', 0):.1f} ms)  |  "
        f"VLM 先验更新={metrics.get('vlm_calls', 0)} 次  |  重规划={metrics.get('replans', 0)} 次  |  跌倒/恢复={metrics.get('recoveries', 0)} 次\n"
        f"姿态包络: max_roll={metrics.get('max_roll_deg', 0):.1f}°  max_pitch={metrics.get('max_pitch_deg', 0):.1f}°\n"
        f"隐患最小轮廓净距: {cl_items}\n"
        f"                  {cl_items2}"
    )
    ax_txt.text(0.02, 0.55, summary, va="center", ha="left", fontsize=9.8,
                bbox=dict(boxstyle="round,pad=0.6", facecolor="#f8fafc", edgecolor="#cbd5e1", lw=1.2))
    fig.suptitle("LingTu + SURFACE 2.2 km 复合盘山高原全要素闭环实测分析", fontsize=14.0, fontweight="bold")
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
    parser.add_argument("--sanity-150m", action="store_true")
    parser.add_argument("--sanity-hard", action="store_true")
    parser.add_argument("--run-full", action="store_true")
    parser.add_argument("--render-only", action="store_true")
    args = parser.parse_args()

    args.work_dir.mkdir(parents=True, exist_ok=True)
    args.artifact_dir.mkdir(parents=True, exist_ok=True)
    paths = _prepare_shared_assets(args.work_dir / "shared_assets")
    field = build_alpine_2km_field(args.work_dir / "scene_alpine_2km", paths)

    blender_client: BlenderPhotorealClient | None = None
    try:
        blender_client = BlenderPhotorealClient(args.blender_exe)
        if args.smoke:
            run_smoke(field, args.work_dir, args.san_url, args.vlm_model, args.softmax_temp, blender_client, samples=max(12, args.samples))
        if args.sanity_150m:
            run_closed_loop(
                field, args.work_dir, goal_s=162.0, run_tag="sanity_150m",
                san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                blender_client=blender_client, cycles_samples=4, save_bundle=False,
            )
            # Also prove full 2.2 km cold OctoPlanner3D route planning once inside sanity check!
            case_proof = args.work_dir / "proof_2km"
            if case_proof.exists():
                shutil.rmtree(case_proof, ignore_errors=True)
            case_proof.mkdir(parents=True, exist_ok=True)
            mr, mp, cb = _prepare_native_map(field, case_proof)
            base_full = _query_baseline_path(field, mr, mp, cb, case_proof, 0.56, field.goal_s)
            plen = float(np.sum(np.linalg.norm(np.diff(base_full, axis=0), axis=1))) if len(base_full) >= 2 else 0.0
            if plen < 2100.0:
                raise RuntimeError(f"Full 2.2 km OctoPlanner3D route proof too short: {plen:.1f} m")
            print(f"[sanity_150m] Full 2.2 km cold OctoPlanner3D route proof OK: {plen:.1f} m ({len(base_full)} poses)", flush=True)
        if args.sanity_hard:
            for seg_start, seg_goal, seg_tag, req_hz in (
                (265.0, 410.0, "sanity_turn1", "H03"),
                (1250.0, 1385.0, "sanity_bridge", "H09"),
                (1665.0, 1770.0, "sanity_pit12", "H12"),
            ):
                m_seg = run_closed_loop(
                    field, args.work_dir, start_s=seg_start, goal_s=seg_goal, run_tag=seg_tag,
                    san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                    blender_client=blender_client, cycles_samples=4, save_bundle=False,
                )
                if not m_seg.get("goal_reached"):
                    raise RuntimeError(f"{seg_tag} failed to reach goal: {m_seg}")
                if m_seg.get("recoveries", 0) != 0 or m_seg.get("max_roll_deg", 99.0) >= 15.0 or m_seg.get("max_abs_u_m", 99.0) >= 3.1:
                    raise RuntimeError(f"{seg_tag} stability/corridor check failed: {m_seg}")
                cl_hz = (m_seg.get("clearances_m") or {}).get(req_hz, -99.0)
                if cl_hz <= 0.0:
                    raise RuntimeError(f"{seg_tag} clearance on {req_hz} not positive: {m_seg}")
                print(f"[sanity_hard] {seg_tag} PASSED: {m_seg}", flush=True)
        if args.run_full:
            run_closed_loop(
                field, args.work_dir, goal_s=field.goal_s, run_tag="full_2km",
                san_url=args.san_url, vlm_model=args.vlm_model, softmax_temp=args.softmax_temp,
                blender_client=blender_client, cycles_samples=4, save_bundle=True,
            )
        if args.render_only:
            bundle_p = args.work_dir / "full_2km_bundle.pkl"
            render_expedition_visuals(
                field, bundle_p, args.artifact_dir, blender_client,
                cycles_samples=args.samples, fps=18,
            )
    finally:
        if blender_client is not None:
            blender_client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
