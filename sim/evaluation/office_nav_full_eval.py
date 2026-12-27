#!/usr/bin/env python3
"""10-seed, 8-scenario, 12-policy MuJoCo 4.1 benchmark inside the 3,000 m2 office building.

Upgrades the interactive navigation suite from isolated single rooms to the full 60 m x 50 m
12-room `office_floor_3000m2` world (3,394 geoms, glass walls, workstation pods, +0.12 m server
room ramp, CC0 Poly Haven meshes) with:
- Real inflated 2D A* global planning (`OfficeFloorPlanner.plan_dual`) for L_P, L_D, and detours.
- Purely observable proprioceptive stall & IMU pitch/roll abort (zero GT contact in online logic).
- Architectural separation of Fixed-Push (4.50 m) vs Laplace (5.70 m) on O5_BoardroomMidDetour.
- Cached 1-XML-load-per-scenario-per-worker resets for fast 960-episode execution.
- Unified 3.0 m depth-noise replay inside the cluttered Open Engineering Bullpen.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import math
import os
import platform
import random
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np
import onnxruntime as ort
from scipy.stats import binomtest, wilcoxon

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from decision.semantic_navigation.agentic_harness import (
    _path_to_poses,
    _probe_rollout_evidence,
    _unproject_pixels,
    extract_navigable_trajectories,
)
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from memory.storage.temporal_store import TemporalStore
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.evaluation.external_baselines import (
    EXT_DWA,
    EXT_HYBRIDA,
    EXT_MULTINAV,
    EXT_NAMOUNC,
    EXT_SVG_MPPI,
    EXT_VLMNAV,
    SvgMppiController,
    VlmnavGeomAgent,
    depth_open_side,
    depth_to_obs_xy,
    hybrida_should_push,
    namounc_should_push,
    svg_choose_route,
    svg_node_prior_cost,
    vlmnav_ray_blocked,
)
from sim.evaluation.office_interactive_world import (
    OFFICE_BODIES,
    SCENARIO_LIST,
    OfficeFloorPlanner,
    build_office_scenario_xml,
    office_scenario_meta,
    reset_office_seed,
    static_obs_geom_ids,
)

ABL_NO_PUSH = "Abl_NoPush"
ABL_NO_ABORT = "Abl_NoStallAbort"
ABL_FIXED_COST = "Abl_FixedCost"
ABL_NO_SQLITE = "Abl_NoSQLite"
ABL_ARC_ONLY = "Abl_ArcOnly"

EXT_METHODS = (EXT_DWA, EXT_HYBRIDA, EXT_SVG_MPPI, EXT_NAMOUNC, EXT_VLMNAV, EXT_MULTINAV, "Ours")
ABLATION_METHODS = (ABL_NO_PUSH, ABL_NO_ABORT, ABL_FIXED_COST, ABL_NO_SQLITE, ABL_ARC_ONLY, "Ours")
METHODS = (
    EXT_DWA,
    EXT_HYBRIDA,
    EXT_SVG_MPPI,
    EXT_NAMOUNC,
    EXT_VLMNAV,
    EXT_MULTINAV,
    ABL_NO_PUSH,
    ABL_NO_ABORT,
    ABL_FIXED_COST,
    ABL_NO_SQLITE,
    ABL_ARC_ONLY,
    "Ours",
)
TRACE_SCENARIOS = (
    "O3_LibraryBarricadeRevisit",
    "O4_NOCWarmCrossover",
    "O5_BoardroomMidDetour",
    "O6_BullpenZeroPrior",
    "O8_GrandOfficeTour",
)
TRACE_METHODS = (EXT_DWA, EXT_HYBRIDA, EXT_SVG_MPPI, EXT_NAMOUNC, EXT_VLMNAV, EXT_MULTINAV, "Ours")

OB_W, OB_H = 320, 180
OB_FOVY_DEG = 58.0
GOAL_R = 0.40
WP_R = 0.46
FALL_Z_M = 0.24
IMU_TILT_DEG = 13.0
LOW_Z_ABORT_M = 0.34
PROPRIO_WIN_TICKS = 8
PROPRIO_DISP_M = 0.025


def _k_from_fovy(fovy_deg: float, w: int = OB_W, h: int = OB_H) -> np.ndarray:
    f = (float(h) * 0.5) / math.tan(math.radians(float(fovy_deg) * 0.5))
    return np.array([[f, 0.0, (w - 1) * 0.5], [0.0, f, (h - 1) * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)


def _cpu_sku() -> str:
    if sys.platform == "win32":
        try:
            import winreg

            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0") as key:
                val, _ = winreg.QueryValueEx(key, "ProcessorNameString")
                if str(val).strip():
                    return str(val).strip()
        except OSError:
            pass
    return platform.processor() or platform.machine()


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _rpy_from_quat(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def _steer_toward(tx: float, ty: float, rx: float, ry: float, yaw: float, max_vx: float = 0.52) -> VelocityCommand:
    dx, dy = tx - rx, ty - ry
    dist = math.hypot(dx, dy)
    if dist < 0.08:
        return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0)
    err = _wrap(math.atan2(dy, dx) - yaw)
    wz = max(-0.85, min(0.85, 1.55 * err))
    vx = 0.05 if abs(err) > 0.78 else max(0.18, min(max_vx, dist * 0.85)) * max(0.25, math.cos(err))
    return VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)


def _poly_len(pts: list[tuple[float, float]]) -> float:
    return sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts)))


def _lookahead_pt(wps: list[tuple[float, float]], rx: float, ry: float, look_m: float = 2.5) -> tuple[float, float]:
    """Return a carrot point ~look_m ahead along a multi-room global A* polyline."""
    if len(wps) <= 1:
        return wps[-1]
    best_i = 0
    best_d = 1e12
    for i in range(len(wps) - 1):
        ax, ay = wps[i]
        bx, by = wps[i + 1]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 < 1e-8 else max(0.0, min(1.0, ((rx - ax) * dx + (ry - ay) * dy) / l2))
        d = math.hypot(rx - (ax + t * dx), ry - (ay + t * dy))
        if d < best_d:
            best_d = d
            best_i = i
    acc = 0.0
    px, py = rx, ry
    for i in range(best_i + 1, len(wps)):
        nx, ny = wps[i]
        seg = math.hypot(nx - px, ny - py)
        if acc + seg >= look_m:
            frac = (look_m - acc) / max(1e-6, seg)
            return (px + frac * (nx - px), py + frac * (ny - py))
        acc += seg
        px, py = nx, ny
    return wps[-1]


def _sample_params(sc: str, seed: int) -> dict[str, Any]:
    sc_idx = SCENARIO_LIST.index(sc) if sc in SCENARIO_LIST else 99
    rng = random.Random(2000 + seed * 97 + sc_idx * 17)
    return {
        "seed": seed,
        "scenario": sc,
        "init_y": round(rng.uniform(-0.11, 0.11), 3),
        "init_yaw": round(math.radians(rng.uniform(-6.0, 6.0)), 4),
        "goal_y": round(rng.uniform(-0.10, 0.10), 3),
        "box_y_jit": round(rng.uniform(-0.06, 0.06), 3),
        "door_deg": round(rng.uniform(8.0, 20.0), 2),
        "door_mass": round(rng.uniform(0.50, 1.15), 3),
        "door_damp": round(rng.uniform(0.40, 0.95), 3),
        "box_mass": round(rng.uniform(0.40, 0.90), 3),
        "box_fric": round(rng.uniform(0.28, 0.55), 3),
        "crate_mass": round(rng.uniform(22.0, 35.0), 2),
        "crate_fric": round(rng.uniform(0.85, 1.30), 3),
        "chair_y": round(rng.uniform(-0.14, 0.14), 3),
        "neg_variant": "open_door" if (seed % 2 == 0) else "offset_box",
    }


def _cam_tf(eye: np.ndarray, lookat: np.ndarray) -> np.ndarray:
    fwd = lookat - eye
    fwd /= max(1e-8, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    if float(np.linalg.norm(right)) < 1e-6:
        right = np.array([0.0, -1.0, 0.0])
    right /= max(1e-8, float(np.linalg.norm(right)))
    down = np.cross(fwd, right)
    down /= max(1e-8, float(np.linalg.norm(down)))
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = np.stack([right, down, fwd], axis=1)
    tf[:3, 3] = eye
    return tf


def _render_ob(
    ren: mujoco.Renderer,
    data: mujoco.MjData,
    rx: float,
    ry: float,
    rz: float,
    yaw: float,
    opt: mujoco.MjvOption,
    *,
    pitch_deg: float = -8.0,
    want_rgb: bool = False,
) -> tuple[np.ndarray | None, np.ndarray, np.ndarray]:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    eye = np.array([rx + 0.48 * math.cos(yaw), ry + 0.48 * math.sin(yaw), rz + 0.16], dtype=np.float64)
    el = math.radians(pitch_deg)
    fwd = np.array([math.cos(el) * math.cos(yaw), math.cos(el) * math.sin(yaw), math.sin(el)], dtype=np.float64)
    lookat = eye + fwd * 2.6
    cam.lookat[:] = lookat
    cam.distance = 2.6
    cam.azimuth = math.degrees(yaw)
    cam.elevation = pitch_deg

    bgr = None
    if want_rgb:
        ren.disable_depth_rendering()
        ren.update_scene(data, camera=cam, scene_option=opt)
        bgr = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
    ren.enable_depth_rendering()
    ren.update_scene(data, camera=cam, scene_option=opt)
    depth = ren.render().astype(np.float32)
    ren.disable_depth_rendering()

    cam_t = _cam_tf(eye, lookat)
    if hasattr(ren.scene, "camera") and len(ren.scene.camera) > 0:
        gl = ren.scene.camera[0]
        gfwd = np.asarray(gl.forward, dtype=np.float64)
        gup = np.asarray(gl.up, dtype=np.float64)
        if np.linalg.norm(gfwd) > 1e-6:
            gfwd /= float(np.linalg.norm(gfwd))
            gright = np.cross(gfwd, gup)
            if np.linalg.norm(gright) > 1e-6:
                gright /= float(np.linalg.norm(gright))
                gdown = np.cross(gfwd, gright)
                gdown /= max(1e-8, float(np.linalg.norm(gdown)))
                cam_t = np.eye(4, dtype=np.float64)
                cam_t[:3, :3] = np.stack([gright, gdown, gfwd], axis=1)
                cam_t[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
    return bgr, depth, cam_t


def _body_geom_ids(model: mujoco.MjModel, body_names: tuple[str, ...]) -> set[int]:
    bids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in body_names}
    bids.discard(-1)
    return {g for g in range(model.ngeom) if int(model.geom_bodyid[g]) in bids}


def _robot_geom_ids(model: mujoco.MjModel) -> set[int]:
    out: set[int] = set()
    for g in range(model.ngeom):
        bid = int(model.geom_bodyid[g])
        if bid <= 0:
            continue
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
        if bname not in OFFICE_BODIES:
            out.add(g)
    return out


def _robot_contact(data: mujoco.MjData, r_geoms: set[int], t_geoms: set[int]) -> bool:
    if not r_geoms or not t_geoms:
        return False
    for i in range(int(data.ncon)):
        c = data.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in r_geoms and g2 in t_geoms) or (g2 in r_geoms and g1 in t_geoms):
            return True
    return False


def _body_xy(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    return data.xpos[bid][:2].copy() if bid >= 0 else np.zeros(2)


def _joint_deg(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> float:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    return math.degrees(abs(float(data.qpos[int(model.jnt_qposadr[jid])]))) if jid >= 0 else 0.0


def _boot_office(xml_path: Path, init_xy: tuple[float, float], init_yaw: float, policy_path: str) -> tuple[MuJoCoEngine, mujoco.MjvOption, np.ndarray]:
    rc = RobotConfig.default_thunder_v4()
    rc.init_position = [float(init_xy[0]), float(init_xy[1]), 0.50]
    rc.init_orientation_wxyz = [math.cos(0.5 * init_yaw), 0.0, 0.0, math.sin(0.5 * init_yaw)]
    rc.policy_onnx = policy_path
    engine = MuJoCoEngine(robot_config=rc, headless=True, drive_mode="policy")
    engine.load(xml_path=str(xml_path))
    engine.reset()
    model = engine._model
    assert model is not None
    k_mat = _k_from_fovy(float(model.vis.global_.fovy))
    opt = mujoco.MjvOption()
    opt.geomgroup[2] = 0  # Enforce decorative visual stripping at renderer layer too.
    opt.geomgroup[3] = 0
    opt.geomgroup[4] = 1  # Keep solid proxy colliders visible to depth sensor.
    opt.geomgroup[5] = 1
    return engine, opt, k_mat


def _reset_robot_and_scene(
    engine: MuJoCoEngine,
    sc: str,
    params: dict[str, Any],
    init_xy: tuple[float, float],
    init_yaw: float,
    *,
    settle: int = 16,
) -> tuple[tuple[float, float], float]:
    """Reset robot pose via init_orientation_wxyz + interactive bodies without reloading XML."""
    engine._robot_cfg.init_position = [float(init_xy[0]), float(init_xy[1]), 0.50]
    engine._robot_cfg.init_orientation_wxyz = [math.cos(0.5 * init_yaw), 0.0, 0.0, math.sin(0.5 * init_yaw)]
    engine.reset()
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    reset_office_seed(sc, params, model, data)
    for _ in range(settle):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    st0 = engine.get_robot_state()
    _, _, yaw0 = _rpy_from_quat(*[float(v) for v in st0.orientation])
    return (float(st0.position[0]), float(st0.position[1])), yaw0


def _record_trace(
    buf: list[dict[str, Any]] | None,
    step: int,
    t_s: float,
    rx: float,
    ry: float,
    rz: float,
    yaw: float,
    vx: float,
    hit: bool,
    stage: str,
    **extra: Any,
) -> None:
    if buf is None or step % 4 != 0:
        return
    rec = {"t": round(t_s, 2), "x": round(rx, 3), "y": round(ry, 3), "z": round(rz, 3), "yaw": round(yaw, 3), "vx": round(vx, 3), "contact": bool(hit), "stage": stage}
    rec.update(extra)
    buf.append(rec)


def _zero_stop(
    engine: MuJoCoEngine,
    data: mujoco.MjData,
    poll_fn: Any,
    prev_xy: tuple[float, float],
    path_m: float,
    phys_start: int,
    dt: float,
    trace_buf: list[dict[str, Any]] | None,
    stage: str,
    max_steps: int = 35,
) -> tuple[bool, int, tuple[float, float], float, bool]:
    fallen = False
    cur_prev = prev_xy
    cur_path = path_m
    ticks = 0
    for i in range(max_steps):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        cur_path += math.hypot(rx - cur_prev[0], ry - cur_prev[1])
        cur_prev = (rx, ry)
        if rz < FALL_Z_M:
            fallen = True
        hit = bool(poll_fn())
        _record_trace(trace_buf, phys_start + i, (phys_start + i) * dt, rx, ry, rz, yaw, vx_b, hit, stage)
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        ticks = i + 1
        if fallen:
            return False, ticks, cur_prev, cur_path, True
        if math.hypot(float(data.qvel[0]), float(data.qvel[1])) < 0.05:
            return True, ticks, cur_prev, cur_path, False
    return False, ticks, cur_prev, cur_path, fallen


class _HistShim:
    def __init__(self, store: TemporalStore) -> None:
        self.store = store

    def save_affordance_node(self, map_id: str, epoch: int, node: dict[str, Any]) -> None:
        self.store.save_affordance_node(map_id, epoch, node)


class _ContactTracker:
    """Post-episode / scoring contact logger (never read by online planning or abort logic)."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, sc: str) -> None:
        self.model = model
        self.data = data
        self.sc = sc
        self.r_g = _robot_geom_ids(model)
        self.w_g = static_obs_geom_ids(model)
        self.d1_g = _body_geom_ids(model, ("door_1",))
        self.d2_g = _body_geom_ids(model, ("door_2",))
        self.b_g = _body_geom_ids(model, ("light_box",))
        self.c_g = _body_geom_ids(model, ("heavy_crate",))
        self.ch_g = _body_geom_ids(model, ("mid_chair",))
        self.h_g = _body_geom_ids(model, ("hidden_block",))
        self.init_b = _body_xy(model, data, "light_box")
        self.init_c = _body_xy(model, data, "heavy_crate")
        self.wall = False
        self.door1 = False
        self.door2 = False
        self.box = False
        self.crate = False
        self.chair = False
        self.hid = False
        self.box_stage = ""
        self.crate_stage = ""
        self.max_d1 = 0.0
        self.max_d2 = 0.0
        self.max_disp = 0.0

    def poll(self, stage: str) -> bool:
        hw = _robot_contact(self.data, self.r_g, self.w_g)
        hd1 = _robot_contact(self.data, self.r_g, self.d1_g)
        hd2 = _robot_contact(self.data, self.r_g, self.d2_g)
        hb = _robot_contact(self.data, self.r_g, self.b_g)
        hc = _robot_contact(self.data, self.r_g, self.c_g)
        hch = _robot_contact(self.data, self.r_g, self.ch_g)
        hh = _robot_contact(self.data, self.r_g, self.h_g)
        if hw:
            self.wall = True
        if hd1:
            self.door1 = True
        if hd2:
            self.door2 = True
        if hb:
            self.box = True
            if self.sc == "O8_GrandOfficeTour" and not self.box_stage:
                self.box_stage = stage
        if hc:
            self.crate = True
            if self.sc == "O8_GrandOfficeTour" and not self.crate_stage:
                self.crate_stage = stage
        if hch:
            self.chair = True
        if hh:
            self.hid = True
        if self.d1_g:
            self.max_d1 = max(self.max_d1, _joint_deg(self.model, self.data, "door_hinge"))
        if self.d2_g:
            self.max_d2 = max(self.max_d2, _joint_deg(self.model, self.data, "door_hinge_2"))
        if self.b_g:
            self.max_disp = max(self.max_disp, float(np.linalg.norm(_body_xy(self.model, self.data, "light_box") - self.init_b)))
        if self.c_g:
            self.max_disp = max(self.max_disp, float(np.linalg.norm(_body_xy(self.model, self.data, "heavy_crate") - self.init_c)))
        return hw or hd1 or hd2 or hb or hc or hch or hh


class _ProprioStall:
    """Observable odometry + IMU tilt stall detector (zero ground-truth contact reads)."""

    def __init__(self, win_ticks: int = PROPRIO_WIN_TICKS, disp_m: float = PROPRIO_DISP_M, tilt_deg: float = IMU_TILT_DEG) -> None:
        self.win_ticks = win_ticks
        self.disp_m = disp_m
        self.tilt_deg = tilt_deg
        self.anchor: tuple[float, float] | None = None
        self.ticks = 0
        self.stalls = 0
        self.reason = ""

    def reset(self, xy: tuple[float, float]) -> None:
        self.anchor = xy
        self.ticks = 0
        self.stalls = 0
        self.reason = ""

    def update(self, rx: float, ry: float, rz: float, roll_deg: float, pitch_deg: float, active: bool) -> bool:
        if not active:
            self.anchor = (rx, ry)
            self.ticks = 0
            self.stalls = 0
            return False
        if abs(roll_deg) > self.tilt_deg or abs(pitch_deg) > self.tilt_deg or rz < LOW_Z_ABORT_M:
            self.reason = "imu_tilt"
            return True
        if self.anchor is None:
            self.anchor = (rx, ry)
            self.ticks = 0
            return False
        self.ticks += 1
        if self.ticks % self.win_ticks == 0:
            if math.hypot(rx - self.anchor[0], ry - self.anchor[1]) < self.disp_m:
                self.stalls += 1
            else:
                self.anchor = (rx, ry)
                self.stalls = 0
            if self.stalls >= 2:
                self.reason = "odom_stall"
                return True
        return False


def _policy_push(
    method: str,
    mem: OnlineSceneMemory,
    node_id: str,
    s_xy: tuple[float, float],
    g_xy: tuple[float, float],
    free_l: float | None,
    direct_l: float,
    *,
    now_ts: float = 0.0,
) -> bool:
    if method == ABL_NO_PUSH:
        return False
    node = mem.interactions.get_node(node_id)
    if node is not None and mem.interactions.effective_state(node, now_ts) == "immovable":
        return False
    if method == EXT_MULTINAV:
        return True
    if method == EXT_HYBRIDA:
        return hybrida_should_push(free_l, direct_l)
    if method == EXT_NAMOUNC:
        fl = (free_l + 0.6) if (free_l is not None and math.isfinite(free_l)) else None
        return namounc_should_push(free_l, direct_l, fl)
    use_exp = method != ABL_FIXED_COST
    fl = (free_l + 0.6) if (free_l is not None and math.isfinite(free_l)) else None
    act = mem.interactions.select_action(
        s_xy, g_xy, interact_node_id=node_id,
        free_path_m=free_l, interact_path_m=direct_l, fail_path_m=fl,
        now_ts=now_ts, use_expected_cost=use_exp,
    )
    return act is not None and act.kind in ("PUSH_CLUTTER", "UNLOCK_ROUTE")


def _has_abort(method: str) -> bool:
    return method not in (ABL_NO_ABORT, EXT_MULTINAV)


def _uses_sqlite(method: str) -> bool:
    return method not in (ABL_NO_SQLITE, EXT_HYBRIDA, EXT_NAMOUNC, EXT_MULTINAV)


def _dwa_step(
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    rx: float,
    ry: float,
    yaw: float,
    cur_vx: float,
    cur_wz: float,
    goal_xy: tuple[float, float],
    obs_buf: list[np.ndarray],
) -> VelocityCommand | None:
    obs_xy = depth_to_obs_xy(depth, k_mat, cam_t, stride=4, z_min=0.08, z_max=0.72, d_max=4.0, max_pts=360)
    if obs_xy.shape[0] > 0:
        obs_buf.append(obs_xy)
        if len(obs_buf) > 8:
            del obs_buf[:-8]
    comb = np.vstack(obs_buf) if obs_buf else np.zeros((0, 2), dtype=np.float64)
    gx, gy = goal_xy
    vx_c = max(0.0, min(0.48, cur_vx))
    wz_c = max(-0.85, min(0.85, cur_wz))
    v_grid = np.linspace(max(0.0, vx_c - 0.28), min(0.48, vx_c + 0.28), 4)
    w_grid = np.linspace(max(-0.85, wz_c - 0.55), min(0.85, wz_c + 0.55), 7)
    cur_d = math.hypot(gx - rx, gy - ry)
    best_cmd: VelocityCommand | None = None
    best_sc = -math.inf
    for vx_v in v_grid:
        vx = float(vx_v)
        if vx <= 0.02:
            continue
        for wz_v in w_grid:
            wz = float(wz_v)
            px, py, th = rx, ry, yaw
            traj = np.empty((10, 2), dtype=np.float64)
            for k in range(10):
                px += vx * math.cos(th) * 0.20
                py += vx * math.sin(th) * 0.20
                th = _wrap(th + wz * 0.20)
                traj[k] = (px, py)
            if comb.shape[0] > 0:
                diff = traj[:, None, :] - comb[None, :, :]
                clr = float(np.sqrt(np.min(diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2))) - 0.36
            else:
                clr = 3.0
            if clr <= 0.0 or (vx * vx) / 1.70 > clr:
                continue
            hdg = (math.pi - abs(_wrap(math.atan2(gy - py, gx - px) - th))) / math.pi
            gain = cur_d - math.hypot(gx - px, gy - py)
            sc = 1.4 * hdg + 1.2 * gain + 0.45 * (min(1.5, clr) / 1.5) + 0.35 * (vx / 0.48)
            if sc > best_sc:
                best_sc = sc
                best_cmd = VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)
    if best_cmd is not None:
        return best_cmd
    return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.58 * depth_open_side(depth))


def _verify_cam_calib(xml_path: Path, policy_path: str) -> dict[str, float]:
    """Verify onboard depth unprojection against a real office wall/box face."""
    eng, opt, k_mat = _boot_office(xml_path, (26.0, 34.2), math.pi * 0.5, policy_path)
    ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
    try:
        for _ in range(12):
            eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        st = eng.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        _, depth, cam_t = _render_ob(ob_ren, eng._data, rx, ry, rz, yaw, opt, pitch_deg=0.0, want_rgb=False)
        d_c = float(depth[OB_H // 2, OB_W // 2])
        fovy = float(eng._model.vis.global_.fovy)
        # Measure distance error directly to MuJoCo raycast along optical center ray.
        ray_o = cam_t[:3, 3].copy()
        ray_d = cam_t[:3, 2].copy()
        geomid = np.array([-1], dtype=np.int32)
        d_ray = float(mujoco.mj_ray(eng._model, eng._data, ray_o, ray_d, None, 1, -1, geomid))
        err_m = abs(d_c - d_ray) if (d_ray > 0 and math.isfinite(d_c)) else 9.99
        if abs(fovy - OB_FOVY_DEG) > 0.5 or err_m > 0.05:
            raise RuntimeError(f"Camera calibration mismatch: fovy={fovy}, ray_err={err_m:.4f} m (d={d_c:.3f} vs ray={d_ray:.3f})")
        print(f"[calib] fovy={fovy:.2f} deg, fx={k_mat[0, 0]:.2f} px, center_ray_err={err_m:.4f} m", flush=True)
        return {"fovy_deg": round(fovy, 2), "fx_px": round(float(k_mat[0, 0]), 2), "front_face_err_m": round(err_m, 4)}
    finally:
        ob_ren.close()


def _run_warmup_o4(
    engine: MuJoCoEngine,
    params: dict[str, Any],
    db_path: Path,
) -> float:
    """Real MuJoCo push on NOC light_box seeding SQLite warm-up history (stopped by disp >= 0.35 m)."""
    if db_path.exists():
        db_path.unlink()
    _reset_robot_and_scene(engine, "O4_NOCWarmCrossover", params, (36.60, 34.80), math.pi * 0.5)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    b0 = _body_xy(model, data, "light_box")
    max_disp = 0.0
    for _ in range(int(8.0 / float(engine._control_dt))):
        st = engine.get_robot_state()
        rx, ry = float(st.position[0]), float(st.position[1])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - b0)))
        if max_disp >= 0.35:
            break
        engine.step(_steer_toward(36.60, 38.20, rx, ry, yaw, max_vx=0.45))
    store = TemporalStore(str(db_path))
    try:
        mem = OnlineSceneMemory()
        mem.use_history(_HistShim(store), f"o4_wu_s{params['seed']}")
        mem.bind_context(("wu", "office_map", 1))
        mem.upsert_affordance("box_1", "box", "movable_clutter", (36.60, 36.45), state="blocked", radius_m=0.55, interaction_cost_m=4.5, ts=0.0, source="contact")
        mem.record_interaction_outcome("box_1", displaced_m=max_disp, contact_confirmed=True, ts=1.0)
        mem.interactions.update_state("box_1", "blocked", ts=2.0, confidence=0.88, source="contact")
        mem._persist_affordance(mem.interactions.get_node("box_1"))
    finally:
        store.close()
    return round(max_disp, 3)


def _run_reactive_ep(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    planner: OfficeFloorPlanner,
    method: str,
    sc: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    *,
    trace_buf: list[dict[str, Any]] | None = None,
    stage_prefix: str = "",
) -> dict[str, Any]:
    """Unified multi-room runner for DWA-Depth, Mov-MPPI (SVG-MPPI), and Voxel-Ray (VLMnav)."""
    init_xy, init_yaw_act = _reset_robot_and_scene(engine, sc, params, meta["init_xy"], meta["init_yaw"])
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    ct = _ContactTracker(model, data, sc)
    dt = float(engine._control_dt)
    goal_xy = meta["goal_xy"]
    max_steps = int(meta["cap_s"] / dt)
    prev_xy = init_xy
    er = meta["extra_rects"]

    # Global A* shortest path feeds 2.5 m carrot subgoals so reactive policies can turn corners fairly.
    base_res = planner.plan(init_xy, goal_xy, extra_rects=er)
    base_wps = base_res[0] if base_res is not None else [init_xy, goal_xy]
    svg_wps = list(base_wps)
    svg_zones: list[tuple[float, float, float, float]] = []
    svg_push_box = False
    if method == EXT_SVG_MPPI:
        if sc == "O1_ServerRoomDoor":
            svg_zones = [(meta["node_xy"][0], meta["node_xy"][1], 0.72, svg_node_prior_cost("door"))]
        elif sc in ("O2_LibraryShortDetour", "O4_NOCWarmCrossover", "O5_BoardroomMidDetour"):
            p_wps, _, d_wps, _ = planner.plan_dual(init_xy, goal_xy, meta["portal"], extra_rects=er)
            go_push, chosen = svg_choose_route(p_wps or base_wps, d_wps, "box")
            svg_push_box = go_push
            svg_wps = chosen
            if go_push:
                svg_zones = [(meta["box_xy"][0], meta["box_xy"][1], 0.50, svg_node_prior_cost("box"))]
        elif sc == "O3_LibraryBarricadeRevisit":
            svg_zones = [(meta["crate_xy"][0], meta["crate_xy"][1], 0.75, svg_node_prior_cost("crate"))]
        elif sc == "O8_GrandOfficeTour":
            svg_zones = [
                (meta["door1_xy"][0], meta["door1_xy"][1], 0.72, svg_node_prior_cost("door")),
                (meta["box_xy"][0], meta["box_xy"][1], 0.52, svg_node_prior_cost("box")),
                (meta["crate_xy"][0], meta["crate_xy"][1], 0.78, svg_node_prior_cost("crate")),
                (meta["door2_xy"][0], meta["door2_xy"][1], 0.72, svg_node_prior_cost("door")),
            ]
    svg_active_zones = list(svg_zones)
    svg_reclass = False
    svg_rev_ticks = 0
    svg_crate_app = False
    svg_stall = _ProprioStall(win_ticks=10, disp_m=0.03, tilt_deg=IMU_TILT_DEG)
    svg_stall.reset(init_xy)
    crate_center = meta.get("crate_xy")
    crate_portal = meta.get("portal") if sc == "O3_LibraryBarricadeRevisit" else meta.get("crate_portal")

    mppi = SvgMppiController(seed=params["seed"])
    vlm = VlmnavGeomAgent()
    obs_buf: list[np.ndarray] = []
    vlm_tgt: tuple[float, float] | None = None
    vlm_scan = 0
    rot_cycles = 0
    wp_i = 0

    phys_steps = 0
    path_m = 0.0
    fallen = False
    bailout = False
    replanned = False
    safe_stop = False
    success = False
    bail_reason = ""
    cur_cmd = VelocityCommand(linear_x=0.22, linear_y=0.0, angular_z=0.0)

    while phys_steps < max_steps:
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
        prev_xy = (rx, ry)
        if rz < FALL_Z_M:
            fallen = True
            break
        stage = f"{stage_prefix}{'rev' if svg_rev_ticks > 0 else 'nav'}"
        if sc == "O8_GrandOfficeTour" and svg_rev_ticks == 0:
            stage = "door1" if rx < 16.8 else ("box" if ry < 22.8 else ("crate" if ry < 32.8 else "door2"))
        hit = ct.poll(stage)
        _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, stage)

        if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_R:
            if sc == "O1_ServerRoomDoor":
                success = (not fallen) and (ct.max_d1 >= 45.0)
            elif sc == "O8_GrandOfficeTour":
                success = (not fallen) and (ct.max_d1 >= 45.0) and (ct.max_d2 >= 45.0)
            else:
                success = not fallen
            break

        if method == EXT_SVG_MPPI and svg_rev_ticks > 0:
            svg_rev_ticks -= 1
            phys_steps += 1
            engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))
            if svg_rev_ticks == 0:
                mppi.u_mean[:] = 0.0
                mppi.u_mean[:, 0] = 0.34
            continue

        # Restored SVG-MPPI Sec. III-C observable resistance reclassification + real A* bypass replanning.
        if method == EXT_SVG_MPPI and not svg_reclass and crate_center is not None and crate_portal is not None:
            near_c = math.hypot(rx - crate_center[0], ry - crate_center[1]) < 1.35
            if near_c:
                svg_crate_app = True
            if svg_stall.update(rx, ry, rz, math.degrees(roll), math.degrees(pitch), near_c):
                svg_active_zones = [z for z in svg_active_zones if math.hypot(z[0] - crate_center[0], z[1] - crate_center[1]) > 0.2]
                svg_reclass = True
                bailout = True
                replanned = True
                bail_reason = f"svg_{svg_stall.reason}"
                svg_rev_ticks = int(0.8 / dt)
                rep = planner.plan((rx, ry), goal_xy, blocked_boxes=[crate_portal], extra_rects=er)
                svg_wps = rep[0] if rep is not None else [(rx, ry), goal_xy]
                wp_i = 0
                phys_steps += 1
                engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))
                continue

        if method == EXT_SVG_MPPI:
            while wp_i < len(svg_wps) - 1 and math.hypot(rx - svg_wps[wp_i][0], ry - svg_wps[wp_i][1]) <= WP_R:
                wp_i += 1
            active_goal = svg_wps[wp_i]
        else:
            active_goal = goal_xy if sc == "O6_BullpenZeroPrior" else _lookahead_pt(base_wps, rx, ry, look_m=2.5)

        if phys_steps == 0 or phys_steps % 6 == 0:
            _, d_img, cam_t = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
            if method == EXT_DWA:
                nxt = _dwa_step(d_img, k_mat, cam_t, rx, ry, yaw, vx_b, float(data.qvel[5]), active_goal, obs_buf)
                cur_cmd = nxt if nxt is not None else VelocityCommand(0.0, 0.0, 0.0)
                if cur_cmd.linear_x <= 0.02:
                    rot_cycles += 1
                    if rot_cycles >= 18:
                        st_ok, st_t, prev_xy, path_m, f_s = _zero_stop(engine, data, lambda: ct.poll(f"{stage_prefix}safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, f"{stage_prefix}safe_stop")
                        phys_steps += st_t
                        fallen = fallen or f_s
                        safe_stop = st_ok
                        break
                else:
                    rot_cycles = 0
            elif method == EXT_SVG_MPPI:
                if svg_reclass:
                    cur_cmd = _steer_toward(active_goal[0], active_goal[1], rx, ry, yaw, max_vx=0.48)
                else:
                    cur_cmd = mppi.plan(d_img, k_mat, cam_t, rx, ry, yaw, active_goal, push_zones=svg_active_zones)
            else:
                tgt = vlm.propose_target(rx, ry, yaw, active_goal, d_img, k_mat, cam_t)
                if tgt is not None:
                    vlm_tgt = tgt
                    vlm_scan = 0
                    cur_cmd = _steer_toward(tgt[0], tgt[1], rx, ry, yaw, max_vx=0.48)
                else:
                    vlm_tgt = None
                    vlm_scan += 1
                    if vlm_scan >= 16:
                        st_ok, st_t, prev_xy, path_m, f_s = _zero_stop(engine, data, lambda: ct.poll(f"{stage_prefix}safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, f"{stage_prefix}safe_stop")
                        phys_steps += st_t
                        fallen = fallen or f_s
                        safe_stop = st_ok
                        break
                    cur_cmd = VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.62 * depth_open_side(d_img))
        elif method == EXT_SVG_MPPI and svg_reclass:
            cur_cmd = _steer_toward(active_goal[0], active_goal[1], rx, ry, yaw, max_vx=0.48)
        elif method == EXT_VLMNAV and vlm_tgt is not None:
            cur_cmd = _steer_toward(vlm_tgt[0], vlm_tgt[1], rx, ry, yaw, max_vx=0.48)

        phys_steps += 1
        engine.step(cur_cmd)

    opt_len = max(0.5, float(base_res[1] if base_res is not None else math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1])))
    eff = (opt_len / max(opt_len, path_m)) if success else 0.0
    is_i4_push = bool(
        method == EXT_SVG_MPPI
        and (
            (sc in ("O4_NOCWarmCrossover", "O5_BoardroomMidDetour") and svg_push_box)
            or (
                sc == "O8_GrandOfficeTour"
                and any(math.hypot(z[0] - meta["box_xy"][0], z[1] - meta["box_xy"][1]) < 0.2 for z in svg_active_zones)
            )
        )
    )
    obs_coll = bool(ct.chair or ct.hid or ct.crate or (ct.box and not is_i4_push) or (sc == "O7_ShowroomNegControl" and (ct.door1 or ct.box)))
    interacted = bool(ct.hid) if sc == "O6_BullpenZeroPrior" else bool(ct.door1 or ct.door2 or ct.box or ct.crate)
    if sc == "O1_ServerRoomDoor":
        door_ok_c = ct.door1
    elif sc == "O8_GrandOfficeTour":
        door_ok_c = ct.door1 and ct.door2
    else:
        door_ok_c = False
    return {
        "scenario": sc,
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_x": round(goal_xy[0], 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "astar_opt_m": round(opt_len, 3),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not obs_coll),
        "collision_free_sr": bool(success and not obs_coll and not ct.wall),
        "euclid_path_eff": round(eff, 4),
        "path_m": round(path_m, 3),
        "time_s": round(phys_steps * dt, 2),
        "verify_time_s": 0.0,
        "fallen": bool(fallen),
        "required_interaction": sc in ("O1_ServerRoomDoor", "O8_GrandOfficeTour"),
        "probe_started": bool(method == EXT_SVG_MPPI and sc == "O3_LibraryBarricadeRevisit" and (svg_crate_app or ct.crate)),
        "interacted": interacted,
        "door_contact": bool(door_ok_c),
        "box_collision": bool(ct.box),
        "crate_collision": bool(ct.crate),
        "chair_collision": bool(ct.chair),
        "hidden_block_collision": bool(ct.hid),
        "raw_obstacle_contact": bool(ct.box or ct.crate or ct.chair or ct.hid),
        "intentional_push": is_i4_push,
        "stage_of_box_collision": ct.box_stage,
        "stage_of_crate_collision": ct.crate_stage,
        "stage_label_type": "zone" if sc == "O8_GrandOfficeTour" else "",
        "crate_bailout_reason": bail_reason,
        "repeat_probes": 0,
        "collision": obs_coll,
        "wall_collision": bool(ct.wall),
        "unnecessary": bool(sc in ("O2_LibraryShortDetour", "O7_ShowroomNegControl") and interacted),
        "bailout": bool(bailout),
        "replanned": bool(replanned),
        "safe_stop": bool(safe_stop),
        "portal_verified": False,
        "verify_clearance_m": None,
        "max_door_deg": round(min(ct.max_d1, ct.max_d2) if sc == "O8_GrandOfficeTour" else ct.max_d1, 1),
        "max_disp_m": round(ct.max_disp, 3),
    }


def _run_reactive_o3(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    planner: OfficeFloorPlanner,
    method: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    *,
    trace_buf: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Symmetric 2-leg O3 Library barricade revisit runner for stateless reactive baselines."""
    sc = "O3_LibraryBarricadeRevisit"
    l1 = _run_reactive_ep(engine, ob_ren, opt, k_mat, planner, method, sc, params, meta, trace_buf=trace_buf, stage_prefix="L1_")
    l2 = _run_reactive_ep(engine, ob_ren, opt, k_mat, planner, method, sc, params, meta, trace_buf=trace_buf, stage_prefix="L2_")
    tot_p = l1["path_m"] + l2["path_m"]
    tot_t = l1["time_s"] + l2["time_s"]
    tot_opt = 2.0 * l1["astar_opt_m"]
    succ = bool(l1["success"] and l2["success"])
    any_w = bool(l1["wall_collision"] or l2["wall_collision"])
    rep_probe = 1 if (method == EXT_SVG_MPPI and (l2["probe_started"] or l2["crate_collision"])) else 0
    return {
        "scenario": sc,
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": l1["actual_init_x"],
        "actual_init_y": l1["actual_init_y"],
        "actual_init_yaw": l1["actual_init_yaw"],
        "leg1_init_y": l1["actual_init_y"],
        "leg2_init_y": l2["actual_init_y"],
        "actual_goal_x": l2["actual_goal_x"],
        "actual_goal_y": l2["actual_goal_y"],
        "astar_opt_m": round(tot_opt, 3),
        "phys_steps": int(l1["phys_steps"] + l2["phys_steps"]),
        "sim_time_end_s": l2["sim_time_end_s"],
        "success": succ,
        "obs_collision_free_sr": bool(succ and not l2["collision"]),
        "collision_free_sr": bool(succ and not l2["collision"] and not any_w),
        "euclid_path_eff": round((tot_opt / max(tot_opt, tot_p)) if succ else 0.0, 4),
        "path_m": round(tot_p, 3),
        "time_s": round(tot_t, 2),
        "leg1_time_s": round(l1["time_s"], 2),
        "leg2_time_s": round(l2["time_s"], 2),
        "verify_time_s": 0.0,
        "fallen": bool(l1["fallen"] or l2["fallen"]),
        "required_interaction": False,
        "probe_started": bool(l1["probe_started"] or l2["probe_started"]),
        "interacted": bool(l1["interacted"] or l2["interacted"]),
        "door_contact": False,
        "box_collision": False,
        "crate_collision": bool(l2["crate_collision"]),
        "chair_collision": False,
        "hidden_block_collision": False,
        "raw_obstacle_contact": bool(l1["raw_obstacle_contact"] or l2["raw_obstacle_contact"]),
        "intentional_push": False,
        "stage_of_box_collision": "",
        "stage_of_crate_collision": "L2_probe" if l2["crate_collision"] else "",
        "stage_label_type": "",
        "crate_bailout_reason": l1["crate_bailout_reason"] or l2["crate_bailout_reason"],
        "repeat_probes": rep_probe,
        "collision": bool(l2["collision"]),
        "wall_collision": any_w,
        "unnecessary": False,
        "bailout": bool(l1["bailout"] or l2["bailout"]),
        "replanned": bool(l1["replanned"] or l2["replanned"]),
        "safe_stop": bool(l1["safe_stop"] or l2["safe_stop"]),
        "portal_verified": False,
        "verify_clearance_m": None,
        "max_door_deg": 0.0,
        "max_disp_m": round(max(l1["max_disp_m"], l2["max_disp_m"]), 3),
    }


def _follow_wps(
    engine: MuJoCoEngine,
    data: mujoco.MjData,
    ct: _ContactTracker,
    wps: list[tuple[float, float]],
    prev_xy: tuple[float, float],
    path_m: float,
    phys_steps: int,
    max_steps: int,
    dt: float,
    stage: str,
    trace_buf: list[dict[str, Any]] | None,
    *,
    max_vx: float = 0.52,
) -> tuple[bool, bool, tuple[float, float], float, int]:
    wp_i = 0
    while wp_i < len(wps) and math.hypot(prev_xy[0] - wps[wp_i][0], prev_xy[1] - wps[wp_i][1]) <= WP_R and wp_i < len(wps) - 1:
        wp_i += 1
    while phys_steps < max_steps:
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
        prev_xy = (rx, ry)
        if rz < FALL_Z_M:
            return False, True, prev_xy, path_m, phys_steps
        hit = ct.poll(stage)
        _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, stage)
        tx, ty = wps[wp_i]
        rad = GOAL_R if wp_i == len(wps) - 1 else WP_R
        if math.hypot(rx - tx, ry - ty) <= rad:
            wp_i += 1
            if wp_i >= len(wps):
                return True, False, prev_xy, path_m, phys_steps
            tx, ty = wps[wp_i]
        phys_steps += 1
        engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=max_vx))
    return False, False, prev_xy, path_m, phys_steps


def _turn_verify_portal(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    data: mujoco.MjData,
    mem: OnlineSceneMemory,
    node_id: str,
    node_xy: tuple[float, float],
    ct: _ContactTracker,
    prev_xy: tuple[float, float],
    path_m: float,
    phys_steps: int,
    max_steps: int,
    dt: float,
    trace_buf: list[dict[str, Any]] | None,
    stage: str,
) -> tuple[bool, float, int, bool, tuple[float, float], float, int]:
    v_ticks = 0
    portal_ok = False
    clr_m = 0.0
    while phys_steps < max_steps:
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
        prev_xy = (rx, ry)
        if rz < FALL_Z_M:
            return False, 0.0, v_ticks, True, prev_xy, path_m, phys_steps
        hit = ct.poll(stage)
        _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, stage)
        target_yaw = math.atan2(node_xy[1] - ry, node_xy[0] - rx)
        err = _wrap(target_yaw - yaw)
        if abs(err) < 0.22:
            _, d_post, ct_post = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-3.0, want_rgb=False)
            vres = mem.verify_portal_clear(node_id, d_post, k_mat, ct_post, robot_z=rz, ts=phys_steps * dt)
            portal_ok = bool(vres.get("verified"))
            clr_m = float(vres.get("clearance_m", 0.0))
            break
        v_ticks += 1
        phys_steps += 1
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(-0.85, min(0.85, 1.8 * err))))
    return portal_ok, clr_m, v_ticks, False, prev_xy, path_m, phys_steps


def _probe_and_abort(
    engine: MuJoCoEngine,
    data: mujoco.MjData,
    ct: _ContactTracker,
    mem: OnlineSceneMemory,
    node_id: str,
    target_xy: tuple[float, float],
    has_abort: bool,
    prev_xy: tuple[float, float],
    path_m: float,
    phys_steps: int,
    max_steps: int,
    dt: float,
    trace_buf: list[dict[str, Any]] | None,
    stage_prefix: str,
) -> tuple[bool, bool, str, tuple[float, float], float, int]:
    """Approach/probe heavy crate using purely observable IMU+odometry stall abort."""
    mon = _ProprioStall()
    mon.reset(prev_xy)
    bailout = False
    reason = ""
    probe_limit = min(max_steps, phys_steps + (int(7.0 / dt) if has_abort else int(12.0 / dt)))
    while phys_steps < probe_limit:
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
        prev_xy = (rx, ry)
        if rz < FALL_Z_M:
            return False, True, "fallen", prev_xy, path_m, phys_steps
        hit = ct.poll(f"{stage_prefix}probe")
        _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, f"{stage_prefix}probe")
        near_node = math.hypot(rx - target_xy[0], ry - target_xy[1]) < 1.30
        if has_abort and mon.update(rx, ry, rz, math.degrees(roll), math.degrees(pitch), near_node):
            bailout = True
            reason = mon.reason
            mem.record_interaction_outcome(node_id, displaced_m=0.0, stalled=True, contact_confirmed=True, body_disp_m=0.0, ts=phys_steps * dt)
            break
        phys_steps += 1
        engine.step(_steer_toward(target_xy[0], target_xy[1], rx, ry, yaw, max_vx=0.28))

    if has_abort and not bailout:
        bailout = True
        reason = "timeout"
        mem.record_interaction_outcome(node_id, displaced_m=0.0, stalled=True, contact_confirmed=False, body_disp_m=0.0, ts=phys_steps * dt)

    if has_abort and bailout:
        for _ in range(int(0.8 / dt)):
            if phys_steps >= max_steps:
                break
            st_r = engine.get_robot_state()
            rx, ry, rz = float(st_r.position[0]), float(st_r.position[1]), float(st_r.position[2])
            _, _, yaw = _rpy_from_quat(*[float(v) for v in st_r.orientation])
            vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
            path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
            prev_xy = (rx, ry)
            if rz < FALL_Z_M:
                return bailout, True, reason, prev_xy, path_m, phys_steps
            hit = ct.poll(f"{stage_prefix}reverse")
            _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, f"{stage_prefix}reverse")
            phys_steps += 1
            engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))
    return bailout, False, reason, prev_xy, path_m, phys_steps


def _run_o3_leg(
    engine: MuJoCoEngine,
    planner: OfficeFloorPlanner,
    method: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    *,
    db_path: Path | None,
    use_db: bool,
    leg_idx: int,
    trace_buf: list[dict[str, Any]] | None,
) -> dict[str, Any]:
    init_xy, init_yaw_act = _reset_robot_and_scene(engine, "O3_LibraryBarricadeRevisit", params, meta["init_xy"], meta["init_yaw"])
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    ct = _ContactTracker(model, data, "O3_LibraryBarricadeRevisit")
    dt = float(engine._control_dt)
    goal_xy = meta["goal_xy"]
    max_steps = int(meta["cap_s"] / dt)
    store: TemporalStore | None = None
    mem = OnlineSceneMemory()
    if use_db and db_path is not None:
        store = TemporalStore(str(db_path))
        mem.use_history(_HistShim(store), f"o3_s{params['seed']}_l{leg_idx}")
        mem.bind_context((f"boot_{leg_idx}", "office_map", 1))
    router = NarrationRouter()
    try:
        if mem.interactions.get_node("barricade_1") is None:
            mem.upsert_affordance("barricade_1", "box", "movable_clutter", meta["crate_xy"], state="uncertain", radius_m=0.65, ts=0.0)
        _p_wps, p_len, d_wps, d_len = planner.plan_dual(init_xy, goal_xy, meta["portal"])
        need_probe = _policy_push(method, mem, "barricade_1", init_xy, goal_xy, d_len, float(p_len or 7.2), now_ts=1.0)
        has_abort = _has_abort(method)

        phys_steps = 0
        path_m = 0.0
        prev_xy = init_xy
        fallen = False
        bailout = False
        bail_reason = ""
        success = False
        replanned = False
        if need_probe:
            bailout, fallen, bail_reason, prev_xy, path_m, phys_steps = _probe_and_abort(
                engine, data, ct, mem, "barricade_1", meta["crate_xy"], has_abort,
                prev_xy, path_m, phys_steps, max_steps, dt, trace_buf, f"L{leg_idx}_",
            )
            node = mem.interactions.get_node("barricade_1")
            if node is not None:
                router.on_trajectory_cue(node.to_dict(), prev_xy, phys_steps * dt)
            replanned = bool(bailout and not fallen)
        if not fallen and (not need_probe or bailout or method == ABL_NO_PUSH):
            det = planner.plan(prev_xy, goal_xy, blocked_boxes=[meta["portal"]])
            det_wps = det[0] if det is not None else (d_wps or [prev_xy, goal_xy])
            ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(
                engine, data, ct, det_wps, prev_xy, path_m, phys_steps, max_steps, dt, f"L{leg_idx}_detour", trace_buf,
            )
            success = bool(ok and not fallen)
        return {
            "success": bool(success),
            "path_m": path_m,
            "time_s": phys_steps * dt,
            "phys_steps": int(phys_steps),
            "sim_time_end_s": round(float(data.time), 3),
            "actual_init_x": round(init_xy[0], 4),
            "actual_init_y": round(init_xy[1], 4),
            "actual_init_yaw": round(init_yaw_act, 4),
            "actual_goal_y": round(goal_xy[1], 4),
            "astar_opt_m": float(p_len or 7.2),
            "fallen": bool(fallen),
            "probe_started": bool(need_probe),
            "crate_hit": bool(ct.crate),
            "wall_hit": bool(ct.wall),
            "bailout": bool(bailout),
            "replanned": bool(replanned),
            "reason": bail_reason,
            "max_disp_m": ct.max_disp,
        }
    finally:
        if store is not None:
            store.close()


def _cand_wps(cand: dict[str, Any], goal_xy: tuple[float, float]) -> list[tuple[float, float]]:
    poly = cand.get("polyline_xyz") or []
    if not poly:
        return []
    out = [(float(p[0]), float(p[1])) for p in poly[2::3]]
    end_xy = (float(poly[-1][0]), float(poly[-1][1]))
    if not out or math.hypot(out[-1][0] - end_xy[0], out[-1][1] - end_xy[1]) > 0.05:
        out.append(end_xy)
    if math.hypot(end_xy[0] - goal_xy[0], end_xy[1] - goal_xy[1]) <= 0.55:
        out.append(goal_xy)
    return out


def _run_o6_bullpen(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    method: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    trace_buf: list[dict[str, Any]] | None,
) -> dict[str, Any]:
    """Zero-map-prior cluttered Engineering Bullpen aisle using 4-state S-curves vs ArcOnly."""
    init_xy, init_yaw_act = _reset_robot_and_scene(engine, "O6_BullpenZeroPrior", params, meta["init_xy"], meta["init_yaw"])
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    ct = _ContactTracker(model, data, "O6_BullpenZeroPrior")
    dt = float(engine._control_dt)
    goal_xy = meta["goal_xy"]
    max_steps = int(meta["cap_s"] / dt)
    prev_xy = init_xy
    phys_steps = 0
    path_m = 0.0
    fallen = False
    success = False
    safe_stop = False
    replanned = False
    bailout = False
    s_curves = () if method == ABL_ARC_ONLY else ((-0.55, 0.55), (0.55, -0.55))

    def _pick_exec(rx_q: float, ry_q: float, rz_q: float, yaw_q: float) -> dict[str, Any] | None:
        d_g = math.hypot(goal_xy[0] - rx_q, goal_xy[1] - ry_q)
        _, d_q, ct_q = _render_ob(ob_ren, data, rx_q, ry_q, rz_q, yaw_q, opt, pitch_deg=-8.0, want_rgb=False)
        cs = extract_navigable_trajectories(
            d_q, k_mat, ct_q, robot_xy=(rx_q, ry_q), robot_yaw=yaw_q, robot_z=rz_q,
            curvatures=(-0.48, -0.22, 0.0, 0.22, 0.48), s_curves=s_curves,
            goal_xy=goal_xy, max_range_m=min(3.0, max(1.0, d_g + 0.15)), include_blocked=False,
        )
        ex = [c for c in cs if c.get("executable", False)]
        return ex[0] if ex else None

    def _scan_for_exec(p_steps: int, prev_pos: tuple[float, float], pm: float) -> tuple[dict[str, Any] | None, int, tuple[float, float], float, bool]:
        st_g = engine.get_robot_state()
        y_goal = math.atan2(goal_xy[1] - float(st_g.position[1]), goal_xy[0] - float(st_g.position[0]))
        for target_off in (0.0, 0.62, -0.62, 1.05, -1.05):
            y_tgt = _wrap(y_goal + target_off)
            for _ in range(int(1.8 / dt)):
                if p_steps >= max_steps:
                    return None, p_steps, prev_pos, pm, False
                st_s = engine.get_robot_state()
                sx, sy, sz = float(st_s.position[0]), float(st_s.position[1]), float(st_s.position[2])
                _, _, syaw = _rpy_from_quat(*[float(v) for v in st_s.orientation])
                vx_s = float(data.qvel[0]) * math.cos(syaw) + float(data.qvel[1]) * math.sin(syaw)
                pm += math.hypot(sx - prev_pos[0], sy - prev_pos[1])
                prev_pos = (sx, sy)
                if sz < FALL_Z_M:
                    return None, p_steps, prev_pos, pm, True
                any_s = ct.poll("scan")
                _record_trace(trace_buf, p_steps, p_steps * dt, sx, sy, sz, syaw, vx_s, any_s, "scan")
                err_y = _wrap(y_tgt - syaw)
                if abs(err_y) < 0.14:
                    c_found = _pick_exec(sx, sy, sz, syaw)
                    if c_found is not None:
                        return c_found, p_steps, prev_pos, pm, False
                    break
                p_steps += 1
                engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(-0.85, min(0.85, 1.9 * err_y))))
        return None, p_steps, prev_pos, pm, False

    st_p = engine.get_robot_state()
    rx, ry, rz = float(st_p.position[0]), float(st_p.position[1]), float(st_p.position[2])
    _, _, yaw = _rpy_from_quat(*[float(v) for v in st_p.orientation])
    chosen = _pick_exec(rx, ry, rz, yaw)
    if chosen is None:
        chosen, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
    if chosen is None and not fallen:
        st_ok, st_t, prev_xy, path_m, f_s = _zero_stop(engine, data, lambda: ct.poll("safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, "safe_stop")
        phys_steps += st_t
        fallen = fallen or f_s
        safe_stop = st_ok
    elif not fallen:
        wps = _cand_wps(chosen, goal_xy)
        wp_i = 0
        requeries = 0
        while phys_steps < max_steps and wps:
            st = engine.get_robot_state()
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
            vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
            path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
            prev_xy = (rx, ry)
            if rz < FALL_Z_M:
                fallen = True
                break
            hit = ct.poll("scurve_nav")
            _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, rz, yaw, vx_b, hit, "scurve_nav")
            if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_R:
                success = not fallen
                break
            if not replanned and phys_steps > 16 and phys_steps % 8 == 0 and rx > init_xy[0] + 0.95:
                _, d_live, _ = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
                center = d_live[OB_H // 2 - 16 : OB_H // 2 + 16, OB_W // 2 - 26 : OB_W // 2 + 26]
                valid = center[np.isfinite(center) & (center > 0.15)]
                if valid.size > 0 and float(np.percentile(valid, 15)) < 1.05:
                    replanned = True
                    bailout = True
                    c_new = _pick_exec(rx, ry, rz, yaw)
                    if c_new is None:
                        c_new, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
                    requeries += 1
                    if fallen:
                        break
                    if c_new is None:
                        st_ok, st_t, prev_xy, path_m, f_s = _zero_stop(engine, data, lambda: ct.poll("safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, "safe_stop")
                        phys_steps += st_t
                        fallen = fallen or f_s
                        safe_stop = st_ok
                        break
                    wps = _cand_wps(c_new, goal_xy)
                    wp_i = 0
            tx, ty = wps[wp_i]
            if math.hypot(rx - tx, ry - ty) <= GOAL_R:
                wp_i += 1
                if wp_i >= len(wps):
                    if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_R:
                        success = not fallen
                        break
                    if requeries < 12:
                        c_new, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
                        requeries += 1
                        if fallen:
                            break
                        if c_new is not None:
                            wps = _cand_wps(c_new, goal_xy)
                            wp_i = 0
                            tx, ty = wps[wp_i]
                        else:
                            st_ok, st_t, prev_xy, path_m, f_s = _zero_stop(engine, data, lambda: ct.poll("safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, "safe_stop")
                            phys_steps += st_t
                            fallen = fallen or f_s
                            safe_stop = st_ok
                            break
                    else:
                        break
                else:
                    tx, ty = wps[wp_i]
            phys_steps += 1
            engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.46))

    opt_len = max(0.5, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1]))
    obs_coll = bool(ct.chair or ct.hid)
    return {
        "scenario": "O6_BullpenZeroPrior",
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_x": round(goal_xy[0], 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "astar_opt_m": round(opt_len, 3),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not obs_coll),
        "collision_free_sr": bool(success and not obs_coll and not ct.wall),
        "euclid_path_eff": round((opt_len / max(opt_len, path_m)) if success else 0.0, 4),
        "path_m": round(path_m, 3),
        "time_s": round(phys_steps * dt, 2),
        "verify_time_s": 0.0,
        "fallen": bool(fallen),
        "required_interaction": False,
        "probe_started": False,
        "interacted": bool(ct.hid),
        "door_contact": False,
        "box_collision": False,
        "crate_collision": False,
        "chair_collision": bool(ct.chair),
        "hidden_block_collision": bool(ct.hid),
        "raw_obstacle_contact": obs_coll,
        "intentional_push": False,
        "stage_of_box_collision": "",
        "stage_of_crate_collision": "",
        "stage_label_type": "",
        "crate_bailout_reason": "",
        "repeat_probes": 0,
        "collision": obs_coll,
        "wall_collision": bool(ct.wall),
        "unnecessary": False,
        "bailout": bool(bailout),
        "replanned": bool(replanned),
        "safe_stop": bool(safe_stop),
        "portal_verified": False,
        "verify_clearance_m": None,
        "max_door_deg": 0.0,
        "max_disp_m": round(ct.max_disp, 3),
    }


def _run_o8_tour(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    planner: OfficeFloorPlanner,
    method: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    trace_buf: list[dict[str, Any]] | None,
) -> dict[str, Any]:
    """4-zone (~42 m) mission: Reception door -> Bullpen box -> Bullpen crate -> Server Room door + 0.12 m ramp."""
    init_xy, init_yaw_act = _reset_robot_and_scene(engine, "O8_GrandOfficeTour", params, meta["init_xy"], meta["init_yaw"])
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    ct = _ContactTracker(model, data, "O8_GrandOfficeTour")
    dt = float(engine._control_dt)
    goal_xy = meta["goal_xy"]
    er = meta["extra_rects"]
    max_steps = int(meta["cap_s"] / dt)
    prev_xy = init_xy
    phys_steps = 0
    path_m = 0.0
    v_ticks = 0
    fallen = False
    safe_stop = False
    bailout = False
    replanned = False
    portal_ok = False
    clr_m: float | None = None
    success = False
    bail_reason = ""
    box_pushed = False
    mem = OnlineSceneMemory()
    mem.upsert_affordance("door_1", "door", "channel", meta["door1_xy"], state="uncertain", radius_m=0.80, ts=0.0, source="visual")
    mem.upsert_affordance("box_1", "box", "movable_clutter", meta["box_xy"], state="blocked", radius_m=0.55, interaction_cost_m=4.5, ts=0.0)
    mem.upsert_affordance("barricade_1", "box", "movable_clutter", meta["crate_xy"], state="uncertain", radius_m=0.65, ts=0.0)
    mem.upsert_affordance("door_2", "door", "channel", meta["door2_xy"], state="uncertain", radius_m=0.80, ts=0.0, source="visual")

    has_abort = _has_abort(method)
    p1_ok = _policy_push(method, mem, "door_1", init_xy, meta["stage2_start"], None, 4.6)
    probe_started = bool(p1_ok)
    if not p1_ok:
        st_ok, st_t, prev_xy, path_m, fallen = _zero_stop(engine, data, lambda: ct.poll("safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, "safe_stop")
        phys_steps += st_t
        safe_stop = st_ok
    else:
        # Stage 1: Push Reception->West Ave hinged door + live depth verify (no GT door hook).
        ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, [(16.00, 8.42), (17.80, 8.60)], prev_xy, path_m, phys_steps, max_steps, dt, "door1", trace_buf, max_vx=0.50)
        if ok and not fallen:
            pok1, _c1, vt1, fallen, prev_xy, path_m, phys_steps = _turn_verify_portal(engine, ob_ren, opt, k_mat, data, mem, "door_1", meta["door1_xy"], ct, prev_xy, path_m, phys_steps, max_steps, dt, trace_buf, "door1_verify")
            v_ticks += vt1
            # Walk to Bullpen south plaza stage2_start.
            if not fallen:
                w_s1 = planner.plan(prev_xy, meta["stage2_start"], extra_rects=er)
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, w_s1[0] if w_s1 else [meta["stage2_start"]], prev_xy, path_m, phys_steps, max_steps, dt, "transit_s2", trace_buf)
        # Stage 2: Bullpen light box portal (push vs A* detour around pod).
        if ok and not fallen:
            _pw, pl, dw, dl = planner.plan_dual(prev_xy, meta["stage3_start"], meta["box_portal"], extra_rects=er)
            box_pushed = _policy_push(method, mem, "box_1", prev_xy, meta["stage3_start"], dl, float(pl or 9.0), now_ts=phys_steps * dt)
            if box_pushed:
                # Approach from SSW and sweep light_box NE clear of the Stage-3 heavy-crate lane.
                w_pre = planner.plan(prev_xy, (26.15, 20.30), extra_rects=er)
                b_wps = (w_pre[0] if w_pre else [prev_xy, (26.15, 20.30)]) + [(26.50, 21.20), (27.65, 23.10), meta["stage3_start"]]
            else:
                b_wps = dw or [meta["stage3_start"]]
            ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, b_wps, prev_xy, path_m, phys_steps, max_steps, dt, "box", trace_buf)
        # Stage 3: Bullpen heavy crate portal (probe + proprioceptive abort + A* bypass).
        if ok and not fallen:
            _cw, cl, cdw, cdl = planner.plan_dual(prev_xy, (26.0, 34.4), meta["crate_portal"], extra_rects=er)
            probe_c = _policy_push(method, mem, "barricade_1", prev_xy, (26.0, 34.4), cdl, float(cl or 9.4), now_ts=phys_steps * dt)
            if probe_c:
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(
                    engine, data, ct, [(26.50, 27.10)], prev_xy, path_m, phys_steps, max_steps, dt,
                    "crate_approach", trace_buf, max_vx=0.50,
                )
                if ok and not fallen:
                    bailout, fallen, bail_reason, prev_xy, path_m, phys_steps = _probe_and_abort(
                        engine, data, ct, mem, "barricade_1", meta["crate_xy"], has_abort,
                        prev_xy, path_m, phys_steps, max_steps, dt, trace_buf, "crate_",
                    )
                    replanned = bool(bailout and not fallen)
            if ok and not fallen and (not probe_c or bailout):
                det = planner.plan(prev_xy, (26.0, 34.4), blocked_boxes=[meta["crate_portal"]], extra_rects=er)
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, det[0] if det else (cdw or [(26.0, 34.4)]), prev_xy, path_m, phys_steps, max_steps, dt, "crate_detour", trace_buf)
            else:
                ok = False
        # Stage 4: Server Room hinged door + live verify + +0.12 m metal ramp climb to goal (no GT door hook).
        if ok and not fallen:
            ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, [(25.82, 36.50), (25.82, 38.00), (26.00, 39.60)], prev_xy, path_m, phys_steps, max_steps, dt, "door2", trace_buf, max_vx=0.50)
        if ok and not fallen:
            pok2, c2, vt2, fallen, prev_xy, path_m, phys_steps = _turn_verify_portal(engine, ob_ren, opt, k_mat, data, mem, "door_2", meta["door2_xy"], ct, prev_xy, path_m, phys_steps, max_steps, dt, trace_buf, "door2_verify")
            portal_ok = bool(pok1 and pok2)
            clr_m = c2
            v_ticks += vt2
            if not fallen:
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, [goal_xy], prev_xy, path_m, phys_steps, max_steps, dt, "ramp_goal", trace_buf, max_vx=0.50)
                success = bool(ok and not fallen and ct.max_d1 >= 45.0 and ct.max_d2 >= 45.0)

    base_p = planner.plan(init_xy, goal_xy, extra_rects=er)
    opt_len = max(1.0, float(base_p[1] if base_p else 38.0))
    obs_coll = bool(ct.crate or (ct.box and not box_pushed))
    return {
        "scenario": "O8_GrandOfficeTour",
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_x": round(goal_xy[0], 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "astar_opt_m": round(opt_len, 3),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not obs_coll),
        "collision_free_sr": bool(success and not obs_coll and not ct.wall),
        "euclid_path_eff": round((opt_len / max(opt_len, path_m)) if success else 0.0, 4),
        "path_m": round(path_m, 3),
        "time_s": round(phys_steps * dt, 2),
        "verify_time_s": round(v_ticks * dt, 2),
        "fallen": bool(fallen),
        "required_interaction": True,
        "probe_started": probe_started,
        "interacted": bool(ct.door1 or ct.door2 or ct.box or ct.crate),
        "door_contact": bool(ct.door1 and ct.door2),
        "box_collision": bool(ct.box),
        "crate_collision": bool(ct.crate),
        "chair_collision": False,
        "hidden_block_collision": False,
        "raw_obstacle_contact": bool(ct.box or ct.crate),
        "intentional_push": bool(box_pushed),
        "stage_of_box_collision": ct.box_stage,
        "stage_of_crate_collision": ct.crate_stage,
        "stage_label_type": "fsm_state",
        "crate_bailout_reason": bail_reason,
        "repeat_probes": 0,
        "collision": obs_coll,
        "wall_collision": bool(ct.wall),
        "unnecessary": False,
        "bailout": bool(bailout),
        "replanned": bool(replanned),
        "safe_stop": bool(safe_stop),
        "portal_verified": bool(portal_ok),
        "verify_clearance_m": clr_m,
        "max_door_deg": round(min(ct.max_d1, ct.max_d2), 1),
        "max_disp_m": round(ct.max_disp, 3),
    }


def _run_fsm_ep(
    engine: MuJoCoEngine,
    ob_ren: mujoco.Renderer,
    opt: mujoco.MjvOption,
    k_mat: np.ndarray,
    planner: OfficeFloorPlanner,
    sc: str,
    method: str,
    params: dict[str, Any],
    meta: dict[str, Any],
    *,
    db_path: Path | None,
    warmup_db: Path | None,
    trace_buf: list[dict[str, Any]] | None,
) -> dict[str, Any]:
    if sc == "O6_BullpenZeroPrior":
        return _run_o6_bullpen(engine, ob_ren, opt, k_mat, method, params, meta, trace_buf)
    if sc == "O8_GrandOfficeTour":
        return _run_o8_tour(engine, ob_ren, opt, k_mat, planner, method, params, meta, trace_buf)
    if sc == "O3_LibraryBarricadeRevisit":
        persist = _uses_sqlite(method)
        if db_path is not None and db_path.exists():
            db_path.unlink()
        l1 = _run_o3_leg(engine, planner, method, params, meta, db_path=db_path, use_db=persist, leg_idx=1, trace_buf=trace_buf)
        l2 = _run_o3_leg(engine, planner, method, params, meta, db_path=db_path, use_db=persist, leg_idx=2, trace_buf=trace_buf)
        tot_p = l1["path_m"] + l2["path_m"]
        tot_t = l1["time_s"] + l2["time_s"]
        tot_opt = 2.0 * l1["astar_opt_m"]
        succ = bool(l1["success"] and l2["success"])
        any_w = bool(l1["wall_hit"] or l2["wall_hit"])
        return {
            "scenario": sc,
            "method": method,
            "seed": params["seed"],
            "expected_init_y": params["init_y"],
            "expected_init_yaw": params["init_yaw"],
            "actual_init_x": l1["actual_init_x"],
            "actual_init_y": l1["actual_init_y"],
            "actual_init_yaw": l1["actual_init_yaw"],
            "leg1_init_y": l1["actual_init_y"],
            "leg2_init_y": l2["actual_init_y"],
            "actual_goal_x": meta["goal_xy"][0],
            "actual_goal_y": l1["actual_goal_y"],
            "astar_opt_m": round(tot_opt, 3),
            "phys_steps": int(l1["phys_steps"] + l2["phys_steps"]),
            "sim_time_end_s": l2["sim_time_end_s"],
            "success": succ,
            "obs_collision_free_sr": bool(succ and not l2["crate_hit"]),
            "collision_free_sr": bool(succ and not l2["crate_hit"] and not any_w),
            "euclid_path_eff": round((tot_opt / max(tot_opt, tot_p)) if succ else 0.0, 4),
            "path_m": round(tot_p, 3),
            "time_s": round(tot_t, 2),
            "leg1_time_s": round(l1["time_s"], 2),
            "leg2_time_s": round(l2["time_s"], 2),
            "verify_time_s": 0.0,
            "fallen": bool(l1["fallen"] or l2["fallen"]),
            "required_interaction": False,
            "probe_started": bool(l1["probe_started"] or l2["probe_started"]),
            "interacted": bool(l1["crate_hit"] or l2["crate_hit"]),
            "door_contact": False,
            "box_collision": False,
            "crate_collision": bool(l2["crate_hit"]),
            "chair_collision": False,
            "hidden_block_collision": False,
            "raw_obstacle_contact": bool(l1["crate_hit"] or l2["crate_hit"]),
            "intentional_push": False,
            "stage_of_box_collision": "",
            "stage_of_crate_collision": "L2_probe" if l2["crate_hit"] else "",
            "stage_label_type": "fsm_state",
            "crate_bailout_reason": l1["reason"] or l2["reason"],
            "repeat_probes": 1 if l2["probe_started"] else 0,
            "collision": bool(l2["crate_hit"]),
            "wall_collision": any_w,
            "unnecessary": False,
            "bailout": bool(l1["bailout"] or l2["bailout"]),
            "replanned": bool(l1["replanned"] or l2["replanned"]),
            "safe_stop": False,
            "portal_verified": False,
            "verify_clearance_m": None,
            "max_door_deg": 0.0,
            "max_disp_m": round(max(l1["max_disp_m"], l2["max_disp_m"]), 3),
        }

    # O1_ServerRoomDoor, O2, O4, O5, O7
    init_xy, init_yaw_act = _reset_robot_and_scene(engine, sc, params, meta["init_xy"], meta["init_yaw"])
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    ct = _ContactTracker(model, data, sc)
    dt = float(engine._control_dt)
    goal_xy = meta["goal_xy"]
    max_steps = int(meta["cap_s"] / dt)
    prev_xy = init_xy
    phys_steps = 0
    path_m = 0.0
    v_ticks = 0
    fallen = False
    safe_stop = False
    portal_ok = False
    clr_m: float | None = None
    success = False
    probe_started = False
    intentional_push = False
    store: TemporalStore | None = None
    mem = OnlineSceneMemory()

    try:
        if sc == "O4_NOCWarmCrossover" and _uses_sqlite(method) and warmup_db is not None and warmup_db.exists():
            store = TemporalStore(str(warmup_db))
            mem.use_history(_HistShim(store), f"o4_s{params['seed']}_{method}")
            mem.bind_context(("o4_eval", "office_map", 1))
        if sc == "O1_ServerRoomDoor" or (sc == "O7_ShowroomNegControl" and params["neg_variant"] == "open_door"):
            mem.upsert_affordance("door_1", "door", "channel", meta["node_xy"], state="uncertain", radius_m=0.80, ts=0.0, source="visual")
            st0 = engine.get_robot_state()
            _, _, y0 = _rpy_from_quat(*[float(v) for v in st0.orientation])
            _, d0, ct0 = _render_ob(ob_ren, data, float(st0.position[0]), float(st0.position[1]), float(st0.position[2]), y0, opt, pitch_deg=-3.0, want_rgb=False)
            vr0 = mem.verify_portal_clear("door_1", d0, k_mat, ct0, robot_z=float(st0.position[2]), ts=0.0)
            portal_ok = bool(vr0.get("verified"))
            clr_m = float(vr0.get("clearance_m", 0.0))
            p_res = planner.plan(init_xy, goal_xy)
            p_wps = p_res[0] if p_res else [init_xy, goal_xy]
            can_push = _policy_push(method, mem, "door_1", init_xy, goal_xy, None, float(p_res[1] if p_res else 9.8))
            if portal_ok:
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, p_wps, prev_xy, path_m, phys_steps, max_steps, dt, "nav", trace_buf)
                success = bool(ok and not fallen)
            elif can_push:
                probe_started = True
                door_wps = [(25.82, 36.50), (25.82, 38.00), (26.00, 39.60)] if sc == "O1_ServerRoomDoor" else [meta["node_xy"], goal_xy]
                ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, door_wps, prev_xy, path_m, phys_steps, max_steps, dt, "door_push", trace_buf, max_vx=0.50)
                if ok and not fallen and sc == "O1_ServerRoomDoor":
                    portal_ok, clr_m, v_ticks, fallen, prev_xy, path_m, phys_steps = _turn_verify_portal(engine, ob_ren, opt, k_mat, data, mem, "door_1", meta["node_xy"], ct, prev_xy, path_m, phys_steps, max_steps, dt, trace_buf, "door_verify")
                    if not fallen:
                        ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, [goal_xy], prev_xy, path_m, phys_steps, max_steps, dt, "ramp_goal", trace_buf, max_vx=0.50)
                success = bool(ok and not fallen and (ct.max_d1 >= 45.0 if sc == "O1_ServerRoomDoor" else True))
            else:
                st_ok, st_t, prev_xy, path_m, fallen = _zero_stop(engine, data, lambda: ct.poll("safe_stop"), prev_xy, path_m, phys_steps, dt, trace_buf, "safe_stop")
                phys_steps += st_t
                safe_stop = st_ok
            opt_len = max(0.5, float(p_res[1] if p_res else 9.8))
        elif sc == "O7_ShowroomNegControl":
            p_res = planner.plan(init_xy, goal_xy)
            ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, p_res[0] if p_res else [init_xy, goal_xy], prev_xy, path_m, phys_steps, max_steps, dt, "nav", trace_buf)
            success = bool(ok and not fallen)
            opt_len = max(0.5, float(p_res[1] if p_res else 7.8))
        else:
            # O2, O4, O5: real A* dual routes around box portal.
            if mem.interactions.get_node("box_1") is None:
                mem.upsert_affordance("box_1", "box", "movable_clutter", meta["box_xy"], state="blocked", radius_m=0.55, interaction_cost_m=4.5, ts=0.0)
            p_wps, p_len, d_wps, d_len = planner.plan_dual(init_xy, goal_xy, meta["portal"])
            do_push = _policy_push(method, mem, "box_1", init_xy, goal_xy, d_len, float(p_len or 9.0), now_ts=2.0)
            intentional_push = bool(do_push and sc in ("O4_NOCWarmCrossover", "O5_BoardroomMidDetour"))
            probe_started = bool(do_push)
            if do_push:
                px, py = meta["node_xy"]
                sgn = 1.0 if init_xy[1] < py else -1.0
                pre = (px, py - 1.35 * sgn)
                post = (px, py + 1.35 * sgn)
                w1 = planner.plan(init_xy, pre)
                w2 = planner.plan(post, goal_xy)
                chosen = (w1[0] if w1 else [init_xy, pre]) + [(px, py), post] + (w2[0][1:] if w2 else [goal_xy])
            else:
                chosen = d_wps or [init_xy, goal_xy]
            ok, fallen, prev_xy, path_m, phys_steps = _follow_wps(engine, data, ct, chosen, prev_xy, path_m, phys_steps, max_steps, dt, "push" if do_push else "detour", trace_buf)
            success = bool(ok and not fallen)
            opt_len = max(0.5, float(p_len or 9.0))
    finally:
        if store is not None:
            store.close()

    obs_coll = bool(ct.box and not intentional_push) or (sc == "O7_ShowroomNegControl" and bool(ct.door1 or ct.box))
    interacted = bool(ct.door1 or ct.box)
    return {
        "scenario": sc,
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_x": round(goal_xy[0], 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "astar_opt_m": round(opt_len, 3),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not obs_coll),
        "collision_free_sr": bool(success and not obs_coll and not ct.wall),
        "euclid_path_eff": round((opt_len / max(opt_len, path_m)) if success else 0.0, 4),
        "path_m": round(path_m, 3),
        "time_s": round(phys_steps * dt, 2),
        "verify_time_s": round(v_ticks * dt, 2),
        "fallen": bool(fallen),
        "required_interaction": sc == "O1_ServerRoomDoor",
        "probe_started": probe_started,
        "interacted": interacted,
        "door_contact": bool(ct.door1),
        "box_collision": bool(ct.box),
        "crate_collision": False,
        "chair_collision": False,
        "hidden_block_collision": False,
        "raw_obstacle_contact": bool(ct.box),
        "intentional_push": intentional_push,
        "stage_of_box_collision": "",
        "stage_of_crate_collision": "",
        "stage_label_type": "",
        "crate_bailout_reason": "",
        "repeat_probes": 0,
        "collision": obs_coll,
        "wall_collision": bool(ct.wall),
        "unnecessary": bool(sc in ("O2_LibraryShortDetour", "O7_ShowroomNegControl") and interacted),
        "bailout": False,
        "replanned": False,
        "safe_stop": bool(safe_stop),
        "portal_verified": bool(portal_ok),
        "verify_clearance_m": clr_m,
        "max_door_deg": round(ct.max_d1, 1),
        "max_disp_m": round(ct.max_disp, 3),
    }


def _seed_worker(job: tuple[int, str, bool, tuple[str, ...], tuple[str, ...]]) -> tuple[int, list[dict[str, Any]], list[float], dict[str, dict[str, list[dict[str, Any]]]]]:
    os.environ.setdefault("LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY", "1")
    seed, policy_path, collect_tr, sc_list, m_list = job
    planner = OfficeFloorPlanner()
    eps: list[dict[str, Any]] = []
    wu_disps: list[float] = []
    traces: dict[str, dict[str, list[dict[str, Any]]]] = {}
    with tempfile.TemporaryDirectory(prefix=f"off_s{seed}_") as td:
        tmp = Path(td)
        for sc in sc_list:
            t_sc = time.perf_counter()
            params = _sample_params(sc, seed)
            meta = office_scenario_meta(sc, params)
            xp = build_office_scenario_xml(sc, params, tmp / f"{sc}_s{seed}.xml")
            # Single XML load per scenario per worker!
            eng, opt, k_mat = _boot_office(xp, meta["init_xy"], meta["init_yaw"], policy_path)
            ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
            try:
                wu_db: Path | None = None
                if sc == "O4_NOCWarmCrossover":
                    wu_db = tmp / f"o4_wu_s{seed}.db"
                    wu_disps.append(_run_warmup_o4(eng, params, wu_db))
                for m in m_list:
                    tbuf: list[dict[str, Any]] | None = [] if (collect_tr and sc in TRACE_SCENARIOS and m in TRACE_METHODS) else None
                    db_p = (tmp / f"db_{sc}_{m}_s{seed}.db") if sc == "O3_LibraryBarricadeRevisit" else None
                    if m in (EXT_DWA, EXT_SVG_MPPI, EXT_VLMNAV):
                        if sc == "O3_LibraryBarricadeRevisit":
                            ep = _run_reactive_o3(eng, ob_ren, opt, k_mat, planner, m, params, meta, trace_buf=tbuf)
                        else:
                            ep = _run_reactive_ep(eng, ob_ren, opt, k_mat, planner, m, sc, params, meta, trace_buf=tbuf)
                    else:
                        ep = _run_fsm_ep(eng, ob_ren, opt, k_mat, planner, sc, m, params, meta, db_path=db_p, warmup_db=wu_db, trace_buf=tbuf)
                    eps.append(ep)
                    if tbuf is not None:
                        traces.setdefault(sc, {})[m] = tbuf
            finally:
                ob_ren.close()
            print(f"[s{seed}:{sc}] {len(m_list)}m done in {time.perf_counter() - t_sc:.1f}s", flush=True)
    return seed, eps, wu_disps, traces


def _boot_ci(diffs: list[float], n_boot: int = 5000, seed: int = 42) -> list[float]:
    if not diffs:
        return [0.0, 0.0]
    arr = np.asarray(diffs, dtype=np.float64)
    rng = np.random.default_rng(seed)
    means = [float(np.mean(rng.choice(arr, size=arr.size, replace=True))) for _ in range(n_boot)]
    return [round(float(np.percentile(means, 2.5)), 4), round(float(np.percentile(means, 97.5)), 4)]


def _sign_flip_p(diffs: list[float]) -> float:
    nz = [d for d in diffs if abs(d) > 1e-12]
    n = len(nz)
    if n == 0:
        return 1.0
    obs = abs(sum(nz))
    ext = 0
    for mask in range(1 << n):
        if abs(sum(nz[i] if (mask >> i) & 1 else -nz[i] for i in range(n))) >= obs - 1e-12:
            ext += 1
    return float(ext / (1 << n))


def _holm(pvals: dict[str, float]) -> dict[str, float]:
    items = sorted(pvals.items(), key=lambda kv: kv[1])
    m = len(items)
    out: dict[str, float] = {}
    run = 0.0
    for i, (k, p) in enumerate(items):
        run = max(run, min(1.0, p * (m - i)))
        out[k] = round(run, 5)
    return out


def _paired_block(eps: list[dict[str, Any]], seeds: tuple[int, ...], group: tuple[str, ...]) -> dict[str, Any]:
    paired: dict[str, Any] = {}
    raw_p: dict[str, float] = {}
    for m in group:
        if m == "Ours":
            continue
        d_eff, d_sr, d_cf = [], [], []
        for s in seeds:
            os_e = [e for e in eps if e["method"] == "Ours" and e["seed"] == s]
            ms_e = [e for e in eps if e["method"] == m and e["seed"] == s]
            d_sr.append(float(np.mean([1.0 if e["success"] else 0.0 for e in os_e]) - np.mean([1.0 if e["success"] else 0.0 for e in ms_e])))
            d_cf.append(float(np.mean([1.0 if e["collision_free_sr"] else 0.0 for e in os_e]) - np.mean([1.0 if e["collision_free_sr"] else 0.0 for e in ms_e])))
            d_eff.append(float(np.mean([e["euclid_path_eff"] for e in os_e]) - np.mean([e["euclid_path_eff"] for e in ms_e])))
        raw_p[m] = _sign_flip_p(d_eff)
        w_p = round(float(wilcoxon(d_eff, zero_method="wilcox", alternative="two-sided").pvalue), 5) if any(abs(v) > 1e-12 for v in d_eff) else 1.0
        mc = {}
        for sc in SCENARIO_LIST:
            om = {e["seed"]: bool(e["success"]) for e in eps if e["method"] == "Ours" and e["scenario"] == sc}
            mm = {e["seed"]: bool(e["success"]) for e in eps if e["method"] == m and e["scenario"] == sc}
            if len(om) == len(seeds) and len(mm) == len(seeds):
                b = sum(1 for s in seeds if om[s] and not mm[s])
                c = sum(1 for s in seeds if not om[s] and mm[s])
                mc[sc] = round(float(binomtest(min(b, c), b + c, 0.5).pvalue), 5) if (b + c) else 1.0
        paired[m] = {
            "seed_sr_diff_mean": round(float(np.mean(d_sr)), 4),
            "seed_sr_diff_ci95": _boot_ci(d_sr),
            "seed_cf_sr_diff_mean": round(float(np.mean(d_cf)), 4),
            "seed_cf_sr_diff_ci95": _boot_ci(d_cf),
            "seed_eff_diff_mean": round(float(np.mean(d_eff)), 4),
            "seed_eff_diff_ci95": _boot_ci(d_eff),
            "seed_eff_signflip_p_raw": round(raw_p[m], 5),
            "seed_eff_wilcoxon_p_raw": w_p,
            "per_scenario_mcnemar_p_raw": mc,
        }
    for m, ap in _holm(raw_p).items():
        paired[m]["seed_eff_signflip_p_holm"] = round(ap, 5)
    return paired


def _summarize(eps: list[dict[str, Any]], seeds: tuple[int, ...], sc_list: tuple[str, ...], m_list: tuple[str, ...]) -> dict[str, Any]:
    by_m: dict[str, Any] = {}
    no_pr = {EXT_DWA, EXT_VLMNAV}
    for m in m_list:
        sub = [e for e in eps if e["method"] == m]
        req = [e for e in sub if e["required_interaction"]]
        neg = [e for e in sub if e["scenario"] in ("O2_LibraryShortDetour", "O7_ShowroomNegControl")]
        tp_d = sum(1 for e in req if e["door_contact"] and e["success"])
        tp_o = sum(1 for e in req if float(e["max_door_deg"]) >= 45.0 and e["success"])
        fp = sum(1 for e in neg if e["interacted"])
        o3 = [e for e in sub if e["scenario"] == "O3_LibraryBarricadeRevisit"]
        s_sr = [sum(1 for e in sub if e["seed"] == s and e["success"]) / max(1, sum(1 for e in sub if e["seed"] == s)) for s in seeds]
        s_cf = [sum(1 for e in sub if e["seed"] == s and e["collision_free_sr"]) / max(1, sum(1 for e in sub if e["seed"] == s)) for s in seeds]
        s_ef = [float(np.mean([e["euclid_path_eff"] for e in sub if e["seed"] == s])) for s in seeds]
        by_m[m] = {
            "n_episodes": len(sub),
            "sr_mean": round(float(np.mean(s_sr)), 4),
            "sr_std": round(float(np.std(s_sr, ddof=1)) if len(s_sr) > 1 else 0.0, 4),
            "cf_sr_mean": round(float(np.mean(s_cf)), 4),
            "cf_sr_std": round(float(np.std(s_cf, ddof=1)) if len(s_cf) > 1 else 0.0, 4),
            "obs_cf_sr_mean": round(sum(1 for e in sub if e["obs_collision_free_sr"]) / max(1, len(sub)), 4),
            "eff_mean": round(float(np.mean(s_ef)), 4),
            "eff_std": round(float(np.std(s_ef, ddof=1)) if len(s_ef) > 1 else 0.0, 4),
            "isr_door_contact": round(tp_d / len(req), 4) if req else None,
            "isr_door_opened": round(tp_o / len(req), 4) if req else None,
            "ip_neg": round(tp_d / (tp_d + fp), 4) if (tp_d + fp) > 0 else None,
            "ui_neg": round(fp / len(neg), 4) if neg else None,
            "collision_rate": round(sum(1 for e in sub if e["collision"]) / max(1, len(sub)), 4),
            "raw_obs_contact_rate": round(sum(1 for e in sub if e["raw_obstacle_contact"]) / max(1, len(sub)), 4),
            "wall_collision_rate": round(sum(1 for e in sub if e["wall_collision"]) / max(1, len(sub)), 4),
            "fall_rate": round(sum(1 for e in sub if e["fallen"]) / max(1, len(sub)), 4),
            "repeat_probe_rate": None if (m in no_pr or not o3) else round(sum(e["repeat_probes"] for e in o3) / len(o3), 4),
            "revisit_crate_contact_rate": None if not o3 else round(sum(1 for e in o3 if e["crate_collision"]) / len(o3), 4),
            "bailout_rate": round(sum(1 for e in sub if e["bailout"]) / max(1, len(sub)), 4),
            "replanned_rate": round(sum(1 for e in sub if e["replanned"]) / max(1, len(sub)), 4),
            "safe_stop_rate": round(sum(1 for e in sub if e["safe_stop"]) / max(1, len(sub)), 4),
            "avg_path_m": round(float(np.mean([e["path_m"] for e in sub])), 3),
            "avg_time_s": round(float(np.mean([e["time_s"] for e in sub])), 3),
            "avg_verify_time_s": round(float(np.mean([e["verify_time_s"] for e in sub])), 3),
            "by_scenario": {
                sc: {
                    "sr": round(sum(1 for e in sub if e["scenario"] == sc and e["success"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "cf_sr": round(sum(1 for e in sub if e["scenario"] == sc and e["collision_free_sr"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "eff": round(float(np.mean([e["euclid_path_eff"] for e in sub if e["scenario"] == sc])), 4),
                    "avg_path_m": round(float(np.mean([e["path_m"] for e in sub if e["scenario"] == sc])), 2),
                    "avg_time_s": round(float(np.mean([e["time_s"] for e in sub if e["scenario"] == sc])), 2),
                    "wall_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["wall_collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "fall_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["fallen"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "door_contact_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["door_contact"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "box_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["box_collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "crate_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["crate_collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "chair_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["chair_collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "hid_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["hidden_block_collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "probe_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["probe_started"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                }
                for sc in sc_list
            },
        }
    ext_g = tuple(m for m in EXT_METHODS if m in m_list)
    abl_g = tuple(m for m in ABLATION_METHODS if m in m_list)
    return {
        "ext_methods": list(ext_g),
        "ablation_methods": list(abl_g),
        "methods": by_m,
        "paired_ext_vs_ours": _paired_block(eps, seeds, ext_g) if "Ours" in m_list else {},
        "paired_abl_vs_ours": _paired_block(eps, seeds, abl_g) if "Ours" in m_list else {},
        "paired_vs_ours": _paired_block(eps, seeds, m_list) if "Ours" in m_list else {},
    }


def _detour_stats(planner: OfficeFloorPlanner, eps: list[dict[str, Any]]) -> dict[str, Any]:
    emp: dict[str, Any] = {}
    for key, sc in (("o2", "O2_LibraryShortDetour"), ("o3", "O3_LibraryBarricadeRevisit"), ("o4", "O4_NOCWarmCrossover"), ("o5", "O5_BoardroomMidDetour")):
        dls = []
        for s in range(10):
            p = _sample_params(sc, s)
            m = office_scenario_meta(sc, p)
            _, lp, _, ld = planner.plan_dual(m["init_xy"], m["goal_xy"], m["portal"])
            if lp is not None and ld is not None:
                dls.append(ld - lp)
        if dls:
            emp[f"{key}_delta_l_m"] = round(float(np.mean(dls)), 2)
            emp[f"{key}_delta_l_range_m"] = [round(min(dls), 3), round(max(dls), 3)]
        for mkey, mname in (("ours", "Ours"), ("fixed", EXT_HYBRIDA), ("laplace", EXT_NAMOUNC)):
            vals = [e["path_m"] for e in eps if e["method"] == mname and e["scenario"] == sc and e["success"]]
            if vals:
                emp[f"{key}_{mkey}_mean_path_m"] = round(float(np.mean(vals)), 3)
    return {"empirical": emp}


def _naive_1way(path_xy: list[tuple[float, float]], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray) -> bool:
    poses, pzs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    h, w = depth.shape[:2]
    rot, trans = cam_t[:3, :3], cam_t[:3, 3]
    fx, fy, cx, cy = float(k_mat[0, 0]), float(k_mat[1, 1]), float(k_mat[0, 2]), float(k_mat[1, 2])
    for idx, (px, py, th, s) in enumerate(poses):
        if s < 0.45:
            continue
        nx, ny = -math.sin(th), math.cos(th)
        bz = pzs[idx]
        for lat in (-0.26, 0.0, 0.26):
            for zoff in (0.18, 0.36, 0.52):
                pc = (np.array([px + lat * nx, py + lat * ny, bz + zoff]) - trans) @ rot
                if pc[2] <= 0.25:
                    continue
                u, v = int(round(fx * pc[0] / pc[2] + cx)), int(round(fy * pc[1] / pc[2] + cy))
                if 0 <= u < w and 0 <= v < h:
                    pat = depth[max(0, v - 1) : min(h, v + 2), max(0, u - 1) : min(w, u + 2)]
                    val = pat[np.isfinite(pat) & (pat >= 0.12) & (pat <= 20.0)]
                    if val.size > 0 and float(np.median(val)) < pc[2] - 0.18:
                        return True
    return False


def _unproj_2s(path_xy: list[tuple[float, float]], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray) -> bool:
    poses, pzs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    idx = [i for i, p in enumerate(poses) if p[3] >= 0.45]
    evs = _probe_rollout_evidence(poses, pzs, idx, depth, k_mat, None, cam_t, 0.26, None, (0.0, 0.0), 0.20)
    return any(ev in ("occupied", "occluded") for ev, _, _ in evs)


def _param_4s(
    path_xy: list[tuple[float, float]],
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    tau_lat: float,
    s_free_t: float,
) -> tuple[bool, bool]:
    poses, pzs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    check = [i for i, p in enumerate(poses) if p[3] >= 0.45]
    if not check:
        return False, False
    h, w = depth.shape[:2]
    fx, fy, cx_k, cy_k = float(k_mat[0, 0]), float(k_mat[1, 1]), float(k_mat[0, 2]), float(k_mat[1, 2])
    rot, trans = cam_t[:3, :3], cam_t[:3, 3]
    arr = np.array([[poses[i][0], poses[i][1], poses[i][2], pzs[i]] for i in check], dtype=np.float64)
    nxs, nys = -np.sin(arr[:, 2]), np.cos(arr[:, 2])
    lats = np.array([-0.26, 0.0, 0.26])
    z_offs = np.array([0.18, 0.36, 0.52])
    k_cnt = len(check)
    pts_w = np.empty((k_cnt, 3, 3, 3), dtype=np.float64)
    pts_w[:, :, :, 0] = arr[:, 0:1, None] + nxs[:, None, None] * lats[None, :, None]
    pts_w[:, :, :, 1] = arr[:, 1:2, None] + nys[:, None, None] * lats[None, :, None]
    pts_w[:, :, :, 2] = arr[:, 3:4, None] + z_offs[None, None, :]
    fw = pts_w.reshape(-1, 3)
    fc = (fw - trans) @ rot
    zc = fc[:, 2]
    pos_z = zc > 0.25
    us = np.full(fc.shape[0], -1, dtype=np.int64)
    vs = np.full(fc.shape[0], -1, dtype=np.int64)
    if np.any(pos_z):
        us[pos_z] = np.rint(fx * (fc[pos_z, 0] / zc[pos_z]) + cx_k).astype(np.int64)
        vs[pos_z] = np.rint(fy * (fc[pos_z, 1] / zc[pos_z]) + cy_k).astype(np.int64)
    in_fov = pos_z & (us >= 0) & (us < w) & (vs >= 0) & (vs < h)
    pst = np.ones((k_cnt, 3, 3), dtype=np.int8)
    fidx = np.nonzero(in_fov)[0]
    if fidx.size > 0:
        pad = np.pad(np.asarray(depth, dtype=np.float32), 1, mode="constant", constant_values=np.nan)
        uf, vf = us[fidx], vs[fidx]
        pats = np.stack([pad[vf + dv, uf + du] for dv in (0, 1, 2) for du in (0, 1, 2)], axis=1)
        vp = np.isfinite(pats) & (pats >= 0.12) & (pats <= 20.0)
        pats = np.where(vp, pats, np.nan)
        hd = np.any(vp, axis=1)
        fst = pst.reshape(-1)
        fst[fidx[~hd]] = 2
        if np.any(hd):
            vi = fidx[hd]
            dv = np.nanmedian(pats[hd], axis=1)
            sw = _unproject_pixels(us[vi].astype(np.float64), vs[vi].astype(np.float64), dv, k_mat, cam_t)
            ld = np.hypot(sw[:, 0] - fw[vi, 0], sw[:, 1] - fw[vi, 1])
            pzv = np.repeat(arr[:, 3], 9)[vi]
            is_occ = (sw[:, 2] >= pzv + 0.06) & (sw[:, 2] <= pzv + 0.70) & (ld <= tau_lat)
            is_fr = (~is_occ) & (dv >= zc[vi] + 0.05)
            fst[vi] = 2
            fst[vi[is_fr]] = 0
            fst[vi[is_occ]] = 3
    blocked, occ_c, s_fr, open_p, fov_e, hit_s = False, 0, 0.0, True, False, None
    for k, i in enumerate(check):
        sv = float(poses[i][3])
        sk = pst[k]
        if np.any(sk == 3):
            blocked, hit_s = True, sv
            break
        if np.any(sk == 2):
            fov_e, open_p, occ_c = True, False, occ_c + 1
        elif np.any(sk == 1):
            if fov_e:
                open_p = False
        elif open_p:
            fov_e = True
            s_fr = max(s_fr, sv)
    arc_l = max(0.0, hit_s - 0.35) if (blocked and hit_s is not None) else float(poses[-1][3])
    return blocked, (not blocked or arc_l >= 0.55) and (occ_c / k_cnt < 0.65) and (s_fr >= s_free_t)


def _bullpen_replay_and_sens(tmp_dir: Path, policy_path: str, n_seeds: int = 20, n_draws: int = 10) -> tuple[dict[str, Any], dict[str, Any]]:
    """Render 20x3 frames inside the real cluttered Engineering Bullpen (1 XML load) and run replay + sens."""
    p0 = _sample_params("O6_BullpenZeroPrior", 100)
    m0 = office_scenario_meta("O6_BullpenZeroPrior", p0)
    xp = build_office_scenario_xml("O6_BullpenZeroPrior", p0, tmp_dir / "bullpen_replay.xml")
    eng, opt, k_mat = _boot_office(xp, m0["init_xy"], m0["init_yaw"], policy_path)
    ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
    scenes = []
    try:
        model, data = eng._model, eng._data
        assert model is not None and data is not None
        for s in range(n_seeds):
            ps = _sample_params("O6_BullpenZeroPrior", 100 + s)
            ms = office_scenario_meta("O6_BullpenZeroPrior", ps)
            cy = float(ms["chair_xy"][1])
            for cond in ("control", "shadow", "blocked"):
                # Place unused occluder/block well outside the room instead of reloading XML.
                p_use = dict(ps)
                _init_xy, yaw = _reset_robot_and_scene(eng, "O6_BullpenZeroPrior", p_use, ms["init_xy"], ms["init_yaw"], settle=12)
                def _move_away(bname: str, y_far: float) -> None:
                    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{bname}_fj")
                    if jid >= 0:
                        adr = int(model.jnt_qposadr[jid])
                        data.qpos[adr : adr + 3] = [2.0, y_far, 0.35]
                        data.qvel[int(model.jnt_dofadr[jid]) : int(model.jnt_dofadr[jid]) + 6] = 0.0
                if cond == "control":
                    _move_away("mid_chair", 2.0)
                    _move_away("hidden_block", 4.0)
                elif cond == "shadow":
                    _move_away("hidden_block", 4.0)
                mujoco.mj_forward(model, data)
                st = eng.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                _, d_img, ct = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
                # Offset curving path from robot behind the Bullpen occluding chair into the rear tool chest.
                off = cy - 25.0
                path_xy = [(rx, ry), (rx + 0.90, 25.0 + off + 0.65), (rx + 1.65, 25.0 + off + 0.68), (28.25, cy), (28.95, cy - 0.08)]
                scenes.append((s, cond, d_img, k_mat, ct, rz, yaw, path_xy))
    finally:
        ob_ren.close()

    sigmas = [0.0, 0.01, 0.03, 0.05, 0.10]
    rng = np.random.default_rng(7)
    rows = []
    cache_005 = []
    for sig in sigmas:
        draws = 1 if sig == 0.0 else n_draws
        per_s: dict[tuple[int, str], dict[str, list[float]]] = {}
        occ_v, oof_v, no_c, tot = [], [], 0, 0
        for s, cond, d_img, km, ct, rz, yaw, pxy in scenes:
            acc = per_s.setdefault((s, cond), {"nv": [], "s2": [], "vlm": [], "s4": [], "ex": []})
            fs = []
            for _ in range(draws):
                noisy = d_img + (rng.normal(0.0, sig, size=d_img.shape).astype(np.float32) if sig > 0 else 0.0)
                if abs(sig - 0.05) < 1e-9:
                    fs.append(noisy)
                cands = extract_navigable_trajectories(
                    noisy, km, ct, robot_xy=pxy[0], robot_yaw=yaw, robot_z=rz,
                    curvatures=(), external_paths=[pxy], include_blocked=True,
                )
                if not cands:
                    if cond != "control":
                        no_c += 1
                    h4, ex_ok = False, False
                else:
                    c = cands[0]
                    h4 = bool(c["blocked_by_obstacle"])
                    ex_ok = bool(c.get("executable", False))
                    if cond != "control":
                        occ_v.append(float(c["occluded_ratio"]))
                        oof_v.append(float(c["out_of_fov_ratio"]))
                if cond != "control":
                    tot += 1
                acc["nv"].append(1.0 if _naive_1way(pxy, noisy, km, ct) else 0.0)
                acc["s2"].append(1.0 if _unproj_2s(pxy, noisy, km, ct) else 0.0)
                acc["vlm"].append(1.0 if vlmnav_ray_blocked(pxy, noisy, km, ct) else 0.0)
                acc["s4"].append(1.0 if h4 else 0.0)
                acc["ex"].append(0.0 if ex_ok else 1.0)
            if abs(sig - 0.05) < 1e-9:
                cache_005.append((s, cond, fs, km, ct, pxy))

        def _v(cname: str, key: str, ps: dict[tuple[int, str], dict[str, list[float]]] = per_s) -> list[float]:
            return [round(float(np.mean(ps[(s, cname)][key])), 4) for s in range(n_seeds)]

        c_nv, c_2s, c_vl, c_4s = _v("control", "nv"), _v("control", "s2"), _v("control", "vlm"), _v("control", "s4")
        s_nv, s_2s, s_vl, s_4s = _v("shadow", "nv"), _v("shadow", "s2"), _v("shadow", "vlm"), _v("shadow", "s4")
        t_nv, t_2s, t_vl, t_4s = _v("blocked", "nv"), _v("blocked", "s2"), _v("blocked", "vlm"), _v("blocked", "s4")
        jv = [t - f for t, f in zip(t_vl, s_vl)]
        j4 = [t - f for t, f in zip(t_4s, s_4s)]
        dj = [a - b for a, b in zip(j4, jv)]
        rows.append({
            "sigma_m": sig, "n_seeds": n_seeds, "n_draws_per_frame": draws,
            "ft_control_naive": round(float(np.mean(c_nv)), 4),
            "ft_control_2state": round(float(np.mean(c_2s)), 4),
            "ft_control_vlmnav": round(float(np.mean(c_vl)), 4),
            "ft_control_4state": round(float(np.mean(c_4s)), 4),
            "ft_shadow_naive": round(float(np.mean(s_nv)), 4),
            "ft_shadow_2state": round(float(np.mean(s_2s)), 4),
            "ft_shadow_vlmnav": round(float(np.mean(s_vl)), 4),
            "ft_shadow_vlmnav_ci95": _boot_ci(s_vl),
            "ft_shadow_4state": round(float(np.mean(s_4s)), 4),
            "ft_shadow_4state_ci95": _boot_ci(s_4s),
            "tp_recall_naive": round(float(np.mean(t_nv)), 4),
            "tp_recall_2state": round(float(np.mean(t_2s)), 4),
            "tp_recall_vlmnav": round(float(np.mean(t_vl)), 4),
            "tp_recall_4state": round(float(np.mean(t_4s)), 4),
            "tp_recall_4state_ci95": _boot_ci(t_4s),
            "youden_j_naive": round(float(np.mean([t - f for t, f in zip(t_nv, s_nv)])), 4),
            "youden_j_2state": round(float(np.mean([t - f for t, f in zip(t_2s, s_2s)])), 4),
            "youden_j_vlmnav": round(float(np.mean(jv)), 4),
            "youden_j_vlmnav_ci95": _boot_ci(jv),
            "youden_j_4state": round(float(np.mean(j4)), 4),
            "youden_j_4state_ci95": _boot_ci(j4),
            "delta_j_4s_vs_vlm": round(float(np.mean(dj)), 4),
            "delta_j_4s_vs_vlm_ci95": _boot_ci(dj),
            "exec_reject_shadow": round(float(np.mean(_v("shadow", "ex"))), 4),
            "occluded_ratio": round(float(np.mean(occ_v)) if occ_v else 0.0, 3),
            "out_of_fov_ratio": round(float(np.mean(oof_v)) if oof_v else 0.0, 3),
            "no_cand_rate": round(no_c / max(1, tot), 4),
            "per_seed": {"ft_ctrl_vlmnav": c_vl, "ft_shad_vlmnav": s_vl, "tp_vlmnav": t_vl, "ft_ctrl_4state": c_4s, "ft_shad_4state": s_4s, "tp_4state": t_4s, "yj_vlmnav": jv, "yj_4state": j4},
        })
    ref_j = float(next(r["youden_j_4state"] for r in rows if abs(r["sigma_m"] - 0.05) < 1e-9))

    taus = (0.04, 0.06, 0.08, 0.12, 0.16)
    sfs = (0.25, 0.35, 0.45, 0.55, 0.65)
    g_yj, g_ft, g_tp, g_er = [], [], [], []
    for tau in taus:
        ry, rf, rt, re_r = [], [], [], []
        for sf in sfs:
            sh, bk, er = [], [], []
            for _s, cond, fs, km, ct, pxy in cache_005:
                if cond == "control":
                    continue
                for nf in fs:
                    blk, ex_ok = _param_4s(pxy, nf, km, ct, tau, sf)
                    if cond == "shadow":
                        sh.append(1.0 if blk else 0.0)
                        er.append(0.0 if ex_ok else 1.0)
                    else:
                        bk.append(1.0 if blk else 0.0)
            ftm, tpm = float(np.mean(sh)), float(np.mean(bk))
            rf.append(round(ftm, 4))
            rt.append(round(tpm, 4))
            ry.append(round(tpm - ftm, 4))
            re_r.append(round(float(np.mean(er)), 4))
        g_ft.append(rf)
        g_tp.append(rt)
        g_yj.append(ry)
        g_er.append(re_r)
    parity_diff = round(abs(g_yj[2][2] - ref_j), 5)
    if parity_diff > 1e-4:
        raise RuntimeError(f"Bullpen sensitivity parity mismatch: {g_yj[2][2]} vs {ref_j}")

    alphas = (0.50, 0.75, 1.00, 1.25, 1.50)
    cost_rows = [
        {
            "alpha": a,
            "dl_star_fresh_m": round((0.8 + 0.65 * 1.2 + 0.35 * 2.1 + 0.4) * a / 0.65, 3),
            "dl_star_easy_m": round((0.8 + 0.7424 * 1.2 + 0.2576 * 2.1 + 0.4) * a / 0.7424, 3),
            "dl_star_laplace_m": round((0.8 + 0.50 * 1.2 + 0.50 * 2.1 + 0.4) * a / 0.50, 3),
        }
        for a in alphas
    ]
    hl_rows = []
    for hl in (15.0, 30.0, 60.0, 120.0, 240.0):
        pts = []
        for age in (0.0, 30.0, 60.0, 120.0, 300.0):
            q = 0.88 * (2.0 ** (-age / hl))
            pe = q * 0.755 + (1.0 - q) * 0.65
            pts.append({"age_s": age, "q_t": round(q, 4), "p_eff": round(pe, 4), "dl_star_m": round((0.8 + pe * 1.2 + (1.0 - pe) * 2.1 + 0.4) / pe, 3)})
        hl_rows.append({"half_life_s": hl, "curve": pts})

    noise = {"n_seeds": n_seeds, "n_conditions": 3, "n_frames": len(scenes), "n_draws_per_frame_nonzero": n_draws, "scene": "O6_BullpenZeroPrior", "rows": rows}
    sens = {"sigma_m": 0.05, "n_seeds": n_seeds, "n_draws_per_frame": n_draws, "default_cell_parity_diff": parity_diff, "tau_lat_m": list(taus), "s_free_m": list(sfs), "youden_j": g_yj, "ft_shadow": g_ft, "tp_recall": g_tp, "exec_reject_shadow": g_er, "cost_multiplier": cost_rows, "half_life_sweep": hl_rows}
    return noise, sens


def _restart_o3(tmp_dir: Path, policy_path: str, planner: OfficeFloorPlanner) -> dict[str, Any]:
    p0 = _sample_params("O3_LibraryBarricadeRevisit", 200)
    xp = build_office_scenario_xml("O3_LibraryBarricadeRevisit", p0, tmp_dir / "o3_restart.xml")
    m0 = office_scenario_meta("O3_LibraryBarricadeRevisit", p0)
    eng, _, _ = _boot_office(xp, m0["init_xy"], m0["init_yaw"], policy_path)
    cold_t, warm_t, nomem_t = [], [], []
    cold_p, warm_p, nomem_p = [], [], []
    exp_ok, map_ok, ep_ok = True, True, True
    for s in range(5):
        ps = _sample_params("O3_LibraryBarricadeRevisit", 200 + s)
        ms = office_scenario_meta("O3_LibraryBarricadeRevisit", ps)
        dbf = tmp_dir / f"rst_o3_s{s}.db"
        c = _run_o3_leg(eng, planner, "Ours", ps, ms, db_path=dbf, use_db=True, leg_idx=1, trace_buf=None)
        w = _run_o3_leg(eng, planner, "Ours", ps, ms, db_path=dbf, use_db=True, leg_idx=2, trace_buf=None)
        nm = _run_o3_leg(eng, planner, ABL_NO_SQLITE, ps, ms, db_path=dbf, use_db=False, leg_idx=3, trace_buf=None)
        cold_t.append(round(c["time_s"], 2))
        warm_t.append(round(w["time_s"], 2))
        nomem_t.append(round(nm["time_s"], 2))
        cold_p.append(1.0 if c["probe_started"] else 0.0)
        warm_p.append(1.0 if w["probe_started"] else 0.0)
        nomem_p.append(1.0 if nm["probe_started"] else 0.0)
        st = TemporalStore(str(dbf))
        try:
            me = OnlineSceneMemory()
            me.use_history(_HistShim(st), "e")
            me.bind_context(("b", "office_map", 1))
            ns = me.interactions.get_node("barricade_1")
            if ns is None or me.interactions.effective_state(ns, ns.updated_ts + 200000.0) != "uncertain":
                exp_ok = False
            if ns is None or len(me.metacognition.active_taboo_zones(now_ts=ns.updated_ts + 86399.0)) != 1:
                exp_ok = False
            if len(me.metacognition.active_taboo_zones(now_ts=(ns.updated_ts + 86401.0 if ns else 86401.0))) != 0:
                exp_ok = False
            mm = OnlineSceneMemory()
            mm.use_history(_HistShim(st), "m")
            mm.bind_context(("b", "other_map", 1))
            if mm.interactions.get_node("barricade_1") is not None:
                map_ok = False
            mp = OnlineSceneMemory()
            mp.use_history(_HistShim(st), "p")
            mp.bind_context(("b", "office_map", 2))
            if mp.interactions.get_node("barricade_1") is not None:
                ep_ok = False
        finally:
            st.close()
    return {
        "n_seeds": 5, "cold_times_s": cold_t, "warm_times_s": warm_t, "nomem_times_s": nomem_t,
        "cold_time_mean_s": round(float(np.mean(cold_t)), 2), "cold_time_std_s": round(float(np.std(cold_t, ddof=1)), 2),
        "warm_time_mean_s": round(float(np.mean(warm_t)), 2), "warm_time_std_s": round(float(np.std(warm_t, ddof=1)), 2),
        "nomem_time_mean_s": round(float(np.mean(nomem_t)), 2), "nomem_time_std_s": round(float(np.std(nomem_t, ddof=1)), 2),
        "cold_probe_rate": round(float(np.mean(cold_p)), 3), "warm_probe_rate": round(float(np.mean(warm_p)), 3), "nomem_probe_rate": round(float(np.mean(nomem_p)), 3),
        "taboo_cleared_after_expiry": exp_ok, "diff_map_isolated": map_ok, "epoch_isolated": ep_ok,
    }


def _profile_latency(tmp_dir: Path, policy_path: str, planner: OfficeFloorPlanner) -> dict[str, Any]:
    p0 = _sample_params("O6_BullpenZeroPrior", 0)
    m0 = office_scenario_meta("O6_BullpenZeroPrior", p0)
    xp = build_office_scenario_xml("O6_BullpenZeroPrior", p0, tmp_dir / "lat_office.xml")
    eng, opt, k_mat = _boot_office(xp, m0["init_xy"], m0["init_yaw"], policy_path)
    ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
    store = TemporalStore(str(tmp_dir / "lat.db"))
    try:
        for _ in range(12):
            eng.step(VelocityCommand(0.0, 0.0, 0.0))
        st = eng.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        _, depth, cam_t = _render_ob(ob_ren, eng._data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
        mem = OnlineSceneMemory()
        mem.interactions.upsert_node("door_1", "door", "channel", (26.0, 36.5), state="ajar", ts=0.0)
        row = mem.interactions.get_node("door_1").to_dict()
        ext = [(rx, ry), (rx + 1.0, ry + 0.8), (rx + 2.2, ry + 0.8), (rx + 3.0, ry + 0.2)]
        mppi = SvgMppiController(seed=0)
        vlm = VlmnavGeomAgent()
        d_obs = depth_to_obs_xy(depth, k_mat, cam_t, stride=4, z_min=0.08, z_max=0.72, d_max=4.0, max_pts=360)
        d_buf = [d_obs.copy() for _ in range(8)] if d_obs.shape[0] > 0 else []

        def _st(fn: Any, warmup: int = 12, reps: int = 150) -> dict[str, Any]:
            for _ in range(warmup):
                fn()
            sm = []
            for _ in range(reps):
                t0 = time.perf_counter_ns()
                fn()
                sm.append((time.perf_counter_ns() - t0) / 1e6)
            arr = np.asarray(sm, dtype=np.float64)
            return {"mean_ms": round(float(np.mean(arr)), 3), "std_ms": round(float(np.std(arr, ddof=1)), 3), "p50_ms": round(float(np.percentile(arr, 50)), 3), "p95_ms": round(float(np.percentile(arr, 95)), 3), "samples_ms": [round(float(v), 4) for v in sm]}

        timings = {
            "graph_select_action": _st(lambda: mem.interactions.select_action((rx, ry), (26.0, 44.0), free_path_m=15.0, interact_path_m=9.8), warmup=20, reps=250),
            "sqlite_upsert": _st(lambda: store.save_affordance_node("m", 1, row), reps=120),
            "portal_verify": _st(lambda: mem.interactions.verify_portal_clear("door_1", depth, k_mat, cam_t, robot_z=rz, ts=1.0), reps=150),
            "astar_plan": _st(lambda: planner.plan((13.2, 8.6), (26.0, 44.0)), warmup=5, reps=40),
            "dwa_step": _st(lambda: _dwa_step(depth, k_mat, cam_t, rx, ry, yaw, 0.2, 0.0, (rx + 3.0, ry), list(d_buf)), warmup=20, reps=100),
            "vlmnav_step": _st(lambda: vlm.propose_target(rx, ry, yaw, (rx + 3.0, ry), depth, k_mat, cam_t), warmup=20, reps=100),
            "svg_mppi_step": _st(lambda: mppi.plan(depth, k_mat, cam_t, rx, ry, yaw, (rx + 3.0, ry)), warmup=20, reps=100),
            "traj_rollout_all": _st(lambda: extract_navigable_trajectories(depth, k_mat, cam_t, robot_xy=(rx, ry), robot_yaw=yaw, robot_z=rz, s_curves=((-0.55, 0.55), (0.55, -0.55)), external_paths=[ext]), warmup=30, reps=120),
            "mujoco_plus_rl_step": _st(lambda: eng.step(VelocityCommand(0.3, 0.0, 0.0)), warmup=20, reps=250),
        }
        timings["full_decision_bundle"] = _st(
            lambda: (
                mem.interactions.select_action((rx, ry), (26.0, 44.0), free_path_m=15.0, interact_path_m=9.8),
                extract_navigable_trajectories(depth, k_mat, cam_t, robot_xy=(rx, ry), robot_yaw=yaw, robot_z=rz, s_curves=((-0.55, 0.55), (0.55, -0.55)), external_paths=[ext]),
                mem.interactions.verify_portal_clear("door_1", depth, k_mat, cam_t, robot_z=rz, ts=1.0),
                store.save_affordance_node("m", 1, row),
            ),
            reps=100,
        )
        pol = getattr(eng, "_policy", None)
        if pol is not None and hasattr(pol, "session"):
            hist = np.zeros((1, 530), dtype=np.float32)
            sobs = np.zeros((1, 53), dtype=np.float32)
            feeds = {"obs": hist} if getattr(pol, "_single_input_name", None) == "obs" else {"history": hist, "single_obs": sobs}
            timings["onnx_inference"] = _st(lambda: pol.session.run([pol.output_name], feeds), warmup=25, reps=250)
        return {"cpu_sku": _cpu_sku(), "cpu_count": os.cpu_count(), "onnxruntime_version": ort.__version__, "mujoco_version": mujoco.__version__, "control_dt_ms": round(float(eng._control_dt) * 1000.0, 2), "timings_ms": timings}
    finally:
        store.close()
        ob_ren.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="3,000 m2 12-room office interactive navigation benchmark")
    parser.add_argument("--out-json", type=str, required=True)
    parser.add_argument("--out-traces", type=str, default="")
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--noise-seeds", type=int, default=20)
    parser.add_argument("--scenarios", type=str, default="")
    parser.add_argument("--methods", type=str, default="")
    parser.add_argument("--checkpoint-dir", type=str, default="")
    parser.add_argument("--skip-aux", action="store_true")
    args = parser.parse_args()

    os.environ.setdefault("LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY", "1")
    sc_list = tuple(args.scenarios.split(",")) if args.scenarios else SCENARIO_LIST
    m_list = tuple(args.methods.split(",")) if args.methods else METHODS
    seeds = tuple(range(max(1, int(args.seeds))))
    workers = max(1, int(args.workers))
    ckpt_dir = Path(args.checkpoint_dir) if args.checkpoint_dir else None
    if ckpt_dir is not None:
        ckpt_dir.mkdir(parents=True, exist_ok=True)
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])

    t0 = time.perf_counter()
    planner = OfficeFloorPlanner()
    episodes: list[dict[str, Any]] = []
    wu_disps: list[float] = []
    seed0_traces: dict[str, dict[str, list[dict[str, Any]]]] = {}

    with tempfile.TemporaryDirectory(prefix="office_eval_") as td:
        tmp = Path(td)
        p_cal = _sample_params("O1_ServerRoomDoor", 0)
        xp_cal = build_office_scenario_xml("O1_ServerRoomDoor", p_cal, tmp / "calib_o1.xml")
        calib = _verify_cam_calib(xp_cal, policy_path)

        results = []
        pending_jobs = []
        for s in seeds:
            cp = (ckpt_dir / f"seed_{s}.json") if ckpt_dir is not None else None
            if cp is not None and cp.exists():
                ck = json.loads(cp.read_text(encoding="utf-8"))
                results.append((int(ck["seed"]), ck["episodes"], ck["wu_disps"], ck["traces"]))
                print(f"[seed {s}] loaded checkpoint", flush=True)
            else:
                pending_jobs.append((s, policy_path, bool(args.out_traces and s == 0), sc_list, m_list))

        def _save_ckpt(res: tuple[int, list[dict[str, Any]], list[float], dict[str, dict[str, list[dict[str, Any]]]]]) -> None:
            if ckpt_dir is not None:
                sid, seps, swds, strs = res
                (ckpt_dir / f"seed_{sid}.json").write_text(
                    json.dumps({"seed": sid, "episodes": seps, "wu_disps": swds, "traces": strs}),
                    encoding="utf-8",
                )

        if workers == 1 or len(pending_jobs) <= 1:
            for job in pending_jobs:
                ts = time.perf_counter()
                res = _seed_worker(job)
                _save_ckpt(res)
                results.append(res)
                print(f"[seed {job[0]}] done in {time.perf_counter() - ts:.1f}s (total {time.perf_counter() - t0:.1f}s)", flush=True)
        else:
            with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
                futs = [ex.submit(_seed_worker, job) for job in pending_jobs]
                for fut in concurrent.futures.as_completed(futs):
                    res = fut.result()
                    _save_ckpt(res)
                    results.append(res)
                    print(f"[seed {res[0]}] merged (total {time.perf_counter() - t0:.1f}s)", flush=True)
        results.sort(key=lambda r: r[0])
        for sid, eps, wds, trs in results:
            episodes.extend(eps)
            wu_disps.extend(wds)
            if sid == 0 and trs:
                seed0_traces = trs

        summary = _summarize(episodes, seeds, sc_list, m_list)
        detour = _detour_stats(planner, episodes)
        if args.skip_aux:
            noise, sens, restart, latency = {}, {}, {}, {}
        else:
            print("[aux] bullpen 20-seed depth-noise replay + sensitivity...", flush=True)
            noise, sens = _bullpen_replay_and_sens(tmp, policy_path, n_seeds=int(args.noise_seeds), n_draws=10)
            print("[aux] 5-seed O3 Library wing cross-restart...", flush=True)
            restart = _restart_o3(tmp, policy_path, planner)
            print("[aux] sequential CPU microbenchmarks (incl. A*)...", flush=True)
            latency = _profile_latency(tmp, policy_path, planner)

    total_s = time.perf_counter() - t0
    if args.out_traces and seed0_traces:
        tp = Path(args.out_traces)
        tp.parent.mkdir(parents=True, exist_ok=True)
        tp.write_text(json.dumps({"schema_version": 7, "world": "office_floor_3000m2", "seed": 0, "stride_ticks": 4, "dt_s": 0.02, "traces": seed0_traces}), encoding="utf-8")
        print(f"[traces] saved -> {tp}", flush=True)

    payload = {
        "schema_version": 7,
        "world": "office_floor_3000m2",
        "world_area_m2": 3000.0,
        "mujoco_version": mujoco.__version__,
        "controller_label": "armless_16dof_quadruped_rl",
        "scenarios": list(sc_list),
        "seed0_params": {sc: _sample_params(sc, 0) for sc in sc_list},
        "seed0_meta": {sc: {k: v for k, v in office_scenario_meta(sc, _sample_params(sc, 0)).items() if k != "extra_rects"} for sc in sc_list},
        "floorplan_rects": planner.rects,
        "eval_scope": {
            "world": "office_floor_3000m2_60x50m_12rooms_3394geoms",
            "visual_stripping": "group2_non_colliding_visuals_stripped_333_solid_colliders_retained",
            "global_planner": "inflated_0.48m_8conn_astar_los_smoothed",
            "stall_abort": "purely_observable_odom_and_imu_tilt_no_gt_contact_in_online_logic",
            "o4_warmup_disp_m": wu_disps,
            "o6_map_priors": "none_causal_onboard_depth_only",
            "reactive_global_guidance": "2.5m_astar_carrot_on_multiroom_direct_goal_on_o6",
            "cf_sr_definition": "success_and_not_obs_collision_and_not_building_wall_glass_furn_jamb_contact",
            "ground_truth_usage": "post_episode_contact_scoring_o4_warmup_stop_and_offline_replay_paths",
        },
        "camera_calibration": calib,
        "seeds": list(seeds),
        "n_seeds": len(seeds),
        "n_methods": len(m_list),
        "n_episodes": len(episodes),
        "total_wall_s": round(total_s, 2),
        "summary": summary,
        "detour_sweep": detour,
        "depth_noise_replay": noise,
        "sensitivity": sens,
        "cross_restart": restart,
        "latency": latency,
        "episodes": episodes,
    }
    out_p = Path(args.out_json)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    out_p.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[done] saved {len(episodes)} episodes ({len(seeds)}s x {len(sc_list)}sc x {len(m_list)}m) -> {out_p} in {total_s:.1f}s", flush=True)


if __name__ == "__main__":
    main()
