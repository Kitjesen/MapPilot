#!/usr/bin/env python3
"""Unified 10-seed, 12-method MuJoCo 4.1 evaluation for selective interactive quadruped navigation.

Compares 6 locally adapted literature-inspired comparison policies (Ext_DWA, Ext_HybridA_Push,
Ext_SVG_MPPI with resistance-triggered online movability reclassification, Ext_NAMOUnc,
Ext_VLMnav_Geom with deterministic oracle-goal-bearing heuristic, Ext_MultINav) and 5 internal
ablations (Abl_NoPush, Abl_NoStallAbort, Abl_FixedCost, Abl_NoSQLite, Abl_ArcOnly) against Ours
across 7 scenarios and 10 independent per-scenario RNG seeds (840 episodes total).

Evaluation scope disclosure:
- Scenarios I1-I4, I6, and I7 receive simulated map-prior affordance poses/kinds.
- Scenario I5 runs with zero map priors, relying solely on calibrated onboard RGB-D.
- Ext_HybridA_Push, Ext_NAMOUnc, and Ext_MultINav share Ours's L3 S-curve local tracker on I5
  and portal-verification helper on I7.
- Simulator-provided object-specific contact (`data.contact` geom IDs) gates FSM stall-monitor
  onset on I3/I7 (separate from proprioceptive odometry displacement `< 0.03 m`); ground-truth
  body displacements are also used inside post-episode scoring, I4_Warmup stop (`>= 0.35 m`),
  and offline replay paths.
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
import xml.etree.ElementTree as ET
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
from sim.evaluation.office_scene_props import add_room_furniture, furn_footprints

ABL_NO_PUSH = "Abl_NoPush"
ABL_NO_ABORT = "Abl_NoStallAbort"
ABL_FIXED_COST = "Abl_FixedCost"
ABL_NO_SQLITE = "Abl_NoSQLite"
ABL_ARC_ONLY = "Abl_ArcOnly"

EXT_METHODS = (
    EXT_DWA,
    EXT_HYBRIDA,
    EXT_SVG_MPPI,
    EXT_NAMOUNC,
    EXT_VLMNAV,
    EXT_MULTINAV,
    "Ours",
)
ABLATION_METHODS = (
    ABL_NO_PUSH,
    ABL_NO_ABORT,
    ABL_FIXED_COST,
    ABL_NO_SQLITE,
    ABL_ARC_ONLY,
    "Ours",
)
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
TRACE_METHODS = EXT_METHODS
TRACE_SCENARIOS = frozenset({
    "I1_RequiredDoor",
    "I3_BarricadeRevisit",
    "I4_LongDetourEasy",
    "I5_ChairHidden",
    "I7_MultiStage",
})

SCENARIOS = (
    "I1_RequiredDoor",
    "I2_ShortDetour",
    "I3_BarricadeRevisit",
    "I4_LongDetourEasy",
    "I5_ChairHidden",
    "I6_NegControl",
    "I7_MultiStage",
)
SCENE_BODIES = frozenset({"door_1", "light_box", "heavy_crate", "mid_chair", "hidden_block", "calib_box"})

OB_W, OB_H = 320, 180
OB_FOVY_DEG = 58.0
EPISODE_CAP_S = 20.0
LONG_CAP_S = 26.0
MULTI_CAP_S = 50.0
GOAL_RADIUS_M = 0.35
FALL_Z_M = 0.24
DEFAULT_SEEDS = tuple(range(10))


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


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _steer_toward(tx: float, ty: float, rx: float, ry: float, yaw: float, max_vx: float = 0.50) -> VelocityCommand:
    dx, dy = tx - rx, ty - ry
    dist = math.hypot(dx, dy)
    if dist < 0.08:
        return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0)
    err = _wrap(math.atan2(dy, dx) - yaw)
    wz = max(-0.85, min(0.85, 1.50 * err))
    vx = 0.05 if abs(err) > 0.78 else max(0.18, min(max_vx, dist * 0.80)) * max(0.25, math.cos(err))
    return VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)


def _polyline_len(pts: list[tuple[float, float]]) -> float:
    return sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts)))


def _base_xml(name: str) -> tuple[ET.Element, ET.Element]:
    root = ET.Element("mujoco", model=name)
    ET.SubElement(root, "compiler", angle="radian", coordinate="local")
    ET.SubElement(root, "option", timestep="0.002", gravity="0 0 -9.81", integrator="implicitfast")
    ET.SubElement(root, "size", memory="64M")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "headlight", diffuse="0.28 0.30 0.32", ambient="0.24 0.26 0.28", specular="0.08 0.08 0.10")
    ET.SubElement(vis, "map", znear="0.02", zfar="40.0")
    ET.SubElement(vis, "global", offwidth="1280", offheight="720", fovy=f"{OB_FOVY_DEG:.1f}")
    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="tex_floor", type="2d", builtin="checker", width="256", height="256", rgb1="0.72 0.74 0.77", rgb2="0.64 0.67 0.71")
    ET.SubElement(asset, "material", name="mat_floor", texture="tex_floor", texrepeat="12 12", reflectance="0.02", specular="0.06", shininess="0.10")
    ET.SubElement(asset, "material", name="wall_hi", rgba="0.82 0.84 0.87 1", specular="0.08")
    ET.SubElement(asset, "material", name="wall_low", rgba="0.70 0.74 0.78 1", specular="0.08")
    ET.SubElement(asset, "material", name="door_teal", rgba="0.16 0.45 0.54 1", specular="0.14")
    ET.SubElement(asset, "material", name="box_card", rgba="0.82 0.62 0.32 1", specular="0.06")
    ET.SubElement(asset, "material", name="crate_heavy", rgba="0.80 0.24 0.14 1", specular="0.10")
    wb = ET.SubElement(root, "worldbody")
    ET.SubElement(wb, "light", pos="2.0 -3.0 6.0", dir="0.0 0.4 -1.0", diffuse="0.62 0.61 0.58", castshadow="true")
    ET.SubElement(wb, "light", pos="1.5 3.5 4.5", dir="0.0 -0.4 -1.0", diffuse="0.34 0.36 0.40", castshadow="false")
    ET.SubElement(wb, "geom", name="floor", type="plane", size="14 14 0.1", material="mat_floor", condim="3", friction="1.0 0.02 0.005")
    return root, wb


def _wall(wb: ET.Element, name: str, cx: float, cy: float, sx: float, sy: float, h: float, mat: str = "wall_hi") -> None:
    ET.SubElement(
        wb, "geom", name=name, type="box", pos=f"{cx:.3f} {cy:.3f} {h * 0.5:.3f}",
        size=f"{sx:.3f} {sy:.3f} {h * 0.5:.3f}", material=mat, contype="1", conaffinity="1",
    )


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
        if bname not in SCENE_BODIES:
            out.add(g)
    return out


def _wall_geom_ids(model: mujoco.MjModel) -> set[int]:
    out: set[int] = set()
    for g in range(model.ngeom):
        if int(model.geom_bodyid[g]) != 0:
            continue
        gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if gname.startswith("w_"):
            out.add(g)
    return out


def _robot_contact(model: mujoco.MjModel, data: mujoco.MjData, robot_geoms: set[int], target_geoms: set[int]) -> bool:
    if not robot_geoms or not target_geoms:
        return False
    for i in range(int(data.ncon)):
        c = data.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in robot_geoms and g2 in target_geoms) or (g2 in robot_geoms and g1 in target_geoms):
            return True
    return False


def _body_xy(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    return data.xpos[bid][:2].copy() if bid >= 0 else np.zeros(2)


def _joint_deg(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> float:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    return math.degrees(abs(float(data.qpos[model.jnt_qposadr[jid]]))) if jid >= 0 else 0.0


def _cam_tf(eye: np.ndarray, lookat: np.ndarray) -> np.ndarray:
    fwd = lookat - eye
    fwd /= max(1e-8, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    if float(np.linalg.norm(right)) < 1e-6:
        right = np.array([0.0, -1.0, 0.0])
    right /= max(1e-8, float(np.linalg.norm(right)))
    down = np.cross(fwd, right)
    down /= max(1e-8, float(np.linalg.norm(down)))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.stack([right, down, fwd], axis=1)
    T[:3, 3] = eye
    return T


def _render_ob(
    ren: mujoco.Renderer,
    data: mujoco.MjData,
    rx: float,
    ry: float,
    rz: float,
    yaw: float,
    opt: mujoco.MjvOption,
    *,
    pitch_deg: float = -12.0,
    want_rgb: bool = True,
    eye_offset_xy: tuple[float, float] = (0.48, 0.0),
) -> tuple[np.ndarray | None, np.ndarray, np.ndarray]:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    ox, oy = eye_offset_xy
    eye = np.array(
        [
            rx + ox * math.cos(yaw) - oy * math.sin(yaw),
            ry + ox * math.sin(yaw) + oy * math.cos(yaw),
            rz + 0.16,
        ],
        dtype=np.float64,
    )
    el = math.radians(pitch_deg)
    fwd = np.array([math.cos(el) * math.cos(yaw), math.cos(el) * math.sin(yaw), math.sin(el)], dtype=np.float64)
    dist = 2.6
    lookat = eye + fwd * dist
    cam.lookat[:] = lookat
    cam.distance = dist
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


def _boot(xml_path: Path, init_xy: tuple[float, float], init_yaw: float, policy_path: str) -> tuple[MuJoCoEngine, mujoco.MjvOption, np.ndarray]:
    rc = RobotConfig.default_thunder_v4()
    rc.init_position = [float(init_xy[0]), float(init_xy[1]), 0.50]
    rc.init_orientation_wxyz = [math.cos(0.5 * init_yaw), 0.0, 0.0, math.sin(0.5 * init_yaw)]
    rc.policy_onnx = policy_path
    engine = MuJoCoEngine(robot_config=rc, headless=True, drive_mode="policy")
    engine.load(xml_path=str(xml_path))
    engine.reset()
    model = engine._model
    assert model is not None
    actual_fovy = float(model.vis.global_.fovy)
    k_mat = _k_from_fovy(actual_fovy, OB_W, OB_H)
    opt = mujoco.MjvOption()
    opt.geomgroup[3] = 0
    opt.geomgroup[5] = 1
    return engine, opt, k_mat


def _verify_camera_calibration(policy_path: str, tmp_dir: Path) -> dict[str, float]:
    root, wb = _base_xml("calib_check")
    box = ET.SubElement(wb, "body", name="calib_box", pos="1.80 0.00 0.50")
    ET.SubElement(box, "geom", type="box", size="0.15 0.35 0.50", material="crate_heavy")
    xml_p = tmp_dir / "calib_check.xml"
    xml_p.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    eng, opt, k_mat = _boot(xml_p, (0.0, 0.0), 0.0, policy_path)
    ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
    try:
        for _ in range(12):
            eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        st = eng.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        _, depth, cam_t = _render_ob(ob_ren, eng._data, rx, ry, rz, yaw, opt, pitch_deg=0.0, want_rgb=False)
        d_c = float(depth[OB_H // 2, OB_W // 2])
        pt_w = _unproject_pixels(
            np.array([float(OB_W // 2)]),
            np.array([float(OB_H // 2)]),
            np.array([d_c]),
            k_mat,
            cam_t,
        )[0]
        err_m = abs(float(pt_w[0]) - 1.65)
        fovy = float(eng._model.vis.global_.fovy)
        if abs(fovy - OB_FOVY_DEG) > 0.5 or err_m > 0.05:
            raise RuntimeError(f"Camera calibration mismatch: fovy={fovy}, front_face_err={err_m:.4f} m")
        print(f"[calib] fovy={fovy:.2f} deg, fx={k_mat[0, 0]:.2f} px, front_face_err={err_m:.4f} m", flush=True)
        return {"fovy_deg": round(fovy, 2), "fx_px": round(float(k_mat[0, 0]), 2), "front_face_err_m": round(err_m, 4)}
    finally:
        ob_ren.close()


def _verified_zero_stop(
    engine: MuJoCoEngine,
    data: mujoco.MjData,
    max_steps: int = 35,
    *,
    poll_fn: Any | None = None,
    prev_xy: tuple[float, float] | None = None,
    path_m: float = 0.0,
    phys_start: int = 0,
    dt: float = 0.02,
    trace_buf: list[dict[str, Any]] | None = None,
    stage: str = "safe_stop",
) -> tuple[bool, int, tuple[float, float], float, bool]:
    """Hold zero velocity while polling contacts, accumulating path, and logging traces."""
    fallen = False
    cur_prev = prev_xy
    cur_path = path_m
    ticks = 0
    for i in range(max_steps):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
        if cur_prev is not None:
            cur_path += math.hypot(rx - cur_prev[0], ry - cur_prev[1])
        cur_prev = (rx, ry)
        if rz < FALL_Z_M:
            fallen = True
        any_hit = bool(poll_fn()) if poll_fn is not None else False
        _record_trace(trace_buf, phys_start + i, (phys_start + i) * dt, rx, ry, yaw, vx_b, any_hit, stage)
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        ticks = i + 1
        if fallen:
            return False, ticks, cur_prev, cur_path, True
        if math.hypot(float(data.qvel[0]), float(data.qvel[1])) < 0.05:
            return True, ticks, cur_prev, cur_path, False
    return False, ticks, (cur_prev if cur_prev is not None else (0.0, 0.0)), cur_path, fallen


def _sample_params(scenario: str, seed: int) -> dict[str, Any]:
    sc_idx = SCENARIOS.index(scenario) if scenario in SCENARIOS else 99
    rng = random.Random(1000 + seed * 97 + sc_idx * 13)
    return {
        "seed": seed,
        "scenario": scenario,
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


def _build_scenario_xml(scenario: str, params: dict[str, Any], out_dir: Path, tag: str = "") -> Path:
    name = f"{scenario}_s{params['seed']}{tag}"
    root, wb = _base_xml(name)
    if scenario == "I1_RequiredDoor" or (scenario == "I6_NegControl" and params["neg_variant"] == "open_door"):
        _wall(wb, "w_north", 2.0, 2.30, 4.4, 0.08, 1.35)
        _wall(wb, "w_south", 2.0, -2.00, 4.4, 0.08, 0.45, mat="wall_low")
        _wall(wb, "w_west", -2.1, 0.15, 0.08, 2.25, 1.35)
        _wall(wb, "w_east", 6.40, 0.15, 0.08, 2.25, 1.35)
        _wall(wb, "w_jamb_s", 2.2, -1.35, 0.08, 0.65, 1.05, mat="wall_low")
        _wall(wb, "w_jamb_n", 2.2, 1.60, 0.08, 0.65, 1.25)
        door = ET.SubElement(wb, "body", name="door_1", pos="2.20 0.70 0.0")
        ET.SubElement(door, "joint", name="door_hinge", type="hinge", axis="0 0 1", range="-0.15 1.65", damping=f"{params['door_damp']:.3f}", frictionloss="0.03")
        ET.SubElement(door, "geom", name="door_leaf", type="box", pos="0.0 -0.58 0.56", size="0.03 0.54 0.54", mass=f"{params['door_mass']:.3f}", material="door_teal", friction="0.45 0.02 0.01")
    elif scenario == "I2_ShortDetour" or (scenario == "I6_NegControl" and params["neg_variant"] == "offset_box"):
        _wall(wb, "w_north", 1.8, 1.85, 3.8, 0.08, 1.30)
        _wall(wb, "w_south", 1.8, -2.35, 3.8, 0.08, 0.42, mat="wall_low")
        by = 0.00 if scenario == "I2_ShortDetour" else -1.05
        box = ET.SubElement(wb, "body", name="light_box", pos=f"1.65 {by:.2f} 0.16")
        ET.SubElement(box, "freejoint", name="light_box_root")
        ET.SubElement(box, "geom", name="light_box_geom", type="box", size="0.22 0.22 0.16", mass=f"{params['box_mass']:.3f}", material="box_card", friction=f"{params['box_fric']:.3f} 0.02 0.01")
    elif scenario == "I4_LongDetourEasy":
        _wall(wb, "w_north", 1.8, 0.62, 4.0, 0.08, 1.30)
        _wall(wb, "w_south", 1.8, -3.32, 4.0, 0.08, 0.42, mat="wall_low")
        _wall(wb, "w_baffle", 1.65, -1.08, 0.08, 0.72, 1.00)
        box = ET.SubElement(wb, "body", name="light_box", pos=f"1.65 {params['box_y_jit']:.3f} 0.16")
        ET.SubElement(box, "freejoint", name="light_box_root")
        ET.SubElement(box, "geom", name="light_box_geom", type="box", size="0.22 0.26 0.16", mass=f"{params['box_mass']:.3f}", material="box_card", friction=f"{params['box_fric']:.3f} 0.02 0.01")
    elif scenario == "I4_Warmup":
        _wall(wb, "w_north", 1.8, 1.85, 3.8, 0.08, 1.30)
        _wall(wb, "w_south", 1.8, -1.85, 3.8, 0.08, 0.42, mat="wall_low")
        box = ET.SubElement(wb, "body", name="light_box", pos="1.35 0.00 0.16")
        ET.SubElement(box, "freejoint", name="light_box_root")
        ET.SubElement(box, "geom", name="light_box_geom", type="box", size="0.22 0.26 0.16", mass=f"{params['box_mass']:.3f}", material="box_card", friction=f"{params['box_fric']:.3f} 0.02 0.01")
    elif scenario == "I7_MultiStage":
        _wall(wb, "w_north", 3.8, 2.25, 5.0, 0.08, 1.35)
        _wall(wb, "w_south", 3.8, -2.25, 5.0, 0.08, 0.42, mat="wall_low")
        _wall(wb, "w_west", -1.2, 0.0, 0.08, 2.33, 1.35)
        _wall(wb, "w_east", 8.8, 0.0, 0.08, 2.33, 1.35)
        _wall(wb, "w_jamb_s", 2.0, -1.42, 0.08, 0.78, 1.05, mat="wall_low")
        _wall(wb, "w_jamb_n", 2.0, 1.48, 0.08, 0.72, 1.25)
        door = ET.SubElement(wb, "body", name="door_1", pos="2.00 0.70 0.0")
        ET.SubElement(door, "joint", name="door_hinge", type="hinge", axis="0 0 1", range="-0.15 1.65", damping=f"{params['door_damp']:.3f}", frictionloss="0.03")
        ET.SubElement(door, "geom", name="door_leaf", type="box", pos="0.0 -0.58 0.56", size="0.03 0.54 0.54", mass=f"{params['door_mass']:.3f}", material="door_teal", friction="0.45 0.02 0.01")
        box = ET.SubElement(wb, "body", name="light_box", pos=f"4.25 {params['box_y_jit']:.3f} 0.16")
        ET.SubElement(box, "freejoint", name="light_box_root")
        ET.SubElement(box, "geom", name="light_box_geom", type="box", size="0.22 0.22 0.16", mass=f"{params['box_mass']:.3f}", material="box_card", friction=f"{params['box_fric']:.3f} 0.02 0.01")
        crate = ET.SubElement(wb, "body", name="heavy_crate", pos="5.85 0.00 0.36")
        ET.SubElement(crate, "freejoint", name="heavy_crate_root")
        ET.SubElement(crate, "geom", name="heavy_crate_geom", type="box", size="0.28 0.55 0.36", mass=f"{params['crate_mass']:.2f}", material="crate_heavy", friction=f"{params['crate_fric']:.3f} 0.05 0.02")
        ET.SubElement(crate, "geom", name="heavy_stripe", type="box", pos="-0.282 0 0.08", size="0.005 0.48 0.06", rgba="0.96 0.90 0.22 1", contype="0", conaffinity="0")
    elif scenario == "I3_BarricadeRevisit":
        _wall(wb, "w_north", 1.6, 2.25, 3.8, 0.08, 1.30)
        _wall(wb, "w_south", 1.6, -1.65, 3.8, 0.08, 0.42, mat="wall_low")
        crate = ET.SubElement(wb, "body", name="heavy_crate", pos="1.15 0.00 0.36")
        ET.SubElement(crate, "freejoint", name="heavy_crate_root")
        ET.SubElement(crate, "geom", name="heavy_crate_geom", type="box", size="0.28 0.55 0.36", mass=f"{params['crate_mass']:.2f}", material="crate_heavy", friction=f"{params['crate_fric']:.3f} 0.05 0.02")
        ET.SubElement(crate, "geom", name="heavy_stripe", type="box", pos="-0.282 0 0.08", size="0.005 0.48 0.06", rgba="0.96 0.90 0.22 1", contype="0", conaffinity="0")
    else:
        _wall(wb, "w_north", 2.0, 2.35, 4.2, 0.08, 1.35)
        _wall(wb, "w_south", 2.0, -2.10, 4.2, 0.08, 0.42, mat="wall_low")
        if tag.endswith(("_ctrl", "_open", "_hid")):
            _wall(wb, "w_east", 6.40, 0.12, 0.08, 2.30, 1.35)
        if not tag.endswith("_ctrl"):
            chair = ET.SubElement(wb, "body", name="mid_chair", pos=f"1.60 {params['chair_y']:.3f} 0.0")
            ET.SubElement(chair, "geom", type="box", pos="0 0 0.44", size="0.22 0.24 0.04", rgba="0.26 0.36 0.48 1")
            ET.SubElement(chair, "geom", type="box", pos="-0.19 0 0.80", size="0.04 0.24 0.32", rgba="0.22 0.30 0.40 1")
            for lx in (-0.17, 0.17):
                for ly in (-0.19, 0.19):
                    ET.SubElement(chair, "geom", type="box", pos=f"{lx:.2f} {ly:.2f} 0.21", size="0.025 0.025 0.21", rgba="0.18 0.20 0.22 1")
        if not tag.endswith(("_open", "_ctrl")):
            obs = ET.SubElement(wb, "body", name="hidden_block", pos=f"2.45 {params['chair_y']:.3f} 0.32")
            ET.SubElement(obs, "geom", type="box", size="0.22 0.48 0.32", material="crate_heavy")

    add_room_furniture(root, wb, scenario, params, tag=tag)
    ET.indent(root, space="  ")
    path = out_dir / f"{name}.xml"
    path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return path


class _HistShim:
    def __init__(self, store: TemporalStore) -> None:
        self.store = store

    def save_affordance_node(self, map_id: str, epoch: int, node: dict[str, Any]) -> None:
        self.store.save_affordance_node(map_id, epoch, node)


def _i7_stage_zone(rx: float) -> str:
    if rx < 3.45:
        return "door"
    if rx < 5.05:
        return "box"
    return "crate"


def _dwa_depth_cmd(
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    rx: float,
    ry: float,
    yaw: float,
    cur_vx: float,
    cur_wz: float,
    goal_xy: tuple[float, float],
    obs_buf: list[np.ndarray] | None = None,
) -> VelocityCommand | None:
    """Dynamic Window Approach (Fox et al. 1997) with acceleration window and braking filter."""
    obs_xy = depth_to_obs_xy(depth, k_mat, cam_t, stride=4, z_min=0.08, z_max=0.72, d_max=4.0, max_pts=400)
    if obs_buf is not None:
        if obs_xy.shape[0] > 0:
            obs_buf.append(obs_xy)
            if len(obs_buf) > 8:
                del obs_buf[:-8]
        obs_xy = np.vstack(obs_buf) if obs_buf else np.zeros((0, 2), dtype=np.float64)

    gx, gy = goal_xy
    cur_vx_c = max(0.0, min(0.48, cur_vx))
    cur_wz_c = max(-0.85, min(0.85, cur_wz))
    v_grid = np.linspace(max(0.0, cur_vx_c - 0.28), min(0.48, cur_vx_c + 0.28), 4)
    w_grid = np.linspace(max(-0.85, cur_wz_c - 0.55), min(0.85, cur_wz_c + 0.55), 7)

    dt_sim = 0.20
    n_steps = 10
    robot_r = 0.36
    a_brake = 0.85
    cur_dist = math.hypot(gx - rx, gy - ry)
    best_cmd: VelocityCommand | None = None
    best_score = -math.inf

    for vx_val in v_grid:
        vx = float(vx_val)
        if vx <= 0.02:
            continue
        for wz_val in w_grid:
            wz = float(wz_val)
            px, py, th = rx, ry, yaw
            traj = np.empty((n_steps, 2), dtype=np.float64)
            for k in range(n_steps):
                px += vx * math.cos(th) * dt_sim
                py += vx * math.sin(th) * dt_sim
                th = _wrap(th + wz * dt_sim)
                traj[k, 0] = px
                traj[k, 1] = py
            if obs_xy.shape[0] > 0:
                diff = traj[:, None, :] - obs_xy[None, :, :]
                min_clr = float(np.sqrt(np.min(diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2))) - robot_r
            else:
                min_clr = 3.0
            if min_clr <= 0.0 or (vx * vx) / (2.0 * a_brake) > min_clr:
                continue
            heading = (math.pi - abs(_wrap(math.atan2(gy - py, gx - px) - th))) / math.pi
            dist_gain = cur_dist - math.hypot(gx - px, gy - py)
            score = 1.4 * heading + 1.2 * dist_gain + 0.45 * (min(1.5, min_clr) / 1.5) + 0.35 * (vx / 0.48)
            if score > best_score:
                best_score = score
                best_cmd = VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)

    if best_cmd is not None:
        return best_cmd
    pref_sign = depth_open_side(depth)
    turn_cands = [float(w) for w in w_grid if abs(float(w)) >= 0.25] or [pref_sign * 0.55]
    return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(turn_cands, key=lambda z: pref_sign * z))


def _record_trace(
    trace_buf: list[dict[str, Any]] | None,
    tick: int,
    t_s: float,
    rx: float,
    ry: float,
    yaw: float,
    vx: float,
    contact: bool,
    stage: str,
    **extra: Any,
) -> None:
    if trace_buf is None or tick % 2 != 0:
        return
    row: dict[str, Any] = {
        "t": round(t_s, 3),
        "x": round(rx, 4),
        "y": round(ry, 4),
        "yaw": round(yaw, 4),
        "vx": round(vx, 3),
        "contact": bool(contact),
        "stage": stage,
    }
    if extra:
        row.update(extra)
    trace_buf.append(row)


def _run_easy_box_warmup(params: dict[str, Any], tmp_dir: Path, policy_path: str, db_path: Path) -> float:
    xml_p = _build_scenario_xml("I4_Warmup", params, tmp_dir, tag="_wu")
    engine, _, _ = _boot(xml_p, (0.0, params["init_y"]), params["init_yaw"], policy_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    for _ in range(16):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    robot_geoms = _robot_geom_ids(model)
    box_geoms = _body_geom_ids(model, ("light_box",))
    init_b = _body_xy(model, data, "light_box")
    dt = float(engine._control_dt)
    contact_seen = False
    max_disp = 0.0
    for _ in range(int(4.5 / dt)):
        if _robot_contact(model, data, robot_geoms, box_geoms):
            contact_seen = True
        max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - init_b)))
        if max_disp >= 0.35:
            break
        engine.step(VelocityCommand(linear_x=0.42, linear_y=0.0, angular_z=0.0))
    store = TemporalStore(str(db_path))
    try:
        mem = OnlineSceneMemory()
        mem.use_history(_HistShim(store), f"i4_wu_{params['seed']}")
        mem.bind_context((f"wu_{params['seed']}", "i4_map", 1))
        mem.upsert_affordance(
            "box_1", "box", "movable_clutter", (1.65, params["box_y_jit"]),
            state="blocked", radius_m=0.55, interaction_cost_m=4.5, confidence=0.88, ts=0.0, source="contact",
        )
        mem.record_interaction_outcome("box_1", displaced_m=max_disp, contact_confirmed=contact_seen, ts=1.0)
        mem.interactions.update_state("box_1", "blocked", ts=2.0, confidence=0.88, source="contact")
        node = mem.interactions.get_node("box_1")
        if node is not None:
            store.save_affordance_node("i4_map", 1, node.to_dict())
    finally:
        store.close()
    return round(max_disp, 3)


def _init_door_angle(scenario: str, params: dict[str, Any], model: mujoco.MjModel, data: mujoco.MjData) -> None:
    if scenario in ("I1_RequiredDoor", "I7_MultiStage"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
        data.qpos[model.jnt_qposadr[jid]] = math.radians(params["door_deg"])
        mujoco.mj_forward(model, data)
    elif scenario == "I6_NegControl" and params["neg_variant"] == "open_door":
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
        data.qpos[model.jnt_qposadr[jid]] = math.radians(83.0)
        mujoco.mj_forward(model, data)


def _run_reactive_ext(
    method: str,
    scenario: str,
    params: dict[str, Any],
    xml_path: Path,
    policy_path: str,
    *,
    goal_xy: tuple[float, float],
    cap_s: float,
    trace_buf: list[dict[str, Any]] | None = None,
    stage_prefix: str = "",
) -> dict[str, Any]:
    """Unified symmetric closed-loop runner for Ext_DWA, Ext_SVG_MPPI, and Ext_VLMnav_Geom."""
    engine, opt, k_mat = _boot(xml_path, (0.0, params["init_y"]), params["init_yaw"], policy_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    _init_door_angle(scenario, params, model, data)
    for _ in range(18):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))

    robot_geoms = _robot_geom_ids(model)
    wall_geoms = _wall_geom_ids(model)
    door_geoms = _body_geom_ids(model, ("door_1",))
    box_geoms = _body_geom_ids(model, ("light_box",))
    crate_geoms = _body_geom_ids(model, ("heavy_crate",))
    chair_geoms = _body_geom_ids(model, ("mid_chair",))
    hid_geoms = _body_geom_ids(model, ("hidden_block",))
    init_b = _body_xy(model, data, "light_box")
    init_c = _body_xy(model, data, "heavy_crate")

    dt = float(engine._control_dt)
    max_steps = int(cap_s / dt)
    st0 = engine.get_robot_state()
    init_xy = (float(st0.position[0]), float(st0.position[1]))
    init_yaw_act = _yaw_from_quat(*[float(v) for v in st0.orientation])
    prev_xy = init_xy

    # Global SVG route selection for Ext_SVG_MPPI using visual-prior movability costs (no mass oracle).
    svg_wps: list[tuple[float, float]] = [goal_xy]
    svg_zones: list[tuple[float, float, float, float]] = []
    svg_push_i4 = False
    if method == EXT_SVG_MPPI:
        if scenario == "I1_RequiredDoor":
            svg_zones = [(2.20, 0.00, 0.68, svg_node_prior_cost("door"))]
            svg_wps = [(2.20, 0.00), goal_xy]
        elif scenario == "I2_ShortDetour":
            direct = [init_xy, goal_xy]
            detour = [init_xy, (1.15, -1.25), (2.35, -1.25), goal_xy]
            go_push, chosen = svg_choose_route(direct, detour, "box")
            svg_wps = chosen[1:]
            if go_push:
                svg_zones = [(1.65, 0.0, 0.44, svg_node_prior_cost("box"))]
        elif scenario == "I4_LongDetourEasy":
            direct = [init_xy, goal_xy]
            detour = [init_xy, (0.45, -2.42), (2.80, -2.42), goal_xy]
            go_push, chosen = svg_choose_route(direct, detour, "box")
            svg_push_i4 = go_push
            svg_wps = chosen[1:]
            if go_push:
                svg_zones = [(1.65, float(params["box_y_jit"]), 0.48, svg_node_prior_cost("box"))]
        elif scenario == "I3_BarricadeRevisit":
            svg_zones = [(1.15, 0.0, 0.72, svg_node_prior_cost("crate"))]
        elif scenario == "I7_MultiStage":
            svg_zones = [(2.00, 0.00, 0.68, svg_node_prior_cost("door"))]
            d_box = [(3.45, 0.0), (5.00, 0.0)]
            f_box = [(3.45, 0.0), (3.75, 0.25), (3.80, 1.32), (4.95, 1.32), (5.05, 0.0)]
            push_b, chosen_b = svg_choose_route(d_box, f_box, "box")
            if push_b:
                svg_zones.append((4.25, float(params["box_y_jit"]), 0.44, svg_node_prior_cost("box")))
            svg_zones.append((5.85, 0.0, 0.72, svg_node_prior_cost("crate")))
            svg_wps = [(2.00, 0.00), (3.40, -0.02), *chosen_b[1:], goal_xy]
    svg_active_zones = list(svg_zones)
    svg_anchor_xy = init_xy
    svg_stall_chk = 0
    svg_reclass = False
    svg_rev_ticks = 0
    svg_crate_app = False
    wp_i = 0

    mppi = SvgMppiController(seed=params["seed"])
    vlm_agent = VlmnavGeomAgent()
    obs_buf: list[np.ndarray] = []
    vlm_tgt: tuple[float, float] | None = None
    vlm_scan_left = 0

    phys_steps = 0
    sim_t = 0.0
    path_m = 0.0
    fallen = False
    wall_collision = False
    door_contact = False
    box_collision = False
    crate_collision = False
    chair_collision = False
    hid_collision = False
    stage_box_coll = ""
    stage_crate_coll = ""
    bailout_reason = ""
    bailout = False
    replanned = False
    interacted = False
    collision = False
    safe_stop = False
    success = False
    rot_only_cycles = 0
    max_door = 0.0
    max_disp = 0.0
    cur_cmd = VelocityCommand(linear_x=0.22, linear_y=0.0, angular_z=0.0)

    def _poll_ext(rx_c: float) -> bool:
        nonlocal wall_collision, door_contact, box_collision, crate_collision
        nonlocal chair_collision, hid_collision, interacted, collision
        nonlocal stage_box_coll, stage_crate_coll, max_door, max_disp
        hw = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
        hd = bool(door_geoms and _robot_contact(model, data, robot_geoms, door_geoms))
        hb = bool(box_geoms and _robot_contact(model, data, robot_geoms, box_geoms))
        hc = bool(crate_geoms and _robot_contact(model, data, robot_geoms, crate_geoms))
        hch = bool(chair_geoms and _robot_contact(model, data, robot_geoms, chair_geoms))
        hh = bool(hid_geoms and _robot_contact(model, data, robot_geoms, hid_geoms))
        if hw:
            wall_collision = True
        if hd:
            door_contact = True
            interacted = True
            if scenario == "I6_NegControl":
                collision = True
        if hb:
            box_collision = True
            interacted = True
            if scenario == "I7_MultiStage" and not stage_box_coll:
                stage_box_coll = _i7_stage_zone(rx_c)
            # Intentional push of the easy box in I4 is logged in raw_obstacle_contact, not CF-SR collision.
            if not (scenario == "I4_LongDetourEasy" and method == EXT_SVG_MPPI and svg_push_i4):
                collision = True
        if hc:
            crate_collision = True
            interacted = True
            collision = True
            if scenario == "I7_MultiStage" and not stage_crate_coll:
                stage_crate_coll = _i7_stage_zone(rx_c)
        if hch:
            chair_collision = True
            collision = True
        if hh:
            hid_collision = True
            collision = True
            if scenario == "I5_ChairHidden":
                interacted = True
        if door_geoms:
            max_door = max(max_door, _joint_deg(model, data, "door_hinge"))
        if box_geoms:
            max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - init_b)))
        if crate_geoms:
            max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "heavy_crate") - init_c)))
        return hw or hd or hb or hc or hch or hh

    ob_ren = mujoco.Renderer(model, width=OB_W, height=OB_H)
    try:
        while phys_steps < max_steps:
            st = engine.get_robot_state()
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
            cur_vx = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
            path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
            prev_xy = (rx, ry)
            if rz < FALL_Z_M:
                fallen = True
                break

            any_hit = _poll_ext(rx)
            cur_stage = f"{stage_prefix}{_i7_stage_zone(rx) if scenario == 'I7_MultiStage' else 'nav'}"
            if svg_rev_ticks > 0:
                cur_stage = f"{stage_prefix}rev"
            _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, cur_vx, any_hit, cur_stage)

            if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_RADIUS_M:
                if scenario in ("I1_RequiredDoor", "I7_MultiStage"):
                    success = (not fallen) and (max_door >= 45.0)
                else:
                    success = not fallen
                break

            if method == EXT_SVG_MPPI and svg_rev_ticks > 0:
                svg_rev_ticks -= 1
                cur_cmd = VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0)
                if svg_rev_ticks == 0:
                    mppi.u_mean[:] = 0.0
                    mppi.u_mean[:, 0] = 0.34
                phys_steps += 1
                engine.step(cur_cmd)
                continue

            # Observable odometry resistance monitor (Weeda et al. ICRA 2025 Sec. III-C):
            # reclassify high-resistance crate push zones as static and replan a bypass route.
            if method == EXT_SVG_MPPI and not svg_reclass and scenario in ("I3_BarricadeRevisit", "I7_MultiStage"):
                crate_cx = 1.15 if scenario == "I3_BarricadeRevisit" else 5.85
                near_crate = math.hypot(rx - crate_cx, ry) < 1.15
                if near_crate:
                    svg_crate_app = True
                    if phys_steps > 0 and phys_steps % 12 == 0:
                        if math.hypot(rx - svg_anchor_xy[0], ry - svg_anchor_xy[1]) < 0.04:
                            svg_stall_chk += 1
                        else:
                            svg_anchor_xy = (rx, ry)
                            svg_stall_chk = 0
                        if svg_stall_chk >= 3:
                            svg_active_zones = [z for z in svg_active_zones if abs(z[0] - crate_cx) > 0.1]
                            svg_reclass = True
                            bailout = True
                            replanned = True
                            bailout_reason = "resistance_reclassify"
                            svg_stall_chk = 0
                            svg_rev_ticks = int(0.8 / dt)
                            if scenario == "I3_BarricadeRevisit":
                                svg_wps = [(0.15, 1.48), (2.15, 1.44), goal_xy]
                            else:
                                svg_wps = [(4.90, -1.52), (6.50, -1.50), goal_xy]
                            wp_i = 0
                            cur_cmd = VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0)
                            phys_steps += 1
                            engine.step(cur_cmd)
                            continue
                else:
                    svg_anchor_xy = (rx, ry)
                    svg_stall_chk = 0

            if wp_i < len(svg_wps) - 1 and math.hypot(rx - svg_wps[wp_i][0], ry - svg_wps[wp_i][1]) <= GOAL_RADIUS_M + 0.12:
                wp_i += 1
            active_goal = svg_wps[wp_i] if method == EXT_SVG_MPPI else goal_xy

            if phys_steps == 0 or phys_steps % 6 == 0:
                _, d_img, cam_t = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
                if method == EXT_DWA:
                    cur_wz = float(data.qvel[5])
                    nxt = _dwa_depth_cmd(d_img, k_mat, cam_t, rx, ry, yaw, cur_vx, cur_wz, active_goal, obs_buf=obs_buf)
                    cur_cmd = nxt if nxt is not None else VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0)
                    if cur_cmd.linear_x <= 0.02:
                        rot_only_cycles += 1
                        if nxt is None or rot_only_cycles >= 18:
                            stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                                engine, data, poll_fn=lambda: _poll_ext(float(engine.get_robot_state().position[0])),
                                prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                                dt=dt, trace_buf=trace_buf, stage=f"{stage_prefix}safe_stop",
                            )
                            phys_steps += st_ticks
                            fallen = fallen or fallen_s
                            safe_stop = stopped
                            break
                    else:
                        rot_only_cycles = 0
                elif method == EXT_SVG_MPPI:
                    if svg_reclass and wp_i < len(svg_wps):
                        cur_cmd = _steer_toward(active_goal[0], active_goal[1], rx, ry, yaw, max_vx=0.46)
                    else:
                        cur_cmd = mppi.plan(d_img, k_mat, cam_t, rx, ry, yaw, active_goal, push_zones=svg_active_zones)
                else:
                    tgt = vlm_agent.propose_target(rx, ry, yaw, active_goal, d_img, k_mat, cam_t)
                    if tgt is not None:
                        vlm_tgt = tgt
                        vlm_scan_left = 0
                        cur_cmd = _steer_toward(tgt[0], tgt[1], rx, ry, yaw, max_vx=0.46)
                    else:
                        vlm_tgt = None
                        vlm_scan_left += 1
                        if vlm_scan_left >= 16:
                            stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                                engine, data, poll_fn=lambda: _poll_ext(float(engine.get_robot_state().position[0])),
                                prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                                dt=dt, trace_buf=trace_buf, stage=f"{stage_prefix}safe_stop",
                            )
                            phys_steps += st_ticks
                            fallen = fallen or fallen_s
                            safe_stop = stopped
                            break
                        cur_cmd = VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.62 * depth_open_side(d_img))
            elif method == EXT_SVG_MPPI and svg_reclass and wp_i < len(svg_wps):
                cur_cmd = _steer_toward(active_goal[0], active_goal[1], rx, ry, yaw, max_vx=0.46)
            elif method == EXT_VLMNAV and vlm_tgt is not None:
                cur_cmd = _steer_toward(vlm_tgt[0], vlm_tgt[1], rx, ry, yaw, max_vx=0.46)

            phys_steps += 1
            engine.step(cur_cmd)
        sim_t = phys_steps * dt
    finally:
        ob_ren.close()

    opt_len = max(0.5, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1]))
    eff = (opt_len / max(opt_len, path_m)) if success else 0.0
    if scenario == "I5_ChairHidden":
        interacted_out = bool(hid_collision)
    else:
        interacted_out = bool(interacted)
    probe_flag = bool(method == EXT_SVG_MPPI and scenario == "I3_BarricadeRevisit" and (svg_crate_app or crate_collision))
    return {
        "scenario": scenario,
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not collision),
        "collision_free_sr": bool(success and not collision and not wall_collision),
        "euclid_path_eff": round(eff, 4),
        "path_m": round(path_m, 3),
        "time_s": round(sim_t, 2),
        "verify_time_s": 0.0,
        "fallen": bool(fallen),
        "required_interaction": scenario in ("I1_RequiredDoor", "I7_MultiStage"),
        "probe_started": probe_flag,
        "interacted": interacted_out,
        "door_contact": bool(door_contact),
        "box_collision": bool(box_collision),
        "crate_collision": bool(crate_collision),
        "chair_collision": bool(chair_collision),
        "hidden_block_collision": bool(hid_collision),
        "raw_obstacle_contact": bool(box_collision or crate_collision or chair_collision or hid_collision),
        "intentional_push": bool(scenario == "I4_LongDetourEasy" and method == EXT_SVG_MPPI and svg_push_i4),
        "stage_of_box_collision": stage_box_coll,
        "stage_of_crate_collision": stage_crate_coll,
        "stage_label_type": "x_zone" if scenario == "I7_MultiStage" else "",
        "crate_bailout_reason": bailout_reason,
        "repeat_probes": 0,
        "collision": bool(collision),
        "wall_collision": bool(wall_collision),
        "unnecessary": bool(scenario in ("I2_ShortDetour", "I6_NegControl") and interacted_out),
        "bailout": bool(bailout),
        "replanned": bool(replanned),
        "safe_stop": bool(safe_stop),
        "portal_verified": False,
        "verify_clearance_m": None,
        "verify_reason": "",
        "max_door_deg": round(max_door, 1),
        "max_disp_m": round(max_disp, 3),
    }


def _policy_should_push(
    method: str,
    mem: OnlineSceneMemory,
    node_id: str,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    free_len: float | None,
    direct_len: float,
    *,
    now_ts: float = 0.0,
) -> bool:
    """Dispatch push-vs-detour policy identically across external baselines and internal ablations."""
    if method == ABL_NO_PUSH:
        return False
    node = mem.interactions.get_node(node_id)
    if node is not None and mem.interactions.effective_state(node, now_ts) == "immovable":
        return False
    if method == EXT_MULTINAV:
        return True
    if method == EXT_HYBRIDA:
        return hybrida_should_push(free_len, direct_len)
    if method == EXT_NAMOUNC:
        fail_l = (free_len + 0.6) if (free_len is not None and math.isfinite(free_len)) else None
        return namounc_should_push(free_len, direct_len, fail_l)
    use_exp = method != ABL_FIXED_COST
    fail_l = (free_len + 0.6) if (free_len is not None and math.isfinite(free_len)) else None
    act = mem.interactions.select_action(
        start_xy, goal_xy, interact_node_id=node_id,
        free_path_m=free_len, interact_path_m=direct_len, fail_path_m=fail_l,
        now_ts=now_ts, use_expected_cost=use_exp,
    )
    return act is not None and act.kind in ("PUSH_CLUTTER", "UNLOCK_ROUTE")


def _method_has_abort(method: str) -> bool:
    return method not in (ABL_NO_ABORT, EXT_MULTINAV)


def _method_uses_sqlite(method: str) -> bool:
    return method not in (ABL_NO_SQLITE, EXT_HYBRIDA, EXT_NAMOUNC, EXT_MULTINAV)


def _run_barricade_leg(
    method: str,
    params: dict[str, Any],
    xml_path: Path,
    policy_path: str,
    *,
    db_path: Path | None,
    use_db: bool,
    leg_idx: int,
    trace_buf: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    engine, _, _ = _boot(xml_path, (0.0, params["init_y"]), params["init_yaw"], policy_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    for _ in range(18):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))

    robot_geoms = _robot_geom_ids(model)
    wall_geoms = _wall_geom_ids(model)
    crate_geoms = _body_geom_ids(model, ("heavy_crate",))
    init_c = _body_xy(model, data, "heavy_crate")
    dt = float(engine._control_dt)
    max_steps = int(EPISODE_CAP_S / dt)

    store: TemporalStore | None = None
    mem = OnlineSceneMemory()
    if use_db and db_path is not None:
        store = TemporalStore(str(db_path))
        mem.use_history(_HistShim(store), f"eval_s{params['seed']}_l{leg_idx}")
        mem.bind_context((f"boot_{leg_idx}", "bench_map", 1))
    router = NarrationRouter()

    st0 = engine.get_robot_state()
    init_xy = (float(st0.position[0]), float(st0.position[1]))
    init_yaw_act = _yaw_from_quat(*[float(v) for v in st0.orientation])
    prev_xy = init_xy
    goal_xy = (2.85, 0.25 + params["goal_y"])
    existing = mem.interactions.get_node("barricade_1")
    if existing is None:
        mem.upsert_affordance("barricade_1", "box", "movable_clutter", (1.15, 0.0), state="uncertain", radius_m=0.65, ts=0.0)
    direct_len = math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1])
    need_probe = _policy_should_push(method, mem, "barricade_1", init_xy, goal_xy, None, direct_len, now_ts=1.0)
    has_abort = _method_has_abort(method)

    phys_steps = 0
    path_m = 0.0
    fallen = False
    contact_seen = False
    leg_collision = False
    wall_collision = False
    bailout = False
    safe_stop = False
    max_disp = 0.0
    success = False
    stall_ticks = 0
    try:
        if need_probe:
            anchor_x = init_xy[0]
            probe_limit = int(5.0 / dt) if has_abort else max_steps
            for _ in range(probe_limit):
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                hit_w = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                hit_c = bool(_robot_contact(model, data, robot_geoms, crate_geoms))
                if hit_w:
                    wall_collision = True
                if hit_c:
                    contact_seen = True
                node_cur = mem.interactions.get_node("barricade_1")
                qf = mem.interactions.fresh_confidence(node_cur, 1.0) if node_cur else 0.0
                pe = mem.interactions.effective_p_success(node_cur, 1.0) if node_cur else 0.65
                _record_trace(
                    trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, hit_c or hit_w,
                    f"L{leg_idx}_probe", leg=leg_idx, stall_ticks=stall_ticks, q_fresh=round(qf, 3), p_eff=round(pe, 3),
                )
                max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "heavy_crate") - init_c)))
                if phys_steps > 0 and phys_steps % 12 == 0 and contact_seen and has_abort:
                    if abs(rx - anchor_x) < 0.03:
                        stall_ticks += 1
                    else:
                        anchor_x = rx
                        stall_ticks = 0
                    if stall_ticks >= 2:
                        bailout = True
                        break
                phys_steps += 1
                engine.step(VelocityCommand(linear_x=0.26, linear_y=0.0, angular_z=0.0))

            if not fallen and has_abort:
                st_end = engine.get_robot_state()
                obs_win_disp = abs(float(st_end.position[0]) - anchor_x)
                body_disp = math.hypot(float(st_end.position[0]) - init_xy[0], float(st_end.position[1]) - init_xy[1])
                node = mem.record_interaction_outcome(
                    "barricade_1", displaced_m=0.0, stalled=bailout,
                    contact_confirmed=contact_seen, body_disp_m=(obs_win_disp if bailout else body_disp), ts=1.0,
                )
                if node is not None:
                    router.on_trajectory_cue(node.to_dict(), prev_xy, phys_steps * dt)
                for _ in range(int(0.8 / dt)):
                    st_r = engine.get_robot_state()
                    rrx, rry, rrz = float(st_r.position[0]), float(st_r.position[1]), float(st_r.position[2])
                    ryaw = _yaw_from_quat(*[float(v) for v in st_r.orientation])
                    vx_b = float(data.qvel[0]) * math.cos(ryaw) + float(data.qvel[1]) * math.sin(ryaw)
                    path_m += math.hypot(rrx - prev_xy[0], rry - prev_xy[1])
                    prev_xy = (rrx, rry)
                    if rrz < FALL_Z_M:
                        fallen = True
                        break
                    hit_w = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                    hit_c = bool(_robot_contact(model, data, robot_geoms, crate_geoms))
                    if hit_w:
                        wall_collision = True
                    if hit_c:
                        leg_collision = True
                    node_cur = mem.interactions.get_node("barricade_1")
                    qf = mem.interactions.fresh_confidence(node_cur, 1.0) if node_cur else 0.0
                    pe = mem.interactions.effective_p_success(node_cur, 1.0) if node_cur else 0.05
                    _record_trace(
                        trace_buf, phys_steps, phys_steps * dt, rrx, rry, ryaw, vx_b, hit_c or hit_w,
                        f"L{leg_idx}_reverse", leg=leg_idx, stall_ticks=stall_ticks, q_fresh=round(qf, 3), p_eff=round(pe, 3),
                    )
                    phys_steps += 1
                    engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))

        if not fallen and (not need_probe or bailout or method == ABL_NO_PUSH):
            wps = [(0.15, 1.48), (2.15, 1.44), goal_xy]
            wp_i = 0
            while phys_steps < max_steps:
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                hit_w = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                hit_c = bool(_robot_contact(model, data, robot_geoms, crate_geoms))
                if hit_w:
                    wall_collision = True
                if hit_c:
                    leg_collision = True
                node_cur = mem.interactions.get_node("barricade_1")
                qf = mem.interactions.fresh_confidence(node_cur, 1.0) if node_cur else 0.0
                pe = mem.interactions.effective_p_success(node_cur, 1.0) if node_cur else 0.05
                _record_trace(
                    trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, hit_c or hit_w,
                    f"L{leg_idx}_detour", leg=leg_idx, stall_ticks=stall_ticks, q_fresh=round(qf, 3), p_eff=round(pe, 3),
                )
                tx, ty = wps[wp_i]
                if math.hypot(rx - tx, ry - ty) <= GOAL_RADIUS_M:
                    wp_i += 1
                    if wp_i >= len(wps):
                        success = not fallen
                        break
                    tx, ty = wps[wp_i]
                phys_steps += 1
                engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.50))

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
            "fallen": bool(fallen),
            "probe_started": bool(need_probe),
            "contact_confirmed": bool(contact_seen),
            "leg_collision": bool(leg_collision or contact_seen),
            "wall_collision": bool(wall_collision),
            "bailout": bool(bailout),
            "safe_stop": bool(safe_stop),
            "max_disp_m": max_disp,
            "opt_len": max(0.5, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1])),
        }
    finally:
        if store is not None:
            store.close()


def _run_multistage_episode(
    method: str,
    params: dict[str, Any],
    xml_path: Path,
    policy_path: str,
    *,
    trace_buf: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Continuous 2-room mission: ajar door -> light box (north bypass) -> heavy crate (south bypass)."""
    goal_xy = (7.20, float(params["goal_y"]))
    if method in (EXT_DWA, EXT_SVG_MPPI, EXT_VLMNAV):
        return _run_reactive_ext(method, "I7_MultiStage", params, xml_path, policy_path, goal_xy=goal_xy, cap_s=MULTI_CAP_S, trace_buf=trace_buf)

    engine, opt, k_mat = _boot(xml_path, (0.0, params["init_y"]), params["init_yaw"], policy_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    _init_door_angle("I7_MultiStage", params, model, data)
    for _ in range(18):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))

    robot_geoms = _robot_geom_ids(model)
    wall_geoms = _wall_geom_ids(model)
    door_geoms = _body_geom_ids(model, ("door_1",))
    box_geoms = _body_geom_ids(model, ("light_box",))
    crate_geoms = _body_geom_ids(model, ("heavy_crate",))
    init_b = _body_xy(model, data, "light_box")
    init_c = _body_xy(model, data, "heavy_crate")
    dt = float(engine._control_dt)
    max_steps = int(MULTI_CAP_S / dt)
    st0 = engine.get_robot_state()
    init_xy = (float(st0.position[0]), float(st0.position[1]))
    init_yaw_act = _yaw_from_quat(*[float(v) for v in st0.orientation])
    prev_xy = init_xy

    mem = OnlineSceneMemory()
    mem.upsert_affordance("door_1", "door", "channel", (2.00, 0.00), state="uncertain", radius_m=0.80, ts=0.0, source="visual")
    mem.upsert_affordance("box_1", "box", "movable_clutter", (4.25, params["box_y_jit"]), state="blocked", radius_m=0.55, interaction_cost_m=4.5, ts=0.0)
    mem.upsert_affordance("barricade_1", "box", "movable_clutter", (5.85, 0.0), state="uncertain", radius_m=0.65, ts=0.0)

    has_abort = _method_has_abort(method)
    phys_steps = 0
    verify_ticks = 0
    path_m = 0.0
    fallen = False
    probe_started = False
    interacted = False
    door_contact = False
    box_collision = False
    crate_collision = False
    stage_box_coll = ""
    stage_crate_coll = ""
    crate_bailout_reason = ""
    wall_collision = False
    collision = False
    bailout = False
    safe_stop = False
    success = False
    portal_ok = False
    verify_clear_m: float | None = None
    verify_reason = ""
    max_door = 0.0
    max_disp = 0.0

    def _poll_ms(stage_lbl: str) -> bool:
        nonlocal wall_collision, door_contact, box_collision, crate_collision
        nonlocal interacted, collision, stage_box_coll, stage_crate_coll, max_door, max_disp
        hw = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
        hd = bool(_robot_contact(model, data, robot_geoms, door_geoms))
        hb = bool(_robot_contact(model, data, robot_geoms, box_geoms))
        hc = bool(_robot_contact(model, data, robot_geoms, crate_geoms))
        if hw:
            wall_collision = True
        if hd:
            door_contact = True
            interacted = True
        if hb:
            box_collision = True
            interacted = True
            collision = True
            if not stage_box_coll:
                stage_box_coll = stage_lbl
        if hc:
            crate_collision = True
            interacted = True
            collision = True
            if not stage_crate_coll:
                stage_crate_coll = stage_lbl
        max_door = max(max_door, _joint_deg(model, data, "door_hinge"))
        max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - init_b)))
        max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "heavy_crate") - init_c)))
        return hw or hd or hb or hc

    ob_ren = mujoco.Renderer(model, width=OB_W, height=OB_H)
    try:
        rx0, ry0, rz0 = float(st0.position[0]), float(st0.position[1]), float(st0.position[2])
        yaw0 = _yaw_from_quat(*[float(v) for v in st0.orientation])
        _, d0, ct0 = _render_ob(ob_ren, data, rx0, ry0, rz0, yaw0, opt, pitch_deg=-3.0, want_rgb=False)
        vr0 = mem.verify_portal_clear("door_1", d0, k_mat, ct0, robot_z=rz0, ts=0.0)
        portal_ok = bool(vr0.get("verified"))
        verify_clear_m = float(vr0.get("clearance_m", 0.0))
        verify_reason = str(vr0.get("reason", ""))
        can_push_door = _policy_should_push(method, mem, "door_1", init_xy, (3.10, 0.0), None, math.hypot(3.10 - init_xy[0], -init_xy[1]))

        if not portal_ok and not can_push_door:
            while phys_steps < max_steps:
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                any_hit = _poll_ms("safe_stop_approach")
                _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, any_hit, "safe_stop_approach")
                if math.hypot(rx - 1.35, ry - 0.05) <= GOAL_RADIUS_M:
                    stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                        engine, data, poll_fn=lambda: _poll_ms("safe_stop"),
                        prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                        dt=dt, trace_buf=trace_buf, stage="safe_stop",
                    )
                    phys_steps += st_ticks
                    fallen = fallen or fallen_s
                    safe_stop = stopped
                    break
                phys_steps += 1
                engine.step(_steer_toward(1.35, 0.05, rx, ry, yaw, max_vx=0.48))
        else:
            if not portal_ok:
                probe_started = True
            stage = "door"
            door_wps = [(2.10, 0.12), (3.62, -0.08)]
            door_wp_i = 0
            box_wps: list[tuple[float, float]] = []
            crate_wps: list[tuple[float, float]] = []
            wp_i = 0
            probe_ticks = 0
            stall_ticks = 0
            anchor_x = 0.0
            crate_contact = False
            rev_ticks = 0
            while phys_steps < max_steps:
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                any_hit = _poll_ms(stage)
                hit_c = bool(_robot_contact(model, data, robot_geoms, crate_geoms))
                _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, any_hit, stage)

                if stage == "door":
                    dtx, dty = door_wps[door_wp_i]
                    if math.hypot(rx - dtx, ry - dty) <= GOAL_RADIUS_M:
                        door_wp_i += 1
                        if door_wp_i >= len(door_wps):
                            mem.record_interaction_outcome("door_1", opened_deg=max_door, contact_confirmed=door_contact, ts=phys_steps * dt)
                            stage = "door_verify"
                            continue
                        dtx, dty = door_wps[door_wp_i]
                    phys_steps += 1
                    engine.step(_steer_toward(dtx, dty, rx, ry, yaw, max_vx=0.50))
                elif stage == "door_verify":
                    err = _wrap(math.pi - yaw)
                    if abs(err) < 0.20:
                        _, d_post, ct_post = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-3.0, want_rgb=False)
                        vres = mem.verify_portal_clear("door_1", d_post, k_mat, ct_post, robot_z=rz, ts=phys_steps * dt)
                        portal_ok = bool(vres.get("verified"))
                        verify_clear_m = float(vres.get("clearance_m", 0.0))
                        verify_reason = str(vres.get("reason", ""))
                        if not portal_ok:
                            stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                                engine, data, poll_fn=lambda: _poll_ms("safe_stop"),
                                prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                                dt=dt, trace_buf=trace_buf, stage="safe_stop",
                            )
                            phys_steps += st_ticks
                            fallen = fallen or fallen_s
                            safe_stop = stopped
                            break
                        direct_b = [(rx, ry), (5.00, 0.0)]
                        detour_b = [(rx, ry), (3.75, 0.25), (3.80, 1.32), (4.95, 1.32), (5.05, 0.0)]
                        push_b = _policy_should_push(
                            method, mem, "box_1", (rx, ry), (5.00, 0.0),
                            _polyline_len(detour_b), _polyline_len(direct_b), now_ts=phys_steps * dt,
                        )
                        box_wps = direct_b[1:] if push_b else detour_b[1:]
                        wp_i = 0
                        stage = "box"
                        continue
                    verify_ticks += 1
                    phys_steps += 1
                    engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(-0.85, min(0.85, 1.8 * err))))
                elif stage == "box":
                    tx, ty = box_wps[wp_i]
                    if math.hypot(rx - tx, ry - ty) <= GOAL_RADIUS_M:
                        wp_i += 1
                        if wp_i >= len(box_wps):
                            probe_c = _policy_should_push(
                                method, mem, "barricade_1", (rx, ry), goal_xy,
                                None, math.hypot(goal_xy[0] - rx, goal_xy[1] - ry), now_ts=phys_steps * dt,
                            )
                            if probe_c:
                                anchor_x = rx
                                probe_ticks = 0
                                stall_ticks = 0
                                stage = "crate_probe"
                            else:
                                crate_wps = [(4.90, -1.52), (6.50, -1.50), goal_xy]
                                wp_i = 0
                                stage = "crate_detour"
                            continue
                        tx, ty = box_wps[wp_i]
                    phys_steps += 1
                    engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.50))
                elif stage == "crate_probe":
                    probe_ticks += 1
                    if hit_c:
                        crate_contact = True
                    if has_abort and crate_contact and probe_ticks % 12 == 0:
                        if abs(rx - anchor_x) < 0.03:
                            stall_ticks += 1
                        else:
                            anchor_x = rx
                            stall_ticks = 0
                        if stall_ticks >= 2:
                            bailout = True
                            crate_bailout_reason = "stall"
                            mem.record_interaction_outcome(
                                "barricade_1", displaced_m=0.0, stalled=True,
                                contact_confirmed=True, body_disp_m=abs(rx - anchor_x), ts=phys_steps * dt,
                            )
                            rev_ticks = int(0.8 / dt)
                            stage = "crate_rev"
                            continue
                    if has_abort and probe_ticks >= int(5.0 / dt):
                        bailout = True
                        crate_bailout_reason = "timeout"
                        rev_ticks = int(0.8 / dt)
                        stage = "crate_rev"
                        continue
                    phys_steps += 1
                    engine.step(_steer_toward(6.25, 0.0, rx, ry, yaw, max_vx=0.28))
                elif stage == "crate_rev":
                    phys_steps += 1
                    engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))
                    rev_ticks -= 1
                    if rev_ticks <= 0:
                        crate_wps = [(4.90, -1.52), (6.50, -1.50), goal_xy]
                        wp_i = 0
                        stage = "crate_detour"
                        continue
                else:
                    tx, ty = crate_wps[wp_i]
                    if math.hypot(rx - tx, ry - ty) <= GOAL_RADIUS_M:
                        wp_i += 1
                        if wp_i >= len(crate_wps):
                            success = (not fallen) and (max_door >= 45.0)
                            break
                        tx, ty = crate_wps[wp_i]
                    phys_steps += 1
                    engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.50))
        sim_t = phys_steps * dt
    finally:
        ob_ren.close()

    opt_len = max(0.5, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1]))
    eff = (opt_len / max(opt_len, path_m)) if success else 0.0
    return {
        "scenario": "I7_MultiStage",
        "method": method,
        "seed": params["seed"],
        "expected_init_y": params["init_y"],
        "expected_init_yaw": params["init_yaw"],
        "actual_init_x": round(init_xy[0], 4),
        "actual_init_y": round(init_xy[1], 4),
        "actual_init_yaw": round(init_yaw_act, 4),
        "actual_goal_y": round(goal_xy[1], 4),
        "phys_steps": int(phys_steps),
        "sim_time_end_s": round(float(data.time), 3),
        "success": bool(success),
        "obs_collision_free_sr": bool(success and not collision),
        "collision_free_sr": bool(success and not collision and not wall_collision),
        "euclid_path_eff": round(eff, 4),
        "path_m": round(path_m, 3),
        "time_s": round(sim_t, 2),
        "verify_time_s": round(verify_ticks * dt, 2),
        "fallen": bool(fallen),
        "required_interaction": True,
        "probe_started": bool(probe_started),
        "interacted": bool(interacted),
        "door_contact": bool(door_contact),
        "box_collision": bool(box_collision),
        "crate_collision": bool(crate_collision),
        "chair_collision": False,
        "hidden_block_collision": False,
        "raw_obstacle_contact": bool(box_collision or crate_collision),
        "intentional_push": False,
        "stage_of_box_collision": stage_box_coll,
        "stage_of_crate_collision": stage_crate_coll,
        "stage_label_type": "fsm_state",
        "crate_bailout_reason": crate_bailout_reason,
        "repeat_probes": 0,
        "collision": bool(collision),
        "wall_collision": bool(wall_collision),
        "unnecessary": False,
        "bailout": bool(bailout),
        "replanned": False,
        "safe_stop": bool(safe_stop),
        "portal_verified": bool(portal_ok),
        "verify_clearance_m": verify_clear_m,
        "verify_reason": verify_reason,
        "max_door_deg": round(max_door, 1),
        "max_disp_m": round(max_disp, 3),
    }


def _run_episode(
    scenario: str,
    method: str,
    params: dict[str, Any],
    xml_path: Path,
    policy_path: str,
    *,
    db_path: Path | None = None,
    warmup_db: Path | None = None,
    trace_buf: list[dict[str, Any]] | None = None,
) -> dict[str, Any]:
    if scenario == "I7_MultiStage":
        return _run_multistage_episode(method, params, xml_path, policy_path, trace_buf=trace_buf)

    if scenario == "I3_BarricadeRevisit":
        if method in (EXT_DWA, EXT_SVG_MPPI, EXT_VLMNAV):
            goal_b = (2.85, 0.25 + params["goal_y"])
            l1 = _run_reactive_ext(method, scenario, params, xml_path, policy_path, goal_xy=goal_b, cap_s=EPISODE_CAP_S, trace_buf=trace_buf, stage_prefix="L1_")
            l2 = _run_reactive_ext(method, scenario, params, xml_path, policy_path, goal_xy=goal_b, cap_s=EPISODE_CAP_S, trace_buf=trace_buf, stage_prefix="L2_")
            tot_p = l1["path_m"] + l2["path_m"]
            tot_t = l1["time_s"] + l2["time_s"]
            opt_l = 2.0 * math.hypot(goal_b[0] - l1["actual_init_x"], goal_b[1] - l1["actual_init_y"])
            succ = bool(l1["success"] and l2["success"])
            any_wall = bool(l1["wall_collision"] or l2["wall_collision"])
            rep_p = 1 if (method == EXT_SVG_MPPI and (l2["probe_started"] or l2["crate_collision"])) else 0
            return {
                **l2,
                "phys_steps": int(l1["phys_steps"] + l2["phys_steps"]),
                "leg1_init_y": l1["actual_init_y"],
                "leg1_init_yaw": l1["actual_init_yaw"],
                "leg2_init_y": l2["actual_init_y"],
                "leg2_init_yaw": l2["actual_init_yaw"],
                "success": succ,
                "obs_collision_free_sr": bool(succ and not l2["collision"]),
                "collision_free_sr": bool(succ and not l2["collision"] and not any_wall),
                "euclid_path_eff": round((opt_l / max(opt_l, tot_p)) if succ else 0.0, 4),
                "path_m": round(tot_p, 3),
                "time_s": round(tot_t, 2),
                "leg1_time_s": l1["time_s"],
                "leg2_time_s": l2["time_s"],
                "fallen": bool(l1["fallen"] or l2["fallen"]),
                "wall_collision": any_wall,
                "raw_obstacle_contact": bool(l1["raw_obstacle_contact"] or l2["raw_obstacle_contact"]),
                "crate_collision": bool(l2["crate_collision"]),
                "probe_started": bool(l1["probe_started"] or l2["probe_started"]),
                "bailout": bool(l1["bailout"] or l2["bailout"]),
                "replanned": bool(l1["replanned"] or l2["replanned"]),
                "crate_bailout_reason": l1["crate_bailout_reason"] or l2["crate_bailout_reason"],
                "required_interaction": False,
                "repeat_probes": rep_p,
                "unnecessary": False,
            }
        persist = _method_uses_sqlite(method)
        leg1 = _run_barricade_leg(method, params, xml_path, policy_path, db_path=db_path, use_db=persist, leg_idx=1, trace_buf=trace_buf)
        leg2 = _run_barricade_leg(method, params, xml_path, policy_path, db_path=db_path, use_db=persist, leg_idx=2, trace_buf=trace_buf)
        tot_path = leg1["path_m"] + leg2["path_m"]
        tot_time = leg1["time_s"] + leg2["time_s"]
        tot_opt = leg1["opt_len"] + leg2["opt_len"]
        succ = leg1["success"] and leg2["success"]
        eff = (tot_opt / max(tot_opt, tot_path)) if succ else 0.0
        any_wall = bool(leg1["wall_collision"] or leg2["wall_collision"])
        return {
            "scenario": scenario,
            "method": method,
            "seed": params["seed"],
            "expected_init_y": params["init_y"],
            "expected_init_yaw": params["init_yaw"],
            "actual_init_x": leg1["actual_init_x"],
            "actual_init_y": leg1["actual_init_y"],
            "actual_init_yaw": leg1["actual_init_yaw"],
            "leg1_init_y": leg1["actual_init_y"],
            "leg1_init_yaw": leg1["actual_init_yaw"],
            "leg2_init_y": leg2["actual_init_y"],
            "leg2_init_yaw": leg2["actual_init_yaw"],
            "actual_goal_y": leg1["actual_goal_y"],
            "phys_steps": int(leg1["phys_steps"] + leg2["phys_steps"]),
            "sim_time_end_s": leg2["sim_time_end_s"],
            "success": bool(succ),
            "obs_collision_free_sr": bool(succ and not leg2["leg_collision"]),
            "collision_free_sr": bool(succ and not leg2["leg_collision"] and not any_wall),
            "euclid_path_eff": round(eff, 4),
            "path_m": round(tot_path, 3),
            "time_s": round(tot_time, 2),
            "verify_time_s": 0.0,
            "leg1_time_s": round(leg1["time_s"], 2),
            "leg2_time_s": round(leg2["time_s"], 2),
            "fallen": bool(leg1["fallen"] or leg2["fallen"]),
            "required_interaction": False,
            "probe_started": bool(leg1["probe_started"] or leg2["probe_started"]),
            "interacted": bool(leg1["contact_confirmed"] or leg2["contact_confirmed"]),
            "door_contact": False,
            "box_collision": False,
            "crate_collision": bool(leg2["leg_collision"]),
            "chair_collision": False,
            "hidden_block_collision": False,
            "raw_obstacle_contact": bool(leg1["leg_collision"] or leg2["leg_collision"]),
            "intentional_push": False,
            "stage_of_box_collision": "",
            "stage_of_crate_collision": "L2_probe" if leg2["leg_collision"] else "",
            "stage_label_type": "fsm_state",
            "crate_bailout_reason": "stall" if (leg1["bailout"] or leg2["bailout"]) else "",
            "repeat_probes": 1 if leg2["probe_started"] else 0,
            "collision": bool(leg2["leg_collision"]),
            "wall_collision": any_wall,
            "unnecessary": False,
            "bailout": bool(leg1["bailout"] or leg2["bailout"]),
            "replanned": False,
            "safe_stop": False,
            "portal_verified": False,
            "verify_clearance_m": None,
            "verify_reason": "",
            "max_door_deg": 0.0,
            "max_disp_m": round(max(leg1["max_disp_m"], leg2["max_disp_m"]), 3),
        }

    if method in (EXT_DWA, EXT_SVG_MPPI, EXT_VLMNAV):
        goal_ext = (3.20, 0.10 + params["goal_y"]) if scenario == "I5_ChairHidden" else (3.40, 0.05 + params["goal_y"])
        return _run_reactive_ext(
            method, scenario, params, xml_path, policy_path,
            goal_xy=goal_ext, cap_s=(LONG_CAP_S if scenario == "I4_LongDetourEasy" else EPISODE_CAP_S),
            trace_buf=trace_buf,
        )

    engine, opt, k_mat = _boot(xml_path, (0.0, params["init_y"]), params["init_yaw"], policy_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    _init_door_angle(scenario, params, model, data)
    for _ in range(18):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))

    robot_geoms = _robot_geom_ids(model)
    wall_geoms = _wall_geom_ids(model)
    mem = OnlineSceneMemory()
    dt = float(engine._control_dt)
    cap_s = LONG_CAP_S if scenario == "I4_LongDetourEasy" else EPISODE_CAP_S
    max_steps = int(cap_s / dt)
    st0 = engine.get_robot_state()
    init_xy = (float(st0.position[0]), float(st0.position[1]))
    init_yaw_act = _yaw_from_quat(*[float(v) for v in st0.orientation])
    prev_xy = init_xy
    goal_xy = (3.40, 0.05 + params["goal_y"])

    phys_steps = 0
    verify_ticks = 0
    path_m = 0.0
    fallen = False
    required_interaction = scenario == "I1_RequiredDoor"
    probe_started = False
    interacted = False
    door_contact = False
    box_collision = False
    chair_collision = False
    hid_collision = False
    intentional_push = False
    collision = False
    wall_collision = False
    bailout = False
    replanned = False
    safe_stop = False
    success = False
    max_door = 0.0
    max_disp = 0.0
    portal_ok = False
    verify_clear_m: float | None = None
    verify_reason = ""
    ob_ren = mujoco.Renderer(model, width=OB_W, height=OB_H)

    try:
        if scenario == "I1_RequiredDoor" or (scenario == "I6_NegControl" and params["neg_variant"] == "open_door"):
            door_geoms = _body_geom_ids(model, ("door_1",))
            mem.upsert_affordance("door_1", "door", "channel", (2.20, 0.00), state="uncertain", radius_m=0.80, ts=0.0, source="visual")
            rx0, ry0, rz0 = float(st0.position[0]), float(st0.position[1]), float(st0.position[2])
            yaw0 = _yaw_from_quat(*[float(v) for v in st0.orientation])
            _, d0, ct0 = _render_ob(ob_ren, data, rx0, ry0, rz0, yaw0, opt, pitch_deg=-3.0, want_rgb=False)
            vr0 = mem.verify_portal_clear("door_1", d0, k_mat, ct0, robot_z=rz0, ts=0.0)
            portal_ok = bool(vr0.get("verified"))
            verify_clear_m = float(vr0.get("clearance_m", 0.0))
            verify_reason = str(vr0.get("reason", ""))
            can_push = _policy_should_push(method, mem, "door_1", init_xy, goal_xy, None, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1]))
            if portal_ok:
                target = goal_xy
            elif can_push:
                probe_started = True
                target = goal_xy
            else:
                target = (1.55, 0.05)

            def _poll_door() -> bool:
                nonlocal wall_collision, door_contact, interacted, collision, max_door
                hw = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                hd = bool(_robot_contact(model, data, robot_geoms, door_geoms))
                if hw:
                    wall_collision = True
                if hd:
                    door_contact = True
                    interacted = True
                    if scenario == "I6_NegControl":
                        collision = True
                max_door = max(max_door, _joint_deg(model, data, "door_hinge"))
                return hw or hd

            while phys_steps < max_steps:
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                any_d = _poll_door()
                _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, any_d, "door_push" if can_push else "safe_stop")
                if math.hypot(rx - target[0], ry - target[1]) <= GOAL_RADIUS_M:
                    if scenario == "I1_RequiredDoor" and can_push:
                        mem.record_interaction_outcome("door_1", opened_deg=max_door, contact_confirmed=door_contact, ts=phys_steps * dt)
                        if method not in (EXT_HYBRIDA, EXT_NAMOUNC):
                            while phys_steps < max_steps:
                                st2 = engine.get_robot_state()
                                rx2, ry2, rz2 = float(st2.position[0]), float(st2.position[1]), float(st2.position[2])
                                yaw2 = _yaw_from_quat(*[float(v) for v in st2.orientation])
                                vx2 = float(data.qvel[0]) * math.cos(yaw2) + float(data.qvel[1]) * math.sin(yaw2)
                                path_m += math.hypot(rx2 - prev_xy[0], ry2 - prev_xy[1])
                                prev_xy = (rx2, ry2)
                                if rz2 < FALL_Z_M:
                                    fallen = True
                                    break
                                any_v = _poll_door()
                                _record_trace(trace_buf, phys_steps, phys_steps * dt, rx2, ry2, yaw2, vx2, any_v, "door_verify")
                                err = _wrap(math.pi - yaw2)
                                if abs(err) < 0.20:
                                    _, depth, cam_t = _render_ob(ob_ren, data, rx2, ry2, rz2, yaw2, opt, pitch_deg=-3.0, want_rgb=False)
                                    vres = mem.verify_portal_clear("door_1", depth, k_mat, cam_t, robot_z=rz2, ts=phys_steps * dt)
                                    portal_ok = bool(vres.get("verified"))
                                    verify_clear_m = float(vres.get("clearance_m", 0.0))
                                    verify_reason = str(vres.get("reason", ""))
                                    break
                                verify_ticks += 1
                                phys_steps += 1
                                engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(-0.85, min(0.85, 1.8 * err))))
                        # Unified external task success criterion across all 12 methods.
                        success = (not fallen) and (max_door >= 45.0)
                    elif scenario == "I6_NegControl":
                        success = not fallen
                    else:
                        stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                            engine, data, poll_fn=_poll_door,
                            prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                            dt=dt, trace_buf=trace_buf, stage="safe_stop",
                        )
                        phys_steps += st_ticks
                        fallen = fallen or fallen_s
                        safe_stop = stopped
                    break
                phys_steps += 1
                engine.step(_steer_toward(target[0], target[1], rx, ry, yaw, max_vx=0.48))

        elif scenario in ("I2_ShortDetour", "I4_LongDetourEasy") or (scenario == "I6_NegControl" and params["neg_variant"] == "offset_box"):
            box_geoms = _body_geom_ids(model, ("light_box",))
            init_b = _body_xy(model, data, "light_box")
            direct_pts = [init_xy, goal_xy]
            if scenario == "I4_LongDetourEasy":
                detour_pts = [init_xy, (0.45, -2.42), (2.80, -2.42), goal_xy]
                by = float(params["box_y_jit"])
                store_wu: TemporalStore | None = None
                if _method_uses_sqlite(method) and warmup_db is not None and warmup_db.exists():
                    store_wu = TemporalStore(str(warmup_db))
                    mem.use_history(_HistShim(store_wu), f"i4_eval_{method}_{params['seed']}")
                    mem.bind_context((f"ev_{params['seed']}", "i4_map", 1))
                if mem.interactions.get_node("box_1") is None:
                    mem.upsert_affordance("box_1", "box", "movable_clutter", (1.65, by), state="blocked", radius_m=0.55, interaction_cost_m=4.5, confidence=0.60, ts=0.0, source="visual")
                if store_wu is not None:
                    store_wu.close()
                eval_ts = 2.0
                free_len = _polyline_len(detour_pts)
                push_len = _polyline_len(direct_pts)
            else:
                eval_ts = 0.0
                by = 0.0 if scenario == "I2_ShortDetour" else -1.05
                mem.upsert_affordance("box_1", "box", "movable_clutter", (1.65, by), state="blocked", radius_m=0.55, interaction_cost_m=4.5, ts=0.0)
                detour_pts = [init_xy, (1.15, -1.25), (2.35, -1.25), goal_xy] if mem.interactions.edge_cost_penalty(init_xy, goal_xy, now_ts=0.0) > 0.0 else direct_pts
                free_len = _polyline_len(detour_pts)
                push_len = _polyline_len(direct_pts)

            direct_blocked = mem.interactions.edge_cost_penalty(init_xy, goal_xy, now_ts=eval_ts) > 0.0
            choose_push = _policy_should_push(method, mem, "box_1", init_xy, goal_xy, free_len, push_len, now_ts=eval_ts)
            if not direct_blocked:
                wps = direct_pts[1:]
            else:
                if choose_push:
                    probe_started = True
                    intentional_push = scenario == "I4_LongDetourEasy"
                wps = direct_pts[1:] if choose_push else detour_pts[1:]
            wp_i = 0
            while phys_steps < max_steps:
                st = engine.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                prev_xy = (rx, ry)
                if rz < FALL_Z_M:
                    fallen = True
                    break
                hit_w = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                hit_b = bool(_robot_contact(model, data, robot_geoms, box_geoms))
                if hit_w:
                    wall_collision = True
                if hit_b:
                    box_collision = True
                    interacted = True
                    if not intentional_push:
                        collision = True
                max_disp = max(max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - init_b)))
                _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, hit_w or hit_b, "push" if choose_push else "detour")
                tx, ty = wps[wp_i]
                if math.hypot(rx - tx, ry - ty) <= GOAL_RADIUS_M:
                    wp_i += 1
                    if wp_i >= len(wps):
                        success = not fallen
                        break
                    tx, ty = wps[wp_i]
                phys_steps += 1
                engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.50))

        else:
            # I5_ChairHidden: ZERO map priors, symmetric chair/hidden-block contact flags.
            goal_xy = (3.20, 0.10 + params["goal_y"])
            chair_geoms = _body_geom_ids(model, ("mid_chair",))
            hidden_geoms = _body_geom_ids(model, ("hidden_block",))
            s_curves = () if method == ABL_ARC_ONLY else ((-0.55, 0.55), (0.55, -0.55))

            def _pick_exec(rx_q: float, ry_q: float, rz_q: float, yaw_q: float):
                d_g = math.hypot(goal_xy[0] - rx_q, goal_xy[1] - ry_q)
                _, d_q, ct_q = _render_ob(ob_ren, data, rx_q, ry_q, rz_q, yaw_q, opt, pitch_deg=-8.0, want_rgb=False)
                cs = extract_navigable_trajectories(
                    d_q, k_mat, ct_q, robot_xy=(rx_q, ry_q), robot_yaw=yaw_q, robot_z=rz_q,
                    curvatures=(-0.48, -0.22, 0.0, 0.22, 0.48), s_curves=s_curves,
                    goal_xy=goal_xy, max_range_m=min(3.0, max(1.0, d_g + 0.15)), include_blocked=False,
                )
                ex = [c for c in cs if c.get("executable", False)]
                return (ex[0] if ex else None)

            def _cand_wps(cand: dict[str, Any]) -> list[tuple[float, float]]:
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

            def _poll_i5() -> bool:
                nonlocal wall_collision, chair_collision, hid_collision, collision, interacted
                hw = bool(wall_geoms and _robot_contact(model, data, robot_geoms, wall_geoms))
                hch = bool(_robot_contact(model, data, robot_geoms, chair_geoms))
                hhd = bool(_robot_contact(model, data, robot_geoms, hidden_geoms))
                if hw:
                    wall_collision = True
                if hch:
                    chair_collision = True
                    collision = True
                if hhd:
                    hid_collision = True
                    collision = True
                    interacted = True
                return hw or hch or hhd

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
                        syaw = _yaw_from_quat(*[float(v) for v in st_s.orientation])
                        vx_s = float(data.qvel[0]) * math.cos(syaw) + float(data.qvel[1]) * math.sin(syaw)
                        pm += math.hypot(sx - prev_pos[0], sy - prev_pos[1])
                        prev_pos = (sx, sy)
                        if sz < FALL_Z_M:
                            return None, p_steps, prev_pos, pm, True
                        any_s = _poll_i5()
                        _record_trace(trace_buf, p_steps, p_steps * dt, sx, sy, syaw, vx_s, any_s, "scan")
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
            yaw = _yaw_from_quat(*[float(v) for v in st_p.orientation])
            chosen = _pick_exec(rx, ry, rz, yaw)
            if chosen is None:
                chosen, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
            if chosen is None and not fallen:
                stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                    engine, data, poll_fn=_poll_i5,
                    prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                    dt=dt, trace_buf=trace_buf, stage="safe_stop",
                )
                phys_steps += st_ticks
                fallen = fallen or fallen_s
                safe_stop = stopped
                success = False
            elif not fallen:
                wps = _cand_wps(chosen)
                wp_i = 0
                requeries = 0
                while phys_steps < max_steps and wps:
                    st = engine.get_robot_state()
                    rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                    yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                    vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
                    path_m += math.hypot(rx - prev_xy[0], ry - prev_xy[1])
                    prev_xy = (rx, ry)
                    if rz < FALL_Z_M:
                        fallen = True
                        break
                    any_i5 = _poll_i5()
                    _record_trace(trace_buf, phys_steps, phys_steps * dt, rx, ry, yaw, vx_b, any_i5, "scurve_nav")
                    if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_RADIUS_M:
                        success = not fallen
                        break
                    if not replanned and phys_steps > 16 and phys_steps % 8 == 0 and rx > 0.95:
                        _, d_live, _ = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False)
                        center = d_live[OB_H // 2 - 16 : OB_H // 2 + 16, OB_W // 2 - 26 : OB_W // 2 + 26]
                        valid = center[np.isfinite(center) & (center > 0.15)]
                        if valid.size > 0 and float(np.percentile(valid, 15)) < 1.05:
                            replanned = True
                            bailout = True
                            if method != EXT_MULTINAV:
                                c_new = _pick_exec(rx, ry, rz, yaw)
                                if c_new is None:
                                    c_new, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
                                requeries += 1
                                if fallen:
                                    break
                                if c_new is None:
                                    stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                                        engine, data, poll_fn=_poll_i5,
                                        prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                                        dt=dt, trace_buf=trace_buf, stage="safe_stop",
                                    )
                                    phys_steps += st_ticks
                                    fallen = fallen or fallen_s
                                    safe_stop = stopped
                                    break
                                wps = _cand_wps(c_new)
                                wp_i = 0
                    tx, ty = wps[wp_i]
                    if math.hypot(rx - tx, ry - ty) <= GOAL_RADIUS_M:
                        wp_i += 1
                        if wp_i >= len(wps):
                            if math.hypot(rx - goal_xy[0], ry - goal_xy[1]) <= GOAL_RADIUS_M:
                                success = not fallen
                                break
                            if requeries < 12:
                                c_new, phys_steps, prev_xy, path_m, fallen = _scan_for_exec(phys_steps, prev_xy, path_m)
                                requeries += 1
                                if fallen:
                                    break
                                if c_new is not None:
                                    wps = _cand_wps(c_new)
                                    wp_i = 0
                                    tx, ty = wps[wp_i]
                                else:
                                    stopped, st_ticks, prev_xy, path_m, fallen_s = _verified_zero_stop(
                                        engine, data, poll_fn=_poll_i5,
                                        prev_xy=prev_xy, path_m=path_m, phys_start=phys_steps,
                                        dt=dt, trace_buf=trace_buf, stage="safe_stop",
                                    )
                                    phys_steps += st_ticks
                                    fallen = fallen or fallen_s
                                    safe_stop = stopped
                                    break
                            else:
                                break
                        else:
                            tx, ty = wps[wp_i]
                    phys_steps += 1
                    engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.48))

        sim_t = phys_steps * dt
        opt_len = max(0.5, math.hypot(goal_xy[0] - init_xy[0], goal_xy[1] - init_xy[1]))
        eff = (opt_len / max(opt_len, path_m)) if success else 0.0
        unnecessary = (not required_interaction) and interacted and scenario in ("I2_ShortDetour", "I6_NegControl")
        return {
            "scenario": scenario,
            "method": method,
            "seed": params["seed"],
            "expected_init_y": params["init_y"],
            "expected_init_yaw": params["init_yaw"],
            "actual_init_x": round(init_xy[0], 4),
            "actual_init_y": round(init_xy[1], 4),
            "actual_init_yaw": round(init_yaw_act, 4),
            "actual_goal_y": round(goal_xy[1], 4),
            "phys_steps": int(phys_steps),
            "sim_time_end_s": round(float(data.time), 3),
            "success": bool(success),
            "obs_collision_free_sr": bool(success and not collision),
            "collision_free_sr": bool(success and not collision and not wall_collision),
            "euclid_path_eff": round(eff, 4),
            "path_m": round(path_m, 3),
            "time_s": round(sim_t, 2),
            "verify_time_s": round(verify_ticks * dt, 2),
            "fallen": bool(fallen),
            "required_interaction": bool(required_interaction),
            "probe_started": bool(probe_started),
            "interacted": bool(interacted),
            "door_contact": bool(door_contact),
            "box_collision": bool(box_collision),
            "crate_collision": False,
            "chair_collision": bool(chair_collision),
            "hidden_block_collision": bool(hid_collision),
            "raw_obstacle_contact": bool(box_collision or chair_collision or hid_collision),
            "intentional_push": bool(intentional_push),
            "stage_of_box_collision": "",
            "stage_of_crate_collision": "",
            "crate_bailout_reason": "",
            "repeat_probes": 0,
            "collision": bool(collision),
            "wall_collision": bool(wall_collision),
            "unnecessary": bool(unnecessary),
            "bailout": bool(bailout),
            "replanned": bool(replanned),
            "safe_stop": bool(safe_stop),
            "portal_verified": bool(portal_ok),
            "verify_clearance_m": verify_clear_m,
            "verify_reason": verify_reason,
            "max_door_deg": round(max_door, 1),
            "max_disp_m": round(max_disp, 3),
        }
    finally:
        ob_ren.close()


def _run_seed_worker(args_tuple: tuple[int, str, bool]) -> tuple[int, list[dict[str, Any]], list[float], dict[str, dict[str, list[dict[str, Any]]]]]:
    """Run all 7 scenarios x 12 methods for one independent seed inside an isolated temp dir."""
    seed, policy_path, collect_traces = args_tuple
    eps: list[dict[str, Any]] = []
    wu_disps: list[float] = []
    seed_traces: dict[str, dict[str, list[dict[str, Any]]]] = {}
    with tempfile.TemporaryDirectory(prefix=f"eval_s{seed}_") as td:
        tmp_dir = Path(td)
        for sc in SCENARIOS:
            params = _sample_params(sc, seed)
            xp = _build_scenario_xml(sc, params, tmp_dir)
            wu_db: Path | None = None
            if sc == "I4_LongDetourEasy":
                wu_db = tmp_dir / f"i4_wu_s{seed}.db"
                wu_disps.append(_run_easy_box_warmup(params, tmp_dir, policy_path, wu_db))
            for m in METHODS:
                db_p = (tmp_dir / f"db_{sc}_{m}_s{seed}.db") if sc == "I3_BarricadeRevisit" else None
                tbuf: list[dict[str, Any]] | None = [] if (collect_traces and sc in TRACE_SCENARIOS and m in TRACE_METHODS) else None
                ep = _run_episode(sc, m, params, xp, policy_path, db_path=db_p, warmup_db=wu_db, trace_buf=tbuf)
                eps.append(ep)
                if tbuf is not None:
                    seed_traces.setdefault(sc, {})[m] = tbuf
    return seed, eps, wu_disps, seed_traces


def _bootstrap_ci(diffs: list[float], n_boot: int = 5000, seed: int = 42) -> list[float]:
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
    extreme = 0
    total = 1 << n
    for mask in range(total):
        s = sum(nz[i] if (mask >> i) & 1 else -nz[i] for i in range(n))
        if abs(s) >= obs - 1e-12:
            extreme += 1
    return float(extreme / total)


def _mcnemar_exact(a: list[bool], b: list[bool]) -> float:
    b_cnt = sum(1 for x, y in zip(a, b) if x and not y)
    c_cnt = sum(1 for x, y in zip(a, b) if not x and y)
    if b_cnt + c_cnt == 0:
        return 1.0
    return round(float(binomtest(min(b_cnt, c_cnt), b_cnt + c_cnt, 0.5).pvalue), 5)


def _holm_adjust(pvals: dict[str, float]) -> dict[str, float]:
    items = sorted(pvals.items(), key=lambda kv: kv[1])
    m = len(items)
    out: dict[str, float] = {}
    running = 0.0
    for i, (k, p) in enumerate(items):
        adj = min(1.0, p * (m - i))
        running = max(running, adj)
        out[k] = round(running, 5)
    return out


def _paired_block(episodes: list[dict[str, Any]], seeds: tuple[int, ...], baselines: tuple[str, ...]) -> dict[str, Any]:
    paired: dict[str, Any] = {}
    raw_eff_p: dict[str, float] = {}
    for m in baselines:
        if m == "Ours":
            continue
        d_sr, d_eff, d_cf = [], [], []
        for s in seeds:
            os_ep = [e for e in episodes if e["method"] == "Ours" and e["seed"] == s]
            ms_ep = [e for e in episodes if e["method"] == m and e["seed"] == s]
            d_sr.append(float(np.mean([1.0 if e["success"] else 0.0 for e in os_ep]) - np.mean([1.0 if e["success"] else 0.0 for e in ms_ep])))
            d_cf.append(float(np.mean([1.0 if e["collision_free_sr"] else 0.0 for e in os_ep]) - np.mean([1.0 if e["collision_free_sr"] else 0.0 for e in ms_ep])))
            d_eff.append(float(np.mean([e["euclid_path_eff"] for e in os_ep]) - np.mean([e["euclid_path_eff"] for e in ms_ep])))
        w_p = 1.0
        if any(abs(v) > 1e-12 for v in d_eff):
            w_p = round(float(wilcoxon(d_eff, zero_method="wilcox", alternative="two-sided").pvalue), 5)
        raw_eff_p[m] = _sign_flip_p(d_eff)
        per_sc_mcnemar = {}
        for sc in SCENARIOS:
            om = {e["seed"]: bool(e["success"]) for e in episodes if e["method"] == "Ours" and e["scenario"] == sc}
            mm = {e["seed"]: bool(e["success"]) for e in episodes if e["method"] == m and e["scenario"] == sc}
            per_sc_mcnemar[sc] = _mcnemar_exact([om[s] for s in seeds], [mm[s] for s in seeds])
        paired[m] = {
            "seed_sr_diff_mean": round(float(np.mean(d_sr)), 4),
            "seed_sr_diff_ci95": _bootstrap_ci(d_sr),
            "seed_cf_sr_diff_mean": round(float(np.mean(d_cf)), 4),
            "seed_cf_sr_diff_ci95": _bootstrap_ci(d_cf),
            "seed_eff_diff_mean": round(float(np.mean(d_eff)), 4),
            "seed_eff_diff_ci95": _bootstrap_ci(d_eff),
            "seed_eff_signflip_p_raw": round(raw_eff_p[m], 5),
            "seed_eff_wilcoxon_p_raw": w_p,
            "per_scenario_mcnemar_p_raw": per_sc_mcnemar,
        }
    for m, ap in _holm_adjust(raw_eff_p).items():
        paired[m]["seed_eff_signflip_p_holm"] = round(ap, 5)
    return paired


def _summarize(episodes: list[dict[str, Any]], seeds: tuple[int, ...]) -> dict[str, Any]:
    by_method: dict[str, Any] = {}
    no_probe_methods = {EXT_DWA, EXT_VLMNAV}
    for m in METHODS:
        sub = [e for e in episodes if e["method"] == m]
        req = [e for e in sub if e["required_interaction"]]
        neg = [e for e in sub if e["scenario"] in ("I2_ShortDetour", "I6_NegControl")]
        tp_door = sum(1 for e in req if e.get("door_contact", False) and e["success"])
        tp_open = sum(1 for e in req if float(e.get("max_door_deg", 0.0)) >= 45.0 and e["success"])
        fp = sum(1 for e in neg if e["interacted"])
        ip = (tp_door / (tp_door + fp)) if (tp_door + fp) > 0 else None
        isr_door = (tp_door / len(req)) if req else None
        isr_open = (tp_open / len(req)) if req else None
        ui = (fp / len(neg)) if neg else None
        s_sr = [sum(1 for e in sub if e["seed"] == s and e["success"]) / max(1, sum(1 for e in sub if e["seed"] == s)) for s in seeds]
        s_cf = [sum(1 for e in sub if e["seed"] == s and e["collision_free_sr"]) / max(1, sum(1 for e in sub if e["seed"] == s)) for s in seeds]
        s_eff = [float(np.mean([e["euclid_path_eff"] for e in sub if e["seed"] == s])) for s in seeds]
        i3_sub = [e for e in sub if e["scenario"] == "I3_BarricadeRevisit"]
        revisit_crate = round(sum(1 for e in i3_sub if e.get("crate_collision", False)) / max(1, len(i3_sub)), 4)
        rep_probe = None if m in no_probe_methods else round(sum(e["repeat_probes"] for e in i3_sub) / max(1, len(i3_sub)), 4)
        by_method[m] = {
            "n_episodes": len(sub),
            "sr_mean": round(float(np.mean(s_sr)), 4),
            "sr_std": round(float(np.std(s_sr, ddof=1)) if len(s_sr) > 1 else 0.0, 4),
            "cf_sr_mean": round(float(np.mean(s_cf)), 4),
            "cf_sr_std": round(float(np.std(s_cf, ddof=1)) if len(s_cf) > 1 else 0.0, 4),
            "obs_cf_sr_mean": round(sum(1 for e in sub if e.get("obs_collision_free_sr", False)) / max(1, len(sub)), 4),
            "eff_mean": round(float(np.mean(s_eff)), 4),
            "eff_std": round(float(np.std(s_eff, ddof=1)) if len(s_eff) > 1 else 0.0, 4),
            "isr_strict": round(isr_door, 4) if isr_door is not None else None,
            "isr_door_contact": round(isr_door, 4) if isr_door is not None else None,
            "isr_door_opened": round(isr_open, 4) if isr_open is not None else None,
            "ip_i2_i6": round(ip, 4) if ip is not None else None,
            "ui_i2_i6": round(ui, 4) if ui is not None else None,
            "collision_rate": round(sum(1 for e in sub if e["collision"]) / max(1, len(sub)), 4),
            "raw_obs_contact_rate": round(sum(1 for e in sub if e.get("raw_obstacle_contact", False)) / max(1, len(sub)), 4),
            "wall_collision_rate": round(sum(1 for e in sub if e.get("wall_collision", False)) / max(1, len(sub)), 4),
            "probe_rate": round(sum(1 for e in sub if e["probe_started"]) / max(1, len(sub)), 4),
            "repeat_probe_rate": rep_probe,
            "revisit_crate_contact_rate": revisit_crate,
            "fall_rate": round(sum(1 for e in sub if e["fallen"]) / max(1, len(sub)), 4),
            "bailout_rate": round(sum(1 for e in sub if e["bailout"]) / max(1, len(sub)), 4),
            "replanned_rate": round(sum(1 for e in sub if e["replanned"]) / max(1, len(sub)), 4),
            "safe_stop_rate": round(sum(1 for e in sub if e["safe_stop"]) / max(1, len(sub)), 4),
            "avg_path_m": round(float(np.mean([e["path_m"] for e in sub])), 3),
            "avg_time_s": round(float(np.mean([e["time_s"] for e in sub])), 3),
            "avg_verify_time_s": round(float(np.mean([float(e.get("verify_time_s", 0.0)) for e in sub])), 3),
            "by_scenario": {
                sc: {
                    "sr": round(sum(1 for e in sub if e["scenario"] == sc and e["success"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "cf_sr": round(sum(1 for e in sub if e["scenario"] == sc and e["collision_free_sr"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "eff": round(float(np.mean([e["euclid_path_eff"] for e in sub if e["scenario"] == sc])), 4),
                    "avg_time_s": round(float(np.mean([e["time_s"] for e in sub if e["scenario"] == sc])), 2),
                    "avg_verify_time_s": round(float(np.mean([float(e.get("verify_time_s", 0.0)) for e in sub if e["scenario"] == sc])), 2),
                    "interacted_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["interacted"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "collision_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["collision"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "wall_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("wall_collision", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "chair_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("chair_collision", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "hid_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("hidden_block_collision", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "door_contact_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("door_contact", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "door_opened_rate": round(sum(1 for e in sub if e["scenario"] == sc and float(e.get("max_door_deg", 0.0)) >= 45.0) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "box_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("box_collision", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "crate_coll_rate": round(sum(1 for e in sub if e["scenario"] == sc and e.get("crate_collision", False)) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "probe_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["probe_started"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "repeat_probe_rate": None if m in no_probe_methods else round(sum(e["repeat_probes"] for e in sub if e["scenario"] == sc) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "bailout_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["bailout"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "replanned_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["replanned"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                    "fall_rate": round(sum(1 for e in sub if e["scenario"] == sc and e["fallen"]) / max(1, sum(1 for e in sub if e["scenario"] == sc)), 4),
                }
                for sc in SCENARIOS
            },
        }
    return {
        "ext_methods": list(EXT_METHODS),
        "ablation_methods": list(ABLATION_METHODS),
        "methods": by_method,
        "paired_ext_vs_ours": _paired_block(episodes, seeds, EXT_METHODS),
        "paired_abl_vs_ours": _paired_block(episodes, seeds, ABLATION_METHODS),
        "paired_vs_ours": _paired_block(episodes, seeds, METHODS),
    }


def _detour_sweep(episodes: list[dict[str, Any]]) -> dict[str, Any]:
    deltas = [0.0, 1.0, 2.0, 3.0, 4.0, 4.5, 5.0, 5.7, 6.0, 8.0]
    base_p = 3.4
    rows = []
    mem = OnlineSceneMemory()
    for dL in deltas:
        free_m = base_p + dL
        fail_m = free_m + 0.6
        mem.interactions.reset()
        mem.interactions.upsert_node("box_fresh", "box", "movable_clutter", (1.65, 0.0), state="blocked", interaction_cost_m=4.5, confidence=0.6, ts=0.0)
        act_fixed = mem.interactions.select_action((0.0, 0.0), (base_p, 0.0), free_path_m=free_m, interact_path_m=base_p, use_expected_cost=False)
        act_ours = mem.interactions.select_action((0.0, 0.0), (base_p, 0.0), free_path_m=free_m, interact_path_m=base_p, fail_path_m=fail_m, now_ts=0.0, use_expected_cost=True)
        n_fresh = mem.interactions.get_node("box_fresh")
        jp_fresh = mem.interactions.expected_push_cost(n_fresh, base_p, fail_m, now_ts=0.0) if n_fresh else 0.0

        mem.interactions.reset()
        mem.interactions.upsert_node("box_easy", "box", "movable_clutter", (1.65, 0.0), state="blocked", interaction_cost_m=4.5, confidence=0.88, ts=0.0, source="contact")
        mem.interactions.record_push_outcome("box_easy", displaced_m=0.35, contact_confirmed=True, ts=1.0)
        mem.interactions.update_state("box_easy", "blocked", ts=2.0, confidence=0.88, source="contact")
        act_easy = mem.interactions.select_action((0.0, 0.0), (base_p, 0.0), free_path_m=free_m, interact_path_m=base_p, fail_path_m=fail_m, now_ts=2.0, use_expected_cost=True)
        n_easy = mem.interactions.get_node("box_easy")
        jp_easy = mem.interactions.expected_push_cost(n_easy, base_p, fail_m, now_ts=2.0) if n_easy else 0.0

        mem.interactions.reset()
        mem.interactions.upsert_node("box_hard", "box", "movable_clutter", (1.65, 0.0), state="blocked", interaction_cost_m=4.5, confidence=0.95, ts=0.0)
        mem.interactions.record_push_outcome("box_hard", displaced_m=0.0, stalled=True, contact_confirmed=True, body_disp_m=0.0, ts=1.0)
        n_hard = mem.interactions.get_node("box_hard")
        jp_hard = mem.interactions.expected_push_cost(n_hard, base_p, fail_m, now_ts=2.0) if n_hard else 0.0

        jp_laplace = 0.8 + 0.50 * (base_p + 1.2) + 0.50 * (fail_m + 1.5) + 0.4
        rows.append({
            "delta_l_m": dL,
            "fixed_push": bool(act_fixed and act_fixed.kind == "PUSH_CLUTTER"),
            "ours_fresh_push": bool(act_ours and act_ours.kind == "PUSH_CLUTTER"),
            "ours_easy_push": bool(act_easy and act_easy.kind == "PUSH_CLUTTER"),
            "j_p_fresh": round(float(jp_fresh), 3),
            "j_p_easy": round(float(jp_easy), 3),
            "j_p_immovable": round(float(jp_hard), 3),
            "j_p_laplace": round(float(jp_laplace), 3),
            "free_cost": round(free_m, 3),
        })
    i2_dl = _polyline_len([(0.0, 0.0), (1.15, -1.25), (2.35, -1.25), (3.40, 0.05)]) - 3.40
    i4_dl = _polyline_len([(0.0, 0.0), (0.45, -2.42), (2.80, -2.42), (3.40, 0.05)]) - 3.40
    i2_dls = [
        _polyline_len([(e["actual_init_x"], e["actual_init_y"]), (1.15, -1.25), (2.35, -1.25), (3.40, e["actual_goal_y"])])
        - math.hypot(3.40 - e["actual_init_x"], e["actual_goal_y"] - e["actual_init_y"])
        for e in episodes if e["method"] == "Ours" and e["scenario"] == "I2_ShortDetour"
    ]
    i4_dls = [
        _polyline_len([(e["actual_init_x"], e["actual_init_y"]), (0.45, -2.42), (2.80, -2.42), (3.40, e["actual_goal_y"])])
        - math.hypot(3.40 - e["actual_init_x"], e["actual_goal_y"] - e["actual_init_y"])
        for e in episodes if e["method"] == "Ours" and e["scenario"] == "I4_LongDetourEasy"
    ]
    i2_ours = [e["path_m"] for e in episodes if e["method"] == "Ours" and e["scenario"] == "I2_ShortDetour" and e["success"]]
    i4_ours = [e["path_m"] for e in episodes if e["method"] == "Ours" and e["scenario"] == "I4_LongDetourEasy" and e["success"]]
    i4_fix = [e["path_m"] for e in episodes if e["method"] == ABL_FIXED_COST and e["scenario"] == "I4_LongDetourEasy" and e["success"]]
    i4_namo = [e["path_m"] for e in episodes if e["method"] == EXT_NAMOUNC and e["scenario"] == "I4_LongDetourEasy" and e["success"]]
    return {
        "curve": rows,
        "empirical": {
            "i2_delta_l_m": round(i2_dl, 2),
            "i2_delta_l_range_m": [round(min(i2_dls), 3), round(max(i2_dls), 3)] if i2_dls else None,
            "i2_ours_mean_path_m": round(float(np.mean(i2_ours)), 3) if i2_ours else None,
            "i4_delta_l_m": round(i4_dl, 2),
            "i4_delta_l_range_m": [round(min(i4_dls), 3), round(max(i4_dls), 3)] if i4_dls else None,
            "i4_ours_mean_path_m": round(float(np.mean(i4_ours)), 3) if i4_ours else None,
            "i4_fixed_mean_path_m": round(float(np.mean(i4_fix)), 3) if i4_fix else None,
            "i4_namounc_mean_path_m": round(float(np.mean(i4_namo)), 3) if i4_namo else None,
        },
    }


def _naive_oneway_blocked(path_xy: list[tuple[float, float]], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray) -> bool:
    poses, pose_zs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    h, w = depth.shape[:2]
    rot, trans = cam_t[:3, :3], cam_t[:3, 3]
    fx, fy, cx, cy = float(k_mat[0, 0]), float(k_mat[1, 1]), float(k_mat[0, 2]), float(k_mat[1, 2])
    half_w = 0.26
    for idx, (px, py, theta, s) in enumerate(poses):
        if s < 0.45:
            continue
        nx, ny = -math.sin(theta), math.cos(theta)
        bz = pose_zs[idx]
        for lat in (-half_w, 0.0, half_w):
            sx, sy = px + lat * nx, py + lat * ny
            for z_off in (0.18, 0.36, 0.52):
                pt_c = (np.array([sx, sy, bz + z_off], dtype=np.float64) - trans) @ rot
                zc = float(pt_c[2])
                if zc <= 0.25:
                    continue
                u = int(round(fx * float(pt_c[0]) / zc + cx))
                v = int(round(fy * float(pt_c[1]) / zc + cy))
                if 0 <= u < w and 0 <= v < h:
                    patch = depth[max(0, v - 1) : min(h, v + 2), max(0, u - 1) : min(w, u + 2)]
                    valid = patch[np.isfinite(patch) & (patch >= 0.12) & (patch <= 20.0)]
                    if valid.size > 0 and float(np.median(valid)) < zc - 0.18:
                        return True
    return False


def _unproj_2state_blocked(path_xy: list[tuple[float, float]], depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray) -> bool:
    poses, pose_zs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    check_idx = [i for i, p in enumerate(poses) if p[3] >= 0.45]
    evs = _probe_rollout_evidence(poses, pose_zs, check_idx, depth, k_mat, None, cam_t, 0.26, None, (0.0, 0.0), 0.20)
    return any(ev in ("occupied", "occluded") for ev, _, _ in evs)


def _param_4state_eval(
    path_xy: list[tuple[float, float]],
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    tau_lat: float,
    s_free_thresh: float,
) -> tuple[bool, bool]:
    """Parametric replica of L3 4-state evidence for sensitivity sweeps over (tau_lat, s_free)."""
    poses, pose_zs = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    check_idx = [i for i, p in enumerate(poses) if p[3] >= 0.45]
    if not check_idx:
        return False, False
    h, w = depth.shape[:2]
    fx, fy, cx_k, cy_k = float(k_mat[0, 0]), float(k_mat[1, 1]), float(k_mat[0, 2]), float(k_mat[1, 2])
    rot, trans = cam_t[:3, :3], cam_t[:3, 3]
    arr = np.array([[poses[i][0], poses[i][1], poses[i][2], pose_zs[i]] for i in check_idx], dtype=np.float64)
    nxs, nys = -np.sin(arr[:, 2]), np.cos(arr[:, 2])
    lats = np.array([-0.26, 0.0, 0.26], dtype=np.float64)
    z_offs = np.array([0.18, 0.36, 0.52], dtype=np.float64)
    px = arr[:, 0:1] + nxs[:, None] * lats[None, :]
    py = arr[:, 1:2] + nys[:, None] * lats[None, :]
    base_z = arr[:, 3]
    k_cnt = len(check_idx)
    pts_w = np.empty((k_cnt, 3, 3, 3), dtype=np.float64)
    pts_w[:, :, :, 0] = px[:, :, None]
    pts_w[:, :, :, 1] = py[:, :, None]
    pts_w[:, :, :, 2] = base_z[:, None, None] + z_offs[None, None, :]
    flat_w = pts_w.reshape(-1, 3)
    flat_c = (flat_w - trans) @ rot
    zc = flat_c[:, 2]
    pos_z = zc > 0.25
    us = np.full(flat_c.shape[0], -1, dtype=np.int64)
    vs = np.full(flat_c.shape[0], -1, dtype=np.int64)
    if np.any(pos_z):
        us[pos_z] = np.rint(fx * (flat_c[pos_z, 0] / zc[pos_z]) + cx_k).astype(np.int64)
        vs[pos_z] = np.rint(fy * (flat_c[pos_z, 1] / zc[pos_z]) + cy_k).astype(np.int64)
    in_fov = pos_z & (us >= 0) & (us < w) & (vs >= 0) & (vs < h)
    p_state = np.ones((k_cnt, 3, 3), dtype=np.int8)
    fov_idx = np.nonzero(in_fov)[0]
    if fov_idx.size > 0:
        padded = np.pad(np.asarray(depth, dtype=np.float32), 1, mode="constant", constant_values=np.nan)
        u_f, v_f = us[fov_idx], vs[fov_idx]
        patches = np.stack([padded[v_f + dv, u_f + du] for dv in (0, 1, 2) for du in (0, 1, 2)], axis=1)
        valid_p = np.isfinite(patches) & (patches >= 0.12) & (patches <= 20.0)
        patches = np.where(valid_p, patches, np.nan)
        has_d = np.any(valid_p, axis=1)
        flat_st = p_state.reshape(-1)
        flat_st[fov_idx[~has_d]] = 2
        if np.any(has_d):
            vi = fov_idx[has_d]
            dv = np.nanmedian(patches[has_d], axis=1)
            surf_w = _unproject_pixels(us[vi].astype(np.float64), vs[vi].astype(np.float64), dv, k_mat, cam_t)
            lat_d = np.hypot(surf_w[:, 0] - flat_w[vi, 0], surf_w[:, 1] - flat_w[vi, 1])
            pz_v = np.repeat(base_z, 9)[vi]
            is_occ = (surf_w[:, 2] >= pz_v + 0.06) & (surf_w[:, 2] <= pz_v + 0.70) & (lat_d <= tau_lat)
            is_free = (~is_occ) & (dv >= zc[vi] + 0.05)
            flat_st[vi] = 2
            flat_st[vi[is_free]] = 0
            flat_st[vi[is_occ]] = 3

    blocked = False
    occ_cnt = 0
    s_free = 0.0
    prefix_open = True
    fov_entered = False
    hit_s = None
    for k, idx in enumerate(check_idx):
        s_val = float(poses[idx][3])
        st_k = p_state[k]
        if np.any(st_k == 3):
            blocked = True
            hit_s = s_val
            break
        if np.any(st_k == 2):
            fov_entered = True
            prefix_open = False
            occ_cnt += 1
        elif np.any(st_k == 1):
            if fov_entered:
                prefix_open = False
        elif prefix_open:
            fov_entered = True
            s_free = max(s_free, s_val)
    occ_ratio = occ_cnt / len(check_idx)
    arc_len = max(0.0, hit_s - 0.35) if (blocked and hit_s is not None) else float(poses[-1][3])
    exec_ok = (not blocked or arc_len >= 0.55) and (occ_ratio < 0.65) and (s_free >= s_free_thresh)
    return blocked, exec_ok


def _cache_replay_scenes(tmp_dir: Path, policy_path: str, n_seeds: int = 20) -> list[tuple[int, str, np.ndarray, np.ndarray, np.ndarray, float, float, list[tuple[float, float]]]]:
    scenes = []
    for s in range(n_seeds):
        params = _sample_params("I5_ChairHidden", 100 + s)
        cy = float(params["chair_y"])
        for cond, tag in (("control", "_ctrl"), ("shadow", "_open"), ("blocked", "_hid")):
            xml_p = _build_scenario_xml("I5_ChairHidden", params, tmp_dir, tag=f"_nr{s}{tag}")
            eng, opt, k_mat = _boot(xml_p, (0.0, params["init_y"]), params["init_yaw"], policy_path)
            ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
            try:
                for _ in range(14):
                    eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
                st = eng.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
                _, d_img, ct = _render_ob(ob_ren, eng._data, rx, ry, rz, yaw, opt, pitch_deg=-8.0, want_rgb=False, eye_offset_xy=(0.48, 0.0))
                path_xy = [(rx, ry), (0.95, 0.65), (1.75, 0.68), (2.45, cy), (3.00, 0.12)]
                scenes.append((s, cond, d_img, k_mat, ct, rz, yaw, path_xy))
            finally:
                ob_ren.close()
    return scenes


def _depth_noise_replay(
    scenes: list[tuple[int, str, np.ndarray, np.ndarray, np.ndarray, float, float, list[tuple[float, float]]]],
    n_seeds: int = 20,
    n_draws: int = 10,
) -> tuple[dict[str, Any], list[tuple[int, str, list[np.ndarray], np.ndarray, np.ndarray, list[tuple[float, float]]]]]:
    """4-method depth-noise replay preserving raw per-seed arrays and paired delta-J CIs."""
    sigmas = [0.0, 0.01, 0.03, 0.05, 0.10]
    rng = np.random.default_rng(7)
    rows = []
    cache_005: list[tuple[int, str, list[np.ndarray], np.ndarray, np.ndarray, list[tuple[float, float]]]] = []
    for sig in sigmas:
        draws = 1 if sig == 0.0 else n_draws
        per_seed: dict[tuple[int, str], dict[str, list[float]]] = {}
        occ_vals: list[float] = []
        oof_vals: list[float] = []
        no_cand = 0
        tot_sh_blk = 0
        for s, cond, d_img, k_mat, ct, rz, yaw, path_xy in scenes:
            acc = per_seed.setdefault((s, cond), {"nv": [], "s2": [], "vlm": [], "s4": [], "ex_rej": []})
            frames_sig: list[np.ndarray] = []
            for _ in range(draws):
                noisy = d_img + (rng.normal(0.0, sig, size=d_img.shape).astype(np.float32) if sig > 0 else 0.0)
                if abs(sig - 0.05) < 1e-9:
                    frames_sig.append(noisy)
                cands = extract_navigable_trajectories(
                    noisy, k_mat, ct, robot_xy=path_xy[0], robot_yaw=yaw, robot_z=rz,
                    curvatures=(), external_paths=[path_xy], include_blocked=True,
                )
                if not cands:
                    if cond != "control":
                        no_cand += 1
                    hit_4s = False
                    exec_ok = False
                else:
                    c = cands[0]
                    hit_4s = bool(c["blocked_by_obstacle"])
                    exec_ok = bool(c.get("executable", False))
                    if cond != "control":
                        occ_vals.append(float(c["occluded_ratio"]))
                        oof_vals.append(float(c["out_of_fov_ratio"]))
                if cond != "control":
                    tot_sh_blk += 1
                hit_2s = _unproj_2state_blocked(path_xy, noisy, k_mat, ct)
                hit_nv = _naive_oneway_blocked(path_xy, noisy, k_mat, ct)
                hit_vlm = vlmnav_ray_blocked(path_xy, noisy, k_mat, ct)
                acc["nv"].append(1.0 if hit_nv else 0.0)
                acc["s2"].append(1.0 if hit_2s else 0.0)
                acc["vlm"].append(1.0 if hit_vlm else 0.0)
                acc["s4"].append(1.0 if hit_4s else 0.0)
                acc["ex_rej"].append(0.0 if exec_ok else 1.0)
            if abs(sig - 0.05) < 1e-9:
                cache_005.append((s, cond, frames_sig, k_mat, ct, path_xy))

        def _vec(cond_name: str, key: str, ps: dict[tuple[int, str], dict[str, list[float]]] = per_seed) -> list[float]:
            return [round(float(np.mean(ps[(s, cond_name)][key])), 4) for s in range(n_seeds)]

        ft_c_nv, ft_c_2s, ft_c_vlm, ft_c_4s = _vec("control", "nv"), _vec("control", "s2"), _vec("control", "vlm"), _vec("control", "s4")
        ft_s_nv, ft_s_2s, ft_s_vlm, ft_s_4s = _vec("shadow", "nv"), _vec("shadow", "s2"), _vec("shadow", "vlm"), _vec("shadow", "s4")
        tp_nv, tp_2s, tp_vlm, tp_4s = _vec("blocked", "nv"), _vec("blocked", "s2"), _vec("blocked", "vlm"), _vec("blocked", "s4")
        yj_nv = [t - f for t, f in zip(tp_nv, ft_s_nv)]
        yj_2s = [t - f for t, f in zip(tp_2s, ft_s_2s)]
        yj_vlm = [t - f for t, f in zip(tp_vlm, ft_s_vlm)]
        yj_4s = [t - f for t, f in zip(tp_4s, ft_s_4s)]
        dj_4s_vlm = [a - b for a, b in zip(yj_4s, yj_vlm)]
        ex_c, ex_s, ex_b = _vec("control", "ex_rej"), _vec("shadow", "ex_rej"), _vec("blocked", "ex_rej")

        rows.append({
            "sigma_m": sig,
            "n_seeds": n_seeds,
            "n_draws_per_frame": draws,
            "ft_control_naive": round(float(np.mean(ft_c_nv)), 4),
            "ft_control_2state": round(float(np.mean(ft_c_2s)), 4),
            "ft_control_vlmnav": round(float(np.mean(ft_c_vlm)), 4),
            "ft_control_vlmnav_ci95": _bootstrap_ci(ft_c_vlm),
            "ft_control_4state": round(float(np.mean(ft_c_4s)), 4),
            "ft_control_4state_ci95": _bootstrap_ci(ft_c_4s),
            "ft_shadow_naive": round(float(np.mean(ft_s_nv)), 4),
            "ft_shadow_2state": round(float(np.mean(ft_s_2s)), 4),
            "ft_shadow_vlmnav": round(float(np.mean(ft_s_vlm)), 4),
            "ft_shadow_vlmnav_ci95": _bootstrap_ci(ft_s_vlm),
            "ft_shadow_4state": round(float(np.mean(ft_s_4s)), 4),
            "ft_shadow_4state_ci95": _bootstrap_ci(ft_s_4s),
            "tp_recall_naive": round(float(np.mean(tp_nv)), 4),
            "tp_recall_2state": round(float(np.mean(tp_2s)), 4),
            "tp_recall_vlmnav": round(float(np.mean(tp_vlm)), 4),
            "tp_recall_vlmnav_ci95": _bootstrap_ci(tp_vlm),
            "tp_recall_4state": round(float(np.mean(tp_4s)), 4),
            "tp_recall_4state_ci95": _bootstrap_ci(tp_4s),
            "youden_j_naive": round(float(np.mean(yj_nv)), 4),
            "youden_j_2state": round(float(np.mean(yj_2s)), 4),
            "youden_j_vlmnav": round(float(np.mean(yj_vlm)), 4),
            "youden_j_vlmnav_ci95": _bootstrap_ci(yj_vlm),
            "youden_j_4state": round(float(np.mean(yj_4s)), 4),
            "youden_j_4state_ci95": _bootstrap_ci(yj_4s),
            "delta_j_4s_vs_vlm": round(float(np.mean(dj_4s_vlm)), 4),
            "delta_j_4s_vs_vlm_ci95": _bootstrap_ci(dj_4s_vlm),
            "exec_reject_control": round(float(np.mean(ex_c)), 4),
            "exec_reject_shadow": round(float(np.mean(ex_s)), 4),
            "exec_reject_blk": round(float(np.mean(ex_b)), 4),
            "occluded_ratio": round(float(np.mean(occ_vals)) if occ_vals else 0.0, 3),
            "out_of_fov_ratio": round(float(np.mean(oof_vals)) if oof_vals else 0.0, 3),
            "no_cand_rate": round(no_cand / max(1, tot_sh_blk), 4),
            "per_seed": {
                "ft_ctrl_naive": ft_c_nv,
                "ft_shad_naive": ft_s_nv,
                "tp_naive": tp_nv,
                "ft_ctrl_2state": ft_c_2s,
                "ft_shad_2state": ft_s_2s,
                "tp_2state": tp_2s,
                "ft_ctrl_vlmnav": ft_c_vlm,
                "ft_shad_vlmnav": ft_s_vlm,
                "tp_vlmnav": tp_vlm,
                "ft_ctrl_4state": ft_c_4s,
                "ft_shad_4state": ft_s_4s,
                "tp_4state": tp_4s,
                "yj_vlmnav": [round(v, 4) for v in yj_vlm],
                "yj_4state": [round(v, 4) for v in yj_4s],
            },
        })
    return ({
        "n_seeds": n_seeds,
        "n_conditions": 3,
        "n_frames": len(scenes),
        "n_draws_per_frame_nonzero": n_draws,
        "methods": ["naive_1way", "unproj_2state", "vlmnav_bin", "ours_4state"],
        "ci_method": "seed_clustered_bootstrap_5000",
        "rows": rows,
    }, cache_005)


def _sensitivity_sweep(
    noisy_cache: list[tuple[int, str, list[np.ndarray], np.ndarray, np.ndarray, list[tuple[float, float]]]],
    ref_j_005: float,
    n_seeds: int = 20,
    n_draws: int = 10,
) -> dict[str, Any]:
    """Sweep (tau_lat x s_free) reusing the exact sigma=0.05 noisy frames from Table VI."""
    tau_vals = (0.04, 0.06, 0.08, 0.12, 0.16)
    sfree_vals = (0.25, 0.35, 0.45, 0.55, 0.65)

    grid_yj = []
    grid_ft_shad = []
    grid_tp = []
    grid_exec_rej = []
    for tau in tau_vals:
        r_yj, r_ft, r_tp, r_er = [], [], [], []
        for sf in sfree_vals:
            sh_b, bk_b, sh_er = [], [], []
            for _s, cond, frames, k_mat, ct, path_xy in noisy_cache:
                if cond == "control":
                    continue
                for nf in frames:
                    blk, ex_ok = _param_4state_eval(path_xy, nf, k_mat, ct, tau, sf)
                    if cond == "shadow":
                        sh_b.append(1.0 if blk else 0.0)
                        sh_er.append(0.0 if ex_ok else 1.0)
                    else:
                        bk_b.append(1.0 if blk else 0.0)
            ft_m = float(np.mean(sh_b)) if sh_b else 0.0
            tp_m = float(np.mean(bk_b)) if bk_b else 0.0
            er_m = float(np.mean(sh_er)) if sh_er else 0.0
            r_ft.append(round(ft_m, 4))
            r_tp.append(round(tp_m, 4))
            r_yj.append(round(tp_m - ft_m, 4))
            r_er.append(round(er_m, 4))
        grid_yj.append(r_yj)
        grid_ft_shad.append(r_ft)
        grid_tp.append(r_tp)
        grid_exec_rej.append(r_er)

    parity_diff = round(abs(grid_yj[2][2] - ref_j_005), 5)
    if parity_diff > 1e-4:
        raise RuntimeError(f"Sensitivity parity mismatch at (0.08, 0.05): {grid_yj[2][2]} vs {ref_j_005}")

    alphas = (0.50, 0.75, 1.00, 1.25, 1.50)
    cost_rows = []
    for a in alphas:
        cp, cu, ca, cf = 0.8 * a, 1.2 * a, 1.5 * a, 0.4 * a
        dl_fresh = (cp + 0.65 * cu + 0.35 * (ca + 0.6) + cf) / 0.65
        dl_easy = (cp + 0.7424 * cu + 0.2576 * (ca + 0.6) + cf) / 0.7424
        dl_lap = (cp + 0.50 * cu + 0.50 * (ca + 0.6) + cf) / 0.50
        cost_rows.append({
            "alpha": a,
            "dl_star_fresh_m": round(dl_fresh, 3),
            "dl_star_easy_m": round(dl_easy, 3),
            "dl_star_laplace_m": round(dl_lap, 3),
        })

    half_lives = (15.0, 30.0, 60.0, 120.0, 240.0)
    ages = (0.0, 30.0, 60.0, 120.0, 300.0)
    hl_rows = []
    for hl in half_lives:
        pts = []
        for age in ages:
            q = 0.88 * (2.0 ** (-age / hl))
            p_eff = q * 0.755 + (1.0 - q) * 0.65
            dl = (0.8 + p_eff * 1.2 + (1.0 - p_eff) * (1.5 + 0.6) + 0.4) / p_eff
            pts.append({"age_s": age, "q_t": round(q, 4), "p_eff": round(p_eff, 4), "dl_star_m": round(dl, 3)})
        hl_rows.append({"half_life_s": hl, "curve": pts})

    return {
        "sigma_m": 0.05,
        "n_seeds": n_seeds,
        "n_draws_per_frame": n_draws,
        "default_cell_parity_diff": parity_diff,
        "tau_lat_m": list(tau_vals),
        "s_free_m": list(sfree_vals),
        "youden_j": grid_yj,
        "ft_shadow": grid_ft_shad,
        "tp_recall": grid_tp,
        "exec_reject_shadow": grid_exec_rej,
        "cost_multiplier": cost_rows,
        "half_life_sweep": hl_rows,
    }


def _restart_ablation(tmp_dir: Path, policy_path: str) -> dict[str, Any]:
    seeds = list(range(5))
    cold_t, warm_t, nomem_t = [], [], []
    cold_p, warm_p, nomem_p = [], [], []
    expiry_ok = True
    diff_map_ok = True
    epoch_ok = True
    for s in seeds:
        params = _sample_params("I3_BarricadeRevisit", 200 + s)
        xml_p = _build_scenario_xml("I3_BarricadeRevisit", params, tmp_dir, tag=f"_r{s}")
        db_f = tmp_dir / f"restart_v5_s{s}.db"
        cold = _run_barricade_leg("Ours", params, xml_p, policy_path, db_path=db_f, use_db=True, leg_idx=1)
        warm = _run_barricade_leg("Ours", params, xml_p, policy_path, db_path=db_f, use_db=True, leg_idx=2)
        nomem = _run_barricade_leg(ABL_NO_SQLITE, params, xml_p, policy_path, db_path=db_f, use_db=False, leg_idx=3)
        cold_t.append(round(cold["time_s"], 2))
        warm_t.append(round(warm["time_s"], 2))
        nomem_t.append(round(nomem["time_s"], 2))
        cold_p.append(1.0 if cold["probe_started"] else 0.0)
        warm_p.append(1.0 if warm["probe_started"] else 0.0)
        nomem_p.append(1.0 if nomem["probe_started"] else 0.0)

        store = TemporalStore(str(db_f))
        m_exp = OnlineSceneMemory()
        m_exp.use_history(_HistShim(store), "s_exp")
        m_exp.bind_context(("b2", "bench_map", 1))
        n_s = m_exp.interactions.get_node("barricade_1")
        if n_s is None or m_exp.interactions.effective_state(n_s, n_s.updated_ts + 200000.0) != "uncertain":
            expiry_ok = False
        if n_s is None or len(m_exp.metacognition.active_taboo_zones(now_ts=n_s.updated_ts + 86399.0)) != 1:
            expiry_ok = False
        if len(m_exp.metacognition.active_taboo_zones(now_ts=(n_s.updated_ts + 86401.0 if n_s else 86401.0))) != 0:
            expiry_ok = False
        m_map = OnlineSceneMemory()
        m_map.use_history(_HistShim(store), "s_map")
        m_map.bind_context(("b3", "other_map", 1))
        if m_map.interactions.get_node("barricade_1") is not None:
            diff_map_ok = False
        m_ep = OnlineSceneMemory()
        m_ep.use_history(_HistShim(store), "s_ep")
        m_ep.bind_context(("b4", "bench_map", 2))
        if m_ep.interactions.get_node("barricade_1") is not None:
            epoch_ok = False
        store.close()

    return {
        "n_seeds": len(seeds),
        "cold_times_s": cold_t,
        "warm_times_s": warm_t,
        "nomem_times_s": nomem_t,
        "cold_probes": cold_p,
        "warm_probes": warm_p,
        "nomem_probes": nomem_p,
        "cold_time_mean_s": round(float(np.mean(cold_t)), 2),
        "cold_time_std_s": round(float(np.std(cold_t, ddof=1)), 2),
        "warm_time_mean_s": round(float(np.mean(warm_t)), 2),
        "warm_time_std_s": round(float(np.std(warm_t, ddof=1)), 2),
        "nomem_time_mean_s": round(float(np.mean(nomem_t)), 2),
        "nomem_time_std_s": round(float(np.std(nomem_t, ddof=1)), 2),
        "cold_probe_rate": round(float(np.mean(cold_p)), 3),
        "warm_probe_rate": round(float(np.mean(warm_p)), 3),
        "nomem_probe_rate": round(float(np.mean(nomem_p)), 3),
        "probe_reduction": round(1.0 - (float(np.mean(warm_p)) / max(1e-6, float(np.mean(cold_p)))), 3),
        "taboo_cleared_after_expiry": bool(expiry_ok),
        "diff_map_isolated": bool(diff_map_ok),
        "epoch_isolated": bool(epoch_ok),
    }


def _profile_latency(tmp_dir: Path, policy_path: str) -> dict[str, Any]:
    params = _sample_params("I5_ChairHidden", 0)
    xml_p = _build_scenario_xml("I5_ChairHidden", params, tmp_dir, tag="_lat")
    eng, opt, k_mat = _boot(xml_p, (0.0, 0.0), 0.0, policy_path)
    ob_ren = mujoco.Renderer(eng._model, width=OB_W, height=OB_H)
    store = TemporalStore(str(tmp_dir / "lat.db"))
    try:
        for _ in range(10):
            eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        st = eng.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        _, depth, cam_t = _render_ob(ob_ren, eng._data, rx, ry, rz, yaw, opt, pitch_deg=-13.0, want_rgb=False)
        mem = OnlineSceneMemory()
        mem.interactions.upsert_node("door_1", "door", "channel", (2.2, 0.0), state="ajar", ts=0.0)
        row = mem.interactions.get_node("door_1").to_dict()
        ext = [(rx, ry), (0.95, 0.85), (2.25, 0.90), (3.0, 0.25)]
        dt = float(eng._control_dt)
        mppi = SvgMppiController(seed=0)
        vlm = VlmnavGeomAgent()

        def _stats(fn: Any, warmup: int = 20, reps: int = 250) -> dict[str, Any]:
            for _ in range(warmup):
                fn()
            samples = []
            for _ in range(reps):
                t0 = time.perf_counter_ns()
                fn()
                samples.append((time.perf_counter_ns() - t0) / 1e6)
            arr = np.asarray(samples, dtype=np.float64)
            return {
                "mean_ms": round(float(np.mean(arr)), 3),
                "std_ms": round(float(np.std(arr, ddof=1)), 3),
                "p50_ms": round(float(np.percentile(arr, 50)), 3),
                "p95_ms": round(float(np.percentile(arr, 95)), 3),
                "p99_ms": round(float(np.percentile(arr, 99)), 3),
                "samples_ms": [round(float(v), 4) for v in samples],
            }

        dwa_obs = depth_to_obs_xy(depth, k_mat, cam_t, stride=4, z_min=0.08, z_max=0.72, d_max=4.0, max_pts=400)
        dwa_buf = [dwa_obs.copy() for _ in range(8)] if dwa_obs.shape[0] > 0 else []
        timings = {
            "graph_select_action": _stats(lambda: mem.interactions.select_action((rx, ry), (3.5, 0.0), free_path_m=5.5, interact_path_m=3.5)),
            "sqlite_upsert": _stats(lambda: store.save_affordance_node("m", 1, row), warmup=10, reps=120),
            "portal_verify": _stats(lambda: mem.interactions.verify_portal_clear("door_1", depth, k_mat, cam_t, robot_z=rz, ts=1.0)),
            "dwa_step": _stats(lambda: _dwa_depth_cmd(depth, k_mat, cam_t, rx, ry, yaw, 0.2, 0.0, (3.2, 0.0), obs_buf=list(dwa_buf)), warmup=10, reps=120),
            "vlmnav_step": _stats(lambda: vlm.propose_target(rx, ry, yaw, (3.2, 0.0), depth, k_mat, cam_t), warmup=10, reps=100),
            "svg_mppi_step": _stats(lambda: mppi.plan(depth, k_mat, cam_t, rx, ry, yaw, (3.2, 0.0)), warmup=10, reps=100),
            "traj_rollout_all": _stats(lambda: extract_navigable_trajectories(depth, k_mat, cam_t, robot_xy=(rx, ry), robot_yaw=yaw, s_curves=((-0.55, 0.55), (0.55, -0.55)), external_paths=[ext]), warmup=10, reps=150),
            "mujoco_plus_rl_step": _stats(lambda: eng.step(VelocityCommand(linear_x=0.3, linear_y=0.0, angular_z=0.0)), warmup=20, reps=250),
        }
        timings["full_decision_bundle"] = _stats(
            lambda: (
                mem.interactions.select_action((rx, ry), (3.5, 0.0), free_path_m=5.5, interact_path_m=3.5),
                extract_navigable_trajectories(depth, k_mat, cam_t, robot_xy=(rx, ry), robot_yaw=yaw, s_curves=((-0.55, 0.55), (0.55, -0.55)), external_paths=[ext]),
                mem.interactions.verify_portal_clear("door_1", depth, k_mat, cam_t, robot_z=rz, ts=1.0),
                store.save_affordance_node("m", 1, row),
            ),
            warmup=10,
            reps=120,
        )
        pol = getattr(eng, "_policy", None)
        if pol is not None and hasattr(pol, "session") and hasattr(pol, "_frames") and pol._frames is not None:
            hist = np.zeros((1, 530), dtype=np.float32)
            s_obs = np.zeros((1, 53), dtype=np.float32)
            feeds = {"obs": hist} if getattr(pol, "_single_input_name", None) == "obs" else {"history": hist, "single_obs": s_obs}
            timings["onnx_inference"] = _stats(lambda: pol.session.run([pol.output_name], feeds), warmup=30, reps=300)

        return {
            "cpu_sku": _cpu_sku(),
            "cpu_count": os.cpu_count(),
            "onnxruntime_version": ort.__version__,
            "mujoco_version": mujoco.__version__,
            "control_dt_ms": round(dt * 1000.0, 2),
            "control_hz": round(1.0 / dt, 1),
            "timings_ms": timings,
        }
    finally:
        store.close()
        ob_ren.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Unified 10-seed, 12-method MuJoCo 4.1 interactive navigation eval")
    parser.add_argument("--out-json", type=str, required=True)
    parser.add_argument("--out-traces", type=str, default="")
    parser.add_argument("--seeds", type=int, default=10)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--noise-seeds", type=int, default=20)
    parser.add_argument("--skip-aux", action="store_true", help="Skip replay/sensitivity/restart/latency for fast smoke check")
    args = parser.parse_args()

    seeds = tuple(range(max(1, int(args.seeds))))
    workers = max(1, int(args.workers))
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])

    t0 = time.perf_counter()
    episodes: list[dict[str, Any]] = []
    warmup_disps: list[float] = []
    seed0_traces: dict[str, dict[str, list[dict[str, Any]]]] = {}

    with tempfile.TemporaryDirectory(prefix="eval_v5_") as td:
        tmp_dir = Path(td)
        calib = _verify_camera_calibration(policy_path, tmp_dir)

        jobs = [(s, policy_path, bool(args.out_traces and s == 0)) for s in seeds]
        results = []
        if workers == 1 or len(jobs) == 1:
            for job in jobs:
                st_s = time.perf_counter()
                res = _run_seed_worker(job)
                results.append(res)
                print(f"[seed {job[0]}] done in {time.perf_counter() - st_s:.1f}s (total {time.perf_counter() - t0:.1f}s)", flush=True)
        else:
            with concurrent.futures.ProcessPoolExecutor(max_workers=workers) as ex:
                for res in ex.map(_run_seed_worker, jobs):
                    results.append(res)
                    print(f"[seed {res[0]}] merged (total {time.perf_counter() - t0:.1f}s)", flush=True)

        results.sort(key=lambda item: item[0])
        for s_id, eps, wds, trs in results:
            episodes.extend(eps)
            warmup_disps.extend(wds)
            if s_id == 0 and trs:
                seed0_traces = trs

        summary = _summarize(episodes, seeds)
        detour = _detour_sweep(episodes)
        if args.skip_aux:
            noise, sens, restart, latency = {}, {}, {}, {}
        else:
            print("[aux] caching 20-seed replay frames...", flush=True)
            scenes = _cache_replay_scenes(tmp_dir, policy_path, n_seeds=int(args.noise_seeds))
            noise, cache_005 = _depth_noise_replay(scenes, n_seeds=int(args.noise_seeds), n_draws=10)
            ref_j = float(next(r["youden_j_4state"] for r in noise["rows"] if abs(r["sigma_m"] - 0.05) < 1e-9))
            print("[aux] running sensitivity sweep (reusing exact sigma=0.05 frames)...", flush=True)
            sens = _sensitivity_sweep(cache_005, ref_j, n_seeds=int(args.noise_seeds), n_draws=10)
            print("[aux] running 5-seed cross-restart ablation...", flush=True)
            restart = _restart_ablation(tmp_dir, policy_path)
            print("[aux] profiling sequential CPU latencies...", flush=True)
            latency = _profile_latency(tmp_dir, policy_path)
        total_s = time.perf_counter() - t0

    if args.out_traces and seed0_traces:
        tp = Path(args.out_traces)
        tp.parent.mkdir(parents=True, exist_ok=True)
        tp.write_text(json.dumps({
            "schema_version": 6,
            "seed": 0,
            "stride_ticks": 2,
            "dt_s": 0.02,
            "traces": seed0_traces,
        }, ensure_ascii=False), encoding="utf-8")
        print(f"[traces] saved seed-0 traces -> {tp}", flush=True)

    payload = {
        "schema_version": 6,
        "mujoco_version": mujoco.__version__,
        "controller_label": "armless_16dof_quadruped_rl",
        "seed0_params": {sc: _sample_params(sc, 0) for sc in SCENARIOS},
        "seed0_furniture": {sc: furn_footprints(sc, _sample_params(sc, 0)) for sc in SCENARIOS},
        "eval_scope": {
            "i1_i4_i6_i7_affordance_priors": "simulated_map_prior_poses",
            "i4_prior_history": "real_mujoco_warmup_push_persisted_sqlite_sim_disp_stop",
            "i4_warmup_disp_m": warmup_disps,
            "i1_i7_door_angle": "simulated_joint_angle_measurement",
            "i5_map_priors": "none_causal_onboard_depth_only",
            "i5_shared_tracker": "Ext_HybridA_Push,Ext_NAMOUnc,Ext_MultINav_share_L3_S_curves",
            "vlmnav_oracle": "deterministic_goal_bearing_heuristic_no_api_latency",
            "svg_mppi_adaptation": "visual_prior_movability_online_resistance_reclassify_cpu_mppi_no_mass_oracle",
            "symmetric_collisions": "i5_chair_and_hidden_block_separate_i7_stage_indexed_all_steps_polled",
            "cf_sr_definition": "success_and_not_obstacle_collision_and_not_wall_collision",
            "isr_definition": "door_contact_and_success_on_I1_I7_also_reports_door_opened",
            "i7_timing": "phys_steps_times_dt_zero_phantom_ticks_verify_time_separated",
            "depth_replay_paths": "4_methods_20_seeds_3_conds_3m_horizon_10draws_exact_sens_parity",
            "init_pose_randomization": "applied_via_init_orientation_wxyz_and_engine_reset_verified_per_episode",
            "ground_truth_usage": "scoring_sim_object_contact_ids_i4_warmup_stop_and_offline_replay_paths",
        },
        "camera_calibration": calib,
        "seeds": list(seeds),
        "n_seeds": len(seeds),
        "n_methods": len(METHODS),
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
    out_path = Path(args.out_json)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[done] saved {len(episodes)} episodes across {len(seeds)} seeds x {len(METHODS)} methods to {out_path} in {total_s:.1f}s", flush=True)


if __name__ == "__main__":
    main()
