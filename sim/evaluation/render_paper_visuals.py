#!/usr/bin/env python3
"""Capture closed-loop MuJoCo 4.1.0 action stills, IMU/height telemetry, and RGB-D 4-state data.

Loads the full 3,394-geom PBR/CC0 `office_floor_3000m2` overlays (with ceilings and brand plaque
hidden for cutaway anonymity) while keeping onboard depth queries on solid colliders only
(`opt.geomgroup[2]=0, [4]=1`) to match the benchmark sensor protocol verbatim.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import Any

os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0"

import cv2
import mujoco
import numpy as np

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
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from memory.storage.temporal_store import TemporalStore
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.evaluation.external_baselines import VLMNAV_R_MAX_M, VLMNAV_RAYS_DEG, vlmnav_ray_blocked
from sim.evaluation.office_interactive_world import (
    OfficeFloorPlanner,
    build_office_scenario_xml,
    office_scenario_meta,
    reset_office_seed,
)
from sim.evaluation.office_nav_full_eval import (
    FALL_Z_M,
    GOAL_R,
    OB_H,
    OB_W,
    WP_R,
    _boot_office,
    _cand_wps,
    _ContactTracker,
    _HistShim,
    _joint_deg,
    _k_from_fovy,
    _ProprioStall,
    _render_ob,
    _reset_robot_and_scene,
    _rpy_from_quat,
    _sample_params,
    _steer_toward,
    _wrap,
)
from sim.evaluation.render_office_studio import _cam_mat, _strip_ceil_for_cutaway, _vis_opt

QUAL_W, QUAL_H = 1280, 720
HERO_W, HERO_H = 1280, 720


def _render_cam(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    lookat: tuple[float, float, float],
    dist: float,
    az: float,
    el: float,
    out_png: Path,
    *,
    width: int = QUAL_W,
    height: int = QUAL_H,
    fovy_override: float = 48.0,
) -> dict[str, Any]:
    prev_fovy = float(model.vis.global_.fovy)
    model.vis.global_.fovy = float(fovy_override)
    ren = mujoco.Renderer(model, width=width, height=height)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = np.array(lookat, dtype=np.float64)
        cam.distance = float(dist)
        cam.azimuth = float(az)
        cam.elevation = float(el)
        ov = _vis_opt()
        ren.disable_depth_rendering()
        ren.update_scene(data, camera=cam, scene_option=ov)
        rgb = ren.render()
        cam_t = _cam_mat(ren, lookat, dist, az, el)
        k_ext = _k_from_fovy(float(model.vis.global_.fovy), width, height)
        out_png.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_png), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        return {
            "width": width,
            "height": height,
            "fovy_deg": round(float(model.vis.global_.fovy), 2),
            "K": [[round(float(v), 4) for v in row] for row in k_ext],
            "cam_to_world": [[round(float(v), 6) for v in row] for row in cam_t],
            "lookat": [round(float(x), 3) for x in lookat],
            "distance": round(float(dist), 2),
            "azimuth": round(float(az), 2),
            "elevation": round(float(el), 2),
        }
    finally:
        ren.close()
        model.vis.global_.fovy = prev_fovy


def _tick_rec(step: int, dt: float, st: Any, data: mujoco.MjData, stage: str, hit: bool) -> dict[str, Any]:
    rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
    roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
    vx_b = float(data.qvel[0]) * math.cos(yaw) + float(data.qvel[1]) * math.sin(yaw)
    return {
        "t": round(step * dt, 3),
        "x": round(rx, 4),
        "y": round(ry, 4),
        "z": round(rz, 4),
        "vx": round(vx_b, 4),
        "roll_deg": round(math.degrees(roll), 2),
        "pitch_deg": round(math.degrees(pitch), 2),
        "stage": stage,
        "contact": bool(hit),
    }


def _follow_hook(
    engine: Any,
    data: mujoco.MjData,
    ct: _ContactTracker,
    wps: list[tuple[float, float]],
    phys_steps: int,
    max_steps: int,
    dt: float,
    stage: str,
    *,
    max_vx: float = 0.52,
    on_tick: Any = None,
) -> tuple[bool, bool, tuple[float, float], int]:
    st0 = engine.get_robot_state()
    px, py = float(st0.position[0]), float(st0.position[1])
    wp_i = 0
    while wp_i < len(wps) and math.hypot(px - wps[wp_i][0], py - wps[wp_i][1]) <= WP_R and wp_i < len(wps) - 1:
        wp_i += 1
    while phys_steps < max_steps:
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        if rz < FALL_Z_M:
            if on_tick is not None:
                on_tick(phys_steps, st, stage, ct.poll(stage))
            return False, True, (rx, ry), phys_steps
        hit = ct.poll(stage)
        if on_tick is not None:
            on_tick(phys_steps, st, stage, hit)
        tx, ty = wps[wp_i]
        rad = GOAL_R if wp_i == len(wps) - 1 else WP_R
        if math.hypot(rx - tx, ry - ty) <= rad:
            wp_i += 1
            if wp_i >= len(wps):
                return True, False, (rx, ry), phys_steps
            tx, ty = wps[wp_i]
        phys_steps += 1
        engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=max_vx))
    st_f = engine.get_robot_state()
    return False, False, (float(st_f.position[0]), float(st_f.position[1])), phys_steps


def _proj_pose(pt_xyz: list[float], k_mat: np.ndarray, cam_t: np.ndarray) -> tuple[float, float] | None:
    pc = (np.asarray(pt_xyz, dtype=np.float64) - cam_t[:3, 3]) @ cam_t[:3, :3]
    if pc[2] <= 0.18:
        return None
    u = float(k_mat[0, 0] * pc[0] / pc[2] + k_mat[0, 2])
    v = float(k_mat[1, 1] * pc[1] / pc[2] + k_mat[1, 2])
    return (round(u, 2), round(v, 2))


def main() -> None:
    parser = argparse.ArgumentParser(description="Capture IEEE RA-L/T-RO closed-loop studio frames & telemetry")
    parser.add_argument("--out-dir", type=str, required=True)
    args = parser.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    planner = OfficeFloorPlanner()
    meta: dict[str, Any] = {"world": "office_floor_3000m2", "seed": 0, "captures": {}}

    with tempfile.TemporaryDirectory(prefix="paper_vis_") as td:
        tmp = Path(td)

        # 1. Clean Hero 3,000 m2 Cutaway + O8 4-Frame Closed-Loop Filmstrip (single XML load!).
        p8 = _sample_params("O8_GrandOfficeTour", 0)
        m8 = office_scenario_meta("O8_GrandOfficeTour", p8)
        x8 = _strip_ceil_for_cutaway(build_office_scenario_xml("O8_GrandOfficeTour", p8, tmp / "o8_vis.xml"))
        e8, _opt8, _ = _boot_office(x8, m8["init_xy"], m8["init_yaw"], policy_path)
        reset_office_seed("O8_GrandOfficeTour", p8, e8._model, e8._data)
        for _ in range(18):
            e8.step(VelocityCommand(0.0, 0.0, 0.0))
        hero_cam = _render_cam(
            e8._model, e8._data, (23.5, 25.5, 0.5), 42.0, -55.0, -42.0,
            out_dir / "hero_office_clean.png", width=HERO_W, height=HERO_H, fovy_override=45.0,
        )
        meta["captures"]["hero_office_clean"] = {"cam": hero_cam}
        print("[1/5] hero_office_clean.png done", flush=True)

        # Re-run exact O8 Ours closed-loop sequence to capture 4 milestone stills.
        dt8 = float(e8._control_dt)
        er = m8["extra_rects"]
        ct8 = _ContactTracker(e8._model, e8._data, "O8_GrandOfficeTour")
        captured_o8: dict[str, dict[str, Any]] = {}
        max_steps8 = int(m8["cap_s"] / dt8)
        phys = 0

        def _o8_tick(step: int, st: Any, stage: str, _hit: bool) -> None:
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            d1 = _joint_deg(e8._model, e8._data, "door_hinge")
            d2 = _joint_deg(e8._model, e8._data, "door_hinge_2")
            if "step1" not in captured_o8 and stage == "door1" and d1 >= 52.0:
                cam = _render_cam(e8._model, e8._data, (16.6, 8.6, 0.45), 5.4, -142.0, -34.0, out_dir / "o8_step1_door1.png", fovy_override=48.0)
                captured_o8["step1"] = {"t_s": round(step * dt8, 2), "xy": [round(rx, 2), round(ry, 2)], "door_deg": round(d1, 1), "cam": cam}
                print(f"  o8_step1_door1 t={step*dt8:.2f}s d1={d1:.1f}deg", flush=True)
            if "step2" not in captured_o8 and stage == "box" and ry >= 21.55:
                cam = _render_cam(e8._model, e8._data, (26.7, 21.9, 0.45), 5.4, -125.0, -30.0, out_dir / "o8_step2_box.png", fovy_override=48.0)
                captured_o8["step2"] = {"t_s": round(step * dt8, 2), "xy": [round(rx, 2), round(ry, 2)], "cam": cam}
                print(f"  o8_step2_box t={step*dt8:.2f}s xy=({rx:.2f},{ry:.2f})", flush=True)
            if "step4" not in captured_o8 and stage in ("door2", "ramp_goal") and ry >= 38.05 and d2 >= 50.0:
                cam = _render_cam(e8._model, e8._data, (26.0, 38.0, 0.50), 5.6, -128.0, -32.0, out_dir / "o8_step4_ramp.png", fovy_override=48.0)
                captured_o8["step4"] = {"t_s": round(step * dt8, 2), "xy": [round(rx, 2), round(ry, 2)], "z": round(rz, 2), "door_deg": round(d2, 1), "cam": cam}
                print(f"  o8_step4_ramp t={step*dt8:.2f}s d2={d2:.1f}deg z={rz:.2f}m", flush=True)

        ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, [(16.00, 8.42), (17.80, 8.60)], phys, max_steps8, dt8, "door1", max_vx=0.50, on_tick=_o8_tick)
        if ok and not fallen:
            w_s1 = planner.plan(prev_xy, m8["stage2_start"], extra_rects=er)
            ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, w_s1[0] if w_s1 else [m8["stage2_start"]], phys, max_steps8, dt8, "transit_s2", on_tick=_o8_tick)
        if ok and not fallen:
            w_pre = planner.plan(prev_xy, (26.15, 20.30), extra_rects=er)
            b_wps = (w_pre[0] if w_pre else [prev_xy, (26.15, 20.30)]) + [(26.50, 21.20), (27.65, 23.10), m8["stage3_start"]]
            ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, b_wps, phys, max_steps8, dt8, "box", on_tick=_o8_tick)
        if ok and not fallen:
            ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, [(26.50, 27.10)], phys, max_steps8, dt8, "crate_approach", max_vx=0.50, on_tick=_o8_tick)
        if ok and not fallen:
            mon = _ProprioStall()
            mon.reset(prev_xy)
            limit = min(max_steps8, phys + int(7.0 / dt8))
            while phys < limit:
                st = e8.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                ct8.poll("crate_probe")
                near_n = math.hypot(rx - m8["crate_xy"][0], ry - m8["crate_xy"][1]) < 1.30
                if mon.update(rx, ry, rz, math.degrees(roll), math.degrees(pitch), near_n):
                    cam = _render_cam(e8._model, e8._data, (26.5, 28.4, 0.45), 5.0, -135.0, -28.0, out_dir / "o8_step3_crate_abort.png", fovy_override=48.0)
                    captured_o8["step3"] = {"t_s": round(phys * dt8, 2), "xy": [round(rx, 2), round(ry, 2)], "reason": mon.reason, "cam": cam}
                    print(f"  o8_step3_crate_abort t={phys*dt8:.2f}s reason={mon.reason}", flush=True)
                    break
                phys += 1
                e8.step(_steer_toward(m8["crate_xy"][0], m8["crate_xy"][1], rx, ry, yaw, max_vx=0.28))
            for _ in range(int(0.8 / dt8)):
                phys += 1
                e8.step(VelocityCommand(-0.26, 0.0, 0.0))
            st_r = e8.get_robot_state()
            det = planner.plan((float(st_r.position[0]), float(st_r.position[1])), (26.0, 34.4), blocked_boxes=[m8["crate_portal"]], extra_rects=er)
            ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, det[0] if det else [(26.0, 34.4)], phys, max_steps8, dt8, "crate_detour", on_tick=_o8_tick)
        if ok and not fallen:
            ok, fallen, prev_xy, phys = _follow_hook(e8, e8._data, ct8, [(25.82, 36.50), (25.82, 38.00), (26.00, 39.60)], phys, max_steps8, dt8, "door2", max_vx=0.50, on_tick=_o8_tick)
        if ok and not fallen:
            _follow_hook(e8, e8._data, ct8, [m8["goal_xy"]], phys, max_steps8, dt8, "ramp_goal", max_vx=0.50, on_tick=_o8_tick)
        meta["captures"]["o8_filmstrip"] = captured_o8
        print("[2/5] o8_filmstrip done:", sorted(captured_o8.keys()), flush=True)

        # 2. Dilemma ①: O1 Mid-Push Door Action (door_1 >= 68 deg).
        p1 = _sample_params("O1_ServerRoomDoor", 0)
        m1 = office_scenario_meta("O1_ServerRoomDoor", p1)
        x1 = _strip_ceil_for_cutaway(build_office_scenario_xml("O1_ServerRoomDoor", p1, tmp / "o1_vis.xml"))
        e1, _opt1, _ = _boot_office(x1, m1["init_xy"], m1["init_yaw"], policy_path)
        reset_office_seed("O1_ServerRoomDoor", p1, e1._model, e1._data)
        for _ in range(16):
            e1.step(VelocityCommand(0.0, 0.0, 0.0))
        ct1 = _ContactTracker(e1._model, e1._data, "O1_ServerRoomDoor")
        dt1 = float(e1._control_dt)
        o1_done = False

        def _o1_tick(step: int, st: Any, _stage: str, _hit: bool) -> None:
            nonlocal o1_done
            if o1_done:
                return
            d1 = _joint_deg(e1._model, e1._data, "door_hinge")
            ry = float(st.position[1])
            if d1 >= 68.0 and ry >= 36.2:
                cam = _render_cam(e1._model, e1._data, (26.0, 37.2, 0.50), 5.2, -125.0, -32.0, out_dir / "action_o1_push.png", fovy_override=48.0)
                meta["captures"]["action_o1_push"] = {"t_s": round(step * dt1, 2), "door_deg": round(d1, 1), "cam": cam}
                o1_done = True

        _follow_hook(e1, e1._data, ct1, [(25.82, 36.50), (25.82, 38.00), (26.00, 39.60)], 0, int(18.0 / dt1), dt1, "door_push", max_vx=0.50, on_tick=_o1_tick)
        if not o1_done:
            d1 = _joint_deg(e1._model, e1._data, "door_hinge")
            cam = _render_cam(e1._model, e1._data, (26.0, 37.2, 0.50), 5.2, -125.0, -32.0, out_dir / "action_o1_push.png", fovy_override=48.0)
            meta["captures"]["action_o1_push"] = {"door_deg": round(d1, 1), "cam": cam}
        print("[3/5] action_o1_push.png done:", meta["captures"]["action_o1_push"].get("door_deg"), flush=True)

        # 3. Dilemma ②: O5 Boardroom Push vs. Detour cutaway (framing horizon_n + south bypass).
        p5 = _sample_params("O5_BoardroomMidDetour", 0)
        m5 = office_scenario_meta("O5_BoardroomMidDetour", p5)
        x5 = _strip_ceil_for_cutaway(build_office_scenario_xml("O5_BoardroomMidDetour", p5, tmp / "o5_vis.xml"))
        e5, _opt5, _ = _boot_office(x5, m5["init_xy"], m5["init_yaw"], policy_path)
        reset_office_seed("O5_BoardroomMidDetour", p5, e5._model, e5._data)
        for _ in range(16):
            e5.step(VelocityCommand(0.0, 0.0, 0.0))
        cam5 = _render_cam(e5._model, e5._data, (22.4, 12.1, 0.45), 14.2, -68.0, -48.0, out_dir / "action_o5_tradeoff.png", fovy_override=48.0)
        meta["captures"]["action_o5_tradeoff"] = {"cam": cam5, "box_xyz": [m5["box_xy"][0], m5["box_xy"][1], 0.25]}
        print("[3/5] action_o5_tradeoff.png done", flush=True)

        # 4. Dilemma ③: O3 NoStallAbort real tip-over fall + Ours full 50 Hz telemetry & Leg-2 bypass still.
        p3 = _sample_params("O3_LibraryBarricadeRevisit", 0)
        m3 = office_scenario_meta("O3_LibraryBarricadeRevisit", p3)
        x3 = _strip_ceil_for_cutaway(build_office_scenario_xml("O3_LibraryBarricadeRevisit", p3, tmp / "o3_vis.xml"))
        e3, _opt3, _ = _boot_office(x3, m3["init_xy"], m3["init_yaw"], policy_path)
        dt3 = float(e3._control_dt)

        # 4a. NoStallAbort L1 until real fall (z < 0.24 m).
        _reset_robot_and_scene(e3, "O3_LibraryBarricadeRevisit", p3, m3["init_xy"], m3["init_yaw"])
        ct3_f = _ContactTracker(e3._model, e3._data, "O3_LibraryBarricadeRevisit")
        fall_tel: list[dict[str, Any]] = []
        fall_cam = None
        for step in range(int(15.0 / dt3)):
            st = e3.get_robot_state()
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
            hit = ct3_f.poll("L1_probe")
            fall_tel.append(_tick_rec(step, dt3, st, e3._data, "L1_probe", hit))
            if rz < FALL_Z_M:
                fall_cam = _render_cam(e3._model, e3._data, (rx, ry, 0.30), 3.9, 42.0, -24.0, out_dir / "action_o3_fall.png", fovy_override=46.0)
                meta["captures"]["action_o3_fall"] = {"t_s": round(step * dt3, 2), "z_m": round(rz, 3), "xy": [round(rx, 2), round(ry, 2)], "cam": fall_cam}
                break
            e3.step(_steer_toward(m3["crate_xy"][0], m3["crate_xy"][1], rx, ry, yaw, max_vx=0.28))

        # 4b. Ours O3 L1 (probe + abort + rev + detour) + SQLite reload + L2 (0-probe bypass) @ 50 Hz.
        db_p = tmp / "o3_vis.db"
        if db_p.exists():
            db_p.unlink()
        ours_l1: list[dict[str, Any]] = []
        ours_l2: list[dict[str, Any]] = []
        o3_bypass_cam = None

        def _run_l(leg: int, buf: list[dict[str, Any]]) -> None:
            nonlocal o3_bypass_cam
            ixy, _ = _reset_robot_and_scene(e3, "O3_LibraryBarricadeRevisit", p3, m3["init_xy"], m3["init_yaw"])
            ct3 = _ContactTracker(e3._model, e3._data, "O3_LibraryBarricadeRevisit")
            store = TemporalStore(str(db_p))
            mem = OnlineSceneMemory()
            mem.use_history(_HistShim(store), f"o3_vis_l{leg}")
            mem.bind_context((f"boot_{leg}", "office_map", 1))
            try:
                if mem.interactions.get_node("barricade_1") is None:
                    mem.upsert_affordance("barricade_1", "box", "movable_clutter", m3["crate_xy"], state="uncertain", radius_m=0.65, ts=0.0)
                node = mem.interactions.get_node("barricade_1")
                need_p = node is None or mem.interactions.effective_state(node, 1.0) != "immovable"
                p_step = 0
                max_s = int(m3["cap_s"] / dt3)
                if need_p:
                    mon = _ProprioStall()
                    mon.reset(ixy)
                    while p_step < min(max_s, int(7.0 / dt3)):
                        st = e3.get_robot_state()
                        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                        roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                        hit = ct3.poll(f"L{leg}_probe")
                        buf.append(_tick_rec(p_step, dt3, st, e3._data, f"L{leg}_probe", hit))
                        if mon.update(rx, ry, rz, math.degrees(roll), math.degrees(pitch), math.hypot(rx - m3["crate_xy"][0], ry - m3["crate_xy"][1]) < 1.30):
                            mem.record_interaction_outcome("barricade_1", displaced_m=0.0, stalled=True, contact_confirmed=True, body_disp_m=0.0, ts=p_step * dt3)
                            break
                        p_step += 1
                        e3.step(_steer_toward(m3["crate_xy"][0], m3["crate_xy"][1], rx, ry, yaw, max_vx=0.28))
                    for _ in range(int(0.8 / dt3)):
                        st_r = e3.get_robot_state()
                        buf.append(_tick_rec(p_step, dt3, st_r, e3._data, f"L{leg}_reverse", ct3.poll(f"L{leg}_reverse")))
                        p_step += 1
                        e3.step(VelocityCommand(-0.26, 0.0, 0.0))
                st_c = e3.get_robot_state()
                det = planner.plan((float(st_c.position[0]), float(st_c.position[1])), m3["goal_xy"], blocked_boxes=[m3["portal"]])

                def _l_tick(step: int, st: Any, stage: str, hit: bool) -> None:
                    nonlocal o3_bypass_cam
                    buf.append(_tick_rec(step, dt3, st, e3._data, stage, hit))
                    if leg == 2 and o3_bypass_cam is None and float(st.position[0]) >= 16.5 and float(st.position[1]) >= 36.2:
                        o3_bypass_cam = _render_cam(e3._model, e3._data, (14.4, 37.8, 0.50), 8.2, 48.0, -34.0, out_dir / "action_o3_abort.png", fovy_override=48.0)
                        meta["captures"]["action_o3_abort"] = {"t_s": round(step * dt3, 2), "xy": [round(float(st.position[0]), 2), round(float(st.position[1]), 2)], "cam": o3_bypass_cam}

                _follow_hook(e3, e3._data, ct3, det[0] if det else [m3["goal_xy"]], p_step, max_s, dt3, f"L{leg}_detour", on_tick=_l_tick)
            finally:
                store.close()

        _run_l(1, ours_l1)
        _run_l(2, ours_l2)
        (out_dir / "o3_telemetry.json").write_text(json.dumps({
            "dt_s": dt3,
            "crate_mass_kg": p3["crate_mass"],
            "fall_leg": fall_tel,
            "ours_l1": ours_l1,
            "ours_l2": ours_l2,
        }), encoding="utf-8")
        print(f"[4/5] o3_telemetry.json done (fall={len(fall_tel)}, l1={len(ours_l1)}, l2={len(ours_l2)}, fall_cam={fall_cam is not None})", flush=True)

        # 5. Dilemma ④: O6 Bullpen RGB + stripped depth + exact 4-state vs VLMnav-bin + S-curve action shot.
        p6 = _sample_params("O6_BullpenZeroPrior", 0)
        m6 = office_scenario_meta("O6_BullpenZeroPrior", p6)
        x6 = _strip_ceil_for_cutaway(build_office_scenario_xml("O6_BullpenZeroPrior", p6, tmp / "o6_vis.xml"))
        e6, opt6, k6 = _boot_office(x6, m6["init_xy"], m6["init_yaw"], policy_path)
        reset_office_seed("O6_BullpenZeroPrior", p6, e6._model, e6._data)
        for _ in range(18):
            e6.step(VelocityCommand(0.0, 0.0, 0.0))
        st6 = e6.get_robot_state()
        rx6, ry6, rz6 = float(st6.position[0]), float(st6.position[1]), float(st6.position[2])
        _, _, y6 = _rpy_from_quat(*[float(v) for v in st6.orientation])
        ob_ren = mujoco.Renderer(e6._model, width=OB_W, height=OB_H)
        try:
            _, d6, ct6 = _render_ob(ob_ren, e6._data, rx6, ry6, rz6, y6, opt6, pitch_deg=-8.0, want_rgb=False)
            rgb6, _, _ = _render_ob(ob_ren, e6._data, rx6, ry6, rz6, y6, _vis_opt(), pitch_deg=-8.0, want_rgb=True)
        finally:
            ob_ren.close()
        if rgb6 is not None:
            cv2.imwrite(str(out_dir / "onboard_o6_rgb.png"), rgb6)
        np.save(out_dir / "onboard_o6_depth.npy", d6.astype(np.float32))

        cands6 = extract_navigable_trajectories(
            d6, k6, ct6, robot_xy=(rx6, ry6), robot_yaw=y6, robot_z=rz6,
            curvatures=(-0.48, -0.22, 0.0, 0.22, 0.48), s_curves=((-0.55, 0.55), (0.55, -0.55)),
            goal_xy=m6["goal_xy"], max_range_m=3.0, include_blocked=True,
        )
        # Export exact per-sample 4-state labels on the straight chair-blocked ray and winning S-curve.
        def _sample_4s_pts(path_xy: list[tuple[float, float]]) -> list[dict[str, Any]]:
            poses, _ = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
            pzs = [rz6] * len(poses)
            chk = [i for i, p in enumerate(poses) if p[3] >= 0.45]
            evs = _probe_rollout_evidence(poses, pzs, chk, d6, k6, None, ct6, 0.26, None, (0.0, 0.0), 0.20)
            out_pts = []
            for idx, (state, _hxy, _clr) in zip(chk, evs):
                px, py, _th, sv = poses[idx]
                uv = _proj_pose([px, py, rz6 + 0.12], k6, ct6)
                out_pts.append({"x": round(px, 3), "y": round(py, 3), "s": round(sv, 2), "state": state, "uv": list(uv) if uv else None})
            return out_pts

        straight_xy = [(rx6, ry6), (rx6 + 3.0 * math.cos(y6), ry6 + 3.0 * math.sin(y6))]
        win_c = next((c for c in cands6 if c.get("executable") and c.get("shape") == "s_curve"), cands6[0])
        win_xy = [(float(p[0]), float(p[1])) for p in win_c["polyline_xyz"]]
        # Also evaluate VLMnav-bin polar rays on this exact frame!
        vlm_rays = []
        for deg in VLMNAV_RAYS_DEG:
            ang = _wrap(y6 + math.radians(float(deg)))
            r_xy = [(rx6, ry6), (rx6 + VLMNAV_R_MAX_M * math.cos(ang), ry6 + VLMNAV_R_MAX_M * math.sin(ang))]
            blk = bool(vlmnav_ray_blocked(r_xy, d6, k6, ct6))
            end_uv = _proj_pose([r_xy[-1][0], r_xy[-1][1], rz6 + 0.10], k6, ct6)
            vlm_rays.append({"deg": deg, "blocked": blk, "end_xy": [round(r_xy[-1][0], 3), round(r_xy[-1][1], 3)], "end_uv": list(end_uv) if end_uv else None})

        # Also project shadow-occluded curve (behind chair toward rear chest) for VLMnav-bin contrast!
        off = float(m6["chair_xy"][1]) - 25.0
        sh_xy = [(rx6, ry6), (rx6 + 0.90, 25.0 + off + 0.65), (rx6 + 1.65, 25.0 + off + 0.68), (28.25, float(m6["chair_xy"][1])), (28.95, float(m6["chair_xy"][1]) - 0.08)]
        sh_pts = _sample_4s_pts(sh_xy)
        sh_vlm_blk = bool(vlmnav_ray_blocked(sh_xy, d6, k6, ct6))
        # Quick height map debug for optional depth unproj
        _ = _unproject_pixels
        (out_dir / "o6_4state_vis.json").write_text(json.dumps({
            "K": k6.tolist(),
            "cam_to_world": ct6.tolist(),
            "width": OB_W,
            "height": OB_H,
            "robot_xy": [round(rx6, 3), round(ry6, 3)],
            "robot_z": round(rz6, 3),
            "chair_xy": list(m6["chair_xy"]),
            "hid_xy": list(m6["hid_xy"]),
            "goal_xy": list(m6["goal_xy"]),
            "winning_scurve": win_c,
            "winning_samples": _sample_4s_pts(win_xy),
            "straight_samples": _sample_4s_pts(straight_xy),
            "shadow_samples": sh_pts,
            "shadow_vlmnav_blocked": sh_vlm_blk,
            "vlmnav_rays": vlm_rays,
            "all_candidates": cands6,
        }, indent=2), encoding="utf-8")

        # Advance robot along winning S-curve past the chair for dramatic action shot!
        ct6 = _ContactTracker(e6._model, e6._data, "O6_BullpenZeroPrior")
        wps6 = _cand_wps(win_c, m6["goal_xy"])
        o6_shot = False

        def _o6_tick(step: int, st: Any, _stage: str, _hit: bool) -> None:
            nonlocal o6_shot
            if not o6_shot and float(st.position[0]) >= 26.85:
                cam6 = _render_cam(e6._model, e6._data, (27.5, 24.9, 0.48), 5.9, 125.0, -30.0, out_dir / "action_o6_scurve.png", fovy_override=48.0)
                meta["captures"]["action_o6_scurve"] = {"t_s": round(step * float(e6._control_dt), 2), "xy": [round(float(st.position[0]), 2), round(float(st.position[1]), 2)], "cam": cam6}
                o6_shot = True

        _follow_hook(e6, e6._data, ct6, wps6, 0, int(12.0 / float(e6._control_dt)), float(e6._control_dt), "scurve_nav", max_vx=0.46, on_tick=_o6_tick)
        if not o6_shot:
            cam6 = _render_cam(e6._model, e6._data, (27.5, 24.9, 0.48), 5.9, 125.0, -30.0, out_dir / "action_o6_scurve.png", fovy_override=48.0)
            meta["captures"]["action_o6_scurve"] = {"cam": cam6}
        print(f"[5/5] action_o6_scurve + o6_4state_vis.json done (sh_vlm_blk={sh_vlm_blk})", flush=True)

    (out_dir / "paper_visuals_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"[done] all captures saved -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
