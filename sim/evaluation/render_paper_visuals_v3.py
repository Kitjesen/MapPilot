#!/usr/bin/env python3
"""Capture clean v3 studio visuals, R3 Active-NBV RGB-D pair, and 50 Hz impedance telemetry.

All renders use the read-only 3,000 m2 MuJoCo 4.1.0 office with ceilings and brand plaques
stripped for cutaway clarity, solid-collider-only depth (`opt.geomgroup[2]=0, [4]=1`), and zero
baked text overlays. Saved JSON metadata contains relative names only (double-anonymous).
"""

from __future__ import annotations

import argparse
import contextlib
import io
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

from decision.semantic_navigation.active_viewpoints import MemorySiteHint, propose_inspection_views
from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
    detect_corridor_blockers,
)
from decision.semantic_navigation.proprio_impedance import ProprioImpedanceEstimator
from decision.semantic_navigation.unified_controller import UnifiedConfig, UnifiedInteractiveController
from kernels.perception.vision_core.loader import load_vision_fn
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.evaluation.office_nav_full_eval import (
    OB_H,
    OB_W,
    _boot_office,
    _joint_deg,
    _render_ob,
    _rpy_from_quat,
)
from sim.evaluation.office_world_v3 import (
    SHELL_ORIGIN,
    SHELL_RES,
    active_portal_keys,
    build_empty_shell_grid,
    build_regime_xml,
    regime_meta,
    sample_regime_params,
)
from sim.evaluation.render_office_studio import _strip_ceil_for_cutaway, _vis_opt
from sim.evaluation.render_paper_visuals import _proj_pose, _render_cam
from sim.evaluation.unified_interactive_eval import _apply_door_ajar, _contact_any, _robot_geoms

_rust_sweep = load_vision_fn("sweep_rollouts_4state", None)


def _boot_cutaway(
    xml_path: Path, init_xy: tuple[float, float], init_yaw: float, params: dict[str, Any], pol: str
) -> tuple[Any, mujoco.MjvOption, np.ndarray]:
    with contextlib.redirect_stdout(io.StringIO()):
        eng, opt_d, k_mat = _boot_office(xml_path, init_xy, init_yaw, pol)
    _apply_door_ajar(eng._model, eng._data, params)
    return eng, opt_d, k_mat


def _record_impedance_run(
    reg: str,
    seed: int,
    override: dict[str, Any] | None,
    use_imp: bool,
    pol: str,
    tmp: Path,
    max_s: float = 11.0,
    shot_path: Path | None = None,
    shot_mode: str = "",
) -> dict[str, Any]:
    params = sample_regime_params(reg, seed)
    if override:
        params.update(override)
    meta = regime_meta(params)
    shell = build_empty_shell_grid(portal_keys=active_portal_keys(params))
    xml = _strip_ceil_for_cutaway(build_regime_xml(params, tmp / f"imp_{reg}_{seed}_{shot_mode or 'r'}.xml"))
    eng, opt_d, k_mat = _boot_cutaway(xml, meta["init_xy"], meta["init_yaw"], params, pol)
    model, data = eng._model, eng._data
    ob_ren = mujoco.Renderer(model, height=OB_H, width=OB_W)
    try:
        dt = float(eng._control_dt)
        st = eng.get_robot_state()
        omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES)
        aff = SpatialAffordanceIndex()
        ctrl = UnifiedInteractiveController(omap, aff, UnifiedConfig(use_impedance=use_imp))
        ctrl.reset_episode(clear_persistent=True)

        rows: list[dict[str, Any]] = []
        depth = None
        cam_t = None
        shot_taken = False
        r_geoms = _robot_geoms(model)
        door_ids = {i for i in range(model.ngeom) if "door_" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[i])) or "")}
        box_ids = {i for i in range(model.ngeom) if "box" in (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[i])) or "")}
        t_steps = int(max_s / dt)
        aborted_at: float | None = None
        for t in range(t_steps):
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
            tilt = max(abs(math.degrees(roll)), abs(math.degrees(pitch)))
            vf = float(st.linear_velocity[0]) * math.cos(yaw) + float(st.linear_velocity[1]) * math.sin(yaw)
            if t % 8 == 0 or depth is None:
                _, depth, cam_t = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt_d, pitch_deg=-3.0, want_rgb=False)
            tl = data.actuator_force[0:12]
            tw = data.actuator_force[12:16]
            prev_state = ctrl.state
            vx, wz = ctrl.step(
                rx=rx, ry=ry, rz=rz, yaw=yaw, v_fwd=vf, tilt_deg=tilt,
                wheel_vel=st.joint_velocities[12:16], tau_wheel=tw, tau_leg=tl,
                goal_xy=meta["goal_xy"], depth=depth, rgb=None, k_mat=k_mat, cam_t=cam_t,
                now_ts=t * dt, dt_s=dt,
            )
            # Instantaneous estimator metrics (observable only).
            tw_m = float(np.mean(np.abs(tw)))
            tl_n = float(np.linalg.norm(tl))
            was_pushing = prev_state == "PUSHING"
            r_hat = float(ctrl.imp.peak_resistance if was_pushing else 0.0)
            dt_eff = max(0.0, tw_m - ctrl.imp.tau_w0) + ctrl.imp.leg_weight * max(0.0, tl_n - ctrl.imp.tau_l0)
            denom = max(float(ctrl._last_cmd[0]), ctrl.imp.wheel_radius_est * float(np.mean(np.abs(st.joint_velocities[12:16]))), 0.14)
            slip = max(0.0, min(1.0, 1.0 - max(0.0, vf) / denom))
            rows.append({
                "t": round(t * dt, 3),
                "x": round(rx, 3),
                "y": round(ry, 3),
                "z": round(rz, 3),
                "v_fwd": round(vf, 3),
                "tau_wheel": round(tw_m, 2),
                "tau_leg": round(tl_n, 2),
                "delta_tau_eff": round(dt_eff, 2),
                "slip": round(slip, 3),
                "r_hat": round(ctrl.imp._num / max(0.05, ctrl.imp._den), 2) if was_pushing else 0.0,
                "r_peak": round(r_hat, 2),
                "tilt_deg": round(tilt, 2),
                "state": ctrl.state,
                "contact_door": bool(_contact_any(data, r_geoms, door_ids)),
                "contact_box": bool(_contact_any(data, r_geoms, box_ids)),
            })
            if shot_path is not None and not shot_taken:
                if shot_mode == "door_push" and _joint_deg(model, data, "door_hinge") >= 52.0:
                    _render_cam(model, data, (meta["door_xy"][0], meta["door_xy"][1] + 0.5, 0.50), 5.2, -128.0, -30.0, shot_path, fovy_override=46.0)
                    shot_taken = True
                elif shot_mode == "locked_abort" and prev_state == "PUSHING" and ctrl.state == "RECOVERING":
                    _render_cam(model, data, (meta["door_xy"][0] - 0.25, meta["door_xy"][1], 0.45), 4.5, -158.0, -24.0, shot_path, fovy_override=46.0)
                    shot_taken = True
                elif shot_mode == "deceptive_box" and t >= 40:
                    _render_cam(model, data, (meta["box_xy"][0], meta["box_xy"][1] - 0.3, 0.42), 4.8, -135.0, -26.0, shot_path, fovy_override=46.0)
                    shot_taken = True
            if prev_state == "PUSHING" and ctrl.state == "RECOVERING" and aborted_at is None:
                aborted_at = round(t * dt, 3)
            st = eng.step(VelocityCommand(float(vx), 0.0, float(wz)))
            if st.position[2] < 0.24:
                break
        if shot_path is not None and not shot_taken:
            look = meta.get("door_xy") or meta.get("box_xy") or (float(st.position[0]), float(st.position[1]))
            _render_cam(model, data, (look[0], look[1], 0.48), 4.8, -128.0, -26.0, shot_path, fovy_override=46.0)
        return {
            "regime": reg,
            "seed": seed,
            "aborted_at_s": aborted_at,
            "abort_latency_s": ctrl.tel.first_abort_latency_s,
            "peak_leg_torque": round(ctrl.tel.peak_leg_torque, 2),
            "peak_wheel_torque": round(ctrl.tel.peak_wheel_torque, 2),
            "samples": rows,
        }
    finally:
        ob_ren.close()
        with contextlib.redirect_stdout(io.StringIO()):
            eng.close()


def _capture_locked_fall(pol: str, tmp: Path, out_png: Path) -> dict[str, Any]:
    params = sample_regime_params("R1_DoorLockMix", 1)
    meta = regime_meta(params)
    xml = _strip_ceil_for_cutaway(build_regime_xml(params, tmp / "r1_fall.xml"))
    eng, _opt_d, _k = _boot_cutaway(xml, meta["init_xy"], meta["init_yaw"], params, pol)
    model, data = eng._model, eng._data
    try:
        dt = float(eng._control_dt)
        for _ in range(15):
            eng.step(VelocityCommand(0.0, 0.0, 0.0))
        rows = []
        fell = False
        for t in range(int(14.0 / dt)):
            st = eng.get_robot_state()
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
            tilt = max(abs(math.degrees(roll)), abs(math.degrees(pitch)))
            tl = float(np.linalg.norm(data.actuator_force[0:12]))
            tw = float(np.mean(np.abs(data.actuator_force[12:16])))
            vf = float(st.linear_velocity[0]) * math.cos(yaw) + float(st.linear_velocity[1]) * math.sin(yaw)
            rows.append({"t": round(t * dt, 3), "z": round(rz, 3), "tilt_deg": round(tilt, 2), "tau_leg": round(tl, 2), "tau_wheel": round(tw, 2), "v_fwd": round(vf, 3)})
            if rz < 0.24 or (t > 200 and tilt > 26.0):
                _render_cam(model, data, (rx + 0.10, ry, 0.34), 4.2, -158.0, -22.0, out_png, fovy_override=46.0)
                fell = True
                break
            dx, dy = meta["door_xy"][0] - rx, meta["door_xy"][1] - ry
            err = math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw))
            eng.step(VelocityCommand(0.45, 0.0, max(-0.6, min(0.6, 1.2 * err))))
        if not fell:
            st = eng.get_robot_state()
            _render_cam(model, data, (float(st.position[0]) + 0.15, float(st.position[1]), 0.36), 4.0, -112.0, -22.0, out_png, fovy_override=46.0)
        return {"fell": fell, "peak_leg_torque": round(max(r["tau_leg"] for r in rows), 2), "samples": rows}
    finally:
        with contextlib.redirect_stdout(io.StringIO()):
            eng.close()


def _capture_r3_nbv_pair(pol: str, tmp: Path, out_dir: Path) -> None:
    params = sample_regime_params("R3_OccludedClutter", 0)
    params["has_hidden"] = True
    params["aisle_idx"] = 0  # EW Bullpen aisle: clean side-view occlusion geometry!
    meta = regime_meta(params)
    shell = build_empty_shell_grid(portal_keys=active_portal_keys(params))
    xml = _strip_ceil_for_cutaway(build_regime_xml(params, tmp / "r3_nbv.xml"))
    init_xy = (meta["chair_xy"][0] - 2.10, meta["chair_xy"][1])
    eng, opt_d, k_mat = _boot_cutaway(xml, init_xy, 0.0, params, pol)
    model, data = eng._model, eng._data
    ob_ren = mujoco.Renderer(model, height=OB_H, width=OB_W)
    try:
        for _ in range(18):
            eng.step(VelocityCommand(0.0, 0.0, 0.0))
        st1 = eng.get_robot_state()
        rx1, ry1, rz1 = float(st1.position[0]), float(st1.position[1]), float(st1.position[2])
        _, _, yaw1 = _rpy_from_quat(*[float(v) for v in st1.orientation])
        _, d1, ct1 = _render_ob(ob_ren, data, rx1, ry1, rz1, yaw1, opt_d, pitch_deg=-3.0, want_rgb=False)
        rgb1, _, _ = _render_ob(ob_ren, data, rx1, ry1, rz1, yaw1, _vis_opt(), pitch_deg=-3.0, want_rgb=True)
        cv2.imwrite(str(out_dir / "r3_before_peek_rgb.png"), rgb1)
        np.save(out_dir / "r3_before_peek_depth.npy", d1.astype(np.float32))
        _render_cam(model, data, (meta["chair_xy"][0] + 0.5, meta["chair_xy"][1], 0.45), 6.2, -138.0, -34.0, out_dir / "r3_overview_cutaway.png", fovy_override=46.0)

        omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES)
        omap.integrate_depth(d1, k_mat, ct1, rx1, ry1)
        bl1 = detect_corridor_blockers(d1, k_mat, ct1, omap)
        cands1 = _rust_sweep(
            np.ascontiguousarray(d1, dtype=np.float32),
            np.ascontiguousarray(k_mat, dtype=np.float64),
            np.ascontiguousarray(ct1, dtype=np.float64),
            (rx1, ry1), yaw1, 0.02, [-0.50, -0.24, 0.0, 0.24, 0.50], [(-0.55, 0.55), (0.55, -0.55)],
            None, 3.0, 0.20, 0.26, 0.08, np.where(omap.grid == 2, 100, 0).astype(np.uint8),
            (omap.origin, omap.origin), omap.res,
        )
        sh_xy = (meta["hidden_xy"][0] - 0.3, meta["hidden_xy"][1])
        for rc in cands1:
            if abs(float(rc["k1"])) < 0.05 and rc["shadow_xy"] is not None:
                sh_xy = (float(rc["shadow_xy"][0]), float(rc["shadow_xy"][1]))
                break
        hint = MemorySiteHint(
            site="shadow", label="chair_shadow", position=(sh_xy[0], sh_xy[1], rz1),
            state="partial", age_s=0.0, blocked_observer_poses=((rx1, ry1),),
        )
        views = propose_inspection_views(
            omap.grid, omap.origin, omap.res, hint, (rx1, ry1), robot_z=rz1,
            radii=(1.0, 1.45, 1.9), n_angles=16, dist_weight=0.30, max_views=4,
        )
        lat_views = [v for v in views if 0.6 <= v.travel_m <= 2.6 and 0.25 <= v.occlusion_escape <= 0.85]
        peek_xy = (meta["chair_xy"][0] - 0.35, meta["chair_xy"][1] + 1.35)
        peek_yaw = math.atan2(meta["hidden_xy"][1] - peek_xy[1], meta["hidden_xy"][0] - peek_xy[0])
        if lat_views:
            best = lat_views[0]
            peek_xy, peek_yaw = (best.x, best.y), best.yaw

        # Render View 2 from the Active-NBV lateral peek pose.
        _, d2, ct2 = _render_ob(ob_ren, data, peek_xy[0], peek_xy[1], rz1, peek_yaw, opt_d, pitch_deg=-3.0, want_rgb=False)
        rgb2, _, _ = _render_ob(ob_ren, data, peek_xy[0], peek_xy[1], rz1, peek_yaw, _vis_opt(), pitch_deg=-3.0, want_rgb=True)
        cv2.imwrite(str(out_dir / "r3_after_peek_rgb.png"), rgb2)
        np.save(out_dir / "r3_after_peek_depth.npy", d2.astype(np.float32))
        omap.integrate_depth(d2, k_mat, ct2, peek_xy[0], peek_xy[1])
        bl2 = detect_corridor_blockers(d2, k_mat, ct2, omap)
        crate_uv1 = _proj_pose([meta["hidden_xy"][0], meta["hidden_xy"][1], 0.36], k_mat, ct1)
        crate_uv2 = _proj_pose([meta["hidden_xy"][0], meta["hidden_xy"][1], 0.36], k_mat, ct2)
        chair_uv1 = _proj_pose([meta["chair_xy"][0], meta["chair_xy"][1], 0.42], k_mat, ct1)

        (out_dir / "r3_nbv_vis.json").write_text(json.dumps({
            "width": OB_W, "height": OB_H,
            "K": k_mat.tolist(),
            "view1_xy": [round(rx1, 3), round(ry1, 3)],
            "view1_yaw": round(yaw1, 4),
            "view2_xy": [round(peek_xy[0], 3), round(peek_xy[1], 3)],
            "view2_yaw": round(peek_yaw, 4),
            "cam_t1": ct1.tolist(),
            "cam_t2": ct2.tolist(),
            "chair_xy": [round(meta["chair_xy"][0], 3), round(meta["chair_xy"][1], 3)],
            "hidden_xy": [round(meta["hidden_xy"][0], 3), round(meta["hidden_xy"][1], 3)],
            "shadow_xy": [round(sh_xy[0], 3), round(sh_xy[1], 3)],
            "crate_uv1": list(crate_uv1) if crate_uv1 else None,
            "crate_uv2": list(crate_uv2) if crate_uv2 else None,
            "chair_uv1": list(chair_uv1) if chair_uv1 else None,
            "view1_blockers": [[round(b.centroid_xy[0], 3), round(b.centroid_xy[1], 3)] for b in bl1],
            "view2_blockers": [[round(b.centroid_xy[0], 3), round(b.centroid_xy[1], 3)] for b in bl2],
            "nbv_candidates": [{"x": v.x, "y": v.y, "yaw": v.yaw, "occ_escape": v.occlusion_escape} for v in views],
            "rollouts_v1": cands1,
        }, indent=2), encoding="utf-8")
    finally:
        ob_ren.close()
        with contextlib.redirect_stdout(io.StringIO()):
            eng.close()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", type=str, required=True)
    args = ap.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pol = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])

    with tempfile.TemporaryDirectory(prefix="paper_v3_vis_") as td:
        tmp = Path(td)

        # 1. Clean 3,000 m2 Hero cutaway (R5 Long-Horizon Office).
        p5 = sample_regime_params("R5_LongHorizonOffice", 0)
        m5 = regime_meta(p5)
        x5 = _strip_ceil_for_cutaway(build_regime_xml(p5, tmp / "hero_v3.xml"))
        e5, _, _ = _boot_cutaway(x5, m5["init_xy"], m5["init_yaw"], p5, pol)
        for _ in range(16):
            e5.step(VelocityCommand(0.0, 0.0, 0.0))
        _render_cam(e5._model, e5._data, (24.5, 25.5, 0.5), 40.0, -56.0, -44.0, out_dir / "hero_office_v3.png", fovy_override=45.0)
        with contextlib.redirect_stdout(io.StringIO()):
            e5.close()
        print("[1/5] hero_office_v3.png done", flush=True)

        # 2. R1 unlocked push + R1 locked early abort + R1 locked relentless fall.
        r1_open = _record_impedance_run("R1_DoorLockMix", 0, None, True, pol, tmp, max_s=10.0, shot_path=out_dir / "r1_door_push.png", shot_mode="door_push")
        r1_lock_imp = _record_impedance_run("R1_DoorLockMix", 1, None, True, pol, tmp, max_s=10.5, shot_path=out_dir / "r1_locked_abort.png", shot_mode="locked_abort")
        r1_lock_noimp = _record_impedance_run("R1_DoorLockMix", 1, None, False, pol, tmp, max_s=10.5)
        r1_fall = _capture_locked_fall(pol, tmp, out_dir / "r1_locked_fall.png")
        print("[2/5] R1 unlocked/abort/fall shots done", flush=True)

        # 3. R2 deceptive cardboard box (seed=0 exec_s_e: 0.5 kg slides vs 24.0 kg aborts!).
        r2_light = _record_impedance_run("R2_MassDetourSpectrum", 0, {"box_mass": 0.5, "box_fric": 0.35}, True, pol, tmp, max_s=10.5)
        r2_heavy_imp = _record_impedance_run("R2_MassDetourSpectrum", 0, {"box_mass": 24.0, "box_fric": 0.95}, True, pol, tmp, max_s=10.5, shot_path=out_dir / "r2_deceptive_box.png", shot_mode="deceptive_box")
        r2_heavy_noimp = _record_impedance_run("R2_MassDetourSpectrum", 0, {"box_mass": 24.0, "box_fric": 0.95}, False, pol, tmp, max_s=10.5)
        free_walk = _record_impedance_run("R6_NegControl", 0, None, True, pol, tmp, max_s=9.0)
        print("[3/5] R2 deceptive box + impedance traces done", flush=True)

        # 4. Save 50 Hz proprioceptive impedance telemetry JSON.
        (out_dir / "imp_telemetry_v3.json").write_text(json.dumps({
            "dt_s": 0.02,
            "free_walk": free_walk,
            "light_box": r2_light,
            "heavy_box_ours": r2_heavy_imp,
            "heavy_box_noimp": r2_heavy_noimp,
            "locked_door_ours": r1_lock_imp,
            "locked_door_noimp": r1_lock_noimp,
            "locked_door_fall": r1_fall,
            "unlocked_door_ours": r1_open,
        }), encoding="utf-8")
        print("[4/5] imp_telemetry_v3.json saved", flush=True)

        # 5. R3 Active-NBV before/after peek RGB-D pair + 4-state rollout JSON.
        _capture_r3_nbv_pair(pol, tmp, out_dir)
        print("[5/5] R3 Active-NBV pair saved", flush=True)

    print(f"[done] v3 visuals -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
