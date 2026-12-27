#!/usr/bin/env python3
"""Fair, zero-prior, unscripted 6-regime interactive navigation benchmark (v3).

Every method (6 frontier external baselines, 4 controlled ablations, and Ours) runs inside
the identical empty-shell 3,000 m2 office loop with zero oracle object coordinates/masses,
zero hardcoded stage waypoints, onboard depth (opt.geomgroup[2]=0, [4]=1), and symmetric scoring.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import contextlib
import io
import json
import math
import os
import platform
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from scipy.stats import binomtest

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
)
from decision.semantic_navigation.unified_controller import (
    UnifiedConfig,
    UnifiedInteractiveController,
)
from kernels.perception.vision_core.loader import load_vision_fn, vision_core_backend
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.evaluation.frontier_baselines_v3 import (
    MppiAvoidBaseline,
    SvgMppiZeroPriorBaseline,
    VlaffordanceScorer,
    VlmnavVoxelBaseline,
)
from sim.evaluation.office_interactive_world import static_obs_geom_ids
from sim.evaluation.office_nav_full_eval import (
    OB_H,
    OB_W,
    _body_geom_ids,
    _boot_office,
    _render_ob,
    _rpy_from_quat,
)
from sim.evaluation.office_world_v3 import (
    REGIME_LIST,
    SHELL_DIM,
    SHELL_ORIGIN,
    SHELL_RES,
    active_portal_keys,
    build_empty_shell_grid,
    build_regime_xml,
    regime_meta,
    sample_regime_params,
)

EXT_METHODS = (
    "MPPI-Avoid",
    "VLMnav-Voxel",
    "HybridA-Push",
    "NAMO-Unc",
    "SVG-MPPI",
    "VL-Affordance",
)
ABL_METHODS = (
    "NoImpedance",
    "NoActiveNBV",
    "NoPersistMem",
    "No4State",
)
ALL_METHODS = (*EXT_METHODS, *ABL_METHODS, "Ours")


def _boot_ci(diffs: list[float], n_boot: int = 5000, seed: int = 42) -> list[float]:
    arr = np.asarray(diffs, dtype=np.float64)
    if arr.size == 0:
        return [0.0, 0.0]
    rng = np.random.default_rng(seed)
    idx = rng.integers(0, arr.size, size=(n_boot, arr.size))
    means = arr[idx].mean(axis=1)
    lo, hi = np.percentile(means, [2.5, 97.5])
    return [round(float(lo), 4), round(float(hi), 4)]


def _sign_flip_p(diffs: list[float]) -> float:
    arr = [float(d) for d in diffs]
    n = len(arr)
    if n == 0 or all(abs(d) < 1e-12 for d in arr):
        return 1.0
    obs = abs(sum(arr))
    if n <= 16:
        cnt = 0
        tot = 1 << n
        for mask in range(tot):
            s = 0.0
            for i in range(n):
                s += arr[i] if ((mask >> i) & 1) else -arr[i]
            if abs(s) >= obs - 1e-12:
                cnt += 1
        return float(cnt / tot)
    rng = np.random.default_rng(0)
    a = np.asarray(arr, dtype=np.float64)
    signs = rng.choice([-1.0, 1.0], size=(20000, n))
    return float(np.mean(np.abs(signs @ a) >= obs - 1e-12))


def _holm(pvals: dict[str, float]) -> dict[str, float]:
    items = sorted(pvals.items(), key=lambda kv: kv[1])
    m = len(items)
    out: dict[str, float] = {}
    running = 0.0
    for i, (k, p) in enumerate(items):
        adj = min(1.0, (m - i) * p)
        running = max(running, adj)
        out[k] = round(running, 5)
    return out


def _contact_any(data: mujoco.MjData, r_geoms: set[int], t_geoms: set[int]) -> bool:
    if not t_geoms:
        return False
    for ci in range(int(data.ncon)):
        c = data.contact[ci]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in r_geoms and g2 in t_geoms) or (g2 in r_geoms and g1 in t_geoms):
            return True
    return False


def _robot_geoms(model: mujoco.MjModel) -> set[int]:
    out: set[int] = set()
    for g in range(model.ngeom):
        bid = int(model.geom_bodyid[g])
        if bid <= 0:
            continue
        bname = (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or "").lower()
        if bname in ("door_1", "door_2", "light_box", "heavy_crate", "mid_chair"):
            continue
        if int(model.geom_contype[g]) > 0:
            out.add(g)
    return out


def _make_agent(
    method: str,
    shell_occ: np.ndarray,
    seed: int,
    affordances: SpatialAffordanceIndex,
    vl_scorer: VlaffordanceScorer | None,
) -> tuple[Any, OnlineInteractiveMap]:
    omap = OnlineInteractiveMap(shell_occ, origin=SHELL_ORIGIN, res=SHELL_RES)
    if method == "MPPI-Avoid":
        return MppiAvoidBaseline(omap, seed=seed), omap
    if method == "VLMnav-Voxel":
        return VlmnavVoxelBaseline(omap), omap
    if method == "SVG-MPPI":
        return SvgMppiZeroPriorBaseline(omap, seed=seed), omap
    if method == "HybridA-Push":
        cfg = UnifiedConfig(policy_mode="hybrid_a", use_impedance=False, use_active_nbv=False, use_persist_mem=False, use_four_state=True)
        return UnifiedInteractiveController(omap, affordances, cfg), omap
    if method == "NAMO-Unc":
        cfg = UnifiedConfig(policy_mode="namo_unc", use_impedance=False, use_active_nbv=False, use_persist_mem=False, use_four_state=True)
        return UnifiedInteractiveController(omap, affordances, cfg), omap
    if method == "VL-Affordance":
        cfg = UnifiedConfig(policy_mode="vl_affordance", use_impedance=False, use_active_nbv=False, use_persist_mem=True, use_four_state=True)
        fn = vl_scorer.score_blocker if vl_scorer is not None else None
        return UnifiedInteractiveController(omap, affordances, cfg, visual_prior_fn=fn), omap
    if method == "NoImpedance":
        return UnifiedInteractiveController(omap, affordances, UnifiedConfig(use_impedance=False)), omap
    if method == "NoActiveNBV":
        return UnifiedInteractiveController(omap, affordances, UnifiedConfig(use_active_nbv=False)), omap
    if method == "NoPersistMem":
        return UnifiedInteractiveController(omap, affordances, UnifiedConfig(use_persist_mem=False)), omap
    if method == "No4State":
        return UnifiedInteractiveController(omap, affordances, UnifiedConfig(use_four_state=False)), omap
    return UnifiedInteractiveController(omap, affordances, UnifiedConfig()), omap


def _boot_cached_leg(
    xml_path: Path,
    meta: dict[str, Any],
    params: dict[str, Any],
    policy_path: str,
    want_rgb: bool,
) -> tuple[MuJoCoEngine, mujoco.Renderer, mujoco.MjvOption, mujoco.MjvOption, np.ndarray, np.ndarray, np.ndarray]:
    os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0" if want_rgb else "1"
    with contextlib.redirect_stdout(io.StringIO()):
        eng, opt_depth, k_mat = _boot_office(xml_path, meta["init_xy"], meta["init_yaw"], policy_path)
    model, data = eng._model, eng._data
    assert model is not None and data is not None
    ob_ren = mujoco.Renderer(model, height=OB_H, width=OB_W)
    opt_rgb = mujoco.MjvOption()
    opt_rgb.geomgroup[2] = 1
    opt_rgb.geomgroup[3] = 0
    opt_rgb.geomgroup[4] = 1
    opt_rgb.geomgroup[5] = 1
    _apply_door_ajar(model, data, params)
    return eng, ob_ren, opt_depth, opt_rgb, k_mat, data.qpos.copy(), data.qvel.copy()


def _apply_door_ajar(model: mujoco.MjModel, data: mujoco.MjData, params: dict[str, Any]) -> None:
    for jname in ("door_hinge", "door_hinge_2"):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        if jid >= 0:
            adr = int(model.jnt_qposadr[jid])
            lo, hi = float(model.jnt_range[jid, 0]), float(model.jnt_range[jid, 1])
            deg = float(params.get("door_deg", 12.0))
            if hi <= 0.05:
                tgt = -math.radians(88.0) if lo <= -1.4 and hi <= -1.2 else -math.radians(deg)
            else:
                tgt = math.radians(88.0) if lo >= 1.2 else math.radians(deg)
            data.qpos[adr] = max(lo, min(hi, tgt))
    mujoco.mj_forward(model, data)


def _run_single_leg(
    cached: tuple[MuJoCoEngine, mujoco.Renderer, mujoco.MjvOption, mujoco.MjvOption, np.ndarray, np.ndarray, np.ndarray],
    meta: dict[str, Any],
    params: dict[str, Any],
    agent: Any,
    omap: OnlineInteractiveMap,
    *,
    want_rgb: bool,
    trace_out: list[dict[str, float]] | None = None,
) -> dict[str, Any]:
    eng, ob_ren, opt_depth, opt_rgb, k_mat, qpos0, qvel0 = cached
    model, data = eng._model, eng._data
    assert model is not None and data is not None
    # Deterministic full-scene reset (robot + doors + movable boxes) reusing compiled MuJoCo model.
    eng.reset()
    data.qpos[:] = qpos0
    data.qvel[:] = qvel0
    data.ctrl[:] = 0.0
    data.qfrc_applied[:] = 0.0
    data.time = 0.0
    eng._last_policy_update_sim_time = -eng._control_dt
    mujoco.mj_forward(model, data)
    eng._state = eng._build_robot_state() if hasattr(eng, "_build_robot_state") else eng.get_robot_state()
    st = eng.get_robot_state()
    dt = float(eng._control_dt)
    goal_xy = meta["goal_xy"]
    opt_res = omap.plan_path(meta["init_xy"], goal_xy, use_dynamic=False)
    opt_len = max(1.0, float(opt_res[1] if opt_res else math.hypot(goal_xy[0] - meta["init_xy"][0], goal_xy[1] - meta["init_xy"][1])))

    r_geoms = _robot_geoms(model)
    wall_geoms = static_obs_geom_ids(model)
    door_geoms = _body_geom_ids(model, ("door_1", "door_2"))
    box_geoms = _body_geom_ids(model, ("light_box",))
    crate_geoms = _body_geom_ids(model, ("heavy_crate",))
    chair_geoms = _body_geom_ids(model, ("mid_chair",))

    agent.reset_episode(clear_persistent=False)
    max_steps = int(meta["cap_s"] / dt)
    prev_xy = (float(st.position[0]), float(st.position[1]))
    path_m = 0.0
    fallen = False
    success = False
    hit_wall = False
    hit_door = False
    hit_box = False
    hit_crate = False
    hit_chair = False
    depth_cache: np.ndarray | None = None
    rgb_cache: np.ndarray | None = None
    cam_t_cache: np.ndarray | None = None
    steps = 0

    for t in range(max_steps):
        steps = t + 1
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        roll, pitch, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        tilt_deg = max(abs(math.degrees(roll)), abs(math.degrees(pitch)))
        v_fwd = float(st.linear_velocity[0]) * math.cos(yaw) + float(st.linear_velocity[1]) * math.sin(yaw)

        if t == 0 or t % 8 == 0 or depth_cache is None or cam_t_cache is None:
            _, depth_cache, cam_t_cache = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt_depth, pitch_deg=-3.0, want_rgb=False)
            if want_rgb and (t == 0 or t % 16 == 0):
                rgb_cache, _, _ = _render_ob(ob_ren, data, rx, ry, rz, yaw, opt_rgb, pitch_deg=-3.0, want_rgb=True)

        # Ignore initial drop-to-floor settle ticks (0.30 s) when tracking steady-state peak torque.
        t_leg = data.actuator_force[0:12] if t >= 15 else np.zeros(12, dtype=np.float64)
        t_whl = data.actuator_force[12:16] if t >= 15 else np.zeros(4, dtype=np.float64)
        vx, wz = agent.step(
            rx=rx,
            ry=ry,
            rz=rz,
            yaw=yaw,
            v_fwd=v_fwd,
            tilt_deg=tilt_deg,
            wheel_vel=st.joint_velocities[12:16],
            tau_wheel=t_whl,
            tau_leg=t_leg,
            goal_xy=goal_xy,
            depth=depth_cache,
            rgb=rgb_cache,
            k_mat=k_mat,
            cam_t=cam_t_cache,
            now_ts=t * dt,
            dt_s=dt,
        )
        st = eng.step(VelocityCommand(linear_x=float(vx), linear_y=0.0, angular_z=float(wz)))
        nx, ny, nz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        path_m += math.hypot(nx - prev_xy[0], ny - prev_xy[1])
        prev_xy = (nx, ny)
        if trace_out is not None and t % 5 == 0:
            trace_out.append({"t": round(t * dt, 2), "x": round(nx, 3), "y": round(ny, 3), "z": round(nz, 3)})

        # Scoring-only contact polling (completely isolated from agent logic).
        if not hit_wall and _contact_any(data, r_geoms, wall_geoms):
            hit_wall = True
        if not hit_door and _contact_any(data, r_geoms, door_geoms):
            hit_door = True
        if not hit_box and _contact_any(data, r_geoms, box_geoms):
            hit_box = True
        if not hit_crate and _contact_any(data, r_geoms, crate_geoms):
            hit_crate = True
        if not hit_chair and _contact_any(data, r_geoms, chair_geoms):
            hit_chair = True

        if nz < 0.24:
            fallen = True
            break
        if math.hypot(goal_xy[0] - nx, goal_xy[1] - ny) <= 0.60:
            success = True
            break

    # Symmetric collision-free definition: light movable box (<4 kg) or unlocked door push permitted.
    reg = params["regime"]
    allow_door_touch = (reg == "R1_DoorLockMix" and not params["door_locked"]) or (reg == "R5_LongHorizonOffice" and not params["door1_locked"])
    allow_box_touch = (reg == "R2_MassDetourSpectrum" and params["box_mass"] < 4.0) or (reg == "R5_LongHorizonOffice" and not params["box_heavy"])
    bad_contact = hit_wall or hit_crate or hit_chair or (hit_door and not allow_door_touch) or (hit_box and not allow_box_touch)

    if hasattr(agent, "tel"):
        tel = agent.tel
        probes = int(tel.probes_started)
        aborts = int(tel.aborts)
        peeks = int(tel.nbv_peeks)
        hid_det = int(tel.hidden_detected)
        peak_l = float(tel.peak_leg_torque)
        peak_w = float(tel.peak_wheel_torque)
        abort_lat = tel.first_abort_latency_s
    else:
        probes = int(getattr(agent, "probes_started", 0))
        aborts = int(getattr(agent, "aborts", 0))
        peeks = 0
        hid_det = 0
        peak_l = float(getattr(agent, "peak_leg_torque", 0.0))
        peak_w = float(getattr(agent, "peak_wheel_torque", 0.0))
        abort_lat = None

    return {
        "success": bool(success),
        "cf_sr": bool(success and not bad_contact),
        "spl": round((opt_len / max(opt_len, path_m)) if success else 0.0, 4),
        "fallen": bool(fallen),
        "path_m": round(path_m, 3),
        "opt_m": round(opt_len, 3),
        "time_s": round(steps * dt, 2),
        "hit_wall": bool(hit_wall),
        "hit_door": bool(hit_door),
        "hit_box": bool(hit_box),
        "hit_crate": bool(hit_crate),
        "hit_chair": bool(hit_chair),
        "probes": probes,
        "aborts": aborts,
        "nbv_peeks": peeks,
        "hidden_detected": hid_det,
        "peak_leg_torque": round(peak_l, 2),
        "peak_wheel_torque": round(peak_w, 2),
        "abort_latency_s": round(abort_lat, 3) if abort_lat is not None else None,
        "unnecessary": bool(reg == "R6_NegControl" and (hit_door or hit_box or probes > 0)),
    }


def _eval_worker(job: tuple[int, str, tuple[str, ...], tuple[str, ...], bool]) -> tuple[int, list[dict[str, Any]], dict[str, dict[str, list[dict[str, float]]]]]:
    seed, policy_path, regimes, methods, save_traces = job
    want_rgb_any = "VL-Affordance" in methods
    vl_scorer = VlaffordanceScorer(device="cuda") if want_rgb_any else None
    episodes: list[dict[str, Any]] = []
    traces: dict[str, dict[str, list[dict[str, float]]]] = {}

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        for reg in regimes:
            params = sample_regime_params(reg, seed)
            meta = regime_meta(params)
            shell_occ = build_empty_shell_grid(portal_keys=active_portal_keys(params))
            xml_l1 = build_regime_xml(params, tmp / f"{reg}_s{seed}_l1.xml", leg_idx=1)
            xml_l2 = build_regime_xml(params, tmp / f"{reg}_s{seed}_l2.xml", leg_idx=2) if reg == "R4_DynamicRevisit" else None

            cached_l1 = _boot_cached_leg(xml_l1, meta, params, policy_path, want_rgb_any)
            cached_l2 = _boot_cached_leg(xml_l2, meta, params, policy_path, want_rgb_any) if xml_l2 is not None else None
            try:
                for m in methods:
                    aff = SpatialAffordanceIndex()
                    agent, omap = _make_agent(m, shell_occ, seed, aff, vl_scorer)
                    want_rgb = m == "VL-Affordance"
                    tr_buf: list[dict[str, float]] | None = [] if (save_traces and m in ("Ours", "SVG-MPPI", "VL-Affordance", "NAMO-Unc", "NoActiveNBV")) else None
                    r1 = _run_single_leg(cached_l1, meta, params, agent, omap, want_rgb=want_rgb, trace_out=tr_buf)
                    rec: dict[str, Any] = {
                        "regime": reg,
                        "method": m,
                        "seed": int(seed),
                        **r1,
                    }
                    if reg == "R4_DynamicRevisit" and cached_l2 is not None:
                        saved_rows = aff.serialize()
                        aff2 = SpatialAffordanceIndex()
                        if m not in ("NoPersistMem", "HybridA-Push", "NAMO-Unc", "MPPI-Avoid", "VLMnav-Voxel", "SVG-MPPI"):
                            aff2.restore(saved_rows)
                        agent2, omap2 = _make_agent(m, shell_occ, seed, aff2, vl_scorer)
                        r2 = _run_single_leg(cached_l2, meta, params, agent2, omap2, want_rgb=want_rgb)
                        rec["leg2_success"] = r2["success"]
                        rec["leg2_cf_sr"] = r2["cf_sr"]
                        rec["leg2_time_s"] = r2["time_s"]
                        rec["leg2_probes"] = r2["probes"]
                        rec["leg2_cleared"] = bool(params["leg2_cleared"])
                        rec["reprobe_on_persistent"] = bool((not params["leg2_cleared"]) and r2["probes"] > 0)
                        rec["time_saved_s"] = round(r1["time_s"] - r2["time_s"], 2)
                        rec["success"] = bool(r1["success"] and r2["success"])
                        rec["cf_sr"] = bool(r1["cf_sr"] and r2["cf_sr"])
                        rec["spl"] = round(0.5 * (r1["spl"] + r2["spl"]), 4)
                        rec["fallen"] = bool(r1["fallen"] or r2["fallen"])
                        rec["peak_leg_torque"] = max(r1["peak_leg_torque"], r2["peak_leg_torque"])
                    if reg == "R3_OccludedClutter":
                        rec["has_hidden"] = bool(params["has_hidden"])
                        rec["hidden_avoided"] = bool(params["has_hidden"] and r1["success"] and not r1["hit_crate"])
                    if reg == "R2_MassDetourSpectrum":
                        rec["box_mass"] = round(float(params["box_mass"]), 2)
                        rec["is_deceptive_heavy"] = bool(params["is_deceptive_heavy"])
                    if reg == "R1_DoorLockMix":
                        rec["door_locked"] = bool(params["door_locked"])
                    episodes.append(rec)
                    if tr_buf is not None:
                        traces.setdefault(reg, {})[m] = tr_buf
            finally:
                cached_l1[1].close()
                with contextlib.redirect_stdout(io.StringIO()):
                    cached_l1[0].close()
                if cached_l2 is not None:
                    cached_l2[1].close()
                    with contextlib.redirect_stdout(io.StringIO()):
                        cached_l2[0].close()
    return seed, episodes, traces


def _summarize(episodes: list[dict[str, Any]], seeds: list[int], methods: list[str], regimes: list[str]) -> dict[str, Any]:
    out: dict[str, Any] = {"methods": {}, "paired_ext_vs_ours": {}, "paired_abl_vs_ours": {}}
    by_m: dict[str, list[dict[str, Any]]] = {m: [e for e in episodes if e["method"] == m] for m in methods}
    for m in methods:
        eps = by_m[m]
        if not eps:
            continue
        seed_spl = [float(np.mean([e["spl"] for e in eps if e["seed"] == s])) for s in seeds]
        seed_cf = [float(np.mean([e["cf_sr"] for e in eps if e["seed"] == s])) for s in seeds]
        r3_hid = [e for e in eps if e["regime"] == "R3_OccludedClutter" and e.get("has_hidden")]
        r4_pers = [e for e in eps if e["regime"] == "R4_DynamicRevisit" and not e.get("leg2_cleared")]
        r6 = [e for e in eps if e["regime"] == "R6_NegControl"]
        by_reg = {}
        for r in regimes:
            re_eps = [e for e in eps if e["regime"] == r]
            if not re_eps:
                continue
            by_reg[r] = {
                "sr": round(float(np.mean([e["success"] for e in re_eps])), 4),
                "cf_sr": round(float(np.mean([e["cf_sr"] for e in re_eps])), 4),
                "spl": round(float(np.mean([e["spl"] for e in re_eps])), 4),
                "fall": round(float(np.mean([e["fallen"] for e in re_eps])), 4),
                "peak_leg_torque": round(float(np.mean([e["peak_leg_torque"] for e in re_eps])), 2),
                "nbv_peeks": round(float(np.mean([e["nbv_peeks"] for e in re_eps])), 2),
            }
        out["methods"][m] = {
            "n_episodes": len(eps),
            "sr": round(float(np.mean([e["success"] for e in eps])), 4),
            "cf_sr": round(float(np.mean([e["cf_sr"] for e in eps])), 4),
            "cf_sr_std": round(float(np.std(seed_cf, ddof=1)) if len(seed_cf) > 1 else 0.0, 4),
            "spl": round(float(np.mean([e["spl"] for e in eps])), 4),
            "spl_std": round(float(np.std(seed_spl, ddof=1)) if len(seed_spl) > 1 else 0.0, 4),
            "fall": round(float(np.mean([e["fallen"] for e in eps])), 4),
            "peak_leg_torque": round(float(np.mean([e["peak_leg_torque"] for e in eps])), 2),
            "ui_r6": round(float(np.mean([e["unnecessary"] for e in r6])), 4) if r6 else 0.0,
            "reprobe_r4": round(float(np.mean([e["reprobe_on_persistent"] for e in r4_pers])), 4) if r4_pers else 0.0,
            "revisit_save_s": round(float(np.mean([e["time_saved_s"] for e in r4_pers])), 2) if r4_pers else 0.0,
            "hidden_avoid_r3": round(float(np.mean([e["hidden_avoided"] for e in r3_hid])), 4) if r3_hid else 0.0,
            "by_regime": by_reg,
        }
    if "Ours" in by_m:
        ours_spl = {s: float(np.mean([e["spl"] for e in by_m["Ours"] if e["seed"] == s])) for s in seeds}
        ours_cf = {s: float(np.mean([e["cf_sr"] for e in by_m["Ours"] if e["seed"] == s])) for s in seeds}
        for grp_key, grp in (("paired_ext_vs_ours", EXT_METHODS), ("paired_abl_vs_ours", ABL_METHODS)):
            p_raw: dict[str, float] = {}
            rows: dict[str, Any] = {}
            for m in grp:
                if m not in by_m or not by_m[m]:
                    continue
                d_spl = [ours_spl[s] - float(np.mean([e["spl"] for e in by_m[m] if e["seed"] == s])) for s in seeds]
                d_cf = [ours_cf[s] - float(np.mean([e["cf_sr"] for e in by_m[m] if e["seed"] == s])) for s in seeds]
                p = _sign_flip_p(d_spl)
                p_raw[m] = p
                rows[m] = {
                    "delta_spl": round(float(np.mean(d_spl)), 4),
                    "delta_spl_ci95": _boot_ci(d_spl),
                    "delta_cf": round(float(np.mean(d_cf)), 4),
                    "delta_cf_ci95": _boot_ci(d_cf),
                    "p_raw": round(p, 5),
                }
            p_h = _holm(p_raw)
            for m in rows:
                rows[m]["p_holm"] = p_h[m]
            out[grp_key] = rows
    return out


def _bench_latency() -> dict[str, Any]:
    shell = build_empty_shell_grid()
    omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES)
    depth = np.full((OB_H, OB_W), 5.0, dtype=np.float32)
    depth[50:140, 120:200] = 1.2
    k_mat = np.array([[162.36, 0.0, OB_W * 0.5], [0.0, 162.36, OB_H * 0.5], [0.0, 0.0, 1.0]])
    t_c2w = np.array([[0.0, 0.0, 1.0, 13.5], [-1.0, 0.0, 0.0, 8.6], [0.0, -1.0, 0.0, 0.62], [0.0, 0.0, 0.0, 1.0]])
    sweep_rs = load_vision_fn("sweep_rollouts_4state", None)
    plan_rs = load_vision_fn("online_grid_plan_path", None)
    int_rs = load_vision_fn("online_grid_integrate", None)
    res: dict[str, Any] = {"backend": vision_core_backend(), "cpu": platform.processor()}

    def _time_it(fn: Any, n: int = 80) -> dict[str, float]:
        for _ in range(8):
            fn()
        vals = []
        for _ in range(n):
            t0 = time.perf_counter()
            fn()
            vals.append((time.perf_counter() - t0) * 1000.0)
        arr = np.asarray(vals)
        return {"mean_ms": round(float(arr.mean()), 3), "p50_ms": round(float(np.percentile(arr, 50)), 3), "p95_ms": round(float(np.percentile(arr, 95)), 3)}

    if sweep_rs is not None:
        res["rust_sweep_4state"] = _time_it(lambda: sweep_rs(depth, k_mat, t_c2w, (13.0, 8.6), 0.0, 0.02, [-0.5, -0.24, 0.0, 0.24, 0.5], [(-0.55, 0.55), (0.55, -0.55)], None, 3.0, 0.20, 0.26, 0.08, None, (SHELL_ORIGIN, SHELL_ORIGIN), SHELL_RES))
    if int_rs is not None:
        res["rust_grid_integrate"] = _time_it(lambda: omap.integrate_depth(depth, k_mat, t_c2w, 13.0, 8.6), n=40)
    if plan_rs is not None:
        g = np.where(omap.shell_inflated, 2, 1).astype(np.uint8)
        res["rust_astar_320"] = _time_it(lambda: plan_rs(g, SHELL_DIM, SHELL_ORIGIN, SHELL_RES, 13.0, 8.6, 26.0, 41.5, True), n=30)
    return res


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=str, default="0-11")
    ap.add_argument("--regimes", type=str, default=",".join(REGIME_LIST))
    ap.add_argument("--methods", type=str, default=",".join(ALL_METHODS))
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--out-json", type=str, required=True)
    ap.add_argument("--out-traces", type=str, default="")
    ap.add_argument("--ckpt-dir", type=str, default="")
    ap.add_argument("--with-aux", action="store_true")
    args = ap.parse_args()

    if "-" in args.seeds:
        a, b = args.seeds.split("-", 1)
        seeds = list(range(int(a), int(b) + 1))
    else:
        seeds = [int(x) for x in args.seeds.split(",") if x.strip()]
    regimes = tuple(r.strip() for r in args.regimes.split(",") if r.strip())
    methods = tuple(m.strip() for m in args.methods.split(",") if m.strip())
    cpu_methods = tuple(m for m in methods if m != "VL-Affordance")
    gpu_methods = tuple(m for m in methods if m == "VL-Affordance")

    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    t0 = time.perf_counter()
    episodes: list[dict[str, Any]] = []
    seed0_traces: dict[str, dict[str, list[dict[str, float]]]] = {}
    ckpt_dir = Path(args.ckpt_dir) if args.ckpt_dir else None
    if ckpt_dir is not None:
        ckpt_dir.mkdir(parents=True, exist_ok=True)

    # CPU methods parallelized across workers with per-seed checkpoint save/resume.
    if cpu_methods:
        pending = []
        for s in seeds:
            ck = ckpt_dir / f"cpu_s{s}.json" if ckpt_dir is not None else None
            if ck is not None and ck.is_file():
                saved = json.loads(ck.read_text(encoding="utf-8"))
                episodes.extend(saved["episodes"])
                if s == seeds[0] and saved.get("traces"):
                    seed0_traces.update(saved["traces"])
                print(f"[cpu seed {s}] resumed ({len(saved['episodes'])} eps)", flush=True)
            else:
                pending.append((s, policy_path, regimes, cpu_methods, bool(args.out_traces and s == seeds[0])))

        def _save_ck(tag: str, sid: int, eps: list[dict[str, Any]], trs: dict[str, Any]) -> None:
            if ckpt_dir is not None:
                (ckpt_dir / f"{tag}_s{sid}.json").write_text(json.dumps({"episodes": eps, "traces": trs}), encoding="utf-8")

        if pending:
            if args.workers <= 1 or len(pending) == 1:
                for j in pending:
                    s, eps, trs = _eval_worker(j)
                    _save_ck("cpu", s, eps, trs)
                    episodes.extend(eps)
                    if s == seeds[0] and trs:
                        seed0_traces.update(trs)
                    print(f"[cpu seed {s}] done ({len(eps)} eps, {time.perf_counter()-t0:.1f}s)", flush=True)
            else:
                with concurrent.futures.ProcessPoolExecutor(max_workers=args.workers) as ex:
                    for s, eps, trs in ex.map(_eval_worker, pending):
                        _save_ck("cpu", s, eps, trs)
                        episodes.extend(eps)
                        if s == seeds[0] and trs:
                            seed0_traces.update(trs)
                        print(f"[cpu seed {s}] done ({len(eps)} eps, {time.perf_counter()-t0:.1f}s)", flush=True)

    # GPU VL-Affordance runs sequentially in-process reusing one loaded CLIP+YOLO scorer.
    if gpu_methods:
        shared_vl = VlaffordanceScorer(device="cuda")
        shell_occ = build_empty_shell_grid()
        for s in seeds:
            ck = ckpt_dir / f"gpu_s{s}.json" if ckpt_dir is not None else None
            if ck is not None and ck.is_file():
                saved = json.loads(ck.read_text(encoding="utf-8"))
                episodes.extend(saved["episodes"])
                if s == seeds[0] and saved.get("traces"):
                    for rk, mv in saved["traces"].items():
                        seed0_traces.setdefault(rk, {}).update(mv)
                print(f"[gpu seed {s}] resumed ({len(saved['episodes'])} eps)", flush=True)
                continue
            eps_s: list[dict[str, Any]] = []
            trs_s: dict[str, dict[str, list[dict[str, float]]]] = {}
            with tempfile.TemporaryDirectory() as td:
                tmp = Path(td)
                for reg in regimes:
                    params = sample_regime_params(reg, s)
                    meta = regime_meta(params)
                    shell_occ = build_empty_shell_grid(portal_keys=active_portal_keys(params))
                    xml_l1 = build_regime_xml(params, tmp / f"{reg}_s{s}_l1.xml", leg_idx=1)
                    xml_l2 = build_regime_xml(params, tmp / f"{reg}_s{s}_l2.xml", leg_idx=2) if reg == "R4_DynamicRevisit" else None
                    c1 = _boot_cached_leg(xml_l1, meta, params, policy_path, True)
                    c2 = _boot_cached_leg(xml_l2, meta, params, policy_path, True) if xml_l2 is not None else None
                    try:
                        for m in gpu_methods:
                            aff = SpatialAffordanceIndex()
                            agent, omap = _make_agent(m, shell_occ, s, aff, shared_vl)
                            tr_buf: list[dict[str, float]] | None = [] if (args.out_traces and s == seeds[0]) else None
                            r1 = _run_single_leg(c1, meta, params, agent, omap, want_rgb=True, trace_out=tr_buf)
                            rec: dict[str, Any] = {"regime": reg, "method": m, "seed": int(s), **r1}
                            if reg == "R4_DynamicRevisit" and c2 is not None:
                                saved_rows = aff.serialize()
                                aff2 = SpatialAffordanceIndex()
                                aff2.restore(saved_rows)
                                agent2, omap2 = _make_agent(m, shell_occ, s, aff2, shared_vl)
                                r2 = _run_single_leg(c2, meta, params, agent2, omap2, want_rgb=True)
                                rec.update({
                                    "leg2_success": r2["success"], "leg2_cf_sr": r2["cf_sr"], "leg2_time_s": r2["time_s"],
                                    "leg2_probes": r2["probes"], "leg2_cleared": bool(params["leg2_cleared"]),
                                    "reprobe_on_persistent": bool((not params["leg2_cleared"]) and r2["probes"] > 0),
                                    "time_saved_s": round(r1["time_s"] - r2["time_s"], 2),
                                    "success": bool(r1["success"] and r2["success"]),
                                    "cf_sr": bool(r1["cf_sr"] and r2["cf_sr"]),
                                    "spl": round(0.5 * (r1["spl"] + r2["spl"]), 4),
                                    "fallen": bool(r1["fallen"] or r2["fallen"]),
                                    "peak_leg_torque": max(r1["peak_leg_torque"], r2["peak_leg_torque"]),
                                })
                            if reg == "R3_OccludedClutter":
                                rec["has_hidden"] = bool(params["has_hidden"])
                                rec["hidden_avoided"] = bool(params["has_hidden"] and r1["success"] and not r1["hit_crate"])
                            if reg == "R2_MassDetourSpectrum":
                                rec["box_mass"] = round(float(params["box_mass"]), 2)
                                rec["is_deceptive_heavy"] = bool(params["is_deceptive_heavy"])
                            if reg == "R1_DoorLockMix":
                                rec["door_locked"] = bool(params["door_locked"])
                            eps_s.append(rec)
                            if tr_buf is not None:
                                trs_s.setdefault(reg, {})[m] = tr_buf
                    finally:
                        c1[1].close()
                        with contextlib.redirect_stdout(io.StringIO()):
                            c1[0].close()
                        if c2 is not None:
                            c2[1].close()
                            with contextlib.redirect_stdout(io.StringIO()):
                                c2[0].close()
            if ck is not None:
                ck.write_text(json.dumps({"episodes": eps_s, "traces": trs_s}), encoding="utf-8")
            episodes.extend(eps_s)
            if s == seeds[0] and trs_s:
                for rk, mv in trs_s.items():
                    seed0_traces.setdefault(rk, {}).update(mv)
            print(f"[gpu seed {s}] done ({len(eps_s)} eps, {time.perf_counter()-t0:.1f}s)", flush=True)

    summary = _summarize(episodes, seeds, list(methods), list(regimes))
    latency = _bench_latency() if args.with_aux else {}
    out_p = Path(args.out_json)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "world": "office_floor_3000m2",
        "mujoco_version": mujoco.__version__,
        "rust_backend": vision_core_backend(),
        "seeds": seeds,
        "regimes": list(regimes),
        "methods": list(methods),
        "n_episodes": len(episodes),
        "wall_s": round(time.perf_counter() - t0, 2),
        "summary": summary,
        "latency": latency,
        "episodes": episodes,
    }
    out_p.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    if args.out_traces and seed0_traces:
        tp = Path(args.out_traces)
        tp.parent.mkdir(parents=True, exist_ok=True)
        tp.write_text(json.dumps({"world": "office_floor_3000m2", "seed": seeds[0], "traces": seed0_traces}), encoding="utf-8")
    print(f"[done] {len(episodes)} eps -> {out_p} in {time.perf_counter()-t0:.1f}s", flush=True)


if __name__ == "__main__":
    main()
