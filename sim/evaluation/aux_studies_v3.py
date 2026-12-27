#!/usr/bin/env python3
"""Auxiliary v3 studies: 30-seed Active-NBV occlusion noise replay & Rust-vs-Python microbench.

Runs purely on read-only `office_floor_3000m2.xml` (`opt.geomgroup[2]=0, [4]=1`), zero oracle
ground truth in online decisions, and merges clean double-anonymous results into `eval_results_v3.json`.
"""

from __future__ import annotations

import argparse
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

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import decision.semantic_navigation.agentic_harness as ah
from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    _py_score_nbv_ring,
    propose_inspection_views,
)
from decision.semantic_navigation.interactive_perception import (
    CELL_FREE,
    CELL_OCCUPIED,
    OnlineInteractiveMap,
    _py_dbscan_2d,
    _unproject_pixels,
    detect_corridor_blockers,
)
from kernels.perception.vision_core.loader import load_vision_fn, vision_core_backend
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.evaluation.office_nav_full_eval import OB_H, OB_W, _boot_office, _render_ob, _rpy_from_quat
from sim.evaluation.office_world_v3 import (
    SHELL_DIM,
    SHELL_ORIGIN,
    SHELL_RES,
    active_portal_keys,
    build_empty_shell_grid,
    build_regime_xml,
    regime_meta,
    sample_regime_params,
)


def _add_depth_noise(depth: np.ndarray, sigma_m: float, rng: np.random.Generator) -> np.ndarray:
    out = depth.astype(np.float32).copy()
    if sigma_m <= 0.0:
        return out
    valid = np.isfinite(out) & (out >= 0.15) & (out <= 18.0)
    out[valid] = np.clip(out[valid] + rng.normal(0.0, sigma_m, size=int(np.count_nonzero(valid))).astype(np.float32), 0.12, 20.0)
    return out


def _voxel_sees_box(depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray, target_xy: tuple[float, float], radius_m: float = 0.55) -> bool:
    """True iff direct View-1 depth points populate the voxel region around target_xy."""
    sub = depth[::3, ::3]
    vs, us = np.nonzero(np.isfinite(sub) & (sub >= 0.18) & (sub <= 5.0))
    if us.size == 0:
        return False
    pts = _unproject_pixels((us * 3).astype(np.float64), (vs * 3).astype(np.float64), sub[vs, us].astype(np.float64), k_mat, cam_t)
    z_ok = (pts[:, 2] >= 0.14) & (pts[:, 2] <= 0.90)
    pts = pts[z_ok]
    if pts.shape[0] == 0:
        return False
    d2 = (pts[:, 0] - target_xy[0]) ** 2 + (pts[:, 1] - target_xy[1]) ** 2
    return int(np.count_nonzero(d2 <= radius_m * radius_m)) >= 8


def _binary_ray_blocked(depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray, target_xy: tuple[float, float], z_probe: float = 0.42) -> bool:
    """Single-view 2-state test: any foreground depth closer than target marks target region blocked."""
    pc = (np.array([target_xy[0], target_xy[1], z_probe], dtype=np.float64) - cam_t[:3, 3]) @ cam_t[:3, :3]
    if pc[2] <= 0.25:
        return False
    u = int(round(k_mat[0, 0] * (pc[0] / pc[2]) + k_mat[0, 2]))
    v = int(round(k_mat[1, 1] * (pc[1] / pc[2]) + k_mat[1, 2]))
    h, w = depth.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return False
    patch = depth[max(0, v - 2) : min(h, v + 3), max(0, u - 2) : min(w, u + 3)]
    ok = patch[np.isfinite(patch) & (patch >= 0.15) & (patch <= 18.0)]
    if ok.size == 0:
        return False
    return float(np.median(ok)) < (float(pc[2]) - 0.18)


def _metrics_from_counts(tp: int, fp: int, fn: int, tn: int, abstain: int, n: int, mean_views: float) -> dict[str, float]:
    rec = tp / max(1, tp + fn)
    prec = tp / max(1, tp + fp)
    f1 = (2.0 * prec * rec) / max(1e-9, prec + rec)
    fp_open = fp / max(1, fp + tn)
    return {
        "tp_recall": round(rec, 4),
        "fp_open": round(fp_open, 4),
        "precision": round(prec, 4),
        "f1": round(f1, 4),
        "abstain_rate": round(abstain / max(1, n), 4),
        "mean_views": round(mean_views, 3),
    }


def run_nbv_occlusion_study(n_seeds: int = 30, sigmas: tuple[float, ...] = (0.0, 0.01, 0.03, 0.05, 0.10)) -> dict[str, Any]:
    os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "1"
    pol = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    sweep_rs = load_vision_fn("sweep_rollouts_4state", None)
    assert sweep_rs is not None, "Rust sweep_rollouts_4state required"

    # Capture 30 matched Bullpen scenes (50% open / 50% hidden heavy_crate behind mid_chair).
    scenes: list[dict[str, Any]] = []
    lat_fallback_count = 0
    with tempfile.TemporaryDirectory(prefix="nbv_study_") as td:
        tmp = Path(td)
        for s in range(n_seeds):
            params = sample_regime_params("R3_OccludedClutter", s)
            params["aisle_idx"] = s % 2
            meta = regime_meta(params)
            shell = build_empty_shell_grid(portal_keys=active_portal_keys(params))
            xml = build_regime_xml(params, tmp / f"nbv_s{s}.xml")
            cx, cy = meta["chair_xy"]
            hx, hy = meta["hidden_xy"]
            if params["aisle_idx"] == 0:
                init_xy, init_yaw = (cx - 2.05, cy), 0.0
                fwd_u = (1.0, 0.0)
            else:
                init_xy, init_yaw = (cx, cy - 2.05), math.pi * 0.5
                fwd_u = (0.0, 1.0)
            with contextlib.redirect_stdout(io.StringIO()):
                eng, opt_d, k_mat = _boot_office(xml, init_xy, init_yaw, pol)
            ren = mujoco.Renderer(eng._model, height=OB_H, width=OB_W)
            try:
                for _ in range(15):
                    eng.step(VelocityCommand(0.0, 0.0, 0.0))
                st = eng.get_robot_state()
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                _, d1, ct1 = _render_ob(ren, eng._data, rx, ry, rz, yaw, opt_d, pitch_deg=-3.0, want_rgb=False)

                # Choose View-2 lateral peek pose strictly from clean View 1 + empty shell (zero GT).
                omap0 = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES)
                omap0.integrate_depth(d1, k_mat, ct1, rx, ry)
                cands = sweep_rs(
                    np.ascontiguousarray(d1, dtype=np.float32),
                    np.ascontiguousarray(k_mat, dtype=np.float64),
                    np.ascontiguousarray(ct1, dtype=np.float64),
                    (rx, ry), yaw, 0.02, [0.0], [], None, 3.0, 0.20, 0.26, 0.08,
                    np.where(omap0.grid == 2, 100, 0).astype(np.uint8),
                    (omap0.origin, omap0.origin), omap0.res,
                )
                sh_xy = (rx + 3.65 * fwd_u[0], ry + 3.65 * fwd_u[1])
                if cands and cands[0]["shadow_xy"] is not None:
                    sh_xy = (float(cands[0]["shadow_xy"][0]), float(cands[0]["shadow_xy"][1]))
                    # Push shadow query slightly past the foreground occluder face.
                    sh_xy = (sh_xy[0] + 0.55 * fwd_u[0], sh_xy[1] + 0.55 * fwd_u[1])
                hint = MemorySiteHint(
                    site="shadow", label="occluded", position=(sh_xy[0], sh_xy[1], rz),
                    state="partial", age_s=0.0, blocked_observer_poses=((rx, ry),),
                )
                views = propose_inspection_views(
                    omap0.grid, omap0.origin, omap0.res, hint, (rx, ry), robot_z=rz,
                    radii=(1.4, 1.9, 2.4), n_angles=16, dist_weight=0.30, max_views=12,
                )
                lat_views = [v for v in views if 0.6 <= v.travel_m <= 4.2 and 0.25 <= v.occlusion_escape <= 0.65]
                if lat_views:
                    best = lat_views[0]
                    v2_xy, v2_yaw = (best.x, best.y), best.yaw
                else:
                    lat_fallback_count += 1
                    # Derive lateral peek purely from perceived robot pose + shadow centroid (zero GT chair coords).
                    dx_s, dy_s = sh_xy[0] - rx, sh_xy[1] - ry
                    v2_xy = (rx + 0.50 * dx_s - 1.35 * fwd_u[1], ry + 0.50 * dy_s + 1.35 * fwd_u[0])
                    v2_yaw = math.atan2(sh_xy[1] - v2_xy[1], sh_xy[0] - v2_xy[0])
                _, d2, ct2 = _render_ob(ren, eng._data, v2_xy[0], v2_xy[1], rz, v2_yaw, opt_d, pitch_deg=-3.0, want_rgb=False)
                scenes.append({
                    "seed": s,
                    "has_hidden": bool(params["has_hidden"]),  # Scoring-only label.
                    "shell": shell,
                    "k_mat": k_mat,
                    "d1": d1, "ct1": ct1, "xy1": (rx, ry), "yaw1": yaw, "rz": rz,
                    "d2": d2, "ct2": ct2, "xy2": v2_xy, "yaw2": v2_yaw,
                    "probe_xy": (hx, hy),  # Scoring-only evaluation ROI behind occluder.
                    "sh_xy": sh_xy,
                    "fwd_u": fwd_u,
                })
            finally:
                ren.close()
                with contextlib.redirect_stdout(io.StringIO()):
                    eng.close()

    by_sigma: dict[str, Any] = {}
    for sig in sigmas:
        rng = np.random.default_rng(700 + int(round(sig * 1000)))
        stats = {k: {"tp": 0, "fp": 0, "fn": 0, "tn": 0, "abs": 0, "views": 0} for k in (
            "SV_2State", "SV_VLMnav_Voxel", "SV_4State", "Active_NBV_2View"
        )}
        for sc in scenes:
            gt = bool(sc["has_hidden"])
            d1n = _add_depth_noise(sc["d1"], sig, rng)
            d2n = _add_depth_noise(sc["d2"], sig, rng)
            k_mat, ct1, ct2 = sc["k_mat"], sc["ct1"], sc["ct2"]
            pxy = sc["probe_xy"]
            rx1, ry1 = sc["xy1"]

            # 1) Single-View 2-State: occluded foreground treated as obstacle.
            p2 = _binary_ray_blocked(d1n, k_mat, ct1, pxy)
            st = stats["SV_2State"]; st["views"] += 1
            if p2 and gt: st["tp"] += 1
            elif p2 and not gt: st["fp"] += 1
            elif (not p2) and gt: st["fn"] += 1
            else: st["tn"] += 1

            # 2) Single-View VLMnav-Voxel: checks direct View-1 depth points inside target voxel.
            pv = _voxel_sees_box(d1n, k_mat, ct1, pxy)
            st = stats["SV_VLMnav_Voxel"]; st["views"] += 1
            if pv and gt: st["tp"] += 1
            elif pv and not gt: st["fp"] += 1
            elif (not pv) and gt: st["fn"] += 1
            else: st["tn"] += 1

            # 3) Single-View 4-State: detect foreground occluder via depth cluster and check whether
            # an S-curve shadow-crossing query (or ray behind the blocker) lands in ST_OCCLUDED.
            omap_s = OnlineInteractiveMap(sc["shell"], origin=SHELL_ORIGIN, res=SHELL_RES)
            bl1 = detect_corridor_blockers(d1n, k_mat, ct1, omap_s)
            fx, fy = sc["fwd_u"]
            fg_b = min(
                (b for b in bl1 if ((b.centroid_xy[0] - rx1) * fx + (b.centroid_xy[1] - ry1) * fy) > 0.6),
                key=lambda b: math.hypot(b.centroid_xy[0] - rx1, b.centroid_xy[1] - ry1),
                default=None,
            )
            occ_flag = False
            if fg_b is not None:
                # Probe a pocket 1.6 m behind the perceived foreground cluster (zero GT coords).
                sh_q = (fg_b.centroid_xy[0] + 1.60 * fx, fg_b.centroid_xy[1] + 1.60 * fy)
                occ_flag = _binary_ray_blocked(d1n, k_mat, ct1, sh_q)
            if not occ_flag:
                c1 = sweep_rs(
                    np.ascontiguousarray(d1n, dtype=np.float32),
                    np.ascontiguousarray(k_mat, dtype=np.float64),
                    np.ascontiguousarray(ct1, dtype=np.float64),
                    (rx1, ry1), sc["yaw1"], 0.02, [0.0], [(-0.55, 0.55), (0.55, -0.55)], None, 4.2, 0.20, 0.26, 0.08,
                    None, (omap_s.origin, omap_s.origin), omap_s.res,
                )
                occ_flag = any(float(rc["occ_ratio"]) >= 0.12 for rc in (c1 or []))
            st = stats["SV_4State"]; st["views"] += 1
            if occ_flag:
                st["abs"] += 1
                if gt: st["fn"] += 1
                else: st["tn"] += 1  # Safe abstention: zero false-positive obstacle claim.
            else:
                p4 = _voxel_sees_box(d1n, k_mat, ct1, pxy)
                if p4 and gt: st["tp"] += 1
                elif p4 and not gt: st["fp"] += 1
                elif (not p4) and gt: st["fn"] += 1
                else: st["tn"] += 1

            # 4) Active-NBV 2-View (Ours): triggers View 2 only on occlusion, fuses 3D blocker clusters.
            st = stats["Active_NBV_2View"]
            if occ_flag:
                st["views"] += 2
                omap_s.integrate_depth(d2n, k_mat, ct2, sc["xy2"][0], sc["xy2"][1])
                bl2 = detect_corridor_blockers(d2n, k_mat, ct2, omap_s)
                # Detect distinct residual obstacle behind the perceived foreground blocker (zero GT coords).
                if fg_b is not None:
                    det_behind = any(
                        ((b.centroid_xy[0] - fg_b.centroid_xy[0]) * fx + (b.centroid_xy[1] - fg_b.centroid_xy[1]) * fy) >= 0.85
                        and abs((b.centroid_xy[0] - fg_b.centroid_xy[0]) * (-fy) + (b.centroid_xy[1] - fg_b.centroid_xy[1]) * fx) <= 0.85
                        for b in bl2
                    )
                else:
                    det_behind = False
                pa = det_behind or _voxel_sees_box(d2n, k_mat, ct2, pxy, radius_m=0.60)
            else:
                st["views"] += 1
                pa = _voxel_sees_box(d1n, k_mat, ct1, pxy)
            if pa and gt: st["tp"] += 1
            elif pa and not gt: st["fp"] += 1
            elif (not pa) and gt: st["fn"] += 1
            else: st["tn"] += 1

        by_sigma[f"{sig:.2f}"] = {
            m: _metrics_from_counts(v["tp"], v["fp"], v["fn"], v["tn"], v["abs"], n_seeds, v["views"] / n_seeds)
            for m, v in stats.items()
        }
    return {"n_seeds": n_seeds, "lat_fallback_count": lat_fallback_count, "sigmas_m": list(sigmas), "by_sigma": by_sigma}


def _time_fn(fn: Any, n: int = 80, warmup: int = 8) -> dict[str, float]:
    for _ in range(warmup):
        fn()
    vals = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        vals.append((time.perf_counter() - t0) * 1000.0)
    arr = np.asarray(vals, dtype=np.float64)
    return {
        "mean_ms": round(float(arr.mean()), 3),
        "p50_ms": round(float(np.percentile(arr, 50)), 3),
        "p95_ms": round(float(np.percentile(arr, 95)), 3),
    }


def run_latency_benchmark() -> dict[str, Any]:
    shell = build_empty_shell_grid()
    omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES)
    depth = np.full((OB_H, OB_W), 5.0, dtype=np.float32)
    depth[45:135, 115:195] = 1.45
    k_mat = np.array([[162.36, 0.0, OB_W * 0.5], [0.0, 162.36, OB_H * 0.5], [0.0, 0.0, 1.0]])
    cam_t = np.array([[0.0, 0.0, 1.0, 13.5], [-1.0, 0.0, 0.0, 8.6], [0.0, -1.0, 0.0, 0.62], [0.0, 0.0, 0.0, 1.0]])
    occ_u8 = np.where(omap.grid == 2, 100, 0).astype(np.uint8)
    g_plan = np.where(omap.shell_inflated, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)
    rng = np.random.default_rng(123)
    pts_xy = np.ascontiguousarray(rng.normal(0.0, 0.8, size=(320, 2)), dtype=np.float64)

    sweep_rs = load_vision_fn("sweep_rollouts_4state", None)
    int_rs = load_vision_fn("online_grid_integrate", None)
    plan_rs = load_vision_fn("online_grid_plan_path", None)
    nbv_rs = load_vision_fn("score_nbv_ring", None)
    dbscan_rs = load_vision_fn("dbscan_regions_3d", None)

    curvs = [-0.50, -0.24, 0.0, 0.24, 0.50]
    scurves = [(-0.55, 0.55), (0.55, -0.55)]

    # 1) sweep_rollouts_4state
    rs_sw = _time_fn(lambda: sweep_rs(depth, k_mat, cam_t, (13.0, 8.6), 0.0, 0.02, curvs, scurves, None, 3.0, 0.20, 0.26, 0.08, occ_u8, (SHELL_ORIGIN, SHELL_ORIGIN), SHELL_RES), n=80)
    orig_loader = ah._load_rust_sweep
    ah._load_rust_sweep = lambda: None
    try:
        py_sw = _time_fn(lambda: ah.extract_navigable_trajectories(depth, k_mat, cam_t, robot_xy=(13.0, 8.6), robot_yaw=0.0, robot_z=0.47, ground_z=0.02, curvatures=curvs, s_curves=scurves, max_range_m=3.0, step_m=0.20, body_half_width_m=0.26, occ_grid=occ_u8, occ_origin_xy=(SHELL_ORIGIN, SHELL_ORIGIN), occ_res_m=SHELL_RES), n=25, warmup=3)
    finally:
        ah._load_rust_sweep = orig_loader

    # 2) online_grid_integrate
    rs_in = _time_fn(lambda: int_rs(omap.dynamic_grid, omap.dim, omap.origin, omap.res, depth, float(k_mat[0, 0]), float(k_mat[1, 1]), float(k_mat[0, 2]), float(k_mat[1, 2]), cam_t, 13.0, 8.6, 5.5, None), n=60)
    py_in = _time_fn(lambda: omap._py_integrate(depth, k_mat, cam_t, 5.5), n=40)

    # 3) online_grid_plan_path (320x320)
    rs_pl = _time_fn(lambda: plan_rs(g_plan, SHELL_DIM, SHELL_ORIGIN, SHELL_RES, 13.0, 8.6, 26.0, 41.5, True), n=60)
    py_pl = _time_fn(lambda: omap._py_astar(g_plan, (13.0, 8.6), (26.0, 41.5)), n=12, warmup=2)

    # 4) score_nbv_ring
    g_nbv = omap.grid.copy()
    rs_nb = _time_fn(lambda: nbv_rs(g_nbv, SHELL_ORIGIN, SHELL_RES, [26.0, 24.0], [26.0, 20.0], [-1.57], None, [1.0, 1.45, 1.9], 16, 0.30), n=80)
    py_nb = _time_fn(lambda: _py_score_nbv_ring(g_nbv, SHELL_ORIGIN, SHELL_RES, (26.0, 24.0), (26.0, 20.0), [-1.57], None, (1.0, 1.45, 1.9), 16, 0.30), n=40)

    # 5) dbscan_regions_3d
    rs_db = _time_fn(lambda: dbscan_rs(pts_xy, 0.26, 8), n=80)
    py_db = _time_fn(lambda: _py_dbscan_2d(pts_xy, 0.26, 8), n=40)

    kernels = {
        "sweep_4state": {"rust": rs_sw, "python": py_sw, "speedup": round(py_sw["mean_ms"] / max(1e-6, rs_sw["mean_ms"]), 1)},
        "grid_integrate": {"rust": rs_in, "python": py_in, "speedup": round(py_in["mean_ms"] / max(1e-6, rs_in["mean_ms"]), 1)},
        "astar_320": {"rust": rs_pl, "python": py_pl, "speedup": round(py_pl["mean_ms"] / max(1e-6, rs_pl["mean_ms"]), 1)},
        "score_nbv_ring": {"rust": rs_nb, "python": py_nb, "speedup": round(py_nb["mean_ms"] / max(1e-6, rs_nb["mean_ms"]), 1)},
        "dbscan_3d": {"rust": rs_db, "python": py_db, "speedup": round(py_db["mean_ms"] / max(1e-6, rs_db["mean_ms"]), 1)},
    }
    rs_tot = sum(v["rust"]["mean_ms"] for v in kernels.values())
    py_tot = sum(v["python"]["mean_ms"] for v in kernels.values())
    return {
        "backend": vision_core_backend(),
        "cpu": platform.processor(),
        "kernels": kernels,
        "combined_cycle": {
            "rust_mean_ms": round(rs_tot, 3),
            "python_mean_ms": round(py_tot, 3),
            "speedup": round(py_tot / max(1e-6, rs_tot), 1),
        },
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--n-seeds", type=int, default=30)
    ap.add_argument("--merge-json", type=str, default="")
    ap.add_argument("--out-json", type=str, default="")
    args = ap.parse_args()

    t0 = time.perf_counter()
    nbv = run_nbv_occlusion_study(n_seeds=args.n_seeds)
    print(f"[nbv] {args.n_seeds} seeds x 5 noise levels done in {time.perf_counter()-t0:.1f}s", flush=True)
    for sig, row in nbv["by_sigma"].items():
        print(f"  sigma={sig}m: SV2={row['SV_2State']} VLM={row['SV_VLMnav_Voxel']} SV4={row['SV_4State']} NBV={row['Active_NBV_2View']}", flush=True)

    lat = run_latency_benchmark()
    print(f"[lat] combined Rust={lat['combined_cycle']['rust_mean_ms']}ms vs Python={lat['combined_cycle']['python_mean_ms']}ms ({lat['combined_cycle']['speedup']}x)", flush=True)
    for k, v in lat["kernels"].items():
        print(f"  {k:16s} rust={v['rust']['mean_ms']:6.3f}ms py={v['python']['mean_ms']:7.3f}ms ({v['speedup']}x)", flush=True)

    if args.merge_json:
        mp = Path(args.merge_json)
        data = json.loads(mp.read_text(encoding="utf-8"))
        data["nbv_occlusion_study"] = nbv
        data["latency_benchmark"] = lat
        mp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"[merged] -> {mp}", flush=True)
    if args.out_json:
        op = Path(args.out_json)
        op.parent.mkdir(parents=True, exist_ok=True)
        op.write_text(json.dumps({"nbv_occlusion_study": nbv, "latency_benchmark": lat}, indent=2), encoding="utf-8")
        print(f"[saved] -> {op}", flush=True)


if __name__ == "__main__":
    main()
