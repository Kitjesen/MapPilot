"""Closed-loop MuJoCo acceptance runner for mapless VLM + Set-of-Mark frontier object search."""

from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import shutil
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml
from sim.scripts.mujoco import native_navigation_acceptance as native
from sim.scripts.mujoco.rgbd_depth_noise import DEPTH_NOISE_PROFILES, normalize_depth_noise_profile

from lingtu.assembly.compile_plan import compile_run_plan

# Ground-truth XY AABBs of industrial_park_scene.xml landmarks
# (used strictly for post-hoc evaluation; never exposed to the explorer worker).
_TARGET_PRESETS: dict[str, tuple[tuple[str, tuple[float, float], tuple[float, float]], ...]] = {
    "orange_container": (
        ("container_a2", (5.6, 21.9), (10.4, 24.1)),
        ("container_a4", (10.6, 32.9), (15.4, 35.1)),
    ),
    "blue_container": (
        ("container_a1", (5.6, 15.9), (10.4, 18.1)),
        ("container_a3", (10.6, 26.9), (15.4, 29.1)),
    ),
    "yellow_barrel": (
        ("barrel_b1", (23.18, 10.68), (23.82, 11.32)),
        ("barrel_b2", (33.68, 12.18), (34.32, 12.82)),
        ("barrel_b3", (34.88, 24.68), (35.52, 25.32)),
    ),
    "red_tool_cart": (
        ("equip_cart_manual_east", (58.2, 32.1), (59.2, 33.0)),
        ("equip_cart_manual_south", (48.3, 27.8), (49.4, 28.7)),
        ("equip_cart_partition", (57.7, 44.6), (58.7, 45.6)),
    ),
    "storage_rack": (
        ("storage_0", (71.3, 42.0), (73.7, 54.1)),
        ("storage_1", (77.3, 42.0), (79.7, 54.1)),
        ("storage_2", (83.3, 42.0), (85.7, 54.1)),
    ),
    "cnc_machine": (
        ("precision_centre", (44.1, 35.1), (49.2, 38.6)),
        ("precision_mill", (44.4, 53.3), (47.6, 56.5)),
    ),
    "workbench": (
        ("manual_0", (50.2, 29.0), (52.8, 30.0)),
        ("manual_1", (54.2, 29.0), (56.8, 30.0)),
        ("manual_2", (54.2, 32.5), (56.8, 33.5)),
    ),
    "blue_sofa": (("blue_sofa", (65.2, 21.95), (67.6, 23.7)),),
    "refrigerator": (("refrigerator", (72.0, 32.1), (73.1, 33.05)),),
    "office_desk": (
        ("office_desk_0", (71.4, 21.6), (73.2, 23.8)),
        ("office_desk_1", (71.4, 24.8), (73.2, 27.0)),
    ),
    "wall_tv": (("wall_tv", (65.95, 20.41), (67.55, 20.55)),),
    "cmm_machine": (("cmm_machine", (81.8, 31.8), (85.4, 34.4)),),
    "blue_tool_cart": (("blue_tool_cart", (75.2, 36.2), (76.2, 37.1)),),
    "forklift": (("forklift", (91.8, 22.2), (95.0, 24.0)),),
    "v3_yellow_barrel": (
        ("v3_yellow_barrel_0", (96.55, 21.65), (97.25, 22.35)),
        ("v3_yellow_barrel_1", (97.55, 21.65), (98.25, 22.35)),
    ),
    "server_rack": (("server_rack_bank", (32.0, 65.5), (35.8, 66.75)),),
    "electrical_cabinet": (("electrical_cabinet_bank", (42.2, 65.5), (46.7, 66.75)),),
    "charging_station": (
        ("charging_station_0", (52.0, 65.5), (53.2, 66.7)),
        ("charging_station_1", (54.4, 65.5), (55.6, 66.7)),
    ),
    "conveyor_belt": (("conveyor_belt", (32.2, 31.2), (39.4, 32.3)),),
    "fire_extinguisher": (
        ("fire_extinguisher_dock", (97.8, 28.35), (98.4, 28.95)),
        ("fire_extinguisher_elec", (41.1, 61.35), (41.66, 61.91)),
        ("fire_extinguisher_lobby", (49.45, 24.75), (50.01, 25.31)),
    ),
    "vending_machine": (("vending_machine", (64.6, 18.7), (65.8, 19.55)),),
    "v3_potted_plant": (
        ("potted_plant_office_0", (64.78, 28.08), (65.42, 28.72)),
        ("potted_plant_office_1", (69.48, 32.88), (70.12, 33.52)),
        ("potted_plant_lobby_0", (57.18, 21.08), (57.82, 21.72)),
    ),
}

_OFFICE_3000M2_LAYOUT_PATH = (
    native.ROOT / "sim/packages/worlds/office_floor_3000m2/layout_metadata.json"
)
_OFFICE_CAT_HALF_EXTENTS: dict[str, float] = {
    "traffic_cone": 0.30,
    "wet_floor_sign": 0.32,
    "first_aid_kit": 0.28,
    "backpack": 0.32,
    "hard_hat": 0.28,
    "cable_reel": 0.30,
    "fire_extinguisher": 0.28,
    "coffee_cart": 0.65,
    "tool_chest": 0.50,
    "tool_cart": 0.55,
    "hand_truck": 0.45,
    "plastic_crate": 0.35,
    "kettle": 0.28,
    "laptop": 0.30,
    "waste_bin": 0.30,
}


def _load_office_3000m2_metadata() -> dict[str, Any]:
    if not _OFFICE_3000M2_LAYOUT_PATH.is_file():
        return {}
    return json.loads(_OFFICE_3000M2_LAYOUT_PATH.read_text(encoding="utf-8"))


def _office_3000m2_target_presets() -> dict[str, tuple[tuple[str, tuple[float, float], tuple[float, float]], ...]]:
    meta = _load_office_3000m2_metadata()
    by_cat: dict[str, list[tuple[str, tuple[float, float], tuple[float, float]]]] = {}
    for obj in meta.get("searchable_objects") or []:
        cat = str(obj.get("category") or "").strip()
        if cat not in _OFFICE_CAT_HALF_EXTENTS:
            continue
        xyz = obj.get("xyz") or [0.0, 0.0, 0.0]
        half = _OFFICE_CAT_HALF_EXTENTS[cat]
        cx, cy = float(xyz[0]), float(xyz[1])
        by_cat.setdefault(f"office_{cat}", []).append(
            (str(obj.get("id") or cat), (cx - half, cy - half), (cx + half, cy + half))
        )
    return {k: tuple(v) for k, v in by_cat.items()}


_TARGET_PRESETS.update(_office_3000m2_target_presets())

_COMPOUND_PRESETS: dict[str, tuple[str, ...]] = {
    "compound_cart_rack": ("red_tool_cart", "storage_rack"),
    "compound_office_lab": ("blue_sofa", "cmm_machine"),
    "compound_cart_forklift": ("red_tool_cart", "forklift"),
    "compound_server_charger": ("server_rack", "charging_station"),
    "compound_vending_sofa_rack": ("vending_machine", "blue_sofa", "storage_rack"),
    "office_cone_sign": ("office_traffic_cone", "office_wet_floor_sign"),
    "office_backpack_fire_ext": ("office_backpack", "office_fire_extinguisher"),
    "office_cone_backpack": ("office_traffic_cone", "office_backpack"),
    "office_cone_firstaid": ("office_traffic_cone", "office_first_aid_kit"),
    "office_hardhat_toolchest": ("office_hard_hat", "office_tool_chest"),
    "office_cone_backpack_firstaid": ("office_traffic_cone", "office_backpack", "office_first_aid_kit"),
}

ALL_TARGET_PRESETS = (*_TARGET_PRESETS, *_COMPOUND_PRESETS, "absent")


def _distance_point_to_aabb_xy(px: float, py: float, lo: tuple[float, float], hi: tuple[float, float]) -> float:
    dx = max(lo[0] - px, 0.0, px - hi[0])
    dy = max(lo[1] - py, 0.0, py - hi[1])
    return math.hypot(dx, dy)


def _fit_tile(im: np.ndarray, thumb_w: int, thumb_h: int) -> np.ndarray:
    h, w = im.shape[:2]
    scale = min(thumb_w / float(max(1, w)), thumb_h / float(max(1, h)))
    nw, nh = max(1, int(round(w * scale))), max(1, int(round(h * scale)))
    resized = cv2.resize(im, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR)
    tile = np.full((thumb_h, thumb_w, 3), 24, dtype=np.uint8)
    y0, x0 = (thumb_h - nh) // 2, (thumb_w - nw) // 2
    tile[y0 : y0 + nh, x0 : x0 + nw] = resized
    return tile


def _build_storyboard(phase_dir: Path, out_path: Path) -> str | None:
    candidates = [
        *sorted(phase_dir.glob("step_*_som.png")),
        *sorted(phase_dir.glob("world_tool_*.png")),
    ]
    for extra in ("final_world_topdown.png", "native_navigation_middle.png", "native_navigation_last.png"):
        p = phase_dir / extra
        if p.is_file():
            candidates.append(p)
    if not candidates:
        return None
    imgs = [cv2.imread(str(p)) for p in candidates]
    imgs = [im for im in imgs if im is not None]
    if not imgs:
        return None
    cols = 2 if len(imgs) > 1 else 1
    rows_n = math.ceil(len(imgs) / cols)
    thumb_w, thumb_h = 640, 320
    grid = np.full((rows_n * thumb_h, cols * thumb_w, 3), 24, dtype=np.uint8)
    for idx, im in enumerate(imgs):
        r, c = divmod(idx, cols)
        grid[r * thumb_h : (r + 1) * thumb_h, c * thumb_w : (c + 1) * thumb_w] = _fit_tile(im, thumb_w, thumb_h)
    cv2.imwrite(str(out_path), grid)
    return str(out_path)


def _nearest_surface_dist(
    px: float,
    py: float,
    aabbs: tuple[tuple[str, tuple[float, float], tuple[float, float]], ...],
) -> tuple[float, str]:
    best_d = math.inf
    best_name = ""
    for name, lo, hi in aabbs:
        d = _distance_point_to_aabb_xy(px, py, lo, hi)
        if d < best_d:
            best_d = d
            best_name = name
    return best_d, best_name


def _office_room_metrics(eval_rows: list[dict[str, Any]]) -> dict[str, Any]:
    meta = _load_office_3000m2_metadata()
    rooms = dict(meta.get("rooms") or {})
    visited: list[str] = []
    for r in eval_rows:
        rx, ry = float(r["x"]), float(r["y"])
        for room_id, spec in rooms.items():
            x0, y0, x1, y1 = spec["bounds_xy"]
            if x0 <= rx <= x1 and y0 <= ry <= y1 and room_id not in visited:
                visited.append(room_id)
    path_m = sum(
        math.hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"]))
        for a, b in itertools.pairwise(eval_rows)
    )
    return {
        "rooms_visited": visited,
        "rooms_visited_zh": [str(rooms[rid].get("label_zh") or rid) for rid in visited],
        "rooms_visited_count": len(visited),
        "rooms_total": len(rooms),
        "room_coverage_ratio": round(len(visited) / float(max(1, len(rooms))), 3),
        "path_length_m": round(path_m, 2),
    }


def _eval_goat_goals(
    goat_goals: list[dict[str, Any]],
    target_presets: tuple[str, ...],
    eval_rows: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    evaluated: list[dict[str, Any]] = []
    for idx, goal in enumerate(goat_goals):
        g_preset = (
            target_presets[idx]
            if idx < len(target_presets)
            else str(goal.get("target_preset") or "").strip()
        )
        final_xy = list(goal.get("final_xy") or [])
        gx = float(final_xy[0]) if len(final_xy) >= 2 else float(eval_rows[-1]["x"])
        gy = float(final_xy[1]) if len(final_xy) >= 2 else float(eval_rows[-1]["y"])
        found = bool(goal.get("found_verified"))
        if g_preset == "absent":
            dist_m: float | None = None
            min_m: float | None = None
            nearest = ""
            ok = not found
        elif g_preset in _TARGET_PRESETS:
            aabbs = _TARGET_PRESETS[g_preset]
            dist_m, nearest = _nearest_surface_dist(gx, gy, aabbs)
            t0 = float(goal.get("start_sim_time_s") or 0.0)
            t1 = float(goal.get("end_sim_time_s") or math.inf)
            span_rows = [
                r for r in eval_rows if t0 <= float(r.get("sim_time_s") or 0.0) <= t1
            ] or eval_rows
            min_m = min(_nearest_surface_dist(float(r["x"]), float(r["y"]), aabbs)[0] for r in span_rows)
            ok = bool(found and dist_m <= 3.5)
        else:
            dist_m, min_m, nearest = None, None, ""
            ok = found
        evaluated.append({
            **goal,
            "target_preset": g_preset,
            "nearest_target_name": nearest,
            "min_distance_to_target_surface_m": round(min_m, 3) if min_m is not None else None,
            "final_distance_to_target_surface_m": round(dist_m, 3) if dist_m is not None else None,
            "ok": ok,
        })
    return evaluated


def assess(
    phase_dir: Path,
    *,
    target_preset: str = "orange_container",
    world_preset: str = "",
    target_presets: tuple[str, ...] | list[str] = (),
) -> dict:
    report = json.loads((phase_dir / "rgbd-explore-report.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in (phase_dir / "motion.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    driving = [r for r in rows if r.get("driving")]
    eval_rows = driving or rows

    final_row = eval_rows[-1]
    fx, fy = float(final_row["x"]), float(final_row["y"])
    comp_xy = report.get("completion_robot_xy")
    if (
        bool(report.get("found_verified"))
        and isinstance(comp_xy, (list, tuple))
        and len(comp_xy) >= 2
        and all(math.isfinite(float(v)) for v in comp_xy[:2])
    ):
        fx, fy = float(comp_xy[0]), float(comp_xy[1])
    agent_mode = bool(report.get("agent_mode"))
    raw_goat = list(report.get("goat_goals") or [])
    preset_seq = tuple(str(p).strip() for p in target_presets if str(p).strip())
    goat_eval = _eval_goat_goals(raw_goat, preset_seq, eval_rows) if len(raw_goat) > 1 or len(preset_seq) > 1 else []
    subgoal_names = None if goat_eval else _COMPOUND_PRESETS.get(target_preset)
    subgoal_results: list[dict[str, Any]] = []
    is_absent = (target_preset == "absent") and not goat_eval

    if goat_eval:
        last_g = goat_eval[-1]
        min_surf_dist = (
            float(last_g["min_distance_to_target_surface_m"])
            if last_g.get("min_distance_to_target_surface_m") is not None
            else math.inf
        )
        final_surf_dist = (
            float(last_g["final_distance_to_target_surface_m"])
            if last_g.get("final_distance_to_target_surface_m") is not None
            else math.inf
        )
        nearest_name = str(last_g.get("nearest_target_name") or "")
    elif is_absent:
        min_surf_dist, final_surf_dist, nearest_name = math.inf, math.inf, ""
    elif subgoal_names is not None:
        checkpoints = list(report.get("completed_targets") or [])
        final_sub_aabbs = _TARGET_PRESETS[subgoal_names[-1]]
        min_surf_dist, nearest_name = math.inf, ""
        for r in eval_rows:
            d, n = _nearest_surface_dist(float(r["x"]), float(r["y"]), final_sub_aabbs)
            if d < min_surf_dist:
                min_surf_dist, nearest_name = d, n
        final_surf_dist, final_name = _nearest_surface_dist(fx, fy, final_sub_aabbs)
        if final_name:
            nearest_name = final_name
        for idx, sub_name in enumerate(subgoal_names):
            aabbs = _TARGET_PRESETS[sub_name]
            agent_confirmed = idx < len(checkpoints)
            if agent_confirmed:
                checkpoint = checkpoints[idx]
                if "robot_position" in checkpoint:
                    cx, cy, _ = checkpoint["robot_position"]
                else:
                    cx, cy = float(checkpoint["x"]), float(checkpoint["y"])
                dist_m, obj_name = _nearest_surface_dist(cx, cy, aabbs)
                pt = [round(cx, 3), round(cy, 3)]
            elif idx == len(subgoal_names) - 1:
                dist_m, obj_name = final_surf_dist, final_name
                pt = [round(fx, 3), round(fy, 3)]
            else:
                dist_m, obj_name = math.inf, ""
                pt = []
            subgoal_verified = bool(agent_confirmed and dist_m <= 3.5)
            subgoal_results.append({
                "index": idx,
                "preset": sub_name,
                "nearest_target_name": obj_name,
                "checkpoint_xy": pt,
                "surface_dist_m": round(dist_m, 3) if math.isfinite(dist_m) else None,
                "agent_confirmed": agent_confirmed,
                "verified": subgoal_verified,
                "ok": subgoal_verified,
            })
    else:
        target_aabbs = _TARGET_PRESETS[target_preset]
        min_surf_dist = math.inf
        nearest_name = ""
        for r in eval_rows:
            d, name = _nearest_surface_dist(float(r["x"]), float(r["y"]), target_aabbs)
            if d < min_surf_dist:
                min_surf_dist = d
                nearest_name = name
        final_surf_dist, final_name = _nearest_surface_dist(fx, fy, target_aabbs)
        if final_name:
            nearest_name = final_name

    blockers: list[str] = []
    false_positive = False
    if is_absent:
        found_flag = bool(report.get("found_verified"))
        disc_verified = any(
            str(d.get("status") or "").lower() == "verified"
            for d in list(report.get("discovered_targets") or [])
        )
        false_positive = bool(found_flag or disc_verified)
        phase_str = str(report.get("phase") or "")
        search_ran = bool(eval_rows) and (
            int(report.get("accepted_goals") or 0) >= 1
            or int(report.get("vlm_calls") or 0) >= 1
            or phase_str in {"FAILED", "SEARCH_COVERAGE_EXHAUSTED", "EXHAUSTED", "TARGET_SEARCH_EXHAUSTED"}
        )
        if false_positive:
            blockers.append("absent_target_false_positive")
        if report.get("error"):
            blockers.append(f"worker_error:{report['error']}")
        if not search_ran:
            blockers.append("absent_target_no_search_executed")
    elif goat_eval:
        for g_res in goat_eval:
            if not g_res["ok"]:
                blockers.append(f"goat_goal_failed:{g_res.get('index')}:{g_res.get('target_preset')}")
        if not any(bool(g.get("found_verified")) for g in goat_eval) and not report.get("found_verified"):
            blockers.append("visual_explore_target_not_verified")
    else:
        if not report.get("found_verified"):
            blockers.append("visual_explore_target_not_verified")
        agent_fast_done = agent_mode and bool(report.get("found_verified")) and int(report.get("accepted_goals") or 0) >= 1
        if int(report.get("vlm_calls") or 0) < 2 and not agent_fast_done:
            blockers.append("visual_explore_vlm_calls_too_few")
        if int(report.get("frontiers_extracted_total") or 0) <= 0 and not agent_fast_done:
            blockers.append("visual_explore_frontiers_missing")
        if subgoal_results:
            for sg in subgoal_results:
                if not sg["ok"]:
                    blockers.append(f"compound_subgoal_failed:{sg['preset']}")
        elif final_surf_dist > 3.5:
            blockers.append("visual_explore_final_distance_above_3_5m")

    out: dict[str, Any] = {
        "ok": not blockers,
        "blockers": blockers,
        "target_preset": target_preset,
        "nearest_target_name": nearest_name,
        "min_distance_to_target_surface_m": round(min_surf_dist, 3) if math.isfinite(min_surf_dist) else None,
        "final_distance_to_target_surface_m": round(final_surf_dist, 3) if math.isfinite(final_surf_dist) else None,
        "robot_final_xy": [round(fx, 3), round(fy, 3)],
        **report,
    }
    if is_absent:
        out["false_positive"] = false_positive
    if goat_eval:
        out["goat_goals"] = goat_eval
    if subgoal_results:
        out["subgoals"] = subgoal_results
    if world_preset == "office_floor_3000m2":
        out["office_exploration"] = _office_room_metrics(eval_rows)
    if not out.get("explore_timeline"):
        out["explore_timeline"] = [
            {
                "sim_time_s": float(s.get("sim_time_s") or 0.0),
                "event": "target_detected" if s.get("target_3d") else "search_step",
                "step": s.get("step"),
                "candidate_id": s.get("candidate_id"),
                "target_3d": s.get("target_3d"),
                "reason": s.get("reason"),
            }
            for s in list(report.get("steps") or [])
        ]
    if not out.get("discovered_targets"):
        disc: list[dict[str, Any]] = []
        for ct in list(report.get("completed_targets") or []):
            if ct.get("target_position"):
                disc.append({
                    "label": str(ct.get("label") or ""),
                    "position": ct["target_position"],
                    "sim_time_s": float(ct.get("sim_time_s") or 0.0),
                    "status": "verified",
                })
        if not disc and report.get("target_3d_estimate"):
            disc.append({
                "label": target_preset,
                "position": report["target_3d_estimate"],
                "status": "verified" if report.get("found_verified") else "estimated",
            })
        out["discovered_targets"] = disc
    return out


def _find_blender_executable(explicit: str = "") -> Path | None:
    candidates = [
        explicit,
        os.environ.get("LINGTU_BLENDER_EXE", ""),
        os.environ.get("BLENDER_EXE", ""),
        shutil.which("blender") or "",
        r"C:\Program Files\Blender Foundation\Blender 4.5\blender.exe",
        r"C:\Program Files\Blender Foundation\Blender 4.4\blender.exe",
        r"C:\Program Files\Blender Foundation\Blender 4.3\blender.exe",
        r"C:\Program Files\Blender Foundation\Blender 4.2\blender.exe",
    ]
    for raw in candidates:
        txt = str(raw or "").strip()
        if txt and Path(txt).is_file():
            return Path(txt)
    return None


def _find_nav_client_lib() -> Path | None:
    lib_name = "lingtu_nav_client.dll" if os.name == "nt" else "liblingtu_nav_client.so"
    candidates = [
        os.environ.get("LINGTU_NAV_CLIENT_LIB", ""),
        str(native.ROOT / "build/cargo-target/release/deps" / lib_name),
        str(native.ROOT / "build/cargo-target/release" / lib_name),
        str(
            native.ROOT
            / ("build/nav-cpp/windows-x64-nav-endpoint/Release" if os.name == "nt" else "build/nav_endpoint")
            / lib_name
        ),
        str(native.ROOT.parent / "lingtu/build/cargo-target/release/deps" / lib_name),
        str(native.ROOT.parent / "lingtu/build/cargo-target/release" / lib_name),
    ]
    for raw in candidates:
        txt = str(raw or "").strip()
        if txt and Path(txt).is_file():
            return Path(txt).resolve()
    return None


def _find_r35_rig(explicit: str = "") -> Path | None:
    candidates = [
        explicit,
        os.environ.get("LINGTU_R35_RIG", ""),
        r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\thunder_r35_rig.blend",
        str(native.ROOT / "sim/packages/worlds/office_floor_3000m2/thunder_r35_rig.blend"),
    ]
    for raw in candidates:
        txt = str(raw or "").strip()
        if txt and Path(txt).is_file():
            return Path(txt).resolve()
    return None


def _run_cycles_explore_pipeline(
    out_dir: Path,
    *,
    samples: int = 48,
    fps: int = 24,
    cycles_mode: str = "video",
    blender_bin: str = "",
    r35_rig: str = "",
) -> dict[str, Any]:
    """Export explore bundle and optionally run Blender Cycles + video composition."""
    cycles_dir = out_dir / "cycles"
    cycles_dir.mkdir(parents=True, exist_ok=True)
    bundle_path = cycles_dir / "cycles_bundle.json"
    frames_dir = cycles_dir / "frames"
    out_mp4 = cycles_dir / "explore_cycles.mp4"
    out_keyframes = cycles_dir / "explore_cycles_keyframes.png"
    pkg_dir = native.ROOT / "sim/packages/worlds/office_floor_3000m2"

    subprocess.run(
        [
            sys.executable,
            str(pkg_dir / "export_cycles_bundle.py"),
            "--run-dir",
            str(out_dir),
            "--mode",
            "explore",
            "--out",
            str(bundle_path),
            "--fps",
            str(int(fps)),
        ],
        cwd=str(native.ROOT),
        check=True,
    )
    if cycles_mode == "bundle_only":
        return {"ok": True, "mode": "bundle_only", "bundle_path": str(bundle_path)}

    blender = _find_blender_executable(blender_bin)
    if blender is None:
        return {"ok": False, "mode": cycles_mode, "bundle_path": str(bundle_path), "error": "blender_not_found"}

    render_cmd = [
        str(blender),
        "--background",
        "--python",
        str(pkg_dir / "render_cycles_office.py"),
        "--",
        "--bundle",
        str(bundle_path),
        "--mode",
        str(cycles_mode),
        "--out-dir",
        str(frames_dir),
        "--samples",
        str(int(samples)),
    ]
    rig_path = _find_r35_rig(r35_rig)
    if rig_path is not None:
        render_cmd.extend(["--r35-rig", str(rig_path)])
    subprocess.run(render_cmd, cwd=str(native.ROOT), check=True)
    if cycles_mode == "video":
        subprocess.run(
            [
                sys.executable,
                str(pkg_dir / "compose_cycles_video.py"),
                "--bundle",
                str(bundle_path),
                "--frames-dir",
                str(frames_dir),
                "--out-mp4",
                str(out_mp4),
                "--out-keyframes",
                str(out_keyframes),
                "--fps",
                str(int(fps)),
            ],
            cwd=str(native.ROOT),
            check=True,
        )
    return {
        "ok": True,
        "mode": cycles_mode,
        "bundle_path": str(bundle_path),
        "frames_dir": str(frames_dir),
        "video_path": str(out_mp4) if cycles_mode == "video" else None,
        "keyframes_path": str(out_keyframes) if cycles_mode == "video" else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument(
        "--world-preset",
        choices=("industrial_park", "factory_workshop", "factory_workshop_v3", "office_floor_3000m2"),
        default="industrial_park",
    )
    parser.add_argument("--instruction", default="找到橙色集装箱")
    parser.add_argument("--instructions", default="", help="Semicolon-separated sequential GOAT instructions.")
    parser.add_argument("--target-preset", choices=ALL_TARGET_PRESETS, default="orange_container")
    parser.add_argument("--target-presets", default="", help="Comma-separated presets matching --instructions.")
    parser.add_argument("--map-dir", default="")
    parser.add_argument("--use-saved-map", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--preflight-only", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--vlm-backend", default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default="orbbec_355")
    parser.add_argument("--visual-fx", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--render-cycles", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--cycles-mode", choices=("video", "stills", "bundle_only"), default="video")
    parser.add_argument("--cycles-samples", type=int, default=48)
    parser.add_argument("--cycles-fps", type=int, default=24)
    parser.add_argument("--blender-bin", default="")
    parser.add_argument("--r35-rig", default="")
    parser.add_argument("--start", default="", help="Initial pose x,y,z,yaw in world frame.")
    parser.add_argument("--duration-s", type=float, default=180.0)
    parser.add_argument("--per-goal-timeout-s", type=float, default=None)
    parser.add_argument("--max-speed", type=float, default=0.90)
    parser.add_argument("--recheck-s", type=float, default=4.5)
    parser.add_argument("--streaming", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--agent-mode", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--agent-max-steps", type=int, default=14)
    parser.add_argument("--approach-distance", type=float, default=None)
    parser.add_argument("--record-video", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--fast-vision", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fast-vision-python", default=r"C:\Users\99563\miniconda3\python.exe")
    parser.add_argument("--fast-vision-port", type=int, default=18765)
    parser.add_argument("--vla-policy-url", default="")
    args = parser.parse_args()

    is_campus = args.world_preset in {"factory_workshop", "factory_workshop_v3"}
    is_office = args.world_preset == "office_floor_3000m2"
    instructions_list = [s.strip() for s in str(args.instructions or "").split(";") if s.strip()]
    presets_list = [p.strip() for p in str(args.target_presets or "").split(",") if p.strip()]
    for preset_name in presets_list:
        if preset_name not in ALL_TARGET_PRESETS:
            raise ValueError(f"Unknown preset in --target-presets: {preset_name!r}")
    eff_instruction = instructions_list[0] if instructions_list else args.instruction
    eff_target_preset = presets_list[0] if len(presets_list) == 1 else args.target_preset
    eff_approach_dist = float(args.approach_distance) if args.approach_distance is not None else (1.5 if is_office else 2.2)
    if is_campus:
        default_start = "61.0,20.0,0.60,1.5708"
    elif is_office:
        default_start = "4.0,4.5,0.48,0.7854"
    else:
        default_start = "3.0,4.0,0.6,0.0"
    start_raw = str(args.start or "").strip() or default_start
    start_vals = [float(v.strip()) for v in start_raw.split(",") if v.strip()]
    if len(start_vals) != 4:
        raise ValueError(f"--start must have 4 comma-separated floats (x,y,z,yaw), got: {start_raw!r}")
    sx, sy, sz, syaw = start_vals

    out = args.out_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)

    manifest = native._load_manifest(native.ROOT / "config/acceptance/mujoco/rgbd_goal.json")
    manifest.pop("asset_builder", None)
    if is_campus or is_office:
        if args.world_preset == "office_floor_3000m2":
            manifest["world"] = "sim/packages/worlds/office_floor_3000m2/physics/office_floor_3000m2.xml"
            default_map = native.ROOT / "artifacts/mujoco_saved_map_plan_gate/20261218_v3/same_source_map"
        elif args.world_preset == "factory_workshop_v3":
            manifest["world"] = "sim/packages/worlds/factory_workshop/3.0.0/physics/campus.xml"
            default_map = Path.home() / "data/lingtu/maps/factory_workshop_v3"
        else:
            manifest["world"] = "sim/packages/worlds/factory_workshop/2.0.0/physics/campus.xml"
            default_map = Path.home() / "data/lingtu/maps/factory_workshop_v2"
        manifest["map_dir"] = str(Path(args.map_dir).expanduser().resolve()) if args.map_dir else str(default_map)
        manifest.setdefault("sensor_runtime", {})["mid360_samples_per_frame"] = 1200
        manifest.setdefault("thresholds", {})["startup_timeout_s"] = 120.0
        manifest.setdefault("runtime_tolerances", {}).update({
            "sim_hardware_realtime_factor": 0.25,
            "segment_map_max_age_s": 1.5,
        })
        planner_updates: dict[str, Any] = {
            "obstacle_clearance_radius_cells": 3,
            "obstacle_clearance_weight": 3.0,
        }
        if is_office:
            planner_updates.update({
                "support_height_m": 0.45,
                "support_height_tolerance_m": 0.14,
                "lowest_traversable_only": False,
            })
        manifest.setdefault("planner_constraints", {}).update(planner_updates)
        manifest.setdefault("video", {})["camera_preset"] = "follow"
    else:
        manifest["map_dir"] = (
            str(Path(args.map_dir).expanduser().resolve())
            if args.map_dir
            else str(Path.home() / "data/lingtu/maps/industrial_park_tracking")
        )
    manifest["mapless"] = not bool(args.use_saved_map)
    manifest["traversability_runtime"] = {"radius": 12.0}
    manifest["start"] = [sx, sy, sz, syaw]
    manifest["goal"] = [sx, sy, max(0.45, sz - 0.05), syaw]
    vlm_model = str(args.vlm_model or "").strip()
    if not vlm_model and str(args.vlm_backend).strip().lower() in {"kimi", "moonshot"}:
        vlm_model = "kimi-k3.1-pro-highspeed"

    manifest["rgbd_visual_explore"] = True
    manifest["rgbd_visual_explore_instruction"] = eff_instruction
    manifest["rgbd_visual_explore_vlm_backend"] = args.vlm_backend
    if vlm_model:
        manifest["rgbd_visual_explore_vlm_model"] = vlm_model
    manifest["rgbd_visual_explore_streaming"] = bool(args.streaming)
    manifest["rgbd_visual_explore_recheck_s"] = float(args.recheck_s)
    manifest["rgbd_visual_explore_agent_mode"] = bool(args.agent_mode)
    manifest["rgbd_visual_explore_agent_max_steps"] = int(args.agent_max_steps)
    manifest["rgbd_visual_explore_approach_distance"] = eff_approach_dist
    if args.vla_policy_url:
        manifest["rgbd_visual_explore_vla_policy_url"] = args.vla_policy_url
    depth_noise = normalize_depth_noise_profile(args.depth_noise)
    manifest["rgbd_follow_depth_noise"] = depth_noise
    manifest.setdefault("navigation_runtime", {}).update({
        "status_period_s": 0.2,
        "path_follower_max_speed_mps": float(args.max_speed),
        "path_follower_max_yaw_rate_rad_s": 1.0,
        "path_follower_lookahead_m": 0.55,
    })
    manifest["sensor_runtime"]["stop_on_nav_goal_reached"] = False
    manifest["phases"]["motion"]["duration_s"] = float(args.duration_s)
    manifest["thresholds"].update(
        require_traversability=True,
        require_goal_reached=False,
        max_goal_error_m=50.0,
        min_goal_distance_reduction_m=-50.0,
        min_motion_m=2.0,
        min_net_displacement_m=1.0,
        require_video_artifact=False,
    )
    path = out / "navigation.json"
    fast_proc: subprocess.Popen | None = None
    fast_log_fh = None
    try:
        fv_python = Path(args.fast_vision_python)
        if args.fast_vision:
            if not fv_python.is_file():
                raise RuntimeError(f"fast-vision python not found: {fv_python}")
            fv_url = f"http://127.0.0.1:{int(args.fast_vision_port)}"
            fv_log_path = out / "fast_vision.log"
            fast_log_fh = fv_log_path.open("w", encoding="utf-8")
            fv_env = {
                k: v
                for k, v in os.environ.items()
                if k not in {"PYTHONHOME", "VIRTUAL_ENV", "PYTHONEXECUTABLE", "CONDA_PREFIX", "CONDA_DEFAULT_ENV"}
            }
            fv_env["PYTHONPATH"] = str(native.ROOT)
            fv_env.setdefault("HF_HUB_OFFLINE", "1")
            if args.world_preset == "office_floor_3000m2":
                landmark_profile = "office_floor"
            elif args.world_preset == "factory_workshop_v3":
                landmark_profile = "campus"
            elif args.world_preset == "factory_workshop":
                landmark_profile = "industrial"
            else:
                landmark_profile = "indoor"
            fast_proc = subprocess.Popen(
                [
                    str(fv_python),
                    "-u",
                    str(native.ROOT / "scripts/fast_vision_server.py"),
                    "--port",
                    str(int(args.fast_vision_port)),
                    "--landmark-profile",
                    landmark_profile,
                ],
                cwd=str(native.ROOT),
                env=fv_env,
                stdout=fast_log_fh,
                stderr=subprocess.STDOUT,
            )
            deadline = time.monotonic() + 360.0
            while time.monotonic() < deadline:
                if fast_proc.poll() is not None:
                    break
                try:
                    with urllib.request.urlopen(f"{fv_url}/health", timeout=1.0) as resp:
                        if resp.status == 200:
                            manifest["rgbd_visual_explore_fast_vision_url"] = fv_url
                            break
                except Exception:
                    time.sleep(0.3)
            if "rgbd_visual_explore_fast_vision_url" not in manifest:
                fast_log_fh.flush()
                tail = "\n".join(fv_log_path.read_text(encoding="utf-8", errors="replace").splitlines()[-20:])
                raise RuntimeError(f"fast_vision_server failed to start (rc={fast_proc.poll()}): {tail}")

        native._write_json(path, manifest)
        try:
            plan = compile_run_plan(
                "nav", "sim", robot="doso/thunder_v4", local_planner="scan", env_config={"backend": "mujoco"}
            )
        except ValueError as exc:
            err_msg = str(exc)
            if "direct process artifact does not exist" not in err_msg and "invalid route contract" not in err_msg:
                raise
            robot_cfg = yaml.safe_load(
                (native.ROOT / "config/robots/doso/thunder_v4/robot.yaml").read_text(encoding="utf-8")
            ) or {}
            geom = dict(robot_cfg.get("geometry") or {})
            pkg_cfg = yaml.safe_load(
                (native.ROOT / "sim/packages/robots/doso/thunder_v4/robot.package.yaml").read_text(encoding="utf-8")
            ) or {}
            nav_geom = dict(pkg_cfg.get("navigation_geometry") or {})
            manifest["collision_geometry"] = {
                "vehicle_length_m": geom.get("vehicle_length", 1.0),
                "vehicle_width_m": geom.get("vehicle_width", 0.6),
                "collision_hard_margin_m": geom.get("collision_hard_margin", 0.05),
                "collision_cylinder_radius_m": nav_geom.get(
                    "collision_cylinder_radius_m", geom.get("collision_cylinder_radius", 0.34)
                ),
                "collision_cylinder_offset_m": nav_geom.get(
                    "collision_cylinder_offset_m", geom.get("collision_cylinder_offset", 0.23)
                ),
                "collision_clearance_below_m": nav_geom.get(
                    "collision_clearance_below_m", geom.get("collision_clearance_below", 0.05)
                ),
                "collision_clearance_above_m": nav_geom.get(
                    "collision_clearance_above_m", geom.get("collision_clearance_above", 0.35)
                ),
            }
            native._write_json(path, manifest)
            plan = None

        prev_vfx = os.environ.get("LINGTU_EXPLORE_VISUAL_FX")
        prev_noise = os.environ.get("LINGTU_EXPLORE_DEPTH_NOISE")
        prev_nav_lib = os.environ.get("LINGTU_NAV_CLIENT_LIB")
        prev_instrs = os.environ.get("LINGTU_EXPLORE_INSTRUCTIONS")
        prev_presets = os.environ.get("LINGTU_EXPLORE_TARGET_PRESETS")
        prev_dur = os.environ.get("LINGTU_EXPLORE_DURATION_S")
        prev_per_goal = os.environ.get("LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S")
        os.environ["LINGTU_EXPLORE_VISUAL_FX"] = "1" if args.visual_fx else "0"
        os.environ["LINGTU_EXPLORE_DEPTH_NOISE"] = depth_noise
        os.environ["LINGTU_EXPLORE_DURATION_S"] = str(float(args.duration_s))
        if args.per_goal_timeout_s is not None and float(args.per_goal_timeout_s) > 0.0:
            os.environ["LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S"] = str(float(args.per_goal_timeout_s))
        else:
            os.environ.pop("LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S", None)
        if instructions_list:
            os.environ["LINGTU_EXPLORE_INSTRUCTIONS"] = json.dumps(instructions_list, ensure_ascii=False)
        else:
            os.environ.pop("LINGTU_EXPLORE_INSTRUCTIONS", None)
        if presets_list:
            os.environ["LINGTU_EXPLORE_TARGET_PRESETS"] = json.dumps(presets_list, ensure_ascii=False)
        else:
            os.environ.pop("LINGTU_EXPLORE_TARGET_PRESETS", None)
        if not prev_nav_lib:
            discovered_nav_lib = _find_nav_client_lib()
            if discovered_nav_lib is not None:
                os.environ["LINGTU_NAV_CLIENT_LIB"] = str(discovered_nav_lib)
        try:
            report = native.run(
                argparse.Namespace(
                    manifest=str(path),
                    out_dir=str(out / "native"),
                    mode="motion",
                    build_helper=False,
                    prepare_assets=False,
                    preflight_only=bool(args.preflight_only),
                    domain_id=227,
                    validated_run_plan=plan,
                    run_plan_verified=False,
                    record_video=bool(args.record_video),
                    video_width=1280,
                    video_height=720,
                    video_fps=4 if (is_campus or is_office) else 8,
                    video_lidar_points=480,
                )
            )
        finally:
            if prev_vfx is None:
                os.environ.pop("LINGTU_EXPLORE_VISUAL_FX", None)
            else:
                os.environ["LINGTU_EXPLORE_VISUAL_FX"] = prev_vfx
            if prev_noise is None:
                os.environ.pop("LINGTU_EXPLORE_DEPTH_NOISE", None)
            else:
                os.environ["LINGTU_EXPLORE_DEPTH_NOISE"] = prev_noise
            if prev_nav_lib is None:
                os.environ.pop("LINGTU_NAV_CLIENT_LIB", None)
            else:
                os.environ["LINGTU_NAV_CLIENT_LIB"] = prev_nav_lib
            if prev_instrs is None:
                os.environ.pop("LINGTU_EXPLORE_INSTRUCTIONS", None)
            else:
                os.environ["LINGTU_EXPLORE_INSTRUCTIONS"] = prev_instrs
            if prev_presets is None:
                os.environ.pop("LINGTU_EXPLORE_TARGET_PRESETS", None)
            else:
                os.environ["LINGTU_EXPLORE_TARGET_PRESETS"] = prev_presets
            if prev_dur is None:
                os.environ.pop("LINGTU_EXPLORE_DURATION_S", None)
            else:
                os.environ["LINGTU_EXPLORE_DURATION_S"] = prev_dur
            if prev_per_goal is None:
                os.environ.pop("LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S", None)
            else:
                os.environ["LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S"] = prev_per_goal
    finally:
        if fast_proc is not None and fast_proc.poll() is None:
            fast_proc.terminate()
            try:
                fast_proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                fast_proc.kill()
        if fast_log_fh is not None:
            fast_log_fh.close()
    if args.preflight_only:
        print(json.dumps({"ok": bool(report["ok"]), "preflight": report.get("preflight"), "blockers": report.get("blockers", [])}, indent=2, ensure_ascii=False))
        return 0 if report["ok"] else 1
    phase_dir = out / "native" / "motion"
    phase = report.get("phases", {}).get("motion", {})
    explore_eval = assess(
        phase_dir,
        target_preset=eff_target_preset,
        world_preset=args.world_preset,
        target_presets=presets_list,
    )
    storyboard = _build_storyboard(phase_dir, out / "visual-explore-storyboard.png")
    result = {
        "ok": bool(report["ok"] and explore_eval["ok"]),
        "depth_noise": depth_noise,
        "visual_fx": bool(args.visual_fx),
        "discovered_targets": explore_eval.get("discovered_targets", []),
        "explore_timeline": explore_eval.get("explore_timeline", []),
        "memory_diagnostics": explore_eval.get("memory_diagnostics", {}),
        "goat_goals": explore_eval.get("goat_goals", []),
        "exploration": explore_eval,
        "storyboard_path": storyboard,
        "native_blockers": report.get("blockers", []),
        "terminal_stop": phase.get("terminal_driver_stop"),
        "contacts": (phase.get("sensor_report") or {}).get("entity_contacts"),
    }
    native._write_json(out / "summary.json", result)
    if args.render_cycles:
        cycles_info = _run_cycles_explore_pipeline(
            out,
            samples=int(args.cycles_samples),
            fps=int(args.cycles_fps),
            cycles_mode=str(args.cycles_mode),
            blender_bin=str(args.blender_bin or ""),
            r35_rig=str(args.r35_rig or ""),
        )
        result["cycles"] = cycles_info
        native._write_json(out / "summary.json", result)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
