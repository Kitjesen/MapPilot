"""Closed-loop MuJoCo acceptance runner for mapless VLM + Set-of-Mark frontier object search."""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import time
import urllib.request
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml
from sim.scripts.mujoco import native_navigation_acceptance as native
from sim.scripts.mujoco.rgbd_depth_noise import DEPTH_NOISE_PROFILES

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

ALL_TARGET_PRESETS = (*_TARGET_PRESETS, *_COMPOUND_PRESETS)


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
        for a, b in zip(eval_rows, eval_rows[1:])
    )
    return {
        "rooms_visited": visited,
        "rooms_visited_zh": [str(rooms[rid].get("label_zh") or rid) for rid in visited],
        "rooms_visited_count": len(visited),
        "rooms_total": len(rooms),
        "room_coverage_ratio": round(len(visited) / float(max(1, len(rooms))), 3),
        "path_length_m": round(path_m, 2),
    }


def assess(phase_dir: Path, *, target_preset: str = "orange_container", world_preset: str = "") -> dict:
    report = json.loads((phase_dir / "rgbd-explore-report.json").read_text(encoding="utf-8"))
    rows = [json.loads(line) for line in (phase_dir / "motion.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    driving = [r for r in rows if r.get("driving")]
    eval_rows = driving or rows

    final_row = eval_rows[-1]
    fx, fy = float(final_row["x"]), float(final_row["y"])
    agent_mode = bool(report.get("agent_mode"))
    subgoal_names = _COMPOUND_PRESETS.get(target_preset)
    subgoal_results: list[dict[str, Any]] = []

    if subgoal_names is not None:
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
            verified = idx < len(checkpoints)
            if verified:
                cx, cy = float(checkpoints[idx]["x"]), float(checkpoints[idx]["y"])
                dist_m, obj_name = _nearest_surface_dist(cx, cy, aabbs)
                pt = [round(cx, 3), round(cy, 3)]
            elif idx == len(subgoal_names) - 1:
                dist_m, obj_name = final_surf_dist, final_name
                pt = [round(fx, 3), round(fy, 3)]
            else:
                dist_m, obj_name = math.inf, ""
                pt = []
            subgoal_results.append({
                "index": idx,
                "preset": sub_name,
                "nearest_target_name": obj_name,
                "checkpoint_xy": pt,
                "surface_dist_m": round(dist_m, 3) if math.isfinite(dist_m) else None,
                "verified": verified,
                "ok": bool(verified and dist_m <= 3.5),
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
        "min_distance_to_target_surface_m": round(min_surf_dist, 3),
        "final_distance_to_target_surface_m": round(final_surf_dist, 3),
        "robot_final_xy": [round(fx, 3), round(fy, 3)],
        **report,
    }
    if subgoal_results:
        out["subgoals"] = subgoal_results
    if world_preset == "office_floor_3000m2":
        out["office_exploration"] = _office_room_metrics(eval_rows)
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument(
        "--world-preset",
        choices=("industrial_park", "factory_workshop", "factory_workshop_v3", "office_floor_3000m2"),
        default="industrial_park",
    )
    parser.add_argument("--instruction", default="找到橙色集装箱")
    parser.add_argument("--target-preset", choices=ALL_TARGET_PRESETS, default="orange_container")
    parser.add_argument("--map-dir", default="")
    parser.add_argument("--use-saved-map", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--preflight-only", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--vlm-backend", default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default="none")
    parser.add_argument("--start", default="", help="Initial pose x,y,z,yaw in world frame.")
    parser.add_argument("--duration-s", type=float, default=180.0)
    parser.add_argument("--max-speed", type=float, default=0.90)
    parser.add_argument("--recheck-s", type=float, default=4.5)
    parser.add_argument("--streaming", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--agent-mode", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--agent-max-steps", type=int, default=14)
    parser.add_argument("--approach-distance", type=float, default=2.2)
    parser.add_argument("--record-video", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--fast-vision", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fast-vision-python", default=r"C:\Users\99563\miniconda3\python.exe")
    parser.add_argument("--fast-vision-port", type=int, default=18765)
    parser.add_argument("--vla-policy-url", default="")
    args = parser.parse_args()

    is_campus = args.world_preset in {"factory_workshop", "factory_workshop_v3"}
    is_office = args.world_preset == "office_floor_3000m2"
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
    manifest["rgbd_visual_explore_instruction"] = args.instruction
    manifest["rgbd_visual_explore_vlm_backend"] = args.vlm_backend
    if vlm_model:
        manifest["rgbd_visual_explore_vlm_model"] = vlm_model
    manifest["rgbd_visual_explore_streaming"] = bool(args.streaming)
    manifest["rgbd_visual_explore_recheck_s"] = float(args.recheck_s)
    manifest["rgbd_visual_explore_agent_mode"] = bool(args.agent_mode)
    manifest["rgbd_visual_explore_agent_max_steps"] = int(args.agent_max_steps)
    manifest["rgbd_visual_explore_approach_distance"] = float(args.approach_distance)
    if args.vla_policy_url:
        manifest["rgbd_visual_explore_vla_policy_url"] = args.vla_policy_url
    manifest["rgbd_follow_depth_noise"] = args.depth_noise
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
            deadline = time.monotonic() + 180.0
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
            manifest["collision_geometry"] = {
                "vehicle_length": geom.get("vehicle_length", 1.0),
                "vehicle_width": geom.get("vehicle_width", 0.6),
                "collision_cylinder_radius": geom.get("collision_cylinder_radius", 0.32),
                "collision_cylinder_offset": geom.get("collision_cylinder_offset", 0.23),
                "collision_clearance_below": geom.get("collision_clearance_below", 0.05),
                "collision_clearance_above": geom.get("collision_clearance_above", 0.35),
            }
            native._write_json(path, manifest)
            plan = None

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
    explore_eval = assess(phase_dir, target_preset=args.target_preset, world_preset=args.world_preset)
    storyboard = _build_storyboard(phase_dir, out / "visual-explore-storyboard.png")
    result = {
        "ok": bool(report["ok"] and explore_eval["ok"]),
        "exploration": explore_eval,
        "storyboard_path": storyboard,
        "native_blockers": report.get("blockers", []),
        "terminal_stop": phase.get("terminal_driver_stop"),
        "contacts": (phase.get("sensor_report") or {}).get("entity_contacts"),
    }
    native._write_json(out / "summary.json", result)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
