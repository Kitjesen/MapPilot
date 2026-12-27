"""Run a long RGB-D pedestrian follow in the industrial park."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np
from sim.scripts.mujoco import native_navigation_acceptance as native
from sim.scripts.mujoco.rgbd_depth_noise import DEPTH_NOISE_PROFILES

from lingtu.assembly.compile_plan import compile_run_plan


def assess(
    phase_dir,
    minimum_travel=25,
    *,
    require_visibility=True,
    auto_switch_mode=False,
    lost_search_probe=False,
):
    rows = [json.loads(line) for line in (phase_dir / "motion.jsonl").read_text().splitlines()]
    rows = [r for r in rows if r["driving"] and r.get("mocap_pose")]
    visual = json.loads((phase_dir / "rgbd-follow-report.json").read_text())
    nav_status = {}
    for candidate in ("nav_status.json", "nav.status.json"):
        nav_status_path = phase_dir / candidate
        if nav_status_path.is_file():
            nav_status = json.loads(nav_status_path.read_text(encoding="utf-8"))
            break
    distances = [math.dist([r["x"], r["y"]], r["mocap_pose"]["position_m"][:2]) for r in rows]
    travel = math.dist(rows[0]["mocap_pose"]["position_m"], rows[-1]["mocap_pose"]["position_m"])
    start_yaw = float(rows[0]["yaw"])
    yaw_deltas = [
        abs(math.atan2(math.sin(float(r["yaw"]) - start_yaw), math.cos(float(r["yaw"]) - start_yaw)))
        for r in rows
    ]
    max_yaw_sweep_rad = max(yaw_deltas) if yaw_deltas else 0.0
    observations = [json.loads(line) for line in (phase_dir / "rgbd-follow.jsonl").read_text().splitlines()]
    errors = []
    times = np.array([r["sim_time_s"] for r in rows])
    for obs in observations:
        if obs["event"] != "observation" or not obs["projected_targets"]:
            continue
        index = int(np.argmin(abs(times - obs["sim_time_s"])))
        if abs(times[index] - obs["sim_time_s"]) < 0.11:
            errors.append(math.dist(obs["projected_targets"][0][:2], rows[index]["mocap_pose"]["position_m"][:2]))
    blockers = []
    if travel < minimum_travel:
        blockers.append("person_travel_incomplete")
    if not distances or min(distances) < 1.0:
        blockers.append("person_clearance_below_1m")
    if not lost_search_probe and distances and max(distances) > 4:
        blockers.append("follow_separation_above_4m")
    if require_visibility and visual["visible_fraction"] < 0.95:
        blockers.append("visual_visibility_below_95pct")
    if not errors or np.percentile(errors, 95) > 0.4:
        blockers.append("rgbd_position_error_above_40cm")
    if auto_switch_mode:
        if not visual.get("auto_switched"):
            blockers.append("follow_auto_switch_not_triggered")
        if not visual.get("standby_restored"):
            blockers.append("follow_standby_not_restored")
    if lost_search_probe:
        if int(visual.get("lost_search_goals") or 0) < 1:
            blockers.append("lost_search_goal_not_triggered")
        if max_yaw_sweep_rad < 0.25:
            blockers.append("lost_search_yaw_sweep_below_threshold")
    else:
        if int(visual.get("continue_motion_goals") or 0) < 1:
            blockers.append("continue_motion_goal_not_used")
    nav_counters = nav_status.get("counters") or {}
    if nav_status.get("runtime") == "rust" and int(nav_counters.get("splines_planned") or 0) < 1:
        blockers.append("scan_bspline_not_used")
    return {
        "ok": not blockers,
        "blockers": blockers,
        "person_travel_m": travel,
        "distance_min_m": min(distances),
        "distance_median_m": float(np.median(distances)),
        "distance_p95_m": float(np.percentile(distances, 95)),
        "distance_max_m": max(distances),
        "max_yaw_sweep_rad": max_yaw_sweep_rad,
        "projection_xy_error_p95_m": float(np.percentile(errors, 95)) if errors else None,
        "nav_runtime": nav_status.get("runtime", "unknown"),
        "splines_planned": int(nav_counters.get("splines_planned") or 0),
        "local_map_occupied_cells": int(nav_status.get("local_map_occupied_cells") or 0),
        "dynamic_clusters": int(nav_status.get("dynamic_clusters") or 0),
        "predicted_volumes": int(nav_status.get("predicted_volumes") or 0),
        "visual": visual,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, required=True)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--goal-deadband-m", type=float, default=.25)
    parser.add_argument("--with-map", action="store_true", help="Run saved-map localization follow instead of mapless odometry follow")
    parser.add_argument("--no-auto-switch-mode", action="store_true", help="Start directly in autonomy instead of standby teleop_avoid -> confirm -> autonomy")
    parser.add_argument("--lost-search-probe", action="store_true", help="Walk the person out of camera FOV to verify bounded in-place yaw search")
    parser.add_argument("--engine", choices=("legacy", "trilock"), default="legacy", help="Select VisualServo engine: Python legacy or Rust TriLock")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default="orbbec_355", help="Inject realistic RGB-D depth degradation (none, orbbec_355, d435i, harsh)")
    args = parser.parse_args()
    out = args.out_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    manifest = native._load_manifest(native.ROOT / "config/acceptance/mujoco/rgbd_follow.json")
    manifest.pop("asset_builder", None)
    manifest["rgbd_follow_goal_deadband_m"] = args.goal_deadband_m
    manifest["mapless"] = not args.with_map
    manifest["rgbd_follow_auto_switch_mode"] = not args.no_auto_switch_mode
    manifest["rgbd_follow_lost_search_enabled"] = True
    manifest["rgbd_follow_engine"] = args.engine
    manifest["rgbd_follow_depth_noise"] = args.depth_noise
    manifest["map_dir"] = str(Path.home() / "data/lingtu/maps/industrial_park_tracking")
    if args.lost_search_probe:
        # Walk rapidly left out of the front camera's FOV so VisualServo triggers in-place yaw search.
        manifest["dynamic_obstacle"].update(end_xyz=[34.5, 6.5, 0], duration_s=5)
        manifest["phases"]["motion"]["duration_s"] = 30
        manifest["goal"] = [36.5, 6.5, 0.55, math.pi]
        manifest["thresholds"].update(
            min_motion_m=0.25,
            min_net_displacement_m=0.1,
            min_goal_distance_reduction_m=-5.0,
            max_goal_error_m=8.0,
        )
    elif args.smoke:
        manifest["dynamic_obstacle"].update(end_xyz=[41, 9.5, 0], duration_s=12)
        manifest["phases"]["motion"]["duration_s"] = 36
        manifest["goal"] = [41, 7.5, 0.55, math.pi / 2]
        manifest["thresholds"].update(min_motion_m=2, min_net_displacement_m=2, min_goal_distance_reduction_m=2)
    path = out / "navigation.json"
    native._write_json(path, manifest)
    try:
        plan = compile_run_plan(
            "nav", "sim", robot="doso/thunder_v4", local_planner="scan", env_config={"backend": "mujoco"}
        )
    except ValueError as exc:
        if "direct process artifact does not exist" not in str(exc):
            raise
        # rgbd_follow.json runs component navd/mapd/mujoco with truth odom, not slamd/lt_pgo.
        import yaml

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
    report = native.run(
        argparse.Namespace(
            manifest=str(path),
            out_dir=str(out / "native"),
            mode="motion",
            build_helper=False,
            prepare_assets=False,
            preflight_only=False,
            domain_id=226,
            validated_run_plan=plan,
            run_plan_verified=False,
            record_video=True,
            video_width=960,
            video_height=540,
            video_fps=4,
            video_lidar_points=400,
        )
    )
    phase = report.get("phases", {}).get("motion", {})
    try:
        following = assess(
            out / "native/motion",
            minimum_travel=2.9 if (args.smoke or args.lost_search_probe) else 26.4,
            require_visibility=not args.lost_search_probe,
            auto_switch_mode=not args.no_auto_switch_mode,
            lost_search_probe=args.lost_search_probe,
        )
    except (OSError, ValueError, IndexError, KeyError) as exc:
        following = {"ok": False, "blockers": [f"follow_evidence_missing:{exc}"]}
    result = {
        "ok": report["ok"] and following["ok"],
        "following": following,
        "native_blockers": report.get("blockers", []),
        "goal_metrics": phase.get("goal_metrics"),
        "terminal_stop": phase.get("terminal_driver_stop"),
        "contacts": (phase.get("sensor_report") or {}).get("entity_contacts"),
        "scope": manifest["acceptance_scope"],
    }
    native._write_json(out / "summary.json", result)
    print(json.dumps(result, indent=2))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
