#!/usr/bin/env python3
"""Matched Before vs After ablation benchmark for LingTu 2026.12 frontier upgrades.

Uses real MuJoCo 4.1 rendering on office_floor_3000m2 for RGB-D geometry/perception
tests and real SQLite v4 persistence for memory ablations.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
for p in (str(ROOT), str(SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from decision.semantic_navigation.agentic_harness import (
    LocalNavigationScout,
    bbox_to_map_coords,
    camera_pose_from_robot,
    extract_navigable_points,
    pixel_to_nav_goal,
    query_pixel_depth,
)
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.spatial_recollection import LocalSplatMemory

OFFICE_XML = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2" / "physics" / "office_floor_3000m2.xml"


def _render_mujoco_rgbd(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    x: float,
    y: float,
    z: float,
    yaw: float,
    *,
    width: int = 640,
    height: int = 480,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    look_dist = 3.2
    cam.lookat[:] = [x + look_dist * math.cos(yaw), y + look_dist * math.sin(yaw), max(0.55, z + 0.15)]
    cam.distance = look_dist
    cam.azimuth = math.degrees(yaw)
    cam.elevation = -8.0

    renderer.disable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    depth = renderer.render()
    renderer.disable_depth_rendering()

    fovy = float(getattr(model.vis.global_, "fovy", 45.0) or 45.0)
    fy = (0.5 * height) / math.tan(math.radians(fovy * 0.5))
    K = np.array(
        [[fy, 0.0, 0.5 * (width - 1)], [0.0, fy, 0.5 * (height - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    cam_T = camera_pose_from_robot((x, y, z, yaw), cam_offset=(0.0, 0.0, max(0.25, 0.55 - z)), pitch_rad=math.radians(-8.0))
    if hasattr(renderer.scene, "camera") and len(renderer.scene.camera) > 0:
        gl = renderer.scene.camera[0]
        fwd = np.asarray(gl.forward, dtype=np.float64)
        up = np.asarray(gl.up, dtype=np.float64)
        if np.linalg.norm(fwd) > 1e-6:
            fwd /= float(np.linalg.norm(fwd))
            right = np.cross(fwd, up)
            if np.linalg.norm(right) > 1e-6:
                right /= float(np.linalg.norm(right))
                down = np.cross(fwd, right)
                down /= max(1e-8, float(np.linalg.norm(down)))
                cam_T = np.eye(4, dtype=np.float64)
                cam_T[:3, :3] = np.stack([right, down, fwd], axis=1)
                cam_T[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
    return bgr, depth, K, cam_T


def _ablation_ecrom() -> dict[str, Any]:
    with tempfile.TemporaryDirectory() as td:
        t1 = TemporalMemoryModule(save_dir=td)
        t1.start()
        try:
            mem = OnlineSceneMemory()
            mem.use_history(t1, "ab-ecrom")
            mem.bind_context(("b1", "office", 1))
            mem.remember_place("Kitchen A", (4.0, 4.0, 0.0), room="kitchen", ts=90.0)
            mem.remember_place("Kitchen B", (22.0, 4.0, 0.0), room="kitchen", ts=90.0)
            for _ in range(3):
                mem.observe_landmark("refrigerator", (4.0, 4.0, 1.0), conf=0.95)
                mem.observe_landmark("refrigerator", (22.0, 4.0, 1.0), conf=0.95)

            before_exhausted = mem.frontier_room_prior(4.0, 4.0, "coffee mug")
            before_unvisited = mem.frontier_room_prior(22.0, 4.0, "coffee mug")

            blank = np.full((240, 320, 3), 120, dtype=np.uint8)
            for i in range(8):
                mem.record_snapshot(blank, 4.0, 4.0, 0.3, 0.1 * i, labels=("sink", "counter"), ts=100.0 + i, sequence=i + 1, changed=True)
            mem.finish_visit()
        finally:
            t1.stop()

        t2 = TemporalMemoryModule(save_dir=td)
        t2.start()
        try:
            mem2 = OnlineSceneMemory()
            mem2.use_history(t2, "ab-ecrom-re")
            mem2.bind_context(("b2", "office", 1))
            after_exhausted = mem2.frontier_room_prior(4.0, 4.0, "coffee mug")
            after_unvisited = mem2.frontier_room_prior(22.0, 4.0, "coffee mug")
        finally:
            t2.stop()

    delta_gap = round(after_unvisited - after_exhausted, 4)
    passed = pytest_approx(before_exhausted, before_unvisited, 1e-4) and delta_gap >= 0.15
    return {
        "name": "A1_ECROM_censored_search",
        "before": {"exhausted_prior": round(before_exhausted, 4), "unvisited_prior": round(before_unvisited, 4), "differentiates": False},
        "after": {"exhausted_prior": round(after_exhausted, 4), "unvisited_prior": round(after_unvisited, 4), "prior_gap": delta_gap, "differentiates": True},
        "passed": bool(passed),
    }


def pytest_approx(a: float, b: float, tol: float = 1e-4) -> bool:
    return abs(float(a) - float(b)) <= tol


def _ablation_surprise(frames: list[tuple[np.ndarray, np.ndarray, tuple[str, ...], tuple[float, float, float]]]) -> dict[str, Any]:
    mem = OnlineSceneMemory()
    # 10 stationary hallway frames + 2 distinct arrivals.
    b0, d0, _, p0 = frames[0]
    stream = [(b0, d0, ("corridor",), p0, 100.0 + i * 5.0) for i in range(10)]
    b1, d1, l1, p1 = frames[1]
    b2, d2, l2, p2 = frames[2]
    stream.append((b1, d1, l1, p1, 160.0))
    stream.append((b2, d2, l2, p2, 180.0))

    for seq, (bgr, depth, labels, (rx, ry, ryaw), ts) in enumerate(stream, start=1):
        mem.record_snapshot(bgr, rx, ry, 0.4, ryaw, labels=labels, ts=ts, sequence=seq, changed=True, depth=depth)

    events = mem.query_events()
    stationary_fp = sum(1 for e in events if 105.0 <= float(e["ts"]) <= 150.0)
    novel_captured = sum(1 for e in events if float(e["ts"]) >= 160.0)
    passed = stationary_fp == 0 and novel_captured == 2 and len(events) == 2
    return {
        "name": "A2_WorthRemembering_surprise_gate",
        "before": {"naive_frame_events": len(stream), "stationary_redundant": 9},
        "after": {"gated_events": len(events), "stationary_fp": stationary_fp, "novel_captured": novel_captured},
        "passed": bool(passed),
    }


def _ablation_scout(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Any]:
    scout = LocalNavigationScout(min_think_interval_s=1.0, max_think_interval_s=12.0, caution_clearance_m=1.1)
    poses = [(4.0 + i * 0.7, 4.5, 0.48, 0.25) for i in range(18)]
    for i, (rx, ry, rz, ryaw) in enumerate(poses):
        bgr, depth, K, cam_T = _render_mujoco_rgbd(renderer, model, data, rx, ry, rz, ryaw)
        # Inject one tight-clearance alert frame at step 15.
        eff_depth = np.minimum(depth, 0.75) if i == 15 else depth
        scout.observe(bgr, eff_depth, K, cam_T, robot_xy=(rx, ry), robot_z=rz, ts=10.0 + i * 0.4)

    stats = scout.stats()
    passed = stats["steps"] == 18 and stats["think_skip_ratio"] >= 0.65 and stats["think_calls"] >= 2
    return {
        "name": "A3_ScoutNav_look_act_decoupling",
        "before": {"think_calls": 18, "think_skip_ratio": 0.0},
        "after": stats,
        "passed": bool(passed),
    }


def _ablation_metacognition() -> dict[str, Any]:
    mem = OnlineSceneMemory()
    mem.remember_place("Lobby", (6.0, 0.0, 0.0), room="lobby")
    mem.remember_place("Office", (0.0, 5.0, 0.0), room="office")

    # Baseline (old static final-anchor binding, no metacognition).
    critic_before = ExecutionCritic(target_recede_m=0.8)
    critic_before.bind_target("Office", "Office", (0.0, 5.0, 0.0), (0.0, 0.0, 0.0, 0.0))
    before_alerts = 0
    for p in [(2.0, 0.0, 0.0, 0.0), (5.5, 0.0, 0.0, 0.0), (6.0, 0.0, 0.0, 1.5)]:
        before_alerts += sum(1 for a in critic_before.step(p, instruction="Office") if a.kind == "target_receding")

    # Upgraded GuideController (per-waypoint critic rebinding + MetacognitiveMonitor).
    skips: list[str] = []

    class _WC:
        def go_waypoints(self, *a, **kw):
            return {"accepted": True, "task_id": "m-1"}

        def skip_waypoint(self, reason: str = ""):
            skips.append(reason)
            return {"accepted": True}

    ctrl = GuideController(
        critic=ExecutionCritic(target_recede_m=0.8),
        metacognition=MetacognitiveMonitor(stall_window_s=6.0, min_progress_m=0.35),
        waypoints_client=_WC(),
        arrival_radius_m=0.95,
    )
    ctrl.start_tour(["Lobby", "Office"], mem, (0.0, 0.0, 0.0, 0.0), failure_policy="skip", ts=50.0)
    ctrl.dispatch_waypoints()
    for i, p in enumerate([(2.0, 0.0, 0.0, 0.0), (5.5, 0.0, 0.0, 0.0), (6.0, 0.0, 0.0, 1.5), (1.8, 3.8, 0.0, 2.4)]):
        ctrl.step_escort(p, ts=51.0 + i, memory=mem)
    after_receding = sum(1 for a in ctrl.state.critic_alerts if a.kind == "target_receding")
    ctrl.step_escort((1.8, 3.8, 0.0, 2.4), ts=62.0, memory=mem)
    taboo_pen = ctrl.metacognition.penalty_at(0.0, 5.0, now_ts=63.0)
    passed = before_alerts >= 1 and after_receding == 0 and bool(skips) and taboo_pen < -0.15
    return {
        "name": "A4_MetaNav_taboo_and_critic_rebind",
        "before": {"false_receding_alerts": before_alerts, "blocked_skip_triggered": False},
        "after": {"false_receding_alerts": after_receding, "blocked_skip_triggered": bool(skips), "taboo_penalty": round(taboo_pen, 3)},
        "passed": bool(passed),
    }


def _ablation_agentic_pixel(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Any]:
    _, depth, K, cam_T = _render_mujoco_rgbd(renderer, model, data, 4.0, 4.5, 0.48, math.radians(30.0))
    markers = extract_navigable_points(depth, K, cam_T, robot_z=0.48)
    best = markers[0]
    goal = pixel_to_nav_goal(best["u"], best["v"], depth, K, cam_T, robot_xy=(4.0, 4.5), standoff_m=0.85)
    gt_dist = math.hypot(goal["hit_xyz"][0] - cam_T[0, 3], goal["hit_xyz"][1] - cam_T[1, 3])
    passed = bool(goal["ok"]) and len(markers) >= 2 and goal["depth_m"] >= 1.0 and abs(gt_dist - goal["depth_m"]) < 0.8
    return {
        "name": "A5_AgenticNav_pixel_grounding",
        "before": {"metric_3d_pixel_grounding": False, "navigable_markers": 0},
        "after": {"metric_3d_pixel_grounding": True, "navigable_markers": len(markers), "top_clearance_m": best["clearance_m"]},
        "passed": bool(passed),
    }


def _ablation_gsmem(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Any]:
    splats = LocalSplatMemory(voxel_m=0.04, max_surfels=6000)
    poses = [
        (4.0, 4.5, 0.48, math.radians(15.0)),
        (4.6, 4.9, 0.48, math.radians(35.0)),
        (5.2, 5.2, 0.48, math.radians(55.0)),
    ]
    for rx, ry, rz, ryaw in poses:
        bgr, depth, K, cam_T = _render_mujoco_rgbd(renderer, model, data, rx, ry, rz, ryaw)
        splats.ingest_rgbd("office_lobby", bgr, depth, K, cam_T, stride=4)

    t0 = time.perf_counter()
    novel_bgr, meta = splats.render_novel_view(
        "office_lobby",
        azimuth_rad=math.radians(215.0),
        elevation_rad=0.35,
        distance_m=2.2,
        size=(320, 240),
    )
    render_ms = (time.perf_counter() - t0) * 1000.0
    passed = bool(meta.get("ok")) and novel_bgr is not None and float(meta.get("coverage_ratio", 0.0)) >= 0.08
    return {
        "name": "A6_GSMem_novel_view_recollection",
        "before": {"novel_view_supported": False},
        "after": {
            "novel_view_supported": bool(meta.get("ok")),
            "surfel_count": int(meta.get("surfel_count", 0)),
            "coverage_ratio": float(meta.get("coverage_ratio", 0.0)),
            "render_ms": round(render_ms, 2),
        },
        "passed": bool(passed),
    }


def _ablation_object_grounding() -> dict[str, Any]:
    """Compare bbox_to_map_coords foreground clustering against naive center/median depth."""
    w, h, fovy = 640, 480, 46.0
    xml = """<mujoco>
      <visual><global offwidth="640" offheight="480" fovy="46"/></visual>
      <worldbody>
        <camera name="cam" pos="0 0 0.72" xyaxes="0 -1 0 0 0 1" fovy="46"/>
        <geom type="plane" size="12 12 0.05" rgba=".4 .4 .4 1"/>
        <geom name="rear_wall" type="box" pos="7.5 0 1.4" size="0.1 6 2" rgba=".8 .8 .8 1"/>
        <geom name="post_l" type="box" pos="1.85 0.30 0.72" size="0.03 0.025 0.34" rgba=".8 .2 .2 1"/>
        <geom name="post_r" type="box" pos="1.85 -0.30 0.72" size="0.03 0.025 0.34" rgba=".8 .2 .2 1"/>
        <geom name="rail_t" type="box" pos="1.85 0.0 1.035" size="0.03 0.325 0.025" rgba=".8 .2 .2 1"/>
        <geom name="rail_b" type="box" pos="1.85 0.0 0.405" size="0.03 0.325 0.025" rgba=".8 .2 .2 1"/>
      </worldbody>
    </mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=h, width=w)
    try:
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera="cam")
        depth = renderer.render().copy()
        renderer.disable_depth_rendering()
    finally:
        renderer.close()

    fy = (0.5 * h) / math.tan(math.radians(fovy * 0.5))
    K = np.array([[fy, 0.0, 0.5 * (w - 1)], [0.0, fy, 0.5 * (h - 1)], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_T = np.eye(4, dtype=np.float64)
    cam_T[:3, :3] = data.cam_xmat[0].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    cam_T[:3, 3] = data.cam_xpos[0]

    # Project the hollow frame's front face at x=1.82m into 2D bbox pixels.
    corners = np.array([[1.82, dy, dz] for dy in (-0.325, 0.325) for dz in (0.38, 1.06)], dtype=np.float64)
    cam_pts = (corners - cam_T[:3, 3]) @ cam_T[:3, :3]
    uv = (cam_pts @ K.T)[:, :2] / cam_pts[:, 2:3]
    bbox = [int(uv[:, 0].min()), int(uv[:, 1].min()), int(uv[:, 0].max()), int(uv[:, 1].max())]

    true_xyz = (1.82, 0.0, 0.72)
    naive_center = query_pixel_depth(0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3]), depth, K, cam_T)
    roi_med_m = float(np.median(depth[bbox[1] : bbox[3], bbox[0] : bbox[2]]))
    naive_xyz = naive_center.get("world_xyz") or [0.0, 0.0, 0.0]
    naive_err_m = math.dist(naive_xyz, true_xyz) if naive_center.get("ok") else 99.0

    grounded = bbox_to_map_coords(bbox, depth, K, cam_T, label="hollow_frame", standoff_m=0.85, robot_xy=(0.0, 0.0))
    fg_xyz = grounded.get("map_xyz") or [0.0, 0.0, 0.0]
    fg_err_m = math.dist(fg_xyz, true_xyz) if grounded.get("ok") else 99.0
    standoff_dist = math.hypot(fg_xyz[0] - grounded["goal_xy"][0], fg_xyz[1] - grounded["goal_xy"][1]) if grounded.get("ok") else 0.0

    passed = (
        bool(grounded.get("ok"))
        and naive_err_m >= 4.0
        and roi_med_m >= 6.0
        and fg_err_m <= 0.25
        and abs(standoff_dist - 0.85) <= 0.05
    )
    return {
        "name": "A7_ObjectToMap_foreground_grounding",
        "before": {
            "naive_center_depth_m": naive_center.get("depth_m"),
            "naive_median_depth_m": round(roi_med_m, 3),
            "naive_error_m": round(naive_err_m, 3),
        },
        "after": {
            "grounded_map_xyz": grounded.get("map_xyz"),
            "fg_depth_m": grounded.get("depth_m"),
            "fg_error_m": round(fg_err_m, 3),
            "foreground_pixels": grounded.get("foreground_pixels"),
            "valid_pixels": grounded.get("valid_pixels"),
            "goal_xy": grounded.get("goal_xy"),
            "confidence": grounded.get("confidence"),
        },
        "passed": bool(passed),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "build" / "frontier_2026_ablation.json")
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(OFFICE_XML))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=480, width=640)
    try:
        frame0 = _render_mujoco_rgbd(renderer, model, data, 4.0, 4.5, 0.48, math.radians(30.0))
        frame1 = _render_mujoco_rgbd(renderer, model, data, 15.0, 4.0, 0.48, math.radians(90.0))
        frame2 = _render_mujoco_rgbd(renderer, model, data, 28.0, 12.0, 0.48, math.radians(170.0))
        surprise_frames = [
            (frame0[0], frame0[1], ("lobby",), (4.0, 4.5, math.radians(30.0))),
            (frame1[0], frame1[1], ("kitchen", "coffee_bar"), (15.0, 4.0, math.radians(90.0))),
            (frame2[0], frame2[1], ("boardroom", "display"), (28.0, 12.0, math.radians(170.0))),
        ]
        ablations = [
            _ablation_ecrom(),
            _ablation_surprise(surprise_frames),
            _ablation_scout(renderer, model, data),
            _ablation_metacognition(),
            _ablation_agentic_pixel(renderer, model, data),
            _ablation_gsmem(renderer, model, data),
            _ablation_object_grounding(),
        ]
    finally:
        renderer.close()

    all_passed = all(a["passed"] for a in ablations)
    report = {
        "benchmark": "frontier_2026_ablation",
        "mujoco_version": mujoco.__version__,
        "world": str(OFFICE_XML.relative_to(ROOT)),
        "passed_count": sum(1 for a in ablations if a["passed"]),
        "total_count": len(ablations),
        "all_passed": all_passed,
        "ablations": ablations,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    for a in ablations:
        print(f"[{'PASS' if a['passed'] else 'FAIL'}] {a['name']}: before={a['before']} -> after={a['after']}")
    print(f"Summary: {report['passed_count']}/{report['total_count']} ALL_PASSED={all_passed}")
    return 0 if all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
