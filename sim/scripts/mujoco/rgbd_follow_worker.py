"""RGB-D person-follow worker driving MuJoCo rendering against legacy or Rust TriLock."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco.rgbd_depth_noise import (
    DEPTH_NOISE_PROFILES,
    apply_depth_degradation,
    colorize_depth_with_holes,
)
from sim.scripts.mujoco.rgbd_follow_controllers import (
    FollowController,
    TrilockFollowController,
    run_nav_command,
)
from sim.scripts.mujoco.rgbd_follow_detectors import (
    FixturePersonPixelDetector,
    OnnxDinoEncoder,
    OnnxYoloPersonDetector,
    _ort_providers,
)
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform

import mujoco
from kernels.perception.vision_core.loader import load_vision_core
from perception.backends import DetectorSpec, RgbdObservationSource, create_observation_source
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat

__all__ = [
    "FixturePersonPixelDetector",
    "FollowController",
    "OnnxDinoEncoder",
    "OnnxYoloPersonDetector",
    "TrilockFollowController",
    "observe_frame",
    "restore_snapshot",
    "run",
    "run_nav_command",
]


def restore_snapshot(engine, row):
    """Restore physics for rendering only; no actor coordinates leave this call."""
    engine._data.qpos[:] = row["qpos"]
    engine._data.qvel[:] = 0
    actor = row.get("mocap_pose")
    if actor:
        body = engine._model.body(actor["body_name"]).id
        engine._data.mocap_pos[engine._model.body_mocapid[body]] = actor["position_m"]
    engine._data.time = row["sim_time_s"]
    mujoco.mj_forward(engine._model, engine._data)


def observe_frame(source, frame, transform, stamp):
    h, w = frame.depth.shape
    fx, fy, cx, cy = frame.intrinsics
    color = Image(data=frame.rgb, format=ImageFormat.RGB, ts=stamp)
    observation = SimpleNamespace(
        color=color,
        depth=Image(data=frame.depth, format=ImageFormat.DEPTH_F32, ts=stamp),
        intrinsics=CameraIntrinsics(fx=fx, fy=fy, cx=cx, cy=cy, width=w, height=h),
        map_from_camera=transform,
    )
    return color, source.observe(observation, "person")


def _build_observation_source() -> RgbdObservationSource:
    source = create_observation_source(
        DetectorSpec(name="yoloe"),
        min_depth=0.3,
        max_depth=8.0,
        u16_depth_scale=0.001,
    )
    try:
        source.load()
        return source
    except ModuleNotFoundError as exc:
        env_onnx = os.environ.get("LINGTU_YOLO_ONNX", "").strip()
        build_dir = Path(__file__).resolve().parents[3] / "build"
        if env_onnx:
            onnx_path = Path(env_onnx)
        else:
            candidates = (
                ("yoloe-11s-seg.onnx", "yolo11n-seg.onnx", "yolov8n-seg.onnx", "yolov8n.onnx")
                if "CUDAExecutionProvider" in _ort_providers()
                else ("yolo11n-seg.onnx", "yolov8n-seg.onnx", "yoloe-11s-seg.onnx", "yolov8n.onnx")
            )
            onnx_path = next(
                (build_dir / name for name in candidates if (build_dir / name).is_file()),
                build_dir / "yolov8n.onnx",
            )
        if not onnx_path.is_file():
            raise RuntimeError(f"missing person detector backend ({exc}); {onnx_path} not found") from exc
        if load_vision_core() is None:
            raise RuntimeError("OnnxYoloPersonDetector requires built lingtu_vision_core") from exc
        if importlib.util.find_spec("onnxruntime") is None:
            raise RuntimeError("OnnxYoloPersonDetector requires onnxruntime") from exc
        onnx_source = RgbdObservationSource(
            OnnxYoloPersonDetector(onnx_path),
            min_depth=0.3,
            max_depth=8.0,
            u16_depth_scale=0.001,
        )
        onnx_source.load()
        return onnx_source


def run(args):
    root = Path(args.phase_dir)
    source = _build_observation_source()
    cam_cfg = CameraConfig(width=640, height=480)
    engine = MuJoCoEngine(
        robot_config=RobotConfig.default_thunder_v4(),
        camera_configs=[cam_cfg],
        drive_mode="kinematic",
    )
    log = (root / "rgbd-follow.jsonl").open("w", encoding="utf-8", buffering=1)
    controller_cls = TrilockFollowController if args.engine == "trilock" else FollowController
    controller_kwargs = {
        "goal_deadband_m": args.goal_deadband_m,
        "mapless": args.mapless,
        "auto_switch_mode": args.auto_switch_mode,
        "continue_motion": not args.no_continue_motion,
        "lost_search_enabled": not args.no_lost_search,
    }
    if controller_cls is TrilockFollowController and not getattr(args, "no_dino", False):
        env_dino = os.environ.get("LINGTU_DINO_ONNX", "").strip()
        dino_path = (
            Path(env_dino)
            if env_dino
            else Path(__file__).resolve().parents[3] / "build" / "dino_vits14.onnx"
        )
        if dino_path.is_file():
            controller_kwargs["dino_encoder"] = OnnxDinoEncoder(dino_path)
    controller = controller_cls(
        args.control_binary,
        args.domain_id,
        log,
        **controller_kwargs,
    )
    video = cv2.VideoWriter(
        str(root / "rgbd-camera.avi"),
        cv2.VideoWriter_fourcc(*"MJPG"),
        5,
        (cam_cfg.width * 2, cam_cfg.height),
    )
    samples = visible = pointcloud_samples = 0
    last_panel = None
    last_seen = time.monotonic()
    max_gap = 0.0
    error = ""
    reader = None
    pending = ""
    depth_noise = getattr(args, "depth_noise", "none")
    depth_valid_fractions = []
    pointcloud_points_counts: list[int] = []
    detector_name = getattr(getattr(source, "_detector", None), "name", source.name)
    try:
        engine.load(args.world)
        engine.reset()
        camera_id = engine._cameras["front_camera"].cam_id
        deadline = time.monotonic() + args.timeout_s
        while time.monotonic() < deadline:
            if (root / "rgbd-follow.stop").exists():
                break
            if not (root / "rgbd-follow.ready").exists():
                time.sleep(0.05)
                continue
            if reader is None:
                if not (root / "motion.jsonl").exists():
                    time.sleep(0.05)
                    continue
                reader = (root / "motion.jsonl").open(encoding="utf-8")
            pending += reader.read()
            lines = pending.split("\n")
            pending = lines.pop()
            if not lines:
                if time.monotonic() - last_seen > 1:
                    controller.queue_cancel("rgbd_snapshot_stale")
                    controller.dispatch()
                time.sleep(0.04)
                continue
            row = json.loads(lines[-1])
            iter_started = time.monotonic()
            gap = time.monotonic() - last_seen
            max_gap = max(max_gap, gap) if samples else max_gap
            last_seen = time.monotonic()
            restore_snapshot(engine, row)
            frame = engine.get_camera_data()
            if depth_noise != "none":
                degraded_depth, dstats = apply_depth_degradation(
                    frame.depth, frame.rgb, depth_noise, seed=samples
                )
                depth_valid_fractions.append(dstats["valid_fraction"])
                frame_used = SimpleNamespace(
                    rgb=frame.rgb, depth=degraded_depth, intrinsics=frame.intrinsics
                )
            else:
                depth_valid_fractions.append(float(np.mean(frame.depth > 0.0)))
                frame_used = frame
            map_from_camera = camera_optical_transform(engine._data, camera_id)
            color, detections = observe_frame(source, frame_used, map_from_camera, row["t"])
            samples += 1
            visible += bool(detections)
            has_pc = any(len(item.points) > 0 for item in detections)
            pointcloud_samples += int(has_pc)
            for item in detections:
                if len(item.points) > 0:
                    pointcloud_points_counts.append(len(item.points))
            raw_bgr = cv2.cvtColor(frame_used.rgb, cv2.COLOR_RGB2BGR)
            annotated = raw_bgr.copy()
            cam_from_map = np.linalg.inv(map_from_camera) if has_pc else None
            fx_i, fy_i, cx_i, cy_i = frame.intrinsics
            ann_h, ann_w = annotated.shape[:2]
            for item in detections:
                x1, y1, x2, y2 = map(int, item.bbox_2d)
                has_item_pc = len(item.points) > 0
                box_color = (0, 255, 128) if has_item_pc else (0, 255, 255)
                cv2.rectangle(annotated, (x1, y1), (x2, y2), box_color, 2)
                if has_item_pc and cam_from_map is not None:
                    pts_cam = item.points @ cam_from_map[:3, :3].T + cam_from_map[:3, 3]
                    z_vals = pts_cam[:, 2]
                    valid_z = z_vals > 0.1
                    if np.any(valid_z):
                        us = np.rint(pts_cam[valid_z, 0] * fx_i / z_vals[valid_z] + cx_i).astype(np.int32)
                        vs = np.rint(pts_cam[valid_z, 1] * fy_i / z_vals[valid_z] + cy_i).astype(np.int32)
                        in_bounds = (us >= 0) & (us < ann_w) & (vs >= 0) & (vs < ann_h)
                        annotated[vs[in_bounds], us[in_bounds]] = (255, 220, 0)
            depth = colorize_depth_with_holes(frame_used.depth, max_range=8.0)
            panel = np.hstack([annotated, depth])
            cv2.putText(
                panel,
                f"RGB-D | t={row['sim_time_s']:.1f}s | detector={detector_name}",
                (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
            )
            video.write(panel)
            if samples == 1:
                cv2.imwrite(str(root / "rgbd-first.png"), panel)
                np.save(root / "rgbd-first-depth.npy", frame_used.depth)
            last_panel = panel
            if samples == 1 or samples % 5 == 0:
                cv2.imwrite(str(root / "rgbd-latest.png"), panel)
            projected = [item.position.tolist() for item in detections]
            log.write(
                json.dumps(
                    {
                        "event": "observation",
                        "sim_time_s": row["sim_time_s"],
                        "t": row["t"],
                        "robot": [row["x"], row["y"], row["z"]],
                        "projected_targets": projected,
                    }
                )
                + "\n"
            )
            if isinstance(controller, TrilockFollowController):
                controller.update(
                    row, color, detections, map_from_camera, raw_bgr, fx=float(frame.intrinsics[0])
                )
            else:
                controller.update(row, color, detections, map_from_camera, raw_bgr)
            remaining = 0.10 - (time.monotonic() - iter_started)
            if remaining > 0.0:
                time.sleep(remaining)
        else:
            error = "follow_worker_timeout"
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        extra_fields = controller.extra_report_fields()
        try:
            controller.close()
        except Exception as exc:
            error = error or f"follow_shutdown:{type(exc).__name__}:{exc}"
            raise
        finally:
            if reader:
                reader.close()
            if last_panel is not None:
                cv2.imwrite(str(root / "rgbd-latest.png"), last_panel)
            engine.close()
            source.close()
            video.release()
            log.close()
            report = {
                "samples": samples,
                "visible_samples": visible,
                "visible_fraction": visible / max(1, samples),
                "pointcloud_samples": pointcloud_samples,
                "pointcloud_fraction": pointcloud_samples / max(1, samples),
                "pointcloud_points_mean": (
                    float(np.mean(pointcloud_points_counts)) if pointcloud_points_counts else 0.0
                ),
                "goals": controller.goals,
                "accepted_goals": controller.accepted,
                "cancels": controller.cancels,
                "continue_motion_goals": controller.continue_motion_goals,
                "lost_search_goals": controller.lost_search_goals,
                "mapless": controller.mapless,
                "auto_switch_mode": controller.auto_switch_mode,
                "auto_switched": controller.auto_switched,
                "mode_switch_latency_s": controller.mode_switch_latency_s,
                "standby_restored": controller.standby_restored,
                "max_snapshot_gap_wall_s": max_gap,
                "error": error,
                "detector": detector_name,
                "depth_noise": depth_noise,
                "depth_valid_fraction_mean": float(np.mean(depth_valid_fractions)) if depth_valid_fractions else None,
                "goal_deadband_m": args.goal_deadband_m,
                **extra_fields,
            }
            (root / "rgbd-follow-report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--phase-dir", required=True)
    parser.add_argument("--control-binary", required=True)
    parser.add_argument("--domain-id", type=int, required=True)
    parser.add_argument("--timeout-s", type=float, default=450)
    parser.add_argument("--goal-deadband-m", type=float, default=.25)
    parser.add_argument("--mapless", action="store_true")
    parser.add_argument("--auto-switch-mode", action="store_true")
    parser.add_argument("--no-continue-motion", action="store_true")
    parser.add_argument("--no-lost-search", action="store_true")
    parser.add_argument("--no-dino", action="store_true")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default="none")
    parser.add_argument("--engine", choices=("legacy", "trilock"), default="legacy")
    run(parser.parse_args())
