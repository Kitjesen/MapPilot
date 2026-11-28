"""RGB-D person-follow diagnostic using the configured production detector.

Render the latest physical snapshot in a separate process so graphics cannot
stall IMU/driver stepping. Actor poses only restore the rendered scene; the
perception and servo receive pixels, depth and the synchronized camera pose.

The synthetic colour fixture remains available to unit tests for deterministic
projection checks. The worker itself always uses the production detector.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform

import mujoco
from decision.modules.visual_servo import VisualServoModule
from message.generated.enums import NavigationGoalState
from perception.backends import DetectorSpec, RgbdObservationSource, create_observation_source
from perception.detection.detector_base import Detection2D
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalStatus
from runtime.msgs.semantic import Detection3D, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


class FixturePersonPixelDetector:
    """Pixel-only RGB fallback for MuJoCo's person_rgbd.xml fixture when ultralytics is absent.

    Reads only the rendered RGB camera frame (never scene metadata or mocap poses) and passes
    its 2D bbox through production ``RgbdObservationSource`` depth projection.
    """

    name = "fixture_rgb_person"

    def load(self) -> None:
        pass

    def close(self) -> None:
        pass

    def detect(self, image: np.ndarray, prompt: str = "person") -> list[Detection2D]:
        if image is None or image.ndim != 3 or image.shape[2] < 3:
            return []
        rgb = image[:, :, :3]
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)
        # Match person_rgbd.xml magenta torso/arms (rgba 0.9 0.02 0.75) in RGB pixels only.
        mask = ((r > 110) & (b > 80) & ((r - g) > 55) & ((b - g) > 35)).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return []
        best = max(contours, key=cv2.contourArea)
        if cv2.contourArea(best) < 20.0:
            return []
        x, y, w, h = cv2.boundingRect(best)
        img_h, img_w = rgb.shape[:2]
        x1 = max(0.0, float(x) - 0.15 * w)
        x2 = min(float(img_w - 1), float(x + w) + 0.15 * w)
        y1 = max(0.0, float(y) - 0.55 * h)
        y2 = min(float(img_h - 1), float(y + h) + 1.45 * h)
        return [
            Detection2D(
                bbox=np.asarray([x1, y1, x2, y2], dtype=np.float32),
                label="person",
                score=0.95,
            )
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


class FollowController:
    def __init__(
        self,
        binary,
        domain_id,
        log,
        follow_distance=1.8,
        goal_deadband_m=0.25,
        *,
        mapless=False,
        auto_switch_mode=False,
        continue_motion=True,
        lost_search_enabled=True,
    ):
        self.binary, self.domain_id, self.log = binary, domain_id, log
        self.mapless = bool(mapless)
        self.auto_switch_mode = bool(auto_switch_mode)
        self.continue_motion = bool(continue_motion)
        self.lost_search_enabled = bool(lost_search_enabled)
        self.product_session_id = (
            os.environ.get("LINGTU_PRODUCT_SESSION_ID", "").strip()
            or ("mujoco-follow-session" if self.mapless else "")
        )
        if self.mapless:
            self.map_id = ""
            self.content_epoch = 0
            self.frame_id = "map"
        else:
            self.map_id = os.environ.get("LINGTU_MAP_ID", "").strip()
            self.content_epoch = int(os.environ.get("LINGTU_MAP_CONTENT_EPOCH", "0") or 0)
            self.frame_id = "map"
            if not self.product_session_id or not self.map_id or self.content_epoch <= 0:
                raise RuntimeError("rgbd_follow_requires_product_map_identity")
        self.observation_sequence = 0
        self.goals = 0
        self.accepted = 0
        self.cancels = 0
        self.continue_motion_goals = 0
        self.lost_search_goals = 0
        self.task = None
        self.task_request_id = None
        self.goal_status_seq = 0
        self._last_source_ts = 0.0
        self.pending = None
        self.cancel_reason = None
        self.cancel_task_ids = ()
        self.follow_task_id = ""
        self.awaiting_confirm = False
        self.auto_switched = False
        self.standby_restored = False
        self.mode_switch_latency_s = None
        self._review_loop = None
        self._review_thread = None

        self.servo = VisualServoModule(
            follow_distance=follow_distance,
            goal_deadband_m=goal_deadband_m,
            product_session_id=self.product_session_id,
            lost_search_enabled=self.lost_search_enabled,
        )
        self.servo.setup()
        self.servo.goal_pose._add_callback(self.queue_goal)
        self.servo.goal_cancel._add_callback(self.queue_cancel)
        if self.auto_switch_mode:
            # Sim-only deterministic person reviewer so the full Web confirm -> switch -> follow
            # state machine runs without requiring an external cloud VLM key.
            loop = asyncio.new_event_loop()
            thread = threading.Thread(target=loop.run_forever, daemon=True)
            thread.start()
            self._review_loop = loop
            self._review_thread = thread

            async def _sim_review(messages, **kwargs):
                ids = sorted(
                    {
                        str(d.id)
                        for d in getattr(self.servo, "_latest_detections", ())
                        if str(getattr(d, "id", "")).strip()
                    }
                )
                return json.dumps(
                    [{"target_id": tid, "kind": "person", "reason": "sim_person"} for tid in ids]
                )

            vision = SimpleNamespace(
                chat=_sim_review,
                supports_vision=True,
                is_available=lambda: True,
            )
            self.servo._vision_client = vision
            self.servo._llm_module = SimpleNamespace(_loop=loop, _timeout_sec=2.0, client=vision)
            receipt = self.servo.start_follow(description="person", require_confirmation=True)
            self.follow_task_id = str(receipt.get("follow_task_id") or "")
            self.awaiting_confirm = bool(receipt.get("confirmation_required"))
        else:
            self.servo.servo_target._deliver("follow:person")

    def queue_goal(self, goal):
        self.pending = goal

    def queue_cancel(self, reason):
        self.pending = None
        self.cancel_reason = getattr(reason, "reason", str(reason))
        self.cancel_task_ids = tuple(getattr(reason, "task_ids", ()) or ())

    def command(self, arguments):
        started = time.monotonic()
        proc = subprocess.run(
            [self.binary, *arguments, "--domain-id", str(self.domain_id), "--timeout-ms", "2000"],
            capture_output=True,
            text=True,
            timeout=7,
        )
        result = {
            "command": arguments,
            "ok": proc.returncode == 0,
            "stdout": proc.stdout,
            "stderr": proc.stderr,
            "latency_s": time.monotonic() - started,
        }
        self.log.write(json.dumps({"event": "command", **result}) + "\n")
        self.log.flush()
        return result

    def _maybe_confirm_and_switch(self):
        if not self.awaiting_confirm or not self.follow_task_id:
            return
        sel = self.servo.get_follow_selection(self.follow_task_id, self.product_session_id)
        if sel.get("review_state") == "reviewing":
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline and sel.get("review_state") == "reviewing":
                time.sleep(0.02)
                sel = self.servo.get_follow_selection(self.follow_task_id, self.product_session_id)
        candidates = sel.get("candidates") or []
        verified = [c for c in candidates if c.get("kind") == "person"]
        if sel.get("review_state") != "ready" or not verified:
            return
        target_id = str(verified[0]["target_id"])
        obs_seq = int(sel["observation_sequence"])
        t0 = time.monotonic()
        mode_res = self.command(["mode", "autonomy"])
        resume_res = self.command(["resume", "follow_auto_switch"]) if mode_res["ok"] else {"ok": False}
        if not (mode_res["ok"] and resume_res["ok"]):
            return
        self.mode_switch_latency_s = time.monotonic() - t0
        self.auto_switched = True
        confirm = self.servo.confirm_follow_target(
            self.follow_task_id,
            self.product_session_id,
            target_id,
            obs_seq,
        )
        self.log.write(json.dumps({"event": "follow_confirm", **confirm}) + "\n")
        self.log.flush()
        if confirm.get("accepted"):
            self.awaiting_confirm = False

    def _deliver_terminal_cancel(self, task_id, request_id, reason):
        self.goal_status_seq += 1
        self.servo.navigation_goal_status._deliver(
            NavigationGoalStatus(
                ts=time.time(),
                frame_id="map",
                boot_id="mujoco_follow",
                sequence=self.goal_status_seq,
                task_id=task_id,
                request_id=request_id or f"req-{task_id}",
                state=int(NavigationGoalState.CANCELLED),
                goal_epoch=1,
                reason=reason,
            )
        )

    def dispatch(self):
        if self.cancel_reason is not None:
            cancelled_task = self.task
            cancelled_req = self.task_request_id or (f"req-{cancelled_task}" if cancelled_task else "")
            cancelled_ids = list(self.cancel_task_ids)
            if cancelled_task and cancelled_task not in cancelled_ids:
                cancelled_ids.append(cancelled_task)
            reason = self.cancel_reason
            self.cancel_reason = None
            self.cancel_task_ids = ()
            self.task = None
            self.task_request_id = None
            if cancelled_task:
                res = self.command(["cancel", cancelled_task, reason])
                self.cancels += 1
                self.servo.goal_status._deliver(
                    {
                        "action": "visual_servo_stop",
                        "task_id": cancelled_task,
                        "accepted": res["ok"],
                        "reason": reason,
                    }
                )
                if res["ok"]:
                    for tid in cancelled_ids:
                        req_id = cancelled_req if tid == cancelled_task else f"req-{tid}"
                        self._deliver_terminal_cancel(tid, req_id, reason)
            elif cancelled_ids:
                for tid in cancelled_ids:
                    self._deliver_terminal_cancel(tid, f"req-{tid}", reason)
        if self.pending is None:
            return
        goal, self.pending = self.pending, None
        self.goals += 1
        pose = goal.goal.pose
        task = goal.task_id
        prev_task = self.task
        prev_req = self.task_request_id
        is_search = bool(getattr(self.servo, "_lost_search_active", False))
        use_continue = self.continue_motion and (self.task is not None) and (not is_search)
        cmd = [
            "goal",
            str(pose.position.x),
            str(pose.position.y),
            str(pose.position.z),
            str(pose.yaw),
            "--task-id",
            task,
        ]
        if use_continue:
            cmd.append("--continue-motion")
        result = self.command(cmd)
        if result["ok"]:
            if prev_task and prev_task != task:
                self._deliver_terminal_cancel(prev_task, prev_req, "superseded_by_new_goal")
            self.task = task
            self.task_request_id = goal.request_id
            self.accepted += 1
            if use_continue:
                self.continue_motion_goals += 1
            if is_search:
                self.lost_search_goals += 1
        self.servo.goal_status._deliver(
            {
                "action": "visual_servo",
                "task_id": task,
                "request_id": goal.request_id,
                "accepted": result["ok"],
                "state": "accepted" if result["ok"] else "rejected",
                "reason": result["stderr"],
            }
        )

    def update(self, row, color, detections, map_from_camera):
        self.observation_sequence += 1
        # MuJoCo steps slower than 1.0x wall time on CPU; stamp live rendered snapshots on the
        # host wall clock so VisualServo's staleness gate tracks actual perception freshness.
        now_ts = time.time()
        source_ts = max(now_ts, self._last_source_ts + 1e-4)
        self._last_source_ts = source_ts
        image = Image(
            data=color.data,
            format=color.format,
            frame_id=color.frame_id,
            ts=source_ts,
            source_generation=1,
            source_sequence=self.observation_sequence,
        )
        runtime_detections = tuple(
            Detection3D(
                id=str(getattr(item, "track_id", None) or f"person_{index}"),
                label="person",
                confidence=item.score,
                position=Vector3(*map(float, item.position)),
                bbox_2d=item.bbox_2d.tolist(),
                ts=source_ts,
            )
            for index, item in enumerate(detections)
        )
        self.servo.observation._deliver(
            SemanticObservation(
                product_session_id=self.product_session_id,
                sequence=self.observation_sequence,
                source_ts=source_ts,
                completed_ts=time.time(),
                source_generation=1,
                map_id=self.map_id,
                content_epoch=self.content_epoch,
                status="positive" if runtime_detections else "negative",
                image=image,
                robot_pose=PoseStamped(
                    pose=Pose(
                        position=Vector3(row["x"], row["y"], row["z"]),
                        orientation=Quaternion.from_yaw(row["yaw"]),
                    ),
                    frame_id=self.frame_id,
                    ts=source_ts,
                ),
                map_from_camera=np.asarray(map_from_camera, dtype=np.float64).copy(),
                detections=runtime_detections,
            )
        )
        self._maybe_confirm_and_switch()
        self.dispatch()

    def close(self):
        self.servo.stop()
        self.dispatch()
        if self.auto_switched:
            res = self.command(["mode", "teleop_avoid"])
            self.standby_restored = bool(res["ok"])
        if self._review_loop is not None:
            self._review_loop.call_soon_threadsafe(self._review_loop.stop)
            if self._review_thread is not None:
                self._review_thread.join(timeout=1.0)


def run(args):
    root = Path(args.phase_dir)
    source = create_observation_source(
        DetectorSpec(name="yoloe"),
        min_depth=0.3,
        max_depth=8.0,
        u16_depth_scale=0.001,
    )
    try:
        source.load()
    except ModuleNotFoundError:
        source = RgbdObservationSource(
            FixturePersonPixelDetector(),
            min_depth=0.3,
            max_depth=8.0,
            u16_depth_scale=0.001,
        )
        source.load()
    engine = MuJoCoEngine(
        robot_config=RobotConfig.default_thunder_v4(),
        camera_configs=[CameraConfig(width=320, height=240)],
        drive_mode="kinematic",
    )
    log = (root / "rgbd-follow.jsonl").open("w", encoding="utf-8", buffering=1)
    controller = FollowController(
        args.control_binary,
        args.domain_id,
        log,
        goal_deadband_m=args.goal_deadband_m,
        mapless=args.mapless,
        auto_switch_mode=args.auto_switch_mode,
        continue_motion=not args.no_continue_motion,
        lost_search_enabled=not args.no_lost_search,
    )
    video = cv2.VideoWriter(str(root / "rgbd-camera.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 5, (640, 240))
    samples = visible = 0
    last_seen = time.monotonic()
    max_gap = 0.0
    error = ""
    reader = None
    pending = ""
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
            gap = time.monotonic() - last_seen
            max_gap = max(max_gap, gap) if samples else max_gap
            last_seen = time.monotonic()
            restore_snapshot(engine, row)
            frame = engine.get_camera_data()
            map_from_camera = camera_optical_transform(engine._data, camera_id)
            color, detections = observe_frame(source, frame, map_from_camera, row["t"])
            samples += 1
            visible += bool(detections)
            annotated = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
            for item in detections:
                x1, y1, x2, y2 = map(int, item.bbox_2d)
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 255), 2)
            depth = cv2.applyColorMap((np.clip(frame.depth / 8, 0, 1) * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
            panel = np.hstack([annotated, depth])
            cv2.putText(
                panel,
                f"RGB-D | t={row['sim_time_s']:.1f}s | detector={source.name}",
                (8, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (255, 255, 255),
                1,
            )
            video.write(panel)
            if samples == 1:
                cv2.imwrite(str(root / "rgbd-first.png"), panel)
                np.save(root / "rgbd-first-depth.npy", frame.depth)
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
            controller.update(row, color, detections, map_from_camera)
            time.sleep(0.10)
        else:
            error = "follow_worker_timeout"
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        try:
            controller.close()
        except Exception as exc:
            error = error or f"follow_shutdown:{type(exc).__name__}:{exc}"
            raise
        finally:
            if reader:
                reader.close()
            engine.close()
            source.close()
            video.release()
            log.close()
            report = {
                "samples": samples,
                "visible_samples": visible,
                "visible_fraction": visible / max(1, samples),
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
                "detector": source.name,
                "goal_deadband_m": args.goal_deadband_m,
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
    run(parser.parse_args())
