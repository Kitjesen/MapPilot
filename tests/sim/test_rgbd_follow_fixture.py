"""The controlled follow fixture must derive positions from rendered RGB-D."""

import json
import math
import time
from io import StringIO
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco import native_navigation_acceptance as native
from sim.scripts.mujoco import rgbd_follow_controllers
from sim.scripts.mujoco.rgbd_follow_worker import (
    FollowController,
    OnnxYoloPersonDetector,
    TrilockFollowController,
    observe_frame,
)
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform

from decision.modules.visual_servo import VisualServoModule
from perception.backends import RgbdObservationSource
from perception.detection.detector_base import Detection2D
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import VisualGoalCancel, VisualGoalRequest
from runtime.msgs.sensor import Image, ImageFormat


class SyntheticPersonDetector:
    """Deterministic RGB fixture owned by projection tests."""

    def detect(self, bgr, prompt):
        b, g, r = cv2.split(bgr.astype(np.int16))
        mask = ((r > g * 1.6 + 20) & (b > g * 1.4 + 20) & (r > 65)).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            return []
        index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        x, y, w, h, area = stats[index]
        if area < 18:
            return []
        return [
            Detection2D(
                bbox=np.array([x, y, x + w, y + h], dtype=np.float32),
                score=1.0,
                label="person",
                mask=labels == index,
            )
        ]


def test_shirt_detector_uses_pixels_and_rejects_empty_image():
    detector = SyntheticPersonDetector()
    image = np.zeros((120, 160, 3), np.uint8)
    assert detector.detect(image, "person") == []
    image[20:100, 50:80] = (190, 5, 230)
    found = detector.detect(image, "person")
    assert len(found) == 1
    assert found[0].bbox.tolist() == [50, 20, 80, 100]
    assert np.count_nonzero(found[0].mask) == 2400


def test_follow_controller_publishes_one_qualified_semantic_observation(monkeypatch):
    monkeypatch.setenv("LINGTU_PRODUCT_SESSION_ID", "session-follow")
    monkeypatch.setenv("LINGTU_MAP_ID", "building")
    monkeypatch.setenv("LINGTU_MAP_CONTENT_EPOCH", "7")
    received = []
    original_observer = VisualServoModule._on_observation

    def capture(servo, observation):
        received.append(observation)
        original_observer(servo, observation)

    monkeypatch.setattr(VisualServoModule, "_on_observation", capture)
    source_ts = time.time()
    monkeypatch.setattr(rgbd_follow_controllers.time, "time", lambda: source_ts)
    controller = FollowController("unused", 0, StringIO())
    controller.dispatch = lambda: None
    transform = np.eye(4, dtype=np.float64)
    try:
        controller.update(
            {"t": source_ts, "x": 1.0, "y": 2.0, "z": 0.5, "yaw": 0.25},
            Image(
                data=np.zeros((16, 16, 3), dtype=np.uint8),
                format=ImageFormat.RGB,
                ts=source_ts,
            ),
            [
                SimpleNamespace(
                    score=0.9,
                    position=np.array([3.0, 2.0, 1.0]),
                    bbox_2d=np.array([0.0, 0.0, 16.0, 16.0]),
                )
            ],
            transform,
        )

        observation = received[-1]
        assert observation.product_session_id == "session-follow"
        assert observation.map_id == "building"
        assert observation.content_epoch == 7
        assert observation.sequence == 1
        assert observation.source_ts == source_ts
        assert observation.image.ts == source_ts
        assert observation.robot_pose.ts == source_ts
        assert [
            observation.robot_pose.x,
            observation.robot_pose.y,
            observation.robot_pose.z,
        ] == pytest.approx([1.0, 2.0, 0.5])
        assert np.array_equal(observation.map_from_camera, transform)
        assert observation.detections[0].id == "person_0"
    finally:
        controller.servo.stop()


def test_follow_controller_refuses_motion_without_runtime_map_identity(monkeypatch):
    for name in (
        "LINGTU_PRODUCT_SESSION_ID",
        "LINGTU_MAP_ID",
        "LINGTU_MAP_CONTENT_EPOCH",
    ):
        monkeypatch.delenv(name, raising=False)

    with pytest.raises(RuntimeError, match="requires_product_map_identity"):
        FollowController("unused", 0, StringIO())


def test_follow_controller_dispatches_visual_goal_request_pose(monkeypatch):
    monkeypatch.setenv("LINGTU_PRODUCT_SESSION_ID", "session-follow")
    monkeypatch.setenv("LINGTU_MAP_ID", "building")
    monkeypatch.setenv("LINGTU_MAP_CONTENT_EPOCH", "7")
    controller = FollowController("unused", 0, StringIO())
    commands = []
    controller.command = lambda arguments: commands.append(arguments) or {"ok": True, "stderr": ""}
    goal = VisualGoalRequest(
        goal=PoseStamped(
            pose=Pose(
                position=Vector3(3.0, 2.0, 0.5),
                orientation=Quaternion.from_yaw(0.25),
            ),
            frame_id="map",
        ),
        task_id="follow-task",
        request_id="follow-request",
    )
    try:
        controller.queue_goal(goal)
        controller.dispatch()
        assert commands == [[
            "goal", "3.0", "2.0", "0.5", "0.25", "--task-id", "follow-task",
        ]]
        assert controller.accepted == 1
        assert controller.task == "follow-task"
        controller.queue_cancel(VisualGoalCancel(task_ids=("follow-task",), reason="target_lost"))
        controller.dispatch()
        assert commands[-1] == ["cancel", "follow-task", "target_lost"]
    finally:
        controller.servo.stop()


def test_factory_camera_projects_visible_person_and_rejects_invalid_depth(tmp_path):
    pytest.importorskip("mujoco")
    pytest.importorskip("onnxruntime")
    onnx_path = native.ROOT / "build" / "yolov8n.onnx"
    if not onnx_path.is_file():
        pytest.skip("build/yolov8n.onnx not present")
    manifest = native._load_manifest(native.ROOT / "config/acceptance/mujoco/rgbd_follow.json")
    world, _ = native._prepare_dynamic_obstacle(manifest, native.ROOT / manifest["world"], tmp_path)
    robot = RobotConfig.default_thunder_v4()
    robot.init_position = [41, 4, 0.6]
    engine = MuJoCoEngine(
        robot_config=robot, camera_configs=[CameraConfig(width=640, height=480)], drive_mode="kinematic"
    )
    detector = OnnxYoloPersonDetector(onnx_path)
    source = RgbdObservationSource(detector, min_depth=0.3, max_depth=8, u16_depth_scale=0.001)
    source.load()
    try:
        engine.load(str(world))
        engine.reset()
        engine.set_robot_pose(np.array([41, 4, 0.6]), np.array([0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)]))
        frame = engine.get_camera_data()
        transform = camera_optical_transform(engine._data, engine._cameras["front_camera"].cam_id)
        _, detections = observe_frame(source, frame, transform, 1)
        assert len(detections) == 1
        assert math.dist(detections[0].position[:2], [41, 6.5]) < 0.25
        assert detections[0].score >= 0.45
        frame.depth[:] = 0
        assert len(observe_frame(source, frame, transform, 2)[1]) == 0
        frame.rgb[:] = 0
        assert detector.detect(cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR), "person") == []
    finally:
        source.close()
        engine.close()


def _stub_vision_core(monkeypatch):
    class _InitEngine:
        def set_capabilities(self, *_args):
            pass

        def start_follow(self, *_args):
            return json.dumps({"follow_task_id": "stub-task", "confirmation_required": bool(_args[4])}), "[]"

    stub = SimpleNamespace(
        OcSortByteTracker=lambda *_a, **_kw: object(),
        TriLockFollowEngine=lambda *_a, **_kw: _InitEngine(),
    )
    monkeypatch.setattr(rgbd_follow_controllers, "load_vision_core", lambda: stub)


def test_trilock_controller_maps_tracked_detections_by_det_idx(monkeypatch):
    _stub_vision_core(monkeypatch)
    ctrl = TrilockFollowController("unused", 0, StringIO(), mapless=True, auto_switch_mode=False)
    captured = []

    class _FakeTracker:
        def update(self, dets_json, raw_bgr, ts, yaw_delta, focal_px):
            del dets_json, raw_bgr, ts, yaw_delta, focal_px
            # Return out-of-order tracked subset referencing input det_idx=1 only (det 0 untracked).
            return json.dumps([{"det_idx": 1, "track_id": 7, "score": 0.91, "bbox": [10.0, 10.0, 30.0, 50.0]}])

    class _FakeEngine:
        def on_observation(self, *_args):
            captured.append(json.loads(_args[6]))
            return "[]"

    ctrl.tracker = _FakeTracker()
    ctrl.engine = _FakeEngine()
    ctrl.dispatch = lambda sync=False: None
    color = Image(data=np.zeros((64, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.0)
    dets = [
        SimpleNamespace(score=0.20, position=np.array([5.0, 1.0, 0.9]), bbox_2d=np.array([0.0, 0.0, 10.0, 20.0])),
        SimpleNamespace(score=0.91, position=np.array([2.5, -0.4, 0.9]), bbox_2d=np.array([10.0, 10.0, 30.0, 50.0])),
    ]
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets, np.eye(4))
    assert len(captured) == 1
    assert captured[0][0]["id"] == "det_0"
    assert captured[0][0]["position"] == pytest.approx([5.0, 1.0, 0.9])
    assert captured[0][1]["id"] == "track_7"
    assert captured[0][1]["position"] == pytest.approx([2.5, -0.4, 0.9])


def test_trilock_controller_retains_task_on_failed_cancel_and_restores_mode(monkeypatch):
    _stub_vision_core(monkeypatch)
    ctrl = TrilockFollowController("unused", 0, StringIO(), mapless=True, auto_switch_mode=True)
    commands = []

    class _FakeEngine:
        def get_follow_selection(self, *_args):
            return (
                json.dumps(
                    {
                        "observation_sequence": 1,
                        "review_state": "ready",
                        "candidates": [{"target_id": "t1", "kind": "person"}],
                    }
                ),
                "[]",
            )

        def confirm_follow_target(self, *_args):
            return json.dumps({"accepted": False}), "[]"

        def on_goal_admission(self, *_args):
            return "[]"

    def fake_cmd(args):
        commands.append(list(args))
        if args[0] == "mode":
            return {"command": args, "ok": True, "stdout": "", "stderr": "", "latency_s": 0.01}
        if args[0] in {"resume", "cancel"}:
            return {"command": args, "ok": False, "stdout": "", "stderr": "timeout", "latency_s": 0.01}
        return {"command": args, "ok": True, "stdout": "", "stderr": "", "latency_s": 0.01}

    ctrl.command = fake_cmd
    ctrl.engine = _FakeEngine()
    ctrl._maybe_confirm_and_switch(1.0, 1.0)
    assert ctrl.auto_switched is True  # mode autonomy succeeded even though resume failed

    ctrl.task = "task-keep"
    ctrl.task_request_id = "req-keep"
    ctrl.queue_cancel("lost")
    ctrl.dispatch(sync=True)
    assert ctrl.task == "task-keep"  # failed cancel retains active task ID for retry/stop
    ctrl.task = None
    ctrl.follow_task_id = ""
    ctrl.close()
    assert ["mode", "teleop_avoid"] in commands
    assert ctrl.standby_restored is True
