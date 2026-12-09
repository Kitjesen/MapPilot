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
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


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


def test_trilock_controller_maps_tracked_detections_by_det_idx():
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

        def get_servo_status(self, *_args):
            return json.dumps(
                {"standoff_state": "hold", "breadcrumb_len": 3, "person": {"identity_zone": "green"}}
            )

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
    assert ctrl.extra_report_fields() == {
        "engine": "trilock",
        "standoff_state": "hold",
        "standoff_states_seen": ["hold"],
        "breadcrumb_len": 3,
        "identity_zone": "green",
        "identity_zones_seen": ["green"],
        "dino_encoder": None,
        "dino_features_extracted": 0,
    }


def test_trilock_controller_retains_task_on_failed_cancel_and_restores_mode():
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

        def stop_servo(self, *_args):
            return json.dumps({"accepted": True}), "[]"

        def get_servo_status(self, *_args):
            return json.dumps(
                {"standoff_state": "hold", "breadcrumb_len": 4, "person": {"identity_zone": "green"}}
            )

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


def test_trilock_controller_retains_telemetry_after_close():
    ctrl = TrilockFollowController("unused", 0, StringIO(), mapless=True, auto_switch_mode=False)
    # Record a live frame against a real TriLockFollowEngine and close; report fields must remain populated.
    ctrl.engine.set_capabilities(True, False, True, False)
    ctrl.follow_task_id = "task-telemetry"
    ctrl.awaiting_confirm = False
    color = Image(data=np.zeros((64, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.0)
    dets = [SimpleNamespace(score=0.95, position=np.array([1.2, 0.0, 0.8]), bbox_2d=np.array([10.0, 10.0, 40.0, 60.0]))]
    ctrl.dispatch = lambda sync=False: None
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets, np.eye(4))
    ctrl.close()
    fields = ctrl.extra_report_fields()
    assert fields["engine"] == "trilock"
    assert fields["standoff_state"] in {"advance", "hold"}
    assert fields["breadcrumb_len"] >= 0


def test_trilock_controller_async_mode_switch_and_dino_telemetry():
    import threading

    seen_3d = []

    class _FakeDinoEncoder:
        name = "fake_dino"

        def __init__(self):
            self.calls = 0

        def extract(self, bgr, bbox_xyxy):
            assert bgr.shape[:2] == (64, 64)
            assert len(bbox_xyxy) == 4
            self.calls += 1
            vec = np.zeros(384, dtype=np.float32)
            vec[0] = 1.0
            return vec.tolist()

        def close(self):
            pass

    fake_dino = _FakeDinoEncoder()
    ctrl = TrilockFollowController(
        "unused", 0, StringIO(), mapless=True, auto_switch_mode=True, dino_encoder=fake_dino
    )
    assert ctrl.awaiting_confirm is True

    orig_on_obs = ctrl.engine.on_observation

    def _spy_on_obs(seq, ts, st, lbl, idx, box, dets_json, *args):
        seen_3d.append(json.loads(dets_json))
        return orig_on_obs(seq, ts, st, lbl, idx, box, dets_json, *args)

    ctrl.engine = SimpleNamespace(
        get_follow_selection=ctrl.engine.get_follow_selection,
        confirm_follow_target=ctrl.engine.confirm_follow_target,
        on_observation=_spy_on_obs,
        on_goal_admission=ctrl.engine.on_goal_admission,
        on_navigation_goal_status=ctrl.engine.on_navigation_goal_status,
        stop_servo=ctrl.engine.stop_servo,
        get_servo_status=ctrl.engine.get_servo_status,
    )

    cmd_started = threading.Event()
    release_cmd = threading.Event()
    commands = []

    def _blocking_cmd(args):
        commands.append(list(args))
        if args == ["mode", "autonomy"]:
            cmd_started.set()
            release_cmd.wait(timeout=2.0)
        return {"command": args, "ok": True, "stdout": "", "stderr": "", "latency_s": 0.01}

    ctrl.command = _blocking_cmd
    ctrl.dispatch = lambda sync=False: None
    color = Image(data=np.zeros((64, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.0)
    dets = [SimpleNamespace(score=0.95, position=np.array([1.2, 0.0, 0.8]), bbox_2d=np.array([10.0, 10.0, 40.0, 60.0]))]

    # Frame 1 must return without blocking on the background mode-switch thread.
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets, np.eye(4))
    assert cmd_started.wait(timeout=1.0)
    assert ctrl.auto_switched is False
    assert ctrl.awaiting_confirm is True

    release_cmd.set()
    assert ctrl._cmd_thread is not None
    ctrl._cmd_thread.join(timeout=2.0)

    # Frame 2 drains the completed async switch and confirms using fresh observation sequence.
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets, np.eye(4))
    assert ctrl.auto_switched is True
    assert ctrl.awaiting_confirm is False
    assert ["mode", "autonomy"] in commands
    assert ["resume", "follow_auto_switch"] in commands
    assert len(seen_3d[0][0]["dino_feature"]) == 384

    # Frame 3 within refresh window on steady single Green track reuses cached descriptor.
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets, np.eye(4))
    assert fake_dino.calls == 2
    assert len(seen_3d[2][0]["dino_feature"]) == 384

    # Frame 4 with multiple detections forces synchronous extraction for every candidate.
    dets_multi = [
        dets[0],
        SimpleNamespace(score=0.88, position=np.array([2.5, 0.4, 0.8]), bbox_2d=np.array([42.0, 12.0, 62.0, 60.0])),
    ]
    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0}, color, dets_multi, np.eye(4))
    assert fake_dino.calls == 4

    ctrl.close()
    assert ctrl.standby_restored is True
    fields = ctrl.extra_report_fields()
    assert fields["dino_encoder"] == "fake_dino"
    assert fields["dino_features_extracted"] == 4
    assert len(fields["standoff_states_seen"]) >= 1
    assert "green" in fields["identity_zones_seen"]


def test_trilock_controller_uses_sim_clock_when_present(monkeypatch):
    class _FixedDinoEncoder:
        name = "fixed_dino"

        def extract(self, _bgr, _bbox):
            vec = np.zeros(384, dtype=np.float32)
            vec[0] = 1.0
            return vec.tolist()

        def close(self):
            pass

    wall_clock = [100.0]
    mono_clock = [10.0]
    monkeypatch.setattr(rgbd_follow_controllers.time, "time", lambda: wall_clock[0])
    monkeypatch.setattr(rgbd_follow_controllers.time, "monotonic", lambda: mono_clock[0])

    ctrl = TrilockFollowController(
        "unused",
        0,
        StringIO(),
        mapless=True,
        auto_switch_mode=False,
        dino_encoder=_FixedDinoEncoder(),
        dino_refresh_interval_s=0.0,
    )
    ctrl.dispatch = lambda sync=False: None
    color = Image(data=np.zeros((64, 64, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=1.0)
    dets = [SimpleNamespace(score=0.95, position=np.array([2.4, 0.0, 0.8]), bbox_2d=np.array([10.0, 10.0, 40.0, 60.0]))]

    ctrl.update({"x": 0.0, "y": 0.0, "z": 0.5, "yaw": 0.0, "sim_time_s": 5.0, "t": 1005.0}, color, dets, np.eye(4))
    # Simulate a large host wall stall (>2s, exceeding REACQUIRE_GAP & missing_grace_s) while sim only advanced 0.3s.
    wall_clock[0] += 2.5
    mono_clock[0] += 2.5
    ctrl.update({"x": 0.1, "y": 0.0, "z": 0.5, "yaw": 0.0, "sim_time_s": 5.3, "t": 1005.3}, color, dets, np.eye(4))

    assert ctrl._current_clock() == (1005.3, 5.3)
    assert ctrl.cancels == 0
    assert ctrl.cancel_reason is None
    st = json.loads(ctrl.engine.get_servo_status(1005.3, 5.3))
    assert st["target_visible"] is True
    assert st["person"]["identity_zone"] == "green"
    ctrl.close()


def test_depth_degradation_injects_holes_noise_and_keeps_projection_accurate():
    from sim.scripts.mujoco.rgbd_depth_noise import apply_depth_degradation

    from kernels.perception.vision_core.loader import load_vision_core

    h, w = 480, 640
    clean = np.full((h, w), 5.2, dtype=np.float32)
    rgb = np.full((h, w, 3), 180, dtype=np.uint8)
    # Dark-clothed person standing at 2.4 m in front of a 5.2 m corridor wall; legs split at bottom.
    clean[80:320, 260:380] = 2.40
    clean[320:430, 265:305] = 2.40
    clean[320:430, 335:375] = 2.40
    rgb[80:430, 260:380] = 35

    unchanged, st_none = apply_depth_degradation(clean, rgb, "none")
    assert np.allclose(unchanged, clean)
    assert st_none["hole_fraction"] == 0.0

    d435, st_d435 = apply_depth_degradation(clean, rgb, "d435i", seed=7)
    harsh, st_harsh = apply_depth_degradation(clean, rgb, "harsh", seed=7)
    assert st_d435["hole_fraction"] > 0.05
    assert st_harsh["hole_fraction"] > 0.15
    assert st_d435["edge_fraction"] > 0.0
    # Silhouette boundary must incur real zero-depth dropout holes.
    assert np.mean(d435[78:83, 258:382] == 0.0) > 0.25

    vc = load_vision_core()
    assert vc is not None
    # Enlarged/shifted bbox includes 7.5 m wall corners, leg gaps, and edge flying pixels.
    bbox = [245.0, 75.0, 395.0, 435.0]
    naive_vals = d435[75:435, 245:395]
    naive_mean = float(np.mean(naive_vals[naive_vals > 0.0]))
    sample = vc.person_depth_sample(d435, bbox, depth_scale=1.0, min_depth=0.3, max_depth=8.0)
    sample_harsh = vc.person_depth_sample(harsh, bbox, depth_scale=1.0, min_depth=0.3, max_depth=8.0)
    assert sample is not None
    assert sample_harsh is not None
    _u, _v, depth_est = sample
    assert abs(depth_est - 2.40) < 0.12
    assert abs(sample_harsh[2] - 2.40) < 0.18
    assert abs(naive_mean - 2.40) > 0.50


class _FakeSegSession:
    def __init__(self, outputs):
        self._outputs = outputs

    def run(self, _output_names, _inputs):
        return self._outputs


# Verify (1, 4+C+32, 8400) standard/YOLOE segmentation decoding projects mask point clouds.
@pytest.mark.parametrize("channels", [37, 116])
def test_onnx_seg_standard_mask_pc(channels):
    from kernels.perception.vision_core.loader import load_vision_core

    vc = load_vision_core()
    assert vc is not None
    h, w = 480, 640
    det_out = np.zeros((1, channels, 8400), dtype=np.float32)
    det_out[0, 0, 10] = 320.0
    det_out[0, 1, 10] = 320.0  # 240 in 480p image + 80px letterbox top pad
    det_out[0, 2, 10] = 120.0
    det_out[0, 3, 10] = 280.0
    det_out[0, 4, 10] = 0.92
    det_out[0, 4 + (channels - 4 - 32), 10] = 2.0

    proto = np.full((1, 32, 160, 160), -4.0, dtype=np.float32)
    proto[0, 0, 50:115, 70:90] = 4.0

    det = OnnxYoloPersonDetector("build/yolo11n-seg.onnx")
    det._session = _FakeSegSession([det_out, proto])
    det._output_names = ["output0", "output1"]
    det._vc = vc

    bgr = np.zeros((h, w, 3), dtype=np.uint8)
    found = det.detect(bgr, "person")
    assert len(found) == 1
    assert found[0].mask is not None
    assert found[0].mask.shape == (h, w)
    assert found[0].mask.dtype == bool
    assert int(np.count_nonzero(found[0].mask)) > 1000

    src = RgbdObservationSource(det, min_depth=0.3, max_depth=8.0, u16_depth_scale=0.001)
    src._loaded = True
    depth = np.full((h, w), 5.5, dtype=np.float32)
    depth[120:380, 280:360] = 2.40
    obs = SimpleNamespace(
        color=Image(data=bgr, format=ImageFormat.RGB, ts=1.0),
        depth=Image(data=depth, format=ImageFormat.DEPTH_F32, ts=1.0),
        intrinsics=CameraIntrinsics(fx=525.0, fy=525.0, cx=320.0, cy=240.0, width=w, height=h),
        map_from_camera=np.eye(4, dtype=np.float64),
    )
    batch = src.observe(obs, "person")
    assert len(batch.detections) == 1
    assert len(batch.detections[0].points) > 50
    assert abs(batch.detections[0].depth - 2.40) < 0.05


# Verify (1, N, 38) end-to-end YOLOE format decodes proto masks cleanly via Rust kernels.
def test_onnx_seg_yoloe_e2e_mask():
    from kernels.perception.vision_core.loader import load_vision_core

    vc = load_vision_core()
    assert vc is not None
    h, w = 480, 640
    det_out = np.zeros((1, 300, 38), dtype=np.float32)
    det_out[0, 0, :6] = [260.0, 180.0, 380.0, 460.0, 0.90, 0.0]
    det_out[0, 0, 6] = 2.0
    proto = np.full((1, 32, 160, 160), -4.0, dtype=np.float32)
    proto[0, 0, 50:115, 70:90] = 4.0

    det = OnnxYoloPersonDetector("build/yoloe-11s-seg.onnx")
    det._session = _FakeSegSession([det_out, proto])
    det._output_names = ["output0", "output1"]
    det._vc = vc

    found = det.detect(np.zeros((h, w, 3), dtype=np.uint8), "person")
    assert len(found) == 1
    assert found[0].mask is not None
    assert found[0].mask.shape == (h, w)
    assert int(np.count_nonzero(found[0].mask)) > 1000


# Verify single-output box-only ONNX models remain backward compatible.
def test_onnx_box_fallback():
    from kernels.perception.vision_core.loader import load_vision_core

    vc = load_vision_core()
    assert vc is not None
    raw = np.zeros((1, 84, 8400), dtype=np.float32)
    raw[0, 0, 0] = 320.0
    raw[0, 1, 0] = 320.0
    raw[0, 2, 0] = 100.0
    raw[0, 3, 0] = 240.0
    raw[0, 4, 0] = 0.88

    det = OnnxYoloPersonDetector("build/yolov8n.onnx")
    assert det.name == "yolov8n_onnx_rust"
    det._session = _FakeSegSession([raw])
    det._output_names = ["output0"]
    det._vc = vc
    found = det.detect(np.zeros((480, 640, 3), dtype=np.uint8), "person")
    assert len(found) == 1
    assert found[0].mask is None

