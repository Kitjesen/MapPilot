"""Controlled RGB-D reaches object navigation through the production snapshot."""

import json
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from decision.goals.resolver import GoalResolver
from decision.llm.client import LLMConfig
from decision.modules.semantic_planner import SemanticPlannerModule
from nav.commands.module import Commands
from perception.backends import RgbdObservationSource
from perception.module import PerceptionModule
from perception.pipeline import PerceptionSettings
from runtime.msgs.geometry import Pose, Vector3
from runtime.msgs.nav import NavigationState, Odometry
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


class Detector:
    """Controlled detections; synchronization and projection are real."""

    def __init__(self):
        self.block = False
        self.entered = threading.Event()
        self.release = threading.Event()

    def detect(self, _image, _prompt):
        if self.block:
            self.entered.set()
            assert self.release.wait(3.0)
        return [SimpleNamespace(
            bbox=np.array([8, 8, 56, 56]), label="person", score=0.95,
            track_id=7, dino_feature=np.eye(1, 384, dtype=np.float32)[0],
        )]


def wait_for(predicate):
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("pipeline did not deliver the expected observation")


class Chain:
    def __init__(self):
        self.detector = Detector()
        source = RgbdObservationSource(
            self.detector, min_depth=0.3, max_depth=6.0, u16_depth_scale=0.001,
        )
        transform = np.eye(4)
        transform[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
        self.perception = PerceptionModule(
            settings=PerceptionSettings(laplacian_threshold=0), detector=source,
            camera_to_body=transform, skip_frames=1, max_rgbd_skew_s=0.05,
            max_odom_age_s=0.1, max_map_odom_age_s=0.5, product_session_id="run-a",
        )
        self.observations = []
        self._last_stamp = 0.0
        self.perception.observation.subscribe(self.observations.append)
        self.perception.setup()
        self.perception.start()
        self.map("map-a", 1)

    def map(self, name, sequence):
        self.perception.navigation_state._deliver(NavigationState(
            map_id=name, map_content_epoch=1, boot_id="nav", sequence=sequence,
        ))

    def feed(self, generation=100, sequence=1, timestamp=None, x=0.0):
        # Guarantee strictly distinct auto-timestamps on coarse Windows clocks.
        if timestamp is None:
            stamp = max(time.time(), self._last_stamp + 1e-4)
        else:
            stamp = timestamp
        self._last_stamp = max(self._last_stamp, stamp)
        info = CameraIntrinsics(
            fx=100, fy=100, cx=32, cy=32, width=64, height=64,
            depth_scale=0.001, ts=stamp, frame_id="camera_optical",
            source_generation=generation, source_sequence=sequence + 20,
        )
        self.perception.camera_info._deliver(info)
        self.perception.odometry._deliver(Odometry(
            pose=Pose(position=Vector3(x, 0, 0)), ts=stamp, frame_id="map",
        ))
        self.perception.depth_image._deliver(Image(
            data=np.full((64, 64), 3000, dtype=np.uint16), format=ImageFormat.DEPTH_U16,
            ts=stamp, frame_id="camera_optical", source_generation=generation,
            source_sequence=sequence + 10,
        ))
        self.perception.color_image._deliver(Image(
            data=np.ones((64, 64, 3), dtype=np.uint8), format=ImageFormat.BGR,
            ts=stamp, frame_id="camera_optical", source_generation=generation,
            source_sequence=sequence,
        ))
        return stamp

    def positive(self, stamp):
        return next((item for item in self.observations
                     if item.source_ts == stamp and item.status == "positive"), None)

    def close(self):
        self.detector.release.set()
        self.perception.stop()


@pytest.fixture
def chain():
    value = Chain()
    try:
        yield value
    finally:
        value.close()


@pytest.fixture
def object_chain(chain, monkeypatch, tmp_path):
    original = chain.detector.detect

    def detect(image, prompt):
        detections = original(image, prompt)
        detections[0].label = "water bottle"
        return detections

    chain.detector.detect = detect
    monkeypatch.setattr(SemanticPlannerModule, "_init_backends", lambda self: None)
    preview = Mock(side_effect=lambda x, y, z, **kwargs: {
        "feasible": True, "start_valid": True, "frame_id": "map",
        "path": [{"x": 0, "y": 0, "z": 0}, {"x": x, "y": y, "z": z}],
    })
    monkeypatch.setattr("nav.commands.module.get_native_navigation_client",
                        lambda **kwargs: SimpleNamespace(preview_plan=preview))
    planner = SemanticPlannerModule(product_session_id="run-a", llm_backend="mock", map_query=SimpleNamespace())
    planner._goal_resolver = GoalResolver(primary_config=LLMConfig(backend="mock"), save_dir=str(tmp_path))
    planner.setup()
    planner.on_system_modules({"nav.commands": Commands()})
    planner.navigation_state._deliver(NavigationState(
        boot_id="nav", sequence=1, map_id="map-a", map_content_epoch=1,
    ))
    chain.perception.observation.subscribe(planner.observation._deliver)
    events = []
    planner.nav_command.subscribe(lambda raw: events.append(json.loads(raw)))
    try:
        # A cold pipeline can expire its first frame; a live camera continues.
        stamp = chain.feed()
        wait_for(lambda: chain.positive(stamp))
        stamp = chain.feed(sequence=2)
        wait_for(lambda: planner._current_scene_graph is not None and planner._current_scene_graph.ts == stamp)
        planner.instruction._deliver("帮我找一瓶水")
        wait_for(lambda: any(event["action"] == "goto" for event in events))
        yield SimpleNamespace(chain=chain, planner=planner, events=events, preview=preview, stamp=stamp)
    finally:
        planner.stop()
        assert planner.nav_command._publish_errors == 0


def test_chinese_object_request_uses_projected_object_and_checked_standoff(object_chain):
    h = object_chain
    target = h.planner._active_goal.target
    observation = h.chain.positive(h.stamp)
    assert target.object_id == observation.scene_graph.objects[0].id
    assert target.label == "water bottle"
    assert target.position[0] == pytest.approx(3.0)
    goal, = [event for event in h.events if event["action"] == "goto"]
    assert goal["x"] == pytest.approx(2.5)
    assert goal["source"] == "semantic"
    assert goal["task_id"] == h.planner._active_goal.task_id
    assert h.preview.call_count == 1
    stamp = h.chain.feed(sequence=3)
    wait_for(lambda: h.planner._current_scene_graph.ts == stamp)
    assert h.planner._observation_image.ts == h.planner._current_robot_pose.ts == stamp
    assert len([event for event in h.events if event["action"] == "goto"]) == 1


def test_camera_restart_invalidates_object_task_before_old_inference_finishes(object_chain):
    h = object_chain
    h.chain.detector.block = True
    try:
        h.chain.feed(sequence=3)
        assert h.chain.detector.entered.wait(2.0)
        h.chain.feed(generation=200, sequence=1, x=10)
        assert any(event["action"] == "cancel" for event in h.events)
        assert h.planner._current_scene_graph is None
        h.chain.detector.block = False
        h.chain.detector.release.set()
        wait_for(lambda: h.planner._current_scene_graph is not None)
        assert h.planner._observation_boundary[0] == 200
        assert len([event for event in h.events if event["action"] == "goto"]) == 1
    finally:
        h.chain.detector.release.set()
