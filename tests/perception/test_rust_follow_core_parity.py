"""Rust vs Python parity and JPEG encoding tests for `lingtu_vision_core` follow kernels."""

from __future__ import annotations

import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from decision.vision.candidates import candidate_geometry, parse_person_review
from decision.vision.follow_motion import FollowGoalPolicy, LostTargetSearch, wrap_angle
from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_core, vision_core_backend
from perception.tracking.person_counting import PersonTrackCounter
from runtime.msgs.semantic import SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat

pytestmark = pytest.mark.skipif(
    not is_vision_core_disabled() and load_vision_core() is None,
    reason="lingtu_vision_core extension not built",
)


def _track(tid: int, bottom_y: float, label: str = "person", class_id: int = 0):
    return SimpleNamespace(
        track_id=tid,
        bbox=[10.0, max(0.0, bottom_y - 40.0), 40.0, bottom_y],
        label=label,
        class_id=class_id,
    )


def test_jpeg_encode_decodes_in_opencv():
    mod = load_vision_core()
    if is_vision_core_disabled():
        assert mod is None
        assert vision_core_backend() == "python"
        return
    assert mod is not None
    assert vision_core_backend() == "rust"

    bgr = np.zeros((48, 64, 3), dtype=np.uint8)
    bgr[:, :32] = [220, 40, 20]
    bgr[:, 32:] = [20, 200, 30]
    jpg = mod.encode_bgr_jpeg(bgr, 85)
    assert jpg[:3] == b"\xff\xd8\xff"
    assert jpg[-2:] == b"\xff\xd9"

    decoded = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    assert decoded is not None
    assert decoded.shape == (48, 64, 3)
    assert decoded[:24, :16, 0].mean() > 170


def test_follow_core_rust_python_parity(monkeypatch):
    def run_all() -> dict:
        wrapped = [round(wrap_angle(a), 9) for a in (-10.0, -3.5, 0.0, 3.2, 7.1)]

        pol = FollowGoalPolicy(goal_interval_s=0.4, deadband_m=0.25, yaw_deadband_rad=math.radians(10.0))
        standoff = FollowGoalPolicy.standoff_position((0.0, 0.0, 0.0), 0.1, (4.0, 0.0, 0.2), 1.5).tolist()
        yaw = FollowGoalPolicy.resolve_yaw((0.0, 0.0, 0.0), (2.0, 2.0, 0.0), None)
        p1 = pol.should_publish((2.0, 0.0, 0.0), 0.0, 1.0)
        pol.record_published((2.0, 0.0, 0.0), 0.0, 1.0)
        p2 = pol.should_publish((2.1, 0.0, 0.0), 0.0, 1.2)
        p3 = pol.should_publish((2.05, 0.0, 0.0), 0.01, 2.0)
        p4 = pol.should_publish((2.5, 0.0, 0.0), 0.0, 2.0)

        search = LostTargetSearch(
            enabled=True,
            timeout_s=8.0,
            step_rad=math.radians(45.0),
            max_angle_rad=math.radians(90.0),
            step_dwell_s=2.0,
            yaw_tolerance_rad=math.radians(14.0),
        )
        search.record_visible((0.0, 0.0, 0.0), [2.0, 0.0, 0.0], (0.0, -0.5), None, None)
        t1 = search.tick(10.0, (0.0, 0.0, 0.0), motion_ready=True, has_active_goal=False, paused=False)
        search.record_goal_sent(t1[1], 10.0)
        t2 = search.tick(10.5, (0.0, 0.0, 0.0), motion_ready=True, has_active_goal=True, paused=True)
        t3 = search.tick(20.0, (0.0, 0.0, 0.0), motion_ready=True, has_active_goal=False, paused=False)
        t4 = search.tick(29.0, (0.0, 0.0, 0.0), motion_ready=True, has_active_goal=False, paused=False)

        counter = PersonTrackCounter(line_y_ratio=0.5, hysteresis_px=4.0, min_crossing_gap_frames=1)
        c1 = counter.update([_track(1, 20.0), _track(2, 80.0), _track(3, 80.0, label="chair", class_id=56)], frame_height=100)
        c2 = counter.update([_track(1, 80.0), _track(2, 20.0)], frame_height=100)

        rev = parse_person_review(
            '```json\n[{"target_id":"p1","kind":"person","reason":"walking"},{"target_id":"p2","kind":"non_person","reason":"poster"}]\n```',
            ["p1", "p2", "p3"],
        )

        tf = np.eye(4)
        depth = np.full((64, 64), 5.0, dtype=np.float32)
        depth[16:48, 16:48] = 2.0
        obs = SemanticObservation(
            source_ts=10.0,
            map_id="m",
            map_from_camera=tf,
            image=Image(np.zeros((64, 64, 3), dtype=np.uint8), ImageFormat.BGR, ts=10.0),
            depth=Image(depth, ImageFormat.DEPTH_F32, ts=10.05),
            depth_scale_m=1.0,
            depth_range_m=(0.3, 6.0),
            camera_info=CameraIntrinsics(fx=60.0, fy=60.0, cx=32.0, cy=32.0, width=64, height=64),
        )
        geom = candidate_geometry(obs, [16.0, 16.0, 48.0, 48.0], [0.0, 0.0, 2.0])
        return {
            "wrapped": wrapped,
            "standoff": standoff,
            "yaw": yaw,
            "pub": (p1, p2, p3, p4),
            "search": (search.exit_sign, t1[0], round(t1[1], 6), t2, t3[0], t4),
            "counts": (c1, c2, counter.snapshot()),
            "rev": rev,
            "depth": geom["depth"],
        }

    if is_vision_core_disabled():
        res = run_all()
        assert res["counts"][1]["entered"] == 1
        assert res["counts"][1]["exited"] == 1
        assert res["rev"]["p1"]["kind"] == "person"
        return

    assert load_vision_core() is not None
    assert vision_core_backend() == "rust"
    rust_res = run_all()
    monkeypatch.setenv("LINGTU_VISION_CORE_DISABLE", "1")
    assert vision_core_backend() == "python"
    py_res = run_all()

    assert rust_res["wrapped"] == pytest.approx(py_res["wrapped"])
    assert rust_res["standoff"] == pytest.approx(py_res["standoff"])
    assert rust_res["yaw"] == pytest.approx(py_res["yaw"])
    assert rust_res["pub"] == py_res["pub"]
    assert rust_res["search"] == py_res["search"]
    assert rust_res["counts"] == py_res["counts"]
    assert rust_res["rev"] == py_res["rev"]
    assert rust_res["depth"]["median_m"] == pytest.approx(py_res["depth"]["median_m"])
    assert rust_res["depth"]["foreground_gap_m"] == pytest.approx(py_res["depth"]["foreground_gap_m"])
    assert rust_res["depth"]["plane_rms_m"] == pytest.approx(py_res["depth"]["plane_rms_m"])
