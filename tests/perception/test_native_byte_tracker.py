from __future__ import annotations

import numpy as np

from perception.detection.detector_base import Detection2D
from perception.tracking.bpu_tracker import BPUTracker, _DetectionResults
from perception.tracking.native_byte_tracker import NativeByteTracker


def _results(*items: tuple[list[float], float, int]) -> _DetectionResults:
    detections = [
        Detection2D(
            bbox=np.asarray(bbox, dtype=np.float32),
            score=score,
            label="person",
            class_id=class_id,
        )
        for bbox, score, class_id in items
    ]
    return _DetectionResults(detections)


def _by_left_edge(rows: np.ndarray) -> list[int]:
    return [int(row[4]) for row in sorted(rows, key=lambda row: float(row[0]))]


def test_ids_remain_stable_when_detection_order_changes() -> None:
    tracker = NativeByteTracker(track_buffer=3)

    first = tracker.update(
        _results(
            ([10, 10, 50, 110], 0.9, 0),
            ([150, 10, 190, 110], 0.9, 0),
        )
    )
    second = tracker.update(
        _results(
            ([145, 10, 185, 110], 0.9, 0),
            ([15, 10, 55, 110], 0.9, 0),
        )
    )

    assert _by_left_edge(first) == _by_left_edge(second)


def test_low_confidence_detection_recovers_track_but_does_not_start_one() -> None:
    tracker = NativeByteTracker(
        track_high_thresh=0.5,
        track_low_thresh=0.1,
        new_track_thresh=0.5,
        track_buffer=3,
    )

    first = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)))
    recovered = tracker.update(_results(([12, 10, 52, 110], 0.2, 0)))
    tracker.reset()
    low_only = tracker.update(_results(([10, 10, 50, 110], 0.2, 0)))

    assert int(first[0, 4]) == int(recovered[0, 4])
    assert low_only.shape == (0, 8)


def test_track_recovers_within_buffer_and_expires_after_buffer() -> None:
    tracker = NativeByteTracker(track_buffer=2)

    first = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)))
    first_id = int(first[0, 4])
    tracker.update(_results())
    recovered = tracker.update(_results(([11, 10, 51, 110], 0.9, 0)))
    assert int(recovered[0, 4]) == first_id

    tracker.update(_results())
    tracker.update(_results())
    tracker.update(_results())
    restarted = tracker.update(_results(([11, 10, 51, 110], 0.9, 0)))

    assert int(restarted[0, 4]) != first_id


def test_class_mismatch_does_not_reuse_track_id() -> None:
    tracker = NativeByteTracker(track_buffer=3)

    person = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)))
    bicycle = tracker.update(_results(([11, 10, 51, 110], 0.9, 1)))

    assert int(person[0, 4]) != int(bicycle[0, 4])


def test_over_gate_pairs_cannot_hide_a_valid_low_confidence_match() -> None:
    tracker = NativeByteTracker(track_high_thresh=0.5, new_track_thresh=0.5)
    first = tracker.update(
        _results(
            ([208.788, 39.569, 298.543, 100.239], 0.9, 0),
            ([149.391, 27.863, 269.586, 129.022], 0.9, 0),
        )
    )

    recovered = tracker.update(
        _results(
            ([115.536, 52.779, 268.963, 141.201], 0.2, 0),
            ([146.803, 18.714, 226.918, 179.597], 0.2, 0),
        )
    )

    assert recovered.shape == (1, 8)
    assert int(recovered[0, 4]) == int(first[1, 4])
    assert int(recovered[0, 7]) == 0


def test_partial_assignment_prefers_exact_match_over_two_weak_matches() -> None:
    tracker = NativeByteTracker(track_high_thresh=0.5, new_track_thresh=0.5)
    first = tracker.update(
        _results(
            ([0, 20, 100, 120], 0.9, 0),
            ([20, 20, 120, 120], 0.9, 0),
        )
    )

    recovered = tracker.update(
        _results(
            ([20, 20, 120, 120], 0.2, 0),
            ([20, 40, 120, 140], 0.2, 0),
        )
    )

    assert recovered.shape == (1, 8)
    assert int(recovered[0, 4]) == int(first[1, 4])
    assert int(recovered[0, 7]) == 0


class _Detector:
    def detect(self, _frame, _prompt):
        return [
            Detection2D(
                bbox=np.asarray([10, 10, 50, 110], dtype=np.float32),
                score=0.9,
                label="person",
                class_id=0,
            )
        ]


def test_bpu_tracker_can_explicitly_use_native_backend() -> None:
    tracker = BPUTracker(_Detector(), tracker_type="native_bytetrack")

    result = tracker.track(np.zeros((120, 200, 3), dtype=np.uint8), "person")

    assert tracker.backend_name == "native_bytetrack"
    assert len(result) == 1
    assert result[0].label == "person"
    assert result[0].track_id > 0


def test_source_time_gap_predicts_motion_across_dropped_frames() -> None:
    tracker = NativeByteTracker(track_buffer=30)
    ids = []
    for step in range(8):
        timestamp = 0.1 * step
        left = 100.0 + 100.0 * timestamp  # 100 px/s
        rows = tracker.update(_results(([left, 10, left + 40, 110], 0.9, 0)), timestamp=timestamp)
        ids.append(int(rows[0, 4]))
    # 0.6 s without detections: a one-step prediction would miss this box.
    rows = tracker.update(_results(([230, 10, 270, 110], 0.9, 0)), timestamp=1.3)
    ids.append(int(rows[0, 4]))

    assert len(set(ids)) == 1


def test_lost_tracks_expire_after_source_time_not_update_count() -> None:
    tracker = NativeByteTracker(track_buffer=30)  # one second at 30 FPS
    first = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)), timestamp=0.0)
    tracker.update(_results(), timestamp=1.5)
    returned = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)), timestamp=1.6)

    assert int(returned[0, 4]) != int(first[0, 4])


def test_direct_source_time_jump_past_buffer_expires_without_empty_frame() -> None:
    from perception.tracking.native_byte_tracker import _py_byte_tracker_step

    tracker = NativeByteTracker(track_buffer=30)  # 1.0 s buffer
    first = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)), timestamp=0.0)
    jumped = tracker.update(_results(([10, 10, 50, 110], 0.9, 0)), timestamp=1.6)
    assert int(jumped[0, 4]) != int(first[0, 4])

    # Pure-Python reference step must match the Rust expiry behavior on the same jump.
    py_step0 = _py_byte_tracker_step(
        np.empty((0, 4), dtype=np.float32),
        np.empty((0, 4), dtype=np.float32),
        np.empty((0, 4), dtype=np.float32),
        np.empty((0,), dtype=np.int64),
        np.empty((0,), dtype=np.float32),
        np.empty((0,), dtype=np.int32),
        np.empty((0,), dtype=np.int32),
        np.empty((0,), dtype=np.float64),
        np.empty((0,), dtype=np.int64),
        np.asarray([[10, 10, 50, 110]], dtype=np.float32),
        np.asarray([0.9], dtype=np.float32),
        np.asarray([0], dtype=np.int32),
        np.asarray([0], dtype=np.int32),
        1.0 / 30.0,
        None,
        1,
        0.25,
        0.1,
        0.25,
        0.8,
        0.5,
        1.0,
    )
    py_step1 = _py_byte_tracker_step(
        *py_step0[1:10],
        np.asarray([[10, 10, 50, 110]], dtype=np.float32),
        np.asarray([0.9], dtype=np.float32),
        np.asarray([0], dtype=np.int32),
        np.asarray([0], dtype=np.int32),
        1.6,
        None,
        py_step0[11],
        0.25,
        0.1,
        0.25,
        0.8,
        0.5,
        1.0,
    )
    assert int(py_step1[0][0, 4]) != int(py_step0[0][0, 4])


def test_camera_motion_compensation_keeps_ids_while_the_image_pans() -> None:
    import cv2

    rng = np.random.default_rng(3)
    noise = rng.integers(0, 255, size=(240, 640)).astype(np.uint8)
    background = cv2.GaussianBlur(noise, (0, 0), 3)
    compensated, uncompensated = NativeByteTracker(), NativeByteTracker()
    ids: dict[str, set[int]] = {"compensated": set(), "uncompensated": set()}
    for step in range(4):
        shift = 60 * step  # a static person while the camera turns
        frame = np.repeat(np.roll(background, -shift, axis=1)[:, :, None], 3, axis=2)
        box = [300 - shift, 60, 340 - shift, 200]
        frame[box[1]:box[3], box[0]:box[2]] = (40, 40, 200)
        rows = compensated.update(_results((box, 0.9, 0)), frame)
        ids["compensated"].add(int(rows[0, 4]))
        rows = uncompensated.update(_results((box, 0.9, 0)))
        ids["uncompensated"].add(int(rows[0, 4]))

    assert len(ids["compensated"]) == 1
    assert len(ids["uncompensated"]) > 1


class _ThresholdedDetector:
    """A BPU-like detector that filters at its own confidence unless asked lower."""

    confidence = 0.3

    def __init__(self) -> None:
        self.scores: list[float] = []
        self.requested: list[float | None] = []

    def detect(self, _frame, _prompt, *, min_confidence=None):
        self.requested.append(min_confidence)
        threshold = self.confidence if min_confidence is None else min_confidence
        return [
            Detection2D(bbox=np.asarray([10, 10, 50, 110], dtype=np.float32), score=score,
                        label="person", class_id=0)
            for score in self.scores if score >= threshold
        ]


def test_bpu_weak_boxes_recover_a_track_but_cannot_start_one() -> None:
    detector = _ThresholdedDetector()
    tracker = BPUTracker(detector, tracker_type="native_bytetrack")
    frame = np.zeros((120, 200, 3), dtype=np.uint8)

    detector.scores = [0.2]
    assert tracker.track(frame, "person") == []  # below the detector's own confidence
    detector.scores = [0.9]
    first = tracker.track(frame, "person")
    detector.scores = [0.2]
    recovered = tracker.track(frame, "person")

    assert [item.track_id for item in recovered] == [first[0].track_id]
    assert set(detector.requested) == {0.1}
