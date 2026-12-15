"""Dependency-light, detector-agnostic multi-object tracking for the BPU path.

The association strategy follows the central idea from ByteTrack: associate
high-confidence detections first, then use low-confidence detections to recover
existing tracks without allowing those detections to create new tracks.  This
is a clean LingTu implementation backed by Rust ``lingtu_vision_core`` with a
NumPy/SciPy fallback; it does not require Ultralytics, PyTorch, CUDA, or ROS.

Reference: Zhang et al., "ByteTrack: Multi-Object Tracking by Associating Every
Detection Box" (ECCV 2022), https://github.com/FoundationVision/ByteTrack

Motion is predicted over the elapsed source time when callers supply frame
timestamps, so irregular and dropped frames do not stall the prediction. When a
frame is supplied, global camera motion is removed before association, as in
BoT-SORT's camera-motion compensation (Aharon et al., 2022,
https://github.com/NirAharon/BoT-SORT); a rotating robot otherwise moves every
box off its prediction and fragments track IDs.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy.optimize import linear_sum_assignment

from kernels.perception.vision_core.loader import load_vision_fn


def _iou_matrix(track_boxes: np.ndarray, detection_boxes: np.ndarray) -> np.ndarray:
    """Return pairwise IoU for two xyxy box arrays."""
    if len(track_boxes) == 0 or len(detection_boxes) == 0:
        return np.empty((len(track_boxes), len(detection_boxes)), dtype=np.float32)

    top_left = np.maximum(track_boxes[:, None, :2], detection_boxes[None, :, :2])
    bottom_right = np.minimum(track_boxes[:, None, 2:], detection_boxes[None, :, 2:])
    intersection_wh = np.maximum(0.0, bottom_right - top_left)
    intersection = intersection_wh[..., 0] * intersection_wh[..., 1]

    track_wh = np.maximum(0.0, track_boxes[:, 2:] - track_boxes[:, :2])
    detection_wh = np.maximum(0.0, detection_boxes[:, 2:] - detection_boxes[:, :2])
    track_area = track_wh[:, 0] * track_wh[:, 1]
    detection_area = detection_wh[:, 0] * detection_wh[:, 1]
    union = track_area[:, None] + detection_area[None, :] - intersection
    return np.divide(
        intersection,
        union,
        out=np.zeros_like(intersection, dtype=np.float32),
        where=union > 1e-6,
    )


def _associate_boxes(
    track_boxes: np.ndarray,
    track_classes: np.ndarray,
    detection_boxes: np.ndarray,
    detection_classes: np.ndarray,
    max_cost: float,
) -> tuple[list[tuple[int, int]], list[int], list[int]]:
    """Compute class-gated IoU cost and minimum-cost partial assignment."""
    if (
        track_boxes.ndim != 2
        or detection_boxes.ndim != 2
        or track_boxes.shape[1] < 4
        or detection_boxes.shape[1] < 4
        or track_classes.ndim != 1
        or detection_classes.ndim != 1
    ):
        return [], list(range(len(track_boxes))), list(range(len(detection_boxes)))

    track_count = min(len(track_boxes), len(track_classes))
    detection_count = min(len(detection_boxes), len(detection_classes))
    if track_count == 0 or detection_count == 0:
        return [], list(range(track_count)), list(range(detection_count))
    if not math.isfinite(max_cost):
        raise ValueError("max_cost must be finite")

    t_boxes = np.asarray(track_boxes[:track_count, :4], dtype=np.float32)
    d_boxes = np.asarray(detection_boxes[:detection_count, :4], dtype=np.float32)
    if not (np.isfinite(t_boxes).all() and np.isfinite(d_boxes).all()):
        raise ValueError("boxes must contain finite coordinates")

    cost = 1.0 - _iou_matrix(t_boxes, d_boxes)
    t_cls = np.asarray(track_classes[:track_count], dtype=np.int32)
    d_cls = np.asarray(detection_classes[:detection_count], dtype=np.int32)
    cost[t_cls[:, None] != d_cls[None, :]] = 1e6

    assignment_cost = np.full(
        (track_count + detection_count, track_count + detection_count),
        max_cost / 2.0,
        dtype=np.float64,
    )
    assignment_cost[:track_count, :detection_count] = cost
    assignment_cost[track_count:, detection_count:] = 0.0
    row_indices, column_indices = linear_sum_assignment(assignment_cost)

    matches: list[tuple[int, int]] = []
    matched_tracks: set[int] = set()
    matched_detections: set[int] = set()
    for row, column in zip(row_indices.tolist(), column_indices.tolist()):
        if row >= track_count or column >= detection_count:
            continue
        if float(cost[row, column]) > max_cost:
            continue
        matches.append((row, column))
        matched_tracks.add(row)
        matched_detections.add(column)

    return (
        matches,
        [i for i in range(track_count) if i not in matched_tracks],
        [j for j in range(detection_count) if j not in matched_detections],
    )


@dataclass
class _NativeTrack:
    track_id: int
    bbox: np.ndarray
    score: float
    class_id: int
    det_idx: int
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(4, dtype=np.float32))  # pixels/s
    unobserved_s: float = 0.0
    hits: int = 1
    is_activated: bool = True
    _observed_bbox: np.ndarray | None = field(default=None, repr=False)

    def __post_init__(self) -> None:
        if self._observed_bbox is None:
            self._observed_bbox = self.bbox.copy()

    def predict(self, dt: float) -> None:
        self.bbox = (self.bbox + self.velocity * np.float32(dt)).astype(np.float32, copy=False)
        self.unobserved_s += dt
        self.is_activated = False

    def apply_camera_motion(self, transform: np.ndarray) -> None:
        """Move the box, its last observation and its velocity with the camera image."""
        rotation, translation = transform[:, :2], transform[:, 2]

        def warp(box: np.ndarray) -> np.ndarray:
            corners = box.reshape(2, 2) @ rotation.T + translation
            return np.concatenate([corners.min(axis=0), corners.max(axis=0)]).astype(np.float32)

        self.bbox = warp(self.bbox)
        self._observed_bbox = warp(self._observed_bbox)
        self.velocity = (self.velocity.reshape(2, 2) @ rotation.T).reshape(4).astype(np.float32)

    def update(self, bbox: np.ndarray, score: float, det_idx: int) -> None:
        if self.unobserved_s > 0.0:
            measured_velocity = (bbox.astype(np.float64) - self._observed_bbox.astype(np.float64)) / self.unobserved_s
            self.velocity = (0.7 * self.velocity.astype(np.float64) + 0.3 * measured_velocity).astype(np.float32)
        self.bbox = bbox.astype(np.float32, copy=True)
        self._observed_bbox = self.bbox.copy()
        self.score = float(score)
        self.det_idx = int(det_idx)
        self.unobserved_s = 0.0
        self.hits += 1
        self.is_activated = True


def _py_byte_tracker_step(
    track_bboxes: np.ndarray,
    track_obs_bboxes: np.ndarray,
    track_velocities: np.ndarray,
    track_ids: np.ndarray,
    track_scores: np.ndarray,
    track_classes: np.ndarray,
    track_det_indices: np.ndarray,
    track_unobserved_s: np.ndarray,
    track_hits: np.ndarray,
    det_boxes: np.ndarray,
    det_scores: np.ndarray,
    det_classes: np.ndarray,
    orig_indices: np.ndarray,
    dt: float,
    camera_transform: np.ndarray | None,
    next_track_id: int,
    track_high_thresh: float,
    track_low_thresh: float,
    new_track_thresh: float,
    match_thresh: float,
    low_match_thresh: float,
    max_unobserved_s: float,
):
    """Pure-Python reference for a full ByteTrack predict + two-stage match + update step."""
    if not math.isfinite(dt) or dt < 0.0:
        raise ValueError("dt must be finite and non-negative")

    t_ids = np.asarray(track_ids, dtype=np.int64).reshape(-1)
    t_cnt = len(t_ids)
    tracks: list[_NativeTrack] = []
    if t_cnt > 0:
        t_bb = np.asarray(track_bboxes, dtype=np.float32).reshape(t_cnt, 4)
        t_obs = np.asarray(track_obs_bboxes, dtype=np.float32).reshape(t_cnt, 4)
        t_vel = np.asarray(track_velocities, dtype=np.float32).reshape(t_cnt, 4)
        t_sc = np.asarray(track_scores, dtype=np.float32).reshape(t_cnt)
        t_cls = np.asarray(track_classes, dtype=np.int32).reshape(t_cnt)
        t_det = np.asarray(track_det_indices, dtype=np.int32).reshape(t_cnt)
        t_unobs = np.asarray(track_unobserved_s, dtype=np.float64).reshape(t_cnt)
        t_hits = np.asarray(track_hits, dtype=np.int64).reshape(t_cnt)
        for i in range(t_cnt):
            tracks.append(
                _NativeTrack(
                    track_id=int(t_ids[i]),
                    bbox=t_bb[i].copy(),
                    score=float(t_sc[i]),
                    class_id=int(t_cls[i]),
                    det_idx=int(t_det[i]),
                    velocity=t_vel[i].copy(),
                    unobserved_s=float(t_unobs[i]),
                    hits=int(t_hits[i]),
                    is_activated=False,
                    _observed_bbox=t_obs[i].copy(),
                )
            )

    boxes = np.asarray(det_boxes, dtype=np.float32).reshape(-1, 4)
    scores = np.asarray(det_scores, dtype=np.float32).reshape(-1)
    classes = np.asarray(det_classes, dtype=np.int32).reshape(-1)
    orig = np.asarray(orig_indices, dtype=np.int32).reshape(-1)
    xf = None if camera_transform is None else np.asarray(camera_transform, dtype=np.float32).reshape(2, 3)

    for track in tracks:
        track.predict(dt)
        if xf is not None:
            track.apply_camera_motion(xf)
    tracks = [t for t in tracks if t.unobserved_s <= max_unobserved_s + 1e-9]

    high_indices = np.flatnonzero(scores >= track_high_thresh).tolist()
    low_indices = np.flatnonzero((scores >= track_low_thresh) & (scores < track_high_thresh)).tolist()

    def _assoc_subset(t_idx: list[int], d_idx: list[int], max_cost: float):
        if not t_idx or not d_idx:
            return [], list(t_idx), list(d_idx)
        tb = np.asarray([tracks[i].bbox for i in t_idx], dtype=np.float32)
        tc = np.asarray([tracks[i].class_id for i in t_idx], dtype=np.int32)
        db = np.ascontiguousarray(boxes[d_idx], dtype=np.float32)
        dc = np.ascontiguousarray(classes[d_idx], dtype=np.int32)
        lm, lut, lud = _py_associate_boxes(tb, tc, db, dc, float(max_cost))
        return (
            [(t_idx[r], d_idx[c]) for r, c in lm],
            [t_idx[r] for r in lut],
            [d_idx[c] for c in lud],
        )

    unmatched_tracks = list(range(len(tracks)))
    high_matches, unmatched_tracks, unmatched_high = _assoc_subset(unmatched_tracks, high_indices, match_thresh)
    for ti, di in high_matches:
        tracks[ti].update(boxes[di], float(scores[di]), int(orig[di]))

    low_matches, _, _ = _assoc_subset(unmatched_tracks, low_indices, low_match_thresh)
    for ti, di in low_matches:
        tracks[ti].update(boxes[di], float(scores[di]), int(orig[di]))

    nid = int(next_track_id)
    for di in unmatched_high:
        if float(scores[di]) < new_track_thresh:
            continue
        tracks.append(
            _NativeTrack(
                track_id=nid,
                bbox=boxes[di].copy(),
                score=float(scores[di]),
                class_id=int(classes[di]),
                det_idx=int(orig[di]),
            )
        )
        nid += 1

    active = sorted((t for t in tracks if t.is_activated), key=lambda t: t.track_id)
    if active:
        active_rows = np.asarray(
            [
                [*t.bbox.tolist(), float(t.track_id), t.score, float(t.class_id), float(t.det_idx)]
                for t in active
            ],
            dtype=np.float32,
        )
    else:
        active_rows = np.empty((0, 8), dtype=np.float32)

    n = len(tracks)
    if n == 0:
        return (
            active_rows,
            np.empty((0, 4), dtype=np.float32),
            np.empty((0, 4), dtype=np.float32),
            np.empty((0, 4), dtype=np.float32),
            np.empty((0,), dtype=np.int64),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.int32),
            np.empty((0,), dtype=np.int32),
            np.empty((0,), dtype=np.float64),
            np.empty((0,), dtype=np.int64),
            np.empty((0,), dtype=bool),
            nid,
        )

    return (
        active_rows,
        np.asarray([t.bbox for t in tracks], dtype=np.float32),
        np.asarray([t._observed_bbox for t in tracks], dtype=np.float32),
        np.asarray([t.velocity for t in tracks], dtype=np.float32),
        np.asarray([t.track_id for t in tracks], dtype=np.int64),
        np.asarray([t.score for t in tracks], dtype=np.float32),
        np.asarray([t.class_id for t in tracks], dtype=np.int32),
        np.asarray([t.det_idx for t in tracks], dtype=np.int32),
        np.asarray([t.unobserved_s for t in tracks], dtype=np.float64),
        np.asarray([t.hits for t in tracks], dtype=np.int64),
        np.asarray([t.is_activated for t in tracks], dtype=bool),
        nid,
    )


class _CameraMotion:
    """Global image translation between consecutive frames by phase correlation.

    Robot yaw and pitch move the whole image almost uniformly. Phase correlation
    recovers that shift beyond the range of local optical flow; the detected
    people are blanked so that their own motion does not dominate.
    """

    DOWNSCALE = 2
    MIN_RESPONSE = 0.3  # correlation peak; unrelated images measure about 0.07

    def __init__(self) -> None:
        self._previous: np.ndarray | None = None
        self._window_shape: tuple[int, int] | None = None
        self._window: np.ndarray | None = None

    def estimate(self, frame: np.ndarray, boxes: np.ndarray) -> np.ndarray:
        """Return the 2x3 transform from the previous frame; identity when unknown."""
        import cv2

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        gray = cv2.resize(gray, (gray.shape[1] // self.DOWNSCALE, gray.shape[0] // self.DOWNSCALE))
        gray = gray.astype(np.float32)
        fill = float(gray.mean())
        for x1, y1, x2, y2 in (np.asarray(boxes, dtype=np.float32) / self.DOWNSCALE).astype(int):
            gray[max(0, y1) : max(0, y2 + 1), max(0, x1) : max(0, x2 + 1)] = fill
        transform = np.eye(2, 3, dtype=np.float32)
        if self._previous is not None and self._previous.shape == gray.shape:
            win_shape = (gray.shape[1], gray.shape[0])
            if self._window_shape != win_shape or self._window is None:
                self._window = cv2.createHanningWindow(win_shape, cv2.CV_32F)
                self._window_shape = win_shape
            (dx, dy), response = cv2.phaseCorrelate(self._previous, gray, self._window)
            if response >= self.MIN_RESPONSE:
                transform[:, 2] = (dx * self.DOWNSCALE, dy * self.DOWNSCALE)
        self._previous = gray
        return transform

    def reset(self) -> None:
        self._previous = None


class TrackerInput:
    """Adapter exposing Detection2D sequences to NativeByteTracker and Ultralytics trackers."""

    def __init__(
        self,
        detections: Sequence[Any],
        *,
        default_class_id: int = -1,
        single_class: bool = False,
    ) -> None:
        n = len(detections)
        if n == 0:
            self.conf = np.empty((0,), dtype=np.float32)
            self.cls = np.empty((0,), dtype=np.float32)
            self._xyxy = np.empty((0, 4), dtype=np.float32)
            self._orig_indices = np.empty((0,), dtype=np.int32)
        else:
            self.conf = np.asarray([float(d.score) for d in detections], dtype=np.float32)
            if single_class:
                self.cls = np.zeros(n, dtype=np.float32)
            else:
                self.cls = np.asarray(
                    [int(getattr(d, "class_id", default_class_id)) if int(getattr(d, "class_id", default_class_id)) >= 0 else 0 for d in detections],
                    dtype=np.float32,
                )
            self._xyxy = np.vstack([np.asarray(d.bbox, dtype=np.float32).reshape(4) for d in detections])
            self._orig_indices = np.arange(n, dtype=np.int32)

    @property
    def xywh(self) -> np.ndarray:
        if len(self._xyxy) == 0:
            return np.empty((0, 4), dtype=np.float32)
        x1, y1, x2, y2 = self._xyxy[:, 0], self._xyxy[:, 1], self._xyxy[:, 2], self._xyxy[:, 3]
        return np.stack([(x1 + x2) / 2.0, (y1 + y2) / 2.0, x2 - x1, y2 - y1], axis=-1)

    @property
    def xyxy(self) -> np.ndarray:
        return self._xyxy

    def __len__(self) -> int:
        return len(self.conf)

    def __getitem__(self, mask: Any) -> TrackerInput:
        subset = TrackerInput.__new__(TrackerInput)
        subset.conf = self.conf[mask]
        subset.cls = self.cls[mask]
        subset._xyxy = self._xyxy[mask]
        subset._orig_indices = np.asarray(self._orig_indices[mask], dtype=np.int32)
        return subset

    def to_records(self) -> list[dict[str, Any]]:
        """Serialize input rows prior to tracker association."""
        return [
            {
                "bbox_xyxy": [float(value) for value in self._xyxy[index]],
                "score": float(self.conf[index]),
                "class_id": int(self.cls[index]),
                "detection_index": int(self._orig_indices[index]),
            }
            for index in range(len(self._xyxy))
        ]


class NativeByteTracker:
    """Small ByteTrack-style tracker with a BOTSORT-compatible update surface."""

    def __init__(
        self,
        *,
        frame_rate: int = 30,
        track_high_thresh: float = 0.25,
        track_low_thresh: float = 0.1,
        new_track_thresh: float = 0.25,
        track_buffer: int = 30,
        match_thresh: float = 0.8,
        low_match_thresh: float = 0.5,
    ) -> None:
        if not 0.0 <= track_low_thresh <= track_high_thresh <= 1.0:
            raise ValueError("expected 0 <= track_low_thresh <= track_high_thresh <= 1")
        if not 0.0 <= new_track_thresh <= 1.0:
            raise ValueError("new_track_thresh must be between 0 and 1")
        if track_buffer < 0:
            raise ValueError("track_buffer must be non-negative")

        self.track_high_thresh = float(track_high_thresh)
        self.track_low_thresh = float(track_low_thresh)
        self.new_track_thresh = float(new_track_thresh)
        self.match_thresh = float(match_thresh)
        self.low_match_thresh = float(low_match_thresh)
        self.frame_period_s = 1.0 / float(frame_rate)
        # ByteTrack keeps a lost track for `track_buffer` frames at 30 FPS.
        self.max_unobserved_s = max(0, int(round(track_buffer * frame_rate / 30.0))) * self.frame_period_s

        self._camera_motion = _CameraMotion()
        self._init_empty_state()

    def _init_empty_state(self) -> None:
        self._track_bboxes = np.empty((0, 4), dtype=np.float32)
        self._track_obs_bboxes = np.empty((0, 4), dtype=np.float32)
        self._track_velocities = np.empty((0, 4), dtype=np.float32)
        self._track_ids = np.empty((0,), dtype=np.int64)
        self._track_scores = np.empty((0,), dtype=np.float32)
        self._track_classes = np.empty((0,), dtype=np.int32)
        self._track_det_indices = np.empty((0,), dtype=np.int32)
        self._track_unobserved_s = np.empty((0,), dtype=np.float64)
        self._track_hits = np.empty((0,), dtype=np.int64)
        self._track_is_activated = np.empty((0,), dtype=bool)
        self._next_track_id = 1
        self._last_timestamp: float | None = None

    @property
    def tracked_stracks(self) -> list[_NativeTrack]:
        """Materialize active/lost track views for BOTSORT-compatible callers."""
        return [
            _NativeTrack(
                track_id=int(self._track_ids[i]),
                bbox=self._track_bboxes[i].copy(),
                score=float(self._track_scores[i]),
                class_id=int(self._track_classes[i]),
                det_idx=int(self._track_det_indices[i]),
                velocity=self._track_velocities[i].copy(),
                unobserved_s=float(self._track_unobserved_s[i]),
                hits=int(self._track_hits[i]),
                is_activated=bool(self._track_is_activated[i]),
                _observed_bbox=self._track_obs_bboxes[i].copy(),
            )
            for i in range(len(self._track_ids))
        ]

    def update(self, results, frame=None, *, timestamp: float | None = None) -> np.ndarray:
        """Update tracker and return rows compatible with Ultralytics trackers.

        Each returned row is ``[x1, y1, x2, y2, track_id, score, class_id,
        original_detection_index]``. Only tracks observed in the current frame
        are returned; temporarily lost tracks remain internal for recovery.
        ``timestamp`` is the frame's source time in seconds; without it each
        update advances one nominal frame period.
        """
        boxes = np.asarray(results.xyxy, dtype=np.float32).reshape(-1, 4)
        scores = np.asarray(results.conf, dtype=np.float32).reshape(-1)
        classes = np.asarray(results.cls, dtype=np.int32).reshape(-1)
        original_indices = np.asarray(getattr(results, "_orig_indices", np.arange(len(scores))), dtype=np.int32)

        dt = self.frame_period_s
        if timestamp is not None:
            if self._last_timestamp is not None:
                dt = max(0.0, float(timestamp) - self._last_timestamp)
            self._last_timestamp = float(timestamp)
        transform = None if frame is None else self._camera_motion.estimate(frame, boxes)

        (
            active_rows,
            self._track_bboxes,
            self._track_obs_bboxes,
            self._track_velocities,
            self._track_ids,
            self._track_scores,
            self._track_classes,
            self._track_det_indices,
            self._track_unobserved_s,
            self._track_hits,
            self._track_is_activated,
            self._next_track_id,
        ) = _byte_tracker_step(
            self._track_bboxes,
            self._track_obs_bboxes,
            self._track_velocities,
            self._track_ids,
            self._track_scores,
            self._track_classes,
            self._track_det_indices,
            self._track_unobserved_s,
            self._track_hits,
            boxes,
            scores,
            classes,
            original_indices,
            float(dt),
            transform,
            int(self._next_track_id),
            self.track_high_thresh,
            self.track_low_thresh,
            self.new_track_thresh,
            self.match_thresh,
            self.low_match_thresh,
            self.max_unobserved_s,
        )
        return active_rows

    def reset(self) -> None:
        self._init_empty_state()
        self._camera_motion.reset()


_py_associate_boxes = _associate_boxes
_associate_boxes = load_vision_fn("associate_boxes", _py_associate_boxes)
_byte_tracker_step = load_vision_fn("byte_tracker_step", _py_byte_tracker_step)
