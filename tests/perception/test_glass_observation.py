from __future__ import annotations

from types import SimpleNamespace

import numpy as np

from perception.backends import RgbdObservationSource
from perception.detection.detector_base import Detection2D
from perception.glass_observation import (
    GLASS_OBSERVATION_SCHEMA,
    build_glass_payload,
    encode_mask_rle,
)
from perception.pipeline import PerceptionPipeline, PerceptionSettings
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def _decode_rle(width: int, height: int, runs: tuple[int, ...]) -> np.ndarray:
    flat = np.zeros(width * height, dtype=bool)
    cursor = 0
    val = False
    for run in runs:
        if val and run > 0:
            flat[cursor : cursor + run] = True
        cursor += run
        val = not val
    return flat.reshape((height, width))


class _GlassDetector:
    def load_model(self) -> None:
        pass

    def detect(self, _image: np.ndarray, _prompt: str) -> list[Detection2D]:
        mask = np.zeros((120, 160), dtype=np.uint8)
        for u in range(30, 130):
            v_bot = min(115, 70 + (u - 30) // 4)
            mask[20:v_bot, u] = 1
        return [
            Detection2D(
                bbox=np.array([30.0, 20.0, 130.0, 95.0], dtype=np.float32),
                score=0.88,
                label="glass wall",
                mask=mask,
            )
        ]

    def shutdown(self) -> None:
        pass


class _FailingTracker:
    def __init__(self, cached: list[Detection2D]) -> None:
        self._last_dets = cached

    def track(self, *_args, **_kwargs):
        raise RuntimeError("tracker_timeout")


def _make_frame(*, depth_zeros: bool = True, ts: float = 12.5) -> SimpleNamespace:
    rng = np.random.default_rng(7)
    color_data = rng.integers(0, 255, size=(120, 160, 3), dtype=np.uint8)
    depth_data = (
        np.zeros((120, 160), dtype=np.uint16)
        if depth_zeros
        else np.full((120, 160), 2000, dtype=np.uint16)
    )
    return SimpleNamespace(
        color=Image(
            data=color_data,
            format=ImageFormat.BGR,
            ts=ts,
            frame_id="camera_color_optical_frame",
        ),
        depth=Image(
            data=depth_data,
            format=ImageFormat.DEPTH_U16,
            ts=ts - 0.004,
            frame_id="camera_depth_optical_frame",
        ),
        intrinsics=CameraIntrinsics(
            fx=615.0,
            fy=615.0,
            cx=80.0,
            cy=60.0,
            width=160,
            height=120,
            depth_scale=0.001,
            ts=ts,
            frame_id="camera_color_optical_frame",
        ),
        timestamp=ts,
        frame_id="map",
        source_generation=2,
        map_id="office",
        content_epoch=1,
        map_from_body=np.eye(4),
        map_from_camera=np.eye(4),
    )


def test_rle_roundtrip_preserves_angled_bottom_contour() -> None:
    mask = np.zeros((120, 160), dtype=np.uint8)
    for u in range(24, 136):
        v_bot = min(114, 65 + (u - 24) // 3)
        mask[18:v_bot, u] = 1
    w, h, runs = encode_mask_rle(mask)
    assert (w, h) == (160, 120)
    decoded = _decode_rle(w, h, runs)
    assert np.array_equal(decoded, mask > 0)


def test_rgbd_source_taps_glass_before_depth_drop_and_excludes_stale_cache() -> None:
    det = _GlassDetector()
    source = RgbdObservationSource(det, min_depth=0.3, max_depth=6.0, u16_depth_scale=0.001)
    source.load()
    frame = _make_frame(depth_zeros=True)

    batch = source.observe(frame, "glass wall . door")
    assert len(batch.detections) == 0
    assert len(batch.glass_observations) == 1
    inst = batch.glass_observations[0]
    assert inst.label == "glass wall"
    assert inst.mask_w == 160 and inst.mask_h == 120 and len(inst.mask_rle) > 4

    payload = build_glass_payload(frame, batch.glass_observations)
    assert payload["schema"] == GLASS_OBSERVATION_SCHEMA
    assert payload["stamp_s"] == 12.5
    assert payload["depth_stamp_s"] == 12.5 - 0.004
    assert payload["image_w"] == 160
    assert payload["image_h"] == 120
    assert "width" not in payload and "height" not in payload
    assert payload["intrinsics"]["fx"] == 615.0
    assert payload["intrinsics"]["depth_scale"] == 0.001
    assert len(payload["instances"]) == 1

    # Stale tracker cache fallback must never emit glass observations.
    cached_src = RgbdObservationSource(
        det,
        min_depth=0.3,
        max_depth=6.0,
        u16_depth_scale=0.001,
        detector_tracker=_FailingTracker(det.detect(frame.color.data, "")),
    )
    cached_src.load()
    stale_batch = cached_src.observe(frame, "glass wall")
    assert stale_batch.glass_observations == ()


def test_pipeline_keeps_glass_observations_when_projection_empty() -> None:
    source = RgbdObservationSource(
        _GlassDetector(),
        min_depth=0.3,
        max_depth=6.0,
        u16_depth_scale=0.001,
    )
    pipe = PerceptionPipeline(PerceptionSettings(laplacian_threshold=1.0), source)
    pipe.setup()
    stage = pipe.observe_frame(_make_frame(depth_zeros=True))
    assert stage.reason == "projection_empty"
    assert len(stage.glass_observations) == 1
    pipe.close()
