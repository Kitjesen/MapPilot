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
    assert "plane_3d" not in payload["instances"][0]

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


def test_glass_publisher_enabled_property_and_empty_heartbeat(monkeypatch) -> None:
    import time
    from perception.glass_observation import GlassObservationPublisher
    from perception.module import PerceptionModule

    pub = GlassObservationPublisher(enabled=True)
    assert pub.enabled is True
    assert pub.ready is True

    published: list[dict] = []

    class _EmptySource:
        name = "mock_empty"

        def load(self) -> None:
            pass

        def observe(self, _frame, _prompt: str):
            from perception.backends import ObservationBatch

            return ObservationBatch((), observed_count=0, glass_observations=())

        def health(self) -> dict:
            return {"backend": self.name, "loaded": True}

        def close(self) -> None:
            pass

    mod = PerceptionModule(
        settings=PerceptionSettings(laplacian_threshold=0.0),
        detector=_EmptySource(),
        camera_to_body=np.eye(4),
        skip_frames=1,
        max_rgbd_skew_s=0.1,
        max_odom_age_s=0.5,
        max_map_odom_age_s=0.5,
        publish_glass_zenoh=True,
    )
    monkeypatch.setattr(mod._glass_publisher, "publish", lambda payload: published.append(payload) or True)
    mod.setup()
    mod._accepting = True
    mod._running = True
    assert mod.health()["glass_publisher_ready"] is True

    # First empty frame triggers heartbeat; second after interval sends another empty frame
    # so Rust verify_segments_multiview receives >=2 moved negative viewpoints.
    f1 = _make_frame(depth_zeros=False, ts=100.0)
    f1.context_revision = mod._synchronizer.context_revision()
    f2 = _make_frame(depth_zeros=False, ts=100.5)
    f2.context_revision = mod._synchronizer.context_revision()
    stage_ok = SimpleNamespace(outcome=None, reason="", glass_observations=(), glass_throttled=False)
    stage_err = SimpleNamespace(outcome=SimpleNamespace(status="failed"), reason="detector_error", glass_observations=(), glass_throttled=False)

    mod._publish_glass_stage(f1, stage_err)
    assert len(published) == 0  # Errors must never emit clear-space evidence.

    # Blurry frame without positive glass must NOT emit empty clear-space heartbeat.
    stage_blur_empty = SimpleNamespace(
        outcome=SimpleNamespace(status="dropped"),
        reason="blurry_image",
        glass_observations=(),
        glass_throttled=False,
    )
    mod._publish_glass_stage(f1, stage_blur_empty)
    assert len(published) == 0

    # `projection_empty` with 2D glass observation MUST still publish the glass instance!
    from perception.glass_observation import GlassInstance2D

    glass_inst = GlassInstance2D(instance_id=1, label="glass_wall", confidence=0.9, bbox=(20.0, 20.0, 120.0, 100.0))
    f0 = _make_frame(depth_zeros=True, ts=99.5)
    f0.context_revision = mod._synchronizer.context_revision()
    stage_proj_empty = SimpleNamespace(
        outcome=SimpleNamespace(status="dropped"),
        reason="projection_empty",
        glass_observations=(glass_inst,),
        glass_throttled=False,
    )
    mod._publish_glass_stage(f0, stage_proj_empty)
    assert len(published) == 1
    assert len(published[-1]["instances"]) == 1

    mod._publish_glass_stage(f1, stage_ok)
    assert len(published) == 2
    assert published[-1]["instances"] == []

    # Backdate heartbeat timer and send second moved empty frame.
    mod._last_empty_glass_pub_s = time.monotonic() - 1.0
    mod._publish_glass_stage(f2, stage_ok)
    assert len(published) == 3
    assert published[-1]["instances"] == []
    mod._close_pipeline_once()


def test_frame_sync_interpolates_pose_during_turn() -> None:
    import math
    from perception.frames import _interpolated_pose_matrix
    from runtime.msgs.geometry import Pose, Quaternion, Vector3
    from runtime.msgs.nav import Odometry

    yaw1 = math.radians(60.0)
    o0 = Odometry(
        ts=10.0,
        frame_id="map",
        pose=Pose(position=Vector3(0.0, 0.0, 0.4), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
    )
    o1 = Odometry(
        ts=10.1,
        frame_id="map",
        pose=Pose(
            position=Vector3(1.0, 0.0, 0.4),
            orientation=Quaternion(0.0, 0.0, math.sin(0.5 * yaw1), math.cos(0.5 * yaw1)),
        ),
    )
    mat = _interpolated_pose_matrix([o0, o1], o0, 10.05, max_span_s=0.25)
    assert abs(float(mat[0, 3]) - 0.5) < 1e-6
    mid_yaw = math.atan2(float(mat[1, 0]), float(mat[0, 0]))
    assert abs(mid_yaw - math.radians(30.0)) < 1e-4


def test_onnx_fp16_dtype_and_glass_only_provider() -> None:
    from perception.backends import DetectorSpec
    from perception.glass_recon import OnnxDepthPrior
    from runtime.registry import get

    det = get("detector", "glass_only").create(DetectorSpec(name="glass_only"))
    det.load_model()
    assert det.detect(np.zeros((16, 16, 3), dtype=np.uint8), "glass") == []

    seen_dtypes: list[np.dtype] = []

    class _FakeFp16Session:
        def get_inputs(self):
            return [SimpleNamespace(name="image", type="tensor(float16)", shape=[1, 3, 28, 28])]

        def run(self, _outs, feed):
            seen_dtypes.append(feed["image"].dtype)
            return [np.ones((1, 28, 28), dtype=np.float16)]

    prior = OnnxDepthPrior(model_path="dummy.onnx")
    prior._session = _FakeFp16Session()
    prior._input_name = "image"
    prior._input_dtype = np.float16
    prior._input_hw = (28, 28)
    prior._dynamic_hw = False
    out = prior(np.zeros((48, 64, 3), dtype=np.uint8))
    assert out is not None and out.shape == (48, 64)
    assert seen_dtypes == [np.dtype(np.float16)]


def test_real_host_loads_rust_minimal_plan_stub(tmp_path) -> None:
    import json
    from lingtu.real.host import _load_plan

    # Exact JSON array schema emitted by Rust `profile.rs::compile_profile`.
    stub = {
        "identity": {
            "schema": "lingtu.run_plan.v11",
            "env": "real",
            "product": "teleop_avoid",
            "product_variant": "semantic",
            "robot": "unitree/go2",
        },
        "launch": {"controller": "systemd"},
        "processes": [{"name": "host", "target": "lt-host.service", "required": True}],
    }
    stub_path = tmp_path / "plan-stub.json"
    stub_path.write_text(json.dumps(stub), encoding="utf-8")
    plan = _load_plan({"LINGTU_RUN_PLAN": str(stub_path)})
    assert plan.env == "real"
    assert plan.product_variant == "semantic"
    assert plan.robot == "unitree/go2"
    assert plan.has_process("host")


def test_glass_mask_two_channel_logits_uses_foreground_class() -> None:
    from perception.glass_recon import OnnxGlassMaskSegmenter

    class _FakeTwoClassSess:
        def run(self, _outs, _feed):
            logits = np.zeros((1, 2, 32, 32), dtype=np.float32)
            # Class 0 (bg) high everywhere, class 1 (glass) high inside [6:26, 6:26].
            logits[0, 0, :, :] = 3.0
            logits[0, 1, :, :] = -3.0
            logits[0, 0, 6:26, 6:26] = -3.0
            logits[0, 1, 6:26, 6:26] = 3.0
            return [logits]

    seg = OnnxGlassMaskSegmenter(model_path="dummy2c.onnx")
    seg._unavailable = False
    seg._session = _FakeTwoClassSess()
    seg._input_name = "image"
    seg._input_hw = (32, 32)
    instances, mask = seg.segment(np.zeros((120, 160, 3), dtype=np.uint8))
    assert len(instances) == 1
    assert mask is not None and bool(mask[mask.shape[0] // 2, mask.shape[1] // 2])
    assert not bool(mask[0, 0])
