"""Round-trip + size-budget tests for the gateway binary cloud codec."""

from __future__ import annotations

import json

import numpy as np
import pytest

from runtime.utils.binary_codec import (
    FLAG_HAS_COLOR,
    HEADER_SIZE,
    MAGIC,
    decode_pointcloud_frame,
    encode_pointcloud,
)


def _rand_cloud(n: int, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return rng.uniform(-50.0, 50.0, size=(n, 3)).astype(np.float32)


def test_header_layout_is_stable():
    buf = encode_pointcloud(_rand_cloud(128))
    assert buf[:4] == MAGIC
    assert buf[4] == 1  # version
    assert buf[5] == 0  # flags (no color)
    # 28 bytes header + 128 * 6 bytes payload
    assert len(buf) == HEADER_SIZE + 128 * 6


def test_round_trip_within_quantization_error():
    pts = _rand_cloud(2_000)
    buf = encode_pointcloud(pts, scale=0.005)
    frame = decode_pointcloud_frame(buf)
    assert frame.colors is None
    assert frame.points.shape == pts.shape
    # 5 mm scale → max error half a step plus float epsilon.
    assert np.max(np.abs(frame.points - pts)) < 0.005


def test_color_channel_round_trips():
    pts = _rand_cloud(64)
    rgb = np.tile(np.arange(64, dtype=np.uint8)[:, None], (1, 3))
    buf = encode_pointcloud(pts, colors=rgb)
    assert buf[5] & FLAG_HAS_COLOR
    frame = decode_pointcloud_frame(buf)
    assert frame.colors is not None
    np.testing.assert_array_equal(frame.colors, rgb)
    assert np.max(np.abs(frame.points - pts)) < 0.005


def test_empty_cloud_yields_header_only():
    buf = encode_pointcloud(np.empty((0, 3), dtype=np.float32))
    assert len(buf) == HEADER_SIZE
    frame = decode_pointcloud_frame(buf)
    assert frame.points.shape == (0, 3)


def test_v2_cloud_frame_preserves_viewer_frame_and_epoch_metadata():
    pts = _rand_cloud(8)
    buf = encode_pointcloud(
        pts,
        frame_id="map",
        epoch=7,
        stamp_s=12.5,
        sequence=42,
        stream_kind="scan",
    )

    decoded = decode_pointcloud_frame(buf)

    assert buf[4] == 2
    assert decoded.frame_id == "map"
    assert decoded.epoch == 7
    assert decoded.stamp_s == pytest.approx(12.5)
    assert decoded.sequence == 42
    assert decoded.stream_kind == "scan"
    assert decoded.colors is None
    assert np.max(np.abs(decoded.points - pts)) < 0.005


def test_long_outdoor_extent_does_not_saturate_int16_coordinates():
    pts = np.asarray([[0.0, 0.0, 0.0], [200.0, 0.0, 0.0]], dtype=np.float32)

    decoded = decode_pointcloud_frame(encode_pointcloud(pts, scale=0.005)).points

    assert np.max(np.abs(decoded - pts)) < 0.005


def test_very_large_extent_adapts_wire_scale_instead_of_clipping():
    pts = np.asarray([[-500.0, 0.0, 0.0], [500.0, 0.0, 0.0]], dtype=np.float32)

    decoded = decode_pointcloud_frame(encode_pointcloud(pts, scale=0.005)).points

    assert np.max(np.abs(decoded - pts)) < 0.02


def test_binary_is_dramatically_smaller_than_json():
    pts = _rand_cloud(60_000)
    binary = encode_pointcloud(pts)
    json_bytes = json.dumps(
        {"type": "map_cloud", "points": pts.flatten().tolist()},
    ).encode()
    # Binary should be at least 3x smaller than JSON for a 60k cloud.
    assert len(binary) * 3 < len(json_bytes), f"binary={len(binary)} json={len(json_bytes)}"


def test_bad_magic_raises():
    with pytest.raises(ValueError):
        decode_pointcloud_frame(b"XXXX" + b"\x00" * (HEADER_SIZE - 4))


# V2 encoding falls back to pure-Python NumPy when a loaded native library lacks the v2 symbol.
def test_v2_native_fallback(monkeypatch: pytest.MonkeyPatch):
    from runtime.utils import binary_codec

    class _V1OnlyCodec:
        has_v2 = False

    monkeypatch.setattr(binary_codec, "_load_native_codec", lambda: _V1OnlyCodec())
    pts = _rand_cloud(32, seed=5)
    buf = encode_pointcloud(pts, frame_id="map", epoch=2, sequence=9, stamp_s=4.25, stream_kind="scan")
    decoded = decode_pointcloud_frame(buf)
    assert decoded.frame_id == "map"
    assert decoded.epoch == 2
    assert decoded.sequence == 9
    assert decoded.stream_kind == "scan"
    assert np.max(np.abs(decoded.points - pts)) < 0.005


# Native lingtu_encode_pointcloud_v2 output must match Python reference byte-for-byte across variants.
def test_native_v2_byte_parity(monkeypatch: pytest.MonkeyPatch):
    from runtime.utils import binary_codec

    binary_codec._load_native_codec.cache_clear()
    native = binary_codec._load_native_codec()
    if native is None or not native.has_v2:
        pytest.skip("native pointcloud_codec library with v2 symbol not built in this environment")

    rng = np.random.default_rng(99)
    cases = [
        ("empty", np.empty((0, 3), dtype=np.float32), None, "map", 1, 0.0, 0, "reset", 0.005),
        ("xyz_only", _rand_cloud(512, seed=1), None, "map", 3, 12.5, 42, "scan", 0.005),
        (
            "xyz_rgb",
            _rand_cloud(512, seed=2),
            rng.integers(0, 256, size=(512, 3), dtype=np.uint8),
            "odom",
            7,
            99.75,
            100,
            "map",
            0.005,
        ),
        (
            "xyzi_4col",
            rng.uniform(-40.0, 40.0, size=(256, 4)).astype(np.float32),
            None,
            "base_link",
            4,
            1.25,
            5,
            "cloud",
            0.003,
        ),
        (
            "adaptive_scale_large",
            np.asarray([[-500.0, -10.0, 1.0], [500.0, 20.0, 3.0], [12.345, -67.89, 2.5]], dtype=np.float32),
            None,
            "地图/map",
            9,
            123456.789,
            88,
            "map",
            0.005,
        ),
        ("empty_frame_id", _rand_cloud(64, seed=3), None, "", 0, 0.0, 1, "cloud", 0.005),
        ("max_frame_id", _rand_cloud(16, seed=4), None, "f" * 255, 0xFFFFFFFF, -5.5, 0xFFFFFFFF, "scan", 0.01),
    ]

    for name, pts, colors, fid, epoch, stamp_s, seq, kind, scale in cases:
        monkeypatch.setattr(binary_codec, "_load_native_codec", lambda n=native: n)
        native_buf = encode_pointcloud(
            pts,
            scale=scale,
            colors=colors,
            frame_id=fid,
            epoch=epoch,
            stamp_s=stamp_s,
            sequence=seq,
            stream_kind=kind,
        )
        monkeypatch.setattr(binary_codec, "_load_native_codec", lambda: None)
        py_buf = encode_pointcloud(
            pts,
            scale=scale,
            colors=colors,
            frame_id=fid,
            epoch=epoch,
            stamp_s=stamp_s,
            sequence=seq,
            stream_kind=kind,
        )
        assert native_buf == py_buf, f"byte mismatch on v2 case {name!r}"

    # Non-finite coordinates and invalid metadata raise ValueError identically on native v2.
    monkeypatch.setattr(binary_codec, "_load_native_codec", lambda: native)
    bad_pts = np.asarray([[1.0, float("nan"), 0.0]], dtype=np.float32)
    with pytest.raises(ValueError, match="non-finite"):
        encode_pointcloud(bad_pts, frame_id="map")
    with pytest.raises(ValueError, match="stream kind"):
        encode_pointcloud(_rand_cloud(4), frame_id="map", stream_kind="unknown")
    with pytest.raises(ValueError, match="255"):
        encode_pointcloud(_rand_cloud(4), frame_id="x" * 256)
