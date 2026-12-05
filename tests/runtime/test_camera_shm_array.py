"""Unit tests for zero-copy memoryview SHM reads into NumPy arrays."""

from __future__ import annotations

import threading
import time

import numpy as np
import pytest

from runtime.transport.camera_shm import (
    FLAG_UPRIGHT,
    FrameChanged,
    FrameStale,
    ShmFrameReader,
    ShmFrameWriter,
    StreamKind,
)


# read_latest_array decodes RGB, padded stride, 16-bit depth, NV12, and INFO without bytes copies.
def test_read_latest_array_layouts(tmp_path) -> None:
    # Unpadded RGB8
    rgb_path = tmp_path / "rgb.shm"
    rgb = np.arange(4 * 3 * 3, dtype=np.uint8).reshape(3, 4, 3)
    with ShmFrameWriter(rgb_path, stream_kind=StreamKind.COLOR, slot_capacity=rgb.nbytes) as w:
        w.publish(
            timestamp_ns=time.time_ns(),
            width=4,
            height=3,
            stride=12,
            encoding="rgb8",
            frame_id="camera_link",
            payload=rgb,
            flags=FLAG_UPRIGHT,
        )
        with ShmFrameReader(rgb_path, max_age_s=None) as r:
            snap = r.read_latest_array()
            assert snap is not None
            assert snap.upright is True
            assert snap.array.shape == (3, 4, 3)
            assert snap.array.dtype == np.uint8
            assert snap.array.flags.c_contiguous
            np.testing.assert_array_equal(snap.array, rgb)
            assert r.read_latest_array() is None

            # Verify returned array is owned (closing reader does not invalidate it).
            out_buf = np.empty((3, 4, 3), dtype=np.uint8)
            rgb2 = rgb + np.uint8(1)
            w.publish(
                timestamp_ns=time.time_ns(),
                width=4,
                height=3,
                stride=12,
                encoding="rgb8",
                frame_id="camera_link",
                payload=rgb2,
            )
            snap2 = r.read_latest_array(out=out_buf)
            assert snap2 is not None
            assert snap2.array is out_buf
            np.testing.assert_array_equal(out_buf, rgb2)
        np.testing.assert_array_equal(snap.array, rgb)

    # Padded stride RGB8 + 16UC1 depth + NV12 + INFO
    padded_path = tmp_path / "padded.shm"
    padded_rows = np.array(
        [[1, 2, 3, 4, 5, 6, 99, 98], [7, 8, 9, 10, 11, 12, 97, 96]],
        dtype=np.uint8,
    )
    with ShmFrameWriter(padded_path, stream_kind=StreamKind.COLOR, slot_capacity=64) as w:
        w.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=8,
            encoding="rgb8",
            frame_id="camera_link",
            payload=padded_rows,
        )
        with ShmFrameReader(padded_path, max_age_s=None) as r:
            snap = r.read_latest_array()
            assert snap is not None
            assert snap.array.shape == (2, 2, 3)
            assert snap.array.tolist() == [[[1, 2, 3], [4, 5, 6]], [[7, 8, 9], [10, 11, 12]]]

    depth_path = tmp_path / "depth.shm"
    depth = np.array([[1000, 2000], [3000, 4000]], dtype=np.uint16)
    with ShmFrameWriter(depth_path, stream_kind=StreamKind.DEPTH, slot_capacity=16) as w:
        w.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=4,
            encoding="16UC1",
            frame_id="camera_link",
            payload=depth,
        )
        with ShmFrameReader(depth_path, max_age_s=None) as r:
            snap = r.read_latest_array()
            assert snap is not None
            assert snap.array.dtype == np.uint16
            np.testing.assert_array_equal(snap.array, depth)

    nv12_path = tmp_path / "nv12.shm"
    nv12 = np.arange(24, dtype=np.uint8).reshape(6, 4)
    with ShmFrameWriter(nv12_path, stream_kind=StreamKind.COLOR, slot_capacity=64) as w:
        w.publish(
            timestamp_ns=time.time_ns(),
            width=4,
            height=4,
            stride=4,
            encoding="nv12",
            frame_id="camera_link",
            payload=nv12,
        )
        with ShmFrameReader(nv12_path, max_age_s=None) as r:
            snap = r.read_latest_array()
            assert snap is not None
            assert snap.array.shape == (6, 4)
            np.testing.assert_array_equal(snap.array, nv12)

    info_path = tmp_path / "info.shm"
    with ShmFrameWriter(info_path, stream_kind=StreamKind.INFO, slot_capacity=1) as w:
        w.publish(
            timestamp_ns=time.time_ns(),
            width=640,
            height=480,
            stride=0,
            encoding="camera_info",
            frame_id="camera_link",
            payload=b"",
            fx=500.0,
            fy=501.0,
        )
        with ShmFrameReader(info_path, max_age_s=None) as r:
            snap = r.read_latest_array()
            assert snap is not None
            assert snap.array.size == 0
            assert snap.fx == 500.0


# Concurrent writer + array reader must never expose torn frames across seqlock retries.
def test_read_latest_array_seqlock_safety(tmp_path) -> None:
    path = tmp_path / "concurrent.shm"
    width, height = 32, 32
    stride = width * 3
    writer = ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=stride * height)
    reader = ShmFrameReader(path, max_age_s=None, consistency_attempts=20)
    observed: list[np.ndarray] = []
    done = threading.Event()

    def publish() -> None:
        try:
            for value in range(1, 41):
                frame = np.full((height, width, 3), value, dtype=np.uint8)
                writer.publish(
                    timestamp_ns=time.time_ns(),
                    width=width,
                    height=height,
                    stride=stride,
                    encoding="rgb8",
                    frame_id="camera_link",
                    payload=frame,
                )
        finally:
            done.set()

    thread = threading.Thread(target=publish)
    thread.start()
    try:
        while not done.is_set() or reader.last_sequence < writer.last_sequence:
            try:
                snap = reader.read_latest_array()
            except FrameChanged:
                continue
            if snap is not None:
                observed.append(snap.array)
        thread.join(timeout=2.0)
        assert observed
        for arr in observed:
            assert arr.shape == (height, width, 3)
            assert int(arr.min()) == int(arr.max())
            assert 1 <= int(arr[0, 0, 0]) <= 40
    finally:
        reader.close()
        writer.close()


# Stale frames reject before copying payload and cache the rejected sequence.
def test_read_latest_array_rejects_stale(tmp_path) -> None:
    path = tmp_path / "stale.shm"
    now_ns = time.time_ns()
    with ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=12) as w:
        w.publish(
            timestamp_ns=now_ns - 5_000_000_000,
            width=2,
            height=2,
            stride=6,
            encoding="rgb8",
            frame_id="camera_link",
            payload=bytes(12),
        )
        with ShmFrameReader(path, max_age_s=0.5) as r:
            with pytest.raises(FrameStale, match="stale threshold"):
                r.read_latest_array(now_ns=now_ns)
            assert r.read_latest_array(now_ns=now_ns) is None
