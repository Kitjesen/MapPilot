from __future__ import annotations

import os
import stat
import struct
import threading
import time
from pathlib import Path

import pytest

from runtime.transport.camera_shm import (
    FrameChanged,
    FrameCorrupt,
    FrameNotReady,
    FrameStale,
    ShmFrameReader,
    ShmFrameWriter,
    StreamKind,
)

_SUPERBLOCK = struct.Struct("<8sHHHHIIIIQQQQ")
_SLOT = struct.Struct("<QQQIIIIIIIIHHHH16s64s10d24sQ")


def write_committed_frame(
    path,
    *,
    stream_kind: StreamKind = StreamKind.COLOR,
    encoding: str = "rgb8",
    width: int = 2,
    height: int = 2,
    stride: int = 6,
    payload: bytes = bytes(range(12)),
    sequence: int = 7,
    source_generation: int = 0,
    timestamp_ns: int | None = None,
    guard_begin: int | None = None,
    guard_end: int | None = None,
    payload_crc32: int = 0,
    calibration: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0),
) -> bytes:
    slot_capacity = 128
    slot_count = 2
    active_slot = 1
    timestamp_ns = timestamp_ns or time.time_ns()
    total_size = _SUPERBLOCK.size + slot_count * (_SLOT.size + slot_capacity)
    image = bytearray(total_size)
    _SUPERBLOCK.pack_into(
        image,
        0,
        b"LTCSHM01",
        1,
        _SUPERBLOCK.size,
        _SLOT.size,
        slot_count,
        slot_capacity,
        active_slot,
        0,
        0,
        sequence,
        timestamp_ns,
        timestamp_ns,
        source_generation,
    )
    token = sequence * 2
    slot_offset = _SUPERBLOCK.size + active_slot * (_SLOT.size + slot_capacity)
    _SLOT.pack_into(
        image,
        slot_offset,
        token if guard_begin is None else guard_begin,
        sequence,
        timestamp_ns,
        width,
        height,
        stride,
        len(payload),
        slot_capacity,
        payload_crc32,
        0,
        0,
        int(stream_kind),
        len(encoding),
        1,
        _SLOT.size,
        (encoding.encode("ascii") + b"\0").ljust(16, b"\0"),
        b"camera_link\0".ljust(64, b"\0"),
        *calibration,
        bytes(24),
        token if guard_end is None else guard_end,
    )
    payload_offset = slot_offset + _SLOT.size
    image[payload_offset : payload_offset + len(payload)] = payload
    path.write_bytes(image)
    return payload


def test_shm_reader_returns_a_committed_frame_once(tmp_path):
    path = tmp_path / "camera_color.shm"
    expected = write_committed_frame(path)
    reader = ShmFrameReader(path, max_age_s=1.0)

    frame = reader.read_latest()

    assert frame is not None
    assert frame.schema_version == 1
    assert frame.sequence == 7
    assert frame.stream_kind is StreamKind.COLOR
    assert frame.width == 2
    assert frame.height == 2
    assert frame.stride == 6
    assert frame.encoding == "rgb8"
    assert frame.frame_id == "camera_link"
    assert frame.payload == expected
    assert reader.read_latest() is None


def test_shm_reader_rejects_stale_frames(tmp_path):
    path = tmp_path / "camera_color.shm"
    now_ns = time.time_ns()
    write_committed_frame(path, timestamp_ns=now_ns - 2_000_000_000)

    with pytest.raises(FrameStale, match="stale threshold"):
        ShmFrameReader(path, max_age_s=0.5).read_latest(now_ns=now_ns)


def test_shm_reader_rejects_a_slot_while_writer_guard_is_odd(tmp_path):
    path = tmp_path / "camera_color.shm"
    write_committed_frame(path, guard_begin=15, guard_end=0)

    with pytest.raises(FrameChanged, match="being written"):
        ShmFrameReader(path, max_age_s=None, consistency_attempts=2).read_latest()


def test_shm_reader_rejects_a_truncated_backing_object(tmp_path):
    path = tmp_path / "camera_color.shm"
    write_committed_frame(path)
    path.write_bytes(path.read_bytes()[:-1])

    with pytest.raises(FrameCorrupt, match="size mismatch"):
        ShmFrameReader(path, max_age_s=None).read_latest()


def test_shm_reader_accepts_same_sequence_from_a_new_writer_generation(tmp_path):
    path = tmp_path / "camera_color.shm"
    first_timestamp = time.time_ns()
    write_committed_frame(
        path,
        sequence=7,
        source_generation=101,
        timestamp_ns=first_timestamp,
    )
    reader = ShmFrameReader(path, max_age_s=None)
    assert reader.read_latest() is not None
    reader.close()

    second_timestamp = first_timestamp + 1_000_000
    write_committed_frame(
        path,
        sequence=7,
        source_generation=102,
        timestamp_ns=second_timestamp,
    )

    restarted = reader.read_latest()
    assert restarted is not None
    assert restarted.source_generation == 102
    assert restarted.sequence == 7
    assert restarted.timestamp_ns == second_timestamp


def test_shm_reader_retries_when_writer_restarts_between_hint_and_snapshot(
    tmp_path,
    monkeypatch,
):
    path = tmp_path / "camera_color.shm"
    first_timestamp = time.time_ns()
    write_committed_frame(
        path,
        sequence=7,
        source_generation=101,
        timestamp_ns=first_timestamp,
        payload=bytes([1]) * 12,
    )
    reader = ShmFrameReader(path, max_age_s=None, consistency_attempts=2)
    assert reader.read_latest() is not None

    def overwrite_frame(**kwargs):
        replacement = tmp_path / "replacement.shm"
        write_committed_frame(replacement, **kwargs)
        with path.open("r+b") as current:
            current.write(replacement.read_bytes())
            current.flush()

    overwrite_frame(
        sequence=8,
        source_generation=101,
        timestamp_ns=first_timestamp + 500_000,
        payload=bytes([3]) * 12,
    )
    original_read_once = reader._read_once
    restarted = False

    def restart_before_snapshot(*, now_ns):
        nonlocal restarted
        if not restarted:
            restarted = True
            overwrite_frame(
                sequence=8,
                source_generation=102,
                timestamp_ns=first_timestamp + 1_000_000,
                payload=bytes([2]) * 12,
            )
        return original_read_once(now_ns=now_ns)

    monkeypatch.setattr(reader, "_read_once", restart_before_snapshot)

    with pytest.raises(FrameChanged, match="producer generation changed"):
        reader.read_latest()

    frame = reader.read_latest()
    assert frame is not None
    assert frame.source_generation == 102
    assert frame.sequence == 8
    assert frame.payload == bytes([2]) * 12


def test_portable_writer_publishes_complete_consecutive_frames(tmp_path):
    path = tmp_path / "camera_color.shm"
    writer = ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=128)
    reader = ShmFrameReader(path, max_age_s=None)
    first = bytes(range(12))
    second = bytes(reversed(range(12)))

    try:
        assert writer.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=6,
            encoding="rgb8",
            frame_id="camera_link",
            payload=first,
        ) == 1
        assert reader.read_latest().payload == first

        assert writer.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=6,
            encoding="rgb8",
            frame_id="camera_link",
            payload=second,
        ) == 2
        frame = reader.read_latest()
        assert frame is not None
        assert frame.sequence == 2
        assert frame.payload == second
        assert writer.last_sequence == 2
        assert path.stat().st_size == _SUPERBLOCK.size + 2 * (_SLOT.size + 128)
        if os.name != "nt":
            assert stat.S_IMODE(path.stat().st_mode) == 0o600
    finally:
        reader.close()
        writer.close()


def test_portable_writer_generation_changes_when_ring_is_recreated(tmp_path):
    path = tmp_path / "camera_info.shm"
    with ShmFrameWriter(path, stream_kind=StreamKind.INFO, slot_capacity=1) as first:
        first_generation = first.generation_ns
        first.publish(
            timestamp_ns=time.time_ns(),
            width=640,
            height=480,
            stride=0,
            encoding="camera_info",
            frame_id="camera_link",
            payload=b"",
            fx=500.0,
            fy=501.0,
            cx=320.0,
            cy=240.0,
        )
    time.sleep(0.001)
    with ShmFrameWriter(path, stream_kind=StreamKind.INFO, slot_capacity=1) as second:
        assert second.generation_ns > first_generation
        assert second.last_sequence == 0


def test_reader_accepts_reused_sequence_after_writer_restarts_same_ring(tmp_path):
    path = tmp_path / "camera_color.shm"
    reader = ShmFrameReader(path, max_age_s=None)

    with ShmFrameWriter(
        path,
        stream_kind=StreamKind.COLOR,
        slot_capacity=12,
        source_generation=101,
    ) as first:
        assert first.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=6,
            encoding="rgb8",
            frame_id="camera_link",
            payload=bytes([1]) * 12,
        ) == 1
        first_frame = reader.read_latest()
        assert first_frame is not None
        assert first_frame.source_generation == 101
        assert first_frame.sequence == 1

    with ShmFrameWriter(
        path,
        stream_kind=StreamKind.COLOR,
        slot_capacity=12,
        source_generation=102,
    ) as restarted:
        assert restarted.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=6,
            encoding="rgb8",
            frame_id="camera_link",
            payload=bytes([2]) * 12,
        ) == 1
        restarted_frame = reader.read_latest()
        assert restarted_frame is not None
        assert restarted_frame.source_generation == 102
        assert restarted_frame.sequence == 1
        assert restarted_frame.payload == bytes([2]) * 12

    reader.close()


def test_portable_writer_reuses_one_generation_with_independent_stream_sequences(tmp_path):
    generation = time.time_ns()
    color_path = tmp_path / "camera_color.shm"
    depth_path = tmp_path / "camera_depth.shm"
    with (
        ShmFrameWriter(
            color_path,
            stream_kind=StreamKind.COLOR,
            slot_capacity=12,
            source_generation=generation,
        ) as color,
        ShmFrameWriter(
            depth_path,
            stream_kind=StreamKind.DEPTH,
            slot_capacity=8,
            source_generation=generation,
        ) as depth,
    ):
        for _ in range(2):
            color.publish(
                timestamp_ns=time.time_ns(),
                width=2,
                height=2,
                stride=6,
                encoding="rgb8",
                frame_id="camera_link",
                payload=bytes(12),
            )
        depth.publish(
            timestamp_ns=time.time_ns(),
            width=2,
            height=2,
            stride=4,
            encoding="16UC1",
            frame_id="camera_link",
            payload=bytes(8),
        )

        color_frame = ShmFrameReader(color_path, max_age_s=None).read_latest()
        depth_frame = ShmFrameReader(depth_path, max_age_s=None).read_latest()

        assert color_frame is not None and depth_frame is not None
        assert color_frame.source_generation == depth_frame.source_generation == generation
        assert color_frame.sequence == 2
        assert depth_frame.sequence == 1


def test_portable_writer_and_reader_never_expose_partial_concurrent_frames(tmp_path):
    path = tmp_path / "camera_color.shm"
    writer = ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=192)
    reader = ShmFrameReader(path, max_age_s=None, consistency_attempts=20)
    expected_payloads = {bytes([value]) * 192 for value in range(1, 31)}
    observed: list[bytes] = []
    done = threading.Event()

    def publish() -> None:
        try:
            for value in range(1, 31):
                writer.publish(
                    timestamp_ns=time.time_ns(),
                    width=8,
                    height=8,
                    stride=24,
                    encoding="rgb8",
                    frame_id="camera_link",
                    payload=bytes([value]) * 192,
                )
        finally:
            done.set()

    thread = threading.Thread(target=publish)
    thread.start()
    try:
        while not done.is_set() or reader.last_sequence < writer.last_sequence:
            try:
                frame = reader.read_latest()
            except FrameChanged:
                continue
            if frame is not None:
                observed.append(frame.payload)
        thread.join(timeout=1.0)
        assert observed
        assert set(observed) <= expected_payloads
        assert all(len(set(payload)) == 1 for payload in observed)
    finally:
        reader.close()
        writer.close()


def test_portable_writer_validates_before_publishing_partial_frame(tmp_path):
    path = tmp_path / "camera_color.shm"
    with ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=128) as writer:
        with pytest.raises(ValueError, match=r"stride \* height"):
            writer.publish(
                timestamp_ns=time.time_ns(),
                width=2,
                height=2,
                stride=6,
                encoding="rgb8",
                frame_id="camera_link",
                payload=b"partial",
            )

        with pytest.raises(FrameNotReady, match="no committed frame"):
            ShmFrameReader(path, max_age_s=None).read_latest()


def test_portable_writer_rejects_zero_timestamp_without_committing(tmp_path):
    path = tmp_path / "camera_color.shm"
    with ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=128) as writer:
        with pytest.raises(ValueError, match="timestamp must be positive"):
            writer.publish(
                timestamp_ns=0,
                width=2,
                height=2,
                stride=6,
                encoding="rgb8",
                frame_id="camera_link",
                payload=bytes(12),
            )

        assert writer.last_sequence == 0
        with pytest.raises(FrameNotReady, match="no committed frame"):
            ShmFrameReader(path, max_age_s=None).read_latest()


def test_cpp_camera_service_uses_shm_as_default_image_data_plane():
    import yaml
    from scripts.build.settings import generate

    from lingtu.assembly.config.camera import camera_environment
    from runtime.config import CameraConfig

    source = Path("src/kernels/media/camera_rt/src/camera_dds.rs").read_text(encoding="utf-8")
    runner = Path("src/kernels/media/camera_rt/src/bin/lingtu_camera_dds.rs").read_text(encoding="utf-8")
    contract = Path("src/kernels/media/camera_rt/src/shm.rs").read_text(encoding="utf-8")
    service = Path("scripts/deploy/thunder/lt-camera.service").read_text(encoding="utf-8")

    settings_dir = Path("config/system/settings")
    settings = yaml.safe_load((settings_dir / "camera.yaml").read_text(encoding="utf-8"))["camera"]
    assert "publish_image_dds: settings::SHM_PUBLISH_IMAGE_DDS" in source
    assert settings["shm"]["publish_image_dds"] is False
    assert "inline constexpr bool publish_image_dds = false;" in generate(settings_dir)
    assert camera_environment(settings, CameraConfig(), include_video=False)["LINGTU_CAMERA_PUBLISH_IMAGE_DDS"] == "0"
    assert "EnvironmentFile=-/run/lingtu/session.env" in service
    assert "Environment=LINGTU_CAMERA_PUBLISH_IMAGE_DDS=1" not in service
    assert '"--publish-image-dds" =>' in source
    assert "let mut color_shm =" in runner
    assert "let mut depth_shm =" in runner
    assert "let mut info_shm =" in runner
    assert "FrameWriter::open(" in runner
    assert "SHM_SCHEMA_VERSION: u16 = 1" in contract
    assert "payload_crc32" in contract


def test_shm_writer_and_reader_support_nv12_and_upright_flag(tmp_path):
    from runtime.transport.camera_shm import FLAG_UPRIGHT

    path = tmp_path / "camera_color.shm"
    nv12_payload = bytes(range(24))
    with ShmFrameWriter(path, stream_kind=StreamKind.COLOR, slot_capacity=128) as writer:
        writer.publish(
            timestamp_ns=123456,
            width=4,
            height=4,
            stride=4,
            encoding="nv12",
            frame_id="camera_link",
            payload=nv12_payload,
            flags=FLAG_UPRIGHT,
        )

    frame = ShmFrameReader(path, max_age_s=None).read_latest()
    assert frame is not None
    assert frame.encoding == "nv12"
    assert frame.flags == FLAG_UPRIGHT
    assert frame.upright is True
    assert frame.payload == nv12_payload

    with ShmFrameWriter(tmp_path / "bad_nv12.shm", stream_kind=StreamKind.COLOR, slot_capacity=128) as bad_writer:
        with pytest.raises(ValueError, match=r"nv12|layout|stride|encoding"):
            bad_writer.publish(
                timestamp_ns=123456,
                width=3,
                height=4,
                stride=3,
                encoding="nv12",
                frame_id="camera_link",
                payload=bytes(18),
            )
