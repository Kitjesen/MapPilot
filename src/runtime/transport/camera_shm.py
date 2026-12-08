"""Versioned shared-memory camera frame transport.

The C++ camera service owns the POSIX SHM writer.  Python only maps the
corresponding ``/dev/shm`` file and copies a frame after the slot seqlock,
layout, timestamp, and payload length have all been validated.
"""

from __future__ import annotations

import mmap
import os
import struct
import time
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import Any

SHM_MAGIC = b"LTCSHM01"
SHM_SCHEMA_VERSION = 1
SHM_SCHEMA = "lingtu.camera.shm_frame.v1"
FLAG_UPRIGHT = 1 << 0
SUPERBLOCK = struct.Struct("<8sHHHHIIIIQQQQ")
SLOT_HEADER = struct.Struct("<QQQIIIIIIIIHHHH16s64s10d24sQ")
POSIX_SHM_DIRECTORY = Path("/dev/shm")
_ZERO_24 = bytes(24)
_IMAGE_ENCODING_BPP: dict[str, int] = {
    "rgb8": 3,
    "bgr8": 3,
    "rgba8": 4,
    "mono8": 1,
    "8UC1": 1,
    "16UC1": 2,
    "32FC1": 4,
}


def _expected_image_payload_bytes(encoding: str, width: int, height: int, stride: int) -> int | None:
    if encoding == "nv12":
        if width <= 0 or height <= 0 or (width & 1) or (height & 1) or stride < width:
            return None
        return stride * (height + height // 2)
    bytes_per_pixel = _IMAGE_ENCODING_BPP.get(encoding)
    if bytes_per_pixel is None or width <= 0 or height <= 0 or stride < width * bytes_per_pixel:
        return None
    return stride * height


def _copy_array_from_view(
    payload_mv: memoryview,
    stream_kind: StreamKind,
    encoding: str,
    width: int,
    height: int,
    stride: int,
    *,
    out: Any = None,
) -> Any:
    """Copy visible pixels once from a zero-copy SHM memoryview into a NumPy array."""
    from runtime.msgs.numpy_compat import np

    if stream_kind is StreamKind.INFO:
        return np.empty((0,), dtype=np.uint8)
    if encoding == "nv12":
        total_rows = height + height // 2
        rows = np.frombuffer(payload_mv, dtype=np.uint8).reshape(total_rows, stride)
        visible = rows if stride == width else rows[:, :width]
        if out is not None:
            np.copyto(out, visible)
            return out
        return np.array(visible, copy=True, order="C")

    layouts = {
        "rgb8": (np.uint8, 3),
        "bgr8": (np.uint8, 3),
        "rgba8": (np.uint8, 4),
        "mono8": (np.uint8, 1),
        "8UC1": (np.uint8, 1),
        "16UC1": (np.uint16, 1),
        "32FC1": (np.float32, 1),
    }
    dtype, channels = layouts[encoding]
    item_size = np.dtype(dtype).itemsize
    if stride % item_size:
        raise FrameCorrupt("camera SHM image stride is not aligned to element size")
    row_elements = stride // item_size
    visible_elements = width * channels
    rows = np.frombuffer(payload_mv, dtype=dtype).reshape(height, row_elements)
    visible = rows if row_elements == visible_elements else rows[:, :visible_elements]
    shaped = visible.reshape(height, width, channels) if channels > 1 else visible.reshape(height, width)
    if out is not None:
        np.copyto(out, shaped)
        return out
    return np.array(shaped, copy=True, order="C")


class StreamKind(IntEnum):
    """Camera stream identifiers encoded in each SHM slot."""

    INFO = 1
    COLOR = 2
    DEPTH = 3


class ShmFrameError(RuntimeError):
    """Base class for rejected shared-memory camera frames."""


class ShmUnavailable(ShmFrameError):
    """The writer's shared-memory object is not available."""


class FrameNotReady(ShmFrameError):
    """The writer has not committed its first frame."""


class FrameChanged(ShmFrameError):
    """The writer changed a slot while it was being copied."""


class FrameCorrupt(ShmFrameError):
    """The mapped frame violates the schema or payload contract."""


class FrameStale(ShmFrameError):
    """The frame timestamp is outside the accepted live window."""


@dataclass(frozen=True, slots=True)
class FrameSnapshot:
    """Immutable, fully validated copy of one committed camera frame."""

    schema_version: int
    sequence: int
    timestamp_ns: int
    stream_kind: StreamKind
    width: int
    height: int
    stride: int
    encoding: str
    frame_id: str
    payload: bytes
    source_generation: int = 0
    flags: int = 0
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    depth_scale: float = 0.001
    dist_k1: float = 0.0
    dist_k2: float = 0.0
    dist_p1: float = 0.0
    dist_p2: float = 0.0
    dist_k3: float = 0.0

    @property
    def timestamp_s(self) -> float:
        """Return the Unix timestamp in seconds."""

        return self.timestamp_ns * 1e-9

    @property
    def upright(self) -> bool:
        """Return whether pixels and intrinsics are already rotated upright."""

        return bool(self.flags & FLAG_UPRIGHT)


@dataclass(frozen=True, slots=True)
class ArrayFrameSnapshot:
    """Seqlock-validated camera frame copied directly into an owned NumPy array."""

    schema_version: int
    sequence: int
    timestamp_ns: int
    stream_kind: StreamKind
    width: int
    height: int
    stride: int
    encoding: str
    frame_id: str
    array: Any
    source_generation: int = 0
    flags: int = 0
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    depth_scale: float = 0.001
    dist_k1: float = 0.0
    dist_k2: float = 0.0
    dist_p1: float = 0.0
    dist_p2: float = 0.0
    dist_k3: float = 0.0

    @property
    def timestamp_s(self) -> float:
        """Return the Unix timestamp in seconds."""

        return self.timestamp_ns * 1e-9

    @property
    def upright(self) -> bool:
        """Return whether pixels and intrinsics are already rotated upright."""

        return bool(self.flags & FLAG_UPRIGHT)


@dataclass(slots=True)
class _SlotMeta:
    first_superblock: bytes
    first_header: bytes
    slot_offset: int
    slot_header_size: int
    payload_offset: int
    payload_size: int
    slot_schema: int
    source_generation: int
    sequence: int
    timestamp_ns: int
    stream_kind: StreamKind
    width: int
    height: int
    stride: int
    encoding: str
    frame_id: str
    flags: int
    calibration: tuple[float, ...]


class ShmFrameWriter:
    """Publish camera frames to a portable file-backed LTCSHM01 ring."""

    def __init__(
        self,
        path: str | os.PathLike[str],
        *,
        stream_kind: StreamKind,
        slot_capacity: int,
        slot_count: int = 2,
        source_generation: int | None = None,
    ) -> None:
        self.path = Path(path)
        self.stream_kind = StreamKind(stream_kind)
        self.slot_capacity = int(slot_capacity)
        self.slot_count = int(slot_count)
        self._configured_generation = (
            None if source_generation is None else int(source_generation)
        )
        if self._configured_generation is not None and self._configured_generation <= 0:
            raise ValueError("camera SHM source_generation must be positive")
        if self.slot_count < 2 or self.slot_count > 0xFFFF:
            raise ValueError("camera SHM slot_count must be in [2, 65535]")
        if self.slot_capacity <= 0 or self.slot_capacity > 0xFFFFFFFF:
            raise ValueError("camera SHM slot_capacity must be in [1, 2^32 - 1]")
        if not self.path.parent.is_dir():
            raise FileNotFoundError(f"camera SHM parent directory is missing: {self.path.parent}")
        self._fd: int | None = None
        self._mapping: mmap.mmap | None = None
        self._view: memoryview | None = None
        self._last_sequence = 0
        self._created_timestamp_ns = 0
        self._generation_ns = 0
        self._open()

    @property
    def last_sequence(self) -> int:
        """Return the newest sequence committed by this writer."""

        return self._last_sequence

    @property
    def generation_ns(self) -> int:
        """Return the generation identifier written to the superblock."""

        return self._generation_ns

    @property
    def source_generation(self) -> int:
        """Return the camera producer generation shared by its streams."""

        return self._generation_ns

    def __enter__(self) -> ShmFrameWriter:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def close(self) -> None:
        """Flush and close the mapped ring while leaving its file available."""

        view, mapping, fd = self._view, self._mapping, self._fd
        self._view = None
        self._mapping = None
        self._fd = None
        if view is not None:
            view.release()
        if mapping is not None:
            mapping.flush()
            mapping.close()
        if fd is not None:
            os.close(fd)

    def publish(
        self,
        *,
        timestamp_ns: int,
        width: int,
        height: int,
        stride: int,
        encoding: str,
        frame_id: str,
        payload: bytes | bytearray | memoryview,
        flags: int = 0,
        fx: float = 0.0,
        fy: float = 0.0,
        cx: float = 0.0,
        cy: float = 0.0,
        depth_scale: float = 0.001,
        dist_k1: float = 0.0,
        dist_k2: float = 0.0,
        dist_p1: float = 0.0,
        dist_p2: float = 0.0,
        dist_k3: float = 0.0,
    ) -> int:
        """Validate and atomically commit one complete frame."""

        mapping = self._mapping
        view = self._view
        if mapping is None or view is None:
            raise RuntimeError("camera SHM writer is closed")
        payload_mv = memoryview(payload)
        if payload_mv.ndim != 1 or payload_mv.format != "B":
            payload_mv = payload_mv.cast("B")
        try:
            payload_size = len(payload_mv)
            timestamp = int(timestamp_ns)
            width_value = int(width)
            height_value = int(height)
            stride_value = int(stride)
            self._validate_frame(
                timestamp_ns=timestamp,
                width=width_value,
                height=height_value,
                stride=stride_value,
                encoding=encoding,
                frame_id=frame_id,
                payload_size=payload_size,
            )
            if self._last_sequence >= (0xFFFFFFFFFFFFFFFF - 1) // 2:
                raise RuntimeError("camera SHM sequence exhausted")

            sequence = self._last_sequence + 1
            slot_index = (sequence - 1) % self.slot_count
            slot_offset = SUPERBLOCK.size + slot_index * (SLOT_HEADER.size + self.slot_capacity)
            dirty_token = sequence * 2 + 1
            committed_token = sequence * 2
            struct.pack_into("<Q", view, slot_offset, dirty_token)
            struct.pack_into("<Q", view, slot_offset + SLOT_HEADER.size - 8, 0)
            encoding_bytes = encoding.encode("ascii")
            frame_id_bytes = frame_id.encode("utf-8")
            SLOT_HEADER.pack_into(
                view,
                slot_offset,
                dirty_token,
                sequence,
                timestamp,
                width_value,
                height_value,
                stride_value,
                payload_size,
                self.slot_capacity,
                0,
                int(flags),
                0,
                int(self.stream_kind),
                len(encoding_bytes),
                SHM_SCHEMA_VERSION,
                SLOT_HEADER.size,
                encoding_bytes.ljust(16, b"\0"),
                frame_id_bytes.ljust(64, b"\0"),
                float(fx),
                float(fy),
                float(cx),
                float(cy),
                float(depth_scale),
                float(dist_k1),
                float(dist_k2),
                float(dist_p1),
                float(dist_p2),
                float(dist_k3),
                _ZERO_24,
                0,
            )
            payload_offset = slot_offset + SLOT_HEADER.size
            if payload_size:
                view[payload_offset : payload_offset + payload_size] = payload_mv
            struct.pack_into("<Q", view, slot_offset + SLOT_HEADER.size - 8, committed_token)
            struct.pack_into("<Q", view, slot_offset, committed_token)
            heartbeat_ns = time.time_ns()
            SUPERBLOCK.pack_into(
                view,
                0,
                SHM_MAGIC,
                SHM_SCHEMA_VERSION,
                SUPERBLOCK.size,
                SLOT_HEADER.size,
                self.slot_count,
                self.slot_capacity,
                slot_index,
                0,
                0,
                sequence,
                self._created_timestamp_ns,
                heartbeat_ns,
                self._generation_ns,
            )
            mapping.flush()
            self._last_sequence = sequence
            return sequence
        finally:
            payload_mv.release()

    def _open(self) -> None:
        created_timestamp_ns = 0
        try:
            with self.path.open("rb") as existing:
                header = existing.read(SUPERBLOCK.size)
            if len(header) == SUPERBLOCK.size:
                values = SUPERBLOCK.unpack(header)
                if values[0] == SHM_MAGIC:
                    created_timestamp_ns = int(values[10])
        except FileNotFoundError:
            pass
        expected_size = SUPERBLOCK.size + self.slot_count * (SLOT_HEADER.size + self.slot_capacity)
        fd = os.open(self.path, os.O_CREAT | os.O_RDWR, 0o600)
        try:
            os.chmod(self.path, 0o600)
            os.ftruncate(fd, expected_size)
            mapping = mmap.mmap(fd, expected_size, access=mmap.ACCESS_WRITE)
        except Exception:
            os.close(fd)
            raise
        self._fd = fd
        self._mapping = mapping
        view = memoryview(mapping)
        self._view = view
        opened_ns = time.time_ns()
        self._created_timestamp_ns = created_timestamp_ns or opened_ns
        self._generation_ns = self._configured_generation or opened_ns
        zero_chunk = bytes(min(expected_size, 65536))
        for offset in range(0, expected_size, len(zero_chunk)):
            end = min(offset + len(zero_chunk), expected_size)
            view[offset:end] = zero_chunk[: end - offset]
        SUPERBLOCK.pack_into(
            view,
            0,
            SHM_MAGIC,
            SHM_SCHEMA_VERSION,
            SUPERBLOCK.size,
            SLOT_HEADER.size,
            self.slot_count,
            self.slot_capacity,
            0,
            0,
            0,
            0,
            self._created_timestamp_ns,
            opened_ns,
            self._generation_ns,
        )
        mapping.flush()

    def _validate_frame(
        self,
        *,
        timestamp_ns: int,
        width: int,
        height: int,
        stride: int,
        encoding: str,
        frame_id: str,
        payload_size: int,
    ) -> None:
        if timestamp_ns <= 0:
            raise ValueError("camera SHM timestamp must be positive")
        if not 0 < width <= 0xFFFFFFFF or not 0 < height <= 0xFFFFFFFF:
            raise ValueError("camera SHM dimensions must be positive uint32 values")
        if not 0 <= stride <= 0xFFFFFFFF:
            raise ValueError("camera SHM stride must be a uint32 value")
        try:
            encoding_bytes = encoding.encode("ascii")
            frame_id_bytes = frame_id.encode("utf-8")
        except UnicodeError as exc:
            raise ValueError("camera SHM encoding and frame_id must be encodable") from exc
        if not encoding_bytes or len(encoding_bytes) > 15 or len(frame_id_bytes) > 63:
            raise ValueError("camera SHM encoding or frame_id exceeds its fixed field")
        if payload_size > self.slot_capacity:
            raise ValueError("camera SHM payload exceeds slot capacity")
        if self.stream_kind is StreamKind.INFO:
            if stride != 0 or payload_size != 0:
                raise ValueError("camera info SHM frame must not carry image bytes")
            return
        if stride <= 0:
            raise ValueError("camera image SHM stride must be positive")
        expected = _expected_image_payload_bytes(encoding, width, height, stride)
        if expected is None:
            raise ValueError("camera image SHM encoding or stride is invalid")
        if payload_size != expected:
            if encoding == "nv12":
                raise ValueError("camera NV12 SHM payload must match stride * (height * 3 / 2)")
            raise ValueError("camera image SHM payload must equal stride * height")


def posix_shm_path(name: str) -> Path:
    """Return the Linux filesystem path for a POSIX SHM object name."""

    value = name.strip()
    if not value:
        raise ValueError("POSIX SHM name must not be empty")
    if value.startswith(f"{POSIX_SHM_DIRECTORY}/"):
        return Path(value)
    if value.startswith("/"):
        value = value[1:]
    if not value or "/" in value:
        raise ValueError("POSIX SHM name must contain only one leading slash")
    return POSIX_SHM_DIRECTORY / value


class ShmFrameReader:
    """Read the newest committed frame from a versioned SHM ring."""

    def __init__(
        self,
        path: str | os.PathLike[str],
        *,
        max_age_s: float | None = 1.0,
        max_future_skew_s: float = 2.0,
        consistency_attempts: int = 4,
    ) -> None:
        self.path = Path(path)
        self._path_str = str(self.path)
        self.max_age_s = max_age_s
        self.max_future_skew_s = max_future_skew_s
        self.consistency_attempts = max(1, int(consistency_attempts))
        self._fd: int | None = None
        self._mapping: mmap.mmap | None = None
        self._view: memoryview | None = None
        self._identity: tuple[int, int, int] | None = None
        self._last_sequence = 0
        self._last_rejected_sequence = 0
        self._generation_ns = 0

    @property
    def last_sequence(self) -> int:
        """Return the newest sequence accepted by this reader."""

        return self._last_sequence

    def close(self) -> None:
        """Close the current file descriptor and mmap view."""

        view, mapping, fd = self._view, self._mapping, self._fd
        self._view = None
        self._mapping = None
        self._fd = None
        self._identity = None
        if view is not None:
            view.release()
        if mapping is not None:
            mapping.close()
        if fd is not None:
            os.close(fd)

    def __enter__(self) -> ShmFrameReader:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def _poll_sequence_gate(self) -> tuple[int, int] | None:
        self._ensure_open()
        sequence_hint, generation_ns = self._published_sequence_hint()
        if self._generation_ns != generation_ns:
            self._generation_ns = generation_ns
            self._last_sequence = 0
            self._last_rejected_sequence = 0
        if sequence_hint == 0:
            raise FrameNotReady("camera SHM has no committed frame")
        if sequence_hint in {self._last_sequence, self._last_rejected_sequence}:
            return None
        return sequence_hint, generation_ns

    def read_latest(self, *, now_ns: int | None = None) -> FrameSnapshot | None:
        """Return a new committed frame, or ``None`` when sequence is unchanged."""

        gate = self._poll_sequence_gate()
        if gate is None:
            return None
        sequence_hint, generation_ns = gate
        last_changed: FrameChanged | None = None
        for _ in range(self.consistency_attempts):
            try:
                frame = self._read_once(now_ns=now_ns)
            except FrameChanged as exc:
                last_changed = exc
                continue
            except (FrameCorrupt, FrameStale):
                self._last_rejected_sequence = sequence_hint
                raise
            if frame.source_generation != generation_ns:
                last_changed = FrameChanged(
                    "camera SHM producer generation changed while copying the frame"
                )
                continue
            if frame.sequence == self._last_sequence:
                return None
            self._last_sequence = frame.sequence
            self._last_rejected_sequence = 0
            return frame
        raise last_changed or FrameChanged("camera slot remained unstable")

    def read_latest_array(
        self,
        *,
        now_ns: int | None = None,
        out: Any = None,
    ) -> ArrayFrameSnapshot | None:
        """Read the newest committed frame directly from SHM memoryview into a NumPy array."""

        gate = self._poll_sequence_gate()
        if gate is None:
            return None
        sequence_hint, generation_ns = gate
        last_changed: FrameChanged | None = None
        for _ in range(self.consistency_attempts):
            try:
                frame = self._read_once_array(now_ns=now_ns, out=out)
            except FrameChanged as exc:
                last_changed = exc
                continue
            except (FrameCorrupt, FrameStale):
                self._last_rejected_sequence = sequence_hint
                raise
            if frame.source_generation != generation_ns:
                last_changed = FrameChanged(
                    "camera SHM producer generation changed while copying the frame"
                )
                continue
            if frame.sequence == self._last_sequence:
                return None
            self._last_sequence = frame.sequence
            self._last_rejected_sequence = 0
            return frame
        raise last_changed or FrameChanged("camera slot remained unstable")

    def _published_sequence_hint(self) -> tuple[int, int]:
        view = self._view
        if view is None:
            raise ShmUnavailable("camera SHM is not mapped")
        values = SUPERBLOCK.unpack_from(view, 0)
        magic, schema_version, superblock_size, slot_header_size = values[:4]
        if magic != SHM_MAGIC:
            raise FrameCorrupt("camera SHM magic does not match LTCSHM01")
        if schema_version != SHM_SCHEMA_VERSION:
            raise FrameCorrupt(f"unsupported camera SHM schema version: {schema_version}")
        if superblock_size != SUPERBLOCK.size or slot_header_size != SLOT_HEADER.size:
            raise FrameCorrupt("camera SHM header sizes do not match schema v1")
        generation_ns = int(values[12])
        return int(values[9]), generation_ns

    def _ensure_open(self) -> None:
        try:
            stat = os.stat(self._path_str)
        except FileNotFoundError as exc:
            self.close()
            raise ShmUnavailable(f"camera SHM is missing: {self.path}") from exc
        identity = (int(stat.st_dev), int(stat.st_ino), int(stat.st_size))
        if self._mapping is not None and identity == self._identity:
            return
        self.close()
        if stat.st_size < SUPERBLOCK.size:
            raise FrameCorrupt(f"camera SHM is shorter than the {SUPERBLOCK.size}-byte superblock")
        fd: int | None = None
        mapping: mmap.mmap | None = None
        try:
            fd = os.open(self._path_str, os.O_RDONLY)
            mapping = mmap.mmap(fd, stat.st_size, access=mmap.ACCESS_READ)
            view = memoryview(mapping)
        except OSError as exc:
            if mapping is not None:
                mapping.close()
            if fd is not None:
                os.close(fd)
            raise ShmUnavailable(f"cannot map camera SHM {self.path}: {exc}") from exc
        self._fd = fd
        self._mapping = mapping
        self._view = view
        self._identity = identity

    def _read_slot_meta(self, view: memoryview, *, now_ns: int | None) -> _SlotMeta:
        first_superblock = view[: SUPERBLOCK.size].tobytes()
        values = SUPERBLOCK.unpack(first_superblock)
        (
            magic,
            schema_version,
            superblock_size,
            slot_header_size,
            slot_count,
            slot_capacity,
            active_slot,
            _flags,
            _reserved,
            published_sequence,
            _created_ns,
            _heartbeat_ns,
            source_generation,
        ) = values
        if magic != SHM_MAGIC:
            raise FrameCorrupt("camera SHM magic does not match LTCSHM01")
        if schema_version != SHM_SCHEMA_VERSION:
            raise FrameCorrupt(f"unsupported camera SHM schema version: {schema_version}")
        if superblock_size != SUPERBLOCK.size or slot_header_size != SLOT_HEADER.size:
            raise FrameCorrupt("camera SHM header sizes do not match schema v1")
        if slot_count < 2 or slot_capacity <= 0:
            raise FrameCorrupt("camera SHM ring geometry is invalid")
        if active_slot >= slot_count:
            raise FrameCorrupt("camera SHM active slot is outside the ring")
        expected_size = superblock_size + slot_count * (slot_header_size + slot_capacity)
        if len(view) != expected_size:
            raise FrameCorrupt(f"camera SHM size mismatch: expected {expected_size}, got {len(view)}")
        if published_sequence == 0:
            raise FrameNotReady("camera SHM has no committed frame")

        slot_offset = superblock_size + active_slot * (slot_header_size + slot_capacity)
        first_header = view[slot_offset : slot_offset + slot_header_size].tobytes()
        slot = SLOT_HEADER.unpack(first_header)
        guard_begin = int(slot[0])
        guard_end = int(slot[-1])
        sequence = int(slot[1])
        if guard_begin == 0 or guard_begin & 1 or guard_begin != guard_end:
            raise FrameChanged("camera SHM slot is being written")
        if sequence != published_sequence or guard_begin != sequence * 2:
            raise FrameChanged("camera SHM slot and superblock sequences disagree")

        payload_size = int(slot[6])
        payload_capacity = int(slot[7])
        try:
            if payload_capacity != slot_capacity or payload_size > payload_capacity:
                raise FrameCorrupt("camera SHM payload capacity is invalid")
            stream_kind = self._stream_kind(slot[11])
            encoding_size = int(slot[12])
            slot_schema = int(slot[13])
            encoded_header_size = int(slot[14])
            if slot_schema != SHM_SCHEMA_VERSION or encoded_header_size != SLOT_HEADER.size:
                raise FrameCorrupt("camera SHM slot schema does not match superblock")
            if encoding_size > 15:
                raise FrameCorrupt("camera SHM encoding exceeds the fixed field")
            encoding = slot[15][:encoding_size].decode("ascii", errors="strict")
            frame_id = slot[16].split(b"\0", 1)[0].decode("utf-8", errors="strict")
            width = int(slot[3])
            height = int(slot[4])
            stride = int(slot[5])
            self._validate_payload(stream_kind, encoding, width, height, stride, payload_size)
            timestamp_ns = int(slot[2])
            self._validate_timestamp(timestamp_ns, now_ns=now_ns)
        except (FrameCorrupt, FrameStale, UnicodeError):
            if (
                view[slot_offset : slot_offset + slot_header_size] != first_header
                or view[: SUPERBLOCK.size] != first_superblock
            ):
                raise FrameChanged("camera SHM changed while reading header") from None
            raise

        return _SlotMeta(
            first_superblock=first_superblock,
            first_header=first_header,
            slot_offset=slot_offset,
            slot_header_size=slot_header_size,
            payload_offset=slot_offset + slot_header_size,
            payload_size=payload_size,
            slot_schema=slot_schema,
            source_generation=int(source_generation),
            sequence=sequence,
            timestamp_ns=timestamp_ns,
            stream_kind=stream_kind,
            width=width,
            height=height,
            stride=stride,
            encoding=encoding,
            frame_id=frame_id,
            flags=int(slot[9]),
            calibration=tuple(float(value) for value in slot[17:27]),
        )

    @staticmethod
    def _assert_seqlock_stable(view: memoryview, meta: _SlotMeta) -> None:
        if (
            view[meta.slot_offset : meta.slot_offset + meta.slot_header_size] != meta.first_header
            or view[: SUPERBLOCK.size] != meta.first_superblock
        ):
            raise FrameChanged("camera SHM changed while copying the frame")

    def _read_once(self, *, now_ns: int | None) -> FrameSnapshot:
        view = self._view
        if view is None:
            raise ShmUnavailable("camera SHM is not mapped")
        meta = self._read_slot_meta(view, now_ns=now_ns)
        payload = (
            view[meta.payload_offset : meta.payload_offset + meta.payload_size].tobytes()
            if meta.payload_size
            else b""
        )
        self._assert_seqlock_stable(view, meta)
        cal = meta.calibration
        return FrameSnapshot(
            schema_version=meta.slot_schema,
            source_generation=meta.source_generation,
            sequence=meta.sequence,
            timestamp_ns=meta.timestamp_ns,
            stream_kind=meta.stream_kind,
            width=meta.width,
            height=meta.height,
            stride=meta.stride,
            encoding=meta.encoding,
            frame_id=meta.frame_id,
            payload=payload,
            flags=meta.flags,
            fx=cal[0],
            fy=cal[1],
            cx=cal[2],
            cy=cal[3],
            depth_scale=cal[4],
            dist_k1=cal[5],
            dist_k2=cal[6],
            dist_p1=cal[7],
            dist_p2=cal[8],
            dist_k3=cal[9],
        )

    def _read_once_array(self, *, now_ns: int | None, out: Any = None) -> ArrayFrameSnapshot:
        view = self._view
        if view is None:
            raise ShmUnavailable("camera SHM is not mapped")
        meta = self._read_slot_meta(view, now_ns=now_ns)
        payload_mv = view[meta.payload_offset : meta.payload_offset + meta.payload_size]
        try:
            array = _copy_array_from_view(
                payload_mv,
                meta.stream_kind,
                meta.encoding,
                meta.width,
                meta.height,
                meta.stride,
                out=out,
            )
        finally:
            payload_mv.release()
        self._assert_seqlock_stable(view, meta)
        cal = meta.calibration
        return ArrayFrameSnapshot(
            schema_version=meta.slot_schema,
            source_generation=meta.source_generation,
            sequence=meta.sequence,
            timestamp_ns=meta.timestamp_ns,
            stream_kind=meta.stream_kind,
            width=meta.width,
            height=meta.height,
            stride=meta.stride,
            encoding=meta.encoding,
            frame_id=meta.frame_id,
            array=array,
            flags=meta.flags,
            fx=cal[0],
            fy=cal[1],
            cx=cal[2],
            cy=cal[3],
            depth_scale=cal[4],
            dist_k1=cal[5],
            dist_k2=cal[6],
            dist_p1=cal[7],
            dist_p2=cal[8],
            dist_k3=cal[9],
        )

    @staticmethod
    def _stream_kind(value: int) -> StreamKind:
        try:
            return StreamKind(int(value))
        except ValueError as exc:
            raise FrameCorrupt(f"unknown camera SHM stream kind: {value}") from exc

    @staticmethod
    def _validate_payload(
        stream_kind: StreamKind,
        encoding: str,
        width: int,
        height: int,
        stride: int,
        payload_size: int,
    ) -> None:
        if stream_kind is StreamKind.INFO:
            if payload_size != 0 or stride != 0:
                raise FrameCorrupt("camera info SHM slot must not carry image bytes")
            if width <= 0 or height <= 0:
                raise FrameCorrupt("camera info SHM dimensions are invalid")
            return
        if width <= 0 or height <= 0 or stride <= 0:
            raise FrameCorrupt("camera SHM image dimensions are invalid")
        if encoding == "nv12":
            expected = _expected_image_payload_bytes(encoding, width, height, stride)
            if expected is None:
                raise FrameCorrupt("camera NV12 SHM layout or stride is invalid")
            if payload_size != expected:
                raise FrameCorrupt("camera NV12 SHM payload does not match layout")
            return
        if payload_size != stride * height:
            raise FrameCorrupt("camera SHM payload is not exactly stride * height")
        bytes_per_pixel = _IMAGE_ENCODING_BPP.get(encoding)
        if bytes_per_pixel is None:
            raise FrameCorrupt(f"unsupported camera SHM encoding: {encoding!r}")
        if stride < width * bytes_per_pixel:
            raise FrameCorrupt("camera SHM stride is shorter than one image row")

    def _validate_timestamp(self, timestamp_ns: int, *, now_ns: int | None) -> None:
        if timestamp_ns <= 0:
            raise FrameCorrupt("camera SHM timestamp is not positive")
        current_ns = time.time_ns() if now_ns is None else int(now_ns)
        age_ns = current_ns - timestamp_ns
        if age_ns < -int(self.max_future_skew_s * 1e9):
            raise FrameStale("camera SHM timestamp is too far in the future")
        if self.max_age_s is not None and age_ns > int(self.max_age_s * 1e9):
            raise FrameStale("camera SHM frame exceeded the stale threshold")
