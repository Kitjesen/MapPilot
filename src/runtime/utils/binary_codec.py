"""Binary wire codecs for high-rate gateway streams.

The default JSON-over-SSE path is ~1.4 MB / 60k-point cloud and forces the
browser to allocate one PyFloat-equivalent per coordinate.  Quantized-int16
packing collapses a frame to ~360 KB on the wire (≤180 KB after the WS
permessage-deflate filter) and decodes in the browser as a single
zero-copy Int16Array view.

Frame format (little-endian)::

    offset  size  field
    ------  ----  --------------------------------
    0       4     magic         b"PCLD"
    4       1     version       u8 = 1
    5       1     flags         u8  bit0=has_color
    6       2     reserved      u16 = 0
    8       4     count         u32  point count
    12      4     scale         f32  metres per int16 unit
    16      4     origin_x      f32  metres
    20      4     origin_y      f32
    24      4     origin_z      f32
    28      —     positions     int16[count*3]  (xyz interleaved)
    …       —     colors        u8[count*3]     (rgb, only if flags bit0)

Version 2 uses the u16 at offset 6 as a variable header size and adds scene
epoch, sequence, timestamp, stream kind, and UTF-8 frame id before the aligned
point payload. Decoding remains backward-compatible with version 1.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import logging
import math
import os
import struct
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from runtime.msgs.numpy_compat import np

logger = logging.getLogger(__name__)

MAGIC = b"PCLD"
VERSION = 1
VERSION_V2 = 2
HEADER_SIZE = 28
HEADER_FMT = "<4sBBHIffff"  # magic, version, flags, _, count, scale, ox, oy, oz
V2_HEADER_FMT = "<4sBBHIffffIIdBBH"
V2_HEADER_BASE_SIZE = struct.calcsize(V2_HEADER_FMT)

FLAG_HAS_COLOR = 0x01

_STREAM_KIND_TO_CODE = {"cloud": 0, "map": 1, "scan": 2, "reset": 3}
_STREAM_CODE_TO_KIND = {value: key for key, value in _STREAM_KIND_TO_CODE.items()}


class _LtPointCloudHeader(ctypes.Structure):
    _fields_ = [
        ("version", ctypes.c_uint8),
        ("flags", ctypes.c_uint8),
        ("stream_code", ctypes.c_uint8),
        ("frame_id_len", ctypes.c_uint8),
        ("count", ctypes.c_uint32),
        ("scale", ctypes.c_float),
        ("origin_x", ctypes.c_float),
        ("origin_y", ctypes.c_float),
        ("origin_z", ctypes.c_float),
        ("epoch", ctypes.c_uint32),
        ("sequence", ctypes.c_uint32),
        ("stamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_uint8 * 256),
    ]


@dataclass(frozen=True)
class DecodedPointCloudFrame:
    """Decoded point cloud plus viewer alignment metadata."""

    points: np.ndarray
    colors: np.ndarray | None
    frame_id: str
    epoch: int
    stamp_s: float
    sequence: int
    stream_kind: str


def _as_contig_xyz_f32(pts: np.ndarray) -> np.ndarray:
    if (
        pts.ndim == 2
        and pts.shape[1] == 3
        and pts.dtype == np.float32
        and pts.flags.c_contiguous
    ):
        return pts
    return np.ascontiguousarray(pts[:, :3], dtype=np.float32)


def _as_contig_rgb_u8(colors: np.ndarray) -> np.ndarray:
    if (
        colors.ndim == 2
        and colors.shape[1] == 3
        and colors.dtype == np.uint8
        and colors.flags.c_contiguous
    ):
        return colors
    return np.ascontiguousarray(colors[:, :3], dtype=np.uint8)


class _NativeCodec:
    def __init__(self, lib: ctypes.CDLL) -> None:
        self._lib = lib
        self._encode = lib.lingtu_encode_pointcloud_v1
        self._encode.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_float,
            ctypes.c_void_p,
            ctypes.c_uint8,
            ctypes.POINTER(ctypes.c_void_p),
            ctypes.POINTER(ctypes.c_size_t),
        ]
        self._encode.restype = ctypes.c_int
        self._free = lib.lingtu_free_buffer
        self._free.argtypes = [ctypes.c_void_p]
        self._free.restype = None

        encode_v1_f64 = getattr(lib, "lingtu_encode_pointcloud_v1_f64", None)
        if encode_v1_f64 is not None:
            encode_v1_f64.argtypes = [
                ctypes.c_void_p,
                ctypes.c_uint32,
                ctypes.c_double,
                ctypes.c_void_p,
                ctypes.c_uint8,
                ctypes.POINTER(ctypes.c_void_p),
                ctypes.POINTER(ctypes.c_size_t),
            ]
            encode_v1_f64.restype = ctypes.c_int
        self._encode_v1_f64 = encode_v1_f64

        encode_v2 = getattr(lib, "lingtu_encode_pointcloud_v2", None)
        if encode_v2 is not None:
            encode_v2.argtypes = [
                ctypes.c_void_p,
                ctypes.c_uint32,
                ctypes.c_double,
                ctypes.c_void_p,
                ctypes.c_uint8,
                ctypes.c_char_p,
                ctypes.c_uint8,
                ctypes.c_uint32,
                ctypes.c_uint32,
                ctypes.c_double,
                ctypes.c_uint8,
                ctypes.POINTER(ctypes.c_void_p),
                ctypes.POINTER(ctypes.c_size_t),
            ]
            encode_v2.restype = ctypes.c_int
        self._encode_v2 = encode_v2

        decode = getattr(lib, "lingtu_decode_pointcloud", None)
        if decode is not None:
            decode.argtypes = [
                ctypes.c_char_p,
                ctypes.c_size_t,
                ctypes.POINTER(_LtPointCloudHeader),
                ctypes.c_void_p,
                ctypes.c_size_t,
                ctypes.c_void_p,
                ctypes.c_size_t,
            ]
            decode.restype = ctypes.c_int
        self._decode = decode
        self._is_rust = getattr(lib, "lt_pointcloud_codec_abi_version", None) is not None

    @property
    def backend_name(self) -> str:
        return "rust" if self._is_rust else "cpp"

    @property
    def has_v1_f64(self) -> bool:
        return self._encode_v1_f64 is not None

    @property
    def has_v2(self) -> bool:
        return self._encode_v2 is not None

    @property
    def has_decode(self) -> bool:
        return self._decode is not None

    def encode(
        self,
        pts: np.ndarray,
        *,
        scale: float,
        colors: np.ndarray | None,
    ) -> bytes:
        count = 0
        pts_ptr = 0
        rgb: np.ndarray | None = None
        if pts.size > 0:
            pts = _as_contig_xyz_f32(pts)
            count = int(pts.shape[0])
            pts_ptr = pts.ctypes.data
            if colors is not None and len(colors) == count:
                rgb = _as_contig_rgb_u8(colors)

        out = ctypes.c_void_p()
        out_len = ctypes.c_size_t()
        if self._encode_v1_f64 is not None:
            rc = self._encode_v1_f64(
                ctypes.c_void_p(pts_ptr),
                ctypes.c_uint32(count),
                ctypes.c_double(float(scale)),
                ctypes.c_void_p(0 if rgb is None else rgb.ctypes.data),
                ctypes.c_uint8(1 if rgb is not None else 0),
                ctypes.byref(out),
                ctypes.byref(out_len),
            )
        else:
            rc = self._encode(
                ctypes.c_void_p(pts_ptr),
                ctypes.c_uint32(count),
                ctypes.c_float(float(scale)),
                ctypes.c_void_p(0 if rgb is None else rgb.ctypes.data),
                ctypes.c_uint8(1 if rgb is not None else 0),
                ctypes.byref(out),
                ctypes.byref(out_len),
            )
        if rc == -5:
            raise ValueError("point cloud contains non-finite coordinates")
        if rc == -6:
            raise ValueError("point cloud extent exceeds int16 quantization range")
        if rc != 0:
            raise RuntimeError(f"native pointcloud codec failed: {rc}")
        try:
            return ctypes.string_at(out, out_len.value)
        finally:
            if out:
                self._free(out)

    def encode_v2(
        self,
        pts: np.ndarray,
        *,
        scale: float,
        colors: np.ndarray | None,
        frame_id: str,
        epoch: int,
        stamp_s: float,
        sequence: int,
        stream_kind: str,
    ) -> bytes:
        assert self._encode_v2 is not None
        frame_bytes, stream_code, epoch_u32, seq_u32, stamp_f64 = _validate_v2_metadata(
            frame_id=frame_id,
            epoch=epoch,
            stamp_s=stamp_s,
            sequence=sequence,
            stream_kind=stream_kind,
        )
        count = 0
        pts_ptr = 0
        rgb: np.ndarray | None = None
        if pts.size > 0:
            pts = _as_contig_xyz_f32(pts)
            count = int(pts.shape[0])
            pts_ptr = pts.ctypes.data
            if colors is not None and len(colors) == count:
                rgb = _as_contig_rgb_u8(colors)

        out = ctypes.c_void_p()
        out_len = ctypes.c_size_t()
        rc = self._encode_v2(
            ctypes.c_void_p(pts_ptr),
            ctypes.c_uint32(count),
            ctypes.c_double(float(scale)),
            ctypes.c_void_p(0 if rgb is None else rgb.ctypes.data),
            ctypes.c_uint8(1 if rgb is not None else 0),
            frame_bytes if frame_bytes else None,
            ctypes.c_uint8(len(frame_bytes)),
            ctypes.c_uint32(epoch_u32),
            ctypes.c_uint32(seq_u32),
            ctypes.c_double(stamp_f64),
            ctypes.c_uint8(stream_code),
            ctypes.byref(out),
            ctypes.byref(out_len),
        )
        if rc == -5:
            raise ValueError("point cloud contains non-finite coordinates")
        if rc == -6:
            raise ValueError("point cloud extent exceeds int16 quantization range")
        if rc != 0:
            raise RuntimeError(f"native pointcloud v2 codec failed: {rc}")
        try:
            return ctypes.string_at(out, out_len.value)
        finally:
            if out:
                self._free(out)

    def decode_frame(self, buf: bytes | bytearray | memoryview) -> DecodedPointCloudFrame:
        assert self._decode is not None
        raw = buf if isinstance(buf, bytes) else bytes(buf)
        data_len = len(raw)
        if data_len < HEADER_SIZE:
            raise ValueError("buffer too small for header")

        hdr = _LtPointCloudHeader()
        flags = raw[5]
        count = int.from_bytes(raw[8:12], "little")
        has_color = bool(flags & FLAG_HAS_COLOR)
        min_hdr = V2_HEADER_BASE_SIZE if raw[4] == VERSION_V2 else HEADER_SIZE
        bytes_per_pt = 9 if has_color else 6

        # Guard output allocation against truncated or corrupt `count` fields.
        if min_hdr + count * bytes_per_pt > data_len:
            rc = self._decode(raw, data_len, ctypes.byref(hdr), 0, 0, 0, 0)
            _raise_decode_error(rc, data_len)
            raise ValueError("invalid payload size")

        xyz = np.empty((count, 3), dtype=np.float32)
        rgb = np.empty((count, 3), dtype=np.uint8) if has_color else None
        xyz_ptr = xyz.ctypes.data if count > 0 else 0
        rgb_ptr = rgb.ctypes.data if (rgb is not None and count > 0) else 0
        rc = self._decode(
            raw,
            data_len,
            ctypes.byref(hdr),
            ctypes.c_void_p(xyz_ptr),
            ctypes.c_size_t(count if count > 0 else 1),
            ctypes.c_void_p(rgb_ptr),
            ctypes.c_size_t(count if (rgb is not None and count > 0) else 0),
        )
        if rc != 0:
            _raise_decode_error(rc, data_len)

        fid_len = int(hdr.frame_id_len)
        frame_id = bytes(hdr.frame_id[:fid_len]).decode("utf-8") if fid_len > 0 else ""
        stream_kind = _STREAM_CODE_TO_KIND.get(int(hdr.stream_code), "cloud")
        return DecodedPointCloudFrame(
            points=xyz,
            colors=rgb,
            frame_id=frame_id,
            epoch=int(hdr.epoch),
            stamp_s=float(hdr.stamp_s),
            sequence=int(hdr.sequence),
            stream_kind=stream_kind,
        )


def _raise_decode_error(rc: int, data_len: int) -> None:
    if rc == -2:
        raise ValueError("buffer too small for header")
    if rc == -3:
        raise ValueError("bad magic")
    if rc == -4:
        raise ValueError("unsupported version")
    if rc == -5:
        raise ValueError("unsupported flags or reserved header field")
    if rc == -6:
        raise ValueError("invalid scale or non-finite origin")
    if rc == -7:
        raise ValueError("invalid v2 header")
    if rc == -8:
        raise ValueError("frame_id is not valid UTF-8")
    if rc == -9:
        raise ValueError(f"invalid payload size (got {data_len} bytes)")
    raise ValueError(f"pointcloud decode failed ({rc})")


def _library_names() -> tuple[str, ...]:
    if sys.platform.startswith("win"):
        return ("lingtu_pointcloud_codec.dll",)
    if sys.platform == "darwin":
        return ("liblingtu_pointcloud_codec.dylib", "lingtu_pointcloud_codec.dylib")
    return ("liblingtu_pointcloud_codec.so", "lingtu_pointcloud_codec.so")


def _native_library_candidates() -> list[Path]:
    env = os.environ.get("LINGTU_POINTCLOUD_CODEC_LIB")
    candidates: list[Path] = [Path(env)] if env else []

    repo = Path(__file__).resolve().parents[3]
    kernel = repo / "src" / "kernels" / "gateway" / "pointcloud_codec"
    roots = (
        repo / "lib",
        repo / "build" / "kernels",
        repo / "build" / "cargo-target" / "release",
        kernel / "target" / "release",
        kernel / "target" / "debug",
        repo / "target" / "release",
        kernel / "build",
        kernel / "build" / "Release",
        kernel / "build" / "Debug",
        repo / "build" / "pointcloud_codec",
        repo / "build" / "pointcloud_codec" / "Release",
        repo / "build" / "pointcloud_codec" / "Debug",
    )
    for root in roots:
        for name in _library_names():
            candidates.append(root / name)
    return candidates


@lru_cache(maxsize=1)
def load_pointcloud_codec_cdll() -> ctypes.CDLL | None:
    """Discover and load the shared `lingtu_pointcloud_codec` library if available."""
    if os.environ.get("LINGTU_DISABLE_NATIVE_CODEC") in ("1", "true", "TRUE"):
        return None
    for candidate in _native_library_candidates():
        if candidate.is_file():
            try:
                return ctypes.CDLL(str(candidate))
            except OSError:
                continue
    found = ctypes.util.find_library("lingtu_pointcloud_codec")
    if found:
        try:
            return ctypes.CDLL(found)
        except OSError:
            return None
    return None


@lru_cache(maxsize=1)
def _load_native_codec() -> _NativeCodec | None:
    lib = load_pointcloud_codec_cdll()
    if lib is None:
        return None
    try:
        return _NativeCodec(lib)
    except AttributeError:
        return None


def encoder_backend() -> str:
    """Return the active point-cloud encoder backend name."""

    native = _load_native_codec()
    if native is None:
        return "numpy"
    return native.backend_name


def encode_pointcloud(
    pts: np.ndarray,
    *,
    scale: float = 0.005,
    colors: np.ndarray | None = None,
    frame_id: str | None = None,
    epoch: int = 0,
    stamp_s: float = 0.0,
    sequence: int = 0,
    stream_kind: str = "cloud",
) -> bytes:
    """Pack an (N,3) float array into the binary frame above.

    ``scale`` is the minimum wire resolution in metres (5 mm by default). The
    origin is the cloud bounding-box center; larger outdoor extents increase
    the effective scale just enough to avoid int16 saturation.

    All work stays in Rust / numpy, no per-point Python objects.
    """
    if not math.isfinite(float(scale)) or scale <= 0:
        raise ValueError("scale must be finite and greater than zero")

    use_v2 = frame_id is not None
    native = _load_native_codec()
    if use_v2:
        if native is not None and native.has_v2:
            try:
                return native.encode_v2(
                    pts,
                    scale=scale,
                    colors=colors,
                    frame_id=frame_id or "",
                    epoch=epoch,
                    stamp_s=stamp_s,
                    sequence=sequence,
                    stream_kind=stream_kind,
                )
            except ValueError:
                raise
            except Exception as exc:
                logger.debug("native pointcloud v2 codec failed, falling back to numpy: %s", exc)
    else:
        if native is not None and getattr(native, "has_v1_f64", False):
            try:
                return native.encode(pts, scale=scale, colors=colors)
            except ValueError:
                raise
            except Exception as exc:
                logger.debug("native pointcloud v1 codec failed, falling back to numpy: %s", exc)
        else:
            if native is not None and pts.size:
                native_pts = np.asarray(pts[:, :3], dtype=np.float32)
                native_span = np.ptp(native_pts, axis=0)
                if not np.isfinite(native_pts).all() or float(np.max(native_span)) > 32766.0 * float(scale):
                    native = None
            if native is not None and hasattr(native, "encode"):
                try:
                    return native.encode(pts, scale=scale, colors=colors)
                except ValueError:
                    raise
                except Exception as exc:
                    logger.debug("native pointcloud codec failed, falling back to numpy: %s", exc)

    if pts.size == 0:
        if use_v2:
            return _empty_header_v2(
                frame_id=frame_id or "",
                epoch=epoch,
                stamp_s=stamp_s,
                sequence=sequence,
                stream_kind=stream_kind,
            )
        return _empty_header()

    pts = _as_contig_xyz_f32(pts)
    count = int(pts.shape[0])
    # Per-column 1D reductions avoid NumPy's slow non-SIMD axis=0 loop on (N, 3) arrays.
    px, py, pz = pts[:, 0], pts[:, 1], pts[:, 2]
    min_x, max_x = float(px.min()), float(px.max())
    min_y, max_y = float(py.min()), float(py.max())
    min_z, max_z = float(pz.min()), float(pz.max())
    if not (
        math.isfinite(min_x)
        and math.isfinite(max_x)
        and math.isfinite(min_y)
        and math.isfinite(max_y)
        and math.isfinite(min_z)
        and math.isfinite(max_z)
    ):
        raise ValueError("point cloud contains non-finite coordinates")
    hx = (max_x - min_x) * 0.5
    hy = (max_y - min_y) * 0.5
    hz = (max_z - min_z) * 0.5
    ox = min_x + hx
    oy = min_y + hy
    oz = min_z + hz
    origin = np.array((ox, oy, oz), dtype=np.float64)
    half_extent = max(hx, hy, hz)
    effective_scale = max(float(scale), half_extent / 32766.0)

    # Reuse one float64 scratch buffer and pack directly into the output buffer
    # to avoid intermediate quant/bytes/join copies while preserving f64 parity.
    work = pts.astype(np.float64)
    work[:, 0] -= ox
    work[:, 1] -= oy
    work[:, 2] -= oz
    np.divide(work, effective_scale, out=work)
    np.rint(work, out=work)
    if float(work.min()) < -32768.0 or float(work.max()) > 32767.0:
        raise ValueError("point cloud extent exceeds int16 quantization range")

    flags = 0
    rgb: np.ndarray | None = None
    if colors is not None and len(colors) == count:
        flags |= FLAG_HAS_COLOR
        rgb = np.asarray(colors[:, :3], dtype=np.uint8)

    if use_v2:
        header = _pack_v2_header(
            flags=flags,
            count=count,
            scale=effective_scale,
            origin=origin,
            frame_id=frame_id or "",
            epoch=epoch,
            stamp_s=stamp_s,
            sequence=sequence,
            stream_kind=stream_kind,
        )
    else:
        header = struct.pack(
            HEADER_FMT,
            MAGIC,
            VERSION,
            flags,
            0,
            count,
            effective_scale,
            float(origin[0]),
            float(origin[1]),
            float(origin[2]),
        )

    header_len = len(header)
    pos_bytes = count * 6
    color_bytes = count * 3 if rgb is not None else 0
    out = bytearray(header_len + pos_bytes + color_bytes)
    out[:header_len] = header
    pos_view = np.frombuffer(out, dtype="<i2", count=count * 3, offset=header_len).reshape(count, 3)
    np.copyto(pos_view, work, casting="unsafe")
    del pos_view
    if rgb is not None:
        rgb_view = np.frombuffer(
            out,
            dtype=np.uint8,
            count=count * 3,
            offset=header_len + pos_bytes,
        ).reshape(count, 3)
        np.copyto(rgb_view, rgb, casting="unsafe")
        del rgb_view
    return bytes(out)


def decode_pointcloud_frame(buf: bytes) -> DecodedPointCloudFrame:
    """Decode a cloud frame, including v2 alignment metadata."""
    native = _load_native_codec()
    if native is not None and getattr(native, "has_decode", False):
        return native.decode_frame(buf)

    if len(buf) < HEADER_SIZE:
        raise ValueError("buffer too small for header")
    magic, version, flags, header_field, count, scale, ox, oy, oz = struct.unpack_from(
        HEADER_FMT,
        buf,
        0,
    )
    if magic != MAGIC:
        raise ValueError(f"bad magic: {magic!r}")
    if version not in (VERSION, VERSION_V2):
        raise ValueError(f"unsupported version: {version}")
    if flags & ~FLAG_HAS_COLOR:
        raise ValueError(f"unsupported flags: {flags:#x}")
    if not math.isfinite(scale) or scale <= 0:
        raise ValueError(f"invalid scale: {scale}")
    if not all(math.isfinite(value) for value in (ox, oy, oz)):
        raise ValueError("origin must be finite")

    frame_id = ""
    epoch = 0
    stamp_s = 0.0
    sequence = 0
    stream_kind = "cloud"
    payload_offset = HEADER_SIZE
    if version == VERSION_V2:
        if len(buf) < V2_HEADER_BASE_SIZE:
            raise ValueError("buffer too small for v2 header")
        (
            _,
            _,
            _,
            header_size,
            _,
            _,
            _,
            _,
            _,
            epoch,
            sequence,
            stamp_s,
            stream_code,
            frame_len,
            _,
        ) = struct.unpack_from(V2_HEADER_FMT, buf, 0)
        if header_size < V2_HEADER_BASE_SIZE or header_size > len(buf):
            raise ValueError(f"invalid v2 header size: {header_size}")
        frame_end = V2_HEADER_BASE_SIZE + frame_len
        if frame_end > header_size:
            raise ValueError("frame_id extends beyond v2 header")
        try:
            frame_id = buf[V2_HEADER_BASE_SIZE:frame_end].decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ValueError("frame_id is not valid UTF-8") from exc
        if stream_code not in _STREAM_CODE_TO_KIND:
            raise ValueError(f"unsupported stream kind code: {stream_code}")
        if not math.isfinite(stamp_s):
            raise ValueError(f"invalid stamp: {stamp_s}")
        stream_kind = _STREAM_CODE_TO_KIND[stream_code]
        payload_offset = header_size
    elif header_field != 0:
        raise ValueError(f"invalid v1 reserved field: {header_field}")

    pos_bytes = count * 3 * 2
    color_bytes = count * 3 if flags & FLAG_HAS_COLOR else 0
    required_bytes = payload_offset + pos_bytes + color_bytes
    if required_bytes != len(buf):
        raise ValueError(
            f"invalid payload size: expected {required_bytes} bytes, got {len(buf)}",
        )

    pos = np.frombuffer(buf, dtype="<i2", count=count * 3, offset=payload_offset).reshape(-1, 3)
    xyz = pos.astype(np.float32)
    xyz *= np.float32(scale)
    xyz[:, 0] += np.float32(ox)
    xyz[:, 1] += np.float32(oy)
    xyz[:, 2] += np.float32(oz)

    colors: np.ndarray | None = None
    if flags & FLAG_HAS_COLOR:
        col_off = payload_offset + pos_bytes
        colors = (
            np.frombuffer(
                buf,
                dtype=np.uint8,
                count=count * 3,
                offset=col_off,
            )
            .reshape(-1, 3)
            .copy()
        )
    return DecodedPointCloudFrame(
        points=xyz,
        colors=colors,
        frame_id=frame_id,
        epoch=int(epoch),
        stamp_s=float(stamp_s),
        sequence=int(sequence),
        stream_kind=stream_kind,
    )


def _empty_header() -> bytes:
    return struct.pack(HEADER_FMT, MAGIC, VERSION, 0, 0, 0, 1.0, 0.0, 0.0, 0.0)


def _validate_v2_metadata(
    *,
    frame_id: str,
    epoch: int,
    stamp_s: float,
    sequence: int,
    stream_kind: str,
) -> tuple[bytes, int, int, int, float]:
    frame_bytes = frame_id.encode("utf-8")
    if len(frame_bytes) > 255:
        raise ValueError("frame_id must be at most 255 UTF-8 bytes")
    if stream_kind not in _STREAM_KIND_TO_CODE:
        raise ValueError(f"unsupported stream kind: {stream_kind!r}")
    epoch_i = int(epoch)
    if not 0 <= epoch_i <= 0xFFFFFFFF:
        raise ValueError("epoch must fit in uint32")
    seq_i = int(sequence)
    if not 0 <= seq_i <= 0xFFFFFFFF:
        raise ValueError("sequence must fit in uint32")
    stamp_f = float(stamp_s)
    if not math.isfinite(stamp_f):
        raise ValueError("stamp_s must be finite")
    return frame_bytes, _STREAM_KIND_TO_CODE[stream_kind], epoch_i, seq_i, stamp_f


def _pack_v2_header(
    *,
    flags: int,
    count: int,
    scale: float,
    origin: np.ndarray,
    frame_id: str,
    epoch: int,
    stamp_s: float,
    sequence: int,
    stream_kind: str,
) -> bytes:
    frame_bytes, stream_code, epoch_i, seq_i, stamp_f = _validate_v2_metadata(
        frame_id=frame_id,
        epoch=epoch,
        stamp_s=stamp_s,
        sequence=sequence,
        stream_kind=stream_kind,
    )

    padding = b"\x00" if len(frame_bytes) % 2 else b""
    header_size = V2_HEADER_BASE_SIZE + len(frame_bytes) + len(padding)
    base = struct.pack(
        V2_HEADER_FMT,
        MAGIC,
        VERSION_V2,
        flags,
        header_size,
        count,
        scale,
        float(origin[0]),
        float(origin[1]),
        float(origin[2]),
        epoch_i,
        seq_i,
        stamp_f,
        stream_code,
        len(frame_bytes),
        0,
    )
    return base + frame_bytes + padding


def _empty_header_v2(
    *,
    frame_id: str,
    epoch: int,
    stamp_s: float,
    sequence: int,
    stream_kind: str,
) -> bytes:
    return _pack_v2_header(
        flags=0,
        count=0,
        scale=1.0,
        origin=np.zeros(3, dtype=np.float32),
        frame_id=frame_id,
        epoch=epoch,
        stamp_s=stamp_s,
        sequence=sequence,
        stream_kind=stream_kind,
    )
