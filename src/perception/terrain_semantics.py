"""RGB-D and LiDAR projection plus binary wire codecs for 3D terrain semantics."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
import struct
import time
from typing import Iterable, Sequence

import numpy as np

from transport.zenoh_client import QosProfile, ZenohPublisher, ZenohSession

TERRAIN_SEMANTICS_FILENAME = "terrain_semantics.bin"
TOPIC_SEMANTIC_TERRAIN = "rt/perception/semantic_terrain"
TOPIC_TERRAIN_SEMANTICS_MAP = "rt/maps/terrain_semantics"

OBS_MAGIC = b"LTSOBSV1"
SNAP_MAGIC = b"LTTRSNP1"
FILE_MAGIC = b"LTTRSEM1"
FILE_VERSION = 1
DEFAULT_RESOLUTION_M = 0.15
DEFAULT_MIN_OBSERVED = 32
MAX_RECORD_COUNT = 2_000_000

_OBS_HEADER = struct.Struct("<8sqfI")
_OBS_RECORD = struct.Struct("<fffBBBB")
_SNAP_HEADER = struct.Struct("<8sQqfI")
_FILE_HEADER = struct.Struct("<8sIfII")
_FILE_RECORD = struct.Struct("<iiiBBBB")


@dataclass(frozen=True, slots=True)
class TerrainSample:
    """Single 3D terrain semantic observation sample in world frame."""

    x: float
    y: float
    z: float
    risk: int
    steppable: int
    preferred: int
    weight: int = 160


@dataclass(frozen=True, slots=True)
class TerrainVoxelCell:
    """Quantized voxel cell in persistent terrain_semantics.bin layout."""

    ix: int
    iy: int
    iz: int
    risk: int
    steppable: int
    preferred: int
    observed: int = 200


def _clamp_u8(value: int | float) -> int:
    if isinstance(value, bool):
        return 255 if value else 0
    return max(0, min(255, int(round(float(value)))))


def _to_u8_image(arr: np.ndarray, name: str, expected_shape: tuple[int, int]) -> np.ndarray:
    a = np.asarray(arr)
    if a.shape != expected_shape:
        raise ValueError(f"{name} shape {a.shape} does not match depth shape {expected_shape}")
    if a.dtype == np.uint8:
        return a
    if np.issubdtype(a.dtype, np.floating):
        scaled = np.rint(np.clip(a, 0.0, 1.0) * 255.0)
        return scaled.astype(np.uint8)
    return np.clip(np.rint(a), 0, 255).astype(np.uint8)


def _floor_cell(coord: float, inv_res: float) -> int:
    return int(math.floor(float(coord) * inv_res))


def encode_terrain_observation(
    samples: Sequence[TerrainSample],
    stamp_ns: int | None = None,
    voxel_size_m: float = DEFAULT_RESOLUTION_M,
) -> bytes:
    """Encode world-frame samples into `LTSOBSV1` wire bytes for `mapd`."""
    res = float(voxel_size_m)
    if not math.isfinite(res) or res <= 1e-4:
        raise ValueError(f"invalid voxel_size_m: {voxel_size_m}")
    if stamp_ns is None:
        stamp_ns = time.time_ns()
    count = min(len(samples), MAX_RECORD_COUNT)
    out = bytearray(_OBS_HEADER.size + count * _OBS_RECORD.size)
    _OBS_HEADER.pack_into(out, 0, OBS_MAGIC, int(stamp_ns), res, count)
    offset = _OBS_HEADER.size
    for s in samples[:count]:
        _OBS_RECORD.pack_into(
            out,
            offset,
            float(s.x),
            float(s.y),
            float(s.z),
            _clamp_u8(s.risk),
            _clamp_u8(s.steppable),
            _clamp_u8(s.preferred),
            _clamp_u8(s.weight),
        )
        offset += _OBS_RECORD.size
    return bytes(out)


def decode_terrain_observation(payload: bytes) -> tuple[int, float, list[TerrainSample]]:
    """Decode `LTSOBSV1` wire bytes back to `(stamp_ns, voxel_size_m, samples)`."""
    if len(payload) < _OBS_HEADER.size:
        raise ValueError("terrain observation payload truncated")
    magic, stamp_ns, voxel_size_m, count = _OBS_HEADER.unpack_from(payload, 0)
    if magic != OBS_MAGIC:
        raise ValueError("invalid terrain observation magic")
    if count > MAX_RECORD_COUNT:
        raise ValueError(f"observation count exceeds limit: {count}")
    expected_len = _OBS_HEADER.size + count * _OBS_RECORD.size
    if len(payload) != expected_len:
        raise ValueError(f"observation length mismatch: expected {expected_len}, got {len(payload)}")
    samples: list[TerrainSample] = []
    offset = _OBS_HEADER.size
    for _ in range(count):
        x, y, z, r, s, p, w = _OBS_RECORD.unpack_from(payload, offset)
        samples.append(TerrainSample(x=x, y=y, z=z, risk=r, steppable=s, preferred=p, weight=w))
        offset += _OBS_RECORD.size
    return int(stamp_ns), float(voxel_size_m), samples


def decode_terrain_snapshot(payload: bytes) -> tuple[int, int, float, list[TerrainVoxelCell]]:
    """Decode `LTTRSNP1` snapshot published by `mapd` on `rt/maps/terrain_semantics`."""
    if len(payload) < _SNAP_HEADER.size:
        raise ValueError("terrain snapshot payload truncated")
    magic, generation, stamp_ns, res_m, count = _SNAP_HEADER.unpack_from(payload, 0)
    if magic != SNAP_MAGIC:
        raise ValueError("invalid terrain snapshot magic")
    if count > MAX_RECORD_COUNT:
        raise ValueError(f"snapshot count exceeds limit: {count}")
    expected_len = _SNAP_HEADER.size + count * _FILE_RECORD.size
    if len(payload) != expected_len:
        raise ValueError(f"snapshot length mismatch: expected {expected_len}, got {len(payload)}")
    cells: list[TerrainVoxelCell] = []
    offset = _SNAP_HEADER.size
    for _ in range(count):
        ix, iy, iz, r, s, p, obs = _FILE_RECORD.unpack_from(payload, offset)
        cells.append(
            TerrainVoxelCell(
                ix=ix, iy=iy, iz=iz, risk=r, steppable=s, preferred=p, observed=obs
            )
        )
        offset += _FILE_RECORD.size
    return int(generation), int(stamp_ns), float(res_m), cells


def write_terrain_semantics_bin(
    path: str | os.PathLike[str],
    items: Iterable[TerrainSample | TerrainVoxelCell],
    resolution_m: float = DEFAULT_RESOLUTION_M,
) -> Path:
    """Atomically write persistent `<map_dir>/terrain_semantics.bin` (`LTTRSEM1`)."""
    res = float(resolution_m)
    if not math.isfinite(res) or res <= 1e-4:
        raise ValueError(f"invalid resolution_m: {resolution_m}")
    inv_res = 1.0 / res
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)

    # Aggregate into unique sorted (ix, iy, iz) voxels matching Rust's sorted codec.
    accum: dict[tuple[int, int, int], list[int]] = {}
    for item in items:
        if isinstance(item, TerrainVoxelCell):
            key = (int(item.ix), int(item.iy), int(item.iz))
            obs = max(1, _clamp_u8(item.observed))
            r = _clamp_u8(item.risk)
            s = _clamp_u8(item.steppable)
            p = _clamp_u8(item.preferred)
        else:
            if not (math.isfinite(item.x) and math.isfinite(item.y) and math.isfinite(item.z)):
                continue
            key = (
                _floor_cell(item.x, inv_res),
                _floor_cell(item.y, inv_res),
                _floor_cell(item.z, inv_res),
            )
            obs = max(DEFAULT_MIN_OBSERVED, _clamp_u8(item.weight))
            r = _clamp_u8(item.risk)
            s = _clamp_u8(item.steppable)
            p = _clamp_u8(item.preferred)
        slot = accum.get(key)
        if slot is None:
            accum[key] = [r, s, p, obs, 1]
        else:
            slot[0] += r
            slot[1] += s
            slot[2] += p
            slot[3] = max(slot[3], obs)
            slot[4] += 1

    entries = sorted(accum.items(), key=lambda kv: kv[0])[:MAX_RECORD_COUNT]
    count = len(entries)
    buf = bytearray(_FILE_HEADER.size + count * _FILE_RECORD.size)
    _FILE_HEADER.pack_into(buf, 0, FILE_MAGIC, FILE_VERSION, res, count, 0)
    offset = _FILE_HEADER.size
    for (ix, iy, iz), (r_sum, s_sum, p_sum, obs, n) in entries:
        _FILE_RECORD.pack_into(
            buf,
            offset,
            ix,
            iy,
            iz,
            _clamp_u8(r_sum / n),
            _clamp_u8(s_sum / n),
            _clamp_u8(p_sum / n),
            _clamp_u8(obs),
        )
        offset += _FILE_RECORD.size

    tmp_path = target.with_name(f".{target.name}.tmp.{os.getpid()}.{time.monotonic_ns()}")
    try:
        with open(tmp_path, "wb") as f:
            f.write(buf)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, target)
    except Exception:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise
    return target


def read_terrain_semantics_bin(path: str | os.PathLike[str]) -> tuple[float, list[TerrainVoxelCell]]:
    """Read `LTTRSEM1` binary file into `(resolution_m, cells)`."""
    data = Path(path).read_bytes()
    if len(data) < _FILE_HEADER.size:
        raise ValueError("terrain_semantics.bin is truncated")
    magic, version, res_m, count, _reserved = _FILE_HEADER.unpack_from(data, 0)
    if magic != FILE_MAGIC:
        raise ValueError("invalid terrain_semantics.bin magic")
    if version != FILE_VERSION:
        raise ValueError(f"unsupported terrain_semantics version: {version}")
    if count > MAX_RECORD_COUNT:
        raise ValueError(f"terrain_semantics count exceeds limit: {count}")
    expected_len = _FILE_HEADER.size + count * _FILE_RECORD.size
    if len(data) != expected_len:
        raise ValueError(f"length mismatch: expected {expected_len}, got {len(data)}")
    cells: list[TerrainVoxelCell] = []
    offset = _FILE_HEADER.size
    for _ in range(count):
        ix, iy, iz, r, s, p, obs = _FILE_RECORD.unpack_from(data, offset)
        cells.append(
            TerrainVoxelCell(
                ix=ix, iy=iy, iz=iz, risk=r, steppable=s, preferred=p, observed=obs
            )
        )
        offset += _FILE_RECORD.size
    return float(res_m), cells


def _parse_intrinsics_and_pose(K: np.ndarray, mat: np.ndarray) -> tuple[float, float, float, float, np.ndarray, np.ndarray]:
    k_arr = np.asarray(K, dtype=np.float64)
    if k_arr.shape != (3, 3):
        raise ValueError(f"K must have shape (3, 3), got {k_arr.shape}")
    pose = np.asarray(mat, dtype=np.float64)
    if pose.shape not in ((4, 4), (3, 4)):
        raise ValueError(f"transform matrix must be (4, 4) or (3, 4), got {pose.shape}")
    fx = float(k_arr[0, 0])
    fy = float(k_arr[1, 1])
    cx = float(k_arr[0, 2])
    cy = float(k_arr[1, 2])
    if fx <= 1e-6 or fy <= 1e-6:
        raise ValueError(f"invalid camera focal length fx={fx}, fy={fy}")
    return fx, fy, cx, cy, pose[:3, :3], pose[:3, 3]


def project_semantic_rgbd(
    risk: np.ndarray,
    steppable: np.ndarray,
    preferred: np.ndarray,
    depth_m: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    stride: int = 4,
    min_depth: float = 0.25,
    max_depth: float = 8.0,
    weight: int = 160,
) -> list[TerrainSample]:
    """Unproject 2D semantic maps `(risk, steppable, preferred)` via depth + `cam_to_world`."""
    depth = np.asarray(depth_m, dtype=np.float64)
    if depth.ndim != 2:
        raise ValueError(f"depth_m must be 2D, got {depth.shape}")
    h, w = depth.shape
    r_u8 = _to_u8_image(risk, "risk", (h, w))
    s_u8 = _to_u8_image(steppable, "steppable", (h, w))
    p_u8 = _to_u8_image(preferred, "preferred", (h, w))
    fx, fy, cx, cy, rot, trans = _parse_intrinsics_and_pose(K, cam_to_world)

    step = max(1, int(stride))
    vs = np.arange(0, h, step, dtype=np.float64)
    us = np.arange(0, w, step, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    d_sub = depth[::step, ::step]
    valid = np.isfinite(d_sub) & (d_sub >= float(min_depth)) & (d_sub <= float(max_depth))
    if not np.any(valid):
        return []

    z_cam = d_sub[valid]
    x_cam = (uu[valid] - cx) * z_cam / fx
    y_cam = (vv[valid] - cy) * z_cam / fy
    pts_cam = np.vstack((x_cam, y_cam, z_cam))
    pts_world = rot @ pts_cam + trans[:, None]

    r_vals = r_u8[::step, ::step][valid].tolist()
    s_vals = s_u8[::step, ::step][valid].tolist()
    p_vals = p_u8[::step, ::step][valid].tolist()
    w_byte = _clamp_u8(weight)

    xs = pts_world[0].tolist()
    ys = pts_world[1].tolist()
    zs = pts_world[2].tolist()
    return [
        TerrainSample(x=xs[i], y=ys[i], z=zs[i], risk=r_vals[i], steppable=s_vals[i], preferred=p_vals[i], weight=w_byte)
        for i in range(len(xs))
    ]


def project_semantic_lidar(
    points_world: np.ndarray,
    risk: np.ndarray,
    steppable: np.ndarray,
    preferred: np.ndarray,
    K: np.ndarray,
    world_to_cam: np.ndarray,
    *,
    depth_buf: np.ndarray | None = None,
    depth_tol_m: float = 0.25,
    max_range_m: float = 10.0,
    weight: int = 160,
) -> list[TerrainSample]:
    """Project 3D world LiDAR points into camera semantic masks with optional Z-buffer check."""
    pts = np.asarray(points_world, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3:
        raise ValueError(f"points_world must have shape (N, 3+), got {pts.shape}")
    pts3 = pts[:, :3]
    finite_mask = np.all(np.isfinite(pts3), axis=1)
    pts3 = pts3[finite_mask]
    if len(pts3) == 0:
        return []

    r_arr = np.asarray(risk)
    if r_arr.ndim != 2:
        raise ValueError(f"risk must be 2D, got {r_arr.shape}")
    h, w = r_arr.shape
    r_u8 = _to_u8_image(risk, "risk", (h, w))
    s_u8 = _to_u8_image(steppable, "steppable", (h, w))
    p_u8 = _to_u8_image(preferred, "preferred", (h, w))
    if depth_buf is not None:
        db = np.asarray(depth_buf, dtype=np.float64)
        if db.shape != (h, w):
            raise ValueError(f"depth_buf shape {db.shape} does not match semantic shape {(h, w)}")
    else:
        db = None

    fx, fy, cx, cy, rot, trans = _parse_intrinsics_and_pose(K, world_to_cam)
    pts_cam = (rot @ pts3.T) + trans[:, None]
    z_cam = pts_cam[2]
    in_front = (z_cam > 0.1) & (z_cam <= float(max_range_m))
    if not np.any(in_front):
        return []

    pts3 = pts3[in_front]
    pts_cam = pts_cam[:, in_front]
    z_cam = z_cam[in_front]

    u = np.rint(fx * (pts_cam[0] / z_cam) + cx).astype(np.int64)
    v = np.rint(fy * (pts_cam[1] / z_cam) + cy).astype(np.int64)
    in_img = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    if not np.any(in_img):
        return []

    pts3 = pts3[in_img]
    z_cam = z_cam[in_img]
    u = u[in_img]
    v = v[in_img]

    if db is not None:
        d_obs = db[v, u]
        vis = np.isfinite(d_obs) & (d_obs > 0.0) & (np.abs(z_cam - d_obs) <= float(depth_tol_m))
        if not np.any(vis):
            return []
        pts3 = pts3[vis]
        u = u[vis]
        v = v[vis]

    r_vals = r_u8[v, u].tolist()
    s_vals = s_u8[v, u].tolist()
    p_vals = p_u8[v, u].tolist()
    w_byte = _clamp_u8(weight)
    return [
        TerrainSample(
            x=float(pts3[i, 0]),
            y=float(pts3[i, 1]),
            z=float(pts3[i, 2]),
            risk=r_vals[i],
            steppable=s_vals[i],
            preferred=p_vals[i],
            weight=w_byte,
        )
        for i in range(len(pts3))
    ]


class TerrainSemanticsPublisher:
    """Publishes encoded `LTSOBSV1` terrain semantics batches to `mapd` over Zenoh."""

    def __init__(
        self,
        *,
        domain_id: int = 0,
        session: ZenohSession | None = None,
        topic: str = TOPIC_SEMANTIC_TERRAIN,
    ) -> None:
        self._owns_session = session is None
        self._session = ZenohSession(domain_id=domain_id) if session is None else session
        self._pub: ZenohPublisher | None = self._session.declare_publisher(
            topic, QosProfile.DEFAULT
        )

    @property
    def matched_subscribers(self) -> int:
        return self._pub.matched_subscribers if self._pub is not None else 0

    def publish_samples(
        self,
        samples: Sequence[TerrainSample],
        *,
        stamp_ns: int | None = None,
        voxel_size_m: float = DEFAULT_RESOLUTION_M,
    ) -> bool:
        if self._pub is None or not samples:
            return False
        ts_ns = time.time_ns() if stamp_ns is None else int(stamp_ns)
        payload = encode_terrain_observation(samples, stamp_ns=ts_ns, voxel_size_m=voxel_size_m)
        self._pub.publish_bytes(payload, source_ts_ns=ts_ns)
        return True

    def close(self) -> None:
        if self._pub is not None:
            self._pub.close()
            self._pub = None
        if self._owns_session and self._session is not None:
            self._session.close()
            self._session = None

    def __enter__(self) -> TerrainSemanticsPublisher:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()
