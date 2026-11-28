"""3D Gaussian Splatting (.ply <-> .splat) I/O and coordinate alignment helpers.

Implements standard 32-byte antimatter15 ``.splat`` binary packing:
  - float32[3] position  (12 bytes)
  - float32[3] scale     (12 bytes)
  - uint8[4]   rgba      (4 bytes)
  - uint8[4]   rot_wxyz  (4 bytes, ``round(q * 128 + 128)`` clamped to [0, 255])

Supports applying an optional Sim(3) alignment transform (e.g. from video SfM
into LingTu ``map`` metric coordinates) and converting LingTu Z-up coordinates
into standard glTF / Three.js Y-up ``(x, z, -y)`` while keeping every splat's
quaternion orientation and isotropic scale exact.
"""

from __future__ import annotations

import math
import os
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any

_SH_C0 = 0.28209479177387814
SPLAT_RECORD_BYTES = 32

# Exact right-handed rotation Rx(-pi/2): (x, y, z) -> (x, z, -y).
_Q_LINGTU_TO_GLTF_YUP = (math.sqrt(0.5), -math.sqrt(0.5), 0.0, 0.0)


@dataclass
class SplatExportStats:
    """Summary of one ``.ply`` -> ``.splat`` export."""

    output_path: Path
    input_splats: int
    exported_splats: int
    size_bytes: int
    coordinate_frame: str
    bounds_min: list[float]
    bounds_max: list[float]

    def to_manifest_entry(self) -> dict[str, Any]:
        return {
            "file": self.output_path.name,
            "splat_count": self.exported_splats,
            "input_splats": self.input_splats,
            "size_bytes": self.size_bytes,
            "coordinate_frame": self.coordinate_frame,
        }


def _np():
    import numpy as np

    return np


def rotation_matrix_to_quat_wxyz(rot: Any) -> tuple[float, float, float, float]:
    """Convert a 3x3 proper rotation matrix into a normalized ``(w, x, y, z)`` quaternion."""
    np = _np()
    m = np.asarray(rot, dtype=np.float64).reshape(3, 3)
    tr = float(m[0, 0] + m[1, 1] + m[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / norm, x / norm, y / norm, z / norm)


def quat_mul_wxyz(q_left: tuple[float, float, float, float], quats: Any) -> Any:
    """Left-multiply an ``(N, 4)`` array of ``(w, x, y, z)`` quaternions by ``q_left``."""
    np = _np()
    w1, x1, y1, z1 = q_left
    q = np.asarray(quats, dtype=np.float64).reshape(-1, 4)
    w2, x2, y2, z2 = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    out = np.empty_like(q)
    out[:, 0] = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2
    out[:, 1] = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2
    out[:, 2] = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2
    out[:, 3] = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
    norms = np.linalg.norm(out, axis=1, keepdims=True)
    norms = np.where(norms > 1e-12, norms, 1.0)
    return out / norms


_PLY_TYPE_MAP = {
    "char": "<i1",
    "int8": "<i1",
    "uchar": "<u1",
    "uint8": "<u1",
    "short": "<i2",
    "int16": "<i2",
    "ushort": "<u2",
    "uint16": "<u2",
    "int": "<i4",
    "int32": "<i4",
    "uint": "<u4",
    "uint32": "<u4",
    "float": "<f4",
    "float32": "<f4",
    "double": "<f8",
    "float64": "<f8",
}


def load_3dgs_ply(ply_path: str | Path) -> dict[str, Any]:
    """Read a standard 3DGS ``.ply`` file (binary_little_endian or ascii).

    Returns dict with float32 arrays:
      - ``positions``: (N, 3)
      - ``scales``:    (N, 3) linear world scales (``exp(scale_i)``)
      - ``rgba``:      (N, 4) in [0, 1]
      - ``rotations``: (N, 4) normalized ``(w, x, y, z)``
    """
    np = _np()
    raw = Path(ply_path).read_bytes()
    marker = b"end_header\n"
    idx = raw.find(marker)
    if idx < 0:
        marker = b"end_header\r\n"
        idx = raw.find(marker)
    if idx < 0:
        raise ValueError(f"Invalid PLY file (missing end_header): {ply_path}")

    header_text = raw[:idx].decode("ascii", errors="ignore")
    body = raw[idx + len(marker) :]
    fmt = ""
    vertex_count = 0
    in_vertex = False
    properties: list[tuple[str, str]] = []

    for raw_line in header_text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("comment "):
            continue
        parts = line.split()
        if parts[0] == "format" and len(parts) >= 2:
            fmt = parts[1]
        elif parts[0] == "element" and len(parts) >= 3:
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                vertex_count = int(parts[2])
        elif parts[0] == "property" and in_vertex and len(parts) >= 3 and parts[1] != "list":
            properties.append((parts[2], parts[1]))

    if vertex_count <= 0:
        return {
            "positions": np.empty((0, 3), dtype=np.float32),
            "scales": np.empty((0, 3), dtype=np.float32),
            "rgba": np.empty((0, 4), dtype=np.float32),
            "rotations": np.empty((0, 4), dtype=np.float32),
        }

    prop_names = [p[0] for p in properties]
    if fmt == "binary_little_endian":
        dtype_spec = [(name, _PLY_TYPE_MAP[ptype]) for name, ptype in properties]
        dt = np.dtype(dtype_spec)
        arr = np.frombuffer(body, dtype=dt, count=vertex_count)
        cols = {name: arr[name] for name in prop_names}
    elif fmt == "ascii":
        text_lines = body.decode("ascii", errors="ignore").splitlines()[:vertex_count]
        rows = [[float(tok) for tok in ln.split()] for ln in text_lines if ln.strip()]
        mat = np.asarray(rows, dtype=np.float64)
        cols = {name: mat[:, i] for i, name in enumerate(prop_names)}
    else:
        raise ValueError(f"Unsupported PLY format {fmt!r}: {ply_path}")

    for req in ("x", "y", "z"):
        if req not in cols:
            raise ValueError(f"PLY missing required vertex field {req!r}")

    positions = np.column_stack([cols["x"], cols["y"], cols["z"]]).astype(np.float32)

    if all(k in cols for k in ("scale_0", "scale_1", "scale_2")):
        scales = np.exp(
            np.clip(np.column_stack([cols["scale_0"], cols["scale_1"], cols["scale_2"]]).astype(np.float64), -12.0, 6.0)
        ).astype(np.float32)
    else:
        scales = np.full((positions.shape[0], 3), 0.02, dtype=np.float32)

    if all(k in cols for k in ("f_dc_0", "f_dc_1", "f_dc_2")):
        rgb = np.clip(
            0.5 + _SH_C0 * np.column_stack([cols["f_dc_0"], cols["f_dc_1"], cols["f_dc_2"]]).astype(np.float32),
            0.0,
            1.0,
        )
    elif all(k in cols for k in ("red", "green", "blue")):
        rgb = np.column_stack([cols["red"], cols["green"], cols["blue"]]).astype(np.float32)
        if float(rgb.max()) > 1.5:
            rgb = rgb / 255.0
        rgb = np.clip(rgb, 0.0, 1.0)
    else:
        rgb = np.full((positions.shape[0], 3), 0.75, dtype=np.float32)

    if "opacity" in cols:
        op = np.clip(cols["opacity"].astype(np.float64), -20.0, 20.0)
        alpha = (1.0 / (1.0 + np.exp(-op))).astype(np.float32)
    else:
        alpha = np.ones((positions.shape[0],), dtype=np.float32)
    rgba = np.column_stack([rgb, alpha]).astype(np.float32)

    if all(k in cols for k in ("rot_0", "rot_1", "rot_2", "rot_3")):
        rot = np.column_stack([cols["rot_0"], cols["rot_1"], cols["rot_2"], cols["rot_3"]]).astype(np.float64)
        norms = np.linalg.norm(rot, axis=1, keepdims=True)
        rot = np.where(norms > 1e-12, rot / np.where(norms > 1e-12, norms, 1.0), np.array([1.0, 0.0, 0.0, 0.0]))
    else:
        rot = np.tile(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (positions.shape[0], 1))

    return {
        "positions": positions,
        "scales": scales,
        "rgba": rgba,
        "rotations": rot.astype(np.float32),
    }


def write_splat_file(
    output_path: str | Path,
    positions: Any,
    scales: Any,
    rgba: Any,
    rotations_wxyz: Any,
    *,
    sim3_matrix: Any | None = None,
    convert_lingtu_to_gltf_yup: bool = True,
    min_opacity: float = 0.02,
    max_splats: int = 500_000,
) -> SplatExportStats:
    """Pack Gaussian splats into standard 32-byte ``.splat`` format."""
    np = _np()
    pos = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    scl = np.asarray(scales, dtype=np.float64).reshape(-1, 3)
    col = np.asarray(rgba, dtype=np.float64).reshape(-1, 4)
    rot = np.asarray(rotations_wxyz, dtype=np.float64).reshape(-1, 4)
    input_count = int(pos.shape[0])

    valid = (
        np.isfinite(pos).all(axis=1)
        & np.isfinite(scl).all(axis=1)
        & np.isfinite(col).all(axis=1)
        & np.isfinite(rot).all(axis=1)
        & (col[:, 3] >= float(min_opacity))
    )
    pos, scl, col, rot = pos[valid], scl[valid], col[valid], rot[valid]

    # Normalize incoming quaternions before rotation composition.
    norms = np.linalg.norm(rot, axis=1, keepdims=True)
    rot = rot / np.where(norms > 1e-12, norms, 1.0)

    if sim3_matrix is not None:
        mat = np.asarray(sim3_matrix, dtype=np.float64).reshape(4, 4)
        lin = mat[:3, :3]
        scale_f = float(np.cbrt(max(1e-12, abs(np.linalg.det(lin)))))
        rot_m = lin / max(scale_f, 1e-12)
        trans = mat[:3, 3]
        pos = scale_f * (pos @ rot_m.T) + trans
        scl = scl * scale_f
        rot = quat_mul_wxyz(rotation_matrix_to_quat_wxyz(rot_m), rot)

    if pos.shape[0] > 0:
        bounds_min = [float(v) for v in pos.min(axis=0)]
        bounds_max = [float(v) for v in pos.max(axis=0)]
    else:
        bounds_min = [0.0, 0.0, 0.0]
        bounds_max = [0.0, 0.0, 0.0]

    coord_frame = "lingtu_zup"
    if convert_lingtu_to_gltf_yup:
        # LingTu (x, y, z) -> glTF/Three.js (x, z, -y) == Rx(-pi/2).
        pos_yup = np.empty_like(pos)
        pos_yup[:, 0] = pos[:, 0]
        pos_yup[:, 1] = pos[:, 2]
        pos_yup[:, 2] = -pos[:, 1]
        pos = pos_yup
        rot = quat_mul_wxyz(_Q_LINGTU_TO_GLTF_YUP, rot)
        coord_frame = "gltf_yup"

    # Sort descending by visual importance (ellipsoid volume * opacity).
    if pos.shape[0] > 0:
        importance = scl[:, 0] * scl[:, 1] * scl[:, 2] * col[:, 3]
        order = np.argsort(-importance, kind="mergesort")
        if max_splats > 0 and order.size > max_splats:
            order = order[:max_splats]
        pos = pos[order]
        scl = scl[order]
        col = col[order]
        rot = rot[order]

    n_out = int(pos.shape[0])
    record_dt = np.dtype(
        [
            ("pos", "<f4", (3,)),
            ("scale", "<f4", (3,)),
            ("rgba", "u1", (4,)),
            ("rot", "u1", (4,)),
        ]
    )
    assert record_dt.itemsize == SPLAT_RECORD_BYTES
    packed = np.empty(n_out, dtype=record_dt)
    if n_out > 0:
        packed["pos"] = pos.astype(np.float32)
        packed["scale"] = np.clip(scl, 1e-6, 100.0).astype(np.float32)
        packed["rgba"] = np.clip(np.rint(col * 255.0), 0.0, 255.0).astype(np.uint8)
        packed["rot"] = np.clip(np.rint(rot * 128.0 + 128.0), 0.0, 255.0).astype(np.uint8)

    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(out_path.suffix + ".tmp")
    raw_bytes = packed.tobytes()
    tmp_path.write_bytes(raw_bytes)
    os.replace(tmp_path, out_path)

    return SplatExportStats(
        output_path=out_path,
        input_splats=input_count,
        exported_splats=n_out,
        size_bytes=len(raw_bytes),
        coordinate_frame=coord_frame,
        bounds_min=bounds_min,
        bounds_max=bounds_max,
    )


def read_splat_file(path: str | Path) -> dict[str, Any]:
    """Read a 32-byte ``.splat`` binary file back into unpacked NumPy arrays."""
    np = _np()
    raw = Path(path).read_bytes()
    if len(raw) % SPLAT_RECORD_BYTES != 0:
        raise ValueError(f"Invalid .splat size ({len(raw)} bytes, not a multiple of {SPLAT_RECORD_BYTES})")
    count = len(raw) // SPLAT_RECORD_BYTES
    record_dt = np.dtype(
        [
            ("pos", "<f4", (3,)),
            ("scale", "<f4", (3,)),
            ("rgba", "u1", (4,)),
            ("rot", "u1", (4,)),
        ]
    )
    arr = np.frombuffer(raw, dtype=record_dt, count=count)
    rot = (arr["rot"].astype(np.float32) - 128.0) / 128.0
    norms = np.linalg.norm(rot, axis=1, keepdims=True)
    rot = rot / np.where(norms > 1e-6, norms, 1.0)
    return {
        "positions": arr["pos"].copy(),
        "scales": arr["scale"].copy(),
        "rgba": arr["rgba"].astype(np.float32) / 255.0,
        "rotations": rot,
    }


def _py_ply_to_splat(
    ply_path: str,
    output_path: str,
    sim3_matrix: Any | None = None,
    convert_lingtu_to_gltf_yup: bool = True,
    min_opacity: float = 0.02,
    max_splats: int = 500_000,
) -> tuple[int, int, int, str, list[float], list[float]]:
    data = load_3dgs_ply(ply_path)
    stats = write_splat_file(
        output_path,
        data["positions"],
        data["scales"],
        data["rgba"],
        data["rotations"],
        sim3_matrix=sim3_matrix,
        convert_lingtu_to_gltf_yup=convert_lingtu_to_gltf_yup,
        min_opacity=min_opacity,
        max_splats=max_splats,
    )
    return (
        stats.input_splats,
        stats.exported_splats,
        stats.size_bytes,
        stats.coordinate_frame,
        stats.bounds_min,
        stats.bounds_max,
    )


def ply_to_splat(
    ply_path: str | Path,
    output_path: str | Path,
    *,
    sim3_matrix: Any | None = None,
    convert_lingtu_to_gltf_yup: bool = True,
    min_opacity: float = 0.02,
    max_splats: int = 500_000,
) -> SplatExportStats:
    """Convert a 3DGS ``.ply`` file directly into an aligned WebGL ``.splat`` file."""
    out_path = Path(output_path)
    (
        input_splats,
        exported_splats,
        size_bytes,
        coordinate_frame,
        bounds_min,
        bounds_max,
    ) = _ply_to_splat_kernel(
        str(ply_path),
        str(out_path),
        sim3_matrix,
        bool(convert_lingtu_to_gltf_yup),
        float(min_opacity),
        int(max_splats),
    )
    return SplatExportStats(
        output_path=out_path,
        input_splats=input_splats,
        exported_splats=exported_splats,
        size_bytes=size_bytes,
        coordinate_frame=coordinate_frame,
        bounds_min=bounds_min,
        bounds_max=bounds_max,
    )


def write_3dgs_ply_for_test(
    path: str | Path,
    positions: Any,
    scales: Any,
    rgb: Any,
    opacity_logits: Any,
    rotations_wxyz: Any,
) -> Path:
    """Write a minimal binary_little_endian 3DGS ``.ply`` file (useful for tests/exports)."""
    np = _np()
    pos = np.asarray(positions, dtype="<f4").reshape(-1, 3)
    n = pos.shape[0]
    log_scl = np.log(np.clip(np.asarray(scales, dtype="<f4").reshape(n, 3), 1e-6, 100.0))
    dc = ((np.clip(np.asarray(rgb, dtype="<f4").reshape(n, 3), 0.0, 1.0) - 0.5) / _SH_C0).astype("<f4")
    op = np.asarray(opacity_logits, dtype="<f4").reshape(n, 1)
    rot = np.asarray(rotations_wxyz, dtype="<f4").reshape(n, 4)

    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"element vertex {n}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property float f_dc_0\nproperty float f_dc_1\nproperty float f_dc_2\n"
        "property float opacity\n"
        "property float scale_0\nproperty float scale_1\nproperty float scale_2\n"
        "property float rot_0\nproperty float rot_1\nproperty float rot_2\nproperty float rot_3\n"
        "end_header\n"
    ).encode("ascii")

    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "wb") as fh:
        fh.write(header)
        for i in range(n):
            fh.write(
                struct.pack(
                    "<14f",
                    float(pos[i, 0]), float(pos[i, 1]), float(pos[i, 2]),
                    float(dc[i, 0]), float(dc[i, 1]), float(dc[i, 2]),
                    float(op[i, 0]),
                    float(log_scl[i, 0]), float(log_scl[i, 1]), float(log_scl[i, 2]),
                    float(rot[i, 0]), float(rot[i, 1]), float(rot[i, 2]), float(rot[i, 3]),
                )
            )
    return out


from kernels.perception.vision_core.loader import load_vision_fn

_ply_to_splat_kernel = load_vision_fn("ply_to_splat", _py_ply_to_splat)
