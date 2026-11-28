"""Pure-Python / NumPy fallback for structural GLB reconstruction and PCD/GLB I/O.

Loaded lazily only when ``lingtu_vision_core`` is unavailable, disabled via
``LINGTU_VISION_CORE_DISABLE=1``, or when ``load_pcd_xyz`` / ``write_glb`` is
called directly from Python.
"""

from __future__ import annotations

import json
import math
import os
import struct
from pathlib import Path
from typing import Any

_GLB_MAGIC = 0x46546C67  # b"glTF"
_GLB_VERSION = 2
_CHUNK_JSON = 0x4E4F534A  # b"JSON"
_CHUNK_BIN = 0x004E4942   # b"BIN\0"

# Restrained architectural palette (linear/sRGB neutral tones for 3D nav scene).
_COLOR_FLOOR = (0.18, 0.22, 0.27)
_COLOR_WALL_TOP = (0.72, 0.77, 0.83)
_COLOR_WALL_SIDE = (0.56, 0.62, 0.69)
_COLOR_MID_TOP = (0.44, 0.59, 0.68)
_COLOR_MID_SIDE = (0.35, 0.49, 0.58)
_COLOR_LOW_TOP = (0.58, 0.56, 0.51)
_COLOR_LOW_SIDE = (0.48, 0.46, 0.42)


def _np():
    import numpy as np

    return np


def _lzf_decompress(data: bytes, expected_size: int) -> bytes:
    """Decompress a PCL LZF payload into raw bytes."""
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            length = ctrl + 1
            if i + length > n:
                raise ValueError("Truncated LZF literal run")
            out.extend(data[i : i + length])
            i += length
        else:
            length = ctrl >> 5
            ref_offset = ((ctrl & 0x1F) << 8) + 1
            if length == 7:
                if i >= n:
                    raise ValueError("Truncated LZF extended length")
                length += data[i]
                i += 1
            if i >= n:
                raise ValueError("Truncated LZF back-reference")
            ref_offset += data[i]
            i += 1
            length += 2
            ref_pos = len(out) - ref_offset
            if ref_pos < 0:
                raise ValueError("Invalid LZF back-reference")
            for _ in range(length):
                out.append(out[ref_pos])
                ref_pos += 1
    if expected_size > 0 and len(out) != expected_size:
        raise ValueError(f"LZF size mismatch: expected {expected_size}, got {len(out)}")
    return bytes(out)


def _unpack_rgb_field(raw_values: Any) -> Any:
    """Convert PCL packed float/uint32 rgb field into (N, 3) float32 in [0, 1]."""
    np = _np()
    packed = raw_values.view(np.uint32)
    r = ((packed >> 16) & 0xFF).astype(np.float32) / 255.0
    g = ((packed >> 8) & 0xFF).astype(np.float32) / 255.0
    b = (packed & 0xFF).astype(np.float32) / 255.0
    return np.stack([r, g, b], axis=1)


def _pcd_numpy_dtype(type_code: str, size: int) -> str:
    if type_code == "F":
        return f"<f{size}"
    if type_code == "I":
        return f"<i{size}"
    if type_code == "U":
        return f"<u{size}"
    raise ValueError(f"Unsupported PCD field type {type_code!r} size {size}")


def load_pcd_xyz(path: str | Path) -> tuple[Any, Any | None]:
    """Read a PCD file (ascii, binary, or binary_compressed) into (xyz, rgb)."""
    np = _np()
    pcd_path = Path(path)
    raw = pcd_path.read_bytes()

    header_end = -1
    lines: list[str] = []
    pos = 0
    while pos < len(raw):
        nl = raw.find(b"\n", pos)
        if nl == -1:
            break
        line = raw[pos:nl].decode("ascii", errors="ignore").strip()
        pos = nl + 1
        if not line or line.startswith("#"):
            continue
        lines.append(line)
        if line.upper().startswith("DATA "):
            header_end = pos
            break
    if header_end < 0:
        raise ValueError(f"Invalid PCD header (missing DATA): {pcd_path}")

    header: dict[str, list[str]] = {}
    for line in lines:
        parts = line.split()
        if parts:
            header[parts[0].upper()] = parts[1:]

    fields = [f.lower() for f in header.get("FIELDS", [])]
    sizes = [int(s) for s in header.get("SIZE", [])]
    types = [t.upper() for t in header.get("TYPE", [])]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    points = int(header.get("POINTS", ["0"])[0])
    data_mode = header.get("DATA", [""])[0].lower()

    if not fields or len(sizes) != len(fields) or len(types) != len(fields):
        raise ValueError(f"Malformed PCD field metadata: {pcd_path}")
    for axis in ("x", "y", "z"):
        if axis not in fields:
            raise ValueError(f"PCD missing required field {axis!r}: {pcd_path}")
    if points <= 0:
        return np.empty((0, 3), dtype=np.float32), None

    rgb_field = "rgb" if "rgb" in fields else ("rgba" if "rgba" in fields else None)
    payload = raw[header_end:]

    if data_mode == "ascii":
        ix, iy, iz = fields.index("x"), fields.index("y"), fields.index("z")
        irgb = fields.index(rgb_field) if rgb_field else -1
        col_starts: list[int] = []
        col = 0
        for c in counts:
            col_starts.append(col)
            col += c
        cx, cy, cz = col_starts[ix], col_starts[iy], col_starts[iz]
        crgb = col_starts[irgb] if irgb >= 0 else -1
        text_lines = payload.decode("ascii", errors="ignore").splitlines()
        xyz_list: list[tuple[float, float, float]] = []
        rgb_vals: list[float] = []
        for text_line in text_lines:
            tokens = text_line.split()
            if len(tokens) < col:
                continue
            try:
                xyz_list.append((float(tokens[cx]), float(tokens[cy]), float(tokens[cz])))
                if crgb >= 0:
                    rgb_vals.append(float(tokens[crgb]))
            except ValueError:
                continue
        xyz = np.asarray(xyz_list, dtype=np.float32)
        if xyz.size == 0:
            return np.empty((0, 3), dtype=np.float32), None
        rgb = None
        if crgb >= 0 and len(rgb_vals) == len(xyz_list):
            if types[irgb] == "F":
                rgb = _unpack_rgb_field(np.asarray(rgb_vals, dtype=np.float32))
            else:
                rgb = _unpack_rgb_field(np.asarray(rgb_vals, dtype=np.uint32))
        return xyz, rgb

    if data_mode == "binary":
        if (
            fields == ["x", "y", "z"]
            and types == ["F", "F", "F"]
            and sizes == [4, 4, 4]
            and counts == [1, 1, 1]
        ):
            n_avail = min(points, len(payload) // 12)
            xyz = np.frombuffer(payload, dtype="<f4", count=n_avail * 3).reshape(n_avail, 3)
            return xyz, None
        dtype_fields: list[tuple[str, str] | tuple[str, str, tuple[int, ...]]] = []
        for name, t, s, c in zip(fields, types, sizes, counts):
            dt = _pcd_numpy_dtype(t, s)
            if c == 1:
                dtype_fields.append((name, dt))
            else:
                dtype_fields.append((name, dt, (c,)))
        struct_dt = np.dtype(dtype_fields)
        n_avail = min(points, len(payload) // struct_dt.itemsize)
        arr = np.frombuffer(payload, dtype=struct_dt, count=n_avail)
        xyz = np.empty((n_avail, 3), dtype=np.float32)
        xyz[:, 0] = arr["x"]
        xyz[:, 1] = arr["y"]
        xyz[:, 2] = arr["z"]
        rgb = _unpack_rgb_field(arr[rgb_field]) if rgb_field and sizes[fields.index(rgb_field)] == 4 else None
        return xyz, rgb

    if data_mode == "binary_compressed":
        if len(payload) < 8:
            raise ValueError(f"Truncated binary_compressed PCD: {pcd_path}")
        comp_size, uncomp_size = struct.unpack_from("<II", payload, 0)
        uncompressed = _lzf_decompress(payload[8 : 8 + comp_size], uncomp_size)
        offset = 0
        cols: dict[str, Any] = {}
        for name, t, s, c in zip(fields, types, sizes, counts):
            dt = np.dtype(_pcd_numpy_dtype(t, s))
            n_bytes = points * c * s
            chunk = uncompressed[offset : offset + n_bytes]
            offset += n_bytes
            arr = np.frombuffer(chunk, dtype=dt)
            if c > 1:
                arr = arr.reshape(points, c)
            cols[name] = arr
        xyz = np.column_stack(
            [cols["x"].astype(np.float32), cols["y"].astype(np.float32), cols["z"].astype(np.float32)]
        )
        rgb = (
            _unpack_rgb_field(cols[rgb_field])
            if rgb_field and sizes[fields.index(rgb_field)] == 4
            else None
        )
        return np.ascontiguousarray(xyz, dtype=np.float32), rgb

    raise ValueError(f"Unsupported PCD DATA mode {data_mode!r}: {pcd_path}")


def _pad4(data: bytes, pad_byte: bytes) -> bytes:
    rem = len(data) & 3
    return data if rem == 0 else data + pad_byte * (4 - rem)


def write_glb(
    output_path: str | Path,
    positions: Any,
    normals: Any,
    colors: Any,
    indices: Any,
    *,
    double_sided: bool = False,
) -> int:
    """Write a self-contained binary glTF 2.0 (.glb) file with PBR matte shading."""
    np = _np()
    pos = np.ascontiguousarray(positions, dtype="<f4").reshape(-1, 3)
    nrm = np.ascontiguousarray(normals, dtype="<f4").reshape(-1, 3)
    col = np.ascontiguousarray(np.clip(colors, 0.0, 1.0), dtype="<f4").reshape(-1, 3)
    idx = np.ascontiguousarray(indices, dtype="<u4").reshape(-1)
    if pos.shape[0] == 0 or idx.size == 0:
        raise ValueError("Cannot write empty GLB mesh")

    pos_bytes = pos.tobytes()
    nrm_bytes = nrm.tobytes()
    col_bytes = col.tobytes()
    idx_bytes = idx.tobytes()

    pos_off = 0
    nrm_off = pos_off + len(pos_bytes)
    col_off = nrm_off + len(nrm_bytes)
    idx_off = col_off + len(col_bytes)
    bin_blob = _pad4(pos_bytes + nrm_bytes + col_bytes + idx_bytes, b"\x00")

    pos_min = [float(v) for v in pos.min(axis=0)]
    pos_max = [float(v) for v in pos.max(axis=0)]

    gltf = {
        "asset": {"version": "2.0", "generator": "lingtu-structural-mesh"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"name": "LingTuScene", "mesh": 0}],
        "materials": [
            {
                "name": "ArchitecturalMatte",
                "doubleSided": bool(double_sided),
                "pbrMetallicRoughness": {
                    "baseColorFactor": [1.0, 1.0, 1.0, 1.0],
                    "metallicFactor": 0.0,
                    "roughnessFactor": 0.88,
                },
            }
        ],
        "meshes": [
            {
                "name": "StructuralScene",
                "primitives": [
                    {
                        "attributes": {
                            "POSITION": 0,
                            "NORMAL": 1,
                            "COLOR_0": 2,
                        },
                        "indices": 3,
                        "material": 0,
                        "mode": 4,
                    }
                ],
            }
        ],
        "buffers": [{"byteLength": len(bin_blob)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": pos_off, "byteLength": len(pos_bytes), "target": 34962},
            {"buffer": 0, "byteOffset": nrm_off, "byteLength": len(nrm_bytes), "target": 34962},
            {"buffer": 0, "byteOffset": col_off, "byteLength": len(col_bytes), "target": 34962},
            {"buffer": 0, "byteOffset": idx_off, "byteLength": len(idx_bytes), "target": 34963},
        ],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": int(pos.shape[0]),
                "type": "VEC3",
                "min": pos_min,
                "max": pos_max,
            },
            {"bufferView": 1, "componentType": 5126, "count": int(nrm.shape[0]), "type": "VEC3"},
            {"bufferView": 2, "componentType": 5126, "count": int(col.shape[0]), "type": "VEC3"},
            {"bufferView": 3, "componentType": 5125, "count": int(idx.size), "type": "SCALAR"},
        ],
    }

    json_blob = _pad4(json.dumps(gltf, separators=(",", ":")).encode("utf-8"), b" ")
    total_len = 12 + 8 + len(json_blob) + 8 + len(bin_blob)
    header = struct.pack("<III", _GLB_MAGIC, _GLB_VERSION, total_len)
    json_hdr = struct.pack("<II", len(json_blob), _CHUNK_JSON)
    bin_hdr = struct.pack("<II", len(bin_blob), _CHUNK_BIN)

    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(out_path.suffix + ".tmp")
    with open(tmp_path, "wb") as fh:
        fh.write(header)
        fh.write(json_hdr)
        fh.write(json_blob)
        fh.write(bin_hdr)
        fh.write(bin_blob)
    os.replace(tmp_path, out_path)
    return total_len


def _estimate_floor_z(z: Any) -> float:
    np = _np()
    if z.size > 200_000:
        z = z[:: max(1, z.size // 200_000)]
    z_lo, z_mid = (float(v) for v in np.percentile(z, (1.0, 50.0)))
    lower = z[(z >= z_lo - 0.1) & (z <= max(z_mid, z_lo + 0.4))]
    if lower.size < 16:
        return float(np.percentile(z, 5.0))
    bin_w = 0.05
    n_bins = max(4, min(200, int(math.ceil((float(lower.max()) - float(lower.min())) / bin_w))))
    hist, edges = np.histogram(lower, bins=n_bins)
    peak = int(np.argmax(hist))
    return float(0.5 * (edges[peak] + edges[peak + 1]))


def _bucket_quantiles(
    cell_ids: Any,
    values: Any,
    num_cells: int,
    val_min: float,
    val_max: float,
    quantiles: tuple[float, ...],
    min_count: int = 1,
    bin_step: float = 0.04,
) -> tuple[Any, Any, Any, list[Any]]:
    np = _np()
    counts = np.bincount(cell_ids, minlength=num_cells)
    active = np.flatnonzero(counts >= min_count)
    if active.size == 0:
        empty_i = np.empty((0,), dtype=np.int64)
        return empty_i, empty_i, np.empty((0,), dtype=np.int32), [np.empty((0,), dtype=np.float32) for _ in quantiles]

    remap = np.full(num_cells, -1, dtype=np.int32)
    remap[active] = np.arange(active.size, dtype=np.int32)
    dense = remap[cell_ids]
    keep = dense >= 0
    dense_kept = dense[keep].astype(np.int64, copy=False)
    vals_kept = values[keep]

    span = max(bin_step, float(val_max - val_min))
    n_bins = max(4, min(128, int(math.ceil(span / bin_step)) + 1))
    inv_step = float(n_bins - 1) / span
    z_bin = np.clip(np.rint((vals_kept - val_min) * inv_step).astype(np.int64), 0, n_bins - 1)

    m = int(active.size)
    hist = np.bincount(dense_kept * n_bins + z_bin, minlength=m * n_bins).reshape(m, n_bins)
    cdf = np.cumsum(hist, axis=1)
    act_counts = counts[active].astype(np.int64, copy=False)

    q_arrays: list[Any] = []
    step = span / float(n_bins - 1)
    for q in quantiles:
        target = 1 + np.rint(q * (act_counts - 1)).astype(np.int64)
        bin_idx = np.argmax(cdf >= target[:, None], axis=1)
        q_arrays.append((val_min + bin_idx.astype(np.float32) * step).astype(np.float32))
    return active.astype(np.int64, copy=False), act_counts, dense, q_arrays


def _greedy_merge_2d(grid: Any) -> list[tuple[int, int, int, int, int]]:
    nx, ny = grid.shape
    visited = [[False] * ny for _ in range(nx)]
    rects: list[tuple[int, int, int, int, int]] = []
    rows = grid.tolist()
    for ix in range(nx):
        row_codes = rows[ix]
        row_vis = visited[ix]
        for iy in range(ny):
            code = row_codes[iy]
            if code == 0 or row_vis[iy]:
                continue
            y1 = iy + 1
            while y1 < ny and row_codes[y1] == code and not row_vis[y1]:
                y1 += 1
            x1 = ix + 1
            while x1 < nx:
                next_codes = rows[x1]
                next_vis = visited[x1]
                ok = True
                for ky in range(iy, y1):
                    if next_codes[ky] != code or next_vis[ky]:
                        ok = False
                        break
                if not ok:
                    break
                x1 += 1
            for kx in range(ix, x1):
                vis_row = visited[kx]
                for ky in range(iy, y1):
                    vis_row[ky] = True
            rects.append((ix, iy, x1, y1, code))
    return rects


def _emit_boxes_numpy(
    boxes_lingtu: Any,
    top_colors: Any,
    side_colors: Any,
    *,
    vertex_offset: int = 0,
    include_bottom: bool = False,
) -> tuple[Any, Any, Any, Any]:
    np = _np()
    b = int(boxes_lingtu.shape[0])
    if b == 0:
        empty_f = np.empty((0, 3), dtype=np.float32)
        return empty_f, empty_f, empty_f, np.empty((0,), dtype=np.uint32)

    gx0 = boxes_lingtu[:, 0]
    gx1 = boxes_lingtu[:, 1]
    gy0 = boxes_lingtu[:, 4]
    gy1 = boxes_lingtu[:, 5]
    gz0 = -boxes_lingtu[:, 3]
    gz1 = -boxes_lingtu[:, 2]

    n_faces = 6 if include_bottom else 5
    pos = np.empty((b, n_faces, 4, 3), dtype=np.float32)
    nrm = np.empty((b, n_faces, 4, 3), dtype=np.float32)
    col = np.empty((b, n_faces, 4, 3), dtype=np.float32)

    def _set_face(fi: int, vx: tuple, vy: tuple, vz: tuple, normal: tuple[float, float, float], rgb: Any) -> None:
        for vi in range(4):
            pos[:, fi, vi, 0] = vx[vi]
            pos[:, fi, vi, 1] = vy[vi]
            pos[:, fi, vi, 2] = vz[vi]
        nrm[:, fi, :, 0] = normal[0]
        nrm[:, fi, :, 1] = normal[1]
        nrm[:, fi, :, 2] = normal[2]
        col[:, fi, :, :] = rgb[:, None, :]

    side_shaded = side_colors * np.array([0.92, 0.92, 0.94], dtype=np.float32)
    _set_face(0, (gx0, gx1, gx1, gx0), (gy1, gy1, gy1, gy1), (gz1, gz1, gz0, gz0), (0.0, 1.0, 0.0), top_colors)
    _set_face(1, (gx0, gx1, gx1, gx0), (gy0, gy0, gy1, gy1), (gz1, gz1, gz1, gz1), (0.0, 0.0, 1.0), side_colors)
    _set_face(2, (gx1, gx0, gx0, gx1), (gy0, gy0, gy1, gy1), (gz0, gz0, gz0, gz0), (0.0, 0.0, -1.0), side_colors)
    _set_face(3, (gx1, gx1, gx1, gx1), (gy0, gy0, gy1, gy1), (gz1, gz0, gz0, gz1), (1.0, 0.0, 0.0), side_shaded)
    _set_face(4, (gx0, gx0, gx0, gx0), (gy0, gy0, gy1, gy1), (gz0, gz1, gz1, gz0), (-1.0, 0.0, 0.0), side_shaded)
    if include_bottom:
        _set_face(
            5,
            (gx0, gx1, gx1, gx0),
            (gy0, gy0, gy0, gy0),
            (gz0, gz0, gz1, gz1),
            (0.0, -1.0, 0.0),
            side_colors * np.float32(0.72),
        )

    verts_per_box = n_faces * 4
    face_quad = np.array([0, 1, 2, 0, 2, 3], dtype=np.uint32)
    box_idx = (np.arange(n_faces, dtype=np.uint32)[:, None] * 4 + face_quad[None, :]).ravel()
    box_bases = vertex_offset + np.arange(b, dtype=np.uint32) * verts_per_box
    idx = (box_bases[:, None] + box_idx[None, :]).ravel()
    return pos.reshape(-1, 3), nrm.reshape(-1, 3), col.reshape(-1, 3), idx


def _remove_isolated_cells(mask: Any) -> Any:
    np = _np()
    if mask.shape[0] < 3 or mask.shape[1] < 3:
        return mask
    padded = np.pad(mask.astype(np.int16), 1, mode="constant")
    neighbors = (
        padded[:-2, :-2] + padded[:-2, 1:-1] + padded[:-2, 2:]
        + padded[1:-1, :-2] + padded[1:-1, 2:]
        + padded[2:, :-2] + padded[2:, 1:-1] + padded[2:, 2:]
    )
    return mask & (neighbors >= 1)


def _close_floor_holes(mask: Any) -> Any:
    np = _np()
    if mask.shape[0] < 3 or mask.shape[1] < 3:
        return mask
    padded = np.pad(mask.astype(np.int16), 1, mode="constant")
    cardinals = padded[:-2, 1:-1] + padded[2:, 1:-1] + padded[1:-1, :-2] + padded[1:-1, 2:]
    return mask | (cardinals >= 3)


def _smooth_wall_bins(occ: Any, bins: Any) -> Any:
    np = _np()
    if occ.shape[0] < 3 or occ.shape[1] < 3:
        return bins
    o = occ.astype(np.int32)
    b = np.where(occ, bins, 0)
    po = np.pad(o, 1, mode="constant")
    pb = np.pad(b, 1, mode="constant")
    cnt = o + po[:-2, 1:-1] + po[2:, 1:-1] + po[1:-1, :-2] + po[1:-1, 2:]
    total = b + pb[:-2, 1:-1] + pb[2:, 1:-1] + pb[1:-1, :-2] + pb[1:-1, 2:]
    return np.where(occ & (cnt > 0), np.rint(total / np.maximum(cnt, 1)).astype(np.int32), bins)


def _compute_structural_mesh(
    points_xyz: Any,
    points_rgb: Any | None,
    cell_size_m: float,
    ground_cell_size_m: float,
    min_obstacle_height_m: float,
    max_wall_height_m: float,
    height_quant_m: float,
    overhang_clearance_m: float,
    min_cell_points: int,
    floor_thickness_m: float,
    use_point_rgb: bool,
) -> tuple[Any, Any, Any, Any, int, int, float, int, list[float], list[float]]:
    """Pure-Python / NumPy point-cloud to glTF mesh buffers fallback."""
    np = _np()
    if (
        not math.isfinite(cell_size_m)
        or cell_size_m <= 0.0
        or not math.isfinite(ground_cell_size_m)
        or ground_cell_size_m <= 0.0
        or not math.isfinite(min_obstacle_height_m)
        or not math.isfinite(max_wall_height_m)
        or max_wall_height_m <= 0.0
        or not math.isfinite(height_quant_m)
        or not math.isfinite(overhang_clearance_m)
        or not math.isfinite(floor_thickness_m)
    ):
        raise ValueError("Invalid non-finite or non-positive structural mesh parameters")

    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    input_count = int(pts.shape[0])
    if input_count < 8:
        raise ValueError("Not enough valid 3D points to build structural mesh")

    z_all = pts[:, 2]
    stride = max(1, input_count // 200_000)
    z_probe = z_all[::stride]
    z_probe = z_probe[np.isfinite(z_probe)]
    if z_probe.size < 8:
        z_probe = z_all[np.isfinite(z_all)]
    if z_probe.size < 8:
        raise ValueError("Not enough valid 3D points to build structural mesh")
    floor_z = _estimate_floor_z(z_probe)

    z_lo_lim = np.float32(floor_z - 0.6)
    z_hi_lim = np.float32(floor_z + max_wall_height_m + 0.25)
    keep = (
        (z_all >= z_lo_lim)
        & (z_all <= z_hi_lim)
        & np.isfinite(pts[:, 0])
        & np.isfinite(pts[:, 1])
    )
    pts = pts[keep]
    rgb = None
    if points_rgb is not None and use_point_rgb:
        rgb_arr = np.asarray(points_rgb, dtype=np.float32).reshape(-1, 3)
        if rgb_arr.shape[0] == input_count:
            rgb = np.clip(rgb_arr[keep], 0.0, 1.0)
    if pts.shape[0] < 8:
        raise ValueError("No points remain within vertical structural bounds")

    filtered_count = int(pts.shape[0])
    min_xy = pts[:, :2].min(axis=0)
    max_xy = pts[:, :2].max(axis=0)
    span_xy = np.maximum(max_xy - min_xy, cell_size_m)

    cell = float(cell_size_m)
    max_cells_axis = 360
    if float(span_xy.max()) / cell > max_cells_axis:
        cell = float(span_xy.max()) / max_cells_axis

    g_cell = max(float(ground_cell_size_m), cell * 2.5)
    gx_n = max(1, int(math.ceil(float(span_xy[0]) / g_cell)))
    gy_n = max(1, int(math.ceil(float(span_xy[1]) / g_cell)))
    inv_g = np.float32(1.0 / g_cell)
    px = pts[:, 0]
    py = pts[:, 1]
    pz = pts[:, 2]
    gix = np.clip(((px - min_xy[0]) * inv_g).astype(np.int32), 0, gx_n - 1)
    giy = np.clip(((py - min_xy[1]) * inv_g).astype(np.int32), 0, gy_n - 1)
    g_flat_all = gix * np.int32(gy_n) + giy

    low_mask = pz <= np.float32(floor_z + 0.45)
    floor_grid_z = np.full((gx_n, gy_n), floor_z, dtype=np.float32)
    floor_occ = np.zeros((gx_n, gy_n), dtype=bool)

    if np.any(low_mask):
        u_ok, _, _, (z_local,) = _bucket_quantiles(
            g_flat_all[low_mask],
            pz[low_mask],
            gx_n * gy_n,
            floor_z - 0.60,
            floor_z + 0.45,
            (0.20,),
            min_count=2,
            bin_step=0.03,
        )
        if u_ok.size > 0:
            near = np.abs(z_local - floor_z) <= 0.45
            u_ok = u_ok[near]
            z_local = z_local[near]
            floor_grid_z[u_ok // gy_n, u_ok % gy_n] = z_local
            floor_occ[u_ok // gy_n, u_ok % gy_n] = True

    all_occ = np.zeros(gx_n * gy_n, dtype=bool)
    all_occ[g_flat_all] = True
    floor_occ = _close_floor_holes(floor_occ | all_occ.reshape(gx_n, gy_n))

    floor_step = 0.12
    floor_q = np.zeros((gx_n, gy_n), dtype=np.int32)
    floor_bins = np.rint((floor_grid_z - floor_z) / floor_step).astype(np.int32)
    floor_bins = _smooth_wall_bins(floor_occ, floor_bins)
    floor_code_offset = int(abs(int(floor_bins.min()))) + 2 if floor_bins.size else 2
    floor_q[floor_occ] = floor_bins[floor_occ] + floor_code_offset
    floor_rects = _greedy_merge_2d(floor_q)

    local_ground_per_pt = floor_grid_z.ravel()[g_flat_all]
    rel_z = pz - local_ground_per_pt
    obs_mask = (rel_z >= np.float32(min_obstacle_height_m)) & (rel_z <= np.float32(max_wall_height_m))

    nx = max(1, int(math.ceil(float(span_xy[0]) / cell)) + 1)
    ny = max(1, int(math.ceil(float(span_xy[1]) / cell)) + 1)

    struct_code = np.zeros((nx, ny), dtype=np.int32)
    cell_rgb_grid: Any | None = None
    b_off = 0
    t_off = 0
    q_step = max(0.05, float(height_quant_m))

    if np.any(obs_mask):
        obs_rel = rel_z[obs_mask]
        obs_rgb = rgb[obs_mask] if rgb is not None else None
        inv_c = np.float32(1.0 / cell)
        ix = np.clip(((px[obs_mask] - min_xy[0]) * inv_c).astype(np.int32), 0, nx - 1)
        iy = np.clip(((py[obs_mask] - min_xy[1]) * inv_c).astype(np.int32), 0, ny - 1)
        flat = ix * np.int32(ny) + iy

        u_ok, cnt_ok, dense_obs, (rel_p10, rel_p90) = _bucket_quantiles(
            flat,
            obs_rel,
            nx * ny,
            float(min_obstacle_height_m),
            float(max_wall_height_m),
            (0.10, 0.90),
            min_count=max(1, int(min_cell_points)),
            bin_step=0.04,
        )
        if u_ok.size > 0:
            tall = rel_p90 >= min_obstacle_height_m
            if np.any(tall):
                u_tall = u_ok[tall]
                rel_min_c = rel_p10[tall]
                height = rel_p90[tall]
                cx_arr = u_tall // ny
                cy_arr = u_tall % ny
                cell_x = min_xy[0] + (cx_arr.astype(np.float32) + 0.5) * cell
                cell_y = min_xy[1] + (cy_arr.astype(np.float32) + 0.5) * cell
                cgx = np.clip(((cell_x - min_xy[0]) / g_cell).astype(np.int32), 0, gx_n - 1)
                cgy = np.clip(((cell_y - min_xy[1]) / g_cell).astype(np.int32), 0, gy_n - 1)
                g_z = floor_grid_z[cgx, cgy]

                is_overhang = rel_min_c > overhang_clearance_m
                base_z = np.where(is_overhang, g_z + np.rint(rel_min_c / q_step) * q_step, g_z)
                top_z = np.maximum(base_z + q_step, g_z + np.rint(height / q_step) * q_step)
                b_bin = np.rint((base_z - floor_z) / q_step).astype(np.int32)
                t_bin = np.rint((top_z - floor_z) / q_step).astype(np.int32)

                occ_mask = np.zeros((nx, ny), dtype=bool)
                occ_mask[cx_arr, cy_arr] = True
                clean_occ = _remove_isolated_cells(occ_mask)

                base_grid = np.zeros((nx, ny), dtype=np.int32)
                top_grid = np.zeros((nx, ny), dtype=np.int32)
                base_grid[cx_arr, cy_arr] = b_bin
                top_grid[cx_arr, cy_arr] = t_bin
                top_grid = _smooth_wall_bins(clean_occ, top_grid)
                top_grid = np.maximum(top_grid, base_grid + 1)

                height_m = (top_grid - base_grid) * q_step
                cat_grid = np.where(height_m >= 1.20, 2, np.where(height_m >= 0.45, 1, 0)).astype(np.int32)
                b_off = int(abs(int(base_grid.min()))) + 16
                t_off = int(abs(int(top_grid.min()))) + 16
                packed = ((cat_grid + 1) << 20) | ((base_grid + b_off) << 10) | (top_grid + t_off)
                struct_code[clean_occ] = packed[clean_occ]

                if obs_rgb is not None:
                    keep_rgb = dense_obs >= 0
                    d_rgb = dense_obs[keep_rgb]
                    rgb_kept = obs_rgb[keep_rgb]
                    m_all = int(u_ok.size)
                    mean_all = np.empty((m_all, 3), dtype=np.float32)
                    denom = cnt_ok.astype(np.float64)
                    for ch in range(3):
                        mean_all[:, ch] = (
                            np.bincount(d_rgb, weights=rgb_kept[:, ch], minlength=m_all) / denom
                        ).astype(np.float32)
                    cell_rgb_grid = np.full((nx, ny, 3), -1.0, dtype=np.float32)
                    cell_rgb_grid[cx_arr, cy_arr] = mean_all[tall]

    struct_rects = _greedy_merge_2d(struct_code)

    pos_parts: list[Any] = []
    nrm_parts: list[Any] = []
    col_parts: list[Any] = []
    idx_parts: list[Any] = []
    v_offset = 0

    thick = max(0.01, float(floor_thickness_m))
    if floor_rects:
        fr = np.asarray(floor_rects, dtype=np.float32)
        fz = floor_z + (fr[:, 4] - floor_code_offset) * floor_step
        f_boxes = np.column_stack(
            [
                min_xy[0] + fr[:, 0] * g_cell,
                np.minimum(max_xy[0], min_xy[0] + fr[:, 2] * g_cell),
                min_xy[1] + fr[:, 1] * g_cell,
                np.minimum(max_xy[1], min_xy[1] + fr[:, 3] * g_cell),
                fz - thick,
                fz,
            ]
        ).astype(np.float32)
        f_top = np.tile(np.array(_COLOR_FLOOR, dtype=np.float32), (f_boxes.shape[0], 1))
        f_side = f_top * np.array([0.80, 0.80, 0.82], dtype=np.float32)
        p, n, c, ix_a = _emit_boxes_numpy(f_boxes, f_top, f_side, vertex_offset=v_offset, include_bottom=False)
        pos_parts.append(p)
        nrm_parts.append(n)
        col_parts.append(c)
        idx_parts.append(ix_a)
        v_offset += int(p.shape[0])

    if struct_rects:
        cat_top = np.array([_COLOR_LOW_TOP, _COLOR_MID_TOP, _COLOR_WALL_TOP], dtype=np.float32)
        cat_side = np.array([_COLOR_LOW_SIDE, _COLOR_MID_SIDE, _COLOR_WALL_SIDE], dtype=np.float32)
        sr = np.asarray(struct_rects, dtype=np.int32)
        cids = sr[:, 4]
        cats = ((cids >> 20) - 1).astype(np.int32)
        b_bins = (((cids >> 10) & 0x3FF) - b_off).astype(np.float32)
        t_bins = ((cids & 0x3FF) - t_off).astype(np.float32)
        base_zs = (floor_z + b_bins * q_step).astype(np.float32)
        top_zs = (floor_z + t_bins * q_step).astype(np.float32)

        all_boxes = np.column_stack(
            [
                min_xy[0] + sr[:, 0].astype(np.float32) * cell,
                min_xy[0] + sr[:, 2].astype(np.float32) * cell,
                min_xy[1] + sr[:, 1].astype(np.float32) * cell,
                min_xy[1] + sr[:, 3].astype(np.float32) * cell,
                base_zs,
                top_zs,
            ]
        ).astype(np.float32)
        all_tops = cat_top[cats].copy()
        all_sides = cat_side[cats].copy()

        if cell_rgb_grid is not None:
            valid_f = (cell_rgb_grid[:, :, 0] >= 0.0).astype(np.int32)
            rgb_zeroed = np.where(valid_f[:, :, None] > 0, cell_rgb_grid, 0.0).astype(np.float64)
            cnt_sat = np.pad(valid_f, ((1, 0), (1, 0))).cumsum(axis=0).cumsum(axis=1)
            rgb_sat = np.pad(rgb_zeroed, ((1, 0), (1, 0), (0, 0))).cumsum(axis=0).cumsum(axis=1)
            x0, y0, x1, y1 = sr[:, 0], sr[:, 1], sr[:, 2], sr[:, 3]
            rect_cnt = cnt_sat[x1, y1] - cnt_sat[x0, y1] - cnt_sat[x1, y0] + cnt_sat[x0, y0]
            has_rgb = rect_cnt > 0
            if np.any(has_rgb):
                rect_sum = (
                    rgb_sat[x1[has_rgb], y1[has_rgb]]
                    - rgb_sat[x0[has_rgb], y1[has_rgb]]
                    - rgb_sat[x1[has_rgb], y0[has_rgb]]
                    + rgb_sat[x0[has_rgb], y0[has_rgb]]
                )
                mean_c = (rect_sum / rect_cnt[has_rgb, None]).astype(np.float32)
                blended = 0.72 * mean_c + 0.28 * all_tops[has_rgb]
                all_tops[has_rgb] = blended
                all_sides[has_rgb] = blended * np.array([0.88, 0.88, 0.90], dtype=np.float32)

        overhang_z = floor_z + overhang_clearance_m * 0.5
        is_oh = base_zs > overhang_z
        for mask, inc_bot in ((~is_oh, False), (is_oh, True)):
            if not np.any(mask):
                continue
            p, n, c, ix_a = _emit_boxes_numpy(
                all_boxes[mask],
                all_tops[mask],
                all_sides[mask],
                vertex_offset=v_offset,
                include_bottom=inc_bot,
            )
            pos_parts.append(p)
            nrm_parts.append(n)
            col_parts.append(c)
            idx_parts.append(ix_a)
            v_offset += int(p.shape[0])

    pos_all = np.concatenate(pos_parts, axis=0)
    nrm_all = np.concatenate(nrm_parts, axis=0)
    col_all = np.concatenate(col_parts, axis=0)
    idx_all = np.concatenate(idx_parts, axis=0)
    bounds_min = [float(v) for v in pts.min(axis=0)]
    bounds_max = [float(v) for v in pts.max(axis=0)]
    return (
        pos_all,
        nrm_all,
        col_all,
        idx_all,
        len(floor_rects),
        len(struct_rects),
        float(floor_z),
        filtered_count,
        bounds_min,
        bounds_max,
    )


def py_build_structural_glb(
    points_xyz: Any,
    points_rgb: Any | None,
    output_path: str,
    cell_size_m: float,
    ground_cell_size_m: float,
    min_obstacle_height_m: float,
    max_wall_height_m: float,
    height_quant_m: float,
    overhang_clearance_m: float,
    min_cell_points: int,
    floor_thickness_m: float,
    use_point_rgb: bool,
) -> tuple[int, int, int, int, int, int, float, list[float], list[float], int]:
    """Pure-Python fallback computing mesh buffers and writing a binary ``.glb``."""
    np = _np()
    pts = np.asarray(points_xyz, dtype=np.float32).reshape(-1, 3)
    input_count = int(pts.shape[0])
    (
        pos_all,
        nrm_all,
        col_all,
        idx_all,
        floor_blocks,
        structure_blocks,
        floor_z,
        filtered_count,
        bounds_min,
        bounds_max,
    ) = _compute_structural_mesh(
        pts,
        points_rgb,
        cell_size_m,
        ground_cell_size_m,
        min_obstacle_height_m,
        max_wall_height_m,
        height_quant_m,
        overhang_clearance_m,
        min_cell_points,
        floor_thickness_m,
        use_point_rgb,
    )
    size_bytes = write_glb(Path(output_path), pos_all, nrm_all, col_all, idx_all)
    return (
        input_count,
        filtered_count,
        int(pos_all.shape[0]),
        int(idx_all.size) // 3,
        floor_blocks,
        structure_blocks,
        floor_z,
        bounds_min,
        bounds_max,
        size_bytes,
    )


def py_build_structural_glb_from_pcd(
    pcd_path: str,
    output_path: str,
    cell_size_m: float,
    ground_cell_size_m: float,
    min_obstacle_height_m: float,
    max_wall_height_m: float,
    height_quant_m: float,
    overhang_clearance_m: float,
    min_cell_points: int,
    floor_thickness_m: float,
    use_point_rgb: bool,
) -> tuple[int, int, int, int, int, int, float, list[float], list[float], int]:
    """Pure-Python fallback reading ``map.pcd`` and writing a binary ``.glb``."""
    xyz, rgb = load_pcd_xyz(pcd_path)
    return py_build_structural_glb(
        xyz,
        rgb,
        output_path,
        cell_size_m,
        ground_cell_size_m,
        min_obstacle_height_m,
        max_wall_height_m,
        height_quant_m,
        overhang_clearance_m,
        min_cell_points,
        floor_thickness_m,
        use_point_rgb,
    )
