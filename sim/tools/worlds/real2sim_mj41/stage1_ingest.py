"""Stage 1 LiDAR ingest: SemanticKITTI-05 and generic .pcd -> frozen references + SceneBlueprint."""

from __future__ import annotations

import json
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
from scipy.ndimage import binary_closing, distance_transform_edt, label, maximum_filter

from .contracts import (
    DEFAULT_REFERENCE_INDICES,
    BuildingSpec,
    CameraSpec,
    CarSpec,
    CurbSpec,
    CylinderSpec,
    FenceSpec,
    HedgeSpec,
    SceneBlueprint,
    TreeSpec,
    resolve_bench_path,
)

DEFAULT_BOUNDS: tuple[float, float, float, float] = (-8.0, 120.0, -36.0, 36.0)
DEFAULT_Z_RANGE: tuple[float, float] = (-3.2, 10.0)


def resolve_default_semantickitti_dir() -> Path | None:
    """Resolve optional SemanticKITTI-05 scan directory under LINGTU_BENCH_ROOT."""
    return resolve_bench_path("group_c", "kth_dynamicmap", "05", "pcd")
DYNAMIC_SEM_IDS = {252, 253, 254, 255, 256, 257, 258, 259}

SEM_REF_RGB: dict[int, tuple[int, int, int]] = {
    40: (64, 69, 77),     # asphalt road
    44: (162, 152, 134),  # parking
    48: (172, 173, 174),  # sidewalk
    49: (155, 155, 152),  # other ground
    50: (212, 198, 176),  # residential buildings
    51: (152, 102, 82),   # brick/masonry fence
    52: (146, 108, 88),   # other structure
    70: (66, 118, 62),    # vegetation
    71: (94, 70, 52),     # tree trunk
    72: (98, 136, 74),    # lawn terrain
    80: (145, 150, 156),  # galvanized pole
    81: (196, 86, 62),    # traffic sign
    10: (72, 98, 132),    # parked car
    18: (96, 104, 118),   # truck
    20: (82, 102, 126),   # other vehicle
}

_PCD_DTYPE_MAP = {
    ("F", 4): "<f4",
    ("F", 8): "<f8",
    ("I", 1): "<i1",
    ("I", 2): "<i2",
    ("I", 4): "<i4",
    ("I", 8): "<i8",
    ("U", 1): "<u1",
    ("U", 2): "<u2",
    ("U", 4): "<u4",
    ("U", 8): "<u8",
}


def read_pcd(path: Path) -> tuple[np.ndarray, np.ndarray, dict[str, np.ndarray]]:
    """Read an ASCII or binary .pcd file and return (viewpoint_xyz, xyz_f32, extra_fields)."""
    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    n_pts = 0
    viewpoint = np.zeros(3, dtype=np.float32)
    data_mode = "binary"

    with path.open("rb") as f:
        while True:
            raw_line = f.readline()
            if not raw_line:
                break
            line = raw_line.decode("ascii", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == "FIELDS":
                fields = [tok.lower() for tok in parts[1:]]
            elif key == "SIZE":
                sizes = [int(tok) for tok in parts[1:]]
            elif key == "TYPE":
                types = [tok.upper() for tok in parts[1:]]
            elif key == "COUNT":
                counts = [int(tok) for tok in parts[1:]]
            elif key == "POINTS":
                n_pts = int(parts[1])
            elif key == "VIEWPOINT" and len(parts) >= 4:
                viewpoint = np.array([float(parts[1]), float(parts[2]), float(parts[3])], dtype=np.float32)
            elif key == "DATA":
                data_mode = parts[1].lower()
                break

        if not fields:
            raise ValueError(f"PCD header missing FIELDS: {path}")
        if not counts:
            counts = [1] * len(fields)
        if not sizes:
            sizes = [4] * len(fields)
        if not types:
            types = ["F"] * len(fields)

        if data_mode == "binary":
            dtype_fields = []
            for fname, ftype, fsize, fcnt in zip(fields, types, sizes, counts):
                dt = _PCD_DTYPE_MAP.get((ftype, fsize), "<f4")
                dtype_fields.append((fname, dt) if fcnt == 1 else (fname, dt, (fcnt,)))
            struct_dt = np.dtype(dtype_fields)
            raw = f.read(n_pts * struct_dt.itemsize)
            count_avail = len(raw) // struct_dt.itemsize
            arr = np.frombuffer(raw[: count_avail * struct_dt.itemsize], dtype=struct_dt)
            xyz = np.column_stack([
                arr["x"].astype(np.float32),
                arr["y"].astype(np.float32),
                arr["z"].astype(np.float32),
            ])
            extras = {k: np.asarray(arr[k]) for k in fields if k not in {"x", "y", "z"}}
        elif data_mode == "ascii":
            text = f.read().decode("ascii", errors="ignore")
            rows = []
            for ln in text.splitlines():
                ln = ln.strip()
                if ln:
                    rows.append([float(v) for v in ln.split()])
            if not rows:
                return viewpoint, np.empty((0, 3), dtype=np.float32), {}
            mat = np.asarray(rows, dtype=np.float32)
            col_idx: dict[str, int] = {}
            c = 0
            for fname, fcnt in zip(fields, counts):
                col_idx[fname] = c
                c += fcnt
            xyz = np.column_stack([mat[:, col_idx["x"]], mat[:, col_idx["y"]], mat[:, col_idx["z"]]]).astype(np.float32)
            extras = {
                k: mat[:, col_idx[k]]
                for k in fields
                if k not in {"x", "y", "z"} and col_idx[k] < mat.shape[1]
            }
        else:
            raise ValueError(f"Unsupported PCD DATA mode '{data_mode}' in {path}")

    finite = np.isfinite(xyz).all(axis=1)
    if not np.all(finite):
        xyz = xyz[finite]
        extras = {k: v[finite] for k, v in extras.items()}
    return viewpoint, xyz, extras


def _build_ground_heightfield(
    gx: np.ndarray,
    gy: np.ndarray,
    gz: np.ndarray,
    gkind: np.ndarray,
    bounds: tuple[float, float, float, float],
    res: float = 0.50,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    x0, x1, y0, y1 = bounds
    nx = int(math.ceil((x1 - x0) / res)) + 1
    ny = int(math.ceil((y1 - y0) / res)) + 1
    ix = np.clip(((gx - x0) / res).astype(np.int32), 0, nx - 1)
    iy = np.clip(((gy - y0) / res).astype(np.int32), 0, ny - 1)
    flat = ix * ny + iy

    cnt = np.bincount(flat, minlength=nx * ny).reshape(nx, ny)
    zsum = np.bincount(flat, weights=gz, minlength=nx * ny).reshape(nx, ny)
    valid = cnt >= 2
    if not np.any(valid):
        valid = cnt >= 1
    if not np.any(valid):
        z_zero = np.zeros((nx, ny), dtype=np.float32)
        return z_zero, np.zeros((nx, ny), dtype=np.uint8), np.ones((nx, ny), dtype=bool), res

    z_grid = np.where(valid, zsum / np.maximum(cnt, 1), np.nan).astype(np.float32)
    cls_cnt = np.zeros((3, nx * ny), dtype=np.int32)
    for k in range(3):
        m = gkind == k
        if np.any(m):
            cls_cnt[k] = np.bincount(flat[m], minlength=nx * ny)
    cls_grid = np.argmax(cls_cnt, axis=0).reshape(nx, ny).astype(np.uint8)
    valid_filled = binary_closing(valid, iterations=3)
    _, nn = distance_transform_edt(~valid, return_indices=True)
    return z_grid[nn[0], nn[1]].astype(np.float32), cls_grid[nn[0], nn[1]].astype(np.uint8), valid_filled, res


def _extract_manhattan_buildings(
    pts: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> list[BuildingSpec]:
    """Axis-aligned fallback wings used for Round 2 comparison and fallback."""
    if len(pts) < 80:
        return []
    x0_b, x1_b, y0_b, y1_b = bounds
    cell = 1.0
    nx = int(math.ceil((x1_b - x0_b) / cell))
    ny = int(math.ceil((y1_b - y0_b) / cell))
    ix = np.clip(((pts[:, 0] - x0_b) / cell).astype(np.int32), 0, nx - 1)
    iy = np.clip(((pts[:, 1] - y0_b) / cell).astype(np.int32), 0, ny - 1)

    gi = np.clip(np.round((pts[:, 0] - x0_b) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    gj = np.clip(np.round((pts[:, 1] - y0_b) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    hag = pts[:, 2] - z_grid[gi, gj]
    m_wall = (hag >= 0.6) & (hag <= 12.0)
    if not np.any(m_wall):
        return []
    ix, iy, z_v = ix[m_wall], iy[m_wall], pts[m_wall, 2]
    flat = ix * ny + iy

    cnt = np.bincount(flat, minlength=nx * ny).reshape(nx, ny)
    zmax = np.full(nx * ny, -99.0, dtype=np.float32)
    np.maximum.at(zmax, flat, z_v)
    zmax = zmax.reshape(nx, ny)

    occ = binary_closing(cnt >= 10, iterations=1)
    if not np.any(occ):
        occ = binary_closing(cnt >= 3, iterations=1)
    rem = occ.copy()
    buildings: list[BuildingSpec] = []
    style_idx = 0
    while True:
        best_area = 0
        best_rect = None
        if not np.any(rem):
            break
        heights = np.zeros(ny, dtype=np.int32)
        for r in range(nx):
            heights = np.where(rem[r], heights + 1, 0)
            stack: list[tuple[int, int]] = []
            for c in range(ny + 1):
                h = int(heights[c]) if c < ny else 0
                start = c
                while stack and stack[-1][1] > h:
                    sc, sh = stack.pop()
                    w = c - sc
                    area = sh * w
                    if area > best_area and sh <= 18 and w <= 16:
                        best_area = area
                        best_rect = (r - sh + 1, r + 1, sc, c)
                    start = sc
                stack.append((start, h))
        if best_rect is None or best_area < 3:
            break
        r0, r1, c0, c1 = best_rect
        rem[r0:r1, c0:c1] = False
        sub_mask = occ[r0:r1, c0:c1] & (zmax[r0:r1, c0:c1] > -50)
        if not np.any(sub_mask):
            continue
        x0, x1 = x0_b + r0 * cell, x0_b + r1 * cell
        y0, y1 = y0_b + c0 * cell, y0_b + c1 * cell
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        hx, hy = max(0.8, 0.5 * (x1 - x0)), max(0.8, 0.5 * (y1 - y0))
        gi_c = int(np.clip(round((cx - x0_b) / g_res), 0, z_grid.shape[0] - 1))
        gj_c = int(np.clip(round((cy - y0_b) / g_res), 0, z_grid.shape[1] - 1))
        gz = float(z_grid[gi_c, gj_c])
        z_top = float(np.percentile(zmax[r0:r1, c0:c1][sub_mask], 88))
        wall_h = float(np.clip(z_top - gz, 2.8, 6.2))
        has_roof = hx * 2 >= 2.6 and hy * 2 >= 2.6 and wall_h >= 3.2
        buildings.append(
            BuildingSpec(
                pos=(round(cx, 2), round(cy, 2), round(gz, 2)),
                hx=round(hx, 2),
                hy=round(hy, 2),
                wall_h=round(wall_h, 2),
                yaw=0.0,
                has_roof=has_roof,
                roof_h=round(min(2.1, min(hx, hy) * 0.52), 2) if has_roof else 0.0,
                roof_type="gabled" if has_roof else "flat",
                ridge_x=bool(hx >= hy),
                style=style_idx % 3,
                roof_style=style_idx % 2,
            )
        )
        style_idx += 1
    return buildings


def _sample_z_grid(
    x: float,
    y: float,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> float:
    x0_b, _, y0_b, _ = bounds
    gi = int(np.clip(round((x - x0_b) / g_res), 0, z_grid.shape[0] - 1))
    gj = int(np.clip(round((y - y0_b) / g_res), 0, z_grid.shape[1] - 1))
    return float(z_grid[gi, gj])


def _consolidate_fences(fences: list[FenceSpec]) -> list[FenceSpec]:
    """Merge collinear wall runs AND parallel overlapping slices into clean solid masonry blocks."""
    if len(fences) < 2:
        return fences
    merged = list(fences)
    changed = True
    while changed:
        changed = False
        n = len(merged)
        for i in range(n):
            fi = merged[i]
            ci, si = math.cos(fi.yaw), math.sin(fi.yaw)
            for j in range(i + 1, n):
                fj = merged[j]
                ang_diff = abs(math.atan2(math.sin(fi.yaw - fj.yaw), math.cos(fi.yaw - fj.yaw)))
                ang_diff = min(ang_diff, math.pi - ang_diff)
                if ang_diff > math.radians(15.0):
                    continue
                dx = fj.pos[0] - fi.pos[0]
                dy = fj.pos[1] - fi.pos[1]
                along = dx * ci + dy * si
                perp = -dx * si + dy * ci
                t_i0, t_i1 = -fi.hx, fi.hx
                t_j0, t_j1 = along - fj.hx, along + fj.hx
                gap = max(t_j0 - t_i1, t_i0 - t_j1)
                overlap = min(t_i1, t_j1) - max(t_i0, t_j0)

                # Case A: Collinear end-to-end segments along the same wall line.
                if abs(perp) <= 0.38 and gap <= 0.95:
                    t0, t1 = min(t_i0, t_j0), max(t_i1, t_j1)
                    t_mid = 0.5 * (t0 + t1)
                    new_cx = fi.pos[0] + t_mid * ci
                    new_cy = fi.pos[1] + t_mid * si
                    merged[i] = FenceSpec(
                        pos=(round(new_cx, 2), round(new_cy, 2), round(min(fi.pos[2], fj.pos[2]), 2)),
                        hx=round(0.5 * (t1 - t0), 2),
                        hy=round(max(fi.hy, fj.hy), 2),
                        h=round(max(fi.h, fj.h), 2),
                        yaw=round(fi.yaw if fi.hx >= fj.hx else fj.yaw, 4),
                    )
                    merged.pop(j)
                    changed = True
                    break

                # Case B: Parallel overlapping slices of a thick masonry pillar/structure -> merge into one solid block.
                min_len = 2.0 * min(fi.hx, fj.hx)
                if overlap > 0.45 * min_len and abs(perp) <= (fi.hy + fj.hy + 0.95):
                    t0, t1 = min(t_i0, t_j0), max(t_i1, t_j1)
                    p0 = min(-fi.hy, perp - fj.hy)
                    p1 = max(fi.hy, perp + fj.hy)
                    new_hy = min(1.35, 0.5 * (p1 - p0))
                    t_mid = 0.5 * (t0 + t1)
                    p_mid = 0.5 * (p0 + p1)
                    new_cx = fi.pos[0] + t_mid * ci - p_mid * si
                    new_cy = fi.pos[1] + t_mid * si + p_mid * ci
                    merged[i] = FenceSpec(
                        pos=(round(new_cx, 2), round(new_cy, 2), round(min(fi.pos[2], fj.pos[2]), 2)),
                        hx=round(0.5 * (t1 - t0), 2),
                        hy=round(new_hy, 2),
                        h=round(max(fi.h, fj.h), 2),
                        yaw=round(fi.yaw if fi.hx >= fj.hx else fj.yaw, 4),
                    )
                    merged.pop(j)
                    changed = True
                    break
            if changed:
                break
    return merged


def _extract_fences(
    pts: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> list[FenceSpec]:
    """Extract oriented continuous polyline brick wall segments via per-component RANSAC + gap splitting."""
    if len(pts) < 40:
        return []
    x0_b, x1_b, y0_b, y1_b = bounds
    gi = np.clip(np.round((pts[:, 0] - x0_b) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    gj = np.clip(np.round((pts[:, 1] - y0_b) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    hag = pts[:, 2] - z_grid[gi, gj]
    m = (hag >= 0.25) & (hag <= 3.2)
    if int(m.sum()) < 24:
        return []
    f_pts = pts[m].astype(np.float64)

    # Cluster nearby fence points on a 0.60m occupancy grid to separate distinct walls.
    cell = 0.60
    nx = max(2, int(math.ceil((x1_b - x0_b) / cell)))
    ny = max(2, int(math.ceil((y1_b - y0_b) / cell)))
    ix = np.clip(((f_pts[:, 0] - x0_b) / cell).astype(np.int32), 0, nx - 1)
    iy = np.clip(((f_pts[:, 1] - y0_b) / cell).astype(np.int32), 0, ny - 1)
    cnt = np.bincount(ix * ny + iy, minlength=nx * ny).reshape(nx, ny)
    occ = binary_closing(cnt >= 4, iterations=1)
    if not np.any(occ):
        occ = binary_closing(cnt >= 2, iterations=1)
    lbl_grid, n_comp = label(occ)
    pt_lbl = lbl_grid[ix, iy]

    fences: list[FenceSpec] = []
    wall_half_thick = 0.18

    for cid in range(1, n_comp + 1):
        cm = pt_lbl == cid
        if int(cm.sum()) < 16:
            continue
        rem = f_pts[cm].copy()
        rng = np.random.default_rng(700 + cid * 31)

        # Compact thick masonry structures (gatehouses, sheds, wide pillars) emit as ONE oriented solid block.
        c_mean = rem[:, :2].mean(axis=0)
        c_rel = rem[:, :2] - c_mean
        c_evals, c_evecs = np.linalg.eigh(c_rel.T @ c_rel)
        c_ax = c_evecs[:, int(np.argmax(c_evals))]
        c_ux, c_uy = float(c_ax[0]), float(c_ax[1])
        if c_ux < 0.0 or (abs(c_ux) < 1e-6 and c_uy < 0.0):
            c_ux, c_uy = -c_ux, -c_uy
        lu = c_rel[:, 0] * c_ux + c_rel[:, 1] * c_uy
        lv = -c_rel[:, 0] * c_uy + c_rel[:, 1] * c_ux
        u0, u1 = float(np.percentile(lu, 3)), float(np.percentile(lu, 97))
        v0, v1 = float(np.percentile(lv, 3)), float(np.percentile(lv, 97))
        span_u, span_v = u1 - u0, v1 - v0
        if span_u <= 3.8 and span_v >= 0.72 and span_u / max(span_v, 1e-3) <= 2.8:
            cu, cv = 0.5 * (u0 + u1), 0.5 * (v0 + v1)
            bx = float(c_mean[0] + cu * c_ux - cv * c_uy)
            by = float(c_mean[1] + cu * c_uy + cv * c_ux)
            gz_b = _sample_z_grid(bx, by, z_grid, bounds, g_res)
            zt = float(np.percentile(rem[:, 2], 85))
            fences.append(
                FenceSpec(
                    pos=(round(bx, 2), round(by, 2), round(gz_b, 2)),
                    hx=round(max(0.45, 0.5 * span_u), 2),
                    hy=round(max(0.24, min(1.35, 0.5 * span_v)), 2),
                    h=round(float(np.clip(zt - gz_b, 1.05, 2.25)), 2),
                    yaw=round(math.atan2(c_uy, c_ux), 4),
                )
            )
            continue

        # Iteratively extract straight oriented wall segments from this component.
        for _ in range(6):
            if len(rem) < 14:
                break
            xy = rem[:, :2]
            best_score = -1.0
            best_inliers: np.ndarray | None = None
            n_iter = min(140, max(45, len(rem)))
            idx_a = rng.integers(0, len(rem), size=n_iter)
            idx_b = rng.integers(0, len(rem), size=n_iter)
            for ia, ib in zip(idx_a, idx_b):
                if ia == ib:
                    continue
                d = xy[ib] - xy[ia]
                seg_len = float(math.hypot(d[0], d[1]))
                if seg_len < 0.85:
                    continue
                ux, uy = d[0] / seg_len, d[1] / seg_len
                rel = xy - xy[ia]
                perp = np.abs(rel[:, 0] * (-uy) + rel[:, 1] * ux)
                inliers = perp < 0.30
                n_in = int(inliers.sum())
                if n_in < 10:
                    continue
                proj = rel[inliers, 0] * ux + rel[inliers, 1] * uy
                span = float(np.percentile(proj, 98) - np.percentile(proj, 2))
                if span < 1.0:
                    continue
                score = n_in * math.sqrt(span)
                if score > best_score:
                    best_score = score
                    best_inliers = inliers

            if best_inliers is None:
                break

            inl = rem[best_inliers]
            mean_xy = inl[:, :2].mean(axis=0)
            centered = inl[:, :2] - mean_xy
            evals, evecs = np.linalg.eigh(centered.T @ centered)
            axis = evecs[:, int(np.argmax(evals))]
            ux, uy = float(axis[0]), float(axis[1])
            if ux < 0.0 or (abs(ux) < 1e-6 and uy < 0.0):
                ux, uy = -ux, -uy
            yaw = math.atan2(uy, ux)

            # Re-collect all remaining points close to this refined infinite line and split across large gaps.
            rel_all = rem[:, :2] - mean_xy
            perp_all = np.abs(rel_all[:, 0] * (-uy) + rel_all[:, 1] * ux)
            t_all = rel_all[:, 0] * ux + rel_all[:, 1] * uy
            near_line = np.where(perp_all < 0.36)[0]
            if len(near_line) < 10:
                rem = rem[~best_inliers]
                continue

            order = near_line[np.argsort(t_all[near_line])]
            t_sorted = t_all[order]
            split_idx = np.where(np.diff(t_sorted) > 1.35)[0] + 1
            runs = np.split(order, split_idx)

            consumed = np.zeros(len(rem), dtype=bool)
            emitted_any = False
            for run_idx in runs:
                if len(run_idx) < 10:
                    continue
                t_run = t_all[run_idx]
                t0, t1 = float(np.percentile(t_run, 2)), float(np.percentile(t_run, 98))
                run_len = t1 - t0
                if run_len < 1.05:
                    continue
                t_mid = 0.5 * (t0 + t1)
                cx = float(mean_xy[0] + t_mid * ux)
                cy = float(mean_xy[1] + t_mid * uy)
                gz_samples = [
                    _sample_z_grid(mean_xy[0] + ts * ux, mean_xy[1] + ts * uy, z_grid, bounds, g_res)
                    for ts in np.linspace(t0, t1, 5)
                ]
                gz_base = float(min(gz_samples))
                gz_mid = float(np.median(gz_samples))
                zt = float(np.percentile(rem[run_idx, 2], 85))
                wall_h = float(np.clip(zt - gz_mid, 1.05, 2.25))
                fences.append(
                    FenceSpec(
                        pos=(round(cx, 2), round(cy, 2), round(gz_base, 2)),
                        hx=round(0.5 * run_len + 0.08, 2),
                        hy=wall_half_thick,
                        h=round(wall_h, 2),
                        yaw=round(yaw, 4),
                    )
                )
                emitted_any = True
                # Consume all points within 0.44m of this emitted wall run so parallel slices never form.
                in_run = (perp_all < 0.44) & (t_all >= t0 - 0.30) & (t_all <= t1 + 0.30)
                consumed |= in_run

            if not emitted_any:
                consumed = best_inliers
            rem = rem[~consumed]

    return _consolidate_fences(fences)


def _extract_cars(
    veh_inst_pts: dict[tuple[int, int], list[np.ndarray]],
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> list[CarSpec]:
    x0_b, _, y0_b, _ = bounds
    cars: list[CarSpec] = []
    paint_idx = 0
    for (_, _), plist in sorted(veh_inst_pts.items()):
        pts = np.concatenate(plist, axis=0)
        if len(pts) < 120:
            continue
        xy = pts[:, :2]
        med = np.median(xy, axis=0)
        pts = pts[np.linalg.norm(xy - med, axis=1) < 3.6]
        if len(pts) < 100:
            continue
        xy = pts[:, :2]
        ctr_xy = xy.mean(axis=0)
        cov = np.cov((xy - ctr_xy).T)
        evals, evecs = np.linalg.eigh(cov)
        axis_l = evecs[:, np.argmax(evals)]
        yaw = float(math.atan2(axis_l[1], axis_l[0]))
        c, s = math.cos(-yaw), math.sin(-yaw)
        rot = np.array([[c, -s], [s, c]], dtype=np.float64)
        loc = (xy - ctr_xy) @ rot.T
        lx0, lx1 = np.percentile(loc[:, 0], [2, 98])
        ly0, ly1 = np.percentile(loc[:, 1], [2, 98])
        length = float(np.clip(lx1 - lx0, 3.75, 5.20))
        width = float(np.clip(ly1 - ly0, 1.72, 2.15))
        shift_y = (0.35 if ctr_xy[1] > 0 else -0.35) if (ly1 - ly0) < 1.35 else 0.0
        off_loc = np.array([0.5 * (lx0 + lx1), 0.5 * (ly0 + ly1)], dtype=np.float64)
        world_xy = ctr_xy + off_loc @ rot + np.array([0.0, shift_y])
        gi = int(np.clip(round((world_xy[0] - x0_b) / g_res), 0, z_grid.shape[0] - 1))
        gj = int(np.clip(round((world_xy[1] - y0_b) / g_res), 0, z_grid.shape[1] - 1))
        gz = float(z_grid[gi, gj])
        z_hi = float(np.percentile(pts[:, 2], 97))
        height = float(np.clip(z_hi - gz, 1.42, 2.05))
        body_type = "suv" if height >= 1.68 else ("hatch" if length < 4.15 else "sedan")
        cars.append(
            CarSpec(
                pos=(round(float(world_xy[0]), 3), round(float(world_xy[1]), 3), round(gz + 0.5 * height, 3)),
                gz=round(gz, 3),
                half=(round(0.5 * length, 3), round(0.5 * width, 3), round(0.5 * height, 3)),
                yaw=round(yaw, 4),
                quat=(round(math.cos(yaw * 0.5), 5), 0.0, 0.0, round(math.sin(yaw * 0.5), 5)),
                body_type=body_type,
                paint=paint_idx % 5,
            )
        )
        paint_idx += 1
    return cars


def _extract_trees_and_hedges(
    veg_pts: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> tuple[list[TreeSpec], list[HedgeSpec]]:
    trees: list[TreeSpec] = []
    hedges: list[HedgeSpec] = []
    if len(veg_pts) < 50:
        return trees, hedges
    x0_b, x1_b, y0_b, y1_b = bounds
    cell = 1.6
    nx = int(math.ceil((x1_b - x0_b) / cell))
    ny = int(math.ceil((y1_b - y0_b) / cell))
    ix = np.clip(((veg_pts[:, 0] - x0_b) / cell).astype(np.int32), 0, nx - 1)
    iy = np.clip(((veg_pts[:, 1] - y0_b) / cell).astype(np.int32), 0, ny - 1)
    flat = ix * ny + iy
    cnt = np.bincount(flat, minlength=nx * ny).reshape(nx, ny)
    zmax = np.full(nx * ny, -99.0, dtype=np.float32)
    np.maximum.at(zmax, flat, veg_pts[:, 2])
    zmax = zmax.reshape(nx, ny)

    gy_idx = np.clip(np.round((np.arange(ny) * cell + 0.5 * cell) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    gx_idx = np.clip(np.round((np.arange(nx) * cell + 0.5 * cell) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    g_sub = z_grid[np.ix_(gx_idx, gy_idx)]
    hag_grid = np.where(cnt >= 14, zmax - g_sub, 0.0)

    peaks = (hag_grid >= 2.7) & (hag_grid == maximum_filter(hag_grid, size=3))
    pr, pc = np.where(peaks)
    for idx, (r, c) in enumerate(zip(pr, pc)):
        cx = x0_b + (r + 0.5) * cell
        cy = y0_b + (c + 0.5) * cell
        gz = float(g_sub[r, c])
        h = float(np.clip(hag_grid[r, c], 3.0, 7.6))
        rad = float(np.clip(0.32 * h + 0.65, 1.35, 2.75))
        trees.append(
            TreeSpec(
                pos=(round(cx, 2), round(cy, 2), round(gz, 2)),
                h=round(h, 2),
                crown_r=round(rad, 2),
                trunk_r=round(float(np.clip(rad * 0.085, 0.12, 0.24)), 2),
                seed=idx,
            )
        )

    low_mask = (hag_grid >= 0.55) & (hag_grid < 2.7) & (cnt >= 16)
    lr, lc = np.where(low_mask)
    for idx, (r, c) in enumerate(zip(lr, lc)):
        cx = x0_b + (r + 0.5) * cell
        cy = y0_b + (c + 0.5) * cell
        gz = float(g_sub[r, c])
        h = float(np.clip(hag_grid[r, c], 0.75, 2.25))
        hedges.append(
            HedgeSpec(
                pos=(round(cx, 2), round(cy, 2), round(gz, 2)),
                rx=round(cell * 0.56, 2),
                ry=round(cell * 0.56, 2),
                h=round(h, 2),
                seed=idx,
            )
        )
    return trees[:55], hedges[:180]


def _extract_cylinders(
    pts: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
    cell_m: float,
    min_pts: int,
    rad_bounds: tuple[float, float],
    kind: str,
) -> list[CylinderSpec]:
    if len(pts) < min_pts:
        return []
    x0_b, x1_b, y0_b, y1_b = bounds
    nx = int(math.ceil((x1_b - x0_b) / cell_m))
    ny = int(math.ceil((y1_b - y0_b) / cell_m))
    ix = np.clip(((pts[:, 0] - x0_b) / cell_m).astype(np.int32), 0, nx - 1)
    iy = np.clip(((pts[:, 1] - y0_b) / cell_m).astype(np.int32), 0, ny - 1)
    occ = np.bincount(ix * ny + iy, minlength=nx * ny).reshape(nx, ny) >= max(4, min_pts // 6)
    lbl, n_c = label(occ)
    out: list[CylinderSpec] = []
    for cid in range(1, n_c + 1):
        m = lbl[ix, iy] == cid
        if int(m.sum()) < min_pts:
            continue
        p = pts[m]
        cx, cy = float(np.median(p[:, 0])), float(np.median(p[:, 1]))
        gi = int(np.clip(round((cx - x0_b) / g_res), 0, z_grid.shape[0] - 1))
        gj = int(np.clip(round((cy - y0_b) / g_res), 0, z_grid.shape[1] - 1))
        gz = float(z_grid[gi, gj])
        z_hi = float(np.percentile(p[:, 2], 96))
        h = float(np.clip(z_hi - gz, 2.0, 6.2))
        rad = float(np.clip(np.percentile(np.hypot(p[:, 0] - cx, p[:, 1] - cy), 70), rad_bounds[0], rad_bounds[1]))
        out.append(
            CylinderSpec(
                kind=kind,
                pos=(round(cx, 2), round(cy, 2), round(gz + 0.5 * h, 2)),
                gz=round(gz, 2),
                rad=round(rad, 3),
                half_h=round(0.5 * h, 2),
                pts=int(m.sum()),
            )
        )
    out.sort(key=lambda c: -c.pts)
    return out


def _find_mask_contours(mask: np.ndarray) -> list[np.ndarray]:
    """Extract 0.5-level contours as (row, col) arrays using skimage or OpenCV."""
    try:
        from skimage.measure import find_contours

        return find_contours(mask, 0.5)
    except ImportError:
        import cv2

        binary = (mask >= 0.5).astype(np.uint8)
        raw, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        contours: list[np.ndarray] = []
        for contour in raw:
            pts = contour.reshape(-1, 2)
            contours.append(np.column_stack((pts[:, 1], pts[:, 0])).astype(np.float64))
        return contours


def _extract_curbs(
    cls_grid: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
) -> list[CurbSpec]:
    x0_b, _, y0_b, _ = bounds
    road_mask = (cls_grid == 0).astype(np.float32)
    contours = _find_mask_contours(road_mask)
    curbs: list[CurbSpec] = []
    for cont in contours:
        if len(cont) < 12:
            continue
        pts = cont[::5]
        for k in range(len(pts) - 1):
            r0, c0 = pts[k]
            r1, c1 = pts[k + 1]
            x0, y0 = x0_b + r0 * g_res, y0_b + c0 * g_res
            x1, y1 = x0_b + r1 * g_res, y0_b + c1 * g_res
            seg_len = math.hypot(x1 - x0, y1 - y0)
            if seg_len < 0.8 or seg_len > 6.0:
                continue
            cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            gi = int(np.clip(round((cx - x0_b) / g_res), 0, z_grid.shape[0] - 1))
            gj = int(np.clip(round((cy - y0_b) / g_res), 0, z_grid.shape[1] - 1))
            gz = float(z_grid[gi, gj])
            yaw = math.atan2(y1 - y0, x1 - x0)
            curbs.append(
                CurbSpec(
                    pos=(round(cx, 2), round(cy, 2), round(gz + 0.07, 2)),
                    hl=round(0.5 * seg_len + 0.08, 2),
                    yaw=round(yaw, 4),
                )
            )
    return curbs[:260]


def rasterize_lidar_reference(
    pts: np.ndarray,
    rgbs: np.ndarray,
    cam: CameraSpec,
    width: int = 640,
    height: int = 360,
) -> tuple[np.ndarray, np.ndarray]:
    """Z-buffered projection of metric LiDAR points into a frozen MuJoCo camera."""
    lookat = np.array(cam.lookat, dtype=np.float64)
    dist = float(cam.distance)
    az = math.radians(float(cam.azimuth))
    el = math.radians(float(cam.elevation))
    fovy = math.radians(float(cam.fovy))

    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)], dtype=np.float64)
    fwd /= max(float(np.linalg.norm(fwd)), 1e-8)
    pos = lookat - dist * fwd
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right = np.cross(fwd, world_up)
    r_norm = float(np.linalg.norm(right))
    right = right / r_norm if r_norm > 1e-6 else np.array([1.0, 0.0, 0.0], dtype=np.float64)
    up = np.cross(right, fwd)

    gy = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None]
    sky = np.stack([
        (140 + 68 * gy) * np.ones((1, width)),
        (178 + 46 * gy) * np.ones((1, width)),
        (220 + 26 * gy) * np.ones((1, width)),
    ], axis=-1).astype(np.uint8)
    rgb = sky.copy()
    depth = np.zeros((height, width), dtype=np.float32)
    if len(pts) == 0:
        return rgb, depth

    rel = pts.astype(np.float64) - pos
    zc = rel @ fwd
    in_front = (zc > 0.4) & (zc < 160.0)
    if not np.any(in_front):
        return rgb, depth
    rel, zc, col = rel[in_front], zc[in_front], rgbs[in_front]

    xc = rel @ right
    yc = rel @ up
    fy = 0.5 * height / math.tan(0.5 * fovy)
    u = np.round(fy * (xc / zc) + 0.5 * width).astype(np.int32)
    v = np.round(0.5 * height - fy * (yc / zc)).astype(np.int32)
    vis = (u >= 1) & (u < width - 1) & (v >= 1) & (v < height - 1)
    if not np.any(vis):
        return rgb, depth
    u, v, zc, col = u[vis], v[vis], zc[vis], col[vis]

    order = np.argsort(-zc)
    u, v, zc, col = u[order], v[order], zc[order], col[order]
    for dv in (-1, 0, 1):
        for du in (-1, 0, 1):
            rgb[v + dv, u + du] = col
            depth[v + dv, u + du] = zc.astype(np.float32)
    return rgb, depth


def _detect_overhang_points(
    xyz: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
    min_gap_m: float = 1.4,
) -> np.ndarray:
    """Identify points forming a ceiling/overhang separated from ground by an open vertical gap."""
    if len(xyz) == 0:
        return np.empty((0, 3), dtype=np.float32)
    x0, _, y0, _ = bounds
    gi = np.clip(np.round((xyz[:, 0] - x0) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    gj = np.clip(np.round((xyz[:, 1] - y0) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    hag = xyz[:, 2] - z_grid[gi, gj]

    # Mark cells that have both ground points (hag < 0.35) and elevated ceiling points (hag >= min_gap_m)
    # with few mid-height obstacle points (0.45..min_gap_m - 0.15) indicating passable clearance underneath.
    nx, ny = z_grid.shape
    flat = gi * ny + gj
    mid_mask = (hag >= 0.45) & (hag < min_gap_m - 0.15)
    high_mask = (hag >= min_gap_m) & (hag <= 12.0)
    mid_cnt = np.bincount(flat[mid_mask], minlength=nx * ny)
    high_cnt = np.bincount(flat[high_mask], minlength=nx * ny)
    overhang_cell = (high_cnt >= 3) & (mid_cnt <= 1)
    keep = high_mask & overhang_cell[flat]
    return xyz[keep].astype(np.float32)


def ingest_semantickitti(
    scan_dir: Path,
    out_dir: Path,
    *,
    scene_id: str = "semantickitti_05",
    bounds: tuple[float, float, float, float] = DEFAULT_BOUNDS,
    z_range: tuple[float, float] = DEFAULT_Z_RANGE,
    g_res: float = 0.50,
) -> SceneBlueprint:
    """Ingest SemanticKITTI-05 .pcd scans into frozen Stage 1 delivery + SceneBlueprint."""
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "reference").mkdir(exist_ok=True)
    (out_dir / "depth_metric").mkdir(exist_ok=True)

    pcds = sorted(scan_dir.glob("*.pcd"))
    if not pcds:
        raise FileNotFoundError(f"No .pcd files found in {scan_dir}")

    x0_b, x1_b, y0_b, y1_b = bounds
    z0_b, z1_b = z_range
    g_x, g_y, g_z, g_kind = [], [], [], []
    bldg_pts, fence_pts, veg_pts, trunk_pts, pole_pts = [], [], [], [], []
    veh_inst_pts: dict[tuple[int, int], list[np.ndarray]] = defaultdict(list)
    ref_pts, ref_rgb = [], []
    traj: list[np.ndarray] = []

    lut = np.full((512, 3), [138, 138, 142], dtype=np.uint8)
    for sid, col in SEM_REF_RGB.items():
        lut[sid] = col

    for si, pcd_path in enumerate(pcds):
        vp, xyz, extras = read_pcd(pcd_path)
        if not (x0_b - 35.0 <= vp[0] <= x1_b + 35.0):
            continue
        if x0_b <= vp[0] <= x1_b:
            traj.append(vp)
        in_box = (
            (xyz[:, 0] >= x0_b) & (xyz[:, 0] <= x1_b)
            & (xyz[:, 1] >= y0_b) & (xyz[:, 1] <= y1_b)
            & (xyz[:, 2] >= z0_b) & (xyz[:, 2] <= z1_b)
        )
        if not np.any(in_box):
            continue
        xyz = xyz[in_box]
        raw_i = extras["intensity"][in_box].astype(np.int64)
        sem = (raw_i & 0xFFFF).astype(np.int32)
        inst = (raw_i >> 16).astype(np.int32)

        st = (~np.isin(sem, list(DYNAMIC_SEM_IDS))) & (sem > 0) & (sem < 512)
        if si % 2 == 0 and np.any(st):
            ref_pts.append(xyz[st][::3])
            ref_rgb.append(lut[sem[st][::3]])

        for k, mask in [(0, sem == 40), (1, (sem == 48) | (sem == 44) | (sem == 49)), (2, sem == 72)]:
            if np.any(mask):
                p = xyz[mask][::3]
                g_x.append(p[:, 0])
                g_y.append(p[:, 1])
                g_z.append(p[:, 2])
                g_kind.append(np.full(len(p), k, dtype=np.uint8))

        if si % 2 == 0:
            for mask, bucket, stride in [
                (sem == 50, bldg_pts, 2),
                ((sem == 51) | (sem == 52), fence_pts, 2),
                (sem == 70, veg_pts, 3),
                (sem == 71, trunk_pts, 1),
                ((sem == 80) | (sem == 81), pole_pts, 1),
            ]:
                if np.any(mask):
                    bucket.append(xyz[mask][::stride])
            mveh = (inst > 0) & ((sem == 10) | (sem == 18) | (sem == 20))
            if np.any(mveh):
                vx, vs, vi = xyz[mveh], sem[mveh], inst[mveh]
                pair = (vs.astype(np.int64) << 16) | vi.astype(np.int64)
                for up in np.unique(pair):
                    mk = pair == up
                    if int(mk.sum()) >= 12:
                        veh_inst_pts[(int(up >> 16), int(up & 0xFFFF))].append(vx[mk])

    z_grid, cls_grid, valid_grid, g_res = _build_ground_heightfield(
        np.concatenate(g_x), np.concatenate(g_y), np.concatenate(g_z), np.concatenate(g_kind), bounds, res=g_res
    )
    p_bldg = np.concatenate(bldg_pts) if bldg_pts else np.empty((0, 3), dtype=np.float32)
    p_fence = np.concatenate(fence_pts) if fence_pts else np.empty((0, 3), dtype=np.float32)
    p_veg = np.concatenate(veg_pts) if veg_pts else np.empty((0, 3), dtype=np.float32)
    p_trunk = np.concatenate(trunk_pts) if trunk_pts else np.empty((0, 3), dtype=np.float32)
    p_pole = np.concatenate(pole_pts) if pole_pts else np.empty((0, 3), dtype=np.float32)

    bldg_pts_path = out_dir / "building_points.npy"
    np.save(bldg_pts_path, p_bldg.astype(np.float32))

    buildings = _extract_manhattan_buildings(p_bldg, z_grid, bounds, g_res)
    fences = _extract_fences(p_fence, z_grid, bounds, g_res)
    cars = _extract_cars(veh_inst_pts, z_grid, bounds, g_res)
    trees, hedges = _extract_trees_and_hedges(p_veg, z_grid, bounds, g_res)
    trunks = _extract_cylinders(p_trunk, z_grid, bounds, g_res, 0.70, 45, (0.14, 0.36), "trunk")[:40]
    poles = _extract_cylinders(p_pole, z_grid, bounds, g_res, 0.55, 25, (0.07, 0.16), "pole")[:40]
    curbs = _extract_curbs(cls_grid, z_grid, bounds, g_res)

    traj_arr = np.array(traj, dtype=np.float64)
    drive = traj_arr[(traj_arr[:, 0] >= 6.0) & (traj_arr[:, 0] <= 104.0)]
    if len(drive) < 2:
        drive = traj_arr
    path_pts: list[tuple[float, float, float]] = []
    for p in drive[::2]:
        gi = int(np.clip(round((p[0] - x0_b) / g_res), 0, z_grid.shape[0] - 1))
        gj = int(np.clip(round((p[1] - y0_b) / g_res), 0, z_grid.shape[1] - 1))
        path_pts.append((round(float(p[0]), 2), round(float(p[1]), 2), round(float(z_grid[gi, gj]), 2)))

    idx_h = int(np.argmin(np.abs(drive[:, 0] - 36.0)))
    hx, hy = float(drive[idx_h, 0]), float(drive[idx_h, 1])
    nxt = drive[min(len(drive) - 1, idx_h + 4)]
    hyaw = float(math.atan2(nxt[1] - hy, nxt[0] - hx))
    hdeg = math.degrees(hyaw)
    gi = int(np.clip(round((hx - x0_b) / g_res), 0, z_grid.shape[0] - 1))
    gj = int(np.clip(round((hy - y0_b) / g_res), 0, z_grid.shape[1] - 1))
    hgz = float(z_grid[gi, gj])

    cameras = [
        CameraSpec(
            "camera_0",
            (hx + 8.5 * math.cos(hyaw), hy + 8.5 * math.sin(hyaw), hgz + 1.2),
            14.5,
            round(hdeg - 8.0, 2),
            -16.0,
            46.0,
        ),
        CameraSpec("camera_1", (46.0, 2.5, hgz + 1.5), 46.0, -146.0, -24.0, 46.0),
        CameraSpec("camera_2", (78.0, 1.5, hgz + 1.4), 36.0, 18.0, -22.0, 46.0),
        CameraSpec("camera_3", (52.0, 0.0, hgz + 1.0), 66.0, -132.0, -34.0, 46.0),
    ]

    all_ref_pts = np.concatenate(ref_pts, axis=0)
    all_ref_rgb = np.concatenate(ref_rgb, axis=0)
    for ordinal, ref_idx in enumerate(DEFAULT_REFERENCE_INDICES):
        rgb_img, dep_arr = rasterize_lidar_reference(all_ref_pts, all_ref_rgb, cameras[ordinal], width=640, height=360)
        Image.fromarray(rgb_img).save(out_dir / "reference" / f"frame_{ordinal:02d}.jpg", quality=92)
        np.save(out_dir / "depth_metric" / f"depth_{ref_idx:02d}.npy", dep_arr)

    np.savez_compressed(
        out_dir / "heightfield.npz",
        z_grid=z_grid,
        cls_grid=cls_grid,
        valid_grid=valid_grid,
        g_res=np.float32(g_res),
    )
    bp = SceneBlueprint(
        scene_id=scene_id,
        bounds=bounds,
        z_apron=round(float(np.nanpercentile(z_grid, 2)) - 0.16, 3),
        robot=(round(hx, 3), round(hy, 3), round(hgz, 3), round(hyaw, 4)),
        cameras=cameras,
        buildings=buildings,
        fences=fences,
        cars=cars,
        trees=trees,
        hedges=hedges,
        poles=poles,
        trunks=trunks,
        curbs=curbs,
        path=path_pts,
        stage1_dir=str(out_dir),
        building_points_path=str(bldg_pts_path),
        source_dataset=str(scan_dir),
    )
    (out_dir / "camera_metric.json").write_text(json.dumps([c.to_dict() for c in cameras], indent=2), encoding="utf-8")
    bp.save(out_dir / "scene_blueprint.json")
    return bp


def ingest_generic_pcd(
    pcd_source: Path,
    out_dir: Path,
    *,
    scene_id: str | None = None,
    bounds: tuple[float, float, float, float] | None = None,
    g_res: float = 0.50,
    max_points: int = 400_000,
) -> SceneBlueprint:
    """Ingest a generic unlabeled .pcd file or folder into frozen Stage 1 delivery + SceneBlueprint."""
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "reference").mkdir(exist_ok=True)
    (out_dir / "depth_metric").mkdir(exist_ok=True)

    pcd_files = [pcd_source] if pcd_source.is_file() else sorted(pcd_source.glob("*.pcd"))
    if not pcd_files:
        raise FileNotFoundError(f"No .pcd files found at {pcd_source}")

    clouds = []
    for pf in pcd_files:
        _, xyz, _ = read_pcd(pf)
        if len(xyz):
            clouds.append(xyz)
    if not clouds:
        raise ValueError(f"No finite 3D points loaded from {pcd_source}")

    pts = np.concatenate(clouds, axis=0)
    if len(pts) > max_points:
        stride = max(1, len(pts) // max_points)
        pts = pts[::stride]

    if bounds is None:
        x0, x1 = np.percentile(pts[:, 0], [0.5, 99.5])
        y0, y1 = np.percentile(pts[:, 1], [0.5, 99.5])
        bounds = (round(float(x0) - 2.0, 2), round(float(x1) + 2.0, 2), round(float(y0) - 2.0, 2), round(float(y1) + 2.0, 2))
    x0_b, x1_b, y0_b, y1_b = bounds
    in_xy = (pts[:, 0] >= x0_b) & (pts[:, 0] <= x1_b) & (pts[:, 1] >= y0_b) & (pts[:, 1] <= y1_b)
    pts = pts[in_xy]

    # Estimate terrain surface from lowest 15% points per ground cell.
    nx = max(4, int(math.ceil((x1_b - x0_b) / g_res)) + 1)
    ny = max(4, int(math.ceil((y1_b - y0_b) / g_res)) + 1)
    ix = np.clip(((pts[:, 0] - x0_b) / g_res).astype(np.int32), 0, nx - 1)
    iy = np.clip(((pts[:, 1] - y0_b) / g_res).astype(np.int32), 0, ny - 1)
    flat = ix * ny + iy
    z_min_cell = np.full(nx * ny, np.inf, dtype=np.float32)
    np.minimum.at(z_min_cell, flat, pts[:, 2])
    ground_mask = (pts[:, 2] - z_min_cell[flat]) <= 0.30
    gpts = pts[ground_mask]
    z_grid, cls_grid, valid_grid, g_res = _build_ground_heightfield(
        gpts[:, 0], gpts[:, 1], gpts[:, 2], np.zeros(len(gpts), dtype=np.uint8), bounds, res=g_res
    )

    gi = np.clip(np.round((pts[:, 0] - x0_b) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    gj = np.clip(np.round((pts[:, 1] - y0_b) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    hag = pts[:, 2] - z_grid[gi, gj]

    overhang_pts = _detect_overhang_points(pts, z_grid, bounds, g_res)
    overhang_path = ""
    if len(overhang_pts) >= 20:
        oh_file = out_dir / "overhang_points.npy"
        np.save(oh_file, overhang_pts)
        overhang_path = str(oh_file)

    above = pts[hag >= 0.65]
    bldg_pts_path = out_dir / "building_points.npy"
    np.save(bldg_pts_path, above.astype(np.float32))
    buildings = _extract_manhattan_buildings(above, z_grid, bounds, g_res)

    cx = 0.5 * (x0_b + x1_b)
    cy = 0.5 * (y0_b + y1_b)
    span = max(8.0, math.hypot(x1_b - x0_b, y1_b - y0_b))
    gi_c = int(np.clip(round((cx - x0_b) / g_res), 0, z_grid.shape[0] - 1))
    gj_c = int(np.clip(round((cy - y0_b) / g_res), 0, z_grid.shape[1] - 1))
    cz = float(z_grid[gi_c, gj_c])

    # Build a short corridor centerline across the scene center.
    n_path = 20
    px_vals = np.linspace(x0_b + 0.15 * (x1_b - x0_b), x1_b - 0.15 * (x1_b - x0_b), n_path)
    path_pts: list[tuple[float, float, float]] = []
    for px in px_vals:
        pi = int(np.clip(round((px - x0_b) / g_res), 0, z_grid.shape[0] - 1))
        path_pts.append((round(float(px), 2), round(cy, 2), round(float(z_grid[pi, gj_c]), 2)))

    cameras = [
        CameraSpec("camera_0", (cx, cy, cz + 1.0), span * 0.42, -135.0, -20.0, 46.0),
        CameraSpec("camera_1", (cx, cy, cz + 1.2), span * 0.58, -45.0, -25.0, 46.0),
        CameraSpec("camera_2", (cx, cy, cz + 1.2), span * 0.58, 45.0, -25.0, 46.0),
        CameraSpec("camera_3", (cx, cy, cz + 1.0), span * 0.72, 135.0, -35.0, 46.0),
    ]

    # Shade reference RGB by height above ground for generic unlabeled clouds.
    ref_rgb = np.empty((len(pts), 3), dtype=np.uint8)
    ref_rgb[hag < 0.35] = (92, 96, 102)
    ref_rgb[(hag >= 0.35) & (hag < 2.2)] = (146, 138, 124)
    ref_rgb[hag >= 2.2] = (196, 186, 168)
    for ordinal, ref_idx in enumerate(DEFAULT_REFERENCE_INDICES):
        rgb_img, dep_arr = rasterize_lidar_reference(pts, ref_rgb, cameras[ordinal], width=640, height=360)
        Image.fromarray(rgb_img).save(out_dir / "reference" / f"frame_{ordinal:02d}.jpg", quality=92)
        np.save(out_dir / "depth_metric" / f"depth_{ref_idx:02d}.npy", dep_arr)

    np.savez_compressed(
        out_dir / "heightfield.npz",
        z_grid=z_grid,
        cls_grid=cls_grid,
        valid_grid=valid_grid,
        g_res=np.float32(g_res),
    )
    bp = SceneBlueprint(
        scene_id=scene_id or pcd_source.stem,
        bounds=bounds,
        z_apron=round(float(np.nanpercentile(z_grid, 2)) - 0.16, 3),
        robot=(round(cx, 3), round(cy, 3), round(cz, 3), 0.0),
        cameras=cameras,
        buildings=buildings,
        path=path_pts,
        stage1_dir=str(out_dir),
        building_points_path=str(bldg_pts_path),
        overhang_points_path=overhang_path,
        source_dataset=str(pcd_source),
    )
    (out_dir / "camera_metric.json").write_text(json.dumps([c.to_dict() for c in cameras], indent=2), encoding="utf-8")
    bp.save(out_dir / "scene_blueprint.json")
    return bp


def ingest_point_cloud(
    source: Path,
    out_dir: Path,
    *,
    mode: str = "auto",
    scene_id: str | None = None,
    bounds: tuple[float, float, float, float] | None = None,
    g_res: float = 0.50,
    force_rebuild: bool = False,
) -> SceneBlueprint:
    """Entry point supporting both SemanticKITTI-05 scans and generic .pcd point clouds."""
    bp_path = out_dir / "scene_blueprint.json"
    hf_path = out_dir / "heightfield.npz"
    if not force_rebuild and bp_path.is_file() and hf_path.is_file() and (out_dir / "reference" / "frame_00.jpg").is_file():
        bp = SceneBlueprint.load(bp_path)
        bp.stage1_dir = str(out_dir)
        bldg_npy = out_dir / "building_points.npy"
        if bldg_npy.is_file() and not bp.building_points_path:
            bp.building_points_path = str(bldg_npy)
        return bp

    resolved_mode = mode
    if resolved_mode == "auto":
        if source.is_dir():
            sample = sorted(source.glob("*.pcd"))
            if sample:
                _, _, extras = read_pcd(sample[0])
                if "intensity" in extras and len(sample) >= 5:
                    vals = extras["intensity"].astype(np.int64) & 0xFFFF
                    if np.any(vals == 40) or np.any(vals == 50):
                        resolved_mode = "semantickitti"
        if resolved_mode == "auto":
            resolved_mode = "generic"

    if resolved_mode == "semantickitti":
        return ingest_semantickitti(
            source,
            out_dir,
            scene_id=scene_id or "semantickitti_05",
            bounds=bounds or DEFAULT_BOUNDS,
            g_res=g_res,
        )
    return ingest_generic_pcd(source, out_dir, scene_id=scene_id, bounds=bounds, g_res=g_res)
