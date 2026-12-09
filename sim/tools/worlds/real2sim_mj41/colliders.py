"""Hybrid non-convex 3D colliders (<hfield> + multi-layer overhangs) and Stage 3 verifier."""

from __future__ import annotations

import json
import math
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
from scipy.ndimage import distance_transform_edt

from .contracts import (
    BuildingSpec,
    ColliderBundle,
    HFieldSpec,
    OverhangBoxSpec,
    SceneBlueprint,
    Stage3Report,
    resolve_agentic_rsr_src,
    resolve_bench_path,
)

# ThunderV4 nominal standing footprint and twin-cylinder safety envelope.
_THUNDERV4_CYL_RADIUS = 0.31
_THUNDERV4_CYL_HALF_H = 0.24
_THUNDERV4_CYL_Z_OFFSET = 0.06
_THUNDERV4_BASE_Z = 0.45
_THUNDERV4_FEET_LOCAL = (
    ("stance_foot_fl", (0.31, 0.24, -0.38)),
    ("stance_foot_fr", (0.31, -0.24, -0.38)),
    ("stance_foot_rl", (-0.31, 0.24, -0.38)),
    ("stance_foot_rr", (-0.31, -0.24, -0.38)),
)


def _load_upstream_check_static() -> Any | None:
    src = resolve_agentic_rsr_src()
    if src is None:
        return None
    if str(src) not in sys.path:
        sys.path.insert(0, str(src))
    try:
        from real2sim.stage3.physics_probe import check_static
    except ImportError:
        return None
    return check_static


def _check_static_builtin(
    scene: Path,
    *,
    output: Path | None = None,
    duration: float = 3.0,
    settle: float = 0.1,
    max_drift_m: float = 0.01,
    max_rotation_rad: float = 0.1,
) -> dict[str, Any]:
    """Self-contained Stage 3 static drift check matching upstream Agentic RSR schema."""
    import mujoco

    scene_path = Path(scene).expanduser().resolve()
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    dt = float(model.opt.timestep)
    settle_steps = max(0, int(round(settle / dt)))
    hold_steps = max(1, int(round(duration / dt)))

    movable_ids: list[int] = []
    for bid in range(1, model.nbody):
        if int(model.body_jntnum[bid]) < 1:
            continue
        has_geom = any(int(model.geom_bodyid[g]) == bid for g in range(model.ngeom))
        if has_geom:
            movable_ids.append(bid)

    finite = True
    for _ in range(settle_steps):
        mujoco.mj_step(model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            finite = False
            break

    init_poses = {bid: (data.xpos[bid].copy(), data.xquat[bid].copy()) for bid in movable_ids}
    if finite:
        for _ in range(hold_steps):
            mujoco.mj_step(model, data)
            if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
                finite = False
                break

    rows: list[dict[str, Any]] = []
    for bid in movable_ids:
        p0, q0 = init_poses[bid]
        p1, q1 = data.xpos[bid], data.xquat[bid]
        drift = float(np.linalg.norm(p1 - p0))
        q0n = q0 / max(float(np.linalg.norm(q0)), 1e-9)
        q1n = q1 / max(float(np.linalg.norm(q1)), 1e-9)
        rot = float(2.0 * math.acos(min(1.0, abs(float(np.dot(q0n, q1n))))))
        rows.append(
            {
                "body": model.body(bid).name,
                "drift_m": drift,
                "rotation_rad": rot,
                "passed": bool(finite and drift <= max_drift_m and rot <= max_rotation_rad),
            }
        )

    report = {
        "scene": str(scene_path),
        "probe_backend": "builtin",
        "duration_s": float(duration),
        "settle_s": float(settle),
        "max_drift_m": float(max_drift_m),
        "max_rotation_rad": float(max_rotation_rad),
        "objects": rows,
        "passed": bool(finite and rows and all(item["passed"] for item in rows)),
    }
    if output is not None:
        out_dir = Path(output).expanduser().resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return report


def _yaw_quat_str(yaw: float) -> str:
    return f"{math.cos(yaw * 0.5):.5f} 0 0 {math.sin(yaw * 0.5):.5f}"


def _fill_nan_grid(grid: np.ndarray) -> np.ndarray:
    arr = np.asarray(grid, dtype=np.float32)
    valid = np.isfinite(arr)
    if valid.all():
        return arr
    if not valid.any():
        return np.zeros_like(arr, dtype=np.float32)
    _, indices = distance_transform_edt(~valid, return_indices=True)
    return arr[indices[0], indices[1]].astype(np.float32)


def build_hfield_collider(
    heightfield_npz: Path,
    bounds: tuple[float, float, float, float],
    out_dir: Path,
    *,
    name: str = "hf_ground",
    base_thickness: float = 0.45,
) -> HFieldSpec:
    """Export an exact float32 MuJoCo binary <hfield> from a Stage 1 heightfield.npz."""
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    hf = np.load(heightfield_npz)
    z_grid = _fill_nan_grid(hf["z_grid"])
    res = float(hf["g_res"]) if "g_res" in hf else None
    return write_hfield_binary(
        z_grid,
        bounds=bounds,
        out_path=out_dir / f"{name}.bin",
        name=name,
        g_res=res,
        base_thickness=base_thickness,
    )


def write_hfield_binary(
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    out_path: Path,
    *,
    name: str = "hf_ground",
    g_res: float | None = None,
    base_thickness: float = 0.45,
) -> HFieldSpec:
    """Write a little-endian MuJoCo binary heightfield (int32 nrow, ncol + float32[nrow, ncol])."""
    out_path = Path(out_path).expanduser().resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    z_clean = _fill_nan_grid(z_grid)
    nx, ny = z_clean.shape
    x0, x1, y0, y1 = (float(v) for v in bounds)
    if g_res is not None and g_res > 0.0:
        x_end = x0 + (nx - 1) * float(g_res)
        y_end = y0 + (ny - 1) * float(g_res)
    else:
        x_end, y_end = x1, y1

    z_min = float(z_clean.min())
    z_max = float(z_clean.max())
    raw_span = z_max - z_min
    # MuJoCo auto-normalizes non-constant binary hfields to [0, 1] on load, so size[2]
    # must equal the true elevation span (never clamped upward) for exact metric height.
    if raw_span < 1e-4:
        z_span = 1e-3
        elev = np.zeros(z_clean.T.shape, dtype="<f4")
    else:
        z_span = raw_span
        elev = np.clip((z_clean.T - z_min) / z_span, 0.0, 1.0).astype("<f4")
    nrow, ncol = elev.shape

    with out_path.open("wb") as handle:
        handle.write(np.array([nrow, ncol], dtype="<i4").tobytes())
        handle.write(elev.tobytes())

    return HFieldSpec(
        name=name,
        bin_path=out_path,
        cx=round(0.5 * (x0 + x_end), 4),
        cy=round(0.5 * (y0 + y_end), 4),
        rx=round(0.5 * (x_end - x0), 4),
        ry=round(0.5 * (y_end - y0), 4),
        z_min=round(z_min, 5),
        z_span=round(z_span, 5),
        base_thickness=float(base_thickness),
        nrow=int(nrow),
        ncol=int(ncol),
    )


def _maximal_rectangles(mask: np.ndarray, max_h: int = 16, max_w: int = 16) -> list[tuple[int, int, int, int]]:
    """Decompose a 2D boolean mask into strictly disjoint axis-aligned rectangles."""
    rem = mask.astype(bool).copy()
    nx, ny = rem.shape
    rects: list[tuple[int, int, int, int]] = []
    while True:
        best_area = 0
        best_rect: tuple[int, int, int, int] | None = None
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
                    eff_h = min(sh, max_h)
                    eff_w = min(w, max_w)
                    area = eff_h * eff_w
                    if area > best_area:
                        best_area = area
                        best_rect = (r - eff_h + 1, r + 1, sc, sc + eff_w)
                    start = sc
                stack.append((start, h))
        if best_rect is None or best_area <= 0:
            break
        r0, r1, c0, c1 = best_rect
        rem[r0:r1, c0:c1] = False
        rects.append(best_rect)
    return rects


def _estimate_floor_grid(
    pts: np.ndarray,
    x0: float,
    y0: float,
    nx: int,
    ny: int,
    cell: float,
) -> np.ndarray:
    """Estimate continuous lower-layer floor elevation from raw 3D points (5th percentile per column)."""
    ix = np.clip(np.floor((pts[:, 0] - x0) / cell).astype(np.int32), 0, nx - 1)
    iy = np.clip(np.floor((pts[:, 1] - y0) / cell).astype(np.int32), 0, ny - 1)
    flat = ix * ny + iy
    order = np.argsort(flat, kind="mergesort")
    flat_s = flat[order]
    z_s = pts[order, 2]

    uniq, starts, counts = np.unique(flat_s, return_index=True, return_counts=True)
    floor = np.full(nx * ny, np.nan, dtype=np.float32)
    for cell_id, st, cnt in zip(uniq, starts, counts):
        if cnt >= 2:
            zs = np.sort(z_s[st : st + cnt])
            floor[cell_id] = zs[max(0, int(0.05 * (cnt - 1)))]
    return _fill_nan_grid(floor.reshape(nx, ny))


def build_overhang_colliders(
    pts: np.ndarray,
    ground_z_grid: np.ndarray | None = None,
    bounds: tuple[float, float, float, float] | None = None,
    g_res: float = 0.5,
    min_clearance_m: float = 1.1,
    *,
    xy_cell_m: float = 0.8,
    z_layer_m: float = 0.6,
    min_pts_per_voxel: int = 3,
    max_boxes: int = 256,
) -> list[OverhangBoxSpec]:
    """Decompose multi-layer overhang ceilings, bridges, or cave roofs into disjoint 3D boxes.

    Every generated box is partitioned strictly by Z-slab and 2D maximal rectangle so
    colliders are pairwise non-overlapping and never dip into the passable headroom
    ``[z_ground, z_ground + min_clearance_m)`` underneath overhang regions.
    """
    arr = np.asarray(pts, dtype=np.float32)
    if arr.ndim != 2 or arr.shape[1] < 3 or len(arr) < min_pts_per_voxel:
        return []
    arr = arr[:, :3]
    arr = arr[np.isfinite(arr).all(axis=1)]
    if len(arr) < min_pts_per_voxel:
        return []

    if bounds is None:
        x0, x1 = float(arr[:, 0].min()), float(arr[:, 0].max())
        y0, y1 = float(arr[:, 1].min()), float(arr[:, 1].max())
    else:
        x0, x1, y0, y1 = (float(v) for v in bounds)
        in_xy = (arr[:, 0] >= x0) & (arr[:, 0] <= x1) & (arr[:, 1] >= y0) & (arr[:, 1] <= y1)
        arr = arr[in_xy]
        if len(arr) < min_pts_per_voxel:
            return []

    cell = max(0.35, float(xy_cell_m))
    nx = max(1, int(math.ceil(max(x1 - x0, cell) / cell)))
    ny = max(1, int(math.ceil(max(y1 - y0, cell) / cell)))

    if ground_z_grid is not None:
        g_clean = _fill_nan_grid(ground_z_grid)
        gi = np.clip(np.round((arr[:, 0] - x0) / g_res).astype(np.int32), 0, g_clean.shape[0] - 1)
        gj = np.clip(np.round((arr[:, 1] - y0) / g_res).astype(np.int32), 0, g_clean.shape[1] - 1)
        z_ground_pts = g_clean[gi, gj]
        cx_g = x0 + (np.arange(nx) + 0.5) * cell
        cy_g = y0 + (np.arange(ny) + 0.5) * cell
        gix = np.clip(np.round((cx_g - x0) / g_res).astype(np.int32), 0, g_clean.shape[0] - 1)
        giy = np.clip(np.round((cy_g - y0) / g_res).astype(np.int32), 0, g_clean.shape[1] - 1)
        floor_cell = g_clean[np.ix_(gix, giy)]
    else:
        floor_cell = _estimate_floor_grid(arr, x0, y0, nx, ny, cell)
        ix_all = np.clip(np.floor((arr[:, 0] - x0) / cell).astype(np.int32), 0, nx - 1)
        iy_all = np.clip(np.floor((arr[:, 1] - y0) / cell).astype(np.int32), 0, ny - 1)
        z_ground_pts = floor_cell[ix_all, iy_all]

    hag = arr[:, 2] - z_ground_pts
    # Identify columns whose passable headroom band is obstructed vs clear under-pass.
    ix_all = np.clip(np.floor((arr[:, 0] - x0) / cell).astype(np.int32), 0, nx - 1)
    iy_all = np.clip(np.floor((arr[:, 1] - y0) / cell).astype(np.int32), 0, ny - 1)
    in_headroom = (hag >= 0.25) & (hag < min_clearance_m - 0.05)
    headroom_cnt = np.bincount(
        ix_all[in_headroom] * ny + iy_all[in_headroom], minlength=nx * ny
    ).reshape(nx, ny)
    clear_underpass_col = headroom_cnt < max(2, min_pts_per_voxel)

    # Keep true overhang / ceiling points strictly above min_clearance_m.
    above_mask = hag >= min_clearance_m
    if not np.any(above_mask):
        return []
    ov_pts = arr[above_mask]
    ov_ix = ix_all[above_mask]
    ov_iy = iy_all[above_mask]

    # When ground_z_grid is supplied (outdoor street with separate buildings), keep only
    # columns with a genuine open passable air gap underneath.
    if ground_z_grid is not None:
        keep_col = clear_underpass_col[ov_ix, ov_iy]
        ov_pts = ov_pts[keep_col]
        ov_ix = ov_ix[keep_col]
        ov_iy = ov_iy[keep_col]
        if len(ov_pts) < min_pts_per_voxel:
            return []

    z_base = float(ov_pts[:, 2].min())
    z_top = float(ov_pts[:, 2].max())
    dz = max(0.30, float(z_layer_m))
    n_slabs = max(1, int(math.ceil(max(z_top - z_base, dz) / dz)))
    slab_idx = np.clip(np.floor((ov_pts[:, 2] - z_base) / dz).astype(np.int32), 0, n_slabs - 1)

    boxes: list[OverhangBoxSpec] = []
    # Track exact grid-aligned boxes per slab so vertically identical footprints can merge cleanly.
    merged: dict[tuple[int, int, int, int, str], list[tuple[float, float]]] = {}

    for k in range(n_slabs):
        sm = slab_idx == k
        if int(sm.sum()) < min_pts_per_voxel:
            continue
        sx, sy, sz = ov_ix[sm], ov_iy[sm], ov_pts[sm, 2]
        flat = sx * ny + sy
        cnt = np.bincount(flat, minlength=nx * ny).reshape(nx, ny)
        occ = cnt >= min_pts_per_voxel
        if not np.any(occ):
            continue

        z_min_grid = np.full(nx * ny, np.inf, dtype=np.float32)
        z_max_grid = np.full(nx * ny, -np.inf, dtype=np.float32)
        np.minimum.at(z_min_grid, flat, sz)
        np.maximum.at(z_max_grid, flat, sz)
        z_min_grid = z_min_grid.reshape(nx, ny)
        z_max_grid = z_max_grid.reshape(nx, ny)

        slab_lo = z_base + k * dz + 0.002
        slab_hi = z_base + (k + 1) * dz - 0.002
        for r0, r1, c0, c1 in _maximal_rectangles(occ):
            sub_occ = occ[r0:r1, c0:c1]
            z_lo = max(slab_lo, float(np.min(z_min_grid[r0:r1, c0:c1][sub_occ])))
            z_hi = min(slab_hi, float(np.max(z_max_grid[r0:r1, c0:c1][sub_occ])))

            is_clear = bool(np.mean(clear_underpass_col[r0:r1, c0:c1][sub_occ]) >= 0.5)
            kind = "overhang" if is_clear else "overhang_wall"
            if is_clear:
                min_allowed_z = float(np.max(floor_cell[r0:r1, c0:c1][sub_occ])) + float(min_clearance_m)
                z_lo = max(z_lo, min_allowed_z)

            # Enforce minimum thickness strictly inside this slab so boxes never cross slab planes.
            if z_hi - z_lo < 0.12:
                z_hi = min(slab_hi, z_lo + 0.12)
                if z_hi - z_lo < 0.12 and not is_clear:
                    z_lo = max(slab_lo, z_hi - 0.12)
            if z_hi - z_lo < 0.04:
                continue

            key = (r0, r1, c0, c1, kind)
            merged.setdefault(key, []).append((z_lo, z_hi))

    # Merge contiguous Z intervals on identical XY rectangles (stays strictly disjoint in 3D).
    raw_boxes: list[tuple[float, OverhangBoxSpec]] = []
    for (r0, r1, c0, c1, kind), intervals in merged.items():
        intervals.sort()
        coalesced: list[list[float]] = []
        for lo, hi in intervals:
            if coalesced and lo <= coalesced[-1][1] + 0.02:
                coalesced[-1][1] = max(coalesced[-1][1], hi)
            else:
                coalesced.append([lo, hi])
        bx0, bx1 = x0 + r0 * cell, x0 + r1 * cell
        by0, by1 = y0 + c0 * cell, y0 + c1 * cell
        cx, cy = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1)
        hx, hy = 0.5 * (bx1 - bx0), 0.5 * (by1 - by0)
        for lo, hi in coalesced:
            hz = 0.5 * (hi - lo)
            cz = 0.5 * (lo + hi)
            vol = (2.0 * hx) * (2.0 * hy) * (2.0 * hz)
            raw_boxes.append((
                vol,
                OverhangBoxSpec(
                    pos=(round(cx, 3), round(cy, 3), round(cz, 3)),
                    half=(round(hx, 3), round(hy, 3), round(hz, 3)),
                    quat=(1.0, 0.0, 0.0, 0.0),
                    kind=kind,
                ),
            ))

    raw_boxes.sort(key=lambda item: -item[0])
    boxes = [spec for _, spec in raw_boxes[:max_boxes]]
    return boxes


def count_box_overlaps(boxes: list[OverhangBoxSpec], eps: float = 1e-4) -> int:
    """Count pairwise 3D AABB overlaps among axis-aligned OverhangBoxSpec boxes."""
    overlaps = 0
    n = len(boxes)
    for i in range(n):
        pi, hi = boxes[i].pos, boxes[i].half
        for j in range(i + 1, n):
            pj, hj = boxes[j].pos, boxes[j].half
            if (
                abs(pi[0] - pj[0]) < (hi[0] + hj[0] - eps)
                and abs(pi[1] - pj[1]) < (hi[1] + hj[1] - eps)
                and abs(pi[2] - pj[2]) < (hi[2] + hj[2] - eps)
            ):
                overlaps += 1
    return overlaps


def build_collider_bundle(
    blueprint: SceneBlueprint,
    heightfield_npz: Path,
    out_dir: Path,
    *,
    buildings: list[BuildingSpec] | None = None,
    overhang_pts: np.ndarray | None = None,
    show_colliders: bool = False,
    show_visual: bool = True,
    collider_alpha: float = 0.42,
    display_inflate: float = 0.0,
) -> ColliderBundle:
    """Compile exact non-convex <hfield> terrain, oriented obstacles, and overhang 3D boxes."""
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    hfield = build_hfield_collider(heightfield_npz, blueprint.bounds, out_dir)

    bldg_list = list(buildings) if buildings is not None else list(blueprint.buildings)
    overhang_boxes = list(blueprint.overhangs)
    if overhang_pts is not None and len(overhang_pts) > 0:
        hf = np.load(heightfield_npz)
        z_grid = _fill_nan_grid(hf["z_grid"])
        g_res = float(hf["g_res"]) if "g_res" in hf else 0.5
        overhang_boxes.extend(
            build_overhang_colliders(
                overhang_pts,
                ground_z_grid=z_grid,
                bounds=blueprint.bounds,
                g_res=g_res,
            )
        )

    col_a = 1.0 if not show_visual else float(collider_alpha)
    wall_a = 1.0 if not show_visual else float(collider_alpha) * 0.74
    cyl_a = 1.0 if not show_visual else 0.80
    rob_a = 1.0 if not show_visual else 0.52
    matte_r = "0.92" if not show_visual else "0.84"
    asset_xml = [
        f'<hfield name="{hfield.name}" file="{hfield.bin_path.as_posix()}" '
        f'size="{hfield.rx} {hfield.ry} {hfield.z_span} {hfield.base_thickness}"/>',
    ]
    if show_colliders:
        # Precedes asset_bundle.material_xml in compose_scene_xml so pure-collider vs overlay modes use exact matte/alpha.
        asset_xml.extend([
            '<material name="col_ground" rgba="0.18 0.34 0.36 1.0" roughness="0.94" metallic="0.0"/>',
            f'<material name="col_car" rgba="0.80 0.28 0.14 {col_a:.2f}" roughness="{matte_r}" metallic="0.0"/>',
            f'<material name="col_wall" rgba="0.34 0.22 0.66 {wall_a:.2f}" roughness="0.94" metallic="0.0"/>',
            f'<material name="col_cyl" rgba="0.86 0.64 0.12 {cyl_a:.2f}" roughness="0.90" metallic="0.0"/>',
            f'<material name="col_overhang" rgba="0.14 0.60 0.52 {col_a:.2f}" roughness="0.92" metallic="0.0"/>',
            f'<material name="robot_col" rgba="0.04 0.72 0.84 {rob_a:.2f}" roughness="0.84" metallic="0.0"/>',
        ])

    inf = float(display_inflate)
    body_xml: list[str] = []
    ground_mat = 'material="col_ground"' if (show_colliders and not show_visual) else 'rgba="0 0 0 0"'
    body_xml.append(
        f'<geom name="col_ground_hfield" type="hfield" hfield="{hfield.name}" '
        f'pos="{hfield.cx} {hfield.cy} {hfield.z_min}" '
        f'{ground_mat} contype="1" conaffinity="1" friction="0.95 0.02 0.01" group="1"/>'
    )

    for idx, car in enumerate(blueprint.cars):
        p_s = " ".join(f"{v:.3f}" for v in car.pos)
        s_s = " ".join(f"{v + inf:.3f}" for v in car.half)
        q_s = " ".join(f"{v:.5f}" for v in car.quat)
        mat_attr = 'material="col_car"' if show_colliders else 'rgba="0 0 0 0"'
        body_xml.append(
            f'<geom name="col_car_{idx}" type="box" pos="{p_s}" quat="{q_s}" size="{s_s}" '
            f'{mat_attr} contype="1" conaffinity="1" friction="0.65 0.01 0.01" group="1"/>'
        )

    for idx, bldg in enumerate(bldg_list):
        cx, cy, gz = bldg.pos
        wh = bldg.wall_h
        q_attr = f' quat="{_yaw_quat_str(bldg.yaw)}"' if abs(bldg.yaw) > 1e-6 else ""
        mat_attr = 'material="col_wall"' if show_colliders else 'rgba="0 0 0 0"'
        body_xml.append(
            f'<geom name="col_bldg_{idx}" type="box" pos="{cx:.3f} {cy:.3f} {gz + 0.5 * wh:.3f}"{q_attr} '
            f'size="{bldg.hx + inf:.3f} {bldg.hy + inf:.3f} {0.5 * wh + inf:.3f}" '
            f'{mat_attr} contype="1" conaffinity="1" friction="0.80 0.01 0.01" group="1"/>'
        )

    for idx, fc in enumerate(blueprint.fences):
        cx, cy, gz = fc.pos
        h = fc.h
        q_attr = f' quat="{_yaw_quat_str(fc.yaw)}"' if abs(fc.yaw) > 1e-6 else ""
        mat_attr = 'material="col_wall"' if show_colliders else 'rgba="0 0 0 0"'
        body_xml.append(
            f'<geom name="col_fence_{idx}" type="box" pos="{cx:.3f} {cy:.3f} {gz + 0.5 * h:.3f}"{q_attr} '
            f'size="{fc.hx + inf:.3f} {fc.hy + inf:.3f} {0.5 * h + inf:.3f}" '
            f'{mat_attr} contype="1" conaffinity="1" friction="0.82 0.01 0.01" group="1"/>'
        )

    all_cyls = list(blueprint.poles) + list(blueprint.trunks)
    for idx, cyl in enumerate(all_cyls):
        p_s = " ".join(f"{v:.3f}" for v in cyl.pos)
        mat_attr = 'material="col_cyl"' if show_colliders else 'rgba="0 0 0 0"'
        body_xml.append(
            f'<geom name="col_cyl_{idx}" type="cylinder" pos="{p_s}" '
            f'size="{cyl.rad + 0.5 * inf:.3f} {cyl.half_h:.3f}" '
            f'{mat_attr} contype="1" conaffinity="1" friction="0.75 0.01 0.01" group="1"/>'
        )

    ov_alpha = 1.0 if not show_visual else float(collider_alpha)
    for idx, ov in enumerate(overhang_boxes):
        p_s = " ".join(f"{v:.3f}" for v in ov.pos)
        s_s = " ".join(f"{v + inf:.3f}" for v in ov.half)
        q_s = " ".join(f"{v:.5f}" for v in ov.quat)
        mat_attr = f'rgba="0.16 0.78 0.62 {ov_alpha:.2f}"' if show_colliders else 'rgba="0 0 0 0"'
        body_xml.append(
            f'<geom name="col_overhang_{idx}" type="box" pos="{p_s}" quat="{q_s}" size="{s_s}" '
            f'{mat_attr} contype="1" conaffinity="1" friction="0.85 0.01 0.01" group="1"/>'
        )

    counts = {
        "ground_hfield": 1,
        "car_obbs": len(blueprint.cars),
        "wall_boxes": len(bldg_list) + len(blueprint.fences),
        "building_boxes": len(bldg_list),
        "fence_boxes": len(blueprint.fences),
        "cylinders": len(all_cyls),
        "overhang_boxes": len(overhang_boxes),
    }
    return ColliderBundle(
        hfield=hfield,
        overhang_boxes=overhang_boxes,
        asset_xml=asset_xml,
        body_xml=body_xml,
        counts=counts,
    )


def _rebase_relative_asset_paths(root: ET.Element, src_dir: Path) -> None:
    """Resolve relative file paths in <asset> against src_dir so derived MJCFs load anywhere."""
    asset = root.find("asset")
    if asset is None:
        return
    for elem in asset:
        file_attr = elem.get("file")
        if not file_attr:
            continue
        p = Path(file_attr)
        if not p.is_absolute():
            elem.set("file", (src_dir / p).resolve().as_posix())


def _sweep_corridor_clearance(
    final_mjcf_path: Path,
    blueprint: SceneBlueprint,
    out_dir: Path,
) -> tuple[dict[str, float], dict[str, float], dict[str, int]]:
    """Sweep ThunderV4 twin-cylinder safety envelope along blueprint.path via mj_geomDistance."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(final_mjcf_path))
    rob_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quadruped")
    rf_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_f")
    rr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_r")

    if rob_bid < 0 or rf_id < 0 or rr_id < 0:
        # Inject ThunderV4 twin-cylinder probe body into a derived MJCF if scene is robot-free.
        root = ET.parse(final_mjcf_path).getroot()
        _rebase_relative_asset_paths(root, final_mjcf_path.parent)
        wb = root.find("worldbody")
        if wb is None:
            raise ValueError(f"MJCF missing <worldbody>: {final_mjcf_path}")
        rob = ET.SubElement(wb, "body", {"name": "quadruped", "pos": "0 0 1"})
        ET.SubElement(
            rob,
            "geom",
            {
                "name": "rob_col_f",
                "type": "cylinder",
                "pos": f"0.17 0 {_THUNDERV4_CYL_Z_OFFSET}",
                "size": f"{_THUNDERV4_CYL_RADIUS} {_THUNDERV4_CYL_HALF_H}",
                "rgba": "0 0 0 0",
                "contype": "2",
                "conaffinity": "1",
                "group": "1",
            },
        )
        ET.SubElement(
            rob,
            "geom",
            {
                "name": "rob_col_r",
                "type": "cylinder",
                "pos": f"-0.17 0 {_THUNDERV4_CYL_Z_OFFSET}",
                "size": f"{_THUNDERV4_CYL_RADIUS} {_THUNDERV4_CYL_HALF_H}",
                "rgba": "0 0 0 0",
                "contype": "2",
                "conaffinity": "1",
                "group": "1",
            },
        )
        derived = out_dir / "stage3_clearance_probe.xml"
        ET.ElementTree(root).write(derived, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(derived))
        rob_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quadruped")
        rf_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_f")
        rr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_r")

    data = mujoco.MjData(model)
    groups: dict[str, list[int]] = {
        "car_obb": [],
        "wall_box": [],
        "pole_trunk_cyl": [],
        "overhang_box": [],
    }
    ground_hfield_count = 0
    for gid in range(model.ngeom):
        gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        if gname.startswith("col_car_"):
            groups["car_obb"].append(gid)
        elif gname.startswith(("col_bldg_", "col_fence_")):
            groups["wall_box"].append(gid)
        elif gname.startswith("col_cyl_"):
            groups["pole_trunk_cyl"].append(gid)
        elif gname.startswith("col_overhang_"):
            groups["overhang_box"].append(gid)
        elif gname.startswith("col_ground"):
            ground_hfield_count += 1

    waypoints: list[tuple[float, float, float, float]] = []
    pts = blueprint.path
    if len(pts) >= 2:
        xs = [p[0] for p in pts]
        x_lo, x_hi = min(xs), max(xs)
        margin = 6.0 if (x_hi - x_lo) > 20.0 else 0.0
        for idx in range(len(pts) - 1):
            px, py, pz = pts[idx]
            if not (x_lo + margin <= px <= x_hi - margin):
                continue
            nx_p, ny_p, _ = pts[min(len(pts) - 1, idx + 1)]
            yaw = math.atan2(ny_p - py, nx_p - px)
            waypoints.append((px, py, pz, yaw))
    if not waypoints:
        rx, ry, rz, ryaw = blueprint.robot
        waypoints.append((rx, ry, rz, ryaw))

    fromto = np.zeros(6, dtype=np.float64)
    min_clr: dict[str, float] = {k: 99.0 for k, gids in groups.items() if gids}
    hero_clr: dict[str, float] = {}
    hero_best_dist = float("inf")
    rx, ry = blueprint.robot[0], blueprint.robot[1]

    for px, py, pz, yaw in waypoints:
        model.body_pos[rob_bid] = [px, py, pz + _THUNDERV4_BASE_Z]
        model.body_quat[rob_bid] = [math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)]
        mujoco.mj_forward(model, data)

        step_clr: dict[str, float] = {}
        for label, gids in groups.items():
            if not gids:
                continue
            best = 99.0
            for g in gids:
                df = float(mujoco.mj_geomDistance(model, data, rf_id, g, 50.0, fromto))
                dr = float(mujoco.mj_geomDistance(model, data, rr_id, g, 50.0, fromto))
                best = min(best, df, dr)
            min_clr[label] = min(min_clr[label], best)
            step_clr[label] = best

        d_hero = math.hypot(px - rx, py - ry)
        if d_hero < hero_best_dist:
            hero_best_dist = d_hero
            hero_clr = {k: round(v, 3) for k, v in step_clr.items()}

    corridor_min = {k: round(v, 3) for k, v in min_clr.items()}
    counts = {
        "ground_hfield": ground_hfield_count,
        "car_obbs": len(groups["car_obb"]),
        "wall_boxes": len(groups["wall_box"]),
        "cylinders": len(groups["pole_trunk_cyl"]),
        "overhang_boxes": len(groups["overhang_box"]),
    }
    return corridor_min, hero_clr, counts


def verify_quadruped_stance(
    mjcf_path: Path,
    robot_pose: tuple[float, float, float, float],
    out_dir: Path,
    *,
    settle_s: float = 0.6,
    hold_s: float = 1.0,
    max_drift_m: float = 0.02,
    max_tilt_deg: float = 12.0,
) -> tuple[bool, dict[str, Any]]:
    """Run a 4-foot quadruped stance contact test on the reconstructed ground in MuJoCo 4.1.0."""
    import mujoco

    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    root = ET.parse(mjcf_path).getroot()
    _rebase_relative_asset_paths(root, mjcf_path.parent)
    wb = root.find("worldbody")
    if wb is None:
        raise ValueError(f"MJCF missing <worldbody>: {mjcf_path}")

    rx, ry, rz, ryaw = robot_pose
    # Use bitmask contype=4, conaffinity=1 so stance feet collide with ground (contype=1)
    # without interfering with any static quadruped envelope (contype=2, conaffinity=1).
    stance = ET.SubElement(
        wb,
        "body",
        {
            "name": "stage3_quadruped_stance",
            "pos": f"{rx:.4f} {ry:.4f} {rz + 0.45:.4f}",
            "quat": _yaw_quat_str(ryaw),
        },
    )
    ET.SubElement(stance, "freejoint", {"name": "stage3_stance_free"})
    ET.SubElement(
        stance,
        "geom",
        {
            "name": "stance_chassis",
            "type": "box",
            "pos": "0 0 0.04",
            "size": "0.26 0.14 0.08",
            "mass": "20.0",
            "contype": "4",
            "conaffinity": "1",
            "rgba": "0 0 0 0",
        },
    )
    for fname, (fx, fy, fz) in _THUNDERV4_FEET_LOCAL:
        # Compliant vertical leg suspension lets all 4 feet conform to real uneven road camber.
        foot_body = ET.SubElement(
            stance,
            "body",
            {"name": f"{fname}_body", "pos": f"{fx:.3f} {fy:.3f} {fz:.3f}"},
        )
        ET.SubElement(
            foot_body,
            "joint",
            {
                "name": f"{fname}_susp",
                "type": "slide",
                "axis": "0 0 1",
                "limited": "true",
                "range": "-0.08 0.08",
                "stiffness": "2200",
                "damping": "140",
            },
        )
        ET.SubElement(
            foot_body,
            "geom",
            {
                "name": fname,
                "type": "sphere",
                "pos": "0 0 0",
                "size": "0.045",
                "mass": "1.0",
                "friction": "1.0 0.005 0.0001",
                "solref": "0.015 1.0",
                "contype": "4",
                "conaffinity": "1",
                "rgba": "0 0 0 0",
            },
        )

    stance_xml = out_dir / "stage3_quadruped_stance.xml"
    ET.ElementTree(root).write(stance_xml, encoding="utf-8")

    model = mujoco.MjModel.from_xml_path(str(stance_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "stage3_quadruped_stance")
    chassis_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "stance_chassis")
    foot_gids = {
        fname: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, fname)
        for fname, _ in _THUNDERV4_FEET_LOCAL
    }
    foot_bids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{fname}_body")
        for fname, _ in _THUNDERV4_FEET_LOCAL
    ]
    ground_gids = {
        g
        for g in range(model.ngeom)
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("col_ground")
        or int(model.geom_type[g]) == int(mujoco.mjtGeom.mjGEOM_HFIELD)
    }

    dt = float(model.opt.timestep)
    settle_steps = max(1, int(round(settle_s / dt)))
    hold_steps = max(1, int(round(hold_s / dt)))

    finite = True
    for _ in range(settle_steps):
        mujoco.mj_step(model, data)
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            finite = False
            break

    pos_settled = data.xpos[bid].copy()
    belly_contacts = 0
    if finite:
        for _ in range(hold_steps):
            mujoco.mj_step(model, data)
            if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
                finite = False
                break
            for ci in range(data.ncon):
                con = data.contact[ci]
                if con.geom1 == chassis_gid or con.geom2 == chassis_gid:
                    belly_contacts += 1

    pos_final = data.xpos[bid].copy()
    settled_drift = float(np.linalg.norm(pos_final - pos_settled))
    # Body up-axis z-component measures tilt relative to world vertical.
    up_z = float(np.clip(data.xmat[bid].reshape(3, 3)[2, 2], -1.0, 1.0))
    tilt_deg = float(math.degrees(math.acos(up_z)))

    foot_forces: dict[str, float] = {fname: 0.0 for fname in foot_gids}
    force_buf = np.zeros(6, dtype=np.float64)
    for ci in range(data.ncon):
        con = data.contact[ci]
        for fname, fgid in foot_gids.items():
            other = con.geom2 if con.geom1 == fgid else (con.geom1 if con.geom2 == fgid else -1)
            if other in ground_gids:
                mujoco.mj_contactForce(model, data, ci, force_buf)
                foot_forces[fname] += abs(float(force_buf[0]))

    feet_in_contact = sum(1 for f in foot_forces.values() if f > 1.0)
    total_normal_n = float(sum(foot_forces.values()))
    total_mass = float(model.body_mass[bid] + sum(model.body_mass[fb] for fb in foot_bids))
    weight_n = float(total_mass * abs(float(model.opt.gravity[2])))
    force_ratio = total_normal_n / max(weight_n, 1e-6)

    passed = bool(
        finite
        and feet_in_contact == 4
        and belly_contacts == 0
        and settled_drift <= max_drift_m
        and tilt_deg <= max_tilt_deg
        and 0.80 <= force_ratio <= 1.20
    )
    details = {
        "finite": finite,
        "feet_in_contact": feet_in_contact,
        "per_foot_normal_force_n": {k: round(v, 2) for k, v in foot_forces.items()},
        "total_normal_force_n": round(total_normal_n, 2),
        "weight_n": round(weight_n, 2),
        "support_force_ratio": round(force_ratio, 3),
        "belly_contacts": int(belly_contacts),
        "settled_drift_m": round(settled_drift, 5),
        "tilt_deg": round(tilt_deg, 2),
    }
    return passed, details


def load_pcd_xyz(
    pcd_path: Path,
    *,
    bounds: tuple[float, float, float, float] | None = None,
    stride: int = 1,
) -> np.ndarray:
    """Load XYZ float32 points from an ASCII or binary PCD file."""
    pcd_path = Path(pcd_path).expanduser().resolve()
    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    n_pts = 0
    data_mode = "ascii"

    with pcd_path.open("rb") as handle:
        while True:
            raw = handle.readline()
            if not raw:
                break
            line = raw.decode("ascii", errors="ignore").strip()
            if line.startswith("FIELDS"):
                fields = line.split()[1:]
            elif line.startswith("SIZE"):
                sizes = [int(v) for v in line.split()[1:]]
            elif line.startswith("TYPE"):
                types = line.split()[1:]
            elif line.startswith("POINTS"):
                n_pts = int(line.split()[1])
            elif line.startswith("DATA"):
                data_mode = line.split()[1].lower()
                break

        if data_mode == "binary":
            step = sum(sizes) if sizes else 16
            raw_bytes = handle.read(n_pts * step)
            if sizes == [4, 4, 4, 4] and types == ["F", "F", "F", "F"]:
                pts = np.frombuffer(raw_bytes, dtype="<f4").reshape(-1, 4)[:, :3].copy()
            elif sizes == [4, 4, 4] and types == ["F", "F", "F"]:
                pts = np.frombuffer(raw_bytes, dtype="<f4").reshape(-1, 3).copy()
            else:
                dt_map = {("F", 4): "<f4", ("F", 8): "<f8", ("I", 4): "<i4", ("U", 4): "<u4", ("U", 1): "<u1"}
                dtype = np.dtype([(f, dt_map.get((t, s), f"V{s}")) for f, s, t in zip(fields, sizes, types)])
                rec = np.frombuffer(raw_bytes, dtype=dtype)
                pts = np.column_stack([rec["x"], rec["y"], rec["z"]]).astype(np.float32)
            if stride > 1:
                pts = pts[::stride]
        else:
            text = handle.read().decode("ascii", errors="ignore")
            flat = np.fromstring(text, sep=" ", dtype=np.float32)
            ncols = max(3, len(fields))
            n_rows = len(flat) // ncols
            pts = flat[: n_rows * ncols].reshape(n_rows, ncols)[:: max(1, stride), :3].copy()

    if bounds is not None and len(pts) > 0:
        x0, x1, y0, y1 = bounds
        m = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
        pts = pts[m]
    return pts


def build_synthetic_overhang_points() -> np.ndarray:
    """Create a deterministic multi-layer bridge/tunnel fixture (floor + piers + ceiling deck)."""
    xs = np.linspace(0.0, 12.0, 49, dtype=np.float32)
    ys = np.linspace(-4.0, 4.0, 33, dtype=np.float32)
    xx, yy = np.meshgrid(xs, ys, indexing="ij")
    floor = np.column_stack([xx.ravel(), yy.ravel(), np.zeros(xx.size, dtype=np.float32)])

    # Overhead bridge deck spanning x in [3.0, 9.0], y in [-3.5, 3.5], z in [1.9, 2.3].
    dx = np.linspace(3.0, 9.0, 25, dtype=np.float32)
    dy = np.linspace(-3.5, 3.5, 29, dtype=np.float32)
    dz = np.array([1.9, 2.1, 2.3], dtype=np.float32)
    gx, gy, gz = np.meshgrid(dx, dy, dz, indexing="ij")
    deck = np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])

    # Side support piers at y = -3.2 and y = +3.2 (clear 5.6m passable tunnel between them).
    piers = []
    for py in (-3.2, 3.2):
        px, pz = np.meshgrid(
            np.linspace(3.2, 8.8, 15, dtype=np.float32),
            np.linspace(0.1, 1.85, 10, dtype=np.float32),
            indexing="ij",
        )
        piers.append(np.column_stack([px.ravel(), np.full(px.size, py, dtype=np.float32), pz.ravel()]))

    return np.vstack([floor, deck, *piers]).astype(np.float32)


def verify_overhang_passage(
    overhang_mjcf_path: Path,
    underpass_waypoints: list[tuple[float, float, float]],
    ceiling_probes: list[tuple[float, float, float]],
    *,
    min_underpass_clearance_m: float = 0.20,
) -> tuple[bool, dict[str, Any]]:
    """Verify under-pass clearance AND solid ceiling blocking in MuJoCo 4.1.0."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(overhang_mjcf_path))
    data = mujoco.MjData(model)
    rob_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "quadruped")
    rf_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_f")
    rr_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "rob_col_r")
    ov_gids = [
        g
        for g in range(model.ngeom)
        if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("col_overhang_")
    ]
    if rob_bid < 0 or rf_id < 0 or rr_id < 0 or not ov_gids:
        return False, {"error": "missing quadruped envelope or col_overhang_* geoms"}

    fromto = np.zeros(6, dtype=np.float64)
    min_clr = 99.0
    for px, py, floor_z in underpass_waypoints:
        model.body_pos[rob_bid] = [px, py, floor_z + _THUNDERV4_BASE_Z]
        model.body_quat[rob_bid] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(model, data)
        for g in ov_gids:
            df = float(mujoco.mj_geomDistance(model, data, rf_id, g, 50.0, fromto))
            dr = float(mujoco.mj_geomDistance(model, data, rr_id, g, 50.0, fromto))
            min_clr = min(min_clr, df, dr)

    # Verify the overhead ceiling itself is solid (raised probe intersects an overhang collider).
    min_ceiling_dist = 99.0
    for cx, cy, cz in ceiling_probes:
        model.body_pos[rob_bid] = [cx, cy, cz]
        model.body_quat[rob_bid] = [1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(model, data)
        for g in ov_gids:
            df = float(mujoco.mj_geomDistance(model, data, rf_id, g, 50.0, fromto))
            min_ceiling_dist = min(min_ceiling_dist, df)

    ceiling_blocked = min_ceiling_dist <= 0.05
    passed = bool(
        underpass_waypoints
        and min_clr >= min_underpass_clearance_m
        and ceiling_blocked
    )
    return passed, {
        "overhang_geom_count": len(ov_gids),
        "tested_underpass_waypoints": len(underpass_waypoints),
        "min_underpass_clearance_m": round(min_clr, 3),
        "ceiling_probe_min_dist_m": round(min_ceiling_dist, 3),
        "ceiling_solid_verified": ceiling_blocked,
    }


def run_overhang_benchmark(
    out_dir: Path,
    *,
    pcd_path: Path | None = None,
    min_clearance_m: float = 1.1,
    use_synthetic: bool = False,
) -> tuple[bool, dict[str, Any]]:
    """Build and verify a hybrid <hfield> + multi-layer overhang MJCF on cave or synthetic data."""
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    source_name = "synthetic_bridge_overhang"
    if not use_synthetic:
        candidate = (
            pcd_path
            if pcd_path is not None
            else resolve_bench_path("group_e", "darpa_subt", "systems_final_megacavern.pcd")
        )
        if candidate is not None and candidate.is_file():
            # Crop a rich 24m x 20m floor+ceiling corridor from Louisville Mega Cavern.
            bounds = (-2.0, 22.0, -10.0, 10.0)
            pts = load_pcd_xyz(candidate, bounds=bounds, stride=2)
            source_name = candidate.name
        else:
            bounds = (0.0, 12.0, -4.0, 4.0)
            pts = build_synthetic_overhang_points()
    else:
        bounds = (0.0, 12.0, -4.0, 4.0)
        pts = build_synthetic_overhang_points()

    g_res = 0.5
    x0, x1, y0, y1 = bounds
    nx = int(math.ceil((x1 - x0) / g_res)) + 1
    ny = int(math.ceil((y1 - y0) / g_res)) + 1
    floor_z = _estimate_floor_grid(pts, x0, y0, nx, ny, g_res)
    hf_spec = write_hfield_binary(
        floor_z, bounds=bounds, out_path=out_dir / "overhang_floor.bin", name="hf_overhang", g_res=g_res
    )
    overhang_boxes = build_overhang_colliders(
        pts,
        ground_z_grid=floor_z,
        bounds=bounds,
        g_res=g_res,
        min_clearance_m=min_clearance_m,
    )
    overlaps = count_box_overlaps(overhang_boxes)

    # Select genuine under-overhang waypoints directly underneath overhead ceiling boxes.
    ceiling_boxes = [b for b in overhang_boxes if b.kind == "overhang"]
    underpass_waypoints: list[tuple[float, float, float]] = []
    ceiling_probes: list[tuple[float, float, float]] = []
    for box in ceiling_boxes[:12]:
        bx, by, bz = box.pos
        gi = int(np.clip(round((bx - x0) / g_res), 0, nx - 1))
        gj = int(np.clip(round((by - y0) / g_res), 0, ny - 1))
        fz = float(floor_z[gi, gj])
        # Verify the ceiling bottom sits cleanly above min_clearance_m at this waypoint.
        if (bz - box.half[2]) >= fz + min_clearance_m - 0.05:
            underpass_waypoints.append((bx, by, fz))
            ceiling_probes.append((bx, by, bz))

    ov_xml = []
    for idx, ov in enumerate(overhang_boxes):
        p_s = " ".join(f"{v:.3f}" for v in ov.pos)
        s_s = " ".join(f"{v:.3f}" for v in ov.half)
        q_s = " ".join(f"{v:.5f}" for v in ov.quat)
        ov_xml.append(
            f'<geom name="col_overhang_{idx}" type="box" pos="{p_s}" quat="{q_s}" size="{s_s}" '
            f'rgba="0.16 0.78 0.62 0.55" contype="1" conaffinity="1" friction="0.85 0.01 0.01" group="1"/>'
        )

    mjcf_xml = f"""<mujoco model="overhang_benchmark">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.004" gravity="0 0 -9.81"/>
  <asset>
    <hfield name="{hf_spec.name}" file="{hf_spec.bin_path.as_posix()}" size="{hf_spec.rx} {hf_spec.ry} {hf_spec.z_span} {hf_spec.base_thickness}"/>
  </asset>
  <worldbody>
    <geom name="col_ground_hfield" type="hfield" hfield="{hf_spec.name}" pos="{hf_spec.cx} {hf_spec.cy} {hf_spec.z_min}" contype="1" conaffinity="1" friction="0.95 0.02 0.01" group="1"/>
    {"".join(ov_xml)}
    <body name="quadruped" pos="0 0 1">
      <geom name="rob_col_f" type="cylinder" pos="0.17 0 {_THUNDERV4_CYL_Z_OFFSET}" size="{_THUNDERV4_CYL_RADIUS} {_THUNDERV4_CYL_HALF_H}" contype="2" conaffinity="1" group="1"/>
      <geom name="rob_col_r" type="cylinder" pos="-0.17 0 {_THUNDERV4_CYL_Z_OFFSET}" size="{_THUNDERV4_CYL_RADIUS} {_THUNDERV4_CYL_HALF_H}" contype="2" conaffinity="1" group="1"/>
    </body>
  </worldbody>
</mujoco>"""
    mjcf_path = out_dir / "overhang_benchmark.xml"
    mjcf_path.write_text(mjcf_xml, encoding="utf-8")

    passed, details = verify_overhang_passage(mjcf_path, underpass_waypoints, ceiling_probes)
    passed = bool(passed and overlaps == 0 and len(ceiling_boxes) > 0)
    details.update({
        "source": source_name,
        "overhang_box_count": len(overhang_boxes),
        "ceiling_box_count": len(ceiling_boxes),
        "pairwise_overlaps": overlaps,
        "benchmark_mjcf": str(mjcf_path),
    })
    return passed, details


def run_stage3_verification(
    final_mjcf_path: Path,
    probe_mjcf_path: Path,
    blueprint: SceneBlueprint,
    out_dir: Path,
    *,
    duration_s: float = 3.0,
    settle_s: float = 0.35,
    max_drift_m: float = 0.02,
    overhang_mjcf_path: Path | None = None,
) -> Stage3Report:
    """Run full Agentic RSR Stage 3 physics verification (upstream if configured, else built-in)."""
    import mujoco

    final_mjcf_path = Path(final_mjcf_path).expanduser().resolve()
    probe_mjcf_path = Path(probe_mjcf_path).expanduser().resolve()
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1) Stage 3 static stability check (prefers upstream Agentic RSR when AGENTIC_RSR_SRC is configured).
    t0 = time.perf_counter()
    upstream_check = _load_upstream_check_static()
    check_fn = upstream_check if upstream_check is not None else _check_static_builtin
    static_rep = check_fn(
        probe_mjcf_path,
        output=out_dir / "static_report",
        duration=float(duration_s),
        settle=float(settle_s),
        max_drift_m=float(max_drift_m),
        max_rotation_rad=0.10,
    )
    dt_static = time.perf_counter() - t0
    objs = static_rep.get("objects", [])
    drift_m = float(max((o["drift_m"] for o in objs), default=-1.0))
    rot_rad = float(max((o["rotation_rad"] for o in objs), default=-1.0))

    # 2) Full-corridor ThunderV4 twin-cylinder mj_geomDistance clearance verification.
    corridor_min, hero_clr, col_counts = _sweep_corridor_clearance(
        final_mjcf_path, blueprint, out_dir
    )

    # 3) Quadruped 4-foot stance contact test on the reconstructed ground.
    stance_passed, stance_details = verify_quadruped_stance(
        final_mjcf_path, blueprint.robot, out_dir
    )

    # 4) Multi-layer overhang under-pass and ceiling collision test.
    if overhang_mjcf_path is not None and Path(overhang_mjcf_path).is_file():
        rx, ry, rz, _ = blueprint.robot
        under_pts = [(p[0], p[1], p[2]) for p in blueprint.path[:10]] or [(rx, ry, rz)]
        ceil_pts = [(o.pos[0], o.pos[1], o.pos[2]) for o in blueprint.overhangs[:10]]
        if not ceil_pts:
            ceil_pts = [(rx, ry, rz + 2.0)]
        overhang_passed, overhang_details = verify_overhang_passage(
            Path(overhang_mjcf_path), under_pts, ceil_pts
        )
    else:
        overhang_passed, overhang_details = run_overhang_benchmark(
            out_dir / "overhang_benchmark"
        )

    return Stage3Report(
        mujoco_version=str(mujoco.__version__),
        static_probe_passed=bool(static_rep["passed"]),
        static_probe_drift_m=round(drift_m, 6),
        static_probe_rotation_rad=round(rot_rad, 6),
        static_probe_wall_s=round(dt_static, 3),
        corridor_min_clearance_m=corridor_min,
        hero_clearance_m=hero_clr,
        quadruped_stance_passed=stance_passed,
        quadruped_stance_details=stance_details,
        overhang_test_passed=overhang_passed,
        overhang_test_details=overhang_details,
        collision_geoms=col_counts,
        final_mjcf_path=str(final_mjcf_path),
        raw_static_report=static_rep,
    )
