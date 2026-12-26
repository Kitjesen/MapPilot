"""Generic MuJoCo MJCF collision-surface sampler to binary PCD v0.7."""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

_PLANE_DEFAULT_HALF_M = 10.0
_PLANE_EXPLICIT_MAX_M = 50.0
_PLANE_SCENE_MARGIN_M = 2.0
_GOLDEN_ANGLE = math.pi * (3.0 - math.sqrt(5.0))


def _grid_1d(half_extent: float, step: float) -> np.ndarray:
    if half_extent <= 1e-9:
        return np.array([0.0], dtype=np.float64)
    n = max(2, int(math.ceil(2.0 * half_extent / step)) + 1)
    return np.linspace(-half_extent, half_extent, n, dtype=np.float64)


def _unit_fibonacci_sphere(n_points: int) -> np.ndarray:
    n = max(16, int(n_points))
    idx = np.arange(n, dtype=np.float64)
    z = 1.0 - 2.0 * (idx + 0.5) / n
    rad = np.sqrt(np.maximum(0.0, 1.0 - z * z))
    theta = _GOLDEN_ANGLE * idx
    return np.column_stack((rad * np.cos(theta), rad * np.sin(theta), z))


def _sample_box(size: np.ndarray, step: float) -> np.ndarray:
    hx, hy, hz = float(size[0]), float(size[1]), float(size[2])
    xs = _grid_1d(hx, step)
    ys = _grid_1d(hy, step)
    zs = _grid_1d(hz, step)
    parts: list[np.ndarray] = []

    gx, gy = np.meshgrid(xs, ys, indexing="xy")
    gxf, gyf = gx.ravel(), gy.ravel()
    for z_val in (-hz, hz) if hz > 1e-9 else (0.0,):
        parts.append(np.column_stack((gxf, gyf, np.full_like(gxf, z_val))))

    gx, gz = np.meshgrid(xs, zs, indexing="xy")
    gxf, gzf = gx.ravel(), gz.ravel()
    for y_val in (-hy, hy) if hy > 1e-9 else (0.0,):
        parts.append(np.column_stack((gxf, np.full_like(gxf, y_val), gzf)))

    gy, gz = np.meshgrid(ys, zs, indexing="xy")
    gyf, gzf = gy.ravel(), gz.ravel()
    for x_val in (-hx, hx) if hx > 1e-9 else (0.0,):
        parts.append(np.column_stack((np.full_like(gyf, x_val), gyf, gzf)))

    return np.vstack(parts)


def _sample_cylinder(size: np.ndarray, step: float) -> np.ndarray:
    r = float(size[0])
    hl = float(size[1])
    if r <= 1e-9:
        return np.empty((0, 3), dtype=np.float64)

    n_theta = max(8, int(math.ceil(2.0 * math.pi * r / step)))
    theta = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False, dtype=np.float64)
    zs = _grid_1d(hl, step)
    gt, gz = np.meshgrid(theta, zs, indexing="xy")
    gtf, gzf = gt.ravel(), gz.ravel()
    parts = [np.column_stack((r * np.cos(gtf), r * np.sin(gtf), gzf))]

    xs = _grid_1d(r, step)
    gx, gy = np.meshgrid(xs, xs, indexing="xy")
    gxf, gyf = gx.ravel(), gy.ravel()
    inside = (gxf * gxf + gyf * gyf) <= (r * r + 1e-9)
    cx, cy = gxf[inside], gyf[inside]
    if cx.size > 0:
        for z_val in (-hl, hl) if hl > 1e-9 else (0.0,):
            parts.append(np.column_stack((cx, cy, np.full_like(cx, z_val))))
    return np.vstack(parts)


def _sample_capsule(size: np.ndarray, step: float) -> np.ndarray:
    r = float(size[0])
    hl = float(size[1])
    if r <= 1e-9:
        return np.empty((0, 3), dtype=np.float64)

    parts: list[np.ndarray] = []
    if hl > 1e-9:
        n_theta = max(8, int(math.ceil(2.0 * math.pi * r / step)))
        theta = np.linspace(0.0, 2.0 * math.pi, n_theta, endpoint=False, dtype=np.float64)
        zs = _grid_1d(hl, step)
        gt, gz = np.meshgrid(theta, zs, indexing="xy")
        gtf, gzf = gt.ravel(), gz.ravel()
        parts.append(np.column_stack((r * np.cos(gtf), r * np.sin(gtf), gzf)))

    n_sphere = max(16, int(math.ceil(4.0 * math.pi * r * r / (step * step))))
    hemi = _unit_fibonacci_sphere(n_sphere) * r
    top = hemi[hemi[:, 2] >= 0.0].copy()
    top[:, 2] += hl
    bot = hemi[hemi[:, 2] < 0.0].copy()
    bot[:, 2] -= hl
    poles = np.array([[0.0, 0.0, hl + r], [0.0, 0.0, -(hl + r)]], dtype=np.float64)
    parts.extend((top, bot, poles))
    return np.vstack(parts)


def _sample_sphere(size: np.ndarray, step: float) -> np.ndarray:
    r = float(size[0])
    if r <= 1e-9:
        return np.empty((0, 3), dtype=np.float64)
    n = max(16, int(math.ceil(4.0 * math.pi * r * r / (step * step))))
    return _unit_fibonacci_sphere(n) * r


def _sample_ellipsoid(size: np.ndarray, step: float) -> np.ndarray:
    rx, ry, rz = float(size[0]), float(size[1]), float(size[2])
    if min(rx, ry, rz) <= 1e-9:
        return np.empty((0, 3), dtype=np.float64)
    area_est = 4.0 * math.pi * max(rx * ry, ry * rz, rx * rz)
    n = max(16, int(math.ceil(area_est / (step * step))))
    return _unit_fibonacci_sphere(n) * np.array([rx, ry, rz], dtype=np.float64)


def _sample_hfield(model: mujoco.MjModel, hfield_id: int, step: float) -> np.ndarray:
    nrow = int(model.hfield_nrow[hfield_id])
    ncol = int(model.hfield_ncol[hfield_id])
    adr = int(model.hfield_adr[hfield_id])
    rx, ry, z_top, _z_base = (float(v) for v in model.hfield_size[hfield_id])
    if nrow <= 0 or ncol <= 0 or rx <= 1e-9 or ry <= 1e-9:
        return np.empty((0, 3), dtype=np.float64)

    # MuJoCo stores hfield_data row-major with row 0 at y = -ry and col 0 at x = -rx.
    elev = np.asarray(
        model.hfield_data[adr : adr + nrow * ncol], dtype=np.float64
    ).reshape(nrow, ncol)

    nx_step = max(2, int(math.ceil(2.0 * rx / step)) + 1)
    ny_step = max(2, int(math.ceil(2.0 * ry / step)) + 1)
    nx = ncol if nx_step <= ncol <= 2 * nx_step else nx_step
    ny = nrow if ny_step <= nrow <= 2 * ny_step else ny_step

    xs = np.linspace(-rx, rx, nx, dtype=np.float64)
    ys = np.linspace(-ry, ry, ny, dtype=np.float64)
    if nx == ncol and ny == nrow:
        zs = elev * z_top
    else:
        u = np.linspace(0.0, max(ncol - 1, 0), nx, dtype=np.float64)
        v = np.linspace(0.0, max(nrow - 1, 0), ny, dtype=np.float64)
        u0 = np.floor(u).astype(np.intp)
        v0 = np.floor(v).astype(np.intp)
        u1 = np.minimum(u0 + 1, ncol - 1)
        v1 = np.minimum(v0 + 1, nrow - 1)
        du = (u - u0)[None, :]
        dv = (v - v0)[:, None]
        z00 = elev[np.ix_(v0, u0)]
        z01 = elev[np.ix_(v0, u1)]
        z10 = elev[np.ix_(v1, u0)]
        z11 = elev[np.ix_(v1, u1)]
        zs = (
            (1.0 - dv) * ((1.0 - du) * z00 + du * z01)
            + dv * ((1.0 - du) * z10 + du * z11)
        ) * z_top

    gx, gy = np.meshgrid(xs, ys, indexing="xy")
    return np.column_stack((gx.ravel(), gy.ravel(), zs.ravel()))


def _sample_mesh(
    model: mujoco.MjModel,
    mesh_id: int,
    step: float,
    rng: np.random.Generator,
) -> np.ndarray:
    v_adr = int(model.mesh_vertadr[mesh_id])
    v_num = int(model.mesh_vertnum[mesh_id])
    if v_num <= 0:
        return np.empty((0, 3), dtype=np.float64)
    verts = np.asarray(model.mesh_vert[v_adr : v_adr + v_num], dtype=np.float64)
    f_adr = int(model.mesh_faceadr[mesh_id])
    f_num = int(model.mesh_facenum[mesh_id])
    if f_num <= 0:
        return verts

    faces = np.asarray(model.mesh_face[f_adr : f_adr + f_num], dtype=np.intp)
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    e1 = v1 - v0
    e2 = v2 - v0
    e3 = v2 - v1
    areas = 0.5 * np.linalg.norm(np.cross(e1, e2), axis=1)
    max_edge = np.maximum(
        np.maximum(np.linalg.norm(e1, axis=1), np.linalg.norm(e2, axis=1)),
        np.linalg.norm(e3, axis=1),
    )
    large = max_edge > step
    if not np.any(large):
        return verts

    counts = np.maximum(
        np.ceil(2.0 * areas[large] / (step * step)).astype(np.int64),
        np.ceil(max_edge[large] / step).astype(np.int64),
    )
    counts = np.clip(counts, 1, 200_000)
    tri_idx = np.repeat(np.flatnonzero(large), counts)
    if tri_idx.size == 0:
        return verts

    u = rng.random(tri_idx.size)
    v = rng.random(tri_idx.size)
    fold = (u + v) > 1.0
    u[fold] = 1.0 - u[fold]
    v[fold] = 1.0 - v[fold]
    surf = v0[tri_idx] + u[:, None] * e1[tri_idx] + v[:, None] * e2[tri_idx]
    return np.vstack((verts, surf))


def _sample_plane(
    size: np.ndarray,
    pos: np.ndarray,
    rot: np.ndarray,
    scene_min: np.ndarray | None,
    scene_max: np.ndarray | None,
    step: float,
) -> np.ndarray:
    sx, sy = float(size[0]), float(size[1])
    if scene_min is not None and scene_max is not None:
        corners = np.array(
            [
                [x, y, z]
                for x in (scene_min[0], scene_max[0])
                for y in (scene_min[1], scene_max[1])
                for z in (scene_min[2], scene_max[2])
            ],
            dtype=np.float64,
        )
        local_corners = (corners - pos) @ rot
        lx_min = float(local_corners[:, 0].min()) - _PLANE_SCENE_MARGIN_M
        lx_max = float(local_corners[:, 0].max()) + _PLANE_SCENE_MARGIN_M
        ly_min = float(local_corners[:, 1].min()) - _PLANE_SCENE_MARGIN_M
        ly_max = float(local_corners[:, 1].max()) + _PLANE_SCENE_MARGIN_M
        if 0.0 < sx <= _PLANE_EXPLICIT_MAX_M:
            lx_min = min(lx_min, -sx)
            lx_max = max(lx_max, sx)
        if 0.0 < sy <= _PLANE_EXPLICIT_MAX_M:
            ly_min = min(ly_min, -sy)
            ly_max = max(ly_max, sy)
    else:
        hx = sx if 0.0 < sx <= _PLANE_EXPLICIT_MAX_M else _PLANE_DEFAULT_HALF_M
        hy = sy if 0.0 < sy <= _PLANE_EXPLICIT_MAX_M else _PLANE_DEFAULT_HALF_M
        lx_min, lx_max = -hx, hx
        ly_min, ly_max = -hy, hy

    nx = max(2, int(math.ceil((lx_max - lx_min) / step)) + 1)
    ny = max(2, int(math.ceil((ly_max - ly_min) / step)) + 1)
    xs = np.linspace(lx_min, lx_max, nx, dtype=np.float64)
    ys = np.linspace(ly_min, ly_max, ny, dtype=np.float64)
    gx, gy = np.meshgrid(xs, ys, indexing="xy")
    gxf, gyf = gx.ravel(), gy.ravel()
    local = np.column_stack((gxf, gyf, np.zeros_like(gxf)))
    return local @ rot.T + pos


def _voxel_dedup(points: np.ndarray, voxel_m: float) -> np.ndarray:
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    finite = np.all(np.isfinite(points), axis=1)
    pts = points[finite]
    if pts.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    scaled = np.floor(pts / voxel_m + 0.5)
    if float(np.max(np.abs(scaled))) < 2e9:
        keys = np.ascontiguousarray(scaled.astype(np.int32))
        view = keys.view(np.dtype((np.void, 12))).ravel()
    else:
        keys = np.ascontiguousarray(scaled.astype(np.int64))
        view = keys.view(np.dtype((np.void, 24))).ravel()
    _, idx = np.unique(view, return_index=True)
    idx.sort()
    return np.ascontiguousarray(pts[idx], dtype="<f4")


def write_binary_pcd(out_pcd: str | Path, points_xyz: np.ndarray) -> Path:
    """Write contiguous float32 XYZ points in binary PCD v0.7 format."""
    path = Path(out_pcd)
    pts = np.ascontiguousarray(points_xyz, dtype="<f4")
    if pts.ndim != 2 or pts.shape[1] != 3:
        raise ValueError(f"points_xyz must have shape (N, 3), got {pts.shape}")
    n = int(pts.shape[0])
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    ).encode("ascii")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        f.write(header)
        if n > 0:
            f.write(pts.tobytes())
    return path


def sample_mjcf_to_pcd(
    mjcf_path: str | Path,
    out_pcd: str | Path,
    *,
    voxel_m: float = 0.10,
    include_visual_group: bool = False,
    include_dynamic_bodies: bool = False,
) -> dict[str, Any]:
    """Sample static solid collision geoms from an MJCF world into a binary PCD v0.7 file."""
    src = Path(mjcf_path)
    dst = Path(out_pcd)
    if not src.is_file():
        raise FileNotFoundError(f"MJCF file not found: {src}")
    if not math.isfinite(voxel_m) or voxel_m <= 0.0:
        raise ValueError(f"voxel_m must be finite and positive, got {voxel_m}")

    t0 = time.perf_counter()
    model = mujoco.MjModel.from_xml_path(str(src))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    plane_gids: list[int] = []
    finite_gids: list[int] = []
    for gid in range(model.ngeom):
        # Skip dynamic/jointed/mocap bodies (e.g. spawned robot chassis or crowd actors)
        # so they are not baked into the static collision map.
        if not include_dynamic_bodies and int(model.body_weldid[int(model.geom_bodyid[gid])]) != 0:
            continue
        is_solid = int(model.geom_contype[gid]) != 0
        group = int(model.geom_group[gid])
        if include_visual_group:
            if not is_solid and group != 2:
                continue
        elif not is_solid or group == 2:
            continue
        if int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_PLANE):
            plane_gids.append(gid)
        else:
            finite_gids.append(gid)

    rng = np.random.default_rng(0)
    chunks: list[np.ndarray] = []
    scene_min: np.ndarray | None = None
    scene_max: np.ndarray | None = None

    for gid in finite_gids:
        gtype = int(model.geom_type[gid])
        size = model.geom_size[gid]
        if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
            local = _sample_box(size, voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
            local = _sample_cylinder(size, voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
            local = _sample_capsule(size, voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
            local = _sample_sphere(size, voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_ELLIPSOID):
            local = _sample_ellipsoid(size, voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_HFIELD):
            local = _sample_hfield(model, int(model.geom_dataid[gid]), voxel_m)
        elif gtype == int(mujoco.mjtGeom.mjGEOM_MESH):
            local = _sample_mesh(model, int(model.geom_dataid[gid]), voxel_m, rng)
        else:
            continue
        if local.size == 0:
            continue
        rot = data.geom_xmat[gid].reshape(3, 3)
        pos = data.geom_xpos[gid]
        world = local @ rot.T + pos
        chunks.append(world)
        cmin = world.min(axis=0)
        cmax = world.max(axis=0)
        if scene_min is None:
            scene_min, scene_max = cmin, cmax
        else:
            scene_min = np.minimum(scene_min, cmin)
            scene_max = np.maximum(scene_max, cmax)

    for gid in plane_gids:
        rot = data.geom_xmat[gid].reshape(3, 3)
        pos = data.geom_xpos[gid]
        world = _sample_plane(model.geom_size[gid], pos, rot, scene_min, scene_max, voxel_m)
        if world.size > 0:
            chunks.append(world)

    raw_pts = np.vstack(chunks) if chunks else np.empty((0, 3), dtype=np.float64)
    dedup_pts = _voxel_dedup(raw_pts, voxel_m)
    write_binary_pcd(dst, dedup_pts)

    if dedup_pts.size > 0:
        bmin = [float(v) for v in dedup_pts.min(axis=0)]
        bmax = [float(v) for v in dedup_pts.max(axis=0)]
    else:
        bmin = [0.0, 0.0, 0.0]
        bmax = [0.0, 0.0, 0.0]

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "num_points": int(dedup_pts.shape[0]),
        "num_geoms": int(len(finite_gids) + len(plane_gids)),
        "bounds_min": bmin,
        "bounds_max": bmax,
        "elapsed_ms": float(elapsed_ms),
        "pcd_path": dst.as_posix(),
    }
