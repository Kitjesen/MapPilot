"""Procedural 3D vehicle, botanical tree/hedge, and full scene visual asset builder for MuJoCo 4.1.0 Filament PBR."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np
from scipy.interpolate import PchipInterpolator

from .architecture_fit import (
    build_architecture_meshes,
    build_ground_meshes,
    compute_vertex_normals,
    fit_oriented_buildings,
    write_obj_mesh,
)
from .contracts import (
    AssetBundle,
    BuildingSpec,
    CarSpec,
    FenceSpec,
    HedgeSpec,
    SceneBlueprint,
    TreeSpec,
)
from .pbr_materials import build_material_and_lighting_xml, generate_pbr_suite

# Canonical real-world metric dimensions (L, W, H) for sleek European sculpted vehicle templates
CANONICAL_CAR_DIMS: dict[str, tuple[float, float, float]] = {
    "sedan": (4.58, 1.84, 1.38),
    "suv": (4.66, 1.92, 1.64),
    "hatch": (4.14, 1.80, 1.41),
}

# Canonical (crown_radius, total_height) for botanical tree variants
CANONICAL_TREE_DIMS: tuple[tuple[float, float], ...] = (
    (2.15, 5.20),  # Variant 0: broad European oak / spreading crown
    (1.95, 5.60),  # Variant 1: fuller park linden / maple crown
    (1.65, 4.90),  # Variant 2: taller upright birch / ornamental crown
)


def write_uv_obj(
    path: Path,
    verts: np.ndarray,
    faces: np.ndarray,
    uvs: np.ndarray,
    normals: np.ndarray | None = None,
) -> Path:
    """Export a validated UV-mapped OBJ mesh with outward-facing normals and zero NaNs."""
    return write_obj_mesh(path, verts, faces, uvs, normals)


class _MeshBuilder:
    """Lightweight mesh accumulator supporting outward quads, tubes, boxes, and double-sided foliage fronds."""

    def __init__(self) -> None:
        self.v: list[list[float]] = []
        self.f: list[list[int]] = []
        self.uv: list[list[float]] = []
        self.n: list[list[float]] = []

    def is_empty(self) -> bool:
        return len(self.f) == 0

    def add_mesh(
        self,
        verts: np.ndarray,
        faces: np.ndarray,
        uvs: np.ndarray,
        normals: np.ndarray | None = None,
    ) -> None:
        v = np.asarray(verts, dtype=np.float32)
        f = np.asarray(faces, dtype=np.int32)
        t = np.asarray(uvs, dtype=np.float32)
        if len(v) == 0 or len(f) == 0:
            return
        n = compute_vertex_normals(v, f) if normals is None else np.asarray(normals, dtype=np.float32)
        off = len(self.v)
        self.v.extend(v.tolist())
        self.uv.extend(t.tolist())
        self.n.extend(n.tolist())
        self.f.extend((f + off).tolist())

    def add_quad_flat(
        self,
        p0: np.ndarray | list[float],
        p1: np.ndarray | list[float],
        p2: np.ndarray | list[float],
        p3: np.ndarray | list[float],
        uv0: tuple[float, float] = (0.0, 0.0),
        uv1: tuple[float, float] = (1.0, 0.0),
        uv2: tuple[float, float] = (1.0, 1.0),
        uv3: tuple[float, float] = (0.0, 1.0),
    ) -> None:
        a, b, c = np.asarray(p0, np.float64), np.asarray(p1, np.float64), np.asarray(p2, np.float64)
        cr = np.cross(b - a, c - a)
        ln = float(np.linalg.norm(cr))
        if ln < 1e-10:
            return
        nv = (cr / ln).tolist()
        off = len(self.v)
        self.v.extend([list(p0), list(p1), list(p2), list(p3)])
        self.uv.extend([list(uv0), list(uv1), list(uv2), list(uv3)])
        self.n.extend([nv, nv, nv, nv])
        self.f.extend([[off, off + 1, off + 2], [off, off + 2, off + 3]])

    def add_box(
        self,
        center: tuple[float, float, float],
        half: tuple[float, float, float],
        rot: np.ndarray | None = None,
        uv_scale: float = 1.0,
    ) -> None:
        """Add an oriented closed 3D box with strictly outward-facing flat normals."""
        cx, cy, cz = center
        hx, hy, hz = half
        R = np.eye(3, dtype=np.float64) if rot is None else np.asarray(rot, dtype=np.float64)
        c_vec = np.array([cx, cy, cz], dtype=np.float64)

        def p(sx: float, sy: float, sz: float) -> list[float]:
            return (c_vec + R @ np.array([sx * hx, sy * hy, sz * hz], dtype=np.float64)).tolist()

        dx, dy, dz = 2.0 * hx * uv_scale, 2.0 * hy * uv_scale, 2.0 * hz * uv_scale
        # +X, -X, +Y, -Y, +Z, -Z outward CCW faces
        self.add_quad_flat(p(1, -1, -1), p(1, 1, -1), p(1, 1, 1), p(1, -1, 1), (0, 0), (dy, 0), (dy, dz), (0, dz))
        self.add_quad_flat(p(-1, 1, -1), p(-1, -1, -1), p(-1, -1, 1), p(-1, 1, 1), (0, 0), (dy, 0), (dy, dz), (0, dz))
        self.add_quad_flat(p(1, 1, -1), p(-1, 1, -1), p(-1, 1, 1), p(1, 1, 1), (0, 0), (dx, 0), (dx, dz), (0, dz))
        self.add_quad_flat(p(-1, -1, -1), p(1, -1, -1), p(1, -1, 1), p(-1, -1, 1), (0, 0), (dx, 0), (dx, dz), (0, dz))
        self.add_quad_flat(p(-1, -1, 1), p(1, -1, 1), p(1, 1, 1), p(-1, 1, 1), (0, 0), (dx, 0), (dx, dy), (0, dy))
        self.add_quad_flat(p(-1, 1, -1), p(1, 1, -1), p(1, -1, -1), p(-1, -1, -1), (0, 0), (dx, 0), (dx, dy), (0, dy))

    def add_tube(
        self,
        spine: np.ndarray,
        radii: np.ndarray,
        n_seg: int = 8,
        cap_start: bool = False,
        cap_end: bool = True,
        uv_v_scale: float = 1.0,
        flute_amp: float = 0.0,
    ) -> None:
        """Sweep a tapered smooth tube along a 3D polyline spine with outward normals & cylindrical UVs."""
        pts = np.asarray(spine, dtype=np.float64)
        rads = np.asarray(radii, dtype=np.float64)
        n_st = len(pts)
        if n_st < 2:
            return

        # Parallel-transport orthonormal frames (T, U, V) along spine to avoid twist singularities
        tangents = np.zeros_like(pts)
        tangents[0] = pts[1] - pts[0]
        tangents[-1] = pts[-1] - pts[-2]
        if n_st > 2:
            tangents[1:-1] = pts[2:] - pts[:-2]
        tangents /= np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-9)

        ref = np.array([1.0, 0.0, 0.0]) if abs(tangents[0, 0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        u_axis = np.cross(tangents[0], ref)
        u_axis /= max(float(np.linalg.norm(u_axis)), 1e-9)
        v_axis = np.cross(tangents[0], u_axis)

        rings = np.zeros((n_st, n_seg, 3), dtype=np.float64)
        uv_rings = np.zeros((n_st, n_seg, 2), dtype=np.float64)
        arc = 0.0
        thetas = np.linspace(0.0, 2.0 * math.pi, n_seg, endpoint=False)

        for i in range(n_st):
            if i > 0:
                arc += float(np.linalg.norm(pts[i] - pts[i - 1]))
                t_prev, t_cur = tangents[i - 1], tangents[i]
                axis = np.cross(t_prev, t_cur)
                sin_a = float(np.linalg.norm(axis))
                cos_a = float(np.clip(np.dot(t_prev, t_cur), -1.0, 1.0))
                if sin_a > 1e-7:
                    k = axis / sin_a
                    ang = math.atan2(sin_a, cos_a)
                    # Rodrigues rotation of frame u_axis onto new tangent plane
                    u_axis = u_axis * math.cos(ang) + np.cross(k, u_axis) * math.sin(ang) + k * np.dot(k, u_axis) * (1.0 - math.cos(ang))
                u_axis -= np.dot(u_axis, t_cur) * t_cur
                u_axis /= max(float(np.linalg.norm(u_axis)), 1e-9)
                v_axis = np.cross(t_cur, u_axis)

            flute_w = flute_amp * max(0.0, 1.0 - i / max(1.0, n_st * 0.35))
            for j, th in enumerate(thetas):
                r_loc = rads[i] * (1.0 + flute_w * math.cos(5.0 * th))
                # Parameterize (cos(th)*u + sin(th)*v) so +T x +dtheta points radially outward
                rings[i, j] = pts[i] + r_loc * (math.cos(th) * u_axis + math.sin(th) * v_axis)
                uv_rings[i, j] = [j / float(n_seg), arc * uv_v_scale]

        # Build vertex array with wrapped seam column for clean continuous cylindrical UVs
        verts_list: list[np.ndarray] = []
        uvs_list: list[np.ndarray] = []
        faces_list: list[list[int]] = []
        cols = n_seg + 1
        for i in range(n_st):
            for j in range(cols):
                jj = j % n_seg
                verts_list.append(rings[i, jj])
                uvs_list.append(np.array([j / float(n_seg), uv_rings[i, jj, 1]], dtype=np.float64))

        for i in range(n_st - 1):
            for j in range(n_seg):
                a = i * cols + j
                b = (i + 1) * cols + j
                c = (i + 1) * cols + (j + 1)
                d = i * cols + (j + 1)
                # (b - a) along +T, (d - a) along +theta => (d - a) x (b - a) points radially outward!
                faces_list.append([a, d, c])
                faces_list.append([a, c, b])

        if cap_start:
            c_idx = len(verts_list)
            verts_list.append(pts[0])
            uvs_list.append(np.array([0.5, 0.0]))
            for j in range(n_seg):
                faces_list.append([c_idx, j, j + 1])

        if cap_end:
            c_idx = len(verts_list)
            verts_list.append(pts[-1])
            uvs_list.append(np.array([0.5, arc * uv_v_scale]))
            base = (n_st - 1) * cols
            for j in range(n_seg):
                faces_list.append([c_idx, base + j + 1, base + j])

        self.add_mesh(np.asarray(verts_list, np.float32), np.asarray(faces_list, np.int32), np.asarray(uvs_list, np.float32))

    def add_leaf_frond(
        self,
        origin: np.ndarray,
        fwd: np.ndarray,
        side: np.ndarray,
        up: np.ndarray,
        length: float,
        width: float,
        camber: float = 0.14,
        uv_offset: tuple[float, float] = (0.0, 0.0),
        uv_scale: float = 0.65,
    ) -> None:
        """Emit a jagged, folded 3D botanical leaf-cluster frond (double-sided with opposite outward normals)."""
        # 8-vertex jagged oak/broadleaf cluster silhouette folded along central midrib
        # Local coordinates (along_fwd, across_side, arch_up)
        profile = [
            (0.00, 0.00, 0.00),                          # 0: stem base
            (0.24, 0.42, -0.05),                         # 1: lower-left lobe
            (0.42, 0.28, 0.02),                          # 2: left notch
            (0.66, 0.50, -0.04),                         # 3: upper-left lobe
            (1.00, 0.00, -camber),                       # 4: pointed tip drooping gently
            (0.66, -0.50, -0.04),                        # 5: upper-right lobe
            (0.42, -0.28, 0.02),                         # 6: right notch
            (0.24, -0.42, -0.05),                        # 7: lower-right lobe
            (0.50, 0.00, camber * 0.72),                 # 8: raised arched midrib spine
        ]
        uo, vo = uv_offset
        pts = np.zeros((9, 3), dtype=np.float64)
        uvs = np.zeros((9, 2), dtype=np.float32)
        for k, (lf, ls, lu) in enumerate(profile):
            pts[k] = origin + fwd * (lf * length) + side * (ls * width) + up * (lu * length)
            uvs[k] = [uo + (ls + 0.5) * uv_scale, vo + lf * uv_scale]

        # Fan around raised central spine vertex 8 for clean 3D creased silhouette
        front_tris = np.array(
            [
                [8, 0, 1],
                [8, 1, 2],
                [8, 2, 3],
                [8, 3, 4],
                [8, 4, 5],
                [8, 5, 6],
                [8, 6, 7],
                [8, 7, 0],
            ],
            dtype=np.int32,
        )
        # Ensure front faces point along +up (invert winding if needed)
        v_f = pts.astype(np.float32)
        fn_sample = np.cross(pts[1] - pts[8], pts[0] - pts[8])
        if float(np.dot(fn_sample, up)) < 0.0:
            front_tris = front_tris[:, ::-1].copy()

        # Front side + explicit opposite backface (with flipped normals for zero backface culling)
        n_front = compute_vertex_normals(v_f, front_tris)
        self.add_mesh(v_f, front_tris, uvs, n_front)
        self.add_mesh(v_f, front_tris[:, ::-1].copy(), uvs, -n_front)

    def write(self, path: Path) -> Path:
        return write_uv_obj(
            path,
            np.asarray(self.v, dtype=np.float32),
            np.asarray(self.f, dtype=np.int32),
            np.asarray(self.uv, dtype=np.float32),
            np.asarray(self.n, dtype=np.float32),
        )


def _rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _loft_closed_rings(
    rings: np.ndarray,
    uv_u: np.ndarray,
    *,
    cap_rear: bool = True,
    cap_front: bool = True,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Loft a sequence of closed rings (N_x, N_p, 3) parameterized clockwise around +X into outward mesh."""
    nx, n_p, _ = rings.shape
    verts: list[np.ndarray] = []
    uvs: list[np.ndarray] = []
    faces: list[list[int]] = []

    cols = n_p + 1
    for i in range(nx):
        for j in range(cols):
            jj = j % n_p
            verts.append(rings[i, jj])
            uvs.append(np.array([uv_u[i], j / float(n_p)], dtype=np.float64))

    for i in range(nx - 1):
        for j in range(n_p):
            a = i * cols + j
            b = (i + 1) * cols + j
            c = (i + 1) * cols + (j + 1)
            d = i * cols + (j + 1)
            # Rings step top->+Y->bot->-Y as j increases, +X as i increases => (b-a) x (d-a) is OUTWARD
            faces.append([a, b, c])
            faces.append([a, c, d])

    if cap_rear:
        c0 = len(verts)
        verts.append(rings[0].mean(axis=0))
        uvs.append(np.array([0.0, 0.5]))
        for j in range(n_p):
            faces.append([c0, j, j + 1])

    if cap_front:
        c1 = len(verts)
        verts.append(rings[-1].mean(axis=0))
        uvs.append(np.array([1.0, 0.5]))
        base = (nx - 1) * cols
        for j in range(n_p):
            faces.append([c1, base + j + 1, base + j])

    return np.asarray(verts, np.float32), np.asarray(faces, np.int32), np.asarray(uvs, np.float32)


def _add_car_wheel_and_rim(
    tires_mb: _MeshBuilder,
    rims_mb: _MeshBuilder,
    trim_mb: _MeshBuilder,
    wx: float,
    wy: float,
    wheel_r: float,
    wheel_w: float,
) -> None:
    """Sculpt a rounded-shoulder rubber tire, 5-spoke alloy rim, and dark recessed brake backing at (wx, wy)."""
    side_sign = 1.0 if wy >= 0.0 else -1.0
    n_ang = 24
    # Rounded toroidal tire cross-section profile in (local_y_offset, radius)
    hw = 0.5 * wheel_w
    r_rim = wheel_r * 0.63
    profile = [
        (-hw * 0.92, r_rim),
        (-hw * 1.00, r_rim + (wheel_r - r_rim) * 0.35),
        (-hw * 0.98, r_rim + (wheel_r - r_rim) * 0.78),
        (-hw * 0.80, wheel_r * 0.985),
        (-hw * 0.38, wheel_r * 1.000),
        (0.00, wheel_r * 1.002),
        (hw * 0.38, wheel_r * 1.000),
        (hw * 0.80, wheel_r * 0.985),
        (hw * 0.98, r_rim + (wheel_r - r_rim) * 0.78),
        (hw * 1.00, r_rim + (wheel_r - r_rim) * 0.35),
        (hw * 0.92, r_rim),
    ]
    n_pr = len(profile)
    thetas = np.linspace(0.0, 2.0 * math.pi, n_ang, endpoint=False)
    v_t: list[list[float]] = []
    uv_t: list[list[float]] = []
    f_t: list[list[int]] = []

    for i, th in enumerate(thetas):
        ct, st = math.cos(th), math.sin(th)
        for j, (dy, rad) in enumerate(profile):
            v_t.append([wx + rad * ct, wy + dy, wheel_r + rad * st])
            uv_t.append([i / float(n_ang), j / float(n_pr - 1)])

    for i in range(n_ang):
        ni = (i + 1) % n_ang
        for j in range(n_pr - 1):
            a = i * n_pr + j
            b = ni * n_pr + j
            c = ni * n_pr + (j + 1)
            d = i * n_pr + (j + 1)
            # As theta increases in XZ (+Z at theta=0) and profile steps along +Y, (d-a)x(b-a) points radially OUTWARD!
            f_t.append([a, d, c])
            f_t.append([a, c, b])

    # Close tire inner bore lip with small rim-seat quads so tire is closed
    tires_mb.add_mesh(np.asarray(v_t, np.float32), np.asarray(f_t, np.int32), np.asarray(uv_t, np.float32))

    # Alloy outer barrel lip & recessed wheel dish
    outer_y = wy + side_sign * (hw * 0.94)
    dish_y = wy + side_sign * (hw * 0.42)
    inner_y = wy - side_sign * (hw * 0.78)
    r_outer = r_rim * 1.02
    r_inner = r_rim * 0.87

    # Outer machined rim ring (toroidal bevel lip)
    lip_prof = [
        (inner_y, r_inner),
        (outer_y - side_sign * 0.015, r_inner),
        (outer_y, r_inner * 1.03),
        (outer_y + side_sign * 0.008, r_outer * 0.98),
        (outer_y - side_sign * 0.010, r_outer),
        (inner_y, r_outer * 0.98),
    ]
    n_lp = len(lip_prof)
    v_r: list[list[float]] = []
    uv_r: list[list[float]] = []
    f_r: list[list[int]] = []
    for i, th in enumerate(thetas):
        ct, st = math.cos(th), math.sin(th)
        for j, (py, rad) in enumerate(lip_prof):
            v_r.append([wx + rad * ct, py, wheel_r + rad * st])
            uv_r.append([i / float(n_ang), j / float(n_lp - 1)])
    for i in range(n_ang):
        ni = (i + 1) % n_ang
        for j in range(n_lp - 1):
            a = i * n_lp + j
            b = ni * n_lp + j
            c = ni * n_lp + (j + 1)
            d = i * n_lp + (j + 1)
            if side_sign > 0:
                f_r.append([a, b, c])
                f_r.append([a, c, d])
            else:
                f_r.append([a, d, c])
                f_r.append([a, c, b])
    rims_mb.add_mesh(np.asarray(v_r, np.float32), np.asarray(f_r, np.int32), np.asarray(uv_r, np.float32))

    # Central alloy hub cap boss
    hub_r = r_rim * 0.28
    hub_spine = np.array([[wx, dish_y - side_sign * 0.02, wheel_r], [wx, outer_y + side_sign * 0.012, wheel_r]], dtype=np.float64)
    rims_mb.add_tube(hub_spine, np.array([hub_r * 1.05, hub_r * 0.85]), n_seg=12, cap_start=True, cap_end=True)

    # 5 sculpted split/tapered alloy spokes radiating from hub to outer rim lip
    for s_idx in range(5):
        ang = s_idx * (2.0 * math.pi / 5.0) + 0.18
        ca, sa = math.cos(ang), math.sin(ang)
        # Rotate spoke box in XZ plane
        rot_xz = np.array([[ca, 0.0, -sa], [0.0, 1.0, 0.0], [sa, 0.0, ca]], dtype=np.float64)
        spoke_len = r_inner * 0.96 - hub_r * 0.55
        mid_r = hub_r * 0.55 + 0.5 * spoke_len
        spoke_y = 0.5 * (dish_y + outer_y) + side_sign * 0.014
        rims_mb.add_box(
            (wx + mid_r * ca, spoke_y, wheel_r + mid_r * sa),
            (0.5 * spoke_len, 0.016, r_rim * 0.105),
            rot=rot_xz,
        )

    # Dark brake rotor & backing disc behind spokes so you never see daylight through the wheel
    bk_spine = np.array([[wx, inner_y, wheel_r], [wx, dish_y - side_sign * 0.022, wheel_r]], dtype=np.float64)
    trim_mb.add_tube(bk_spine, np.array([r_inner * 0.98, r_inner * 0.94]), n_seg=16, cap_start=True, cap_end=True)


def generate_vehicle_mesh_set(body_type: str, out_dir: Path) -> dict[str, Path]:
    """Generate smooth lofted/sculpted curved 3D vehicle OBJ sub-meshes (sedan, suv, hatch)."""
    bt = body_type.lower().strip()
    if bt in ("hatchback", "compact"):
        bt = "hatch"
    if bt not in CANONICAL_CAR_DIMS:
        bt = "sedan"

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    L, W, H = CANONICAL_CAR_DIMS[bt]
    hx, hy = 0.5 * L, 0.5 * W

    if bt == "suv":
        wheel_r, wheel_w = 0.365, 0.240
        wb_r, wb_f = -1.38, 1.40
        # Control stations along x/L in [-0.5, 0.5]
        kx = np.array([-0.50, -0.47, -0.38, -0.20, 0.00, 0.17, 0.30, 0.44, 0.485, 0.50]) * L
        z_bot_k = np.array([0.32, 0.25, 0.23, 0.22, 0.22, 0.22, 0.23, 0.25, 0.29, 0.34])
        z_blt_k = np.array([0.74, 0.99, 1.07, 1.08, 1.06, 1.03, 0.99, 0.89, 0.78, 0.62])
        w_blt_k = np.array([0.78, 0.94, 0.99, 1.00, 1.00, 0.99, 0.98, 0.92, 0.84, 0.74]) * hy
        w_bot_k = w_blt_k * np.array([0.92, 0.94, 0.95, 0.94, 0.94, 0.94, 0.95, 0.94, 0.92, 0.90])
        # Sleeker crossover greenhouse (~33 deg windshield rake, tapered D-pillar)
        gx_k = np.array([-0.460, -0.315, -0.15, 0.00, 0.105, 0.210]) * L
        gz_k = np.array([1.05, H * 0.975, H, H * 0.985, 1.33, 1.02])
        gw_k = np.array([0.80, 0.76, 0.75, 0.75, 0.81, 0.88]) * hy
        a_x0, a_x1 = 0.205 * L, 0.00 * L
        c_x0, c_x1 = -0.450 * L, -0.310 * L
        b_x = -0.11 * L
    elif bt == "hatch":
        wheel_r, wheel_w = 0.325, 0.215
        wb_r, wb_f = -1.25, 1.25
        kx = np.array([-0.50, -0.47, -0.38, -0.18, 0.02, 0.19, 0.33, 0.45, 0.485, 0.50]) * L
        z_bot_k = np.array([0.26, 0.20, 0.18, 0.17, 0.17, 0.17, 0.18, 0.20, 0.23, 0.28])
        z_blt_k = np.array([0.66, 0.90, 0.96, 0.95, 0.92, 0.89, 0.83, 0.73, 0.63, 0.52])
        w_blt_k = np.array([0.76, 0.93, 0.99, 1.00, 1.00, 0.99, 0.97, 0.90, 0.82, 0.72]) * hy
        w_bot_k = w_blt_k * np.array([0.92, 0.94, 0.95, 0.94, 0.94, 0.94, 0.95, 0.94, 0.92, 0.90])
        # Sporty European hatchback (~34 deg raked windshield and sloped rear tailgate)
        gx_k = np.array([-0.445, -0.265, -0.12, -0.005, 0.105, 0.220]) * L
        gz_k = np.array([0.93, H * 0.972, H, H * 0.980, 1.15, 0.88])
        gw_k = np.array([0.79, 0.75, 0.74, 0.74, 0.80, 0.88]) * hy
        a_x0, a_x1 = 0.215 * L, -0.005 * L
        c_x0, c_x1 = -0.435 * L, -0.260 * L
        b_x = -0.10 * L
    else:  # sedan
        wheel_r, wheel_w = 0.330, 0.225
        wb_r, wb_f = -1.36, 1.36
        kx = np.array([-0.50, -0.47, -0.39, -0.29, -0.10, 0.08, 0.19, 0.33, 0.455, 0.488, 0.50]) * L
        z_bot_k = np.array([0.26, 0.20, 0.18, 0.17, 0.17, 0.17, 0.17, 0.18, 0.20, 0.23, 0.28])
        z_blt_k = np.array([0.65, 0.89, 0.92, 0.93, 0.92, 0.90, 0.88, 0.82, 0.72, 0.62, 0.52])
        w_blt_k = np.array([0.78, 0.94, 0.98, 1.00, 1.00, 1.00, 0.99, 0.97, 0.90, 0.82, 0.72]) * hy
        w_bot_k = w_blt_k * np.array([0.92, 0.94, 0.95, 0.94, 0.94, 0.94, 0.94, 0.95, 0.94, 0.92, 0.90])
        # Low-slung European saloon (~34 deg raked windshield and fastback rear glass)
        gx_k = np.array([-0.390, -0.205, -0.08, -0.010, 0.105, 0.225]) * L
        gz_k = np.array([0.91, H * 0.972, H, H * 0.980, 1.13, 0.87])
        gw_k = np.array([0.82, 0.75, 0.74, 0.74, 0.80, 0.88]) * hy
        a_x0, a_x1 = 0.220 * L, -0.010 * L
        c_x0, c_x1 = -0.380 * L, -0.200 * L
        b_x = -0.09 * L

    f_zbot = PchipInterpolator(kx, z_bot_k)
    f_zblt = PchipInterpolator(kx, z_blt_k)
    f_wblt = PchipInterpolator(kx, w_blt_k)
    f_wbot = PchipInterpolator(kx, w_bot_k)
    f_gz = PchipInterpolator(gx_k, gz_k)
    f_gw = PchipInterpolator(gx_k, gw_k)

    # Dense longitudinal stations clustered near nose, tail, and both circular wheel arches
    arch_r = wheel_r + 0.055
    xs_set = list(np.linspace(-hx, hx, 28))
    for wx in (wb_r, wb_f):
        for ang in np.linspace(0.0, math.pi, 9):
            xs_set.append(wx - arch_r * math.cos(ang))
        xs_set.extend([wx - arch_r - 0.04, wx + arch_r + 0.04])
    xs = np.unique(np.clip(np.round(xs_set, 4), -hx, hx))

    paint_mb = _MeshBuilder()
    glass_mb = _MeshBuilder()
    trim_mb = _MeshBuilder()
    tires_mb = _MeshBuilder()
    rims_mb = _MeshBuilder()
    l_front_mb = _MeshBuilder()
    l_rear_mb = _MeshBuilder()
    plates_mb = _MeshBuilder()

    # 1) Sculpted curved lower chassis body with flared fenders & recessed circular wheel arches
    # Normalized half-profile (right side mirrored to left) in (sy in [0,1], sz in [0,1]) from top center to bottom center
    half_prof = [
        (0.00, 1.035),  # top hood/deck centerline camber crown
        (0.32, 1.028),  # hood inner crease
        (0.66, 1.012),  # hood outer edge
        (0.88, 0.985),  # upper fender shoulder curve
        (0.98, 0.905),  # beltline crease
        (1.015, 0.720), # sculpted door upper bulge
        (1.005, 0.480), # mid door flank
        (0.975, 0.250), # lower door inward tuck
        (0.920, 0.080), # rocker sill bevel
        (0.840, 0.000), # underbody outer edge
        (0.450, -0.010),
        (0.000, -0.010), # underbody centerline
    ]
    # Build full closed 24-point loop: top -> +Y side -> bottom -> -Y side
    full_prof: list[tuple[float, float]] = []
    for sy, sz in half_prof:
        full_prof.append((sy, sz))
    for sy, sz in reversed(half_prof[1:-1]):
        full_prof.append((-sy, sz))
    n_p = len(full_prof)

    rings = np.zeros((len(xs), n_p, 3), dtype=np.float64)
    for i, x in enumerate(xs):
        zb = float(f_zbot(x))
        zt = float(f_zblt(x))
        wb = float(f_wblt(x))
        wl = float(f_wbot(x))
        # Subtle athletic fender haunch flare over front and rear axles
        flare = 0.024 * (
            math.exp(-((x - wb_f) / (wheel_r * 1.15)) ** 2)
            + math.exp(-((x - wb_r) / (wheel_r * 1.15)) ** 2)
        )
        # Crown camber softens gently at very front/rear bumper tips
        end_fade = min(1.0, (hx - abs(x)) / 0.25)
        for j, (sy, sz) in enumerate(full_prof):
            s_abs = abs(sy)
            w_ref = wl + (wb - wl) * max(0.0, min(1.0, sz)) + flare * (s_abs ** 2) * (1.0 - abs(sz - 0.55))
            y = math.copysign(s_abs * w_ref, sy) if sy != 0.0 else 0.0
            z = zb + (zt - zb) * (sz if sz <= 1.0 else (1.0 + (sz - 1.0) * end_fade))

            # Carve circular wheel arch cutout on lower outer fenders around wb_f and wb_r
            if s_abs > 0.65 and sz < 0.78:
                for wx in (wb_r, wb_f):
                    dx = x - wx
                    if abs(dx) < arch_r:
                        arch_z = wheel_r + math.sqrt(max(0.0, arch_r * arch_r - dx * dx))
                        arch_z = min(arch_z, zt - 0.085)
                        if z < arch_z:
                            z = arch_z
                            # Crisp flared fender lip brow around wheel arch
                            y = math.copysign(abs(y) + 0.016, y)
            rings[i, j] = [x, y, z]

    uv_u = (xs + hx) / max(L, 1e-4)
    v_body, f_body, uv_body = _loft_closed_rings(rings, uv_u, cap_rear=True, cap_front=True)
    paint_mb.add_mesh(v_body, f_body, uv_body)

    # 2) Sleek curved recessed greenhouse glasshouse (glass_mb)
    gxs = np.linspace(float(gx_k[0]), float(gx_k[-1]), 18)
    g_prof_half = [
        (0.00, 1.018),
        (0.45, 1.012),
        (0.84, 0.992),
        (0.98, 0.900),
        (1.00, 0.460),
        (1.02, 0.000),
    ]
    g_prof: list[tuple[float, float]] = list(g_prof_half) + [(-sy, sz) for sy, sz in reversed(g_prof_half[1:])]
    n_gp = len(g_prof)
    g_rings = np.zeros((len(gxs), n_gp, 3), dtype=np.float64)
    for i, x in enumerate(gxs):
        z_base = float(f_zblt(x)) - 0.04
        z_top = max(z_base + 0.03, float(f_gz(x)) - 0.015)
        w_base = float(f_wblt(x)) * 0.89
        w_top = float(f_gw(x)) * 0.97
        for j, (sy, sz) in enumerate(g_prof):
            s_abs = abs(sy)
            w_cur = w_base + (w_top - w_base) * min(1.0, max(0.0, sz))
            y = math.copysign(s_abs * w_cur, sy) if sy != 0.0 else 0.0
            z = z_base + (z_top - z_base) * min(1.03, sz)
            g_rings[i, j] = [x, y, z]
    v_gl, f_gl, uv_gl = _loft_closed_rings(g_rings, np.linspace(0.0, 1.0, len(gxs)), cap_rear=True, cap_front=True)
    glass_mb.add_mesh(v_gl, f_gl, uv_gl)

    # 3) Painted crowned metallic roof panel + roof cantrails + sculpted A/C pillars (paint_mb)
    rx0, rx1 = float(c_x1), float(a_x1)
    rxs = np.linspace(rx0 - 0.05, rx1 + 0.05, 12)
    r_prof_half = [(0.00, 1.0), (0.50, 0.92), (0.92, 0.65), (1.02, 0.20), (0.94, 0.0), (0.00, 0.0)]
    r_prof = list(r_prof_half) + [(-sy, sz) for sy, sz in reversed(r_prof_half[1:-1])]
    r_rings = np.zeros((len(rxs), len(r_prof), 3), dtype=np.float64)
    for i, x in enumerate(rxs):
        z_top = float(f_gz(np.clip(x, gx_k[0], gx_k[-1]))) + 0.012
        w_r = float(f_gw(np.clip(x, gx_k[0], gx_k[-1]))) * 1.02
        for j, (sy, sz) in enumerate(r_prof):
            r_rings[i, j] = [x, sy * w_r, z_top - 0.055 * (1.0 - sz)]
    v_rf, f_rf, uv_rf = _loft_closed_rings(r_rings, np.linspace(0.0, 1.0, len(rxs)), cap_rear=True, cap_front=True)
    paint_mb.add_mesh(v_rf, f_rf, uv_rf)

    # Sculpted A-pillars (painted), C/D-pillars (painted), and dark B-pillars (trim) on both flanks
    for side in (-1.0, 1.0):
        # A-pillar sweeping along curved windshield edge
        a_pts = []
        for t in np.linspace(0.0, 1.0, 5):
            xa = a_x0 + t * (a_x1 - a_x0)
            za = float(f_zblt(xa)) * (1.0 - t) + float(f_gz(xa)) * t
            wa = float(f_wblt(xa)) * 0.90 * (1.0 - t) + float(f_gw(xa)) * 0.99 * t
            a_pts.append([xa, side * wa, za])
        paint_mb.add_tube(np.asarray(a_pts), np.linspace(0.036, 0.030, 5), n_seg=6, cap_start=True, cap_end=True)

        # C-pillar / D-pillar sweeping along rear window
        c_pts = []
        for t in np.linspace(0.0, 1.0, 5):
            xc = c_x0 + t * (c_x1 - c_x0)
            zc = float(f_zblt(xc)) * (1.0 - t) + float(f_gz(xc)) * t
            wc = float(f_wblt(xc)) * 0.90 * (1.0 - t) + float(f_gw(xc)) * 0.99 * t
            c_pts.append([xc, side * wc, zc])
        c_rad = 0.056 if bt == "suv" else 0.048
        paint_mb.add_tube(np.asarray(c_pts), np.linspace(c_rad * 1.15, c_rad * 0.85, 5), n_seg=6, cap_start=True, cap_end=True)

        # Flush dark B-pillar dividing front/rear side glass
        zb_b = float(f_zblt(b_x)) - 0.02
        zt_b = float(f_gz(b_x)) - 0.01
        wb_b = float(f_wblt(b_x)) * 0.90
        wt_b = float(f_gw(b_x)) * 0.99
        b_pts = np.array([[b_x, side * wb_b, zb_b], [b_x, side * wt_b, zt_b]], dtype=np.float64)
        trim_mb.add_tube(b_pts, np.array([0.040, 0.036]), n_seg=6, cap_start=True, cap_end=True)

        # Aerodynamic teardrop side mirror (stalk in trim + sculpted housing in paint)
        mx = a_x0 - 0.08
        mz = float(f_zblt(mx)) + 0.05
        my_base = side * (float(f_wblt(mx)) * 0.96)
        my_tip = side * (hy + 0.13)
        trim_mb.add_tube(
            np.array([[mx, my_base, mz - 0.02], [mx - 0.02, my_base + side * 0.08, mz + 0.02]]),
            np.array([0.022, 0.016]),
            n_seg=6,
            cap_start=True,
            cap_end=True,
        )
        # Sculpted mirror cap
        paint_mb.add_tube(
            np.array([[mx + 0.04, my_base + side * 0.06, mz + 0.02], [mx - 0.05, my_tip, mz + 0.035]]),
            np.array([0.042, 0.034]),
            n_seg=8,
            cap_start=True,
            cap_end=True,
        )

    # 4) Front grille, lower air intake, rocker trim, rear diffuser, wheel-well liners & exhausts (trim_mb)
    nose_z_mid = 0.5 * (float(f_zbot(hx * 0.96)) + float(f_zblt(hx * 0.96)))
    trim_mb.add_box((hx * 0.985, 0.0, nose_z_mid + 0.04), (0.035, hy * 0.44, 0.10))       # upper radiator grille
    trim_mb.add_box((hx * 0.980, 0.0, float(f_zbot(hx * 0.96)) + 0.07), (0.04, hy * 0.54, 0.055))  # lower air intake
    trim_mb.add_box((-hx * 0.980, 0.0, float(f_zbot(-hx * 0.96)) + 0.075), (0.045, hy * 0.62, 0.075))  # rear diffuser
    for side in (-1.0, 1.0):
        # Black lower rocker skirt between wheel arches
        trim_mb.add_box((0.0, side * (hy * 0.935), float(f_zbot(0.0)) + 0.045), (wb_f - arch_r - 0.02, 0.035, 0.045))
        # Subtle door handles
        trim_mb.add_box((0.05, side * (hy * 1.005), float(f_zblt(0.05)) - 0.12), (0.075, 0.018, 0.018))
        trim_mb.add_box((-0.68, side * (hy * 1.005), float(f_zblt(-0.68)) - 0.12), (0.075, 0.018, 0.018))
        # Dual circular exhaust tips under rear diffuser
        trim_mb.add_tube(
            np.array([[-hx * 0.92, side * hy * 0.44, float(f_zbot(-hx * 0.95)) + 0.06],
                      [-hx * 1.005, side * hy * 0.44, float(f_zbot(-hx * 0.95)) + 0.06]]),
            np.array([0.036, 0.036]),
            n_seg=8,
            cap_start=True,
            cap_end=True,
        )

    # Recessed wheelhouse inner liners + 4 sculpted rubber tires & 5-spoke alloy rims
    wt_y = hy - wheel_w * 0.52
    for wx in (wb_f, wb_r):
        for side in (-1.0, 1.0):
            wy = side * wt_y
            # Dark inner wheelhouse drum behind wheel so no hollow gap is ever visible
            in_y0 = side * (hy - wheel_w - 0.14)
            in_y1 = side * (hy - wheel_w * 0.18)
            trim_mb.add_tube(
                np.array([[wx, in_y0, wheel_r], [wx, in_y1, wheel_r]]),
                np.array([arch_r * 0.95, arch_r * 0.95]),
                n_seg=14,
                cap_start=True,
                cap_end=False,
            )
            _add_car_wheel_and_rim(tires_mb, rims_mb, trim_mb, wx, wy, wheel_r, wheel_w)

    # 5) Sculpted swept-back wrap-around LED headlights, crimson LED taillights & EU license plates
    hl_x = hx * 0.925
    hl_z = float(f_zblt(hl_x)) - 0.085
    tl_x = -hx * 0.935
    tl_z = float(f_zblt(tl_x)) - 0.105
    for side in (-1.0, 1.0):
        # Swept-back wrap-around LED headlight tucked cleanly into front fender corner
        hl_rot = _rot_z(side * -0.28)
        l_front_mb.add_box((hl_x, side * hy * 0.62, hl_z), (0.095, hy * 0.18, 0.044), rot=hl_rot)
        # Crimson wrap-around LED taillight tucked cleanly into rear fender corner
        tl_rot = _rot_z(side * 0.22)
        l_rear_mb.add_box((tl_x, side * hy * 0.63, tl_z), (0.085, hy * 0.19, 0.048), rot=tl_rot)

    # Crisp European license plates centered on front & rear bumpers
    plates_mb.add_box((hx * 0.996, 0.0, float(f_zbot(hx * 0.97)) + 0.16), (0.015, 0.255, 0.056))
    plates_mb.add_box((-hx * 0.996, 0.0, float(f_zbot(-hx * 0.97)) + 0.25), (0.015, 0.255, 0.056))

    parts = {
        "paint": paint_mb,
        "glass": glass_mb,
        "trim": trim_mb,
        "tires": tires_mb,
        "rims": rims_mb,
        "lights_front": l_front_mb,
        "lights_rear": l_rear_mb,
        "plates": plates_mb,
    }
    return {k: mb.write(out_dir / f"car_{bt}_{k}.obj") for k, mb in parts.items() if not mb.is_empty()}


def _add_botanical_sprig(
    mb: _MeshBuilder,
    center: np.ndarray,
    radius: float,
    rng: np.random.Generator,
    n_fronds: int = 7,
) -> None:
    """Place a dense 3D rosette of multi-angled jagged botanical leaf-cluster fronds around a twig node."""
    for k in range(n_fronds):
        az = (k / float(n_fronds)) * 2.0 * math.pi + float(rng.uniform(-0.35, 0.35))
        el = float(rng.uniform(-0.35, 0.65))
        ca, sa = math.cos(az), math.sin(az)
        ce, se = math.cos(el), math.sin(el)
        fwd = np.array([ca * ce, sa * ce, se], dtype=np.float64)
        world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        side = np.cross(fwd, world_up)
        slen = float(np.linalg.norm(side))
        side = side / slen if slen > 1e-6 else np.array([1.0, 0.0, 0.0])
        up = np.cross(side, fwd)

        # Roll each leaf frond randomly around its stem axis so foliage catches varied sunlight
        roll = float(rng.uniform(-0.65, 0.65))
        cr, sr = math.cos(roll), math.sin(roll)
        side_r = cr * side + sr * up
        up_r = -sr * side + cr * up

        flen = radius * float(rng.uniform(0.78, 1.24))
        fwid = flen * float(rng.uniform(0.56, 0.78))
        orig = center + fwd * float(rng.uniform(-0.18, 0.14) * radius)
        uv_off = (float(rng.uniform(0.0, 0.35)), float(rng.uniform(0.0, 0.35)))
        mb.add_leaf_frond(orig, fwd, side_r, up_r, flen, fwid, camber=float(rng.uniform(0.10, 0.22)), uv_offset=uv_off)


def generate_tree_mesh_set(out_dir: Path, variant: int = 0) -> dict[str, Path]:
    """Generate a botanical multi-branch tree mesh set (tapered trunk/limbs + jagged 3-tone leafy canopy)."""
    v_idx = int(variant) % len(CANONICAL_TREE_DIMS)
    crown_r, total_h = CANONICAL_TREE_DIMS[v_idx]
    rng = np.random.default_rng(1200 + v_idx * 137)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    bark_mb = _MeshBuilder()
    deep_mb = _MeshBuilder()
    mid_mb = _MeshBuilder()
    sun_mb = _MeshBuilder()

    trunk_r = crown_r * (0.105 if v_idx != 2 else 0.088)
    fork_z = total_h * (0.37 if v_idx == 0 else (0.41 if v_idx == 1 else 0.44))

    # 1) Root flare + organically curved tapering main trunk
    lean_x = float(rng.uniform(-0.12, 0.12))
    lean_y = float(rng.uniform(-0.12, 0.12))
    trunk_pts = np.array(
        [
            [0.0, 0.0, -0.14],
            [lean_x * 0.10, lean_y * 0.10, 0.12],
            [lean_x * 0.28, lean_y * 0.28, fork_z * 0.35],
            [lean_x * 0.65, lean_y * 0.65, fork_z * 0.72],
            [lean_x, lean_y, fork_z],
        ],
        dtype=np.float64,
    )
    trunk_rads = np.array([trunk_r * 1.48, trunk_r * 1.18, trunk_r * 0.96, trunk_r * 0.84, trunk_r * 0.72])
    bark_mb.add_tube(trunk_pts, trunk_rads, n_seg=9, cap_start=False, cap_end=True, uv_v_scale=0.85, flute_amp=0.14)

    # 2) Forked primary boughs + secondary branches reaching into the irregular crown
    n_boughs = 5 if v_idx != 2 else 4
    fork_origin = trunk_pts[-1]
    foliage_nodes: list[tuple[np.ndarray, float]] = []

    # Central leader stem continuing upward through crown with upper dome branches
    leader_top = fork_origin + np.array([float(rng.uniform(-0.12, 0.12)), float(rng.uniform(-0.12, 0.12)), (total_h - fork_z) * 0.68])
    leader_mid = 0.5 * (fork_origin + leader_top) + np.array([float(rng.uniform(-0.10, 0.10)), float(rng.uniform(-0.10, 0.10)), 0.06])
    bark_mb.add_tube(
        np.array([fork_origin, leader_mid, leader_top]),
        np.array([trunk_r * 0.58, trunk_r * 0.34, trunk_r * 0.11]),
        n_seg=7,
        uv_v_scale=0.9,
    )
    foliage_nodes.append((leader_top + np.array([0.0, 0.0, 0.12]), crown_r * 0.22))
    foliage_nodes.append((leader_mid + np.array([0.0, 0.0, 0.22]), crown_r * 0.21))

    # 3 upper-crown ascending sub-boughs off central leader so crown forms a full, natural dome inside r0
    for ui in range(3):
        u_az = (ui / 3.0) * 2.0 * math.pi + 0.55 + float(rng.uniform(-0.22, 0.22))
        u_sp = crown_r * float(rng.uniform(0.22, 0.36))
        up0 = leader_mid + np.array([0.0, 0.0, float(rng.uniform(0.0, 0.18))])
        up1 = up0 + np.array([math.cos(u_az) * u_sp, math.sin(u_az) * u_sp, (total_h - fork_z) * float(rng.uniform(0.26, 0.38))])
        bark_mb.add_tube(np.array([up0, up1]), np.array([trunk_r * 0.28, trunk_r * 0.10]), n_seg=5, uv_v_scale=1.0)
        foliage_nodes.append((up1, crown_r * 0.21))
        foliage_nodes.append((0.5 * (up0 + up1) + np.array([0.0, 0.0, 0.14]), crown_r * 0.20))

    for bi in range(n_boughs):
        az = (bi / float(n_boughs)) * 2.0 * math.pi + float(rng.uniform(-0.24, 0.24))
        spread = crown_r * float(rng.uniform(0.36, 0.50))
        rise = (total_h - fork_z) * float(rng.uniform(0.42, 0.64))
        z_start_off = float(rng.uniform(-0.20, 0.14))
        p0 = fork_origin + np.array([0.0, 0.0, z_start_off])
        dir_xy = np.array([math.cos(az), math.sin(az), 0.0])
        p1 = p0 + dir_xy * (spread * 0.44) + np.array([0.0, 0.0, rise * 0.52])
        p2 = p0 + dir_xy * spread + np.array([0.0, 0.0, rise])
        b_rad = trunk_r * float(rng.uniform(0.42, 0.54))
        bark_mb.add_tube(np.array([p0, p1, p2]), np.array([b_rad, b_rad * 0.62, b_rad * 0.24]), n_seg=7, uv_v_scale=1.0)

        # Anchor dense foliage sub-crown at primary bough tip
        foliage_nodes.append((p2, crown_r * float(rng.uniform(0.19, 0.24))))

        # Fork 3 secondary branches from each primary bough for genuine botanical silhouette breakup
        for si in range(3):
            t_fork = 0.44 + 0.24 * si
            sp0 = p0 * (1.0 - t_fork) + p2 * t_fork + np.array([0.0, 0.0, 0.06 * math.sin(t_fork * math.pi)])
            s_az = az + (si - 1) * float(rng.uniform(0.50, 0.80))
            s_len = crown_r * float(rng.uniform(0.20, 0.34))
            s_dz = float(rng.uniform(0.28, 0.72))
            sp1 = sp0 + np.array([math.cos(s_az) * s_len * 0.55, math.sin(s_az) * s_len * 0.55, s_dz * 0.60])
            sp2 = sp0 + np.array([math.cos(s_az) * s_len, math.sin(s_az) * s_len, s_dz])
            # Keep outer secondary twig tips well inside canonical crown_r envelope
            xy_r = float(math.hypot(sp2[0], sp2[1]))
            if xy_r > crown_r * 0.68:
                scale_xy = (crown_r * 0.68) / xy_r
                sp2[0] *= scale_xy
                sp2[1] *= scale_xy
                sp1 = 0.5 * (sp0 + sp2) + np.array([0.0, 0.0, 0.05])
            bark_mb.add_tube(
                np.array([sp0, sp1, sp2]),
                np.array([b_rad * 0.40, b_rad * 0.22, b_rad * 0.10]),
                n_seg=5,
                uv_v_scale=1.1,
            )
            foliage_nodes.append((sp2, crown_r * float(rng.uniform(0.18, 0.23))))
            foliage_nodes.append((0.62 * sp2 + 0.38 * sp1, crown_r * float(rng.uniform(0.16, 0.21))))

    # 3) Populate fine-scale jagged botanical leaf-cluster sprigs stratified into deep/mid/sunlight tones
    # Keep twig centers bounded so outer leaf tips match LiDAR crown_r (p95 <= 0.85*r0, max <= 1.04*r0)
    sun_vec = np.array([0.55, 0.42, 0.72], dtype=np.float64)
    crown_center = np.array([lean_x, lean_y, fork_z + (total_h - fork_z) * 0.50])
    max_tuft_r = crown_r * 0.68
    max_tuft_z = total_h * 0.90

    for node_pt, sprig_r in foliage_nodes:
        n_tufts = 4 if sprig_r > crown_r * 0.20 else 3
        for _ in range(n_tufts):
            jitter = rng.normal(0.0, sprig_r * 0.32, size=3)
            pt = node_pt + jitter
            r_xy = float(math.hypot(pt[0], pt[1]))
            if r_xy > max_tuft_r:
                pt[0] *= max_tuft_r / r_xy
                pt[1] *= max_tuft_r / r_xy
            pt[2] = float(np.clip(pt[2], fork_z * 0.94, max_tuft_z))
            rel = pt - crown_center
            sun_score = float(np.dot(rel, sun_vec)) / max(crown_r, 0.5)
            height_t = (pt[2] - fork_z) / max(total_h - fork_z, 0.5)
            if height_t > 0.62 or (height_t > 0.36 and sun_score > 0.20):
                target = sun_mb
                nf = 8
            elif height_t < 0.28 or sun_score < -0.18:
                target = deep_mb
                nf = 8
            else:
                target = mid_mb
                nf = 9
            _add_botanical_sprig(target, pt, sprig_r * float(rng.uniform(0.64, 0.86)), rng, n_fronds=nf)

    out: dict[str, Path] = {}
    for key, mb in [("bark", bark_mb), ("foliage_deep", deep_mb), ("foliage_mid", mid_mb), ("foliage_sun", sun_mb)]:
        if not mb.is_empty():
            out[key] = mb.write(out_dir / f"tree_v{v_idx}_{key}.obj")
    return out


def generate_hedge_mesh_set(out_dir: Path, variant: int = 0) -> dict[str, Path]:
    """Generate an organic jagged leafy bush/hedge mesh set (NO smooth spheres)."""
    v_idx = int(variant) % 3
    rng = np.random.default_rng(2200 + v_idx * 91)
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    deep_mb = _MeshBuilder()
    mid_mb = _MeshBuilder()
    sun_mb = _MeshBuilder()

    # Build an irregular ruffled botanical shrub staying cleanly inside canonical (1.0, 1.0, 1.0) envelope
    n_clusters = 28
    for _ in range(n_clusters):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        rad = math.sqrt(rng.uniform(0.04, 0.40))
        zh = float(rng.uniform(0.16, 0.78))
        # Taper slightly inward near top so silhouette feels like trimmed yet ragged privet
        taper = 1.0 - 0.22 * (zh ** 1.4)
        px = math.cos(ang) * rad * taper
        py = math.sin(ang) * rad * taper
        pt = np.array([px, py, zh], dtype=np.float64)
        sprig_r = float(rng.uniform(0.20, 0.30))
        if zh > 0.60:
            _add_botanical_sprig(sun_mb, pt, sprig_r, rng, n_fronds=5)
        elif zh < 0.34 or rad < 0.30:
            _add_botanical_sprig(deep_mb, pt, sprig_r * 1.02, rng, n_fronds=5)
        else:
            _add_botanical_sprig(mid_mb, pt, sprig_r, rng, n_fronds=6)

    out: dict[str, Path] = {}
    for key, mb in [("foliage_deep", deep_mb), ("foliage_mid", mid_mb), ("foliage_sun", sun_mb)]:
        if not mb.is_empty():
            out[key] = mb.write(out_dir / f"hedge_v{v_idx}_{key}.obj")
    return out


def _point_in_car_obb(x: float, y: float, car: CarSpec, pad_x: float, pad_y: float) -> bool:
    dx = x - car.pos[0]
    dy = y - car.pos[1]
    ca, sa = math.cos(-car.yaw), math.sin(-car.yaw)
    lx = dx * ca - dy * sa
    ly = dx * sa + dy * ca
    return abs(lx) < (car.half[0] + pad_x) and abs(ly) < (car.half[1] + pad_y)


def filter_vegetation_against_cars(
    trees: list[TreeSpec],
    hedges: list[HedgeSpec],
    cars: list[CarSpec],
    bounds: tuple[float, float, float, float],
) -> tuple[list[TreeSpec], list[HedgeSpec]]:
    """Prevent tree trunks and bushes from overlapping parked vehicle OBBs."""
    if not cars:
        return list(trees), list(hedges)

    y_mid = 0.5 * (bounds[2] + bounds[3])
    clean_hedges = [
        hg
        for hg in hedges
        if not any(_point_in_car_obb(hg.pos[0], hg.pos[1], car, 0.55, 0.55) for car in cars)
    ]

    clean_trees: list[TreeSpec] = []
    for tr in trees:
        tx, ty, tz = tr.pos
        hit = next((car for car in cars if _point_in_car_obb(tx, ty, car, 0.80, 0.80)), None)
        if hit is None:
            clean_trees.append(tr)
            continue
        # Push trunk horizontally outward away from road centerline to clear the vehicle OBB.
        out_y = 1.0 if ty >= y_mid else -1.0
        placed = False
        for step in (0.6, 1.2, 1.8, 2.4):
            cand_y = ty + out_y * step
            if not any(_point_in_car_obb(tx, cand_y, car, 0.85, 0.85) for car in cars):
                clean_trees.append(
                    TreeSpec(
                        pos=(round(tx, 2), round(cand_y, 2), tz),
                        h=tr.h,
                        crown_r=tr.crown_r,
                        trunk_r=tr.trunk_r,
                        seed=tr.seed,
                        species=tr.species,
                    )
                )
                placed = True
                break
        if not placed:
            continue
    return clean_trees, clean_hedges


def _push_hedges_from_fences(hedges: list[HedgeSpec], fences: list[FenceSpec]) -> list[HedgeSpec]:
    """Keep hedge foliage cleanly behind brick garden wall planes so leaves do not poke through brickwork."""
    if not hedges or not fences:
        return list(hedges)
    out: list[HedgeSpec] = []
    for hg in hedges:
        hx_p, hy_p, gz = hg.pos
        for fc in fences:
            ca, sa = math.cos(-fc.yaw), math.sin(-fc.yaw)
            dx, dy = hx_p - fc.pos[0], hy_p - fc.pos[1]
            lu = dx * ca - dy * sa
            lv = dx * sa + dy * ca
            min_clear = fc.hy + max(hg.rx, hg.ry) * 0.62 + 0.16
            if abs(lu) <= fc.hx + 0.35 and abs(lv) < min_clear:
                push = (min_clear - abs(lv)) * (1.0 if lv >= 0.0 else -1.0)
                # Rotate lateral push back into world XY.
                wx_p, wy_p = -math.sin(fc.yaw) * push, math.cos(fc.yaw) * push
                hx_p += wx_p
                hy_p += wy_p
        out.append(HedgeSpec(pos=(round(hx_p, 2), round(hy_p, 2), gz), rx=hg.rx, ry=hg.ry, h=hg.h, yaw=hg.yaw, seed=hg.seed))
    return out


def _add_hedgerow_mound_core(
    mb: _MeshBuilder,
    bx: float,
    by: float,
    bgz: float,
    crx: float,
    cry: float,
    ch: float,
    rng: np.random.Generator,
) -> None:
    """Add a recessed, ground-hugging low dome shadow core buried inside dense foliage (never exposed cylinder)."""
    n_sides = 7
    z_bot = bgz - 0.10
    z_mid = bgz + ch * 0.34
    z_top = bgz + ch * 0.58
    ring_bot, ring_mid, ring_top = [], [], []
    for k in range(n_sides):
        th = (k / float(n_sides)) * 2.0 * math.pi + float(rng.uniform(-0.16, 0.16))
        jit = float(rng.uniform(0.80, 1.02))
        ca, sa = math.cos(th), math.sin(th)
        ring_bot.append([bx + ca * crx * 0.54 * jit, by + sa * cry * 0.54 * jit, z_bot])
        ring_mid.append([bx + ca * crx * 0.48 * jit, by + sa * cry * 0.48 * jit, z_mid + float(rng.uniform(-0.04, 0.04))])
        ring_top.append([bx + ca * crx * 0.24 * jit, by + sa * cry * 0.24 * jit, z_top + float(rng.uniform(-0.05, 0.05))])

    for k in range(n_sides):
        nk = (k + 1) % n_sides
        mb.add_quad_flat(ring_bot[k], ring_bot[nk], ring_mid[nk], ring_mid[k])
        mb.add_quad_flat(ring_mid[k], ring_mid[nk], ring_top[nk], ring_top[k])


def _build_continuous_hedgerow_meshes(hedges: list[HedgeSpec], out_dir: Path) -> tuple[dict[str, Path], list[str]]:
    """Convert roadside HedgeSpec clusters into ground-hugging undulating continuous botanical hedgerow meshes."""
    if not hedges:
        return {}, []
    rng = np.random.default_rng(31415)
    deep_mb = _MeshBuilder()
    mid_mb = _MeshBuilder()
    sun_mb = _MeshBuilder()

    coords = np.array([[h.pos[0], h.pos[1]] for h in hedges], dtype=np.float64)
    n = len(hedges)

    # Collect node stations + interpolated bridge stations between neighboring cells (<= 2.45m) for continuous ribbons.
    stations: list[tuple[np.ndarray, float, float, float]] = []
    for i, hg in enumerate(hedges):
        cx, cy, gz = hg.pos
        rx, ry, hh = max(0.42, float(hg.rx)), max(0.42, float(hg.ry)), max(0.55, float(hg.h))
        undul = 1.0 + 0.10 * math.sin(0.65 * cx + 0.55 * cy)
        stations.append((np.array([cx, cy, gz], dtype=np.float64), rx, ry, hh * undul))

        dists = np.linalg.norm(coords - coords[i], axis=1)
        nbrs = sorted(
            (j for j in range(n) if j > i and 0.35 < dists[j] <= 2.45),
            key=lambda j: float(dists[j]),
        )
        for j in nbrs[:3]:
            hb = hedges[j]
            dist = float(dists[j])
            n_bridge = max(1, int(round(dist / 0.85)) - 1)
            for bi in range(1, n_bridge + 1):
                t = bi / float(n_bridge + 1)
                mx = cx * (1.0 - t) + hb.pos[0] * t
                my = cy * (1.0 - t) + hb.pos[1] * t
                mgz = gz * (1.0 - t) + hb.pos[2] * t
                mrx = rx * (1.0 - t) + max(0.42, float(hb.rx)) * t
                mry = ry * (1.0 - t) + max(0.42, float(hb.ry)) * t
                mhh = (hh * (1.0 - t) + max(0.55, float(hb.h)) * t) * (0.94 + 0.08 * math.sin(0.65 * mx + 0.55 * my))
                stations.append((np.array([mx, my, mgz], dtype=np.float64), mrx, mry, mhh))

    for base_pt, crx, cry, ch in stations:
        bx, by, bgz = base_pt
        _add_hedgerow_mound_core(deep_mb, bx, by, bgz, crx, cry, ch, rng)

        sprig_r = float(np.clip(0.32 * min(crx, cry) + 0.14, 0.26, 0.40))
        # 1) Ground-hugging basal foliage skirt (zf 0.07..0.32) completely blankets the ground line.
        for s in range(6):
            th = (s / 6.0) * 2.0 * math.pi + float(rng.uniform(-0.32, 0.32))
            zf = float(rng.uniform(0.07, 0.30))
            rad_f = float(rng.uniform(0.44, 0.72))
            pt = np.array([bx + math.cos(th) * crx * rad_f, by + math.sin(th) * cry * rad_f, bgz + ch * zf])
            _add_botanical_sprig(deep_mb if zf < 0.18 else mid_mb, pt, sprig_r * 1.02, rng, n_fronds=6)
        # 2) Lush billowing mid-flank privet foliage (zf 0.30..0.68).
        for s in range(6):
            th = (s / 6.0) * 2.0 * math.pi + 0.52 + float(rng.uniform(-0.32, 0.32))
            zf = float(rng.uniform(0.32, 0.66))
            rad_f = float(rng.uniform(0.30, 0.60)) * (1.0 - 0.18 * zf)
            pt = np.array([bx + math.cos(th) * crx * rad_f, by + math.sin(th) * cry * rad_f, bgz + ch * zf])
            _add_botanical_sprig(mid_mb, pt, sprig_r, rng, n_fronds=6)
        # 3) Sunlit undulating upper crest tufts (zf 0.62..0.84).
        for _ in range(4):
            th = float(rng.uniform(0.0, 2.0 * math.pi))
            rad_f = float(rng.uniform(0.0, 0.42))
            pt = np.array([bx + math.cos(th) * crx * rad_f, by + math.sin(th) * cry * rad_f, bgz + ch * float(rng.uniform(0.62, 0.84))])
            _add_botanical_sprig(sun_mb, pt, sprig_r * 0.90, rng, n_fronds=5)

    mesh_files: dict[str, Path] = {}
    body_xml: list[str] = []
    for key, mat, mb in [
        ("hedges_deep", "mat_foliage_deep", deep_mb),
        ("hedges_mid", "mat_hedge_leaf", mid_mb),
        ("hedges_sun", "mat_foliage_sun", sun_mb),
    ]:
        if not mb.is_empty():
            mesh_files[key] = mb.write(out_dir / f"{key}.obj")
            body_xml.append(f'<geom name="vis_{key}" type="mesh" mesh="m_{key}" material="{mat}" contype="0" conaffinity="0"/>')
    return mesh_files, body_xml


def _detect_intersection_crosswalks(
    blueprint: SceneBlueprint,
    cls_grid: np.ndarray | None,
    g_res: float,
) -> list[tuple[float, float, float, float, float]]:
    """Detect real road intersections from road-mask width expansion and return approach crosswalk poses."""
    pts = blueprint.path
    if cls_grid is None or len(pts) < 6 or g_res <= 0.0:
        return []

    x0_b, x1_b, y0_b, y1_b = blueprint.bounds
    nx, ny = cls_grid.shape
    widths: list[float] = []
    yaws: list[float] = []

    for idx, (px, py, _) in enumerate(pts):
        p_prev = pts[max(0, idx - 1)]
        p_next = pts[min(len(pts) - 1, idx + 1)]
        yaw = math.atan2(p_next[1] - p_prev[1], p_next[0] - p_prev[0])
        yaws.append(yaw)
        nx_v, ny_v = -math.sin(yaw), math.cos(yaw)
        span = 0.0
        for sign in (-1.0, 1.0):
            miss = 0
            reach = 0.0
            for step in range(1, 44):
                d = step * g_res
                qx = px + sign * nx_v * d
                qy = py + sign * ny_v * d
                gi = int(round((qx - x0_b) / g_res))
                gj = int(round((qy - y0_b) / g_res))
                if not (0 <= gi < nx and 0 <= gj < ny):
                    break
                if cls_grid[gi, gj] == 0:
                    reach = d
                    miss = 0
                else:
                    miss += 1
                    if miss >= 2:
                        break
            span += reach
        widths.append(span)

    w_arr = np.asarray(widths, dtype=np.float64)
    w_med = float(np.median(w_arr))
    if w_med < 2.5:
        return []
    is_inter = w_arr >= max(10.5, 1.75 * w_med)
    if not np.any(is_inter):
        return []

    crosswalks: list[tuple[float, float, float, float, float]] = []
    n_p = len(pts)
    i = 0
    while i < n_p:
        if not is_inter[i]:
            i += 1
            continue
        start = i
        while i < n_p and is_inter[i]:
            i += 1
        end = i - 1
        # Place crosswalk on the straight road approach just outside each intersection flare.
        for edge_idx, step_dir in ((start, -1), (end, 1)):
            target_idx = edge_idx
            accum = 0.0
            while 0 <= target_idx + step_dir < n_p and accum < 3.4:
                nxt_idx = target_idx + step_dir
                accum += math.hypot(pts[nxt_idx][0] - pts[target_idx][0], pts[nxt_idx][1] - pts[target_idx][1])
                target_idx = nxt_idx
            if is_inter[target_idx] or accum < 1.8:
                continue
            cx, cy, cz = pts[target_idx]
            if not (x0_b + 4.0 <= cx <= x1_b - 4.0 and y0_b + 4.0 <= cy <= y1_b - 4.0):
                continue
            if any(math.hypot(cx - ox, cy - oy) < 8.0 for ox, oy, _, _, _ in crosswalks):
                continue
            half_w = float(np.clip(0.40 * w_med, 1.6, 2.35))
            crosswalks.append((cx, cy, cz, yaws[target_idx], half_w))
    return crosswalks


def _build_street_furniture_meshes(
    blueprint: SceneBlueprint,
    out_dir: Path,
    *,
    cls_grid: np.ndarray | None = None,
    g_res: float = 0.5,
) -> tuple[dict[str, Path], list[str]]:
    """Build beveled curbs, intersection crosswalks, lane markings, oriented brick fences, and streetlamps."""
    curb_mb = _MeshBuilder()
    mark_mb = _MeshBuilder()
    fence_mb = _MeshBuilder()
    coping_mb = _MeshBuilder()
    lamp_metal_mb = _MeshBuilder()
    lamp_glow_mb = _MeshBuilder()

    # 1) Beveled granite/concrete curbstones (chamfered top profile instead of raw sharp boxes)
    for cb in blueprint.curbs:
        cx, cy, cz = cb.pos
        hl = max(0.25, float(cb.hl))
        ca, sa = math.cos(cb.yaw), math.sin(cb.yaw)

        def cpt(
            u: float,
            v: float,
            z: float,
            _cx: float = cx,
            _cy: float = cy,
            _cz: float = cz,
            _ca: float = ca,
            _sa: float = sa,
        ) -> list[float]:
            return [_cx + u * _ca - v * _sa, _cy + u * _sa + v * _ca, _cz + z]

        # Chamfered trapezoid curb cross-section (v in [-0.11, +0.11], z in [-0.12, +0.085])
        z0, z1, z2 = -0.12, 0.045, 0.085
        v_out, v_in, v_ch = 0.11, -0.11, 0.075
        u_len = 2.0 * hl
        # Top flat
        curb_mb.add_quad_flat(cpt(-hl, -v_ch, z2), cpt(hl, -v_ch, z2), cpt(hl, v_ch, z2), cpt(-hl, v_ch, z2), (0, 0), (u_len, 0), (u_len, 0.2), (0, 0.2))
        # Left & right 45-deg beveled chamfers
        curb_mb.add_quad_flat(cpt(-hl, v_ch, z2), cpt(hl, v_ch, z2), cpt(hl, v_out, z1), cpt(-hl, v_out, z1), (0, 0), (u_len, 0), (u_len, 0.1), (0, 0.1))
        curb_mb.add_quad_flat(cpt(hl, -v_ch, z2), cpt(-hl, -v_ch, z2), cpt(-hl, v_in, z1), cpt(hl, v_in, z1), (0, 0), (u_len, 0), (u_len, 0.1), (0, 0.1))
        # Vertical curb faces sinking cleanly below asphalt
        curb_mb.add_quad_flat(cpt(-hl, v_out, z1), cpt(hl, v_out, z1), cpt(hl, v_out, z0), cpt(-hl, v_out, z0), (0, 0), (u_len, 0), (u_len, 0.25), (0, 0.25))
        curb_mb.add_quad_flat(cpt(hl, v_in, z1), cpt(-hl, v_in, z1), cpt(-hl, v_in, z0), cpt(hl, v_in, z0), (0, 0), (u_len, 0), (u_len, 0.25), (0, 0.25))

    # 2) Intersection-only European zebra crosswalks + dashed centerline markings (suppressed inside crosswalks)
    crosswalks = _detect_intersection_crosswalks(blueprint, cls_grid, g_res)
    for cw_x, cw_y, cw_z_g, cw_yaw, half_w in crosswalks:
        cw_z = cw_z_g + 0.024
        rot_cw = _rot_z(cw_yaw)
        n_half = max(2, int(round(half_w / 0.68)))
        for stripe_idx in range(-n_half, n_half + 1):
            off_lat = stripe_idx * 0.68
            if abs(off_lat) > half_w:
                continue
            sx = cw_x - off_lat * math.sin(cw_yaw)
            sy = cw_y + off_lat * math.cos(cw_yaw)
            mark_mb.add_box((sx, sy, cw_z), (1.35, 0.20, 0.008), rot=rot_cw, uv_scale=0.5)

    pts = blueprint.path
    for pi in range(0, len(pts) - 1, 2):
        p0, p1 = pts[pi], pts[pi + 1]
        seg_l = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        if 0.6 < seg_l < 5.0:
            mx, my, mz = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])
            if any(math.hypot(mx - cw_x, my - cw_y) < 2.6 for cw_x, cw_y, _, _, _ in crosswalks):
                continue
            yaw = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
            mark_mb.add_box((mx, my, mz + 0.022), (min(1.15, seg_l * 0.42), 0.075, 0.008), rot=_rot_z(yaw), uv_scale=0.5)

    # 3) Clean UV-mapped oriented brick garden walls + chamfered limestone coping caps
    for fc in blueprint.fences:
        cx, cy, gz = fc.pos
        hx, hy, h = float(fc.hx), float(fc.hy), float(fc.h)
        if max(hx, hy) < 0.45:
            continue
        rot_f = _rot_z(float(fc.yaw))
        fence_mb.add_box((cx, cy, gz + 0.5 * h - 0.12), (hx, hy, 0.5 * h + 0.12), rot=rot_f, uv_scale=0.52)
        coping_mb.add_box((cx, cy, gz + h + 0.045), (hx + 0.05, hy + 0.05, 0.045), rot=rot_f, uv_scale=0.4)

    # 4) Tapered galvanized streetlamps with curved gooseneck arms + cobra-head luminaires
    y_mid = 0.5 * (blueprint.bounds[2] + blueprint.bounds[3])
    for pl in blueprint.poles:
        cx, cy, _ = pl.pos
        gz = float(pl.gz)
        h = max(3.8, float(pl.half_h) * 2.0)
        arm_dir = -1.0 if cy >= y_mid else 1.0
        # Flanged base plinth + tapered pole shaft
        lamp_metal_mb.add_tube(
            np.array([[cx, cy, gz - 0.10], [cx, cy, gz + 0.55], [cx, cy, gz + h * 0.86]]),
            np.array([0.11, 0.085, 0.052]),
            n_seg=10,
            cap_start=False,
            cap_end=True,
        )
        # Smooth curved gooseneck arm reaching toward roadway
        arm_pts = []
        for t in np.linspace(0.0, 1.0, 6):
            ang = t * (0.52 * math.pi)
            ay = cy + arm_dir * (1.0 - math.cos(ang)) * 1.05
            az = gz + h * 0.86 + math.sin(ang) * 0.68
            arm_pts.append([cx, ay, az])
        lamp_metal_mb.add_tube(np.asarray(arm_pts), np.linspace(0.048, 0.032, 6), n_seg=8, cap_start=True, cap_end=True)
        # Cobra-head luminaire housing + warm glowing diffuser
        lx, ly, lz = arm_pts[-1][0], arm_pts[-1][1] + arm_dir * 0.14, arm_pts[-1][2]
        lamp_metal_mb.add_box((lx, ly, lz + 0.025), (0.14, 0.26, 0.045))
        lamp_glow_mb.add_box((lx, ly, lz - 0.022), (0.11, 0.21, 0.020))

    mesh_files: dict[str, Path] = {}
    body_xml: list[str] = []
    for key, mat, mb in [
        ("curbs", "mat_curb_stone", curb_mb),
        ("lane_markings", "mat_road_marking", mark_mb),
        ("fences_brick", "mat_brick_wall_uv", fence_mb),
        ("fences_coping", "mat_coping", coping_mb),
        ("streetlamps_metal", "mat_pole_metal", lamp_metal_mb),
        ("streetlamps_glow", "mat_lamp_glow", lamp_glow_mb),
    ]:
        if not mb.is_empty():
            mesh_files[key] = mb.write(out_dir / f"{key}.obj")
            body_xml.append(f'<geom name="vis_{key}" type="mesh" mesh="m_{key}" material="{mat}" contype="0" conaffinity="0"/>')
    return mesh_files, body_xml


def _emit_round2_legacy_car(idx: int, car: CarSpec) -> str:
    """Emit legacy Round 2 box-assembled car XML for side-by-side comparison."""
    px, py, _ = car.pos
    gz = car.gz
    hx, hy, hz = car.half
    h = 2.0 * hz
    q = " ".join(f"{x:.5f}" for x in car.quat)
    pmat = f"r2_car_{car.paint % 5}"
    is_suv = car.body_type == "suv"
    is_hatch = car.body_type == "hatch"

    wheel_r = min(0.34, h * 0.23)
    wheel_w = 0.11
    body_z0 = wheel_r * 0.58
    lower_h = h * (0.40 if is_suv else 0.36)
    lower_cz = body_z0 + 0.5 * lower_h
    cabin_h = h - body_z0 - lower_h
    cabin_cz = body_z0 + lower_h + 0.5 * cabin_h
    cabin_hx = hx * (0.60 if is_suv else (0.55 if is_hatch else 0.46))
    cabin_cx = -hx * (0.10 if is_suv else 0.08)
    cabin_hy = hy * 0.83
    wb_x = hx * 0.62
    wt_y = hy - wheel_w * 0.82

    geoms = [
        f'<geom type="box" pos="0 0 {body_z0 + 0.06:.3f}" size="{hx * 0.99:.3f} {hy * 0.95:.3f} 0.065" material="car_trim" contype="0" conaffinity="0"/>',
        f'<geom type="box" pos="0 0 {lower_cz:.3f}" size="{hx * 0.97:.3f} {hy * 0.94:.3f} {lower_h * 0.50:.3f}" material="{pmat}" contype="0" conaffinity="0"/>',
        f'<geom type="box" pos="{cabin_cx:.3f} 0 {cabin_cz:.3f}" size="{cabin_hx:.3f} {cabin_hy:.3f} {cabin_h * 0.46:.3f}" material="car_glass" contype="0" conaffinity="0"/>',
        f'<geom type="box" pos="{cabin_cx:.3f} 0 {body_z0 + lower_h + cabin_h - 0.03:.3f}" size="{cabin_hx * 0.98:.3f} {cabin_hy * 0.95:.3f} 0.04" material="{pmat}" contype="0" conaffinity="0"/>',
    ]
    for wx in (wb_x, -wb_x):
        for wy in (wt_y, -wt_y):
            geoms.append(f'<geom type="cylinder" pos="{wx:.3f} {wy:.3f} {wheel_r:.3f}" euler="1.5708 0 0" size="{wheel_r:.3f} {wheel_w:.3f}" material="car_tire" contype="0" conaffinity="0"/>')
            geoms.append(f'<geom type="cylinder" pos="{wx:.3f} {wy + (0.014 if wy > 0 else -0.014):.3f} {wheel_r:.3f}" euler="1.5708 0 0" size="{wheel_r * 0.60:.3f} {wheel_w:.3f}" material="car_alloy" contype="0" conaffinity="0"/>')
    return f'<body name="car_vis_{idx}" pos="{px:.3f} {py:.3f} {gz:.3f}" quat="{q}">' + "".join(geoms) + "</body>"


def _emit_round3_cars(
    cars: list[CarSpec],
    meshes_dir: Path,
) -> tuple[dict[str, Path], list[str], list[str]]:
    """Generate shared curved vehicle templates and instantiate each CarSpec matched 1:1 to its LiDAR OBB."""
    car_dir = meshes_dir / "vehicles"
    templates: dict[str, dict[str, Path]] = {}
    mesh_files: dict[str, Path] = {}
    mesh_asset_xml: list[str] = []
    body_xml: list[str] = []

    used_types = sorted({(c.body_type if c.body_type in CANONICAL_CAR_DIMS else "sedan") for c in cars})
    for bt in used_types:
        templates[bt] = generate_vehicle_mesh_set(bt, car_dir)
        for part, path in templates[bt].items():
            mesh_files[f"car_{bt}_{part}"] = path

    part_materials = {
        "glass": "car_glass",
        "trim": "car_trim",
        "tires": "car_tire",
        "rims": "car_alloy",
        "lights_front": "car_headlight",
        "lights_rear": "car_taillight",
        "plates": "car_plate",
    }

    # Quantize vehicle scale factors lightly (2cm steps) so similar cars share compiled <mesh> assets cleanly
    scale_cache: dict[tuple[str, str, float, float, float], str] = {}
    for idx, car in enumerate(cars):
        bt = car.body_type if car.body_type in CANONICAL_CAR_DIMS else "sedan"
        l0, w0, h0 = CANONICAL_CAR_DIMS[bt]
        sx = round(float(np.clip((2.0 * car.half[0]) / l0, 0.78, 1.24)), 2)
        sy = round(float(np.clip((2.0 * car.half[1]) / w0, 0.82, 1.18)), 2)
        sz = round(float(np.clip((2.0 * car.half[2]) / h0, 0.85, 1.08)), 2)
        pmat = f"r3_car_{car.paint % 7}"
        px, py, _ = car.pos
        gz = car.gz
        q = " ".join(f"{x:.5f}" for x in car.quat)

        geoms: list[str] = []
        for part, path in templates[bt].items():
            ckey = (bt, part, sx, sy, sz)
            if ckey not in scale_cache:
                mname = f"m_c_{bt}_{part}_{len(scale_cache)}"
                scale_cache[ckey] = mname
                mesh_asset_xml.append(
                    f'<mesh name="{mname}" file="{path.as_posix()}" scale="{sx:.3f} {sy:.3f} {sz:.3f}" inertia="shell"/>'
                )
            else:
                mname = scale_cache[ckey]
            mat = pmat if part == "paint" else part_materials[part]
            geoms.append(f'<geom name="vis_car_{idx}_{part}" type="mesh" mesh="{mname}" material="{mat}" contype="0" conaffinity="0"/>')
        body_xml.append(f'<body name="car_vis_{idx}" pos="{px:.3f} {py:.3f} {gz:.3f}" quat="{q}">' + "".join(geoms) + "</body>")

    return mesh_files, mesh_asset_xml, body_xml


def _emit_round3_trees(
    trees: list[TreeSpec],
    meshes_dir: Path,
) -> tuple[dict[str, Path], list[str], list[str]]:
    """Generate 3 botanical multi-branch tree variants and instantiate each TreeSpec with varied yaw & scale."""
    if not trees:
        return {}, [], []
    tree_dir = meshes_dir / "trees"
    variants: list[dict[str, Path]] = []
    mesh_files: dict[str, Path] = {}
    mesh_asset_xml: list[str] = []
    body_xml: list[str] = []

    for v in range(len(CANONICAL_TREE_DIMS)):
        tset = generate_tree_mesh_set(tree_dir, variant=v)
        variants.append(tset)
        for part, path in tset.items():
            mesh_files[f"tree_v{v}_{part}"] = path

    part_mats = {
        "bark": "mat_bark",
        "foliage_deep": "mat_foliage_deep",
        "foliage_mid": "mat_foliage_mid",
        "foliage_sun": "mat_foliage_sun",
    }
    scale_cache: dict[tuple[int, str, float, float], str] = {}

    for ti, tr in enumerate(trees):
        v = (tr.seed + ti) % len(CANONICAL_TREE_DIMS)
        r0, h0 = CANONICAL_TREE_DIMS[v]
        # Quantize scales to 0.10 steps so 55 trees reuse ~12 compiled <mesh> assets cleanly
        sxy = round(float(np.clip(tr.crown_r / r0, 0.55, 1.55)) * 10.0) / 10.0
        sz = round(float(np.clip(tr.h / h0, 0.55, 1.55)) * 10.0) / 10.0
        yaw = ((ti * 2.39996 + tr.seed * 0.73) % (2.0 * math.pi))  # golden-angle yaw breaks visual repetition
        q = f"{math.cos(0.5 * yaw):.5f} 0 0 {math.sin(0.5 * yaw):.5f}"
        cx, cy, gz = tr.pos

        geoms: list[str] = []
        for part, path in variants[v].items():
            ckey = (v, part, sxy, sz)
            if ckey not in scale_cache:
                mname = f"m_tr_{v}_{part}_{len(scale_cache)}"
                scale_cache[ckey] = mname
                mesh_asset_xml.append(
                    f'<mesh name="{mname}" file="{path.as_posix()}" scale="{sxy:.2f} {sxy:.2f} {sz:.2f}" inertia="shell"/>'
                )
            else:
                mname = scale_cache[ckey]
            geoms.append(f'<geom name="vis_tree_{ti}_{part}" type="mesh" mesh="{mname}" material="{part_mats[part]}" contype="0" conaffinity="0"/>')
        body_xml.append(f'<body name="tree_vis_{ti}" pos="{cx:.2f} {cy:.2f} {gz:.2f}" quat="{q}">' + "".join(geoms) + "</body>")

    return mesh_files, mesh_asset_xml, body_xml


def _prepare_clay_baseline(clay_mesh_dir: Path | None, out_dir: Path) -> dict[str, Path]:
    """Convert Round 0 clay STLs (if present) into double-sided OBJs so Filament never backface-culls them."""
    if clay_mesh_dir is None or not Path(clay_mesh_dir).exists():
        return {}
    import trimesh

    clay_mesh_dir = Path(clay_mesh_dir)
    out: dict[str, Path] = {}
    for k in ("buildings", "fences", "vegetation", "vehicles"):
        src = clay_mesh_dir / f"{k}.stl"
        if not src.exists():
            continue
        dst = out_dir / f"clay_{k}_ds.obj"
        if not dst.exists():
            mesh = trimesh.load_mesh(str(src))
            v = np.asarray(mesh.vertices, dtype=np.float32)
            f = np.asarray(mesh.faces, dtype=np.int32)
            f_ds = np.vstack([f, f[:, ::-1]])
            uvs = np.stack([v[:, 0] * 0.2, v[:, 1] * 0.2], axis=-1)
            write_uv_obj(dst, v, f_ds, uvs)
        out[f"clay_{k}"] = dst
    return out


def build_scene_assets(
    blueprint: SceneBlueprint,
    out_dir: Path,
    *,
    mode: str = "round3",
    lighting_preset: str = "golden_afternoon",
    building_pts: np.ndarray | None = None,
    clay_mesh_dir: Path | None = None,
    show_colliders: bool = False,
    collider_alpha: float = 0.42,
) -> AssetBundle:
    """Build complete MuJoCo 4.1.0 Filament PBR visual assets (round0_clay, round2_legacy, or round3)."""
    mode_norm = mode.lower().strip()
    if mode_norm not in ("round0_clay", "round2_legacy", "round3"):
        raise ValueError(f"Unsupported asset mode: {mode!r}")

    out_dir = Path(out_dir)
    textures_dir = out_dir / "textures"
    meshes_dir = out_dir / f"meshes_{mode_norm}"
    textures_dir.mkdir(parents=True, exist_ok=True)
    meshes_dir.mkdir(parents=True, exist_ok=True)

    # Reuse textures if already generated in textures_dir
    if (
        not (textures_dir / "stucco_terracotta_alb.png").exists()
        or not (textures_dir / "foliage_sun_alb.png").exists()
        or not (textures_dir / "skybox_day.png").exists()
    ):
        texture_files = generate_pbr_suite(textures_dir, size=512)
    else:
        texture_files = {p.stem: p for p in sorted(textures_dir.glob("*.png"))}

    material_xml, lighting_xml = build_material_and_lighting_xml(
        textures_dir,
        lighting_preset=lighting_preset,
        show_visual=True,
        show_colliders=show_colliders,
        collider_alpha=collider_alpha,
    )

    mesh_files: dict[str, Path] = {}
    mesh_asset_xml: list[str] = []
    visual_body_xml: list[str] = []

    x0, x1, y0, y1 = blueprint.bounds
    cx_scene, cy_scene = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    visual_body_xml.append(
        f'<geom name="studio_plinth" type="plane" pos="{cx_scene:.2f} {cy_scene:.2f} {blueprint.z_apron:.3f}" '
        f'size="280 280 0.1" material="mat_plinth" contype="0" conaffinity="0"/>'
    )

    # Load heightfield.npz if stage1_dir is provided to generate UV ground meshes + fit oriented buildings
    z_grid: np.ndarray | None = None
    cls_grid: np.ndarray | None = None
    g_res: float = 0.5
    if blueprint.stage1_dir:
        hf_path = Path(blueprint.stage1_dir) / "heightfield.npz"
        if hf_path.exists():
            hf = np.load(hf_path)
            z_grid = hf["z_grid"].astype(np.float32)
            cls_grid = hf["cls_grid"].astype(np.uint8) if "cls_grid" in hf else None
            g_res = float(hf["g_res"])
            ground_meshes = build_ground_meshes(hf_path, blueprint.bounds, meshes_dir)
            for gname, gpath in ground_meshes.items():
                mesh_files[gname] = gpath
                mesh_asset_xml.append(f'<mesh name="m_{gname}" file="{gpath.as_posix()}" inertia="shell"/>')
            for gname, mat in [("road", "mat_asphalt"), ("sidewalk", "mat_sidewalk"), ("lawn", "mat_lawn")]:
                if gname in ground_meshes:
                    visual_body_xml.append(f'<geom name="vis_{gname}" type="mesh" mesh="m_{gname}" material="{mat}" contype="0" conaffinity="0"/>')

    # Resolve building points if passed via blueprint.building_points_path
    b_pts = building_pts
    if b_pts is None and blueprint.building_points_path:
        bp_file = Path(blueprint.building_points_path)
        if bp_file.exists():
            b_pts = np.load(bp_file)

    resolved_buildings: list[BuildingSpec] = list(blueprint.buildings)

    if mode_norm == "round0_clay":
        clay_files = _prepare_clay_baseline(clay_mesh_dir, meshes_dir)
        for cname, cpath in clay_files.items():
            mesh_files[cname] = cpath
            mesh_asset_xml.append(f'<mesh name="m_{cname}" file="{cpath.as_posix()}" inertia="shell"/>')
        for cname, mat in [
            ("clay_buildings", "clay_bldg"),
            ("clay_fences", "clay_fence"),
            ("clay_vegetation", "clay_veg"),
            ("clay_vehicles", "clay_veh"),
        ]:
            if cname in clay_files:
                visual_body_xml.append(f'<geom name="vis_{cname}" type="mesh" mesh="m_{cname}" material="{mat}" contype="0" conaffinity="0"/>')
        if not clay_files:
            # Simple clay boxout fallback when no external Marching-Cubes STLs are supplied
            for bi, b in enumerate(blueprint.buildings):
                cx, cy, gz = b.pos
                visual_body_xml.append(
                    f'<geom name="vis_clay_b_{bi}" type="box" pos="{cx:.2f} {cy:.2f} {gz + 0.5 * b.wall_h:.2f}" '
                    f'size="{b.hx:.2f} {b.hy:.2f} {0.5 * b.wall_h:.2f}" material="clay_bldg" contype="0" conaffinity="0"/>'
                )
            for ci, car in enumerate(blueprint.cars):
                p_s = " ".join(f"{v:.3f}" for v in car.pos)
                s_s = " ".join(f"{v:.3f}" for v in car.half)
                q_s = " ".join(f"{v:.5f}" for v in car.quat)
                visual_body_xml.append(
                    f'<geom name="vis_clay_c_{ci}" type="box" pos="{p_s}" quat="{q_s}" size="{s_s}" material="clay_veh" contype="0" conaffinity="0"/>'
                )

    elif mode_norm == "round2_legacy":
        # Legacy Round 2: axis-aligned enriched houses + box cars + ellipsoid trees/hedges
        resolved_buildings = fit_oriented_buildings(np.empty((0, 3), np.float32), z_grid if z_grid is not None else np.zeros((2, 2), np.float32), blueprint.bounds, g_res, fallback_buildings=blueprint.buildings)
        arch_meshes, arch_body = build_architecture_meshes(resolved_buildings, meshes_dir)
        for aname, apath in arch_meshes.items():
            mesh_files[aname] = apath
            mesh_asset_xml.append(f'<mesh name="m_{aname}" file="{apath.as_posix()}" inertia="shell"/>')
        visual_body_xml.extend(arch_body)

        for ci, cb in enumerate(blueprint.curbs):
            cx, cy, cz = cb.pos
            q = f"{math.cos(cb.yaw * 0.5):.5f} 0 0 {math.sin(cb.yaw * 0.5):.5f}"
            visual_body_xml.append(f'<geom name="vis_curb_{ci}" type="box" pos="{cx:.2f} {cy:.2f} {cz:.2f}" quat="{q}" size="{cb.hl:.2f} 0.10 0.09" material="mat_curb" contype="0" conaffinity="0"/>')
        for fi, fc in enumerate(blueprint.fences):
            cx, cy, gz = fc.pos
            q_attr = f' quat="{math.cos(fc.yaw * 0.5):.5f} 0 0 {math.sin(fc.yaw * 0.5):.5f}"' if abs(fc.yaw) > 1e-6 else ""
            visual_body_xml.append(f'<geom name="vis_fence_{fi}" type="box" pos="{cx:.2f} {cy:.2f} {gz + 0.5 * fc.h:.2f}"{q_attr} size="{fc.hx:.2f} {fc.hy:.2f} {0.5 * fc.h:.2f}" material="mat_brick_wall" contype="0" conaffinity="0"/>')
            visual_body_xml.append(f'<geom name="vis_fcop_{fi}" type="box" pos="{cx:.2f} {cy:.2f} {gz + fc.h + 0.04:.2f}"{q_attr} size="{fc.hx + 0.05:.2f} {fc.hy + 0.05:.2f} 0.045" material="mat_coping" contype="0" conaffinity="0"/>')
        for ci, car in enumerate(blueprint.cars):
            visual_body_xml.append(_emit_round2_legacy_car(ci, car))
        for ti, tr in enumerate(blueprint.trees):
            cx, cy, gz = tr.pos
            trunk_h = tr.h * 0.48
            cr = tr.crown_r * 0.88
            visual_body_xml.append(f'<geom name="vis_tr_{ti}" type="cylinder" pos="{cx:.2f} {cy:.2f} {gz + 0.5 * trunk_h:.2f}" size="{tr.trunk_r:.2f} {0.5 * trunk_h:.2f}" material="mat_bark_uniform" contype="0" conaffinity="0"/>')
            visual_body_xml.append(f'<geom name="vis_tc_{ti}" type="ellipsoid" pos="{cx:.2f} {cy:.2f} {gz + trunk_h + cr * 0.45:.2f}" size="{cr:.2f} {cr * 0.94:.2f} {cr * 0.78:.2f}" material="mat_foliage" contype="0" conaffinity="0"/>')
        for hi, hg in enumerate(blueprint.hedges):
            cx, cy, gz = hg.pos
            visual_body_xml.append(f'<geom name="vis_hg_{hi}" type="ellipsoid" pos="{cx:.2f} {cy:.2f} {gz + 0.45 * hg.h:.2f}" size="{hg.rx:.2f} {hg.ry:.2f} {0.52 * hg.h:.2f}" material="mat_foliage" contype="0" conaffinity="0"/>')

    else:
        # Round 3: Full visual realism upgrade!
        # 1) Arbitrary-angle oriented building footprint fitting + upright shuttered facades & gabled/hipped roofs
        if z_grid is not None and b_pts is not None and len(b_pts) >= 80:
            resolved_buildings = fit_oriented_buildings(b_pts, z_grid, blueprint.bounds, g_res, fallback_buildings=blueprint.buildings)
        else:
            resolved_buildings = fit_oriented_buildings(
                np.empty((0, 3), np.float32),
                z_grid if z_grid is not None else np.zeros((2, 2), np.float32),
                blueprint.bounds,
                g_res,
                fallback_buildings=blueprint.buildings,
            )
        arch_meshes, arch_body = build_architecture_meshes(resolved_buildings, meshes_dir, roof_overhang=0.38)
        for aname, apath in arch_meshes.items():
            mesh_files[aname] = apath
            mesh_asset_xml.append(f'<mesh name="m_{aname}" file="{apath.as_posix()}" inertia="shell"/>')
        visual_body_xml.extend(arch_body)

        # 2) Beveled curbs, intersection crosswalks, lane markings, oriented brick walls, gooseneck streetlamps
        st_meshes, st_body = _build_street_furniture_meshes(
            blueprint, meshes_dir, cls_grid=cls_grid, g_res=g_res
        )
        for sname, spath in st_meshes.items():
            mesh_files[sname] = spath
            mesh_asset_xml.append(f'<mesh name="m_{sname}" file="{spath.as_posix()}" inertia="shell"/>')
        visual_body_xml.extend(st_body)

        # 3) Smooth lofted curved 3D vehicles (sedan / SUV / hatch) with 5-spoke alloys & recessed wheel wells
        car_files, car_asset_xml, car_body = _emit_round3_cars(blueprint.cars, meshes_dir)
        mesh_files.update(car_files)
        mesh_asset_xml.extend(car_asset_xml)
        visual_body_xml.extend(car_body)

        # Prevent tree trunks and roadside hedges from penetrating parked vehicle OBBs or brick wall faces
        clean_trees, clean_hedges = filter_vegetation_against_cars(
            blueprint.trees, blueprint.hedges, blueprint.cars, blueprint.bounds
        )
        clean_hedges = _push_hedges_from_fences(clean_hedges, blueprint.fences)

        # 4) Botanical multi-branch trees with jagged 3-tone leafy crowns
        tree_files, tree_asset_xml, tree_body = _emit_round3_trees(clean_trees, meshes_dir)
        mesh_files.update(tree_files)
        mesh_asset_xml.extend(tree_asset_xml)
        visual_body_xml.extend(tree_body)

        # 5) Continuous ground-hugging undulating botanical hedgerows (NO exposed stumps or spheres!)
        hedge_files, hedge_body = _build_continuous_hedgerow_meshes(clean_hedges, meshes_dir)
        for hname, hpath in hedge_files.items():
            mesh_files[hname] = hpath
            mesh_asset_xml.append(f'<mesh name="m_{hname}" file="{hpath.as_posix()}" inertia="shell"/>')
        visual_body_xml.extend(hedge_body)

    return AssetBundle(
        asset_dir=out_dir,
        textures_dir=textures_dir,
        meshes_dir=meshes_dir,
        texture_files=texture_files,
        mesh_files=mesh_files,
        material_xml=material_xml,
        lighting_xml=lighting_xml,
        mesh_asset_xml=mesh_asset_xml,
        visual_body_xml=visual_body_xml,
        buildings=resolved_buildings,
        metadata={
            "mode": mode_norm,
            "lighting_preset": lighting_preset,
            "num_buildings": len(resolved_buildings),
            "num_cars": len(blueprint.cars),
            "num_trees": len(blueprint.trees),
            "num_hedges": len(blueprint.hedges),
            "num_textures": len(texture_files),
            "num_meshes": len(mesh_files),
        },
    )
