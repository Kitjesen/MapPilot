"""Arbitrary-angle oriented building footprint fitting and UV-mapped architectural/ground mesh builders."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_closing, binary_erosion, label

from .contracts import BuildingSpec


def compute_vertex_normals(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    """Compute area-weighted unit vertex normals from triangle winding."""
    v = np.asarray(verts, dtype=np.float64)
    f = np.asarray(faces, dtype=np.int32)
    normals = np.zeros_like(v, dtype=np.float64)
    if len(f) == 0:
        return normals.astype(np.float32)
    v0 = v[f[:, 0]]
    v1 = v[f[:, 1]]
    v2 = v[f[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    np.add.at(normals, f[:, 0], fn)
    np.add.at(normals, f[:, 1], fn)
    np.add.at(normals, f[:, 2], fn)
    lens = np.linalg.norm(normals, axis=1, keepdims=True)
    safe = np.where(lens > 1e-10, normals / np.maximum(lens, 1e-10), np.array([0.0, 0.0, 1.0]))
    return safe.astype(np.float32)


def write_obj_mesh(
    path: Path,
    verts: np.ndarray,
    faces: np.ndarray,
    uvs: np.ndarray,
    normals: np.ndarray | None = None,
) -> Path:
    """Write a validated ASCII OBJ mesh with explicit vertices, UVs, and outward normals."""
    v = np.asarray(verts, dtype=np.float32)
    f = np.asarray(faces, dtype=np.int32)
    t = np.asarray(uvs, dtype=np.float32)
    if v.ndim != 2 or v.shape[1] != 3:
        raise ValueError(f"Expected verts shape (N, 3), got {v.shape}")
    if f.ndim != 2 or f.shape[1] != 3:
        raise ValueError(f"Expected faces shape (M, 3), got {f.shape}")
    if t.ndim != 2 or t.shape[1] != 2 or len(t) != len(v):
        raise ValueError(f"Expected uvs shape ({len(v)}, 2), got {t.shape}")
    if not (np.isfinite(v).all() and np.isfinite(t).all()):
        raise ValueError(f"Non-finite vertex or UV detected for {path.name}")
    if len(f) > 0 and (int(f.min()) < 0 or int(f.max()) >= len(v)):
        raise ValueError(f"Face index out of bounds for {path.name}")

    n = compute_vertex_normals(v, f) if normals is None else np.asarray(normals, dtype=np.float32)
    if n.shape != v.shape or not np.isfinite(n).all():
        raise ValueError(f"Invalid normals for {path.name}")

    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# LingTu Real2Sim MuJoCo 4.1.0 Filament PBR OBJ\n"]
    lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}\n" for x, y, z in v)
    lines.extend(f"vt {u:.5f} {w:.5f}\n" for u, w in t)
    lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n" for nx, ny, nz in n)
    lines.extend(f"f {a + 1}/{a + 1}/{a + 1} {b + 1}/{b + 1}/{b + 1} {c + 1}/{c + 1}/{c + 1}\n" for a, b, c in f)
    path.write_text("".join(lines), encoding="ascii")
    return path


def _fold_angle_mod90(theta: float) -> float:
    """Fold an angle into [-pi/4, pi/4) using 4-fold rectilinear building symmetry."""
    a = (theta + 0.25 * math.pi) % (0.5 * math.pi) - 0.25 * math.pi
    return float(a)


def _estimate_cluster_yaw(xy: np.ndarray, seed: int) -> float:
    """Estimate dominant facade orientation (mod 90 deg) via deterministic multi-line RANSAC + PCA."""
    n = len(xy)
    if n < 8:
        return 0.0

    # Subsample deterministically to keep RANSAC O(1) fast per cluster
    if n > 900:
        stride = max(1, n // 900)
        pts = xy[::stride]
    else:
        pts = xy

    rng = np.random.default_rng(seed)
    rem = pts.copy()
    votes: list[tuple[float, float]] = []

    # Extract up to 3 dominant straight wall lines via RANSAC
    for _ in range(3):
        if len(rem) < 16:
            break
        best_score = 0.0
        best_inliers = None
        n_iter = min(140, max(45, len(rem)))
        idx_a = rng.integers(0, len(rem), size=n_iter)
        idx_b = rng.integers(0, len(rem), size=n_iter)
        for ia, ib in zip(idx_a, idx_b):
            if ia == ib:
                continue
            d = rem[ib] - rem[ia]
            seg_len = float(math.hypot(d[0], d[1]))
            if seg_len < 1.2:
                continue
            ux, uy = d[0] / seg_len, d[1] / seg_len
            rel = rem - rem[ia]
            perp = np.abs(rel[:, 0] * (-uy) + rel[:, 1] * ux)
            inliers = perp < 0.34
            cnt = int(inliers.sum())
            if cnt < 12:
                continue
            proj = rel[inliers, 0] * ux + rel[inliers, 1] * uy
            span = float(np.percentile(proj, 95) - np.percentile(proj, 5))
            if span < 2.0:
                continue
            score = cnt * math.sqrt(span)
            if score > best_score:
                best_score = score
                best_inliers = inliers
        if best_inliers is None or best_score <= 0.0:
            break
        # Refine line angle by PCA on inliers
        inl_pts = rem[best_inliers]
        centered = inl_pts - inl_pts.mean(axis=0)
        cov = centered.T @ centered
        evals, evecs = np.linalg.eigh(cov)
        vec = evecs[:, int(np.argmax(evals))]
        refined_ang = math.atan2(float(vec[1]), float(vec[0]))
        votes.append((refined_ang, best_score))
        rem = rem[~best_inliers]

    if not votes:
        centered = pts - pts.mean(axis=0)
        cov = centered.T @ centered
        evals, evecs = np.linalg.eigh(cov)
        vec = evecs[:, int(np.argmax(evals))]
        return _fold_angle_mod90(math.atan2(float(vec[1]), float(vec[0])))

    # Circular 4-fold weighted mean across detected wall lines
    s4 = sum(w * math.sin(4.0 * a) for a, w in votes)
    c4 = sum(w * math.cos(4.0 * a) for a, w in votes)
    return _fold_angle_mod90(0.25 * math.atan2(s4, c4))


def _largest_rect_in_mask(mask: np.ndarray, max_r: int = 24, max_c: int = 20) -> tuple[int, tuple[int, int, int, int] | None]:
    """Find largest occupied rectangle (r0, r1, c0, c1) in boolean 2D mask in O(nx*ny)."""
    nx, ny = mask.shape
    heights = np.zeros(ny, dtype=np.int32)
    best_area = 0
    best_rect = None
    for r in range(nx):
        heights = np.where(mask[r], heights + 1, 0)
        stack: list[tuple[int, int]] = []
        for c in range(ny + 1):
            h = int(heights[c]) if c < ny else 0
            start = c
            while stack and stack[-1][1] > h:
                sc, sh = stack.pop()
                w = c - sc
                if sh <= max_r and w <= max_c:
                    area = sh * w
                    if area > best_area:
                        best_area = area
                        best_rect = (r - sh + 1, r + 1, sc, c)
                start = sc
            stack.append((start, h))
    return best_area, best_rect


def _rect_footprint_world(cx: float, cy: float, hx: float, hy: float, yaw: float) -> list[tuple[float, float]]:
    """Return CCW world-XY 4-corner footprint of an oriented rectangle."""
    ca, sa = math.cos(yaw), math.sin(yaw)
    local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
    return [(round(cx + u * ca - v * sa, 3), round(cy + u * sa + v * ca, 3)) for u, v in local]


def _ensure_ccw(poly: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Ensure 2D polygon vertices are ordered counter-clockwise (positive shoelace area)."""
    area2 = 0.0
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    return list(reversed(poly)) if area2 < 0.0 else list(poly)


def _sample_ground_z(x: float, y: float, z_grid: np.ndarray, bounds: tuple[float, float, float, float], g_res: float) -> float:
    x0, _, y0, _ = bounds
    gi = int(np.clip(round((x - x0) / g_res), 0, z_grid.shape[0] - 1))
    gj = int(np.clip(round((y - y0) / g_res), 0, z_grid.shape[1] - 1))
    return float(z_grid[gi, gj])


def _enrich_fallback_buildings(
    fallback: list[BuildingSpec],
    bounds: tuple[float, float, float, float],
) -> list[BuildingSpec]:
    """Ensure fallback buildings have full architectural volume, CCW footprint, and pitched roof config."""
    y_mid = 0.5 * (bounds[2] + bounds[3])
    out: list[BuildingSpec] = []
    for i, b in enumerate(fallback):
        cx, cy, gz = b.pos
        hx, hy = float(b.hx), float(b.hy)
        wh = float(np.clip(b.wall_h, 3.0, 6.8))
        yaw = float(b.yaw)
        if hy < 2.2:
            add = 2.5 - hy
            cy = cy + add if cy >= y_mid else cy - add
            hy = 2.5
        if hx < 1.8:
            hx = 1.8
        aspect = max(hx, hy) / max(0.5, min(hx, hy))
        roof_type = b.roof_type if b.roof_type in ("gabled", "hipped") else ("hipped" if aspect < 1.30 else "gabled")
        rh = round(float(np.clip(min(hx, hy) * 0.54, 0.90, 2.20)), 2)
        fp = b.footprint_xy if len(b.footprint_xy) >= 3 else _rect_footprint_world(cx, cy, hx, hy, yaw)
        out.append(
            BuildingSpec(
                pos=(round(cx, 2), round(cy, 2), round(gz, 2)),
                hx=round(hx, 2),
                hy=round(hy, 2),
                wall_h=round(wh, 2),
                yaw=round(yaw, 4),
                footprint_xy=_ensure_ccw(fp),
                has_roof=True,
                roof_h=rh,
                roof_type=roof_type,
                ridge_x=bool(hx >= hy),
                style=i % 4,
                roof_style=i % 2,
            )
        )
    return out


def fit_oriented_buildings(
    pts: np.ndarray,
    z_grid: np.ndarray,
    bounds: tuple[float, float, float, float],
    g_res: float,
    fallback_buildings: list[BuildingSpec] | None = None,
) -> list[BuildingSpec]:
    """Fit arbitrary-angle oriented European buildings from LiDAR building points via RANSAC/PCA."""
    pts = np.asarray(pts, dtype=np.float32) if pts is not None else np.empty((0, 3), dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) < 80:
        return _enrich_fallback_buildings(fallback_buildings or [], bounds)

    x0, x1, y0, y1 = bounds
    y_mid = 0.5 * (y0 + y1)
    in_b = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
    pts = pts[in_b]
    if len(pts) < 80:
        return _enrich_fallback_buildings(fallback_buildings or [], bounds)

    gi = np.clip(np.round((pts[:, 0] - x0) / g_res).astype(np.int32), 0, z_grid.shape[0] - 1)
    gj = np.clip(np.round((pts[:, 1] - y0) / g_res).astype(np.int32), 0, z_grid.shape[1] - 1)
    hag = pts[:, 2] - z_grid[gi, gj]
    m_wall = (hag >= 0.65) & (hag <= 10.5)
    pts = pts[m_wall]
    hag = hag[m_wall]
    if len(pts) < 80:
        return _enrich_fallback_buildings(fallback_buildings or [], bounds)

    # 1) Fine 2D occupancy grid to separate disconnected building clusters
    c_res = 0.70
    nx = int(math.ceil((x1 - x0) / c_res))
    ny = int(math.ceil((y1 - y0) / c_res))
    ix = np.clip(((pts[:, 0] - x0) / c_res).astype(np.int32), 0, nx - 1)
    iy = np.clip(((pts[:, 1] - y0) / c_res).astype(np.int32), 0, ny - 1)
    cnt = np.bincount(ix * ny + iy, minlength=nx * ny).reshape(nx, ny)
    occ = binary_closing(cnt >= 5, iterations=1)
    lbl_grid, n_clusters = label(occ)
    pt_lbl = lbl_grid[ix, iy]

    buildings: list[BuildingSpec] = []
    style_idx = 0

    for cid in range(1, n_clusters + 1):
        cm = pt_lbl == cid
        if int(cm.sum()) < 55:
            continue
        c_pts = pts[cm]
        c_xy = c_pts[:, :2].astype(np.float64)
        ctr = c_xy.mean(axis=0)

        # Prefer outer-boundary points for crisp facade-line RANSAC
        comp_mask = lbl_grid == cid
        eroded = binary_erosion(comp_mask)
        edge_mask = comp_mask & (~eroded)
        in_edge = edge_mask[ix[cm], iy[cm]]
        fit_xy = c_xy[in_edge] if int(in_edge.sum()) >= 28 else c_xy
        seed = int(abs(round(ctr[0] * 31.0 + ctr[1] * 17.0))) + cid * 97
        yaw = _estimate_cluster_yaw(fit_xy, seed=seed)

        # Rotate cluster points into dominant facade local frame (u, v)
        ca, sa = math.cos(yaw), math.sin(yaw)
        rel = c_xy - ctr
        lu = rel[:, 0] * ca + rel[:, 1] * sa
        lv = -rel[:, 0] * sa + rel[:, 1] * ca

        # Build local oriented occupancy grid & decompose into clean architectural wings (no artificial cap on long rows)
        u_min, u_max = float(lu.min()) - 0.4, float(lu.max()) + 0.4
        v_min, v_max = float(lv.min()) - 0.4, float(lv.max()) + 0.4
        l_res = 0.85
        nu = max(2, int(math.ceil((u_max - u_min) / l_res)))
        nv = max(2, int(math.ceil((v_max - v_min) / l_res)))
        iu = np.clip(((lu - u_min) / l_res).astype(np.int32), 0, nu - 1)
        iv = np.clip(((lv - v_min) / l_res).astype(np.int32), 0, nv - 1)
        flat = iu * nv + iv
        l_cnt = np.bincount(flat, minlength=nu * nv).reshape(nu, nv)
        l_zmax = np.full(nu * nv, -99.0, dtype=np.float32)
        np.maximum.at(l_zmax, flat, c_pts[:, 2])
        l_zmax = l_zmax.reshape(nu, nv)

        l_occ = binary_closing(l_cnt >= 4, iterations=1)
        rem = l_occ.copy()

        for _ in range(40):
            area, rect = _largest_rect_in_mask(rem, max_r=22, max_c=18)
            if rect is None or area < 3:
                break
            r0, r1, c0, c1 = rect
            rem[r0:r1, c0:c1] = False
            sub = l_occ[r0:r1, c0:c1] & (l_zmax[r0:r1, c0:c1] > -50.0)
            if not np.any(sub):
                continue

            wu0, wu1 = u_min + r0 * l_res, u_min + r1 * l_res
            wv0, wv1 = v_min + c0 * l_res, v_min + c1 * l_res
            cu = 0.5 * (wu0 + wu1)
            cv = 0.5 * (wv0 + wv1)
            hu = max(0.85, 0.5 * (wu1 - wu0))
            hv = max(0.85, 0.5 * (wv1 - wv0))

            # Street-outward direction at this wing so thin LiDAR front walls expand strictly away from the street
            wy_raw = float(ctr[1] + cu * sa + cv * ca)
            out_dir_w = np.array([0.0, 1.0 if wy_raw >= y_mid else -1.0], dtype=np.float64)
            out_u = float(out_dir_w[0] * ca + out_dir_w[1] * sa)
            out_v = float(-out_dir_w[0] * sa + out_dir_w[1] * ca)

            min_depth = 2.40
            if abs(out_v) >= abs(out_u):
                if hv < min_depth:
                    delta = min_depth - hv
                    cv += delta if out_v >= 0.0 else -delta
                    hv = min_depth
                hu = max(hu, 1.80)
            else:
                if hu < min_depth:
                    delta = min_depth - hu
                    cu += delta if out_u >= 0.0 else -delta
                    hu = min_depth
                hv = max(hv, 1.80)

            wx = float(ctr[0] + cu * ca - cv * sa)
            wy = float(ctr[1] + cu * sa + cv * ca)
            fp = _rect_footprint_world(wx, wy, hu, hv, yaw)
            gz = _sample_ground_z(wx, wy, z_grid, bounds, g_res)
            z_top = float(np.percentile(l_zmax[r0:r1, c0:c1][sub], 88))
            wall_h = float(np.clip(z_top - gz, 2.85, 6.40))
            aspect = max(hu, hv) / max(0.5, min(hu, hv))
            roof_type = "hipped" if (aspect < 1.32 or (style_idx % 3 == 2 and aspect < 1.85)) else "gabled"
            roof_h = float(np.clip(min(hu, hv) * 0.54, 0.90, 2.20))

            buildings.append(
                BuildingSpec(
                    pos=(round(wx, 2), round(wy, 2), round(gz, 2)),
                    hx=round(hu, 2),
                    hy=round(hv, 2),
                    wall_h=round(wall_h, 2),
                    yaw=round(yaw, 4),
                    footprint_xy=_ensure_ccw(fp),
                    has_roof=True,
                    roof_h=round(roof_h, 2),
                    roof_type=roof_type,
                    ridge_x=bool(hu >= hv),
                    style=style_idx % 4,
                    roof_style=style_idx % 2,
                )
            )
            style_idx += 1

    if not buildings and fallback_buildings:
        return _enrich_fallback_buildings(fallback_buildings, bounds)
    return buildings


def build_architecture_meshes(
    buildings: list[BuildingSpec],
    out_dir: Path,
    *,
    roof_overhang: float = 0.36,
) -> tuple[dict[str, Path], list[str]]:
    """Build upright UV-mapped oriented facade walls, overhanging gabled/hipped roofs, gables, soffits, fascia & chimneys."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    wall_buf: dict[int, tuple[list, list, list, list]] = {i: ([], [], [], []) for i in range(4)}
    gable_buf: dict[int, tuple[list, list, list, list]] = {i: ([], [], [], []) for i in range(4)}
    roof_buf: dict[int, tuple[list, list, list, list]] = {0: ([], [], [], []), 1: ([], [], [], [])}
    ridge_buf: dict[int, tuple[list, list, list, list]] = {0: ([], [], [], []), 1: ([], [], [], [])}
    fascia_buf: tuple[list, list, list, list] = ([], [], [], [])
    soffit_buf: tuple[list, list, list, list] = ([], [], [], [])
    chim_buf: tuple[list, list, list, list] = ([], [], [], [])
    chim_cap_buf: tuple[list, list, list, list] = ([], [], [], [])

    def add_quad(
        buf: tuple[list, list, list, list],
        p0: list[float],
        p1: list[float],
        p2: list[float],
        p3: list[float],
        uv0: list[float],
        uv1: list[float],
        uv2: list[float],
        uv3: list[float],
    ) -> None:
        vl, fl, uvl, nl = buf
        a, b, c = np.asarray(p0, np.float64), np.asarray(p1, np.float64), np.asarray(p2, np.float64)
        n = np.cross(b - a, c - a)
        nlen = float(np.linalg.norm(n))
        if nlen < 1e-9:
            return
        nv = (n / nlen).tolist()
        off = len(vl)
        vl.extend([p0, p1, p2, p3])
        uvl.extend([uv0, uv1, uv2, uv3])
        nl.extend([nv, nv, nv, nv])
        fl.extend([[off, off + 1, off + 2], [off, off + 2, off + 3]])

    def add_tri(
        buf: tuple[list, list, list, list],
        p0: list[float],
        p1: list[float],
        p2: list[float],
        uv0: list[float],
        uv1: list[float],
        uv2: list[float],
    ) -> None:
        vl, fl, uvl, nl = buf
        a, b, c = np.asarray(p0, np.float64), np.asarray(p1, np.float64), np.asarray(p2, np.float64)
        n = np.cross(b - a, c - a)
        nlen = float(np.linalg.norm(n))
        if nlen < 1e-9:
            return
        nv = (n / nlen).tolist()
        off = len(vl)
        vl.extend([p0, p1, p2])
        uvl.extend([uv0, uv1, uv2])
        nl.extend([nv, nv, nv])
        fl.append([off, off + 1, off + 2])

    def add_oriented_box(
        buf: tuple[list, list, list, list],
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        hx: float,
        hy: float,
        yaw: float,
        uv_scale: float = 1.0,
    ) -> None:
        ca, sa = math.cos(yaw), math.sin(yaw)

        def pt(u: float, v: float, z: float) -> list[float]:
            return [cx + u * ca - v * sa, cy + u * sa + v * ca, z]

        # 4 outward side faces + top & bottom
        c00, c10, c11, c01 = (-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)
        edges = [(c00, c10, 2.0 * hx), (c10, c11, 2.0 * hy), (c11, c01, 2.0 * hx), (c01, c00, 2.0 * hy)]
        dz = z1 - z0
        for (u0, v0), (u1, v1), elen in edges:
            add_quad(
                buf,
                pt(u0, v0, z0),
                pt(u1, v1, z0),
                pt(u1, v1, z1),
                pt(u0, v0, z1),
                [0.0, 0.0],
                [elen * uv_scale, 0.0],
                [elen * uv_scale, dz * uv_scale],
                [0.0, dz * uv_scale],
            )
        add_quad(
            buf,
            pt(-hx, -hy, z1),
            pt(hx, -hy, z1),
            pt(hx, hy, z1),
            pt(-hx, hy, z1),
            [0.0, 0.0],
            [2.0 * hx * uv_scale, 0.0],
            [2.0 * hx * uv_scale, 2.0 * hy * uv_scale],
            [0.0, 2.0 * hy * uv_scale],
        )
        add_quad(
            buf,
            pt(-hx, hy, z0),
            pt(hx, hy, z0),
            pt(hx, -hy, z0),
            pt(-hx, -hy, z0),
            [0.0, 0.0],
            [2.0 * hx * uv_scale, 0.0],
            [2.0 * hx * uv_scale, 2.0 * hy * uv_scale],
            [0.0, 2.0 * hy * uv_scale],
        )

    for b_idx, b in enumerate(buildings):
        cx, cy, gz = b.pos
        hx, hy, wh = float(b.hx), float(b.hy), float(b.wall_h)
        yaw = float(b.yaw)
        st = int(b.style) % 4
        rs = int(b.roof_style) % 2
        z0 = gz - 0.34  # embed 34cm below center terrain so sloped roads never reveal floating corners
        z1 = gz + wh

        # Oriented local->world transform helper
        ca, sa = math.cos(yaw), math.sin(yaw)

        def to_world(
            u: float,
            v: float,
            z: float,
            _cx: float = cx,
            _cy: float = cy,
            _ca: float = ca,
            _sa: float = sa,
        ) -> list[float]:
            return [_cx + u * _ca - v * _sa, _cy + u * _sa + v * _ca, z]

        # 1) Upright exterior facade walls along CCW footprint polygon (strictly vertical UVs, ZERO windows on roofs)
        # Snap horizontal U span to exact 1/3-tile architectural bays so corners never slice windows or shutters.
        fp = _ensure_ccw(b.footprint_xy) if len(b.footprint_xy) >= 3 else _rect_footprint_world(cx, cy, hx, hy, yaw)
        bay_w = 1.85
        n_fp = len(fp)
        for i in range(n_fp):
            p0x, p0y = fp[i]
            p1x, p1y = fp[(i + 1) % n_fp]
            elen = math.hypot(p1x - p0x, p1y - p0y)
            if elen < 0.05:
                continue
            n_bays = max(1, int(round(elen / bay_w)))
            u_span = n_bays / 3.0
            add_quad(
                wall_buf[st],
                [p0x, p0y, z0],
                [p1x, p1y, z0],
                [p1x, p1y, z1],
                [p0x, p0y, z1],
                [0.0, 0.0],
                [u_span, 0.0],
                [u_span, 1.0],
                [0.0, 1.0],
            )

        if not b.has_roof or b.roof_h <= 0.05:
            # Flat-roof parapet cap (solid plaster roof deck, zero windows)
            add_quad(
                gable_buf[st],
                to_world(-hx, -hy, z1),
                to_world(hx, -hy, z1),
                to_world(hx, hy, z1),
                to_world(-hx, hy, z1),
                [0.0, 0.0],
                [1.0, 0.0],
                [1.0, 1.0],
                [0.0, 1.0],
            )
            continue

        # 2) Overhanging pitched roof (gabled OR hipped) aligned strictly with building's yaw!
        # Align local ridge axis along local X by rotating an extra +90 deg when ridge_x is False
        ryaw = yaw if b.ridge_x else (yaw + 0.5 * math.pi)
        rl = hx if b.ridge_x else hy   # half-length along ridge
        rw = hy if b.ridge_x else hx   # half-width across slopes
        rca, rsa = math.cos(ryaw), math.sin(ryaw)

        def rpt(
            u: float,
            v: float,
            z: float,
            _cx: float = cx,
            _cy: float = cy,
            _ca: float = rca,
            _sa: float = rsa,
        ) -> list[float]:
            return [_cx + u * _ca - v * _sa, _cy + u * _sa + v * _ca, z]

        rh = max(0.75, float(b.roof_h))
        oh = float(roof_overhang)
        z_e = z1 - 0.08  # overhang eaves drop cleanly below wall top
        z_r = z1 + rh
        z_fas = z_e - 0.14
        u0, u1 = -rl - oh, rl + oh
        v0, v1 = -rw - oh, rw + oh

        if b.roof_type == "hipped" and rl > 1.2 and rw > 1.2:
            # Hipped roof: ridge inset from both ends
            inset = min(rl * 0.44, rw * 0.88)
            ru0, ru1 = -rl + inset, rl - inset
            slope_side = math.hypot(rw + oh, z_r - z_e)
            slope_end = math.hypot((rl + oh) - (rl - inset), z_r - z_e)
            v_side = slope_side / 2.35
            v_end = slope_end / 2.35
            u_full = (u1 - u0) / 2.75
            u_in_0 = ((ru0 - u0) / max(u1 - u0, 1e-4)) * u_full
            u_in_1 = ((ru1 - u0) / max(u1 - u0, 1e-4)) * u_full

            # -V trapezoidal slope
            add_quad(
                roof_buf[rs],
                rpt(u0, v0, z_e),
                rpt(u1, v0, z_e),
                rpt(ru1, 0.0, z_r),
                rpt(ru0, 0.0, z_r),
                [0.0, 0.0],
                [u_full, 0.0],
                [u_in_1, v_side],
                [u_in_0, v_side],
            )
            # +V trapezoidal slope
            add_quad(
                roof_buf[rs],
                rpt(u1, v1, z_e),
                rpt(u0, v1, z_e),
                rpt(ru0, 0.0, z_r),
                rpt(ru1, 0.0, z_r),
                [0.0, 0.0],
                [u_full, 0.0],
                [u_full - u_in_0, v_side],
                [u_full - u_in_1, v_side],
            )
            # -U triangular hip end
            w_end = (v1 - v0) / 2.75
            add_tri(
                roof_buf[rs],
                rpt(u0, v1, z_e),
                rpt(u0, v0, z_e),
                rpt(ru0, 0.0, z_r),
                [0.0, 0.0],
                [w_end, 0.0],
                [0.5 * w_end, v_end],
            )
            # +U triangular hip end
            add_tri(
                roof_buf[rs],
                rpt(u1, v0, z_e),
                rpt(u1, v1, z_e),
                rpt(ru1, 0.0, z_r),
                [0.0, 0.0],
                [w_end, 0.0],
                [0.5 * w_end, v_end],
            )
            # 4 perimeter eave fascia boards
            add_quad(fascia_buf, rpt(u0, v0, z_fas), rpt(u1, v0, z_fas), rpt(u1, v0, z_e), rpt(u0, v0, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u1, v1, z_fas), rpt(u0, v1, z_fas), rpt(u0, v1, z_e), rpt(u1, v1, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u0, v1, z_fas), rpt(u0, v0, z_fas), rpt(u0, v0, z_e), rpt(u0, v1, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u1, v0, z_fas), rpt(u1, v1, z_fas), rpt(u1, v1, z_e), rpt(u1, v0, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            # Underside soffit closing the overhang cleanly (downward normal -Z)
            add_quad(soffit_buf, rpt(u0, v1, z_fas), rpt(u1, v1, z_fas), rpt(u1, v0, z_fas), rpt(u0, v0, z_fas), [0, 0], [1, 0], [1, 1], [0, 1])
            # Ridge cap beam along top ridge
            if ru1 - ru0 > 0.2:
                add_oriented_box(ridge_buf[rs], cx, cy, z_r - 0.04, z_r + 0.08, 0.5 * (ru1 - ru0) + 0.08, 0.11, ryaw)
        else:
            # Gabled roof: 2 full overhanging pitched slopes + matching stucco gable ends
            slope_len = math.hypot(rw + oh, z_r - z_e)
            u_r = (u1 - u0) / 2.75
            v_r = slope_len / 2.35
            # -V roof slope (outward normal points -V and +Z)
            add_quad(
                roof_buf[rs],
                rpt(u0, v0, z_e),
                rpt(u1, v0, z_e),
                rpt(u1, 0.0, z_r),
                rpt(u0, 0.0, z_r),
                [0.0, 0.0],
                [u_r, 0.0],
                [u_r, v_r],
                [0.0, v_r],
            )
            # +V roof slope (outward normal points +V and +Z)
            add_quad(
                roof_buf[rs],
                rpt(u1, v1, z_e),
                rpt(u0, v1, z_e),
                rpt(u0, 0.0, z_r),
                rpt(u1, 0.0, z_r),
                [0.0, 0.0],
                [u_r, 0.0],
                [u_r, v_r],
                [0.0, v_r],
            )
            # Eave fascia trims along -V and +V
            add_quad(fascia_buf, rpt(u0, v0, z_fas), rpt(u1, v0, z_fas), rpt(u1, v0, z_e), rpt(u0, v0, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u1, v1, z_fas), rpt(u0, v1, z_fas), rpt(u0, v1, z_e), rpt(u1, v1, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            # Gable rake bargeboards at u0 (-U outward) and u1 (+U outward)
            add_quad(fascia_buf, rpt(u0, 0.0, z_r - 0.14), rpt(u0, v0, z_fas), rpt(u0, v0, z_e), rpt(u0, 0.0, z_r), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u0, v1, z_fas), rpt(u0, 0.0, z_r - 0.14), rpt(u0, 0.0, z_r), rpt(u0, v1, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u1, v0, z_fas), rpt(u1, 0.0, z_r - 0.14), rpt(u1, 0.0, z_r), rpt(u1, v0, z_e), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(fascia_buf, rpt(u1, 0.0, z_r - 0.14), rpt(u1, v1, z_fas), rpt(u1, v1, z_e), rpt(u1, 0.0, z_r), [0, 0], [1, 0], [1, 1], [0, 1])
            # Underside soffit planes beneath both roof slopes (solid from below!)
            add_quad(soffit_buf, rpt(u1, v0, z_fas), rpt(u0, v0, z_fas), rpt(u0, 0.0, z_r - 0.14), rpt(u1, 0.0, z_r - 0.14), [0, 0], [1, 0], [1, 1], [0, 1])
            add_quad(soffit_buf, rpt(u0, v1, z_fas), rpt(u1, v1, z_fas), rpt(u1, 0.0, z_r - 0.14), rpt(u0, 0.0, z_r - 0.14), [0, 0], [1, 0], [1, 1], [0, 1])
            # Outward-facing matching plain stucco gable end triangles at -rl and +rl
            add_tri(gable_buf[st], rpt(-rl, rw, z1 - 0.04), rpt(-rl, -rw, z1 - 0.04), rpt(-rl, 0.0, z_r), [0.0, 0.0], [1.0, 0.0], [0.5, 0.65])
            add_tri(gable_buf[st], rpt(rl, -rw, z1 - 0.04), rpt(rl, rw, z1 - 0.04), rpt(rl, 0.0, z_r), [0.0, 0.0], [1.0, 0.0], [0.5, 0.65])
            # Ridge cap beam running along the full gable ridge
            add_oriented_box(ridge_buf[rs], cx, cy, z_r - 0.04, z_r + 0.09, rl + oh + 0.02, 0.11, ryaw)

        # 3) Realistic European brick chimney + stone crown cap on larger buildings
        if b_idx % 2 == 0 and rl >= 2.0 and rw >= 1.9:
            ch_u = 0.26 * rl
            ch_v = 0.28 * rw
            ch_wx = cx + ch_u * rca - ch_v * rsa
            ch_wy = cy + ch_u * rsa + ch_v * rca
            z_ch_base = z1 + rh * 0.42
            z_ch_top = z_r + 0.42
            add_oriented_box(chim_buf, ch_wx, ch_wy, z_ch_base, z_ch_top, 0.27, 0.24, ryaw, uv_scale=0.6)
            add_oriented_box(chim_cap_buf, ch_wx, ch_wy, z_ch_top, z_ch_top + 0.09, 0.33, 0.30, ryaw, uv_scale=0.5)

    mesh_files: dict[str, Path] = {}
    body_xml: list[str] = []

    def emit_buf(key: str, mat_name: str, buf: tuple[list, list, list, list]) -> None:
        vl, fl, uvl, nl = buf
        if not fl:
            return
        p = out_dir / f"{key}.obj"
        write_obj_mesh(
            p,
            np.asarray(vl, dtype=np.float32),
            np.asarray(fl, dtype=np.int32),
            np.asarray(uvl, dtype=np.float32),
            np.asarray(nl, dtype=np.float32),
        )
        mesh_files[key] = p
        body_xml.append(f'<geom name="vis_{key}" type="mesh" mesh="m_{key}" material="{mat_name}" contype="0" conaffinity="0"/>')

    for st in range(4):
        emit_buf(f"bldg_wall_{st}", f"mat_stucco_{st}", wall_buf[st])
        emit_buf(f"roof_gable_{st}", f"mat_gable_{st}", gable_buf[st])
    emit_buf("roof_terracotta", "mat_roof_terracotta", roof_buf[0])
    emit_buf("roof_slate", "mat_roof_slate", roof_buf[1])
    emit_buf("roof_ridge_terracotta", "mat_ridge_terracotta", ridge_buf[0])
    emit_buf("roof_ridge_slate", "mat_ridge_slate", ridge_buf[1])
    emit_buf("roof_fascia", "mat_fascia", fascia_buf)
    emit_buf("roof_soffit", "mat_soffit", soffit_buf)
    emit_buf("roof_chimneys", "mat_chimney", chim_buf)
    emit_buf("roof_chimney_caps", "mat_chimney_cap", chim_cap_buf)

    return mesh_files, body_xml


def build_ground_meshes(
    heightfield_npz: Path,
    bounds: tuple[float, float, float, float],
    out_dir: Path,
    *,
    road_tile: float = 4.8,
    walk_tile: float = 3.6,
    lawn_tile: float = 5.6,
) -> dict[str, Path]:
    """Export upward-facing UV-mapped road, sidewalk (60cm slabs), and lawn OBJ meshes from heightfield.npz."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    hf = np.load(heightfield_npz)
    z_grid = hf["z_grid"].astype(np.float32)
    cls_grid = hf["cls_grid"].astype(np.uint8)
    valid = hf["valid_grid"].astype(bool)
    res = float(hf["g_res"])

    x0, _, y0, _ = bounds
    nx, ny = z_grid.shape
    xs = x0 + np.arange(nx, dtype=np.float32) * res
    ys = y0 + np.arange(ny, dtype=np.float32) * res
    xx, yy = np.meshgrid(xs, ys, indexing="ij")

    # Lift sidewalk subtly (+0.075m) above asphalt road for realistic beveled curb step
    z_vis = z_grid.copy()
    z_vis[cls_grid == 1] += 0.075
    v_all = np.stack([xx, yy, z_vis], axis=-1).reshape(-1, 3)

    ok_quad = valid[:-1, :-1] & valid[1:, :-1] & valid[:-1, 1:] & valid[1:, 1:]
    ci, cj = np.where(ok_quad)
    v00 = ci * ny + cj
    v10 = (ci + 1) * ny + cj
    v01 = ci * ny + (cj + 1)
    v11 = (ci + 1) * ny + (cj + 1)
    q_cls = cls_grid[ci, cj]

    files: dict[str, Path] = {}
    for name, cid, tile in [("road", 0, road_tile), ("sidewalk", 1, walk_tile), ("lawn", 2, lawn_tile)]:
        m = q_cls == cid
        if not np.any(m):
            continue
        f1 = np.stack([v00[m], v10[m], v11[m]], axis=-1)
        f2 = np.stack([v00[m], v11[m], v01[m]], axis=-1)
        faces = np.concatenate([f1, f2], axis=0)
        used = np.unique(faces)
        remap = np.full(len(v_all), -1, dtype=np.int32)
        remap[used] = np.arange(len(used), dtype=np.int32)
        v_sub = v_all[used]
        f_sub = remap[faces]
        uvs = np.stack([v_sub[:, 0] / tile, v_sub[:, 1] / tile], axis=-1)
        p = out_dir / f"{name}.obj"
        write_obj_mesh(p, v_sub, f_sub, uvs)
        files[name] = p

    return files
