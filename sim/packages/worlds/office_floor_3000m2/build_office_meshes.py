#!/usr/bin/env python3
"""Procedural smooth-curved Wavefront .obj mesh generator for modern corporate tech assets.

Complements downloaded Poly Haven CC0 furniture/plant meshes with curved modern office
assets (Herman-Miller ergonomic swivel chair, curved 34" ultrawide monitor, commercial
espresso machine, beveled boat conference table, multifunction copier, linear LED
pendant light, and robotics showroom display model).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
CUSTOM_MESH_DIR = PKG_DIR / "assets" / "custom_meshes"


class MeshBuilder:
    """Builds clean triangulated smooth-shaded Wavefront .obj geometry with UVs."""

    def __init__(self) -> None:
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.tris: list[tuple[int, int, int]] = []

    def add_grid(
        self,
        pts: np.ndarray,
        *,
        closed_u: bool = False,
        closed_v: bool = False,
        flip: bool = False,
        uv_scale: tuple[float, float] = (1.0, 1.0),
    ) -> None:
        """pts shape: (nu, nv, 3)."""
        nu, nv, _ = pts.shape
        base = len(self.verts)
        for i in range(nu):
            u = i / max(1, nu - 1) * uv_scale[0]
            for j in range(nv):
                v = j / max(1, nv - 1) * uv_scale[1]
                p = pts[i, j]
                self.verts.append((float(p[0]), float(p[1]), float(p[2])))
                self.uvs.append((float(u), float(v)))
        ni = nu if closed_u else nu - 1
        nj = nv if closed_v else nv - 1
        for i in range(ni):
            i2 = (i + 1) % nu
            for j in range(nj):
                j2 = (j + 1) % nv
                a = base + i * nv + j
                b = base + i2 * nv + j
                c = base + i2 * nv + j2
                d = base + i * nv + j2
                if flip:
                    self.tris.append((a, c, b))
                    self.tris.append((a, d, c))
                else:
                    self.tris.append((a, b, c))
                    self.tris.append((a, c, d))

    def add_rounded_box(
        self,
        cx: float,
        cy: float,
        cz: float,
        hx: float,
        hy: float,
        hz: float,
        bevel: float = 0.02,
        n_seg: int = 3,
    ) -> None:
        """Smoothly beveled box using superellipsoid-like rounded profile."""
        r = min(bevel, hx * 0.45, hy * 0.45, hz * 0.45)
        ix, iy, iz = max(1e-4, hx - r), max(1e-4, hy - r), max(1e-4, hz - r)
        # Build lat/lon grid mapped onto rounded box
        n_lat = max(6, n_seg * 2 + 2)
        n_lon = max(12, n_seg * 4 + 4)
        pts = np.zeros((n_lat + 1, n_lon + 1, 3), dtype=np.float64)
        for i in range(n_lat + 1):
            phi = -0.5 * math.pi + math.pi * (i / n_lat)
            cp, sp = math.cos(phi), math.sin(phi)
            for j in range(n_lon + 1):
                th = 2.0 * math.pi * (j / n_lon)
                ct, st = math.cos(th), math.sin(th)
                nx, ny, nz = cp * ct, cp * st, sp
                sx = math.copysign(1.0, nx)
                sy = math.copysign(1.0, ny)
                sz = math.copysign(1.0, nz)
                # Blend core box corner with smooth rounded bevel sphere
                ax, ay, az = abs(nx), abs(ny), abs(nz)
                px = sx * (ix * (ax ** 0.35) + r * ax)
                py = sy * (iy * (ay ** 0.35) + r * ay)
                pz = sz * (iz * (az ** 0.35) + r * az)
                pts[i, j] = (cx + px, cy + py, cz + pz)
        self.add_grid(pts)

    def add_cylinder(
        self,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        r0: float,
        r1: float | None = None,
        n_seg: int = 16,
        caps: bool = True,
    ) -> None:
        r1 = r0 if r1 is None else r1
        a = np.asarray(p0, dtype=np.float64)
        b = np.asarray(p1, dtype=np.float64)
        axis = b - a
        L = float(np.linalg.norm(axis))
        if L < 1e-6:
            return
        w = axis / L
        ref = np.array([0.0, 0.0, 1.0]) if abs(w[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(w, ref)
        u /= np.linalg.norm(u)
        v = np.cross(w, u)
        pts = np.zeros((2, n_seg + 1, 3), dtype=np.float64)
        for j in range(n_seg + 1):
            th = 2.0 * math.pi * (j / n_seg)
            d = math.cos(th) * u + math.sin(th) * v
            pts[0, j] = a + r0 * d
            pts[1, j] = b + r1 * d
        self.add_grid(pts)
        if caps:
            for center, rad, flip_c in ((a, r0, True), (b, r1, False)):
                if rad <= 1e-5:
                    continue
                c_idx = len(self.verts)
                self.verts.append((float(center[0]), float(center[1]), float(center[2])))
                self.uvs.append((0.5, 0.5))
                ring_base = len(self.verts)
                for j in range(n_seg):
                    th = 2.0 * math.pi * (j / n_seg)
                    p = center + rad * (math.cos(th) * u + math.sin(th) * v)
                    self.verts.append((float(p[0]), float(p[1]), float(p[2])))
                    self.uvs.append((0.5 + 0.5 * math.cos(th), 0.5 + 0.5 * math.sin(th)))
                for j in range(n_seg):
                    j2 = (j + 1) % n_seg
                    if flip_c:
                        self.tris.append((c_idx, ring_base + j2, ring_base + j))
                    else:
                        self.tris.append((c_idx, ring_base + j, ring_base + j2))

    def add_curved_tube(
        self,
        spine: list[tuple[float, float, float]],
        radius: float,
        n_ring: int = 10,
    ) -> None:
        if len(spine) < 2:
            return
        sp = np.asarray(spine, dtype=np.float64)
        ns = len(sp)
        pts = np.zeros((ns, n_ring + 1, 3), dtype=np.float64)
        for i in range(ns):
            if i == 0:
                t = sp[1] - sp[0]
            elif i == ns - 1:
                t = sp[-1] - sp[-2]
            else:
                t = sp[i + 1] - sp[i - 1]
            t /= max(1e-9, float(np.linalg.norm(t)))
            ref = np.array([1.0, 0.0, 0.0]) if abs(t[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
            u = np.cross(t, ref)
            u /= max(1e-9, float(np.linalg.norm(u)))
            v = np.cross(t, u)
            for j in range(n_ring + 1):
                th = 2.0 * math.pi * (j / n_ring)
                pts[i, j] = sp[i] + radius * (math.cos(th) * u + math.sin(th) * v)
        self.add_grid(pts)

    def write_obj(self, path: Path) -> dict[str, Any]:
        verts = np.asarray(self.verts, dtype=np.float64)
        tris = np.asarray(self.tris, dtype=np.int64)
        # Compute smooth area-weighted vertex normals
        norms = np.zeros_like(verts)
        v0 = verts[tris[:, 0]]
        v1 = verts[tris[:, 1]]
        v2 = verts[tris[:, 2]]
        fn = np.cross(v1 - v0, v2 - v0)
        for col in range(3):
            np.add.at(norms, tris[:, col], fn)
        nlen = np.linalg.norm(norms, axis=1, keepdims=True)
        norms = np.divide(norms, np.maximum(nlen, 1e-12))

        lines = [f"# Procedural smooth office mesh ({len(verts)}v, {len(tris)}f)"]
        for v in verts:
            lines.append(f"v {v[0]:.5f} {v[1]:.5f} {v[2]:.5f}")
        for uv in self.uvs:
            lines.append(f"vt {uv[0]:.5f} {uv[1]:.5f}")
        for n in norms:
            lines.append(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}")
        for a, b, c in tris + 1:
            lines.append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        return {"verts": int(len(verts)), "tris": int(len(tris)), "file": path.name}


def _build_ergo_chair(out_dir: Path) -> dict[str, Any]:
    """Curved ergonomic mesh office chair facing +Y (backrest at -Y), grounded at Z=0."""
    m_chrome = MeshBuilder()
    m_frame = MeshBuilder()
    m_mesh = MeshBuilder()

    # 5-star curved spider base + dual-wheel hooded casters + pneumatic gas cylinder
    m_chrome.add_cylinder((0, 0, 0.09), (0, 0, 0.41), 0.032, 0.025, n_seg=16)
    m_frame.add_cylinder((0, 0, 0.08), (0, 0, 0.24), 0.042, 0.036, n_seg=14)
    for k in range(5):
        ang = k * (2.0 * math.pi / 5.0) + math.pi / 10.0
        ca, sa = math.cos(ang), math.sin(ang)
        m_chrome.add_curved_tube(
            [
                (0.03 * ca, 0.03 * sa, 0.13),
                (0.14 * ca, 0.14 * sa, 0.105),
                (0.25 * ca, 0.25 * sa, 0.072),
                (0.29 * ca, 0.29 * sa, 0.062),
            ],
            radius=0.017,
            n_ring=8,
        )
        # Hooded twin-wheel caster
        wx, wy = 0.29 * ca, 0.29 * sa
        m_frame.add_cylinder((wx, wy, 0.042), (wx, wy, 0.066), 0.020, 0.016, n_seg=10)
        m_frame.add_rounded_box(wx, wy, 0.026, 0.026, 0.024, 0.026, bevel=0.012, n_seg=2)

    # Tilt mechanism under seat + sculpted waterfall contoured mesh seat pan
    m_frame.add_rounded_box(0.0, -0.02, 0.42, 0.14, 0.14, 0.035, bevel=0.015, n_seg=2)
    nu, nv = 12, 12
    seat_top = np.zeros((nu, nv, 3), dtype=np.float64)
    seat_bot = np.zeros((nu, nv, 3), dtype=np.float64)
    for i in range(nu):
        u = -1.0 + 2.0 * (i / (nu - 1))  # -1..1 left-right
        for j in range(nv):
            v = -1.0 + 2.0 * (j / (nv - 1))  # -1..1 back-front
            x = 0.245 * u * (1.0 - 0.06 * v * v)
            y = 0.01 + 0.235 * v
            # Subtle ergonomic thigh contour + waterfall front drop
            waterfall = -0.035 * max(0.0, v - 0.55) ** 1.6
            bowl = 0.016 * (u * u) - 0.008 * math.cos(v * 1.4)
            z_mid = 0.465 + waterfall + bowl
            thick = 0.028 * math.sqrt(max(0.15, 1.0 - 0.65 * (u ** 4 + v ** 4) * 0.5))
            seat_top[i, j] = (x, y, z_mid + thick)
            seat_bot[i, j] = (x, y, z_mid - thick)
    m_mesh.add_grid(seat_top)
    m_frame.add_grid(seat_bot, flip=True)
    # Seat perimeter rim shell
    m_frame.add_rounded_box(0.0, 0.01, 0.455, 0.248, 0.235, 0.020, bevel=0.015, n_seg=2)

    # Curved Y-spine connecting mechanism up to S-curved lumbar backrest
    m_frame.add_curved_tube(
        [(0.0, -0.05, 0.42), (0.0, -0.22, 0.44), (0.0, -0.26, 0.58), (0.0, -0.24, 0.78), (0.0, -0.27, 0.96)],
        radius=0.024,
        n_ring=10,
    )
    # S-curved ergonomic lumbar mesh backrest surface (front + back)
    bu, bv = 12, 14
    bk_front = np.zeros((bu, bv, 3), dtype=np.float64)
    bk_back = np.zeros((bu, bv, 3), dtype=np.float64)
    for i in range(bu):
        u = -1.0 + 2.0 * (i / (bu - 1))
        for j in range(bv):
            t = j / (bv - 1)  # 0=bottom, 1=top
            z = 0.50 + 0.49 * t
            # Width tapers gently toward shoulders
            half_w = 0.235 - 0.035 * (t ** 1.5)
            x = half_w * u
            # Authentic S-curve lumbar bulge around t=0.35 + gentle concave wrap around spine
            lumbar = 0.042 * math.sin(t * math.pi * 1.15) - 0.045 * t
            wrap = 0.045 * (u * u)
            y_mid = -0.24 + lumbar + wrap
            bk_front[i, j] = (x, y_mid + 0.014, z)
            bk_back[i, j] = (x, y_mid - 0.014, z)
    m_mesh.add_grid(bk_front)
    m_frame.add_grid(bk_back, flip=True)
    # Perimeter structural frame loop around backrest
    for sgn in (-1.0, 1.0):
        edge = [(bk_back[0 if sgn < 0 else -1, j, 0], bk_back[0 if sgn < 0 else -1, j, 1], bk_back[0 if sgn < 0 else -1, j, 2]) for j in range(bv)]
        m_frame.add_curved_tube(edge, radius=0.016, n_ring=8)
    top_edge = [(bk_back[i, -1, 0], bk_back[i, -1, 1], bk_back[i, -1, 2]) for i in range(bu)]
    m_frame.add_curved_tube(top_edge, radius=0.017, n_ring=8)

    # Curved ergonomic T-armrests with contoured soft pads
    for sgn in (-1.0, 1.0):
        m_chrome.add_curved_tube(
            [
                (sgn * 0.16, -0.02, 0.43),
                (sgn * 0.275, -0.02, 0.46),
                (sgn * 0.285, -0.03, 0.65),
            ],
            radius=0.015,
            n_ring=8,
        )
        m_frame.add_rounded_box(sgn * 0.285, 0.01, 0.665, 0.038, 0.125, 0.016, bevel=0.010, n_seg=2)

    return {
        "chrome": m_chrome.write_obj(out_dir / "ergo_chair_chrome.obj"),
        "frame": m_frame.write_obj(out_dir / "ergo_chair_frame.obj"),
        "mesh": m_mesh.write_obj(out_dir / "ergo_chair_mesh.obj"),
    }


def _build_curved_monitor(out_dir: Path) -> dict[str, Any]:
    """Sleek curved 34-inch ultrawide monitor facing +Y, grounded at Z=0."""
    m_stand = MeshBuilder()
    m_body = MeshBuilder()
    m_screen = MeshBuilder()

    # Tapered brushed-aluminum V-base & swept stand column
    m_stand.add_rounded_box(0.0, 0.0, 0.008, 0.13, 0.075, 0.008, bevel=0.006, n_seg=2)
    m_stand.add_curved_tube(
        [(0.0, -0.04, 0.01), (0.0, -0.06, 0.14), (0.0, -0.03, 0.29)],
        radius=0.018,
        n_ring=10,
    )
    # Curved 34" ultrawide shell (width ~0.68m, height ~0.31m, radius of curvature ~1.6m)
    nu, nv = 14, 6
    scr_pts = np.zeros((nu, nv, 3), dtype=np.float64)
    bck_pts = np.zeros((nu, nv, 3), dtype=np.float64)
    R = 1.65
    half_w, h0, h1 = 0.34, 0.12, 0.42
    for i in range(nu):
        u = -1.0 + 2.0 * (i / (nu - 1))
        ang = (u * half_w) / R
        x = R * math.sin(ang)
        y_curve = R * (1.0 - math.cos(ang))
        for j in range(nv):
            v = j / (nv - 1)
            z = h0 + (h1 - h0) * v
            scr_pts[i, j] = (x, y_curve + 0.012, z)
            bck_pts[i, j] = (x * 1.025, y_curve - 0.018, h0 - 0.01 + (h1 - h0 + 0.02) * v)
    # Build screen with UV u in [0,1], v in [0,1]
    m_screen.add_grid(scr_pts, flip=True)
    m_body.add_grid(bck_pts)
    # Slim outer frame edges
    m_body.add_curved_tube([(bck_pts[i, 0, 0], bck_pts[i, 0, 1] + 0.015, bck_pts[i, 0, 2]) for i in range(nu)], 0.014, 8)
    m_body.add_curved_tube([(bck_pts[i, -1, 0], bck_pts[i, -1, 1] + 0.015, bck_pts[i, -1, 2]) for i in range(nu)], 0.012, 8)
    m_body.add_curved_tube([(bck_pts[0, j, 0], bck_pts[0, j, 1] + 0.015, bck_pts[0, j, 2]) for j in range(nv)], 0.012, 8)
    m_body.add_curved_tube([(bck_pts[-1, j, 0], bck_pts[-1, j, 1] + 0.015, bck_pts[-1, j, 2]) for j in range(nv)], 0.012, 8)

    return {
        "stand": m_stand.write_obj(out_dir / "curved_mon_stand.obj"),
        "body": m_body.write_obj(out_dir / "curved_mon_body.obj"),
        "screen": m_screen.write_obj(out_dir / "curved_mon_screen.obj"),
    }


def _build_espresso_machine(out_dir: Path) -> dict[str, Any]:
    """Curved commercial dual-group stainless espresso machine facing +X, grounded at Z=0."""
    m_body = MeshBuilder()
    m_chrome = MeshBuilder()

    # Main rounded matte-dark & stainless commercial chassis (0.58m deep x 0.86m wide x 0.48m high)
    m_body.add_rounded_box(-0.04, 0.0, 0.25, 0.26, 0.42, 0.23, bevel=0.045, n_seg=3)
    # Stainless drip tray projecting forward (+X)
    m_chrome.add_rounded_box(0.24, 0.0, 0.045, 0.14, 0.40, 0.040, bevel=0.012, n_seg=2)
    # Brushed chrome overhanging brew hood
    m_chrome.add_rounded_box(0.18, 0.0, 0.39, 0.16, 0.41, 0.075, bevel=0.025, n_seg=2)
    # Dual brew group heads + angled portafilter handles + dual steam wands
    for gy in (-0.19, 0.19):
        m_chrome.add_cylinder((0.26, gy, 0.25), (0.26, gy, 0.34), 0.052, 0.056, n_seg=16)
        m_body.add_curved_tube([(0.26, gy, 0.26), (0.40, gy, 0.22)], radius=0.016, n_ring=8)
    for sy in (-0.34, 0.34):
        m_chrome.add_curved_tube([(0.24, sy, 0.34), (0.31, sy * 1.04, 0.24), (0.28, sy, 0.13)], radius=0.008, n_ring=8)
    # Top chrome cup-warmer guard rail
    m_chrome.add_curved_tube(
        [(-0.26, -0.39, 0.51), (-0.26, 0.39, 0.51), (0.20, 0.39, 0.51), (0.20, -0.39, 0.51)],
        radius=0.009,
        n_ring=8,
    )
    return {
        "body": m_body.write_obj(out_dir / "espresso_body.obj"),
        "chrome": m_chrome.write_obj(out_dir / "espresso_chrome.obj"),
    }


def _build_boat_conference_table(out_dir: Path) -> dict[str, Any]:
    """Sculpted boat-shaped walnut executive boardroom table (unit 1m x 1m x 0.76m scaled via MJCF)."""
    m_top = MeshBuilder()
    m_legs = MeshBuilder()

    # Boat-shaped tabletop with smoothly arched sides & beveled bullnose perimeter
    # Unit footprint: X in [-0.5, +0.5], Y in [-0.5, +0.5], Z in [0.71, 0.76]
    n_ring = 40
    n_prof = 7
    pts = np.zeros((n_prof, n_ring + 1, 3), dtype=np.float64)
    # Cross-section profile from bottom center -> bottom rim -> rounded bullnose -> top rim -> top center
    prof = [
        (0.01, 0.715),
        (0.96, 0.715),
        (0.995, 0.725),
        (1.00, 0.738),
        (0.995, 0.752),
        (0.96, 0.760),
        (0.01, 0.760),
    ]
    for j in range(n_ring + 1):
        th = 2.0 * math.pi * (j / n_ring)
        ct, st = math.cos(th), math.sin(th)
        # Superellipse exponent 0.65 gives elegant boat/stadium executive silhouette
        bx = math.copysign(abs(ct) ** 0.55, ct) * 0.50
        # Slight boat taper toward ends
        end_taper = 1.0 - 0.14 * (abs(bx) / 0.50) ** 2
        by = math.copysign(abs(st) ** 0.72, st) * 0.50 * end_taper
        for i, (rad_s, z) in enumerate(prof):
            pts[i, j] = (bx * rad_s, by * rad_s, z)
    m_top.add_grid(pts, flip=True)

    # Sculpted twin architectural tapered steel-and-walnut pedestal bases
    for px in (-0.28, 0.28):
        m_legs.add_rounded_box(px, 0.0, 0.018, 0.055, 0.30, 0.018, bevel=0.010, n_seg=2)
        m_legs.add_cylinder((px, -0.14, 0.03), (px, -0.09, 0.72), 0.030, 0.024, n_seg=14)
        m_legs.add_cylinder((px, 0.14, 0.03), (px, 0.09, 0.72), 0.030, 0.024, n_seg=14)
    # Central steel under-table spine beam
    m_legs.add_rounded_box(0.0, 0.0, 0.68, 0.32, 0.05, 0.025, bevel=0.010, n_seg=2)

    return {
        "top": m_top.write_obj(out_dir / "boat_table_top.obj"),
        "legs": m_legs.write_obj(out_dir / "boat_table_legs.obj"),
    }


def _build_floor_copier(out_dir: Path) -> dict[str, Any]:
    """Detailed corporate floor multifunction copier/printer facing -Y, grounded at Z=0."""
    m_body = MeshBuilder()
    m_dark = MeshBuilder()

    # Main white/light-grey chassis with subtle beveled edges + paper tray slots
    m_body.add_rounded_box(0.0, 0.0, 0.48, 0.38, 0.34, 0.46, bevel=0.03, n_seg=2)
    # Recessed paper output bin & ADF scanner top unit
    m_body.add_rounded_box(-0.04, 0.0, 1.02, 0.34, 0.32, 0.07, bevel=0.02, n_seg=2)
    m_dark.add_rounded_box(-0.04, 0.0, 1.12, 0.32, 0.28, 0.045, bevel=0.018, n_seg=2)
    # Side finisher tray (+X)
    m_dark.add_rounded_box(0.46, 0.0, 0.74, 0.12, 0.24, 0.015, bevel=0.008, n_seg=2)
    # Front drawer handles + angled control touchscreen console (-Y)
    for dz in (0.18, 0.36, 0.54, 0.70):
        m_dark.add_rounded_box(0.0, -0.345, dz, 0.28, 0.012, 0.012, bevel=0.006, n_seg=2)
    m_dark.add_rounded_box(0.24, -0.38, 0.98, 0.13, 0.08, 0.035, bevel=0.012, n_seg=2)

    return {
        "body": m_body.write_obj(out_dir / "copier_body.obj"),
        "dark": m_dark.write_obj(out_dir / "copier_dark.obj"),
    }


def _build_quadruped_exhibit(out_dir: Path) -> dict[str, Any]:
    """Sleek exhibition quadruped robot sculpture for showroom display plinths, grounded at Z=0."""
    m_body = MeshBuilder()
    m_accent = MeshBuilder()

    # Rounded aerodynamic robot chassis
    m_body.add_rounded_box(0.0, 0.0, 0.34, 0.32, 0.13, 0.075, bevel=0.045, n_seg=3)
    # Front stereo vision visor + top Mid-360 LiDAR dome
    m_accent.add_rounded_box(0.31, 0.0, 0.345, 0.03, 0.09, 0.035, bevel=0.015, n_seg=2)
    m_accent.add_cylinder((0.20, 0.0, 0.41), (0.20, 0.0, 0.49), 0.048, 0.044, n_seg=18)
    # 4 articulated robotic legs (thigh + shin + rubber foot)
    for sx in (-0.22, 0.22):
        for sy in (-0.145, 0.145):
            hip = (sx, sy, 0.34)
            knee = (sx - 0.05, sy * 1.06, 0.18)
            foot = (sx + 0.02, sy * 1.02, 0.025)
            m_accent.add_cylinder((sx, sy * 0.85, 0.34), (sx, sy * 1.05, 0.34), 0.046, 0.046, n_seg=14)
            m_body.add_curved_tube([hip, knee], radius=0.026, n_ring=10)
            m_accent.add_curved_tube([knee, foot], radius=0.018, n_ring=10)
            m_accent.add_rounded_box(foot[0], foot[1], 0.024, 0.028, 0.024, 0.024, bevel=0.016, n_seg=2)

    return {
        "chassis": m_body.write_obj(out_dir / "exhibit_chassis.obj"),
        "accent": m_accent.write_obj(out_dir / "exhibit_accent.obj"),
    }


def _build_server_rack_42u(out_dir: Path) -> dict[str, Any]:
    """Crisp industrial 42U data-center server cabinet (2.0m x 1.5m x 2.15m) with steel corner rails, side vents & top fans."""
    m_shell = MeshBuilder()
    m_trim = MeshBuilder()

    # Crisp chamfered industrial steel enclosure (bevel=0.012 -> sharp architectural silhouette, zero pillow look!)
    m_shell.add_rounded_box(0.0, 0.0, 1.07, 0.94, 0.72, 1.05, bevel=0.012, n_seg=1)
    # 4 brushed-steel structural corner posts + top/bottom edge rails
    for sx in (-0.95, 0.95):
        for sy in (-0.725, 0.725):
            m_trim.add_rounded_box(sx, sy, 1.07, 0.025, 0.025, 1.06, bevel=0.005, n_seg=1)
    for sz in (0.04, 2.10):
        m_trim.add_rounded_box(0.0, -0.73, sz, 0.95, 0.022, 0.032, bevel=0.005, n_seg=1)
        m_trim.add_rounded_box(0.0, 0.73, sz, 0.95, 0.022, 0.032, bevel=0.005, n_seg=1)
    # Side horizontal brushed-steel cooling louver ribs along -Y and +Y panels
    for sy in (-0.732, 0.732):
        for fz in (0.32, 0.62, 0.92, 1.22, 1.52, 1.82):
            m_trim.add_rounded_box(0.0, sy, fz, 0.78, 0.014, 0.018, bevel=0.004, n_seg=1)
    # Top twin circular exhaust fan shrouds + cable management bridge
    for fy in (-0.36, 0.36):
        m_trim.add_cylinder((0.0, fy, 2.12), (0.0, fy, 2.20), 0.24, 0.23, n_seg=20)
    m_trim.add_rounded_box(0.0, 0.0, 2.16, 0.34, 0.68, 0.035, bevel=0.006, n_seg=1)

    return {
        "shell": m_shell.write_obj(out_dir / "server_rack_shell.obj"),
        "trim": m_trim.write_obj(out_dir / "server_rack_trim.obj"),
    }


def _build_pastry_platter(out_dir: Path) -> dict[str, Any]:
    """Curved croissants, artisan pastries & muffins inside café glass showcase."""
    m_pastry = MeshBuilder()
    # Curved croissant crescents & golden muffins across 2 display rows
    for py in (-0.42, -0.14, 0.14, 0.42):
        # Lower shelf curved croissant
        m_pastry.add_curved_tube(
            [(-0.08, py - 0.07, 0.03), (0.02, py, 0.055), (-0.08, py + 0.07, 0.03)],
            radius=0.034,
            n_ring=10,
        )
        # Upper shelf domed artisan pastry / muffin
        m_pastry.add_cylinder((0.0, py, 0.24), (0.0, py, 0.30), 0.048, 0.062, n_seg=14)
        m_pastry.add_rounded_box(0.0, py, 0.315, 0.064, 0.064, 0.028, bevel=0.024, n_seg=2)
    return {"pastry": m_pastry.write_obj(out_dir / "cafe_pastries.obj")}


def _build_first_aid_kit(out_dir: Path) -> dict[str, Any]:
    """Wall/bench medical first-aid kit box facing -Y, grounded at Z=0."""
    m_body = MeshBuilder()
    m_cross = MeshBuilder()
    m_body.add_rounded_box(0.0, 0.0, 0.13, 0.16, 0.06, 0.13, bevel=0.016, n_seg=2)
    m_body.add_curved_tube([(-0.05, 0.0, 0.26), (-0.04, 0.0, 0.29), (0.04, 0.0, 0.29), (0.05, 0.0, 0.26)], 0.011, 8)
    # Raised crisp white cross emblem on both -Y and +Y faces so visible from either side
    for sy in (-0.062, 0.062):
        m_cross.add_rounded_box(0.0, sy, 0.13, 0.022, 0.008, 0.066, bevel=0.003, n_seg=1)
        m_cross.add_rounded_box(0.0, sy, 0.13, 0.066, 0.008, 0.022, bevel=0.003, n_seg=1)
    return {
        "body": m_body.write_obj(out_dir / "first_aid_body.obj"),
        "cross": m_cross.write_obj(out_dir / "first_aid_cross.obj"),
    }


def _build_traffic_cone(out_dir: Path) -> dict[str, Any]:
    """Weighted-base safety traffic cone (0.58m tall) with raised white reflective bands."""
    m_body = MeshBuilder()
    m_stripe = MeshBuilder()
    m_body.add_rounded_box(0.0, 0.0, 0.022, 0.165, 0.165, 0.022, bevel=0.008, n_seg=1)
    m_body.add_cylinder((0.0, 0.0, 0.040), (0.0, 0.0, 0.575), 0.125, 0.030, n_seg=24)
    m_stripe.add_cylinder((0.0, 0.0, 0.24), (0.0, 0.0, 0.32), 0.094, 0.080, n_seg=24, caps=False)
    m_stripe.add_cylinder((0.0, 0.0, 0.40), (0.0, 0.0, 0.46), 0.066, 0.055, n_seg=24, caps=False)
    return {
        "body": m_body.write_obj(out_dir / "traffic_cone_body.obj"),
        "stripe": m_stripe.write_obj(out_dir / "traffic_cone_stripe.obj"),
    }


def _build_hard_hat(out_dir: Path) -> dict[str, Any]:
    """Sculpted safety hard hat helmet facing +X, grounded at Z=0."""
    m_shell = MeshBuilder()
    n_lat, n_lon = 10, 24
    pts = np.zeros((n_lat + 1, n_lon + 1, 3), dtype=np.float64)
    for i in range(n_lat + 1):
        phi = (0.5 * math.pi) * (i / n_lat)
        cp, sp = math.cos(phi), math.sin(phi)
        for j in range(n_lon + 1):
            th = 2.0 * math.pi * (j / n_lon)
            ct, st = math.cos(th), math.sin(th)
            brim = 1.0 + (0.28 * max(0.0, ct) if i <= 1 else 0.0)
            flare = 1.12 if i == 0 else 1.0
            rx = 0.125 * cp * flare * brim
            ry = 0.105 * cp * flare
            rz = 0.145 * sp + (0.012 if abs(st) < 0.16 and phi > 0.35 else 0.0)
            pts[i, j] = (rx * ct, ry * st, max(0.0, rz))
    m_shell.add_grid(pts)
    return {"shell": m_shell.write_obj(out_dir / "hard_hat_shell.obj")}


def _build_backpack(out_dir: Path) -> dict[str, Any]:
    """Upright commuter backpack grounded at Z=0, front pocket facing +X."""
    m_body = MeshBuilder()
    m_trim = MeshBuilder()
    m_body.add_rounded_box(0.0, 0.0, 0.215, 0.095, 0.155, 0.215, bevel=0.055, n_seg=3)
    m_body.add_rounded_box(0.095, 0.0, 0.145, 0.036, 0.120, 0.115, bevel=0.024, n_seg=2)
    m_trim.add_curved_tube([(-0.02, -0.045, 0.425), (-0.02, 0.0, 0.468), (-0.02, 0.045, 0.425)], 0.012, 8)
    for sy in (-0.075, 0.075):
        m_trim.add_curved_tube([(-0.075, sy, 0.385), (-0.125, sy, 0.24), (-0.095, sy, 0.05)], 0.018, 8)
    m_trim.add_rounded_box(0.115, 0.0, 0.22, 0.014, 0.088, 0.010, bevel=0.004, n_seg=1)
    return {
        "body": m_body.write_obj(out_dir / "backpack_body.obj"),
        "trim": m_trim.write_obj(out_dir / "backpack_trim.obj"),
    }


def _build_cable_reel(out_dir: Path) -> dict[str, Any]:
    """Industrial orange/steel extension cord reel drum grounded at Z=0."""
    m_drum = MeshBuilder()
    m_frame = MeshBuilder()
    for sx in (-0.085, 0.085):
        m_drum.add_cylinder((sx - 0.012, 0.0, 0.205), (sx + 0.012, 0.0, 0.205), 0.16, 0.16, n_seg=24)
    m_frame.add_cylinder((-0.075, 0.0, 0.205), (0.075, 0.0, 0.205), 0.125, 0.125, n_seg=24)
    m_frame.add_curved_tube(
        [(0.0, -0.145, 0.016), (0.0, -0.175, 0.09), (0.0, -0.145, 0.29),
         (0.0, -0.055, 0.395), (0.0, 0.055, 0.395), (0.0, 0.145, 0.29),
         (0.0, 0.175, 0.09), (0.0, 0.145, 0.016), (0.0, -0.145, 0.016)],
        radius=0.014,
        n_ring=8,
    )
    return {
        "drum": m_drum.write_obj(out_dir / "cable_reel_drum.obj"),
        "frame": m_frame.write_obj(out_dir / "cable_reel_frame.obj"),
    }


def _build_wall_clock_face(out_dir: Path) -> dict[str, Any]:
    """Circular analog clock dial disc (r=0.195m) + aluminum bezel rim (r=0.215m) facing -Y."""
    mb = MeshBuilder()
    mr = MeshBuilder()
    segs = 40
    mb.verts.append((0.0, 0.0, 0.0))
    mb.uvs.append((0.5, 0.5))
    for i in range(segs):
        a = 2.0 * math.pi * (i / segs)
        x, z = 0.195 * math.cos(a), 0.195 * math.sin(a)
        mb.verts.append((x, 0.0, z))
        mb.uvs.append((0.5 + 0.5 * math.cos(a), 0.5 + 0.5 * math.sin(a)))
    for i in range(segs):
        nxt = 1 + ((i + 1) % segs)
        mb.tris.append((0, 1 + i, nxt))
    mr.add_cylinder((0.0, 0.004, 0.0), (0.0, 0.044, 0.0), 0.215, 0.215, n_seg=40)
    return {
        "face": mb.write_obj(out_dir / "wall_clock_face.obj"),
        "rim": mr.write_obj(out_dir / "wall_clock_rim.obj"),
    }


def build_all_custom_meshes(out_dir: Path = CUSTOM_MESH_DIR) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    return {
        "ergo_chair": _build_ergo_chair(out_dir),
        "curved_monitor": _build_curved_monitor(out_dir),
        "espresso_machine": _build_espresso_machine(out_dir),
        "boat_table": _build_boat_conference_table(out_dir),
        "floor_copier": _build_floor_copier(out_dir),
        "quadruped_exhibit": _build_quadruped_exhibit(out_dir),
        "server_rack_42u": _build_server_rack_42u(out_dir),
        "pastry_platter": _build_pastry_platter(out_dir),
        "first_aid_kit": _build_first_aid_kit(out_dir),
        "traffic_cone": _build_traffic_cone(out_dir),
        "hard_hat": _build_hard_hat(out_dir),
        "backpack": _build_backpack(out_dir),
        "cable_reel": _build_cable_reel(out_dir),
        "wall_clock_face": _build_wall_clock_face(out_dir),
    }


if __name__ == "__main__":
    info = build_all_custom_meshes()
    print("Built custom curved office meshes:", {k: {p: v["tris"] for p, v in d.items()} for k, d in info.items()})
