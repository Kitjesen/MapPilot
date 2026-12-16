#!/usr/bin/env python3
"""Generate the detailed 60m x 50m (3,000 m2) full-floor Grade-A corporate office MuJoCo world.

Architecture & Simulation Contract:
- Primary solid structures & main furniture keep clean bounding-box collision (`contype="1"`)
  so MuJoCo physics, Mid-360 raycast LiDAR, and same-source OctoMap stay fast and accurate.
- High-detail architectural finishes, frosted glass bands, open door leaves, ergonomic chair
  frames, dual monitors, keyboards, mugs, books, espresso barware, ramp handrails, botanical
  foliage clusters, and signage use `group="2" contype="0" conaffinity="0"`, which MuJoCoEngine
  automatically strips during headless physics-only runs and renders in full fidelity in
  interactive viewer, onboard RGB camera, and offscreen studio videos.

Layout (x in [0, 60], y in [0, 50]):
- Primary Spine:
  * South Main Boulevard: y in [13.5, 17.5] (4.0 m wide)
  * North Main Boulevard: y in [32.5, 36.5] (4.0 m wide)
  * West Avenue:          x in [16.0, 19.5] (3.5 m wide)
  * East Avenue:          x in [40.5, 44.0] (3.5 m wide)
- 9 Architectural Zones:
  1. SW (0..16,  0..13.5):  Grand Reception, Elevator Core & Visitor Lounge (Home Base)
  2. SC (19.5..40.5, 0..13.5): Flagship Glass "Horizon" Boardroom + Atlas & Nova Meeting Rooms
  3. SE (44..60, 0..13.5):  Robotics Showroom & Secondary Fast-Charge Lab
  4. MW (0..16,  17.5..32.5): Cafe, Espresso Bar & Collaborative Town-Hall Pantry
  5. MC (19.5..40.5, 17.5..32.5): Open Engineering Bullpen (6x 4-seat workstation pods)
  6. ME (44..60, 17.5..32.5): Design & Hardware Prototyping Studio
  7. NW (0..16,  36.5..50): Executive CEO Suite & Quiet Library / Focus Wing
  8. NC (19.5..40.5, 36.5..50): Raised-Floor Server Room (+0.12 m + 6% ADA ramp) & IT NOC
  9. NE (44..60, 36.5..50): HR, Print Hub & Mailroom
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

PKG_DIR = Path(__file__).resolve().parent
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from generate_office_textures import generate_all_textures  # noqa: E402

XML_OUT = PKG_DIR / "physics" / "office_floor_3000m2.xml"
META_OUT = PKG_DIR / "layout_metadata.json"
TEX_DIR = PKG_DIR / "textures"

FLOOR_W = 60.0
FLOOR_H = 50.0
WALL_H = 2.85
WALL_T = 0.16


class OfficeBuilder:
    def __init__(self) -> None:
        self.geoms: list[str] = []
        self.solid_boxes: list[tuple[str, float, float, float, float, float, float]] = []
        self._seq = 0

    def _uid(self, prefix: str) -> str:
        self._seq += 1
        return f"{prefix}_{self._seq:04d}"

    def box(
        self,
        name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        z0: float,
        z1: float,
        material: str,
        *,
        solid: bool = True,
        euler: tuple[float, float, float] | None = None,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cx = 0.5 * (x0 + x1)
        cy = 0.5 * (y0 + y1)
        cz = 0.5 * (z0 + z1)
        sx = 0.5 * abs(x1 - x0)
        sy = 0.5 * abs(y1 - y0)
        sz = 0.5 * abs(z1 - z0)
        if sx <= 1e-4 or sy <= 1e-4 or sz <= 1e-4:
            return
        self.box_center(
            name,
            (cx, cy, cz),
            (sx, sy, sz),
            material,
            solid=solid,
            euler=euler,
            condim=condim,
            group=group,
        )

    def box_center(
        self,
        name: str,
        pos: tuple[float, float, float],
        size: tuple[float, float, float],
        material: str,
        *,
        solid: bool = True,
        euler: tuple[float, float, float] | None = None,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cx, cy, cz = pos
        sx, sy, sz = size
        euler_attr = (
            f' euler="{euler[0]:.6f} {euler[1]:.6f} {euler[2]:.6f}"'
            if euler is not None
            else ""
        )
        if solid:
            col = f'contype="1" conaffinity="1" condim="{condim}"'
            grp_attr = f' group="{group}"' if group is not None else ""
            if euler is None and (cz + sz) > 0.14 and (cz - sz) < 1.8:
                self.solid_boxes.append((name, cx - sx, cy - sy, cx + sx, cy + sy, cz - sz, cz + sz))
        else:
            g_id = 2 if group is None else group
            col = f'group="{g_id}" contype="0" conaffinity="0"'
            grp_attr = ""
        self.geoms.append(
            f'    <geom name="{name}" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f'{euler_attr} size="{sx:.4f} {sy:.4f} {sz:.4f}" material="{material}"{grp_attr} {col}/>'
        )

    def cyl(
        self,
        name: str,
        cx: float,
        cy: float,
        z0: float,
        z1: float,
        radius: float,
        material: str,
        *,
        solid: bool = True,
        condim: int = 3,
        group: int | None = None,
    ) -> None:
        cz = 0.5 * (z0 + z1)
        hz = 0.5 * abs(z1 - z0)
        if hz <= 1e-4 or radius <= 1e-4:
            return
        if solid:
            col = f'contype="1" conaffinity="1" condim="{condim}"'
            grp_attr = f' group="{group}"' if group is not None else ""
            if z1 > 0.14 and z0 < 1.8:
                self.solid_boxes.append(
                    (name, cx - radius, cy - radius, cx + radius, cy + radius, z0, z1)
                )
        else:
            g_id = 2 if group is None else group
            col = f'group="{g_id}" contype="0" conaffinity="0"'
            grp_attr = ""
        self.geoms.append(
            f'    <geom name="{name}" type="cylinder" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f' size="{radius:.4f} {hz:.4f}" material="{material}"{grp_attr} {col}/>'
        )

    def sphere(
        self,
        name: str,
        pos: tuple[float, float, float],
        radius: float,
        material: str,
        *,
        group: int = 2,
    ) -> None:
        if radius <= 1e-4:
            return
        cx, cy, cz = pos
        self.geoms.append(
            f'    <geom name="{name}" type="sphere" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f' size="{radius:.4f}" material="{material}" group="{group}" contype="0" conaffinity="0"/>'
        )

    def capsule(
        self,
        name: str,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        radius: float,
        material: str,
        *,
        group: int = 2,
    ) -> None:
        if math.dist(p0, p1) <= 1e-4 or radius <= 1e-4:
            return
        self.geoms.append(
            f'    <geom name="{name}" type="capsule"'
            f' fromto="{p0[0]:.4f} {p0[1]:.4f} {p0[2]:.4f} {p1[0]:.4f} {p1[1]:.4f} {p1[2]:.4f}"'
            f' size="{radius:.4f}" material="{material}" group="{group}" contype="0" conaffinity="0"/>'
        )

    # -------------------------------------------------------------------------
    # Architectural Walls, Glass Partitions & Columns
    # -------------------------------------------------------------------------
    def wall_h(
        self,
        prefix: str,
        y: float,
        x0: float,
        x1: float,
        *,
        doors: list[tuple[float, float]] = (),
        glass: bool = False,
        height: float = WALL_H,
        thick: float = WALL_T,
        mat: str | None = None,
    ) -> None:
        """Horizontal (East-West) wall along y from x0 to x1 with door openings [(dx0, dx1), ...]."""
        spans: list[tuple[float, float]] = []
        cur = x0
        for dx0, dx1 in sorted(doors):
            if dx0 > cur + 0.05:
                spans.append((cur, dx0))
            # Door header lintel above 2.30 m (solid above robot clearance)
            self.box(
                self._uid(f"{prefix}_lintel"),
                dx0,
                y - thick * 0.5,
                dx1,
                y + thick * 0.5,
                2.30,
                height,
                "mullion_dark" if glass else "wall_plaster",
                solid=True,
            )
            # Brushed aluminum door jamb frames + flush floor threshold strip (visual)
            for jx in (dx0, dx1):
                self.box(
                    self._uid(f"{prefix}_jamb"),
                    jx - 0.035,
                    y - thick * 0.54,
                    jx + 0.035,
                    y + thick * 0.54,
                    0.0,
                    2.32,
                    "mullion_dark",
                    solid=False,
                )
            self.box(
                self._uid(f"{prefix}_thresh"),
                dx0,
                y - 0.08,
                dx1,
                y + 0.08,
                -0.001,
                0.004,
                "brass_trim",
                solid=False,
            )
            # Subtle brushed steel overhead door transom rail
            self.box(
                self._uid(f"{prefix}_headbar"),
                dx0,
                y - thick * 0.54,
                dx1,
                y + thick * 0.54,
                2.27,
                2.33,
                "metal_steel",
                solid=False,
            )
            cur = max(cur, dx1)
        if cur < x1 - 0.05:
            spans.append((cur, x1))

        for sx0, sx1 in spans:
            if glass:
                self.box(
                    self._uid(f"{prefix}_gl_base"),
                    sx0,
                    y - 0.055,
                    sx1,
                    y + 0.055,
                    0.0,
                    0.12,
                    "mullion_dark",
                    solid=True,
                )
                self.box(
                    self._uid(f"{prefix}_gl_pane"),
                    sx0,
                    y - 0.03,
                    sx1,
                    y + 0.03,
                    0.12,
                    height - 0.10,
                    "glass_wall",
                    solid=True,
                )
                # Signature Grade-A frosted privacy film waist band (z=1.02..1.38m)
                self.box(
                    self._uid(f"{prefix}_gl_frost"),
                    sx0 + 0.03,
                    y - 0.033,
                    sx1 - 0.03,
                    y + 0.033,
                    1.02,
                    1.38,
                    "glass_frosted",
                    solid=False,
                )
                # Fine hairline accent stripes above & below frosted band
                for hz in (0.98, 1.42):
                    self.box(
                        self._uid(f"{prefix}_gl_line"),
                        sx0 + 0.03,
                        y - 0.034,
                        sx1 - 0.03,
                        y + 0.034,
                        hz,
                        hz + 0.018,
                        "glass_frosted",
                        solid=False,
                    )
                self.box(
                    self._uid(f"{prefix}_gl_top"),
                    sx0,
                    y - 0.055,
                    sx1,
                    y + 0.055,
                    height - 0.10,
                    height,
                    "mullion_dark",
                    solid=True,
                )
                span_len = sx1 - sx0
                n_mul = max(1, int(round(span_len / 1.75)))
                for k in range(n_mul + 1):
                    mx = sx0 + (k / n_mul) * span_len
                    self.box(
                        self._uid(f"{prefix}_mul"),
                        mx - 0.035,
                        y - 0.056,
                        mx + 0.035,
                        y + 0.056,
                        0.0,
                        height,
                        "mullion_dark",
                        solid=False,
                    )
            else:
                self.box(
                    self._uid(prefix),
                    sx0,
                    y - thick * 0.5,
                    sx1,
                    y + thick * 0.5,
                    0.0,
                    height,
                    mat or "wall_plaster",
                    solid=True,
                )
                self.box(
                    self._uid(f"{prefix}_trim"),
                    sx0,
                    y - thick * 0.5 - 0.010,
                    sx1,
                    y + thick * 0.5 + 0.010,
                    0.0,
                    0.10,
                    "mullion_dark",
                    solid=False,
                )
                self.box(
                    self._uid(f"{prefix}_cap"),
                    sx0,
                    y - thick * 0.5 - 0.008,
                    sx1,
                    y + thick * 0.5 + 0.008,
                    height - 0.05,
                    height + 0.01,
                    "mullion_dark",
                    solid=False,
                )

    def wall_v(
        self,
        prefix: str,
        x: float,
        y0: float,
        y1: float,
        *,
        doors: list[tuple[float, float]] = (),
        glass: bool = False,
        height: float = WALL_H,
        thick: float = WALL_T,
        mat: str | None = None,
    ) -> None:
        """Vertical (North-South) wall along x from y0 to y1 with door openings [(dy0, dy1), ...]."""
        spans: list[tuple[float, float]] = []
        cur = y0
        for dy0, dy1 in sorted(doors):
            if dy0 > cur + 0.05:
                spans.append((cur, dy0))
            self.box(
                self._uid(f"{prefix}_lintel"),
                x - thick * 0.5,
                dy0,
                x + thick * 0.5,
                dy1,
                2.30,
                height,
                "mullion_dark" if glass else "wall_plaster",
                solid=True,
            )
            for jy in (dy0, dy1):
                self.box(
                    self._uid(f"{prefix}_jamb"),
                    x - thick * 0.54,
                    jy - 0.035,
                    x + thick * 0.54,
                    jy + 0.035,
                    0.0,
                    2.32,
                    "mullion_dark",
                    solid=False,
                )
            self.box(
                self._uid(f"{prefix}_thresh"),
                x - 0.08,
                dy0,
                x + 0.08,
                dy1,
                -0.001,
                0.004,
                "brass_trim",
                solid=False,
            )
            self.box(
                self._uid(f"{prefix}_headbar"),
                x - thick * 0.54,
                dy0,
                x + thick * 0.54,
                dy1,
                2.27,
                2.33,
                "metal_steel",
                solid=False,
            )
            cur = max(cur, dy1)
        if cur < y1 - 0.05:
            spans.append((cur, y1))

        for sy0, sy1 in spans:
            if glass:
                self.box(
                    self._uid(f"{prefix}_gl_base"),
                    x - 0.055,
                    sy0,
                    x + 0.055,
                    sy1,
                    0.0,
                    0.12,
                    "mullion_dark",
                    solid=True,
                )
                self.box(
                    self._uid(f"{prefix}_gl_pane"),
                    x - 0.03,
                    sy0,
                    x + 0.03,
                    sy1,
                    0.12,
                    height - 0.10,
                    "glass_wall",
                    solid=True,
                )
                self.box(
                    self._uid(f"{prefix}_gl_frost"),
                    x - 0.033,
                    sy0 + 0.03,
                    x + 0.033,
                    sy1 - 0.03,
                    1.02,
                    1.38,
                    "glass_frosted",
                    solid=False,
                )
                for hz in (0.98, 1.42):
                    self.box(
                        self._uid(f"{prefix}_gl_line"),
                        x - 0.034,
                        sy0 + 0.03,
                        x + 0.034,
                        sy1 - 0.03,
                        hz,
                        hz + 0.018,
                        "glass_frosted",
                        solid=False,
                    )
                self.box(
                    self._uid(f"{prefix}_gl_top"),
                    x - 0.055,
                    sy0,
                    x + 0.055,
                    sy1,
                    height - 0.10,
                    height,
                    "mullion_dark",
                    solid=True,
                )
                span_len = sy1 - sy0
                n_mul = max(1, int(round(span_len / 1.75)))
                for k in range(n_mul + 1):
                    my = sy0 + (k / n_mul) * span_len
                    self.box(
                        self._uid(f"{prefix}_mul"),
                        x - 0.056,
                        my - 0.035,
                        x + 0.056,
                        my + 0.035,
                        0.0,
                        height,
                        "mullion_dark",
                        solid=False,
                    )
            else:
                self.box(
                    self._uid(prefix),
                    x - thick * 0.5,
                    sy0,
                    x + thick * 0.5,
                    sy1,
                    0.0,
                    height,
                    mat or "wall_plaster",
                    solid=True,
                )
                self.box(
                    self._uid(f"{prefix}_trim"),
                    x - thick * 0.5 - 0.010,
                    sy0,
                    x + thick * 0.5 + 0.010,
                    sy1,
                    0.0,
                    0.10,
                    "mullion_dark",
                    solid=False,
                )
                self.box(
                    self._uid(f"{prefix}_cap"),
                    x - thick * 0.5 - 0.008,
                    sy0,
                    x + thick * 0.5 + 0.008,
                    sy1,
                    height - 0.05,
                    height + 0.01,
                    "mullion_dark",
                    solid=False,
                )

    def add_column_pier(self, idx: int, cx: float, cy: float, *, fire_cabinet: bool = False) -> None:
        """Architectural structural pier with granite plinth, oak wood reveal, and warm LED edge."""
        # Core solid pier (unchanged 0.48m x 0.48m physics box)
        self.box(
            f"col_pier_{idx:02d}",
            cx - 0.24,
            cy - 0.24,
            cx + 0.24,
            cy + 0.24,
            0.0,
            WALL_H + 0.15,
            "column_concrete",
            solid=True,
        )
        # Chamfered dark granite base plinth & brushed aluminum crown collar
        self.box(
            f"col_plinth_{idx:02d}",
            cx - 0.255,
            cy - 0.255,
            cx + 0.255,
            cy + 0.255,
            0.0,
            0.26,
            "mullion_dark",
            solid=False,
        )
        self.box(
            f"col_collar_{idx:02d}",
            cx - 0.252,
            cy - 0.252,
            cx + 0.252,
            cy + 0.252,
            WALL_H + 0.04,
            WALL_H + 0.15,
            "mullion_dark",
            solid=False,
        )
        # Warm walnut architectural accent inlay vertical panels on all 4 faces
        self.box(
            f"col_wood_x_{idx:02d}",
            cx - 0.248,
            cy - 0.13,
            cx + 0.248,
            cy + 0.13,
            0.30,
            WALL_H,
            "walnut_wood",
            solid=False,
        )
        self.box(
            f"col_wood_y_{idx:02d}",
            cx - 0.13,
            cy - 0.248,
            cx + 0.13,
            cy + 0.248,
            0.30,
            WALL_H,
            "walnut_wood",
            solid=False,
        )
        # Subtle warm-white architectural vertical light strips on corners
        self.box(
            f"col_led_{idx:02d}",
            cx - 0.250,
            cy - 0.015,
            cx + 0.250,
            cy + 0.015,
            0.34,
            WALL_H - 0.08,
            "led_warm",
            solid=False,
        )
        if fire_cabinet:
            # Recessed red fire extinguisher safety cabinet on boulevard-facing pier
            self.box(
                f"col_fire_{idx:02d}",
                cx - 0.14,
                cy - 0.265,
                cx + 0.14,
                cy - 0.24,
                0.78,
                1.48,
                "accent_crimson",
                solid=False,
            )
            self.box(
                f"col_fire_win_{idx:02d}",
                cx - 0.08,
                cy - 0.268,
                cx + 0.08,
                cy - 0.264,
                0.96,
                1.38,
                "glass_wall",
                solid=False,
            )

    # -------------------------------------------------------------------------
    # Detailed Multi-Part Furniture & Botanical Helpers
    # -------------------------------------------------------------------------
    def add_ergonomic_chair(
        self,
        prefix: str,
        cx: float,
        cy: float,
        back_dir: str,
        *,
        solid: bool = True,
        mat_seat: str = "chair_charcoal",
    ) -> None:
        """Detailed 5-star swivel office chair with contoured seat, mesh backrest, and armrests.

        `back_dir` is one of 'north' (+y), 'south' (-y), 'east' (+x), 'west' (-x): side where backrest sits.
        """
        if solid:
            # Clean compact collision proxy under seat (same bounding footprint as v1)
            self.box(
                self._uid(f"{prefix}_ch"),
                cx - 0.22,
                cy - 0.21,
                cx + 0.22,
                cy + 0.21,
                0.0,
                0.46,
                "chair_charcoal",
                solid=True,
                group=4,
            )
        # 5-star chrome caster base spokes + central gas cylinder
        self.cyl(self._uid(f"{prefix}_stem"), cx, cy, 0.07, 0.42, 0.028, "metal_chrome", solid=False)
        for k in range(5):
            ang = k * (2.0 * math.pi / 5.0)
            lx = cx + 0.22 * math.cos(ang)
            ly = cy + 0.22 * math.sin(ang)
            self.capsule(self._uid(f"{prefix}_leg"), (cx, cy, 0.08), (lx, ly, 0.045), 0.015, "metal_chrome")
            self.cyl(self._uid(f"{prefix}_whl"), lx, ly, 0.0, 0.042, 0.022, "mullion_dark", solid=False)
        # Upholstered seat pan + cushion top
        self.box(self._uid(f"{prefix}_pan"), cx - 0.22, cy - 0.21, cx + 0.22, cy + 0.21, 0.41, 0.45, "mullion_dark", solid=False)
        self.box(self._uid(f"{prefix}_seat"), cx - 0.23, cy - 0.22, cx + 0.23, cy + 0.22, 0.45, 0.50, mat_seat, solid=False)

        # Curved backrest frame, ergonomic mesh panel, lumbar support & armrests
        if back_dir in ("north", "south"):
            sgn = 1.0 if back_dir == "north" else -1.0
            by = cy + sgn * 0.20
            self.box(self._uid(f"{prefix}_bkf"), cx - 0.21, by - 0.028, cx + 0.21, by + 0.028, 0.49, 0.98, "mullion_dark", solid=False)
            self.box(self._uid(f"{prefix}_bkm"), cx - 0.18, by - 0.032, cx + 0.18, by + 0.032, 0.54, 0.94, mat_seat, solid=False)
            # Spine connector
            self.box(self._uid(f"{prefix}_spn"), cx - 0.035, by - 0.04, cx + 0.035, by + 0.04, 0.42, 0.72, "metal_steel", solid=False)
            # Armrests (left & right along x)
            for sx in (-0.23, 0.23):
                self.box(self._uid(f"{prefix}_arp"), cx + sx - 0.018, cy - 0.03, cx + sx + 0.018, cy + 0.03, 0.45, 0.66, "mullion_dark", solid=False)
                self.box(self._uid(f"{prefix}_arm"), cx + sx - 0.028, cy - 0.14, cx + sx + 0.028, cy + 0.14, 0.65, 0.68, "mullion_dark", solid=False)
        else:
            sgn = 1.0 if back_dir == "east" else -1.0
            bx = cx + sgn * 0.20
            self.box(self._uid(f"{prefix}_bkf"), bx - 0.028, cy - 0.21, bx + 0.028, cy + 0.21, 0.49, 0.98, "mullion_dark", solid=False)
            self.box(self._uid(f"{prefix}_bkm"), bx - 0.032, cy - 0.18, bx + 0.032, cy + 0.18, 0.54, 0.94, mat_seat, solid=False)
            self.box(self._uid(f"{prefix}_spn"), bx - 0.04, cy - 0.035, bx + 0.04, cy + 0.035, 0.42, 0.72, "metal_steel", solid=False)
            for sy in (-0.23, 0.23):
                self.box(self._uid(f"{prefix}_arp"), cx - 0.03, cy + sy - 0.018, cx + 0.03, cy + sy + 0.018, 0.45, 0.66, "mullion_dark", solid=False)
                self.box(self._uid(f"{prefix}_arm"), cx - 0.14, cy + sy - 0.028, cx + 0.14, cy + sy + 0.028, 0.65, 0.68, "mullion_dark", solid=False)

    def add_potted_tree(self, name: str, cx: float, cy: float, r: float = 0.36, tall: bool = True) -> None:
        """Lush multi-stem architectural potted ficus/olive tree in ceramic planter."""
        # Solid stone/ceramic planter pot (preserves exact collision cylinder)
        self.cyl(f"{name}_pot", cx, cy, 0.0, 0.56, r, "planter_stone", solid=True)
        # Decorative brass rim & dark potting soil bed
        self.cyl(f"{name}_rim", cx, cy, 0.54, 0.58, r * 1.04, "brass_trim", solid=False)
        self.cyl(f"{name}_soil", cx, cy, 0.52, 0.565, r * 0.90, "soil_dark", solid=False)
        # Natural forked wooden trunk
        top_h = 1.48 if tall else 1.18
        self.capsule(f"{name}_trk1", (cx, cy, 0.54), (cx + 0.04, cy - 0.03, top_h - 0.18), 0.034, "walnut_wood")
        self.capsule(f"{name}_trk2", (cx, cy, 0.68), (cx - 0.10, cy + 0.08, top_h - 0.30), 0.024, "walnut_wood")
        self.capsule(f"{name}_trk3", (cx + 0.02, cy - 0.02, 0.78), (cx + 0.12, cy + 0.09, top_h - 0.25), 0.022, "walnut_wood")
        # 7 organic layered leaf canopy spheres (three botanical greens)
        canopy = [
            (0.00, 0.00, top_h + 0.06, r * 0.74, "plant_green"),
            (0.16, 0.12, top_h - 0.10, r * 0.62, "plant_dark"),
            (-0.17, 0.11, top_h - 0.14, r * 0.60, "plant_olive"),
            (0.14, -0.15, top_h - 0.20, r * 0.58, "plant_green"),
            (-0.14, -0.14, top_h - 0.24, r * 0.56, "plant_dark"),
            (0.03, 0.04, top_h + 0.22, r * 0.48, "plant_olive"),
            (-0.08, 0.02, top_h - 0.36, r * 0.50, "plant_green"),
        ]
        for k, (ox, oy, oz, rad, mat) in enumerate(canopy, 1):
            self.sphere(f"{name}_fol{k}", (cx + ox, cy + oy, oz), rad, mat)

    def add_planter_box(self, name: str, cx: float, cy: float, hx: float = 0.65, hy: float = 0.22) -> None:
        """Architectural bullpen planter trough with organic multi-cluster foliage."""
        self.box(f"{name}_box", cx - hx, cy - hy, cx + hx, cy + hy, 0.0, 0.76, "planter_stone", solid=True)
        self.box(f"{name}_rim", cx - hx - 0.015, cy - hy - 0.015, cx + hx + 0.015, cy + hy + 0.015, 0.74, 0.78, "mullion_dark", solid=False)
        self.box(f"{name}_soil", cx - hx + 0.04, cy - hy + 0.04, cx + hx - 0.04, cy + hy - 0.04, 0.74, 0.77, "soil_dark", solid=False)
        mats = ("plant_green", "plant_dark", "plant_olive")
        for k in range(5):
            px = (cx - hx + 0.22) + k * ((2.0 * hx - 0.44) / 4.0)
            oy = 0.04 if (k % 2 == 0) else -0.04
            self.sphere(f"{name}_sh{k}a", (px, cy + oy, 0.94 + (k % 2) * 0.05), 0.19, mats[k % 3])
            self.sphere(f"{name}_sh{k}b", (px + 0.06, cy - oy, 1.07 - (k % 2) * 0.03), 0.15, mats[(k + 1) % 3])

    def add_sofa(
        self,
        name: str,
        cx: float,
        cy: float,
        lx: float,
        ly: float,
        facing: str = "north",
        mat: str = "sofa_slate",
    ) -> None:
        """Detailed lounge sofa with walnut base plinth, segmented cushions, armrests & throw pillows."""
        hx, hy = 0.5 * lx, 0.5 * ly
        # Solid collision core (preserves exact clearance footprint)
        self.box(f"{name}_base", cx - hx, cy - hy, cx + hx, cy + hy, 0.0, 0.44, mat, solid=True, group=4)
        if facing == "north":
            self.box(f"{name}_back", cx - hx, cy - hy, cx + hx, cy - hy + 0.22, 0.44, 0.84, mat, solid=True, group=4)
        elif facing == "south":
            self.box(f"{name}_back", cx - hx, cy + hy - 0.22, cx + hx, cy + hy, 0.44, 0.84, mat, solid=True, group=4)
        elif facing == "east":
            self.box(f"{name}_back", cx - hx, cy - hy, cx - hx + 0.22, cy + hy, 0.44, 0.84, mat, solid=True, group=4)
        else:
            self.box(f"{name}_back", cx + hx - 0.22, cy - hy, cx + hx, cy + hy, 0.44, 0.84, mat, solid=True, group=4)

        # Visual multi-part upholstery & walnut legs (group=2)
        for sx in (-hx + 0.08, hx - 0.08):
            for sy in (-hy + 0.08, hy - 0.08):
                self.cyl(self._uid(f"{name}_leg"), cx + sx, cy + sy, 0.0, 0.13, 0.03, "walnut_wood", solid=False)
        self.box(f"{name}_plinth", cx - hx + 0.02, cy - hy + 0.02, cx + hx - 0.02, cy + hy - 0.02, 0.13, 0.27, "walnut_wood", solid=False)

        n_cush = 3 if max(lx, ly) >= 2.5 else 2
        if facing in ("north", "south"):
            sgn = -1.0 if facing == "north" else 1.0
            # Side armrests
            self.box(f"{name}_arml", cx - hx, cy - hy, cx - hx + 0.17, cy + hy, 0.25, 0.66, mat, solid=False)
            self.box(f"{name}_armr", cx + hx - 0.17, cy - hy, cx + hx, cy + hy, 0.25, 0.66, mat, solid=False)
            # Back frame
            by0 = cy - hy if facing == "north" else cy + hy - 0.21
            by1 = by0 + 0.21
            self.box(f"{name}_bkf", cx - hx, by0, cx + hx, by1, 0.26, 0.85, mat, solid=False)
            inner_l = lx - 0.38
            cw = inner_l / n_cush
            for k in range(n_cush):
                x0 = (cx - 0.5 * inner_l) + k * cw + 0.015
                x1 = x0 + cw - 0.03
                self.box(f"{name}_cush{k}", x0, cy - hy + 0.03, x1, cy + hy - 0.03, 0.27, 0.45, mat, solid=False)
                # Back cushion
                bc0 = (cy - hy + 0.18) if facing == "north" else (cy + hy - 0.34)
                self.box(f"{name}_bc{k}", x0 + 0.02, bc0, x1 - 0.02, bc0 + 0.16, 0.45, 0.82, mat, solid=False)
            # Contrasting accent throw pillows
            py = (cy - hy + 0.34) if facing == "north" else (cy + hy - 0.34)
            self.box_center(f"{name}_pil1", (cx - hx + 0.36, py, 0.57), (0.17, 0.07, 0.16), "pillow_terracotta", solid=False, euler=(0.18 * sgn, 0.0, 0.25))
            self.box_center(f"{name}_pil2", (cx + hx - 0.36, py, 0.57), (0.17, 0.07, 0.16), "pillow_cream", solid=False, euler=(0.18 * sgn, 0.0, -0.25))
        else:
            sgn = -1.0 if facing == "east" else 1.0
            self.box(f"{name}_arml", cx - hx, cy - hy, cx + hx, cy - hy + 0.17, 0.25, 0.66, mat, solid=False)
            self.box(f"{name}_armr", cx - hx, cy + hy - 0.17, cx + hx, cy + hy, 0.25, 0.66, mat, solid=False)
            bx0 = cx - hx if facing == "east" else cx + hx - 0.21
            bx1 = bx0 + 0.21
            self.box(f"{name}_bkf", bx0, cy - hy, bx1, cy + hy, 0.26, 0.85, mat, solid=False)
            inner_l = ly - 0.38
            cw = inner_l / n_cush
            for k in range(n_cush):
                y0 = (cy - 0.5 * inner_l) + k * cw + 0.015
                y1 = y0 + cw - 0.03
                self.box(f"{name}_cush{k}", cx - hx + 0.03, y0, cx + hx - 0.03, y1, 0.27, 0.45, mat, solid=False)
                bc0 = (cx - hx + 0.18) if facing == "east" else (cx + hx - 0.34)
                self.box(f"{name}_bc{k}", bc0, y0 + 0.02, bc0 + 0.16, y1 - 0.02, 0.45, 0.82, mat, solid=False)
            px = (cx - hx + 0.34) if facing == "east" else (cx + hx - 0.34)
            self.box_center(f"{name}_pil1", (px, cy - hy + 0.36, 0.57), (0.07, 0.17, 0.16), "pillow_terracotta", solid=False, euler=(0.0, -0.18 * sgn, 0.22))
            self.box_center(f"{name}_pil2", (px, cy + hy - 0.36, 0.57), (0.07, 0.17, 0.16), "pillow_cream", solid=False, euler=(0.0, -0.18 * sgn, -0.22))

    def add_workstation_pod(self, name: str, cx: float, cy: float) -> None:
        """4-seat back-to-back engineering workstation desk cluster with dual screens, peripherals & pedestals."""
        # Invisible solid collision hull matching v1 footprint (exact same physics/OctoMap!)
        self.box(f"{name}_body", cx - 1.60, cy - 0.72, cx + 1.60, cy + 0.72, 0.0, 0.72, "desk_frame", solid=True, group=4)
        # Visual open steel A-frame leg trestles + under-desk cable modesty tray
        for lx in (cx - 1.54, cx, cx + 1.54):
            self.box(self._uid(f"{name}_leg_n"), lx - 0.025, cy + 0.64, lx + 0.025, cy + 0.70, 0.0, 0.72, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_leg_s"), lx - 0.025, cy - 0.70, lx + 0.025, cy - 0.64, 0.0, 0.72, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_leg_b"), lx - 0.022, cy - 0.68, lx + 0.022, cy + 0.68, 0.06, 0.10, "desk_frame", solid=False)
            self.box(self._uid(f"{name}_leg_t"), lx - 0.025, cy - 0.68, lx + 0.025, cy + 0.68, 0.67, 0.72, "desk_frame", solid=False)
        self.box(f"{name}_tray", cx - 1.52, cy - 0.09, cx + 1.52, cy + 0.09, 0.54, 0.70, "mullion_dark", solid=False)
        # 4 rolling under-desk drawer pedestals tucked cleanly inside corners
        for px in (cx - 1.32, cx + 1.32):
            for py in (cy - 0.45, cy + 0.45):
                self.box(self._uid(f"{name}_ped"), px - 0.19, py - 0.22, px + 0.19, py + 0.22, 0.04, 0.62, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_pedh"), px - 0.14, py - 0.225, px + 0.14, py + 0.225, 0.46, 0.48, "metal_steel", solid=False)
        # Textured warm oak desktop surface with crisp chamfered trim
        self.box(f"{name}_top", cx - 1.62, cy - 0.74, cx + 1.62, cy + 0.74, 0.72, 0.76, "oak_wood", solid=False)
        # Acoustic blue-slate felt center divider + brushed aluminum top rail
        self.box(f"{name}_div", cx - 1.55, cy - 0.03, cx + 1.55, cy + 0.03, 0.76, 1.18, "felt_blue", solid=True)
        self.box(f"{name}_divtop", cx - 1.56, cy - 0.036, cx + 1.56, cy + 0.036, 1.17, 1.20, "metal_steel", solid=False)

        mug_mats = ("ceramic_white", "pillow_terracotta", "accent_teal", "ceramic_white")
        seat_i = 0
        for dx in (-0.80, 0.80):
            for sgn in (-1.0, 1.0):
                seat_i += 1
                sx = cx + dx
                my = cy + sgn * 0.17
                # Dual developer monitors on aluminum stand (main ultrawide + side portrait screen)
                self.box(self._uid(f"{name}_mst"), sx - 0.03, my - 0.03, sx + 0.03, my + 0.03, 0.76, 1.02, "metal_steel", solid=False)
                self.box(self._uid(f"{name}_mbas"), sx - 0.11, my - 0.07, sx + 0.11, my + 0.07, 0.76, 0.78, "mullion_dark", solid=False)
                # Main ultrawide monitor bezel + glowing IDE display face
                self.box(self._uid(f"{name}_mon"), sx - 0.34, my - 0.022, sx + 0.18, my + 0.022, 0.87, 1.18, "mullion_dark", solid=False)
                face_y = my + sgn * 0.023
                self.box(self._uid(f"{name}_scr"), sx - 0.32, face_y - 0.004, sx + 0.16, face_y + 0.004, 0.89, 1.16, "ide_screen_mat", solid=False)
                # Secondary compact monitor angled gently beside it
                self.box(self._uid(f"{name}_mon2"), sx + 0.21, my - 0.020, sx + 0.46, my + 0.020, 0.87, 1.17, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_scr2"), sx + 0.23, face_y - 0.004, sx + 0.44, face_y + 0.004, 0.89, 1.15, "ide_screen_mat", solid=False)
                # Desk mat, slim keyboard & mouse
                ky = cy + sgn * 0.44
                self.box(self._uid(f"{name}_pad"), sx - 0.36, ky - 0.13, sx + 0.28, ky + 0.13, 0.76, 0.766, "mullion_dark", solid=False)
                self.box(self._uid(f"{name}_kbd"), sx - 0.22, ky - 0.06, sx + 0.10, ky + 0.06, 0.766, 0.784, "chair_charcoal", solid=False)
                self.box(self._uid(f"{name}_mse"), sx + 0.17, ky - 0.04, sx + 0.23, ky + 0.04, 0.766, 0.785, "metal_steel", solid=False)
                # Ceramic coffee mug on desk corner
                self.cyl(self._uid(f"{name}_mug"), sx - 0.46, cy + sgn * 0.48, 0.76, 0.85, 0.036, mug_mats[seat_i % 4], solid=False)
                # Warm brass desk lamp on alternating stations
                if seat_i % 2 == 1:
                    lx = sx + 0.50
                    ly = cy + sgn * 0.24
                    self.cyl(self._uid(f"{name}_lpb"), lx, ly, 0.76, 0.78, 0.06, "brass_trim", solid=False)
                    self.capsule(self._uid(f"{name}_lpa"), (lx, ly, 0.78), (lx - 0.06, ly + sgn * 0.08, 1.08), 0.012, "brass_trim")
                    self.cyl(self._uid(f"{name}_lph"), lx - 0.08, ly + sgn * 0.10, 1.04, 1.09, 0.055, "led_warm", solid=False)
                # Upgraded 5-star ergonomic swivel chair
                cy_ch = cy + sgn * 0.96
                self.add_ergonomic_chair(
                    f"{name}_s{seat_i}",
                    sx,
                    cy_ch,
                    back_dir="north" if sgn > 0 else "south",
                    solid=True,
                )

    def add_conference_table(
        self,
        name: str,
        cx: float,
        cy: float,
        lx: float,
        ly: float,
        seats_per_side: int,
        *,
        mat: str = "walnut_wood",
    ) -> None:
        """Detailed executive conference table with aluminum AV cable hub, speakerphone, laptops & swivel chairs."""
        hx, hy = 0.5 * lx, 0.5 * ly
        # Solid structural base & tabletop (preserves exact physics/OctoMap bounds)
        self.box(f"{name}_ped", cx - hx * 0.82, cy - hy * 0.76, cx + hx * 0.82, cy + hy * 0.76, 0.0, 0.72, "desk_frame", solid=True, group=4)
        self.box(f"{name}_top", cx - hx, cy - hy, cx + hx, cy + hy, 0.72, 0.76, mat, solid=True)
        # Visual sculpted architectural dual pedestal columns & brushed aluminum base plates
        for px in (cx - hx * 0.55, cx + hx * 0.55):
            self.box(self._uid(f"{name}_col"), px - 0.18, cy - hy * 0.42, px + 0.18, cy + hy * 0.42, 0.04, 0.72, "mullion_dark", solid=False)
            self.box(self._uid(f"{name}_foot"), px - 0.24, cy - hy * 0.58, px + 0.24, cy + hy * 0.58, 0.0, 0.04, "metal_steel", solid=False)
        # Beveled dark edge band + recessed central AV power/HDMI hub box
        self.box(f"{name}_avbox", cx - hx * 0.42, cy - 0.11, cx + hx * 0.42, cy + 0.11, 0.755, 0.768, "metal_steel", solid=False)
        # Conference speakerphone puck with subtle cyan status ring
        self.cyl(f"{name}_spkr", cx, cy, 0.768, 0.805, 0.11, "mullion_dark", solid=False)
        self.cyl(f"{name}_spkr_l", cx, cy, 0.802, 0.812, 0.075, "led_cyan", solid=False)

        if seats_per_side > 0:
            step = lx / (seats_per_side + 0.6)
            start = cx - 0.5 * step * (seats_per_side - 1)
            for i in range(seats_per_side):
                sx = start + i * step
                for sgn in (-1.0, 1.0):
                    # Notebook / open silver laptop + ceramic tumbler at place settings
                    ny = cy + sgn * (hy - 0.24)
                    if (i + (0 if sgn < 0 else 1)) % 2 == 0:
                        self.box(self._uid(f"{name}_lapb"), sx - 0.15, ny - 0.10, sx + 0.15, ny + 0.10, 0.76, 0.774, "metal_steel", solid=False)
                        lid_y = ny - sgn * 0.095
                        self.box_center(
                            self._uid(f"{name}_lapl"),
                            (sx, lid_y, 0.865),
                            (0.15, 0.008, 0.095),
                            "mullion_dark",
                            solid=False,
                            euler=(-0.22 * sgn, 0.0, 0.0),
                        )
                    else:
                        self.box(self._uid(f"{name}_note"), sx - 0.11, ny - 0.14, sx + 0.11, ny + 0.14, 0.76, 0.776, "pillow_cream", solid=False)
                    self.cyl(self._uid(f"{name}_cup"), sx + 0.22, ny, 0.76, 0.85, 0.034, "ceramic_white", solid=False)
                    # Multi-part ergonomic swivel chair
                    sy = cy + sgn * (hy + 0.34)
                    self.add_ergonomic_chair(
                        f"{name}_c{i}",
                        sx,
                        sy,
                        back_dir="north" if sgn > 0 else "south",
                        solid=True,
                    )

    def add_server_rack(self, name: str, x0: float, y0: float, x1: float, y1: float, z_base: float, led_side: str) -> None:
        """Detailed 42U data-center server cabinet with textured mesh blade face, status rails & overhead tray."""
        self.box(f"{name}_cab", x0, y0, x1, y1, z_base, z_base + 2.15, "rack_black", solid=True)
        # Textured 42U perforated mesh + LED server blade front panel facing central inspection aisle
        fx = x1 + 0.006 if led_side == "east" else x0 - 0.006
        self.box(
            f"{name}_front",
            fx - 0.006,
            y0 + 0.04,
            fx + 0.006,
            y1 - 0.04,
            z_base + 0.08,
            z_base + 2.08,
            "rack_front_mat",
            solid=False,
        )
        # Subtle vertical cold-aisle cyan accent bars on cabinet doors
        for ey in (y0 + 0.03, y1 - 0.03):
            self.box(
                self._uid(f"{name}_bar"),
                fx - 0.010,
                ey - 0.012,
                fx + 0.010,
                ey + 0.012,
                z_base + 0.14,
                z_base + 2.02,
                "led_cyan",
                solid=False,
            )
        # Top server cable-management exhaust chimney rising to overhead ladder tray
        self.box(
            f"{name}_chim",
            0.5 * (x0 + x1) - 0.24,
            y0 + 0.20,
            0.5 * (x0 + x1) + 0.24,
            y1 - 0.20,
            z_base + 2.15,
            z_base + 2.38,
            "mullion_dark",
            solid=False,
        )

    def add_wall_display(
        self,
        name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        z0: float,
        z1: float,
        face_axis: str,
        *,
        screen_mat: str = "dashboard_mat",
        with_soundbar: bool = False,
    ) -> None:
        """Slim-bezel architectural presentation TV / dashboard monitor."""
        self.box(f"{name}_bezel", x0, y0, x1, y1, z0, z1, "mullion_dark", solid=False)
        m = 0.05
        if face_axis == "+y":
            self.box(f"{name}_panel", x0 + m, y1, x1 - m, y1 + 0.010, z0 + m, z1 - m, screen_mat, solid=False)
            if with_soundbar:
                self.box(f"{name}_sbar", x0 + 0.40, y0, x1 - 0.40, y1 + 0.05, z0 - 0.11, z0 - 0.03, "rack_black", solid=False)
        elif face_axis == "-y":
            self.box(f"{name}_panel", x0 + m, y0 - 0.010, x1 - m, y0, z0 + m, z1 - m, screen_mat, solid=False)
            if with_soundbar:
                self.box(f"{name}_sbar", x0 + 0.40, y0 - 0.05, x1 - 0.40, y1, z0 - 0.11, z0 - 0.03, "rack_black", solid=False)
        elif face_axis == "+x":
            self.box(f"{name}_panel", x1, y0 + m, x1 + 0.010, y1 - m, z0 + m, z1 - m, screen_mat, solid=False)
        else:
            self.box(f"{name}_panel", x0 - 0.010, y0 + m, x0, y1 - m, z0 + m, z1 - m, screen_mat, solid=False)


def build_office() -> tuple[str, dict[str, Any]]:
    b = OfficeBuilder()

    # =========================================================================
    # 1. BASE ARCHITECTURAL FLOOR & ZONE SURFACE INLAYS (60m x 50m = 3,000 m2)
    # =========================================================================
    b.box("ground_main", 0.0, 0.0, FLOOR_W, FLOOR_H, -0.10, 0.0, "floor_stone", solid=True)

    # Visual-only architectural flooring zones (group=2, contype=0 -> zero foot snag!)
    b.box("inlay_blvd_south", 0.3, 13.6, 59.7, 17.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_blvd_north", 0.3, 32.6, 59.7, 36.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_west", 16.1, 0.3, 19.4, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_east", 40.6, 0.3, 43.9, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    # Architectural brass & dark stone runner edge borders along boulevards
    for by in (13.64, 17.36, 32.64, 36.36):
        b.box(b._uid("blvd_border"), 0.3, by - 0.045, 59.7, by + 0.045, -0.002, 0.003, "brass_trim", solid=False)
    for bx in (16.14, 19.36, 40.64, 43.86):
        b.box(b._uid("ave_border"), bx - 0.045, 0.3, bx + 0.045, 49.7, -0.002, 0.003, "brass_trim", solid=False)
    # Boulevard intersection architectural stone medallions
    for ix, iy in ((17.75, 15.5), (42.25, 15.5), (17.75, 34.5), (42.25, 34.5)):
        b.cyl(b._uid("junc_ring"), ix, iy, -0.001, 0.0035, 1.05, "mullion_dark", solid=False)
        b.cyl(b._uid("junc_in"), ix, iy, -0.001, 0.0042, 0.88, "floor_stone", solid=False)
        b.cyl(b._uid("junc_dot"), ix, iy, -0.001, 0.0048, 0.22, "brass_trim", solid=False)

    # Zone carpets, oak wood planks, and polished concrete bays
    b.box("inlay_lobby_rug", 1.7, 7.6, 7.2, 12.6, -0.002, 0.003, "carpet_warm", solid=False)
    b.box("inlay_boardroom_carpet", 20.0, 0.8, 31.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_meeting_carpet", 32.0, 0.8, 40.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_cafe_oak", 0.4, 17.7, 15.8, 32.3, -0.002, 0.003, "floor_oak", solid=False)
    b.box("inlay_bullpen_carpet", 19.8, 17.8, 40.2, 32.2, -0.002, 0.003, "carpet_bluegrey", solid=False)
    b.box("inlay_studio_floor", 44.3, 17.8, 59.5, 32.2, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_exec_carpet", 0.5, 36.8, 15.6, 49.4, -0.002, 0.003, "carpet_warm", solid=False)
    b.box("inlay_showroom_track", 45.2, 1.6, 58.6, 12.4, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_noc_carpet", 32.8, 36.8, 40.2, 49.4, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_mailroom_floor", 44.3, 36.8, 59.5, 49.4, -0.002, 0.003, "floor_concrete", solid=False)

    # =========================================================================
    # 2. BUILDING PERIMETER ENVELOPE & CURTAIN-WALL FACADE BAYS (60m x 50m)
    # =========================================================================
    b.box("perim_south", 0.0, 0.0, FLOOR_W, 0.22, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_north", 0.0, FLOOR_H - 0.22, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_west", 0.0, 0.0, 0.22, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_east", FLOOR_W - 0.22, 0.0, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    # Architectural dark baseboard & top fascia around perimeter interior
    for pname, x0, y0, x1, y1 in (
        ("p_trim_s", 0.22, 0.22, FLOOR_W - 0.22, 0.24),
        ("p_trim_n", 0.22, FLOOR_H - 0.24, FLOOR_W - 0.22, FLOOR_H - 0.22),
        ("p_trim_w", 0.22, 0.22, 0.24, FLOOR_H - 0.22),
        ("p_trim_e", FLOOR_W - 0.24, 0.22, FLOOR_W - 0.22, FLOOR_H - 0.22),
    ):
        b.box(pname, x0, y0, x1, y1, 0.0, 0.12, "mullion_dark", solid=False)
        b.box(f"{pname}_top", x0, y0, x1, y1, WALL_H + 0.04, WALL_H + 0.15, "mullion_dark", solid=False)

    # Full-height architectural facade curtain-wall windows on all 4 facades (18F skyline daylight!)
    for x_m in range(4, 58, 5):
        for y_w, sgn in ((0.22, 1.0), (FLOOR_H - 0.22, -1.0)):
            b.box(b._uid("win_h_gl"), x_m - 1.9, y_w, x_m + 1.9, y_w + sgn * 0.04, 0.65, 2.65, "window_sky", solid=False)
            b.box(b._uid("win_h_sill"), x_m - 1.95, y_w, x_m + 1.95, y_w + sgn * 0.09, 0.59, 0.65, "mullion_dark", solid=False)
            b.box(b._uid("win_h_tr"), x_m - 1.95, y_w, x_m + 1.95, y_w + sgn * 0.06, 2.08, 2.13, "mullion_dark", solid=False)
            b.box(b._uid("win_h_ml"), x_m - 0.03, y_w, x_m + 0.03, y_w + sgn * 0.06, 0.65, 2.65, "mullion_dark", solid=False)
    for y_m in range(11, 48, 5):
        b.box(b._uid("win_e_gl"), FLOOR_W - 0.26, y_m - 1.8, FLOOR_W - 0.22, y_m + 1.8, 0.65, 2.65, "window_sky", solid=False)
        b.box(b._uid("win_e_sill"), FLOOR_W - 0.31, y_m - 1.85, FLOOR_W - 0.22, y_m + 1.85, 0.59, 0.65, "mullion_dark", solid=False)
        b.box(b._uid("win_e_tr"), FLOOR_W - 0.28, y_m - 1.85, FLOOR_W - 0.22, y_m + 1.85, 2.08, 2.13, "mullion_dark", solid=False)
        if y_m >= 19:
            b.box(b._uid("win_w_gl"), 0.22, y_m - 1.8, 0.26, y_m + 1.8, 0.65, 2.65, "window_sky", solid=False)
            b.box(b._uid("win_w_sill"), 0.22, y_m - 1.85, 0.31, y_m + 1.85, 0.59, 0.65, "mullion_dark", solid=False)
            b.box(b._uid("win_w_tr"), 0.22, y_m - 1.85, 0.28, y_m + 1.85, 2.08, 2.13, "mullion_dark", solid=False)

    # =========================================================================
    # 3. STRUCTURAL COLUMNS AT BOULEVARD JUNCTIONS (16 ARCHITECTURAL PIERS)
    # =========================================================================
    col_coords = [
        (16.0, 13.5), (19.5, 13.5), (40.5, 13.5), (44.0, 13.5),
        (16.0, 17.5), (19.5, 17.5), (40.5, 17.5), (44.0, 17.5),
        (16.0, 32.5), (19.5, 32.5), (40.5, 32.5), (44.0, 32.5),
        (16.0, 36.5), (19.5, 36.5), (40.5, 36.5), (44.0, 36.5),
    ]
    fire_piers = {2, 3, 10, 11}
    for idx, (cx, cy) in enumerate(col_coords, 1):
        b.add_column_pier(idx, cx, cy, fire_cabinet=(idx in fire_piers))

    # =========================================================================
    # 4. ZONE 1 (SW): GRAND RECEPTION, ELEVATOR CORE & HOME CHARGING BAY
    # =========================================================================
    b.wall_h("lobby_n", 13.5, 0.22, 16.0, doors=[(10.0, 14.2)], glass=False)
    b.wall_v("lobby_e", 16.0, 0.22, 13.5, doors=[(6.8, 10.4)], glass=True)

    # 3 Elevator bays on West wall: granite architraves, split brushed-steel doors, 18F LED headers & call buttons
    for k, ey in enumerate((2.5, 5.2, 7.9), 1):
        b.box(f"elev_frame_{k}", 0.22, ey - 0.90, 0.30, ey + 0.90, 0.0, 2.48, "mullion_dark", solid=False)
        b.box(f"elev_door_l_{k}", 0.24, ey - 0.74, 0.31, ey - 0.012, 0.0, 2.26, "metal_steel", solid=False)
        b.box(f"elev_door_r_{k}", 0.24, ey + 0.012, 0.31, ey + 0.74, 0.0, 2.26, "metal_steel", solid=False)
        b.box(f"elev_hdr_{k}", 0.25, ey - 0.22, 0.32, ey + 0.22, 2.31, 2.42, "led_warm", solid=False)
        b.box(f"elev_btn_{k}", 0.25, ey + 0.98, 0.31, ey + 1.12, 1.02, 1.24, "metal_chrome", solid=False)

    # Signature Walnut + Marble Reception Counter with LED toe-kick, dual monitors & floral vase
    b.box("recep_desk_main", 7.4, 4.4, 11.4, 5.25, 0.0, 1.05, "walnut_wood", solid=True)
    b.box("recep_toekick", 7.42, 5.24, 11.38, 5.28, 0.03, 0.08, "led_warm", solid=False)
    for sx in [7.6 + i * 0.24 for i in range(16)]:
        b.box(b._uid("recep_slat"), sx - 0.04, 5.25, sx + 0.04, 5.29, 0.12, 1.03, "oak_wood", solid=False)
    b.box("recep_desk_top", 7.35, 4.35, 11.45, 5.32, 1.05, 1.12, "marble_white", solid=False)
    b.box("recep_ledge", 8.20, 4.88, 10.60, 5.33, 1.12, 1.22, "marble_white", solid=False)
    # Receptionist dual monitors + keyboard + ceramic floral centerpiece
    for mx in (8.65, 10.05):
        b.box(b._uid("rec_mon"), mx - 0.26, 4.56, mx + 0.26, 4.60, 1.16, 1.44, "mullion_dark", solid=False)
        b.box(b._uid("rec_scr"), mx - 0.24, 4.55, mx + 0.24, 4.56, 1.18, 1.42, "ide_screen_mat", solid=False)
    b.cyl("recep_vase", 11.02, 4.82, 1.12, 1.38, 0.08, "ceramic_white", solid=False)
    for k, (ox, oy, oz) in enumerate(((0.0, 0.0, 1.52), (0.07, 0.05, 1.47), (-0.06, -0.04, 1.46)), 1):
        b.sphere(f"recep_flw{k}", (11.02 + ox, 4.82 + oy, oz), 0.075, "plant_olive")
    # Receptionist chair tucked behind desk
    b.add_ergonomic_chair("recep_ch", 9.4, 3.85, back_dir="south", solid=False)

    # Backlit Architectural Feature Wall ("LINGTU · AUTONOMOUS ROBOTICS")
    b.box("recep_backdrop", 7.8, 2.05, 11.0, 2.35, 0.0, 2.55, "walnut_wood", solid=True)
    b.box("recep_logo_plaque", 8.10, 2.35, 10.70, 2.39, 1.15, 2.30, "logo_wall_mat", solid=False)
    b.box("recep_halo_l", 7.77, 2.15, 7.81, 2.25, 0.15, 2.48, "led_warm", solid=False)
    b.box("recep_halo_r", 10.99, 2.15, 11.03, 2.25, 0.15, 2.48, "led_warm", solid=False)

    # Visitor Lounge (NW corner of Reception): tufted sofas, glass/oak table, art books, floor lamp
    b.add_sofa("lobby_sofa_n", 4.5, 11.6, 2.8, 0.90, facing="south")
    b.add_sofa("lobby_sofa_w", 2.3, 9.6, 0.90, 2.2, facing="east")
    b.box("lobby_coffee_tbl", 4.1, 9.5, 5.5, 10.4, 0.0, 0.42, "oak_wood", solid=True, group=4)
    b.box("lobby_ctbl_top", 4.08, 9.48, 5.52, 10.42, 0.37, 0.42, "oak_wood", solid=False)
    b.box("lobby_ctbl_shf", 4.20, 9.58, 5.40, 10.32, 0.15, 0.19, "mullion_dark", solid=False)
    for lx in (4.16, 5.44):
        for ly in (9.56, 10.34):
            b.cyl(b._uid("lct_leg"), lx, ly, 0.0, 0.38, 0.024, "mullion_dark", solid=False)
    # Art book stack, tray & espresso cups on coffee table
    b.box("lobby_book1", 4.30, 9.75, 4.66, 10.05, 0.42, 0.455, "accent_navy", solid=False)
    b.box("lobby_book2", 4.34, 9.79, 4.64, 10.02, 0.455, 0.482, "pillow_cream", solid=False)
    b.box("lobby_tray", 4.86, 9.76, 5.28, 10.14, 0.42, 0.44, "walnut_wood", solid=False)
    b.cyl("lobby_cup1", 4.98, 9.95, 0.44, 0.51, 0.036, "ceramic_white", solid=False)
    b.cyl("lobby_cup2", 5.14, 9.92, 0.44, 0.51, 0.036, "ceramic_white", solid=False)
    # Brass floor lamp beside lobby sofa corner
    b.cyl("lobby_flamp_b", 2.1, 11.8, 0.0, 0.04, 0.18, "brass_trim", solid=False)
    b.cyl("lobby_flamp_p", 2.1, 11.8, 0.04, 1.62, 0.018, "brass_trim", solid=False)
    b.cyl("lobby_flamp_s", 2.1, 11.8, 1.56, 1.84, 0.18, "led_warm", solid=False)

    b.add_potted_tree("lobby_plant_1", 1.2, 12.2, 0.38, tall=True)
    b.add_potted_tree("lobby_plant_2", 14.9, 1.2, 0.38, tall=True)
    b.add_potted_tree("lobby_plant_3", 6.2, 1.4, 0.34, tall=False)

    # Architectural stone-and-brass floor framing inlay across Reception Plaza (visual-only)
    b.box("lobby_inlay_out", 7.6, 6.2, 15.0, 12.4, -0.002, 0.0028, "brass_trim", solid=False)
    b.box("lobby_inlay_in", 7.72, 6.32, 14.88, 12.28, -0.002, 0.0034, "floor_stone", solid=False)
    # Waiting wood-slat bench against north lobby wall (x=7.2..9.4, clear of x=10..14.2 portal!)
    b.box("lobby_bench_b", 7.3, 12.78, 9.3, 13.34, 0.0, 0.38, "mullion_dark", solid=False)
    b.box("lobby_bench_t", 7.25, 12.74, 9.35, 13.36, 0.38, 0.45, "oak_wood", solid=False)
    # Sleek standing digital welcome directory totem kiosk beside reception desk
    b.box("lobby_kiosk_b", 12.4, 4.15, 13.2, 4.55, 0.0, 0.08, "mullion_dark", solid=False)
    b.box("lobby_kiosk_p", 12.45, 4.28, 13.15, 4.44, 0.08, 1.92, "mullion_dark", solid=False)
    b.box("lobby_kiosk_s", 12.50, 4.44, 13.10, 4.46, 0.65, 1.82, "dashboard_pos_y_mat", solid=False)

    # Home Charging Dock Pad at (4.0, 4.5) + sleek wall charging totem
    b.cyl("home_dock_ring", 4.0, 4.5, 0.0, 0.008, 0.74, "mullion_dark", solid=False)
    b.cyl("home_dock_pad", 4.0, 4.5, 0.0, 0.014, 0.65, "dock_green", solid=False)
    b.cyl("home_dock_core", 4.0, 4.5, 0.0, 0.017, 0.44, "mullion_dark", solid=False)
    b.box("home_dock_pillar", 3.65, 0.25, 4.35, 0.58, 0.0, 0.95, "mullion_dark", solid=True)
    b.box("home_dock_led", 3.74, 0.57, 4.26, 0.60, 0.68, 0.84, "dock_green", solid=False)

    # =========================================================================
    # 5. ZONE 2 (SC): HORIZON GLASS BOARDROOM + ATLAS & NOVA MEETING ROOMS
    # =========================================================================
    b.wall_h("horizon_n", 13.5, 19.5, 31.5, doors=[(24.2, 26.8)], glass=True)
    b.wall_v("horizon_w", 19.5, 0.22, 13.5, doors=[(5.8, 8.2)], glass=True)
    b.wall_v("horizon_e", 31.5, 0.22, 13.5, doors=[], glass=False)
    b.add_conference_table("horizon_tbl", 25.5, 6.2, 5.4, 1.8, seats_per_side=4, mat="walnut_wood")
    # 98-inch 4K Presentation Wall + acoustic walnut wall slats + credenza sideboard
    b.box("horizon_cred", 23.0, 0.28, 28.0, 0.82, 0.0, 0.72, "walnut_wood", solid=True)
    b.box("horizon_cred_top", 22.96, 0.26, 28.04, 0.85, 0.72, 0.76, "marble_white", solid=False)
    b.cyl("horizon_carafe", 24.1, 0.56, 0.76, 1.00, 0.06, "glass_wall", solid=False)
    b.sphere("horizon_art", (26.9, 0.56, 0.92), 0.14, "brass_trim")
    b.add_wall_display("horizon_tv", 23.6, 0.24, 27.4, 0.34, 1.02, 2.30, "+y", screen_mat="dashboard_pos_y_mat", with_soundbar=True)
    # Flanking architectural walnut acoustic slats on South wall
    for sx in (21.6, 21.9, 22.2, 22.5, 22.8, 28.2, 28.5, 28.8, 29.1, 29.4):
        b.box(b._uid("hor_slat"), sx - 0.05, 0.22, sx + 0.05, 0.28, 0.12, 2.74, "walnut_wood", solid=False)
    # Large frameless glass dry-erase whiteboard on East wall
    b.box("horizon_wb", 31.36, 4.2, 31.42, 8.4, 0.95, 2.15, "marble_white", solid=False)
    b.box("horizon_wb_tr", 31.32, 4.2, 31.42, 8.4, 0.91, 0.95, "metal_steel", solid=False)
    b.add_potted_tree("horizon_plant", 20.5, 1.2, 0.35, tall=True)

    # Atlas (South) & Nova (North) Meeting Rooms
    b.wall_h("atlas_nova_div", 6.8, 31.5, 40.5, doors=[], glass=False)
    b.wall_h("nova_n", 13.5, 31.5, 40.5, doors=[(34.8, 37.2)], glass=True)
    b.wall_v("atlas_nova_e", 40.5, 0.22, 13.5, doors=[(2.4, 4.6)], glass=True)
    b.add_conference_table("atlas_tbl", 35.4, 3.5, 3.2, 1.3, seats_per_side=3, mat="oak_wood")
    b.add_conference_table("nova_tbl", 36.0, 9.6, 3.2, 1.3, seats_per_side=3, mat="oak_wood")
    # 65-inch wall displays + dry-erase whiteboards inside Atlas & Nova
    b.add_wall_display("atlas_tv", 31.58, 2.5, 31.66, 4.5, 1.08, 2.10, "+x", screen_mat="dashboard_mat")
    b.add_wall_display("nova_tv", 31.58, 8.6, 31.66, 10.6, 1.08, 2.10, "+x", screen_mat="dashboard_mat")
    b.box("atlas_wb", 34.0, 6.66, 37.2, 6.72, 1.00, 2.08, "marble_white", solid=False)
    b.box("nova_wb", 34.0, 6.88, 37.2, 6.94, 1.00, 2.08, "marble_white", solid=False)

    # =========================================================================
    # 6. ZONE 3 (SE): ROBOTICS SHOWROOM & FAST-CHARGE LAB
    # =========================================================================
    b.wall_h("showroom_n", 13.5, 44.0, 59.78, doors=[(48.0, 51.2)], glass=True)
    b.wall_v("showroom_w", 44.0, 0.22, 13.5, doors=[(5.6, 8.2)], glass=True)
    # 3 Exhibition Plinths with glowing cyan LED bases & miniature quadruped/LiDAR showcase models
    plinths = [
        ("plinth_1", 46.2, 1.6, 48.0, 2.7),
        ("plinth_2", 50.8, 1.6, 52.6, 2.7),
        ("plinth_3", 56.8, 9.6, 58.6, 11.4),
    ]
    for pname, x0, y0, x1, y1 in plinths:
        b.box(pname, x0, y0, x1, y1, 0.0, 0.68, "mullion_dark", solid=True)
        b.box(f"{pname}_led", x0 - 0.015, y0 - 0.015, x1 + 0.015, y1 + 0.015, 0.02, 0.06, "led_cyan", solid=False)
        b.box(f"{pname}_top", x0 - 0.02, y0 - 0.02, x1 + 0.02, y1 + 0.02, 0.68, 0.72, "marble_white", solid=False)
        pcx, pcy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        # Showcase display artifact atop plinth (stylized quadruped module + golden LiDAR dome)
        b.box(f"{pname}_mod", pcx - 0.34, pcy - 0.16, pcx + 0.34, pcy + 0.16, 0.88, 1.04, "accent_navy", solid=False)
        b.cyl(f"{pname}_ldr", pcx + 0.22, pcy, 1.04, 1.15, 0.055, "brass_trim", solid=False)
        for lx in (-0.24, 0.24):
            for ly in (-0.13, 0.13):
                b.cyl(b._uid(f"{pname}_leg"), pcx + lx, pcy + ly, 0.72, 0.90, 0.022, "metal_steel", solid=False)

    # Large Showroom Feature Video Wall on East wall + industrial red-drawer tool cabinet
    b.add_wall_display("showroom_tv", 59.68, 1.8, 59.76, 5.0, 1.05, 2.35, "-x", screen_mat="dashboard_mat")
    b.box("showroom_cab", 58.9, 5.6, 59.7, 8.6, 0.0, 1.65, "metal_steel", solid=True)
    for dy in (6.1, 7.1, 8.1):
        for dz in (0.28, 0.58, 0.88, 1.18):
            b.box(b._uid("scab_drw"), 58.88, dy - 0.42, 58.91, dy + 0.42, dz, dz + 0.22, "accent_crimson", solid=False)
            b.box(b._uid("scab_hdl"), 58.86, dy - 0.18, 58.88, dy + 0.18, dz + 0.13, dz + 0.16, "metal_chrome", solid=False)
    # Secondary Fast-Charge Dock bay at (56.5, 4.2)
    b.box("showroom_bay_frm", 55.65, 3.35, 57.35, 5.05, 0.0, 0.005, "safety_yellow", solid=False)
    b.box("showroom_bay_in", 55.74, 3.44, 57.26, 4.96, 0.0, 0.007, "floor_concrete", solid=False)
    b.cyl("showroom_dock_pad", 56.5, 4.2, 0.0, 0.015, 0.62, "dock_green", solid=False)
    b.add_potted_tree("showroom_plant", 45.0, 12.2, 0.36, tall=True)

    # =========================================================================
    # 7. ZONE 4 (MW): CAFE, ESPRESSO BAR & COLLABORATIVE TOWN-HALL PANTRY
    # =========================================================================
    b.wall_h("cafe_s", 17.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True)
    b.wall_h("cafe_n", 32.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True)
    b.wall_v("cafe_e", 16.0, 17.5, 32.5, doors=[(23.0, 27.0)], glass=True)

    # Back Espresso & Pantry Counter + tall stainless fridge + commercial espresso bar + menu board
    b.box("cafe_counter", 0.30, 20.0, 1.45, 29.8, 0.0, 0.94, "walnut_wood", solid=True)
    b.box("cafe_counter_top", 0.28, 19.95, 1.50, 29.85, 0.94, 1.00, "marble_white", solid=False)
    b.box("cafe_backsplash", 0.24, 20.0, 0.31, 29.8, 1.00, 1.85, "marble_white", solid=False)
    # Multi-part stainless commercial espresso machine + grinder + glass pastry case
    b.box("cafe_espresso", 0.52, 24.3, 1.24, 25.4, 1.00, 1.48, "metal_steel", solid=False)
    b.box("cafe_esp_grp", 1.24, 24.48, 1.34, 25.22, 1.24, 1.38, "metal_chrome", solid=False)
    for cy_cup in (24.52, 24.72, 24.92, 25.12):
        b.cyl(b._uid("esp_cup"), 0.88, cy_cup, 1.48, 1.56, 0.045, "ceramic_white", solid=False)
    b.box("cafe_grinder", 0.68, 25.65, 1.06, 26.02, 1.00, 1.34, "mullion_dark", solid=False)
    b.cyl("cafe_hopper", 0.87, 25.84, 1.34, 1.58, 0.12, "glass_wall", solid=False)
    # Glass pastry display case with warm bakery items
    b.box("cafe_pastry_b", 0.58, 22.3, 1.36, 23.7, 1.00, 1.12, "mullion_dark", solid=False)
    b.box("cafe_pastry_g", 0.60, 22.32, 1.34, 23.68, 1.12, 1.62, "glass_wall", solid=False)
    for py_p in (22.58, 22.98, 23.38):
        b.sphere(b._uid("pastry"), (0.96, py_p, 1.22), 0.09, "oak_wood")
        b.sphere(b._uid("pastry2"), (0.96, py_p, 1.44), 0.08, "pillow_terracotta")
    # Tall brushed-steel pantry refrigerator at South end of counter + wall menu chalkboard
    b.box("cafe_fridge", 0.32, 20.1, 1.36, 21.3, 0.0, 2.18, "metal_steel", solid=False)
    b.box("cafe_fr_hdl", 1.36, 20.66, 1.42, 20.72, 1.05, 1.78, "metal_chrome", solid=False)
    b.box("cafe_menu", 0.25, 23.6, 0.33, 27.6, 1.92, 2.66, "mullion_dark", solid=False)
    b.box("cafe_menu_l1", 0.33, 24.0, 0.34, 27.2, 2.48, 2.53, "led_warm", solid=False)
    b.box("cafe_menu_l2", 0.33, 24.2, 0.34, 26.8, 2.30, 2.34, "pillow_cream", solid=False)
    b.box("cafe_menu_l3", 0.33, 24.2, 0.34, 26.4, 2.12, 2.16, "pillow_cream", solid=False)

    # Serving Island Bar + 3 high-top oak & steel bar stools tucked cleanly on East side
    b.box("cafe_island", 3.4, 23.0, 4.5, 27.0, 0.0, 0.96, "oak_wood", solid=True)
    b.box("cafe_island_top", 3.35, 22.95, 4.62, 27.05, 0.96, 1.02, "marble_white", solid=False)
    b.box("cafe_isl_kick", 4.48, 23.04, 4.52, 26.96, 0.03, 0.08, "led_warm", solid=False)
    for k, sy_st in enumerate((23.8, 25.0, 26.2), 1):
        b.cyl(f"stool_base_{k}", 4.78, sy_st, 0.0, 0.03, 0.19, "mullion_dark", solid=False)
        b.cyl(f"stool_stem_{k}", 4.78, sy_st, 0.03, 0.70, 0.025, "metal_chrome", solid=False)
        b.cyl(f"stool_seat_{k}", 4.78, sy_st, 0.70, 0.76, 0.18, "oak_wood", solid=False)
    # 3-bin recycling station tucked neatly against West wall north end
    for k, (by_bin, lid_mat) in enumerate(((28.0, "accent_teal"), (28.6, "dock_green"), (29.2, "mullion_dark")), 1):
        b.box(f"cafe_bin_{k}", 0.55, by_bin - 0.24, 1.20, by_bin + 0.24, 1.00, 1.36, "metal_steel", solid=False)
        b.box(f"cafe_binlid_{k}", 0.58, by_bin - 0.22, 1.18, by_bin + 0.22, 1.36, 1.40, lid_mat, solid=False)

    # 4 Round Cafe Bistro Tables with pedestal bases, coffee mugs, pastry plates & tucked chairs
    for k, (tx, ty) in enumerate([(6.8, 20.6), (13.0, 20.6), (6.8, 29.4), (13.0, 29.4)], 1):
        b.cyl(f"bistro_base_{k}", tx, ty, 0.0, 0.72, 0.44, "desk_frame", solid=True, group=4)
        b.cyl(f"bistro_foot_{k}", tx, ty, 0.0, 0.04, 0.30, "mullion_dark", solid=False)
        b.cyl(f"bistro_col_{k}", tx, ty, 0.04, 0.72, 0.045, "mullion_dark", solid=False)
        b.cyl(f"bistro_top_{k}", tx, ty, 0.72, 0.76, 0.56, "oak_wood", solid=True)
        # Ceramic cups & saucer on tabletop
        b.cyl(f"bistro_saucer_{k}", tx - 0.16, ty + 0.10, 0.76, 0.775, 0.075, "ceramic_white", solid=False)
        b.cyl(f"bistro_cup1_{k}", tx - 0.16, ty + 0.10, 0.775, 0.845, 0.036, "ceramic_white", solid=False)
        b.cyl(f"bistro_cup2_{k}", tx + 0.18, ty - 0.12, 0.76, 0.84, 0.038, "pillow_terracotta", solid=False)
        # 2 compact bistro chairs tucked close on West/East sides (keeps wide walkways completely open!)
        for sgn, bdir in ((-1.0, "west"), (1.0, "east")):
            b.add_ergonomic_chair(
                f"bistro_ch_{k}",
                tx + sgn * 0.68,
                ty,
                back_dir=bdir,
                solid=False,
                mat_seat="pillow_terracotta" if k % 2 == 1 else "sofa_slate",
            )
    b.add_potted_tree("cafe_plant_1", 14.8, 18.7, 0.36, tall=True)
    b.add_potted_tree("cafe_plant_2", 14.8, 31.3, 0.36, tall=True)
    # Cafe north-wall tea/water credenza & cozy south-wall banquette sofa (clear of walkways!)
    b.box("cafe_tea_cred", 1.8, 31.65, 6.2, 32.35, 0.0, 0.86, "walnut_wood", solid=False)
    b.box("cafe_tea_top", 1.76, 31.62, 6.24, 32.38, 0.86, 0.91, "marble_white", solid=False)
    b.box("cafe_cooler", 2.1, 31.78, 2.6, 32.22, 0.91, 1.48, "metal_steel", solid=False)
    b.add_sofa("cafe_banquette", 3.9, 18.35, 3.6, 0.82, facing="north", mat="pillow_terracotta")

    # =========================================================================
    # 8. ZONE 5 (MC): OPEN ENGINEERING BULLPEN (6 WORKSTATION PODS = 24 DESKS)
    # =========================================================================
    for k, (px, py) in enumerate(
        [(20.4, 18.2), (26.6, 18.2), (33.4, 18.2), (39.6, 18.2),
         (20.4, 31.8), (26.6, 31.8), (33.4, 31.8), (39.6, 31.8)], 1
    ):
        b.add_planter_box(f"bp_planter_{k}", px, py, hx=0.65, hy=0.22)
    for r_idx, py in enumerate((21.2, 28.8), 1):
        for c_idx, px in enumerate((23.0, 30.0, 37.0), 1):
            b.add_workstation_pod(f"pod_r{r_idx}c{c_idx}", px, py)

    # =========================================================================
    # 9. ZONE 6 (ME): DESIGN & HARDWARE PROTOTYPING STUDIO
    # =========================================================================
    b.wall_h("studio_s", 17.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True)
    b.wall_h("studio_n", 32.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True)
    b.wall_v("studio_w", 44.0, 17.5, 32.5, doors=[(23.6, 26.4)], glass=True)

    # Central Hardware Workbench Island with ESD mat, oscilloscope, PSU & prototype assembly
    b.box("studio_island_base", 48.2, 22.8, 51.4, 24.1, 0.0, 0.84, "desk_frame", solid=True)
    b.box("studio_island_top", 48.1, 22.7, 51.5, 24.2, 0.84, 0.89, "oak_wood", solid=True)
    b.box("studio_esd_mat", 48.4, 22.9, 51.2, 24.0, 0.89, 0.90, "esd_green", solid=False)
    b.box("studio_scope", 48.55, 23.55, 49.05, 23.85, 0.90, 1.18, "mullion_dark", solid=False)
    b.box("studio_scope_scr", 48.60, 23.54, 48.98, 23.55, 0.96, 1.14, "ide_screen_mat", solid=False)
    b.box("studio_psu", 49.25, 23.58, 49.65, 23.85, 0.90, 1.10, "metal_steel", solid=False)
    b.box("studio_proto", 50.10, 23.18, 50.85, 23.68, 0.90, 1.08, "accent_navy", solid=False)
    b.cyl("studio_proto_ld", 50.65, 23.43, 1.08, 1.18, 0.055, "brass_trim", solid=False)

    # East Electronics Bench + 2 enclosed industrial 3D printers + component storage bins
    b.box("studio_ebench", 58.2, 19.6, 59.7, 30.4, 0.0, 0.88, "metal_steel", solid=True)
    for k, py_pr in enumerate((21.95, 27.85), 1):
        b.box(f"studio_printer_{k}", 58.4, py_pr - 0.45, 59.3, py_pr + 0.45, 0.88, 1.62, "mullion_dark", solid=False)
        b.box(f"studio_pr_win_{k}", 58.38, py_pr - 0.34, 58.42, py_pr + 0.34, 1.00, 1.50, "glass_wall", solid=False)
        b.box(f"studio_pr_glow_{k}", 58.48, py_pr - 0.28, 59.18, py_pr + 0.28, 1.02, 1.46, "led_warm", solid=False)
        b.cyl(f"studio_pr_spl_{k}", 58.85, py_pr, 1.62, 1.72, 0.14, "accent_teal", solid=False)
    # Component storage bins along middle of electronics bench
    bin_mats = ("accent_navy", "safety_yellow", "accent_crimson", "accent_teal")
    for k in range(8):
        by = 23.2 + k * 0.48
        b.box(f"studio_bin_{k}", 58.95, by - 0.18, 59.58, by + 0.18, 0.88, 1.12, bin_mats[k % 4], solid=False)

    # Collaborative studio lounge + critique pinboard with sticky notes
    b.add_sofa("studio_sofa", 54.6, 30.6, 2.8, 0.88, facing="south")
    b.box("studio_pinboard", 45.2, 29.2, 47.8, 29.45, 0.0, 1.85, "felt_blue", solid=True)
    note_mats = ("safety_yellow", "pillow_cream", "pillow_terracotta", "accent_teal")
    for k in range(10):
        nx = 45.45 + (k % 5) * 0.48
        nz = 1.15 + (k // 5) * 0.36
        b.box(f"pin_note_{k}", nx - 0.12, 29.18, nx + 0.12, 29.20, nz - 0.10, nz + 0.10, note_mats[k % 4], solid=False)
    b.add_potted_tree("studio_plant", 45.2, 18.8, 0.36, tall=True)

    # =========================================================================
    # 10. ZONE 7 (NW): EXECUTIVE CEO SUITE & QUIET LIBRARY / FOCUS WING
    # =========================================================================
    b.wall_h("exec_s", 36.5, 0.22, 16.0, doors=[(4.0, 6.2), (11.1, 13.5)], glass=True)
    b.wall_v("exec_div", 8.6, 36.5, 49.78, doors=[], glass=False)
    b.wall_v("exec_e", 16.0, 36.5, 49.78, doors=[(41.4, 43.8)], glass=True)

    # CEO Suite
    b.box("ceo_desk", 2.8, 45.2, 5.8, 46.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.box("ceo_return", 5.0, 43.8, 5.8, 45.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.box("ceo_blotter", 3.4, 45.35, 4.8, 46.05, 0.76, 0.77, "mullion_dark", solid=False)
    b.box("ceo_mon", 3.65, 45.42, 4.55, 45.47, 0.86, 1.24, "mullion_dark", solid=False)
    b.box("ceo_scr", 3.69, 45.47, 4.51, 45.48, 0.88, 1.22, "dashboard_mat", solid=False)
    b.cyl("ceo_lamp_b", 3.05, 45.85, 0.76, 0.79, 0.07, "brass_trim", solid=False)
    b.cyl("ceo_lamp_p", 3.05, 45.85, 0.79, 1.12, 0.015, "brass_trim", solid=False)
    b.cyl("ceo_lamp_s", 3.05, 45.85, 1.06, 1.18, 0.12, "led_warm", solid=False)
    b.add_ergonomic_chair("ceo_ch", 4.1, 46.8, back_dir="north", solid=False, mat_seat="walnut_wood")
    b.box("ceo_credenza", 1.8, 48.9, 6.8, 49.65, 0.0, 0.82, "walnut_wood", solid=True)
    b.box("ceo_cred_top", 1.76, 48.88, 6.84, 49.68, 0.82, 0.86, "marble_white", solid=False)
    b.sphere("ceo_globe", (2.6, 49.25, 1.06), 0.15, "brass_trim")
    b.box("ceo_art_frm", 2.9, 49.66, 5.7, 49.72, 1.22, 2.38, "mullion_dark", solid=False)
    b.box("ceo_art_cnv", 3.02, 49.64, 5.58, 49.67, 1.32, 2.28, "pillow_terracotta", solid=False)
    b.add_sofa("ceo_sofa", 2.0, 39.8, 0.90, 2.4, facing="east")
    b.add_potted_tree("ceo_plant", 7.4, 48.4, 0.36, tall=True)

    # Quiet Library / Focus Room: bookcase packed with colorful books + reading table & lamps
    b.box("lib_shelf", 9.6, 48.9, 15.0, 49.65, 0.0, 2.10, "walnut_wood", solid=True)
    book_mats = ("accent_navy", "pillow_terracotta", "pillow_cream", "plant_olive", "safety_yellow", "sofa_slate")
    for s_idx, sz0 in enumerate((0.26, 0.72, 1.18, 1.64)):
        b.box(f"lib_sh_div_{s_idx}", 9.65, 48.86, 14.95, 49.62, sz0 - 0.03, sz0, "oak_wood", solid=False)
        bx = 9.78
        bi = 0
        while bx < 14.75:
            bw = 0.09 + ((bi * 7 + s_idx * 3) % 4) * 0.035
            bh = 0.24 + ((bi * 5 + s_idx) % 5) * 0.032
            b.box(
                b._uid("book"),
                bx,
                48.90,
                min(14.88, bx + bw),
                49.22,
                sz0,
                sz0 + bh,
                book_mats[(bi + s_idx) % len(book_mats)],
                solid=False,
            )
            bx += bw + 0.04
            bi += 1

    b.box("lib_table", 10.6, 44.8, 13.8, 46.0, 0.0, 0.76, "oak_wood", solid=True)
    for lx in (11.5, 12.9):
        b.cyl(b._uid("lib_lpb"), lx, 45.4, 0.76, 0.79, 0.07, "brass_trim", solid=False)
        b.cyl(b._uid("lib_lpp"), lx, 45.4, 0.79, 1.12, 0.015, "brass_trim", solid=False)
        b.cyl(b._uid("lib_lps"), lx, 45.4, 1.05, 1.17, 0.13, "led_warm", solid=False)
        b.add_ergonomic_chair(f"lib_chn_{lx:.0f}", lx, 46.42, back_dir="north", solid=False)
        b.add_ergonomic_chair(f"lib_chs_{lx:.0f}", lx, 44.38, back_dir="south", solid=False)
    b.add_potted_tree("lib_plant", 9.6, 37.7, 0.34, tall=False)

    # =========================================================================
    # 11. ZONE 8 (NC): RAISED-FLOOR SERVER ROOM (+0.12 m + RAMP) & IT NOC
    # =========================================================================
    b.wall_h("srv_s", 36.5, 19.5, 32.5, doors=[(24.8, 27.2)], glass=False)
    b.wall_v("srv_w", 19.5, 36.5, 49.78, doors=[], glass=False)
    b.wall_v("srv_e", 32.5, 36.5, 49.78, doors=[], glass=False)

    # Anti-static raised computer floor at z = +0.12 m (y in [39.0, 49.7])
    b.box("srv_raised_floor", 19.62, 39.0, 32.38, 49.70, 0.0, 0.12, "floor_server", solid=True)
    # Smooth 6% ADA entry ramp rising +0.12 m over 2.0 m (y in [37.0, 39.0], x in [24.6, 27.4])
    ramp_rx = math.atan2(0.12, 2.0)  # +0.059928 rad
    ramp_hz = 0.06
    ramp_cz = 0.06 - ramp_hz * math.cos(ramp_rx)
    b.box_center(
        "srv_ramp",
        pos=(26.0, 38.0, ramp_cz),
        size=(1.40, 1.005, ramp_hz),
        material="ramp_metal",
        solid=True,
        euler=(ramp_rx, 0.0, 0.0),
    )
    # Tactile yellow anti-slip warning strips at ramp bottom & top landings
    b.box("srv_ramp_tact_bot", 24.65, 36.82, 27.35, 36.98, 0.0, 0.004, "safety_yellow", solid=False)
    b.box("srv_ramp_tact_top", 24.65, 39.02, 27.35, 39.20, 0.12, 0.124, "safety_yellow", solid=False)
    # Brushed stainless steel safety handrails along West & East edges of ADA ramp (group=2 visual!)
    for rx_rail in (24.62, 27.38):
        for ry_post, rz_base in ((37.05, 0.0), (38.00, 0.06), (38.95, 0.12)):
            b.cyl(b._uid("ramp_post"), rx_rail, ry_post, rz_base, rz_base + 0.92, 0.022, "metal_chrome", solid=False)
        b.capsule(b._uid("ramp_rail_t"), (rx_rail, 37.05, 0.92), (rx_rail, 38.95, 1.04), 0.024, "metal_chrome")
        b.capsule(b._uid("ramp_rail_m"), (rx_rail, 37.05, 0.50), (rx_rail, 38.95, 0.62), 0.016, "metal_chrome")

    # Side apron walls framing the ramp (unchanged solid boxes)
    b.box("srv_apron_w", 19.62, 36.62, 24.55, 39.0, 0.0, 0.85, "mullion_dark", solid=True)
    b.box("srv_apron_e", 27.45, 36.62, 32.38, 39.0, 0.0, 0.85, "mullion_dark", solid=True)

    # 8x Detailed 42U Server Racks + Overhead Cable Ladder Trays + Far-North CRAC Precision Cooler
    for idx, ry0 in enumerate((40.2, 42.4, 44.6, 46.8), 1):
        b.add_server_rack(f"rack_w{idx}", 21.8, ry0, 23.8, ry0 + 1.5, 0.12, led_side="east")
        b.add_server_rack(f"rack_e{idx}", 28.2, ry0, 30.2, ry0 + 1.5, 0.12, led_side="west")
    # Overhead steel cable trays above racks (z=2.48m, never occludes aisle)
    for tx_tr in (22.8, 29.2):
        b.box(b._uid("srv_tray"), tx_tr - 0.28, 39.6, tx_tr + 0.28, 49.2, 2.48, 2.54, "accent_navy", solid=False)
    # CRAC precision cooling unit & UPS cabinet on far North wall (y=49.0..49.68, >4.8m from POI!)
    b.box("srv_crac", 24.2, 49.00, 27.8, 49.68, 0.12, 2.28, "metal_steel", solid=True)
    b.box("srv_crac_vent", 24.45, 48.98, 27.55, 49.00, 0.45, 1.55, "mullion_dark", solid=False)
    b.box("srv_crac_scr", 25.55, 48.98, 26.45, 49.00, 1.72, 2.08, "dashboard_mat", solid=False)

    # IT NOC Operations Room (x in [32.5, 40.5], y in [36.5, 49.78])
    b.wall_h("noc_s", 36.5, 32.5, 40.5, doors=[(35.4, 37.8)], glass=True)
    b.wall_v("noc_e", 40.5, 36.5, 49.78, doors=[(41.5, 43.7)], glass=True)
    b.box("noc_console", 34.4, 45.0, 38.8, 46.0, 0.0, 0.78, "desk_frame", solid=True)
    b.box("noc_cons_top", 34.36, 44.96, 38.84, 46.04, 0.78, 0.82, "oak_wood", solid=False)
    for k, mx in enumerate((35.1, 36.6, 38.1), 1):
        b.box(f"noc_mon_{k}", mx - 0.44, 45.78, mx + 0.44, 45.83, 0.90, 1.24, "mullion_dark", solid=False)
        b.box(f"noc_scr_{k}", mx - 0.41, 45.77, mx + 0.41, 45.78, 0.92, 1.22, "ide_screen_mat", solid=False)
        b.add_ergonomic_chair(f"noc_ch_{k}", mx, 44.52, back_dir="south", solid=False)
    # 3x2 Bezel-Framed Operations Video Wall on North wall
    b.box("noc_wall_frame", 33.6, 49.56, 39.6, 49.72, 0.95, 2.55, "mullion_dark", solid=False)
    for col in range(3):
        for row in range(2):
            sx0 = 33.72 + col * 1.94
            sz0 = 1.04 + row * 0.74
            b.box(
                f"noc_tile_{col}_{row}",
                sx0,
                49.54,
                sx0 + 1.86,
                49.56,
                sz0,
                sz0 + 0.68,
                "dashboard_mat",
                solid=False,
            )

    # =========================================================================
    # 12. ZONE 9 (NE): HR, PRINT HUB & MAILROOM
    # =========================================================================
    b.wall_h("mail_s", 36.5, 44.0, 59.78, doors=[(49.6, 52.4)], glass=True)
    b.wall_v("mail_w", 44.0, 36.5, 49.78, doors=[(41.2, 43.6)], glass=True)

    # Sorting table with barcode printer, scale & delivery boxes
    b.box("mail_sort_tbl", 54.0, 41.2, 56.6, 43.0, 0.0, 0.82, "oak_wood", solid=True)
    b.box("mail_scale", 54.3, 41.6, 54.85, 42.15, 0.82, 0.90, "metal_steel", solid=False)
    b.box("mail_box_t1", 55.2, 41.5, 55.78, 42.02, 0.82, 1.14, "cardboard_kraft", solid=False)
    b.box("mail_box_t2", 55.85, 41.8, 56.35, 42.45, 0.82, 1.04, "cardboard_kraft", solid=False)
    # Multifunction office copier/printer tower
    b.box("mail_copier", 45.2, 48.3, 48.2, 49.6, 0.0, 1.15, "metal_steel", solid=True)
    b.box("mail_cop_lid", 45.4, 48.4, 47.4, 49.4, 1.15, 1.24, "mullion_dark", solid=False)
    b.box("mail_cop_ui", 46.8, 48.26, 47.3, 48.34, 1.16, 1.32, "ide_screen_mat", solid=False)
    b.box("mail_cop_pap", 47.55, 48.55, 48.10, 49.30, 1.15, 1.34, "ceramic_white", solid=False)
    # Industrial parcel shelving packed with kraft cardboard delivery boxes
    b.box("mail_shelving", 51.0, 48.8, 58.6, 49.65, 0.0, 2.05, "walnut_wood", solid=True)
    for sh_z in (0.38, 0.98, 1.54):
        b.box(b._uid("msh_brd"), 51.06, 48.76, 58.54, 49.62, sh_z - 0.03, sh_z, "oak_wood", solid=False)
        for bx in (51.4, 52.6, 54.0, 55.5, 56.8, 57.9):
            w_box = 0.44 + ((int(bx * 10) + int(sh_z * 10)) % 3) * 0.14
            h_box = 0.26 + ((int(bx * 7) + int(sh_z * 13)) % 3) * 0.09
            b.box(
                b._uid("parcel"),
                bx - 0.5 * w_box,
                48.80,
                bx + 0.5 * w_box,
                49.30,
                sh_z,
                sh_z + h_box,
                "cardboard_kraft",
                solid=False,
            )
    b.add_potted_tree("mail_plant", 58.5, 37.8, 0.36, tall=True)

    # =========================================================================
    # NAMED POIS & CLEARANCE VERIFICATION (unchanged exact 13 POIs!)
    # =========================================================================
    pois: dict[str, dict[str, Any]] = {
        "lobby_home": {"label": "大堂充电位", "zone": "Grand Reception", "xyz": [4.0, 4.5, 0.0]},
        "reception_plaza": {"label": "前台广场", "zone": "Grand Reception", "xyz": [12.2, 8.8, 0.0]},
        "horizon_boardroom": {"label": "天际会议室", "zone": "Horizon Boardroom", "xyz": [25.5, 10.4, 0.0]},
        "nova_meeting": {"label": "新星会议室", "zone": "Nova Meeting Room", "xyz": [36.0, 11.8, 0.0]},
        "showroom_dock": {"label": "展厅快充区", "zone": "Robotics Showroom", "xyz": [53.2, 8.2, 0.0]},
        "cafe_pantry": {"label": "咖啡茶水间", "zone": "Cafe Pantry", "xyz": [9.4, 24.8, 0.0]},
        "eng_bullpen": {"label": "研发办公区", "zone": "Engineering Bullpen", "xyz": [30.0, 25.0, 0.0]},
        "design_studio": {"label": "硬件设计坊", "zone": "Design Studio", "xyz": [53.2, 25.2, 0.0]},
        "exec_library": {"label": "静思阅览室", "zone": "Executive Wing", "xyz": [12.3, 41.6, 0.0]},
        "server_approach": {"label": "机房坡道口", "zone": "North Boulevard", "xyz": [26.0, 34.8, 0.0]},
        "server_aisle": {"label": "机房巡检道", "zone": "Server Room (+0.12m)", "xyz": [26.0, 44.2, 0.12]},
        "noc_ops": {"label": "运维指挥室", "zone": "IT NOC", "xyz": [36.6, 41.8, 0.0]},
        "mailroom_hub": {"label": "文印收发室", "zone": "HR & Mailroom", "xyz": [50.8, 42.6, 0.0]},
    }

    # Verify every POI has >= 0.70 m XY clearance from every solid obstacle above floor level
    for pid, info in pois.items():
        px, py, pz = info["xyz"]
        for name, x0, y0, x1, y1, z0, z1 in b.solid_boxes:
            if z1 <= pz + 0.05:
                continue
            dx = max(x0 - px, 0.0, px - x1)
            dy = max(y0 - py, 0.0, py - y1)
            dist = math.hypot(dx, dy)
            if dist < 0.70:
                raise RuntimeError(
                    f"POI '{pid}' at ({px}, {py}, {pz}) is too close ({dist:.2f}m) to solid '{name}'"
                )

    xml_lines = [
        "<!--",
        "  LingTu 60m x 50m (3,000 m2) High-Detail Grade-A Full-Floor Corporate Office Scene.",
        "  Auto-generated by generate_office_floor_3000m2.py; same-source collision for MuJoCo & OctoMap,",
        "  with architectural procedural textures and group-2 visual detail layers.",
        "-->",
        '<mujoco model="lingtu_office_floor_3000m2">',
        '  <compiler angle="radian" autolimits="true" texturedir="../textures"/>',
        '  <option gravity="0 0 -9.81" timestep="0.005" integrator="Euler"',
        '          solver="Newton" iterations="100"/>',
        '  <size memory="160M"/>',
        "",
        "  <visual>",
        '    <headlight diffuse="0.34 0.35 0.37" ambient="0.30 0.31 0.33" specular="0.05 0.05 0.06"/>',
        '    <rgba haze="0.86 0.90 0.95 1"/>',
        '    <global azimuth="-45" elevation="-32" fovy="50"/>',
        '    <quality shadowsize="4096" offsamples="4"/>',
        "  </visual>",
        "",
        "  <asset>",
        '    <texture name="office_sky" type="skybox" builtin="gradient" rgb1="0.88 0.92 0.96" rgb2="0.72 0.78 0.86" width="512" height="512"/>',
        '    <texture name="tex_terrazzo" type="2d" file="terrazzo_lobby.png"/>',
        '    <texture name="tex_travertine" type="2d" file="corridor_travertine.png"/>',
        '    <texture name="tex_oak" type="2d" file="oak_plank.png"/>',
        '    <texture name="tex_walnut" type="2d" file="walnut_wood.png"/>',
        '    <texture name="tex_carpet_bullpen" type="2d" file="carpet_bullpen.png"/>',
        '    <texture name="tex_carpet_board" type="2d" file="carpet_boardroom.png"/>',
        '    <texture name="tex_carpet_lounge" type="2d" file="carpet_lounge.png"/>',
        '    <texture name="tex_concrete" type="2d" file="concrete_studio.png"/>',
        '    <texture name="tex_server_floor" type="2d" file="server_floor_tile.png"/>',
        '    <texture name="tex_plaster" type="2d" file="wall_plaster.png"/>',
        '    <texture name="tex_rack_front" type="2d" file="rack_front_42u.png"/>',
        '    <texture name="tex_dashboard" type="2d" file="dashboard_screen.png"/>',
        '    <texture name="tex_dashboard_pos_y" type="2d" file="dashboard_screen_pos_y.png"/>',
        '    <texture name="tex_ide" type="2d" file="ide_screen.png"/>',
        '    <texture name="tex_logo_wall" type="2d" file="logo_feature_wall.png"/>',
        '    <texture name="tex_ramp_hazard" type="2d" file="safety_hazard_ramp.png"/>',
        "",
        '    <material name="floor_stone" texture="tex_terrazzo" texrepeat="0.34 0.34" texuniform="true" rgba="1 1 1 1" shininess="0.10" specular="0.14"/>',
        '    <material name="floor_corridor" texture="tex_travertine" texrepeat="0.42 0.42" texuniform="true" rgba="1 1 1 1" shininess="0.12" specular="0.16"/>',
        '    <material name="floor_oak" texture="tex_oak" texrepeat="0.72 0.72" texuniform="true" rgba="1 1 1 1" shininess="0.08" specular="0.10"/>',
        '    <material name="floor_concrete" texture="tex_concrete" texrepeat="0.25 0.25" texuniform="true" rgba="1 1 1 1" shininess="0.06" specular="0.08"/>',
        '    <material name="floor_server" texture="tex_server_floor" texrepeat="0.42 0.42" texuniform="true" rgba="1 1 1 1" shininess="0.12" specular="0.14"/>',
        '    <material name="ramp_metal" texture="tex_ramp_hazard" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" shininess="0.10" specular="0.14"/>',
        '    <material name="carpet_warm" texture="tex_carpet_lounge" texrepeat="0.42 0.42" texuniform="true" rgba="1 1 1 1" shininess="0.01" specular="0.02"/>',
        '    <material name="carpet_slate" texture="tex_carpet_board" texrepeat="0.42 0.42" texuniform="true" rgba="1 1 1 1" shininess="0.01" specular="0.02"/>',
        '    <material name="carpet_bluegrey" texture="tex_carpet_bullpen" texrepeat="0.42 0.42" texuniform="true" rgba="1 1 1 1" shininess="0.01" specular="0.02"/>',
        '    <material name="wall_plaster" texture="tex_plaster" texrepeat="0.28 0.28" texuniform="true" rgba="1 1 1 1" shininess="0.02" specular="0.04"/>',
        '    <material name="wall_exterior" texture="tex_plaster" texrepeat="0.28 0.28" texuniform="true" rgba="0.90 0.91 0.93 1" shininess="0.02" specular="0.04"/>',
        '    <material name="column_concrete" rgba="0.62 0.64 0.67 1" shininess="0.04" specular="0.06"/>',
        '    <material name="glass_wall" rgba="0.54 0.76 0.86 0.28" shininess="0.48" specular="0.40"/>',
        '    <material name="window_sky" rgba="0.72 0.86 0.96 0.82" emission="0.18" shininess="0.55" specular="0.45"/>',
        '    <material name="glass_frosted" rgba="0.90 0.94 0.96 0.56" shininess="0.08" specular="0.08"/>',
        '    <material name="mullion_dark" rgba="0.16 0.18 0.21 1" shininess="0.14" specular="0.20"/>',
        '    <material name="walnut_wood" texture="tex_walnut" texrepeat="0.80 0.80" texuniform="true" rgba="1 1 1 1" shininess="0.12" specular="0.14"/>',
        '    <material name="oak_wood" texture="tex_oak" texrepeat="0.85 0.85" texuniform="true" rgba="1 1 1 1" shininess="0.10" specular="0.12"/>',
        '    <material name="marble_white" rgba="0.94 0.93 0.91 1" shininess="0.26" specular="0.28"/>',
        '    <material name="brass_trim" rgba="0.74 0.60 0.34 1" shininess="0.34" specular="0.36"/>',
        '    <material name="desk_frame" rgba="0.22 0.24 0.27 1" shininess="0.10" specular="0.12"/>',
        '    <material name="felt_blue" rgba="0.24 0.36 0.48 1" shininess="0.01" specular="0.02"/>',
        '    <material name="chair_charcoal" rgba="0.19 0.21 0.24 1" shininess="0.03" specular="0.05"/>',
        '    <material name="sofa_slate" rgba="0.30 0.35 0.42 1" shininess="0.02" specular="0.03"/>',
        '    <material name="pillow_terracotta" rgba="0.74 0.36 0.24 1" shininess="0.02" specular="0.03"/>',
        '    <material name="pillow_cream" rgba="0.90 0.87 0.80 1" shininess="0.02" specular="0.03"/>',
        '    <material name="ceramic_white" rgba="0.95 0.95 0.94 1" shininess="0.35" specular="0.30"/>',
        '    <material name="screen_dark" rgba="0.07 0.09 0.12 1" shininess="0.30" specular="0.30"/>',
        '    <material name="dashboard_mat" texture="tex_dashboard" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.34" shininess="0.25"/>',
        '    <material name="dashboard_pos_y_mat" texture="tex_dashboard_pos_y" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.34" shininess="0.25"/>',
        '    <material name="ide_screen_mat" texture="tex_ide" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.30" shininess="0.20"/>',
        '    <material name="logo_wall_mat" texture="tex_logo_wall" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.22" shininess="0.14"/>',
        '    <material name="rack_front_mat" texture="tex_rack_front" texrepeat="1 1" texuniform="false" rgba="1 1 1 1" emission="0.40" shininess="0.14"/>',
        '    <material name="metal_steel" rgba="0.64 0.67 0.71 1" shininess="0.26" specular="0.28"/>',
        '    <material name="metal_chrome" rgba="0.80 0.83 0.86 1" shininess="0.50" specular="0.55"/>',
        '    <material name="rack_black" rgba="0.11 0.13 0.16 1" shininess="0.14" specular="0.18"/>',
        '    <material name="led_cyan" rgba="0.12 0.80 0.92 1" emission="0.55"/>',
        '    <material name="led_warm" rgba="0.98 0.86 0.66 1" emission="0.45"/>',
        '    <material name="dock_green" rgba="0.14 0.78 0.44 0.90" emission="0.22"/>',
        '    <material name="safety_yellow" rgba="0.92 0.70 0.12 1" shininess="0.08" specular="0.10"/>',
        '    <material name="esd_green" rgba="0.22 0.54 0.42 1" shininess="0.04" specular="0.06"/>',
        '    <material name="accent_navy" rgba="0.14 0.26 0.44 1" shininess="0.08" specular="0.10"/>',
        '    <material name="accent_teal" rgba="0.16 0.56 0.62 1" shininess="0.08" specular="0.10"/>',
        '    <material name="accent_crimson" rgba="0.72 0.18 0.16 1" shininess="0.12" specular="0.14"/>',
        '    <material name="cardboard_kraft" rgba="0.72 0.56 0.38 1" shininess="0.02" specular="0.02"/>',
        '    <material name="planter_stone" rgba="0.78 0.76 0.72 1" shininess="0.03" specular="0.05"/>',
        '    <material name="soil_dark" rgba="0.22 0.17 0.13 1" shininess="0.01" specular="0.01"/>',
        '    <material name="plant_green" rgba="0.22 0.48 0.26 1" shininess="0.04" specular="0.05"/>',
        '    <material name="plant_dark" rgba="0.15 0.36 0.19 1" shininess="0.04" specular="0.05"/>',
        '    <material name="plant_olive" rgba="0.34 0.54 0.28 1" shininess="0.04" specular="0.05"/>',
        '    <material name="robot_mat" rgba="0.18 0.38 0.76 1"/>',
        "  </asset>",
        "",
        "  <worldbody>",
        *b.geoms,
        "",
        '    <body name="robot_placeholder" pos="4.0 4.5 0.48">',
        '      <freejoint name="robot_root"/>',
        '      <geom name="chassis" type="box" size="0.42 0.28 0.10"',
        '            material="robot_mat" mass="22" conaffinity="1"/>',
        '      <inertial pos="0 0 0" mass="22" diaginertia="0.78 1.18 1.18"/>',
        "    </body>",
        "",
        '    <light name="sun_key" pos="14 -12 36" dir="0.22 0.30 -1.0" diffuse="0.72 0.70 0.66" specular="0.14 0.14 0.14" castshadow="true"/>',
        '    <light name="fill_nw" pos="12 42 20" dir="0.25 -0.25 -1.0" diffuse="0.28 0.30 0.35" specular="0.04 0.04 0.04" castshadow="false"/>',
        '    <light name="fill_se" pos="50 12 20" dir="-0.25 0.25 -1.0" diffuse="0.26 0.27 0.29" specular="0.04 0.04 0.04" castshadow="false"/>',
        '    <light name="bounce_ctr" pos="30 25 14" dir="0 0 -1" diffuse="0.16 0.16 0.15" specular="0.02 0.02 0.02" castshadow="false"/>',
        "  </worldbody>",
        "</mujoco>",
        "",
    ]

    meta = {
        "id": "office_floor_3000m2",
        "area_m2": FLOOR_W * FLOOR_H,
        "bounds_xy_m": [0.0, 0.0, FLOOR_W, FLOOR_H],
        "geom_count": len(b.geoms),
        "solid_obstacle_count": len(b.solid_boxes),
        "default_start": [4.0, 4.5, 0.48],
        "pois": pois,
        "recommended_tours": {
            "grand_office_tour_return_home": {
                "loop_mode": "return_home",
                "waypoints": [
                    {"id": "reception", "poi": "reception_plaza", "pass_through": True},
                    {"id": "cafe", "poi": "cafe_pantry", "pass_through": True},
                    {"id": "bullpen", "poi": "eng_bullpen", "pass_through": True},
                    {"id": "server_entry", "poi": "server_approach", "pass_through": True},
                    {"id": "server_aisle", "poi": "server_aisle", "pass_through": False, "dwell_s": 2.0},
                    {"id": "mailroom", "poi": "mailroom_hub", "pass_through": True},
                    {"id": "studio", "poi": "design_studio", "pass_through": True},
                    {"id": "showroom", "poi": "showroom_dock", "pass_through": True},
                    {"id": "boardroom", "poi": "horizon_boardroom", "pass_through": True},
                ],
            },
            "rush_hour_ping_pong": {
                "loop_mode": "ping_pong",
                "loop_count": 1,
                "waypoints": [
                    {"id": "reception", "poi": "reception_plaza", "pass_through": True},
                    {"id": "bullpen", "poi": "eng_bullpen", "pass_through": True},
                    {"id": "studio", "poi": "design_studio", "pass_through": True},
                ],
            },
            "blocked_room_skip_tour": {
                "loop_mode": "once",
                "failure_policy": "skip",
                "optimize_order": True,
                "waypoints": [
                    {"id": "boardroom", "poi": "horizon_boardroom", "pass_through": True},
                    {"id": "nova_blocked", "poi": "nova_meeting", "pass_through": False},
                    {"id": "cafe", "poi": "cafe_pantry", "pass_through": True},
                    {"id": "exec_lib", "poi": "exec_library", "pass_through": False},
                ],
            },
        },
    }
    return "\n".join(xml_lines), meta


def main() -> None:
    made_tex = generate_all_textures(TEX_DIR)
    xml_text, meta = build_office()
    XML_OUT.parent.mkdir(parents=True, exist_ok=True)
    XML_OUT.write_text(xml_text, encoding="utf-8")
    META_OUT.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(
        f"Generated {XML_OUT} ({meta['area_m2']:.0f} m2, {meta['geom_count']} geoms, "
        f"{meta['solid_obstacle_count']} solid obstacles, {len(meta['pois'])} verified POIs, "
        f"{len(made_tex)} textures)"
    )


if __name__ == "__main__":
    main()
