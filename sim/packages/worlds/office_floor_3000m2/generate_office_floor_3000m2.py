#!/usr/bin/env python3
"""Generate the deterministic 60m x 50m (3,000 m2) full-floor Grade-A corporate office MuJoCo world.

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
from pathlib import Path
from typing import Any

PKG_DIR = Path(__file__).resolve().parent
XML_OUT = PKG_DIR / "physics" / "office_floor_3000m2.xml"
META_OUT = PKG_DIR / "layout_metadata.json"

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
        return f"{prefix}_{self._seq:03d}"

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
            if euler is None and (cz + sz) > 0.14 and (cz - sz) < 1.8:
                self.solid_boxes.append((name, cx - sx, cy - sy, cx + sx, cy + sy, cz - sz, cz + sz))
        else:
            col = 'contype="0" conaffinity="0"'
        self.geoms.append(
            f'    <geom name="{name}" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f'{euler_attr} size="{sx:.4f} {sy:.4f} {sz:.4f}" material="{material}" {col}/>'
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
    ) -> None:
        cz = 0.5 * (z0 + z1)
        hz = 0.5 * abs(z1 - z0)
        if hz <= 1e-4 or radius <= 1e-4:
            return
        if solid:
            col = f'contype="1" conaffinity="1" condim="{condim}"'
            if z1 > 0.14 and z0 < 1.8:
                self.solid_boxes.append(
                    (name, cx - radius, cy - radius, cx + radius, cy + radius, z0, z1)
                )
        else:
            col = 'contype="0" conaffinity="0"'
        self.geoms.append(
            f'    <geom name="{name}" type="cylinder" pos="{cx:.4f} {cy:.4f} {cz:.4f}"'
            f' size="{radius:.4f} {hz:.4f}" material="{material}" {col}/>'
        )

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
            # Door header lintel above 2.30 m (visual + LiDAR architectural frame, above robot head)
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
            cur = max(cur, dx1)
        if cur < x1 - 0.05:
            spans.append((cur, x1))

        for sx0, sx1 in spans:
            if glass:
                # Low kickplate curb + full tempered glass panel + aluminum top rail & mullions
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
                # Vertical mullions every ~2.0 m (visual framing, non-protruding)
                span_len = sx1 - sx0
                n_mul = max(1, int(round(span_len / 2.0)))
                for k in range(n_mul + 1):
                    mx = sx0 + (k / n_mul) * span_len
                    self.box(
                        self._uid(f"{prefix}_mul"),
                        mx - 0.04,
                        y - 0.055,
                        mx + 0.04,
                        y + 0.055,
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
                # Subtle dark architectural baseboard trim
                self.box(
                    self._uid(f"{prefix}_trim"),
                    sx0,
                    y - thick * 0.5 - 0.008,
                    sx1,
                    y + thick * 0.5 + 0.008,
                    0.0,
                    0.10,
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
                n_mul = max(1, int(round(span_len / 2.0)))
                for k in range(n_mul + 1):
                    my = sy0 + (k / n_mul) * span_len
                    self.box(
                        self._uid(f"{prefix}_mul"),
                        x - 0.055,
                        my - 0.04,
                        x + 0.055,
                        my + 0.04,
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
                    x - thick * 0.5 - 0.008,
                    sy0,
                    x + thick * 0.5 + 0.008,
                    sy1,
                    0.0,
                    0.10,
                    "mullion_dark",
                    solid=False,
                )

    def add_workstation_pod(self, name: str, cx: float, cy: float) -> None:
        """4-seat back-to-back engineering workstation desk cluster (3.2m x 1.5m)."""
        # Solid desk core footprint so LiDAR/OctoMap/physics match cleanly without thin-leg snagging
        self.box(f"{name}_body", cx - 1.60, cy - 0.72, cx + 1.60, cy + 0.72, 0.0, 0.72, "desk_frame", solid=True)
        # Warm oak desktop surface (visual top cap)
        self.box(f"{name}_top", cx - 1.62, cy - 0.74, cx + 1.62, cy + 0.74, 0.72, 0.76, "oak_wood", solid=False)
        # Acoustic felt center privacy divider
        self.box(f"{name}_div", cx - 1.55, cy - 0.03, cx + 1.55, cy + 0.03, 0.76, 1.18, "felt_blue", solid=True)
        # 4 monitors (2 facing South, 2 facing North — visual details)
        for dx in (-0.82, 0.82):
            for sgn in (-1.0, 1.0):
                my = cy + sgn * 0.16
                self.box(
                    self._uid(f"{name}_mon"),
                    cx + dx - 0.30,
                    my - 0.025,
                    cx + dx + 0.30,
                    my + 0.025,
                    0.86,
                    1.20,
                    "screen_dark",
                    solid=False,
                )
                # Tucked ergonomic chairs (visual inside footprint margin)
                cy_ch = cy + sgn * 0.96
                self.box(
                    self._uid(f"{name}_ch"),
                    cx + dx - 0.24,
                    cy_ch - 0.22,
                    cx + dx + 0.24,
                    cy_ch + 0.22,
                    0.0,
                    0.46,
                    "chair_charcoal",
                    solid=True,
                )
                self.box(
                    self._uid(f"{name}_chb"),
                    cx + dx - 0.22,
                    cy_ch + sgn * 0.17 - 0.04,
                    cx + dx + 0.22,
                    cy_ch + sgn * 0.17 + 0.04,
                    0.46,
                    0.96,
                    "chair_charcoal",
                    solid=False,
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
        hx, hy = 0.5 * lx, 0.5 * ly
        self.box(f"{name}_ped", cx - hx * 0.82, cy - hy * 0.76, cx + hx * 0.82, cy + hy * 0.76, 0.0, 0.72, "desk_frame", solid=True)
        self.box(f"{name}_top", cx - hx, cy - hy, cx + hx, cy + hy, 0.72, 0.76, mat, solid=True)
        if seats_per_side > 0:
            step = lx / (seats_per_side + 0.6)
            start = cx - 0.5 * step * (seats_per_side - 1)
            for i in range(seats_per_side):
                sx = start + i * step
                for sgn in (-1.0, 1.0):
                    sy = cy + sgn * (hy + 0.34)
                    self.box(
                        self._uid(f"{name}_chair"),
                        sx - 0.23,
                        sy - 0.22,
                        sx + 0.23,
                        sy + 0.22,
                        0.0,
                        0.46,
                        "chair_charcoal",
                        solid=True,
                    )
                    self.box(
                        self._uid(f"{name}_back"),
                        sx - 0.21,
                        sy + sgn * 0.18 - 0.04,
                        sx + 0.21,
                        sy + sgn * 0.18 + 0.04,
                        0.46,
                        0.96,
                        "chair_charcoal",
                        solid=False,
                    )

    def add_planter(self, name: str, cx: float, cy: float, r: float = 0.36) -> None:
        self.cyl(f"{name}_pot", cx, cy, 0.0, 0.58, r, "planter_stone", solid=True)
        self.cyl(f"{name}_fol1", cx, cy, 0.56, 1.32, r * 0.85, "plant_green", solid=False)
        self.cyl(f"{name}_fol2", cx + 0.06, cy - 0.05, 1.10, 1.62, r * 0.58, "plant_dark", solid=False)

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
        hx, hy = 0.5 * lx, 0.5 * ly
        self.box(f"{name}_base", cx - hx, cy - hy, cx + hx, cy + hy, 0.0, 0.44, mat, solid=True)
        if facing == "north":
            self.box(f"{name}_back", cx - hx, cy - hy, cx + hx, cy - hy + 0.22, 0.44, 0.84, mat, solid=True)
        elif facing == "south":
            self.box(f"{name}_back", cx - hx, cy + hy - 0.22, cx + hx, cy + hy, 0.44, 0.84, mat, solid=True)
        elif facing == "east":
            self.box(f"{name}_back", cx - hx, cy - hy, cx - hx + 0.22, cy + hy, 0.44, 0.84, mat, solid=True)
        else:
            self.box(f"{name}_back", cx + hx - 0.22, cy - hy, cx + hx, cy + hy, 0.44, 0.84, mat, solid=True)

    def add_server_rack(self, name: str, x0: float, y0: float, x1: float, y1: float, z_base: float, led_side: str) -> None:
        self.box(f"{name}_cab", x0, y0, x1, y1, z_base, z_base + 2.15, "rack_black", solid=True)
        # Visual glowing cyan/emerald telemetry strip facing the central inspection aisle
        lx = x1 + 0.008 if led_side == "east" else x0 - 0.008
        self.box(
            f"{name}_led",
            lx - 0.008,
            y0 + 0.10,
            lx + 0.008,
            y1 - 0.10,
            z_base + 0.35,
            z_base + 1.95,
            "led_cyan",
            solid=False,
        )


def build_office() -> tuple[str, dict[str, Any]]:
    b = OfficeBuilder()

    # =========================================================================
    # 1. BASE ARCHITECTURAL FLOOR & ZONE SURFACE INLAYS (60m x 50m = 3,000 m2)
    # =========================================================================
    b.box("ground_main", 0.0, 0.0, FLOOR_W, FLOOR_H, -0.10, 0.0, "floor_stone", solid=True)

    # Visual-only architectural flooring zones (contype=0 so zero foot snag!)
    # Main Circulation Corridors (warm travertine stone runners)
    b.box("inlay_blvd_south", 0.3, 13.6, 59.7, 17.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_blvd_north", 0.3, 32.6, 59.7, 36.4, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_west", 16.1, 0.3, 19.4, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    b.box("inlay_ave_east", 40.6, 0.3, 43.9, 49.7, -0.003, 0.002, "floor_corridor", solid=False)
    # Zone carpets / oak flooring
    b.box("inlay_lobby_rug", 1.8, 7.6, 7.2, 12.6, -0.002, 0.003, "carpet_warm", solid=False)
    b.box("inlay_boardroom_carpet", 20.0, 0.8, 31.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_meeting_carpet", 32.0, 0.8, 40.0, 12.9, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_cafe_oak", 0.4, 17.7, 15.8, 32.3, -0.002, 0.003, "floor_oak", solid=False)
    b.box("inlay_bullpen_carpet", 19.8, 17.8, 40.2, 32.2, -0.002, 0.003, "carpet_bluegrey", solid=False)
    b.box("inlay_studio_floor", 44.3, 17.8, 59.5, 32.2, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_exec_carpet", 0.5, 36.8, 15.6, 49.4, -0.002, 0.003, "carpet_warm", solid=False)
    b.box("inlay_showroom_track", 45.2, 2.2, 58.6, 12.2, -0.002, 0.003, "floor_concrete", solid=False)
    b.box("inlay_noc_carpet", 32.8, 36.8, 40.2, 49.4, -0.002, 0.003, "carpet_slate", solid=False)
    b.box("inlay_mailroom_floor", 44.3, 36.8, 59.5, 49.4, -0.002, 0.003, "floor_concrete", solid=False)

    # =========================================================================
    # 2. BUILDING PERIMETER ENVELOPE (60m x 50m)
    # =========================================================================
    b.box("perim_south", 0.0, 0.0, FLOOR_W, 0.22, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_north", 0.0, FLOOR_H - 0.22, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_west", 0.0, 0.0, 0.22, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)
    b.box("perim_east", FLOOR_W - 0.22, 0.0, FLOOR_W, FLOOR_H, 0.0, WALL_H + 0.15, "wall_exterior", solid=True)

    # Subtle architectural facade window mullions on perimeter walls (visual richness)
    for x_m in range(4, 58, 6):
        b.box(f"win_s_{x_m}", x_m - 1.8, 0.20, x_m + 1.8, 0.26, 0.85, 2.55, "glass_wall", solid=False)
        b.box(f"win_n_{x_m}", x_m - 1.8, FLOOR_H - 0.26, x_m + 1.8, FLOOR_H - 0.20, 0.85, 2.55, "glass_wall", solid=False)

    # =========================================================================
    # 3. STRUCTURAL COLUMNS AT BOULEVARD JUNCTIONS (0.50m x 0.50m architectural piers)
    # =========================================================================
    col_coords = [
        (16.0, 13.5), (19.5, 13.5), (40.5, 13.5), (44.0, 13.5),
        (16.0, 17.5), (19.5, 17.5), (40.5, 17.5), (44.0, 17.5),
        (16.0, 32.5), (19.5, 32.5), (40.5, 32.5), (44.0, 32.5),
        (16.0, 36.5), (19.5, 36.5), (40.5, 36.5), (44.0, 36.5),
    ]
    for idx, (cx, cy) in enumerate(col_coords, 1):
        b.box(f"col_pier_{idx:02d}", cx - 0.24, cy - 0.24, cx + 0.24, cy + 0.24, 0.0, WALL_H + 0.15, "column_concrete", solid=True)

    # =========================================================================
    # 4. ZONE 1 (SW): GRAND RECEPTION, ELEVATOR CORE & HOME CHARGING BAY
    # =========================================================================
    # North wall facing South Boulevard (wide 4.2m grand archway x in [10.0, 14.2])
    b.wall_h("lobby_n", 13.5, 0.22, 16.0, doors=[(10.0, 14.2)], glass=False)
    # East wall facing West Avenue (wide 3.6m portal y in [6.8, 10.4])
    b.wall_v("lobby_e", 16.0, 0.22, 13.5, doors=[(6.8, 10.4)], glass=True)
    # Elevator bank alcoves on West wall (visual brushed steel elevator doors + dividers)
    for k, ey in enumerate((2.5, 5.2, 7.9), 1):
        b.box(f"elev_door_{k}", 0.22, ey - 0.72, 0.30, ey + 0.72, 0.0, 2.25, "metal_steel", solid=False)
    # Walnut + Marble Reception Counter (facing South Boulevard & Visitor Lounge)
    b.box("recep_desk_main", 7.4, 4.4, 11.4, 5.25, 0.0, 1.05, "walnut_wood", solid=True)
    b.box("recep_desk_top", 7.35, 4.35, 11.45, 5.30, 1.05, 1.11, "marble_white", solid=False)
    b.box("recep_backdrop", 8.0, 2.1, 10.8, 2.35, 0.0, 2.45, "walnut_wood", solid=True)
    b.box("recep_logo_bar", 8.6, 2.35, 10.2, 2.40, 1.55, 1.85, "led_cyan", solid=False)
    # Visitor Lounge (NW corner of Reception)
    b.add_sofa("lobby_sofa_n", 4.5, 11.6, 2.8, 0.90, facing="south")
    b.add_sofa("lobby_sofa_w", 2.3, 9.6, 0.90, 2.2, facing="east")
    b.box("lobby_coffee_tbl", 4.1, 9.5, 5.5, 10.4, 0.0, 0.42, "oak_wood", solid=True)
    b.add_planter("lobby_plant_1", 1.2, 12.2, 0.38)
    b.add_planter("lobby_plant_2", 14.9, 1.2, 0.38)
    # Home Charging Dock Pad at (4.0, 4.5) (visual floor pad + slim back wall charger)
    b.cyl("home_dock_pad", 4.0, 4.5, 0.0, 0.015, 0.65, "dock_green", solid=False)
    b.box("home_dock_pillar", 3.65, 0.25, 4.35, 0.58, 0.0, 0.95, "mullion_dark", solid=True)

    # =========================================================================
    # 5. ZONE 2 (SC): HORIZON GLASS BOARDROOM + ATLAS & NOVA MEETING ROOMS
    # =========================================================================
    # Horizon Boardroom: x in [19.5, 31.5], y in [0.22, 13.5]
    b.wall_h("horizon_n", 13.5, 19.5, 31.5, doors=[(24.2, 26.8)], glass=True)
    b.wall_v("horizon_w", 19.5, 0.22, 13.5, doors=[(5.8, 8.2)], glass=True)
    b.wall_v("horizon_e", 31.5, 0.22, 13.5, doors=[], glass=False)
    b.add_conference_table("horizon_tbl", 25.5, 6.2, 5.4, 1.8, seats_per_side=4, mat="walnut_wood")
    # 98-inch wall presentation display + credenza along South wall
    b.box("horizon_cred", 23.0, 0.28, 28.0, 0.82, 0.0, 0.72, "walnut_wood", solid=True)
    b.box("horizon_tv", 23.8, 0.24, 27.2, 0.34, 1.05, 2.25, "screen_dark", solid=False)
    b.add_planter("horizon_plant", 20.5, 1.2, 0.35)

    # Atlas (South) & Nova (North) Meeting Rooms: x in [31.5, 40.5]
    b.wall_h("atlas_nova_div", 6.8, 31.5, 40.5, doors=[], glass=False)
    b.wall_h("nova_n", 13.5, 31.5, 40.5, doors=[(34.8, 37.2)], glass=True)
    b.wall_v("atlas_nova_e", 40.5, 0.22, 13.5, doors=[(2.4, 4.6)], glass=True)
    b.add_conference_table("atlas_tbl", 35.4, 3.5, 3.2, 1.3, seats_per_side=3, mat="oak_wood")
    b.add_conference_table("nova_tbl", 36.0, 9.6, 3.2, 1.3, seats_per_side=3, mat="oak_wood")

    # =========================================================================
    # 6. ZONE 3 (SE): ROBOTICS SHOWROOM & FAST-CHARGE LAB
    # =========================================================================
    b.wall_h("showroom_n", 13.5, 44.0, 59.78, doors=[(48.0, 51.2)], glass=True)
    b.wall_v("showroom_w", 44.0, 0.22, 13.5, doors=[(5.6, 8.2)], glass=True)
    # 3 matte dark exhibition plinths spaced cleanly along South & East edges
    b.box("plinth_1", 46.2, 1.6, 48.0, 2.7, 0.0, 0.68, "mullion_dark", solid=True)
    b.box("plinth_2", 50.8, 1.6, 52.6, 2.7, 0.0, 0.68, "mullion_dark", solid=True)
    b.box("plinth_3", 56.8, 9.6, 58.6, 11.4, 0.0, 0.68, "mullion_dark", solid=True)
    # Tool cabinet along East wall + Secondary Charging Dock at (56.5, 4.2)
    b.box("showroom_cab", 58.9, 5.6, 59.7, 8.6, 0.0, 1.65, "metal_steel", solid=True)
    b.cyl("showroom_dock_pad", 56.5, 4.2, 0.0, 0.015, 0.62, "dock_green", solid=False)
    b.add_planter("showroom_plant", 45.0, 12.2, 0.36)

    # =========================================================================
    # 7. ZONE 4 (MW): CAFE, ESPRESSO BAR & COLLABORATIVE TOWN-HALL PANTRY
    # =========================================================================
    # Open portals to South Blvd, North Blvd, and West Ave
    b.wall_h("cafe_s", 17.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True)
    b.wall_h("cafe_n", 32.5, 0.22, 16.0, doors=[(7.2, 11.2)], glass=True)
    b.wall_v("cafe_e", 16.0, 17.5, 32.5, doors=[(23.0, 27.0)], glass=True)
    # Espresso & Pantry Back Counter along West wall
    b.box("cafe_counter", 0.30, 20.0, 1.45, 29.8, 0.0, 0.94, "walnut_wood", solid=True)
    b.box("cafe_counter_top", 0.28, 19.95, 1.50, 29.85, 0.94, 1.00, "marble_white", solid=False)
    b.box("cafe_espresso", 0.55, 24.4, 1.25, 25.4, 1.00, 1.52, "metal_steel", solid=False)
    # Serving Island Bar
    b.box("cafe_island", 3.4, 23.0, 4.5, 27.0, 0.0, 0.96, "oak_wood", solid=True)
    b.box("cafe_island_top", 3.35, 22.95, 4.55, 27.05, 0.96, 1.02, "marble_white", solid=False)
    # 4 Round Cafe Bistro Tables (leaving wide >2.4m walkways through center x=9.2 and y=25.0)
    for k, (tx, ty) in enumerate([(6.8, 20.6), (13.0, 20.6), (6.8, 29.4), (13.0, 29.4)], 1):
        b.cyl(f"bistro_base_{k}", tx, ty, 0.0, 0.72, 0.44, "desk_frame", solid=True)
        b.cyl(f"bistro_top_{k}", tx, ty, 0.72, 0.76, 0.56, "oak_wood", solid=True)
    b.add_planter("cafe_plant_1", 14.8, 18.7, 0.36)
    b.add_planter("cafe_plant_2", 14.8, 31.3, 0.36)

    # =========================================================================
    # 8. ZONE 5 (MC): OPEN ENGINEERING BULLPEN (6 WORKSTATION PODS, WIDE AISLES)
    # =========================================================================
    # Low architectural planters framing the open bullpen (no enclosing walls — genuine open-plan!)
    for k, (px, py) in enumerate(
        [(20.4, 18.2), (26.6, 18.2), (33.4, 18.2), (39.6, 18.2),
         (20.4, 31.8), (26.6, 31.8), (33.4, 31.8), (39.6, 31.8)], 1
    ):
        b.box(f"bp_planter_{k}", px - 0.65, py - 0.22, px + 0.65, py + 0.22, 0.0, 0.78, "planter_stone", solid=True)
        b.box(f"bp_hedge_{k}", px - 0.58, py - 0.16, px + 0.58, py + 0.16, 0.78, 1.12, "plant_green", solid=False)
    # 6 Workstation Pods in crisp 3x2 grid:
    # X centers: 23.0, 30.0, 37.0 (pod width 3.2m => 3.8m center-to-center aisles = 3.8m clear!)
    # Y centers: 21.4, 28.6 (pod+chairs span ~2.4m => central E-W aisle y in [22.8, 27.2] = 4.4m clear!)
    for r_idx, py in enumerate((21.2, 28.8), 1):
        for c_idx, px in enumerate((23.0, 30.0, 37.0), 1):
            b.add_workstation_pod(f"pod_r{r_idx}c{c_idx}", px, py)

    # =========================================================================
    # 9. ZONE 6 (ME): DESIGN & HARDWARE PROTOTYPING STUDIO
    # =========================================================================
    b.wall_h("studio_s", 17.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True)
    b.wall_h("studio_n", 32.5, 44.0, 59.78, doors=[(50.4, 53.2)], glass=True)
    b.wall_v("studio_w", 44.0, 17.5, 32.5, doors=[(23.6, 26.4)], glass=True)
    # Central prototyping workbench island (offset slightly to keep clear circulation ring!)
    b.box("studio_island_base", 48.2, 22.8, 51.4, 24.1, 0.0, 0.84, "desk_frame", solid=True)
    b.box("studio_island_top", 48.1, 22.7, 51.5, 24.2, 0.84, 0.89, "oak_wood", solid=True)
    # 3D printer & electronics bench along East wall
    b.box("studio_ebench", 58.2, 19.6, 59.7, 30.4, 0.0, 0.88, "metal_steel", solid=True)
    b.box("studio_printer_1", 58.4, 21.5, 59.3, 22.4, 0.88, 1.55, "mullion_dark", solid=False)
    b.box("studio_printer_2", 58.4, 27.4, 59.3, 28.3, 0.88, 1.55, "mullion_dark", solid=False)
    # Collaborative lounge sofa in North-East corner of studio
    b.add_sofa("studio_sofa", 54.6, 30.6, 2.8, 0.88, facing="south")
    b.box("studio_pinboard", 45.2, 29.2, 47.8, 29.45, 0.0, 1.85, "felt_blue", solid=True)
    b.add_planter("studio_plant", 45.2, 18.8, 0.36)

    # =========================================================================
    # 10. ZONE 7 (NW): EXECUTIVE CEO SUITE & QUIET LIBRARY / FOCUS WING
    # =========================================================================
    b.wall_h("exec_s", 36.5, 0.22, 16.0, doors=[(4.0, 6.2), (11.1, 13.5)], glass=True)
    b.wall_v("exec_div", 8.6, 36.5, 49.78, doors=[], glass=False)
    b.wall_v("exec_e", 16.0, 36.5, 49.78, doors=[(41.4, 43.8)], glass=True)
    # CEO Suite (x in [0.22, 8.6])
    b.box("ceo_desk", 2.8, 45.2, 5.8, 46.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.box("ceo_return", 5.0, 43.8, 5.8, 45.2, 0.0, 0.76, "walnut_wood", solid=True)
    b.box("ceo_credenza", 1.8, 48.9, 6.8, 49.65, 0.0, 0.82, "walnut_wood", solid=True)
    b.add_sofa("ceo_sofa", 2.0, 39.8, 0.90, 2.4, facing="east")
    b.add_planter("ceo_plant", 7.4, 48.4, 0.36)
    # Quiet Library / Focus Room (x in [8.6, 16.0])
    b.box("lib_shelf", 9.6, 48.9, 15.0, 49.65, 0.0, 2.10, "walnut_wood", solid=True)
    b.box("lib_table", 10.6, 44.8, 13.8, 46.0, 0.0, 0.76, "oak_wood", solid=True)
    b.add_planter("lib_plant", 9.6, 37.7, 0.34)

    # =========================================================================
    # 11. ZONE 8 (NC): RAISED-FLOOR SERVER ROOM (+0.12 m + RAMP) & IT NOC
    # =========================================================================
    # Server Room: x in [19.5, 32.5], y in [36.5, 49.78]
    # Main entrance on South wall (x in [24.8, 27.2], 2.4m clear), maintenance exit on East (y in [42.0, 44.0])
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
    # Side apron walls framing the ramp (prevent stepping off ramp edges into 0.12m curb)
    b.box("srv_apron_w", 19.62, 36.62, 24.55, 39.0, 0.0, 0.85, "mullion_dark", solid=True)
    b.box("srv_apron_e", 27.45, 36.62, 32.38, 39.0, 0.0, 0.85, "mullion_dark", solid=True)
    # 2 Rows of 42U matte-black server racks (central inspection aisle x in [24.4, 27.6] = 3.2m clear!)
    for idx, ry0 in enumerate((40.2, 42.4, 44.6, 46.8), 1):
        b.add_server_rack(f"rack_w{idx}", 21.8, ry0, 23.8, ry0 + 1.5, 0.12, led_side="east")
        b.add_server_rack(f"rack_e{idx}", 28.2, ry0, 30.2, ry0 + 1.5, 0.12, led_side="west")

    # IT NOC Operations Room: x in [32.5, 40.5], y in [36.5, 49.78]
    b.wall_h("noc_s", 36.5, 32.5, 40.5, doors=[(35.4, 37.8)], glass=True)
    b.wall_v("noc_e", 40.5, 36.5, 49.78, doors=[(41.5, 43.7)], glass=True)
    b.box("noc_console", 34.4, 45.0, 38.8, 46.0, 0.0, 0.78, "desk_frame", solid=True)
    b.box("noc_screen_wall", 33.8, 49.55, 39.4, 49.70, 0.95, 2.45, "screen_dark", solid=False)
    b.box("noc_screen_glow", 34.0, 49.53, 39.2, 49.56, 1.15, 2.25, "led_cyan", solid=False)

    # =========================================================================
    # 12. ZONE 9 (NE): HR, PRINT HUB & MAILROOM
    # =========================================================================
    b.wall_h("mail_s", 36.5, 44.0, 59.78, doors=[(49.6, 52.4)], glass=True)
    b.wall_v("mail_w", 44.0, 36.5, 49.78, doors=[(41.2, 43.6)], glass=True)
    # Sorting table & multifunction print/copy station
    b.box("mail_sort_tbl", 54.0, 41.2, 56.6, 43.0, 0.0, 0.82, "oak_wood", solid=True)
    b.box("mail_copier", 45.2, 48.3, 48.2, 49.6, 0.0, 1.15, "metal_steel", solid=True)
    b.box("mail_shelving", 51.0, 48.8, 58.6, 49.65, 0.0, 2.05, "walnut_wood", solid=True)
    b.add_planter("mail_plant", 58.5, 37.8, 0.36)

    # =========================================================================
    # NAMED POIS & CLEARANCE VERIFICATION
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
        "  LingTu 60m x 50m (3,000 m2) Grade-A Full-Floor Corporate Office Scene.",
        "  Auto-generated by generate_office_floor_3000m2.py; same-source geometry for MuJoCo & OctoMap.",
        "-->",
        '<mujoco model="lingtu_office_floor_3000m2">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option gravity="0 0 -9.81" timestep="0.005" integrator="Euler"',
        '          solver="Newton" iterations="100"/>',
        '  <size memory="128M"/>',
        "",
        "  <visual>",
        '    <headlight diffuse="0.58 0.58 0.56" ambient="0.34 0.35 0.36" specular="0.05 0.05 0.05"/>',
        '    <rgba haze="0.16 0.18 0.21 1"/>',
        '    <global azimuth="-45" elevation="-28" fovy="52"/>',
        "  </visual>",
        "",
        "  <asset>",
        '    <material name="floor_stone" rgba="0.80 0.79 0.76 1" shininess="0.06" specular="0.10"/>',
        '    <material name="floor_corridor" rgba="0.85 0.83 0.79 1" shininess="0.08" specular="0.12"/>',
        '    <material name="floor_oak" rgba="0.64 0.49 0.34 1" shininess="0.06" specular="0.08"/>',
        '    <material name="floor_concrete" rgba="0.66 0.68 0.70 1" shininess="0.04" specular="0.06"/>',
        '    <material name="floor_server" rgba="0.56 0.60 0.65 1" shininess="0.08" specular="0.10"/>',
        '    <material name="ramp_metal" rgba="0.46 0.50 0.54 1" shininess="0.08" specular="0.12"/>',
        '    <material name="carpet_warm" rgba="0.58 0.54 0.48 1" shininess="0.01" specular="0.02"/>',
        '    <material name="carpet_slate" rgba="0.36 0.40 0.45 1" shininess="0.01" specular="0.02"/>',
        '    <material name="carpet_bluegrey" rgba="0.42 0.47 0.53 1" shininess="0.01" specular="0.02"/>',
        '    <material name="wall_plaster" rgba="0.91 0.90 0.87 1" shininess="0.02" specular="0.04"/>',
        '    <material name="wall_exterior" rgba="0.78 0.79 0.81 1" shininess="0.02" specular="0.04"/>',
        '    <material name="column_concrete" rgba="0.56 0.58 0.60 1" shininess="0.04" specular="0.06"/>',
        '    <material name="glass_wall" rgba="0.55 0.75 0.84 0.34" shininess="0.40" specular="0.35"/>',
        '    <material name="mullion_dark" rgba="0.17 0.19 0.22 1" shininess="0.12" specular="0.18"/>',
        '    <material name="walnut_wood" rgba="0.34 0.22 0.14 1" shininess="0.10" specular="0.12"/>',
        '    <material name="oak_wood" rgba="0.72 0.58 0.42 1" shininess="0.08" specular="0.10"/>',
        '    <material name="marble_white" rgba="0.93 0.92 0.90 1" shininess="0.22" specular="0.25"/>',
        '    <material name="desk_frame" rgba="0.24 0.26 0.29 1" shininess="0.08" specular="0.10"/>',
        '    <material name="felt_blue" rgba="0.26 0.38 0.50 1" shininess="0.01" specular="0.02"/>',
        '    <material name="chair_charcoal" rgba="0.20 0.22 0.25 1" shininess="0.03" specular="0.05"/>',
        '    <material name="sofa_slate" rgba="0.32 0.36 0.42 1" shininess="0.02" specular="0.03"/>',
        '    <material name="screen_dark" rgba="0.08 0.10 0.13 1" shininess="0.30" specular="0.30"/>',
        '    <material name="metal_steel" rgba="0.62 0.65 0.69 1" shininess="0.22" specular="0.25"/>',
        '    <material name="rack_black" rgba="0.12 0.14 0.17 1" shininess="0.12" specular="0.16"/>',
        '    <material name="led_cyan" rgba="0.10 0.78 0.88 1" emission="0.45"/>',
        '    <material name="dock_green" rgba="0.14 0.76 0.42 0.85" emission="0.15"/>',
        '    <material name="planter_stone" rgba="0.74 0.72 0.68 1" shininess="0.02" specular="0.04"/>',
        '    <material name="plant_green" rgba="0.22 0.48 0.26 1" shininess="0.04" specular="0.05"/>',
        '    <material name="plant_dark" rgba="0.16 0.38 0.20 1" shininess="0.04" specular="0.05"/>',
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
        '    <light name="sun_key" pos="14 -12 34" dir="0.22 0.30 -1.0" diffuse="0.78 0.77 0.73" specular="0.14 0.14 0.14" castshadow="true"/>',
        '    <light name="fill_nw" pos="12 42 18" dir="0.25 -0.25 -1.0" diffuse="0.32 0.34 0.38" specular="0.04 0.04 0.04" castshadow="false"/>',
        '    <light name="fill_se" pos="50 12 18" dir="-0.25 0.25 -1.0" diffuse="0.30 0.31 0.33" specular="0.04 0.04 0.04" castshadow="false"/>',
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
    xml_text, meta = build_office()
    XML_OUT.parent.mkdir(parents=True, exist_ok=True)
    XML_OUT.write_text(xml_text, encoding="utf-8")
    META_OUT.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(
        f"Generated {XML_OUT} ({meta['area_m2']:.0f} m2, {meta['geom_count']} geoms, "
        f"{meta['solid_obstacle_count']} solid obstacles, {len(meta['pois'])} verified POIs)"
    )


if __name__ == "__main__":
    main()
