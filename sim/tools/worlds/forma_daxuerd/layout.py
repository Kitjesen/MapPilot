"""Deterministic zero-interpenetration canonical layout for Daxue Rd (Forma).

All coordinates use MuJoCo right-handed Z-up meters. Every entity emitted into
Visual (Forma GLB), Physics (MuJoCo 4.1 MJCF), and Nav-Truth (semantic JSON &
0.10 m occupancy grid) derives from this single specification.
"""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any

WORLD_ID = "daxuerd_forma"
WORLD_VERSION = "1.0.0"
SPAWN_XYZ = (26.0, -4.50, 0.0)
GRID_ORIGIN_M = (-10.0, -16.0, -0.10)
GRID_MAX_M = (175.0, 16.0, 4.00)
VOXEL_SIZE_M = 0.10

# Canonical materials shared by Forma GLB and MuJoCo MJCF.
MATERIALS: dict[str, dict[str, Any]] = {
    "mat_outer_ground": {"rgba": (0.18, 0.185, 0.18, 1.0), "metallic": 0.0, "roughness": 0.95},
    "mat_asphalt": {"rgba": (0.13, 0.135, 0.145, 1.0), "metallic": 0.0, "roughness": 0.72},
    "mat_bikelane": {"rgba": (0.12, 0.32, 0.26, 1.0), "metallic": 0.0, "roughness": 0.60},
    "mat_curb": {"rgba": (0.50, 0.49, 0.46, 1.0), "metallic": 0.0, "roughness": 0.78},
    "mat_curb_ramp": {"rgba": (0.56, 0.54, 0.50, 1.0), "metallic": 0.0, "roughness": 0.76},
    "mat_sidewalk": {"rgba": (0.58, 0.56, 0.52, 1.0), "metallic": 0.0, "roughness": 0.80},
    "mat_tactile": {"rgba": (0.80, 0.64, 0.16, 1.0), "metallic": 0.0, "roughness": 0.68},
    "mat_paint_white": {"rgba": (0.88, 0.87, 0.84, 1.0), "metallic": 0.0, "roughness": 0.82},
    "mat_brick": {"rgba": (0.56, 0.30, 0.24, 1.0), "metallic": 0.0, "roughness": 0.86},
    "mat_plaster": {"rgba": (0.74, 0.71, 0.65, 1.0), "metallic": 0.0, "roughness": 0.84},
    "mat_plaster_warm": {"rgba": (0.80, 0.75, 0.68, 1.0), "metallic": 0.0, "roughness": 0.84},
    "mat_limestone": {"rgba": (0.76, 0.73, 0.67, 1.0), "metallic": 0.0, "roughness": 0.78},
    "mat_glass": {"rgba": (0.20, 0.31, 0.42, 1.0), "metallic": 0.22, "roughness": 0.08},
    "mat_shop_warm": {"rgba": (0.94, 0.76, 0.48, 1.0), "metallic": 0.0, "roughness": 0.42, "emissive": (1.0, 0.74, 0.40)},
    "mat_shop_cool": {"rgba": (0.80, 0.88, 0.96, 1.0), "metallic": 0.0, "roughness": 0.38, "emissive": (0.76, 0.88, 1.0)},
    "mat_awning_red": {"rgba": (0.68, 0.26, 0.18, 1.0), "metallic": 0.0, "roughness": 0.86},
    "mat_fascia_blue": {"rgba": (0.14, 0.44, 0.68, 1.0), "metallic": 0.15, "roughness": 0.38},
    "mat_darksteel": {"rgba": (0.14, 0.155, 0.175, 1.0), "metallic": 0.82, "roughness": 0.34},
    "mat_steel": {"rgba": (0.72, 0.75, 0.79, 1.0), "metallic": 0.92, "roughness": 0.24},
    "mat_bark": {"rgba": (0.34, 0.28, 0.22, 1.0), "metallic": 0.0, "roughness": 0.92},
    "mat_leaf_gold": {"rgba": (0.74, 0.52, 0.16, 1.0), "metallic": 0.0, "roughness": 0.80},
    "mat_leaf_olive": {"rgba": (0.34, 0.44, 0.18, 1.0), "metallic": 0.0, "roughness": 0.82},
    "mat_lamp_globe": {"rgba": (1.0, 0.90, 0.72, 1.0), "metallic": 0.0, "roughness": 0.18, "emissive": (1.0, 0.76, 0.42)},
    "mat_led_amber": {"rgba": (1.0, 0.70, 0.20, 1.0), "metallic": 0.0, "roughness": 0.22, "emissive": (1.0, 0.65, 0.14)},
    "mat_wood_warm": {"rgba": (0.50, 0.33, 0.20, 1.0), "metallic": 0.0, "roughness": 0.64},
    "mat_umbrella": {"rgba": (0.90, 0.85, 0.74, 1.0), "metallic": 0.0, "roughness": 0.86},
    "mat_orange": {"rgba": (0.90, 0.42, 0.10, 1.0), "metallic": 0.20, "roughness": 0.36},
    "mat_locker": {"rgba": (0.28, 0.33, 0.39, 1.0), "metallic": 0.45, "roughness": 0.40},
    "mat_ev_teal": {"rgba": (0.09, 0.34, 0.42, 1.0), "metallic": 0.80, "roughness": 0.22},
    "mat_ev_silver": {"rgba": (0.72, 0.75, 0.79, 1.0), "metallic": 0.82, "roughness": 0.20},
    "mat_ev_obsidian": {"rgba": (0.12, 0.13, 0.15, 1.0), "metallic": 0.82, "roughness": 0.22},
    "mat_tire": {"rgba": (0.08, 0.082, 0.088, 1.0), "metallic": 0.0, "roughness": 0.84},
}

SURFACE_IDS: dict[str, int] = {
    "empty": 0,
    "asphalt": 1,
    "bike_acrylic": 2,
    "granite": 3,
    "masonry": 4,
    "glass": 5,
    "metal": 6,
    "bark": 7,
    "foliage": 8,
    "car_paint": 9,
    "paint_marking": 10,
}


def _box(
    entity_id: str,
    group: str,
    x: float,
    y: float,
    z: float,
    sx: float,
    sy: float,
    sz: float,
    *,
    material: str,
    semantic_class: str,
    sensor_surface: str,
    collision: bool = True,
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    friction: tuple[float, float, float] = (0.95, 0.02, 0.001),
) -> dict[str, Any]:
    return {
        "id": entity_id,
        "group": group,
        "shape": "box",
        "position_m": [round(float(x), 5), round(float(y), 5), round(float(z), 5)],
        "size_m": [round(float(sx), 5), round(float(sy), 5), round(float(sz), 5)],
        "yaw_deg": round(float(yaw_deg), 4),
        "pitch_deg": round(float(pitch_deg), 4),
        "material": material,
        "semantic_class": semantic_class,
        "sensor_surface": sensor_surface,
        "collision": bool(collision),
        "visual_only": not bool(collision),
        "friction": [float(v) for v in friction],
    }


def _cyl(
    entity_id: str,
    group: str,
    x: float,
    y: float,
    z: float,
    radius_m: float,
    height_m: float,
    *,
    material: str,
    semantic_class: str,
    sensor_surface: str,
    collision: bool = True,
    friction: tuple[float, float, float] = (0.90, 0.02, 0.001),
) -> dict[str, Any]:
    return {
        "id": entity_id,
        "group": group,
        "shape": "cylinder",
        "position_m": [round(float(x), 5), round(float(y), 5), round(float(z), 5)],
        "radius_m": round(float(radius_m), 5),
        "height_m": round(float(height_m), 5),
        "yaw_deg": 0.0,
        "pitch_deg": 0.0,
        "material": material,
        "semantic_class": semantic_class,
        "sensor_surface": sensor_surface,
        "collision": bool(collision),
        "visual_only": not bool(collision),
        "friction": [float(v) for v in friction],
    }


def _add_ev(
    ents: list[dict[str, Any]],
    idx: int,
    cx: float,
    cy: float,
    facing: int,
    paint_mat: str,
) -> None:
    """Add one zero-overlap 2026 fastback EV sedan resting cleanly on z=0."""
    grp = f"traffic/ev_{idx}"
    dx = 1.0 if facing > 0 else -1.0
    # Four wheels span z=[0.00, 0.68]; chassis sits flush at z=[0.22, 0.90] inside wheel track.
    for w_i, (lx, ly) in enumerate(((1.45, 0.84), (1.45, -0.84), (-1.45, 0.84), (-1.45, -0.84))):
        ents.append(
            _box(
                f"ev{idx}_w{w_i}",
                grp,
                cx + dx * lx,
                cy + dy_val(ly, dx),
                0.34,
                0.68,
                0.24,
                0.68,
                material="mat_tire",
                semantic_class="vehicle",
                sensor_surface="car_paint",
                collision=True,
                friction=(0.95, 0.02, 0.001),
            )
        )
    # Central lower chassis clears wheel tracks (|ly| <= 0.70 < 0.72) and stops cleanly at z=0.68.
    ents.append(
        _box(
            f"ev{idx}_chassis",
            grp,
            cx,
            cy,
            0.45,
            4.72,
            1.40,
            0.46,
            material=paint_mat,
            semantic_class="vehicle",
            sensor_surface="car_paint",
            collision=True,
        )
    )
    # Upper beltline above wheels (z=[0.68, 0.92]) spans full fender width.
    ents.append(
        _box(
            f"ev{idx}_body",
            grp,
            cx,
            cy,
            0.80,
            4.76,
            1.88,
            0.24,
            material=paint_mat,
            semantic_class="vehicle",
            sensor_surface="car_paint",
            collision=True,
        )
    )
    # Cabin greenhouse sits cleanly atop beltline (z=[0.92, 1.40]).
    ents.append(
        _box(
            f"ev{idx}_cabin",
            grp,
            cx - dx * 0.22,
            cy,
            1.16,
            2.42,
            1.54,
            0.48,
            material="mat_glass",
            semantic_class="vehicle",
            sensor_surface="glass",
            collision=True,
        )
    )
    # Roof LiDAR puck atop cabin (z=[1.40, 1.46]).
    ents.append(
        _box(
            f"ev{idx}_lidar",
            grp,
            cx + dx * 0.48,
            cy,
            1.43,
            0.24,
            0.20,
            0.06,
            material="mat_darksteel",
            semantic_class="vehicle",
            sensor_surface="metal",
            collision=True,
        )
    )
    # Non-colliding flush lightbar accents slightly outside bumpers.
    ents.append(
        _box(
            f"ev{idx}_drl",
            grp,
            cx + dx * 2.40,
            cy,
            0.78,
            0.03,
            1.40,
            0.05,
            material="mat_shop_cool",
            semantic_class="vehicle",
            sensor_surface="glass",
            collision=False,
        )
    )


def dy_val(ly: float, dx: float) -> float:
    return ly * dx


def _curb_segments_with_ramps(
    ents: list[dict[str, Any]],
    side_tag: str,
    sign: float,
    x_min: float,
    x_max: float,
    cutouts: list[tuple[float, float]],
) -> None:
    """Emit curb blocks in [y_lo, y_hi] with clean ramp cutouts (zero overlap)."""
    # Road/bike edge is at sign*5.40; sidewalk starts at sign*5.70.
    y_ctr = sign * 5.55
    cursor = x_min
    seg_idx = 0
    for c0, c1 in sorted(cutouts):
        if c0 > cursor + 0.05:
            ents.append(
                _box(
                    f"curb_{side_tag}_{seg_idx}",
                    "world/road",
                    0.5 * (cursor + c0),
                    y_ctr,
                    0.07,
                    c0 - cursor,
                    0.30,
                    0.14,
                    material="mat_curb",
                    semantic_class="curb",
                    sensor_surface="granite",
                    collision=True,
                    friction=(0.90, 0.02, 0.001),
                )
            )
            seg_idx += 1
        # Flat transition apron tucked inside the 0.30 m curb strip (z=[0.0, 0.04], zero pitch overlap).
        ents.append(
            _box(
                f"curb_ramp_{side_tag}_{seg_idx}",
                "world/road",
                0.5 * (c0 + c1),
                y_ctr,
                0.02,
                c1 - c0,
                0.30,
                0.04,
                material="mat_curb_ramp",
                semantic_class="curb_ramp",
                sensor_surface="granite",
                collision=True,
                friction=(0.92, 0.02, 0.001),
            )
        )
        # Stepped intermediate apron sits on top with 0 overlap (z=[0.04, 0.09], inner half width).
        ents.append(
            _box(
                f"curb_ramp_mid_{side_tag}_{seg_idx}",
                "world/road",
                0.5 * (c0 + c1),
                sign * 5.62,
                0.065,
                c1 - c0,
                0.16,
                0.05,
                material="mat_curb_ramp",
                semantic_class="curb_ramp",
                sensor_surface="granite",
                collision=True,
                friction=(0.92, 0.02, 0.001),
            )
        )
        seg_idx += 1
        cursor = c1
    if x_max > cursor + 0.05:
        ents.append(
            _box(
                f"curb_{side_tag}_{seg_idx}",
                "world/road",
                0.5 * (cursor + x_max),
                y_ctr,
                0.07,
                x_max - cursor,
                0.30,
                0.14,
                material="mat_curb",
                semantic_class="curb",
                sensor_surface="granite",
                collision=True,
                friction=(0.90, 0.02, 0.001),
            )
        )


def build_world_spec(seed: int = 20261225) -> dict[str, Any]:
    """Return the canonical zero-interpenetration Daxue Rd world specification."""
    ents: list[dict[str, Any]] = []
    x_min, x_max = -28.0, 192.0
    x_len = x_max - x_min
    x_ctr = 0.5 * (x_min + x_max)

    # 1. Roadway, dedicated right-hand bike lanes, curbs (with crosswalk/gate cuts), sidewalks.
    ents.append(
        _box(
            "road_asphalt",
            "world/road",
            x_ctr,
            0.0,
            -0.05,
            x_len,
            7.20,
            0.10,
            material="mat_asphalt",
            semantic_class="road",
            sensor_surface="asphalt",
            collision=True,
            friction=(1.0, 0.02, 0.001),
        )
    )
    ents.append(
        _box(
            "bikelane_s",
            "world/road",
            x_ctr,
            -4.50,
            -0.05,
            x_len,
            1.80,
            0.10,
            material="mat_bikelane",
            semantic_class="bike_lane",
            sensor_surface="bike_acrylic",
            collision=True,
            friction=(0.95, 0.02, 0.001),
        )
    )
    ents.append(
        _box(
            "bikelane_n",
            "world/road",
            x_ctr,
            4.50,
            -0.05,
            x_len,
            1.80,
            0.10,
            material="mat_bikelane",
            semantic_class="bike_lane",
            sensor_surface="bike_acrylic",
            collision=True,
            friction=(0.95, 0.02, 0.001),
        )
    )
    _curb_segments_with_ramps(ents, "s", -1.0, x_min, x_max, [(68.0, 74.0)])
    _curb_segments_with_ramps(ents, "n", +1.0, x_min, x_max, [(68.0, 74.0), (146.0, 152.0)])
    ents.append(
        _box(
            "sidewalk_s",
            "world/road",
            x_ctr,
            -8.80,
            0.07,
            x_len,
            6.20,
            0.14,
            material="mat_sidewalk",
            semantic_class="sidewalk",
            sensor_surface="granite",
            collision=True,
            friction=(0.90, 0.02, 0.001),
        )
    )
    ents.append(
        _box(
            "sidewalk_n",
            "world/road",
            x_ctr,
            8.80,
            0.07,
            x_len,
            6.20,
            0.14,
            material="mat_sidewalk",
            semantic_class="sidewalk",
            sensor_surface="granite",
            collision=True,
            friction=(0.90, 0.02, 0.001),
        )
    )
    # Non-colliding visual outer skirt strictly below z=-0.10 (no overlap with roadway).
    ents.append(
        _box(
            "outer_skirt",
            "world/ground",
            x_ctr,
            0.0,
            -0.14,
            620.0,
            620.0,
            0.06,
            material="mat_outer_ground",
            semantic_class="road",
            sensor_surface="asphalt",
            collision=False,
        )
    )

    # Road paint markings (visual_only=True, z strictly above road z=0.0 or sidewalk z=0.14).
    for yi, y_line in enumerate((-3.60, 3.60, -5.30, 5.30)):
        ents.append(
            _box(
                f"edge_line_{yi}",
                "world/road",
                x_ctr,
                y_line,
                0.004,
                x_len,
                0.12,
                0.004,
                material="mat_paint_white",
                semantic_class="road_marking",
                sensor_surface="paint_marking",
                collision=False,
            )
        )
    for d_i, dx in enumerate(range(-20, 188, 8)):
        if 65 <= dx <= 77:
            continue
        ents.append(
            _box(
                f"center_dash_{d_i}",
                "world/road",
                float(dx),
                0.0,
                0.004,
                3.0,
                0.14,
                0.004,
                material="mat_paint_white",
                semantic_class="road_marking",
                sensor_surface="paint_marking",
                collision=False,
            )
        )
    for z_i in range(11):
        ents.append(
            _box(
                f"zebra_{z_i}",
                "world/crosswalk",
                71.0,
                -4.5 + z_i * 0.90,
                0.005,
                5.0,
                0.44,
                0.004,
                material="mat_paint_white",
                semantic_class="road_marking",
                sensor_surface="paint_marking",
                collision=False,
            )
        )
    ents.append(
        _box(
            "stop_bar_s",
            "world/crosswalk",
            66.2,
            -2.65,
            0.005,
            0.36,
            4.8,
            0.004,
            material="mat_paint_white",
            semantic_class="road_marking",
            sensor_surface="paint_marking",
            collision=False,
        )
    )
    ents.append(
        _box(
            "stop_bar_n",
            "world/crosswalk",
            75.8,
            2.65,
            0.005,
            0.36,
            4.8,
            0.004,
            material="mat_paint_white",
            semantic_class="road_marking",
            sensor_surface="paint_marking",
            collision=False,
        )
    )
    for side_tag, y_tac in (("s", -6.22), ("n", 6.22)):
        ents.append(
            _box(
                f"tactile_{side_tag}",
                "world/road",
                x_ctr,
                y_tac,
                0.144,
                x_len,
                0.32,
                0.004,
                material="mat_tactile",
                semantic_class="road_marking",
                sensor_surface="granite",
                collision=False,
            )
        )

    # 2. Alternating Daxue Rd mixed-use building blocks (front wall flush at |y|=11.90, alley gaps).
    north_slots = [
        (-8, "A"), (4, "B"), (16, "A"), (28, "C"),
        (52, "A"), (64, "B"), (76, "C"), (88, "A"), (100, "B"),
        (124, "A"), (136, "C"),
    ]
    south_slots = [
        (-8, "B"), (4, "A"), (16, "C"),
        (50, "A"), (62, "B"), (74, "A"),
        (102, "C"), (114, "B"), (126, "A"), (138, "B"), (150, "A"),
    ]
    for side, slots in (("N", north_slots), ("S", south_slots)):
        sign = 1.0 if side == "N" else -1.0
        for idx, (bx, kind) in enumerate(slots):
            h = {"A": 14.2, "B": 15.6, "C": 13.8}[kind]
            wall_mat = {"A": "mat_brick", "B": "mat_plaster", "C": "mat_plaster_warm"}[kind]
            # Ground floor storefront pane sits strictly in front of wall (|y| ∈ [11.90, 12.10]), wall at [12.10, 21.50].
            ents.append(
                _box(
                    f"bld_{side}_{idx}_core",
                    "world/buildings",
                    float(bx),
                    sign * 16.80,
                    0.5 * h,
                    11.0,
                    9.40,
                    h,
                    material=wall_mat,
                    semantic_class="building",
                    sensor_surface="masonry",
                    collision=True,
                )
            )
            # Storefront glass front strip flush in front of core (zero overlap: [11.92, 12.10]).
            sg_mat = "mat_shop_cool" if kind == "C" else "mat_shop_warm"
            ents.append(
                _box(
                    f"bld_{side}_{idx}_shop",
                    "world/buildings",
                    float(bx),
                    sign * 12.01,
                    1.80,
                    9.20,
                    0.18,
                    3.60,
                    material=sg_mat,
                    semantic_class="storefront_glass",
                    sensor_surface="glass",
                    collision=True,
                )
            )
            # Canopy / fascia band strictly above storefront (z=[3.60, 4.10]).
            band_mat = {"A": "mat_awning_red", "B": "mat_darksteel", "C": "mat_fascia_blue"}[kind]
            band_d = 1.20 if kind == "A" else 0.36
            ents.append(
                _box(
                    f"bld_{side}_{idx}_band",
                    "world/buildings",
                    float(bx),
                    sign * (12.10 - 0.5 * band_d),
                    3.82,
                    10.60,
                    band_d,
                    0.44,
                    material=band_mat,
                    semantic_class="building",
                    sensor_surface="metal",
                    collision=True,
                )
            )
            # Upper parapet cap strictly atop core (z=[h, h+0.48]).
            ents.append(
                _box(
                    f"bld_{side}_{idx}_parapet",
                    "world/buildings",
                    float(bx),
                    sign * 16.80,
                    h + 0.24,
                    11.0,
                    9.40,
                    0.48,
                    material="mat_limestone",
                    semantic_class="building",
                    sensor_surface="masonry",
                    collision=True,
                )
            )
            # Non-colliding upper decorative window glass panes seated cleanly ahead of wall (|y|=[12.03, 12.09]).
            for fl in range(2):
                wz = 6.2 + fl * 3.4
                for bay in (-3.0, 0.0, 3.0):
                    ents.append(
                        _box(
                            f"bld_{side}_{idx}_w{fl}_{int(bay + 3)}",
                            "world/buildings",
                            float(bx + bay),
                            sign * 12.06,
                            wz,
                            1.85,
                            0.08,
                            1.80,
                            material="mat_glass",
                            semantic_class="storefront_glass",
                            sensor_surface="glass",
                            collision=False,
                        )
                    )

    # 3. Streetlamps, Platanus trees, bollards, signals, cafe tables (all seated at z=0.140).
    lamp_positions = [(float(x), -5.88) for x in range(-4, 174, 22)] + [(float(x), 5.88) for x in range(7, 174, 22)]
    for li, (lx, ly) in enumerate(lamp_positions):
        # Pole radius 0.08 m, y=±5.88 clears curb (±5.70) by 0.10 m!
        ents.append(
            _cyl(
                f"lamp_{li}_pole",
                "world/lamps",
                lx,
                ly,
                0.14 + 2.00,
                0.08,
                4.00,
                material="mat_darksteel",
                semantic_class="streetlamp",
                sensor_surface="metal",
                collision=True,
            )
        )
        # Overhead warm globes (non-colliding so sparse LiDAR ignores high glare spheres).
        for gi, dx_g in enumerate((-0.46, 0.46)):
            ents.append(
                _box(
                    f"lamp_{li}_g{gi}",
                    "world/lamps",
                    lx + dx_g,
                    ly,
                    4.26,
                    0.28,
                    0.28,
                    0.28,
                    material="mat_lamp_globe",
                    semantic_class="streetlamp",
                    sensor_surface="glass",
                    collision=False,
                )
            )

    tree_positions = [(float(x), -7.15) for x in range(6, 172, 22)] + [(float(x), 7.15) for x in range(18, 146, 22)]
    for ti, (tx, ty) in enumerate(tree_positions):
        ents.append(
            _cyl(
                f"tree_{ti}_trunk",
                "world/trees",
                tx,
                ty,
                0.14 + 1.80,
                0.20,
                3.60,
                material="mat_bark",
                semantic_class="tree_trunk",
                sensor_surface="bark",
                collision=True,
            )
        )
        # Overhead faceted autumn foliage clusters (non-colliding, clear of LiDAR floor plane).
        for ci, (ox, oy, oz, sz_c, mat_c) in enumerate(
            (
                (0.0, 0.0, 5.45, 2.35, "mat_leaf_gold"),
                (0.95, 0.65, 5.05, 1.65, "mat_leaf_olive"),
                (-0.90, -0.55, 5.10, 1.75, "mat_leaf_gold"),
            )
        ):
            ents.append(
                _box(
                    f"tree_{ti}_c{ci}",
                    "world/trees",
                    tx + ox,
                    ty + oy,
                    oz,
                    sz_c * 1.15,
                    sz_c,
                    sz_c * 0.72,
                    material=mat_c,
                    semantic_class="tree_canopy",
                    sensor_surface="foliage",
                    collision=False,
                )
            )

    # Crosswalk hydraulic bollards & signal poles seated at z=0.140.
    for bi, (bx, by) in enumerate(((66.8, -5.92), (75.2, -5.92), (66.8, 5.92), (75.2, 5.92))):
        ents.append(
            _cyl(
                f"bollard_{bi}",
                "world/crosswalk",
                bx,
                by,
                0.14 + 0.34,
                0.11,
                0.68,
                material="mat_steel",
                semantic_class="bollard",
                sensor_surface="metal",
                collision=True,
            )
        )
        ents.append(
            _cyl(
                f"bollard_{bi}_led",
                "world/crosswalk",
                bx,
                by,
                0.14 + 0.70,
                0.112,
                0.04,
                material="mat_led_amber",
                semantic_class="bollard",
                sensor_surface="glass",
                collision=False,
            )
        )
    for si, (sx, sy) in enumerate(((67.5, -6.28), (74.5, 6.28))):
        ents.append(
            _cyl(
                f"signal_{si}_pole",
                "world/crosswalk",
                sx,
                sy,
                0.14 + 1.60,
                0.06,
                3.20,
                material="mat_darksteel",
                semantic_class="signal_pole",
                sensor_surface="metal",
                collision=True,
            )
        )
        ents.append(
            _box(
                f"signal_{si}_head",
                "world/crosswalk",
                sx,
                sy,
                0.14 + 3.54,
                0.28,
                0.24,
                0.68,
                material="mat_darksteel",
                semantic_class="signal_pole",
                sensor_surface="metal",
                collision=True,
            )
        )

    # Sidewalk cafe tables + umbrellas along North terrace (y=+9.60, clear of trees & buildings).
    for ci, cx in enumerate((6.0, 12.0, 22.0, 56.0, 82.0, 124.0)):
        ents.append(
            _cyl(
                f"cafe_{ci}_tbl",
                "world/cafe",
                cx,
                9.60,
                0.14 + 0.38,
                0.42,
                0.76,
                material="mat_wood_warm",
                semantic_class="cafe_table",
                sensor_surface="granite",
                collision=True,
            )
        )
        ents.append(
            _box(
                f"cafe_{ci}_umb",
                "world/cafe",
                cx,
                9.60,
                2.55,
                2.10,
                2.10,
                0.28,
                material="mat_umbrella",
                semantic_class="cafe_table",
                sensor_surface="foliage",
                collision=False,
            )
        )

    # 4. Chuangzhifang gate booth, portal columns/beam & #2 Smart Delivery Locker (z >= 0.140).
    gz = 0.14
    ents.append(
        _box(
            "czf_booth",
            "landmark/czf_gate",
            148.0,
            9.30,
            gz + 1.32,
            2.40,
            2.10,
            2.64,
            material="mat_limestone",
            semantic_class="gate_booth",
            sensor_surface="masonry",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_booth_roof",
            "landmark/czf_gate",
            148.0,
            9.30,
            gz + 2.74,
            2.90,
            2.60,
            0.20,
            material="mat_darksteel",
            semantic_class="gate_booth",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_col_l",
            "landmark/czf_gate",
            150.20,
            9.30,
            gz + 2.00,
            0.28,
            0.28,
            4.00,
            material="mat_darksteel",
            semantic_class="gate_portal",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_col_r",
            "landmark/czf_gate",
            155.40,
            9.30,
            gz + 2.00,
            0.28,
            0.28,
            4.00,
            material="mat_darksteel",
            semantic_class="gate_portal",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_beam",
            "landmark/czf_gate",
            152.80,
            9.30,
            gz + 4.15,
            5.80,
            1.10,
            0.30,
            material="mat_darksteel",
            semantic_class="gate_portal",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_locker_body",
            "landmark/smart_locker",
            160.20,
            9.40,
            gz + 1.05,
            3.20,
            0.78,
            2.10,
            material="mat_locker",
            semantic_class="smart_locker",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_locker_awn",
            "landmark/smart_locker",
            160.20,
            9.18,
            gz + 2.18,
            3.56,
            1.36,
            0.16,
            material="mat_darksteel",
            semantic_class="smart_locker",
            sensor_surface="metal",
            collision=True,
        )
    )
    ents.append(
        _box(
            "czf_locker_sign",
            "landmark/smart_locker",
            160.20,
            8.65,
            gz + 2.40,
            1.25,
            0.12,
            0.28,
            material="mat_orange",
            semantic_class="smart_locker",
            sensor_surface="metal",
            collision=True,
        )
    )

    # 5. Three 2026 EV sedans in vehicle lanes (completely clear of Eastbound bike lane y∈[-5.4,-3.6]).
    _add_ev(ents, 0, 12.0, -1.85, +1, "mat_ev_teal")
    _add_ev(ents, 1, 54.0, -1.85, +1, "mat_ev_silver")
    _add_ev(ents, 2, 42.0, +1.85, -1, "mat_ev_obsidian")

    spec = {
        "schema": "lingtu.sim.forma-world-spec.v1",
        "world_id": WORLD_ID,
        "version": WORLD_VERSION,
        "seed": int(seed),
        "coordinate_frame": "mujoco_rh_z_up_m",
        "spawn_m": list(SPAWN_XYZ),
        "corridor_bounds_m": {"min": [x_min, -21.5, -0.10], "max": [x_max, 21.5, 16.08]},
        "nav_truth_grid": {
            "origin_m": list(GRID_ORIGIN_M),
            "max_m": list(GRID_MAX_M),
            "voxel_size_m": VOXEL_SIZE_M,
        },
        "materials": MATERIALS,
        "surface_ids": SURFACE_IDS,
        "entities": ents,
    }
    return spec


def _entity_aabb(e: dict[str, Any]) -> tuple[list[float], list[float]]:
    x, y, z = e["position_m"]
    if e["shape"] == "box":
        sx, sy, sz = e["size_m"]
        hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
        yaw = math.radians(e.get("yaw_deg", 0.0))
        if abs(yaw) > 1e-6:
            c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
            hx, hy = c * hx + s * hy, s * hx + c * hy
        return [x - hx, y - hy, z - hz], [x + hx, y + hy, z + hz]
    r = e["radius_m"]
    hz = 0.5 * e["height_m"]
    return [x - r, y - r, z - hz], [x + r, y + r, z + hz]


def check_zero_interpenetration(spec: dict[str, Any], eps_m: float = 1e-4) -> list[str]:
    """Fail-closed exact pair check ensuring zero overlapping collision solids."""
    colliding = [e for e in spec["entities"] if e["collision"]]
    aabbs = [(e, *_entity_aabb(e)) for e in colliding]
    overlaps: list[str] = []
    for i in range(len(aabbs)):
        ea, amin, amax = aabbs[i]
        for j in range(i + 1, len(aabbs)):
            eb, bmin, bmax = aabbs[j]
            ox = min(amax[0], bmax[0]) - max(amin[0], bmin[0])
            oy = min(amax[1], bmax[1]) - max(amin[1], bmin[1])
            oz = min(amax[2], bmax[2]) - max(amin[2], bmin[2])
            if ox > eps_m and oy > eps_m and oz > eps_m:
                # Exact cylinder-cylinder radial refinement when both are vertical cylinders.
                if ea["shape"] == "cylinder" and eb["shape"] == "cylinder":
                    dx = ea["position_m"][0] - eb["position_m"][0]
                    dy = ea["position_m"][1] - eb["position_m"][1]
                    if math.hypot(dx, dy) >= (ea["radius_m"] + eb["radius_m"]) - eps_m:
                        continue
                overlaps.append(
                    f"{ea['id']} <-> {eb['id']} overlap=({ox:.4f}, {oy:.4f}, {oz:.4f}) m"
                )
    if overlaps:
        raise ValueError(f"Zero-interpenetration check failed ({len(overlaps)} pairs): " + "; ".join(overlaps[:8]))
    return overlaps


def check_robot_spawn_clearance(
    spec: dict[str, Any],
    spawn_xyz: tuple[float, float, float] = SPAWN_XYZ,
    corridor_len_m: float = 26.0,
    half_width_m: float = 0.55,
) -> dict[str, Any]:
    """Verify spawn and straight Eastbound bike-lane corridor are clear & supported."""
    sx, sy, sz = spawn_xyz
    cmin = [sx - 1.5, sy - half_width_m, sz + 0.02]
    cmax = [sx + corridor_len_m, sy + half_width_m, sz + 1.20]
    blockers: list[str] = []
    supported = False
    for e in spec["entities"]:
        if not e["collision"]:
            continue
        emin, emax = _entity_aabb(e)
        if (
            emax[0] > cmin[0]
            and emin[0] < cmax[0]
            and emax[1] > cmin[1]
            and emin[1] < cmax[1]
            and emax[2] > cmin[2]
            and emin[2] < cmax[2]
        ):
            blockers.append(e["id"])
        if (
            e["semantic_class"] in ("bike_lane", "road")
            and emin[0] <= cmin[0]
            and emax[0] >= cmax[0]
            and emin[1] <= sy - 0.35
            and emax[1] >= sy + 0.35
            and abs(emax[2] - sz) <= 1e-4
        ):
            supported = True
    if blockers or not supported:
        raise ValueError(f"Spawn corridor invalid: supported={supported}, blockers={blockers}")
    return {
        "spawn_m": list(spawn_xyz),
        "corridor_x_m": [cmin[0], cmax[0]],
        "corridor_y_m": [cmin[1], cmax[1]],
        "supported": supported,
        "blockers": blockers,
    }


def compute_layout_sha256(spec: dict[str, Any]) -> str:
    payload = json.dumps(spec, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()
