"""Pure-Python 1 km x 1 km hierarchical urban/suburban layout & 4-disaster field engine (v2).

Fixes all v1 layout defects identified in the 4-agent audit:
- Non-uniform blocks with superblock merges / T-junctions & L/U/courtyard building footprints
- Explicit non-overlapping road segments + intersection polygons with crosswalk metadata
- Bilateral 4-sided sidewalk trees and road-facing streetlamps (proper outward curb yaw)
- Strict occupancy checks so vehicles never collide with each other or block intersections
- Honors power_seed (blackout sectors) and occupancy_period (day/night survivor weights)
- Survivor placement is exported as initial proposals; final collision/visibility verification
  runs inside Blender against actual settled geometry via BVHTree raycasting.
"""
from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path
from typing import Any

from .schema import DAMAGE_COLORS_HEX, DAMAGE_LABELS, SceneConfig


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def terrain_height(x: float, y: float, cfg: SceneConfig) -> float:
    """Smooth deterministic elevation (meters) in Z-up world frame."""
    if cfg.terrain == "flat":
        return 0.0
    amp = {"gentle": 1.35, "rolling": 3.8, "hilly": 8.8}.get(cfg.terrain, 1.35)
    ph = (cfg.terrain_seed % 997) * 0.137
    r = math.hypot(x, y) / max(cfg.size_m * 0.5, 1.0)
    # Keep downtown intersections gentler so curbs and drainage stay natural
    core_damp = _clamp(0.18 + 0.82 * (r ** 1.15), 0.18, 1.0)
    h = (
        0.55 * math.sin(x * 0.0046 + ph) * math.cos(y * 0.0041 - ph * 0.7)
        + 0.30 * math.sin((x + y) * 0.0082 + ph * 1.4)
        + 0.15 * math.cos((x * 0.012 - y * 0.010) + ph * 0.4)
    )
    return round(amp * core_damp * (h + 0.30), 3)


def _build_axis_cuts(half: float, rng: random.Random, is_urban: bool) -> list[tuple[float, float, str]]:
    """Return sorted road center coordinates with (coord, width_m, road_class)."""
    roads: list[tuple[float, float, str]] = []
    arterial_targets = [-345.0, -125.0, 65.0, 265.0, 420.0] if is_urban else [-320.0, -45.0, 225.0, 420.0]
    step_range = (74.0, 124.0) if is_urban else (92.0, 146.0)

    cursor = -half + 38.0
    while cursor < half - 32.0:
        near_art = any(abs(cursor - t) < 36.0 for t in arterial_targets)
        if near_art:
            width = 20.0 if is_urban else 15.0
            cls = "arterial"
        elif rng.random() < 0.48:
            width = 14.0 if is_urban else 11.5
            cls = "collector"
        else:
            width = 10.0
            cls = "local"
        roads.append((round(cursor, 2), width, cls))
        cursor += rng.uniform(*step_range)
    return roads


def _disaster_model_params(cfg: SceneConfig, rng: random.Random) -> dict[str, Any]:
    half = cfg.size_m * 0.5
    wind_rad = math.radians(cfg.wind_deg)
    level_scale = {0: 0.0, 1: 0.42, 2: 0.72, 3: 1.0}.get(cfg.level, 1.0)
    params: dict[str, Any] = {
        "disaster": cfg.disaster,
        "level": cfg.level,
        "level_scale": level_scale,
        "wind_deg": cfg.wind_deg,
        "half_size_m": half,
    }
    if cfg.disaster == "earthquake":
        epi_x = rng.uniform(-45.0, 35.0)
        epi_y = rng.uniform(-35.0, 45.0)
        soft_zones = [
            {"x": round(epi_x + rng.uniform(95.0, 175.0), 1), "y": round(epi_y + rng.uniform(-125.0, 125.0), 1), "r": 145.0},
            {"x": round(epi_x - rng.uniform(115.0, 195.0), 1), "y": round(epi_y + rng.uniform(-135.0, 135.0), 1), "r": 132.0},
        ]
        params.update(
            {
                "epicenter": [round(epi_x, 1), round(epi_y, 1)],
                "decay_radius_m": 370.0 * (0.75 + 0.35 * level_scale),
                "soft_ground_zones": soft_zones,
                "secondary_fire": cfg.secondary_fire,
            }
        )
    elif cfg.disaster == "fire":
        ign_x = rng.uniform(-140.0, -40.0)
        ign_y = rng.uniform(-90.0, 60.0)
        params.update(
            {
                "ignition": [round(ign_x, 1), round(ign_y, 1)],
                "semi_major_m": 340.0 * (0.65 + 0.45 * level_scale),
                "semi_minor_m": 165.0 * (0.65 + 0.45 * level_scale),
                "wind_rad": wind_rad,
            }
        )
    elif cfg.disaster == "tornado":
        params.update(
            {
                "path_angle_rad": math.radians(34.0),
                "meander_amp_m": round(rng.uniform(55.0, 110.0), 1),
                "meander_freq": 0.0055,
                "meander_phase": round(rng.uniform(0.0, math.tau), 3),
                "swath_half_width_m": 150.0 * (0.6 + 0.45 * level_scale),
            }
        )
    elif cfg.disaster == "hurricane":
        params.update(
            {
                "flood_front_x": round(rng.uniform(-70.0, 60.0), 1),
                "flood_wave_amp_m": 75.0,
                "flood_wave_freq": 0.009,
                "flood_phase": round(rng.uniform(0.0, math.tau), 3),
                "max_flood_depth_m": round(2.6 * level_scale, 2),
                "wind_base": 0.58 * level_scale,
            }
        )
    return params


def evaluate_damage_field(x: float, y: float, dparams: dict[str, Any]) -> tuple[float, float, float]:
    scale = float(dparams["level_scale"])
    if scale <= 0.0:
        return 0.0, 0.0, 0.0
    dtype = dparams["disaster"]
    local_noise = 0.08 * math.sin(x * 0.031 + y * 0.023) + 0.06 * math.cos(x * 0.017 - y * 0.029)

    if dtype == "earthquake":
        ex, ey = dparams["epicenter"]
        r = math.hypot(x - ex, y - ey)
        base = math.exp(-((r / dparams["decay_radius_m"]) ** 1.55)) * scale
        soft_boost = 0.0
        for sz in dparams["soft_ground_zones"]:
            d = math.hypot(x - sz["x"], y - sz["y"])
            if d < sz["r"]:
                soft_boost = max(soft_boost, 0.24 * (1.0 - d / sz["r"]) * scale)
        return _clamp(base + soft_boost + local_noise, 0.0, 1.0), 0.0, 0.0

    if dtype == "fire":
        ix, iy = dparams["ignition"]
        ang = dparams["wind_rad"]
        dx, dy = x - ix, y - iy
        u = dx * math.cos(ang) + dy * math.sin(ang) - dparams["semi_major_m"] * 0.35
        v = -dx * math.sin(ang) + dy * math.cos(ang)
        ell = math.hypot(u / dparams["semi_major_m"], v / dparams["semi_minor_m"])
        f_int = _clamp((1.15 - ell) * scale + local_noise, 0.0, 1.0)
        return _clamp(f_int * 0.92, 0.0, 1.0), f_int, 0.0

    if dtype == "tornado":
        ang = dparams["path_angle_rad"]
        u = x * math.cos(ang) + y * math.sin(ang)
        v = -x * math.sin(ang) + y * math.cos(ang)
        center_v = dparams["meander_amp_m"] * math.sin(u * dparams["meander_freq"] + dparams["meander_phase"])
        dist = abs(v - center_v)
        intensity = _clamp(math.exp(-((dist / dparams["swath_half_width_m"]) ** 1.7)) * scale * 1.08 + local_noise, 0.0, 1.0)
        return intensity, 0.0, 0.0

    front_x = dparams["flood_front_x"] + dparams["flood_wave_amp_m"] * math.sin(
        y * dparams["flood_wave_freq"] + dparams["flood_phase"]
    )
    inundation_dist = x - front_x
    flood_depth = 0.0
    if inundation_dist > 0.0:
        flood_depth = round(
            _clamp((inundation_dist / 260.0) * dparams["max_flood_depth_m"] + 0.15 * local_noise, 0.0, dparams["max_flood_depth_m"]),
            2,
        )
    wind_int = _clamp(dparams["wind_base"] + 0.25 * (flood_depth / max(dparams["max_flood_depth_m"], 0.1)) + local_noise, 0.0, 1.0)
    return wind_int, 0.0, flood_depth


def _intensity_to_grade(intensity: float, fragility: float, rng: random.Random) -> int:
    score = _clamp(intensity * fragility + rng.uniform(-0.08, 0.08), 0.0, 1.0)
    if score < 0.16:
        return 0
    if score < 0.32:
        return 1
    if score < 0.48:
        return 2
    if score < 0.65:
        return 3
    if score < 0.80:
        return 4
    return 5


def generate_plan(cfg: SceneConfig) -> dict[str, Any]:
    """Generate a non-uniform 1 km x 1 km urban/suburban disaster scene plan with clean intersections."""
    rng = random.Random(cfg.seed)
    pwr_rng = random.Random(cfg.power_seed)
    half = cfg.size_m * 0.5
    is_urban = cfg.locality == "urban"

    x_roads = _build_axis_cuts(half, rng, is_urban)
    y_roads = _build_axis_cuts(half, rng, is_urban)
    dparams = _disaster_model_params(cfg, rng)
    epi_xy = dparams.get("epicenter", [0.0, 0.0])

    # Power-grid blackout center controlled by power_seed (high damage kills power in affected sectors)
    blackout_x = pwr_rng.uniform(-220.0, 220.0)
    blackout_y = pwr_rng.uniform(-220.0, 220.0)
    blackout_r = 260.0 + cfg.level * 95.0

    # Derive cell spans between roads
    x_spans: list[tuple[float, float]] = []
    prev_x = -half
    for rx, rw, _ in x_roads:
        if rx - rw * 0.5 - prev_x > 26.0:
            x_spans.append((prev_x, rx - rw * 0.5))
        prev_x = rx + rw * 0.5
    if half - prev_x > 26.0:
        x_spans.append((prev_x, half))

    y_spans: list[tuple[float, float]] = []
    prev_y = -half
    for ry, rw, _ in y_roads:
        if ry - rw * 0.5 - prev_y > 26.0:
            y_spans.append((prev_y, ry - rw * 0.5))
        prev_y = ry + rw * 0.5
    if half - prev_y > 26.0:
        y_spans.append((prev_y, half))

    # Break Cartesian grid monotony by merging select adjacent local blocks into superblocks (T-junctions!)
    # Track suppressed local road segments between merged blocks
    suppressed_ns_segs: set[tuple[int, int]] = set()  # (x_road_idx, y_span_idx)
    suppressed_ew_segs: set[tuple[int, int]] = set()  # (y_road_idx, x_span_idx)
    merged_cells: set[tuple[int, int]] = set()
    raw_blocks: list[tuple[float, float, float, float, str]] = []

    for ix in range(len(x_spans)):
        for iy in range(len(y_spans)):
            if (ix, iy) in merged_cells:
                continue
            x0, x1 = x_spans[ix]
            y0, y1 = y_spans[iy]
            # Try merging eastward across a local N-S street to create a T-junction superblock (~18% chance)
            if ix + 1 < len(x_spans) and ix < len(x_roads) and x_roads[ix][2] == "local" and (ix + 1, iy) not in merged_cells and rng.random() < 0.24:
                x1 = x_spans[ix + 1][1]
                merged_cells.add((ix + 1, iy))
                suppressed_ns_segs.add((ix, iy))
            # Or try merging northward across a local E-W street (~18% chance)
            elif iy + 1 < len(y_spans) and iy < len(y_roads) and y_roads[iy][2] == "local" and (ix, iy + 1) not in merged_cells and rng.random() < 0.22:
                y1 = y_spans[iy + 1][1]
                merged_cells.add((ix, iy + 1))
                suppressed_ew_segs.add((iy, ix))
            merged_cells.add((ix, iy))
            cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
            bw, bd = x1 - x0, y1 - y0
            dist_c = math.hypot(cx, cy)
            is_park = bw * bd > 3600.0 and rng.random() < (0.14 if is_urban else 0.22)
            is_plaza = (not is_park) and is_urban and dist_c < 220.0 and rng.random() < 0.14
            land_use = "park" if is_park else ("plaza" if is_plaza else ("downtown" if dist_c < 260.0 else "district"))
            raw_blocks.append((x0, y0, x1, y1, land_use))

    # Build explicit NON-OVERLAPPING road segments clipped cleanly between intersections
    road_segments: list[dict[str, Any]] = []
    intersections: list[dict[str, Any]] = []

    for ix, (rx, rwx, cls_x) in enumerate(x_roads):
        # Segments run between consecutive Y roads
        y_cuts = [(-half, 0.0)] + [(ry, rwy) for ry, rwy, _ in y_roads] + [(half, 0.0)]
        for iy in range(len(y_cuts) - 1):
            if (ix, iy) in suppressed_ns_segs:
                continue
            s0 = y_cuts[iy][0] + y_cuts[iy][1] * 0.5
            s1 = y_cuts[iy + 1][0] - y_cuts[iy + 1][1] * 0.5
            if s1 - s0 > 6.0:
                road_segments.append(
                    {
                        "id": f"rseg_ns_{ix:02d}_{iy:02d}",
                        "axis": "ns",
                        "coord": rx,
                        "width": rwx,
                        "road_class": cls_x,
                        "start": round(s0, 2),
                        "end": round(s1, 2),
                    }
                )

    for iy, (ry, rwy, cls_y) in enumerate(y_roads):
        x_cuts = [(-half, 0.0)] + [(rx, rwx) for rx, rwx, _ in x_roads] + [(half, 0.0)]
        for ix in range(len(x_cuts) - 1):
            if (iy, ix) in suppressed_ew_segs:
                continue
            s0 = x_cuts[ix][0] + x_cuts[ix][1] * 0.5
            s1 = x_cuts[ix + 1][0] - x_cuts[ix + 1][1] * 0.5
            if s1 - s0 > 6.0:
                road_segments.append(
                    {
                        "id": f"rseg_ew_{iy:02d}_{ix:02d}",
                        "axis": "ew",
                        "coord": ry,
                        "width": rwy,
                        "road_class": cls_y,
                        "start": round(s0, 2),
                        "end": round(s1, 2),
                    }
                )

    for ix, (rx, rwx, cls_x) in enumerate(x_roads):
        for iy, (ry, rwy, cls_y) in enumerate(y_roads):
            # Include intersection if at least 2 active legs meet here
            n_active = (
                int((ix, iy) not in suppressed_ns_segs)
                + int((ix, iy + 1) not in suppressed_ns_segs)
                + int((iy, ix) not in suppressed_ew_segs)
                + int((iy, ix + 1) not in suppressed_ew_segs)
            )
            if n_active >= 2:
                intersections.append(
                    {
                        "id": f"junc_{ix:02d}_{iy:02d}",
                        "x": rx,
                        "y": ry,
                        "w": rwx,
                        "d": rwy,
                        "has_crosswalk": (cls_x != "local" or cls_y != "local"),
                    }
                )

    # Keep top-level roads summary for SVG map & compatibility
    roads = [
        {"id": f"road_ns_{i:02d}", "axis": "ns", "coord": rx, "width": rw, "road_class": cls, "start": -half, "end": half}
        for i, (rx, rw, cls) in enumerate(x_roads)
    ] + [
        {"id": f"road_ew_{i:02d}", "axis": "ew", "coord": ry, "width": rw, "road_class": cls, "start": -half, "end": half}
        for i, (ry, rw, cls) in enumerate(y_roads)
    ]

    blocks: list[dict[str, Any]] = []
    buildings: list[dict[str, Any]] = []
    trees: list[dict[str, Any]] = []
    streetlamps: list[dict[str, Any]] = []
    street_props: list[dict[str, Any]] = []
    vehicles: list[dict[str, Any]] = []
    fire_sites: list[dict[str, Any]] = []
    road_hazards: list[dict[str, Any]] = []

    b_idx = t_idx = l_idx = prop_idx = 0

    def _is_powered(x: float, y: float) -> bool:
        if cfg.level == 0:
            return True
        return math.hypot(x - blackout_x, y - blackout_y) > blackout_r and pwr_rng.random() > 0.35

    def _add_sidewalk_edge_furniture(x0: float, y0: float, x1: float, y1: float) -> None:
        nonlocal t_idx, l_idx, prop_idx
        # Place trees & road-facing streetlamps along ALL 4 block borders (N, S, E, W)
        edges = [
            ("S", x0 + 9.0, y0 + 2.3, x1 - 9.0, y0 + 2.3, -math.pi * 0.5),  # arm points -Y into S road
            ("N", x0 + 9.0, y1 - 2.3, x1 - 9.0, y1 - 2.3, math.pi * 0.5),   # arm points +Y into N road
            ("W", x0 + 2.3, y0 + 9.0, x0 + 2.3, y1 - 9.0, math.pi),         # arm points -X into W road
            ("E", x1 - 2.3, y0 + 9.0, x1 - 2.3, y1 - 9.0, 0.0),             # arm points +X into E road
        ]
        for _, ax, ay, bx, by, road_yaw in edges:
            length = math.hypot(bx - ax, by - ay)
            if length < 14.0:
                continue
            steps = max(1, int(length // 22.0))
            for k in range(steps + 1):
                u = (k + 0.5) / (steps + 1)
                px = ax + (bx - ax) * u + rng.uniform(-1.2, 1.2)
                py = ay + (by - ay) * u + rng.uniform(-1.2, 1.2)
                pz = terrain_height(px, py, cfg)
                st_int, f_int, fl_d = evaluate_damage_field(px, py, dparams)
                if k % 2 == 0 and rng.random() < 0.72:
                    t_state = (
                        "burned" if f_int > 0.34
                        else ("fallen" if st_int > 0.56 and rng.random() < 0.52 else ("tilted" if st_int > 0.34 else "intact"))
                    )
                    trees.append(
                        {
                            "id": f"tree_{t_idx:04d}",
                            "x": round(px, 2),
                            "y": round(py, 2),
                            "z": pz,
                            "height": round(rng.uniform(6.2, 10.6), 2),
                            "crown_r": round(rng.uniform(2.3, 3.7), 2),
                            "species": rng.choices(["broadleaf_0", "broadleaf_1", "broadleaf_2", "pine"], weights=[35, 30, 20, 15])[0],
                            "state": t_state,
                            "yaw": round(rng.uniform(0.0, math.tau), 3),
                            "fall_dir": round(road_yaw + rng.uniform(-0.6, 0.6), 3),
                            "flood_depth": fl_d,
                        }
                    )
                    t_idx += 1
                elif k % 2 == 1 and rng.random() < 0.68:
                    streetlamps.append(
                        {
                            "id": f"lamp_{l_idx:04d}",
                            "x": round(px, 2),
                            "y": round(py, 2),
                            "z": pz,
                            "height": 7.4,
                            "yaw": round(road_yaw, 3),
                            "fallen": st_int > 0.62 and rng.random() < 0.45,
                            "fall_dir": round(road_yaw + rng.uniform(-0.5, 0.5), 3),
                            "powered": _is_powered(px, py),
                        }
                    )
                    l_idx += 1
                elif rng.random() < 0.22:
                    street_props.append(
                        {
                            "id": f"prop_{prop_idx:04d}",
                            "kind": rng.choice(["hydrant", "waste_container", "road_barrier", "barrel"]),
                            "x": round(px, 2),
                            "y": round(py, 2),
                            "z": pz,
                            "yaw": round(road_yaw + rng.uniform(-0.35, 0.35), 3),
                        }
                    )
                    prop_idx += 1

    for b_i, (x0, y0, x1, y1, land_use) in enumerate(raw_blocks):
        bw, bd = x1 - x0, y1 - y0
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        z_blk = terrain_height(cx, cy, cfg)
        blk_id = f"block_{b_i:03d}"
        blocks.append(
            {
                "id": blk_id,
                "x0": round(x0, 2),
                "y0": round(y0, 2),
                "x1": round(x1, 2),
                "y1": round(y1, 2),
                "z": z_blk,
                "land_use": land_use,
            }
        )
        _add_sidewalk_edge_furniture(x0, y0, x1, y1)

        if land_use == "park":
            n_park_trees = int(_clamp((bw * bd) / 340.0, 8, 24))
            for _ in range(n_park_trees):
                tx = rng.uniform(x0 + 6.5, x1 - 6.5)
                ty = rng.uniform(y0 + 6.5, y1 - 6.5)
                # Leave central walking paths clear
                if abs(tx - cx) < 3.2 or abs(ty - cy) < 3.2:
                    continue
                st_int, f_int, fl_d = evaluate_damage_field(tx, ty, dparams)
                t_state = "burned" if f_int > 0.34 else ("fallen" if st_int > 0.58 and rng.random() < 0.5 else "intact")
                trees.append(
                    {
                        "id": f"tree_{t_idx:04d}",
                        "x": round(tx, 2),
                        "y": round(ty, 2),
                        "z": terrain_height(tx, ty, cfg),
                        "height": round(rng.uniform(7.2, 12.8), 2),
                        "crown_r": round(rng.uniform(2.8, 4.4), 2),
                        "species": rng.choices(["broadleaf_0", "broadleaf_1", "broadleaf_2", "pine"], weights=[30, 30, 15, 25])[0],
                        "state": t_state,
                        "yaw": round(rng.uniform(0.0, math.tau), 3),
                        "fall_dir": round(rng.uniform(0.0, math.tau), 3),
                        "flood_depth": fl_d,
                    }
                )
                t_idx += 1
            continue

        if land_use == "plaza":
            # Populate civic plaza with perimeter road barriers, planters/trees, and emergency triage zone
            for off_x in (-bw * 0.25, bw * 0.25):
                for off_y in (-bd * 0.25, bd * 0.25):
                    px, py = cx + off_x, cy + off_y
                    street_props.append(
                        {
                            "id": f"prop_{prop_idx:04d}",
                            "kind": rng.choice(["road_barrier", "barrel", "waste_container"]),
                            "x": round(px, 2),
                            "y": round(py, 2),
                            "z": terrain_height(px, py, cfg),
                            "yaw": round(rng.uniform(0.0, math.tau), 3),
                        }
                    )
                    prop_idx += 1
            continue

        # Subdivide block into varied urban parcels (with L-shape / courtyard footprints!)
        inset = 5.2 if is_urban else 6.5
        ix0, ix1 = x0 + inset, x1 - inset
        iy0, iy1 = y0 + inset, y1 - inset
        iw, idp = ix1 - ix0, iy1 - iy0
        if iw < 14.0 or idp < 14.0:
            continue

        nx = max(1, int(round(iw / (35.0 if is_urban else 25.0))))
        ny = max(1, int(round(idp / (35.0 if is_urban else 25.0))))
        cell_w, cell_d = iw / nx, idp / ny

        for px_i in range(nx):
            for py_i in range(ny):
                # Leave occasional interior service courtyard / parking lot open
                if is_urban and nx >= 3 and ny >= 3 and px_i == 1 and py_i == 1 and rng.random() < 0.65:
                    continue
                if (not is_urban) and rng.random() < 0.14:
                    continue

                gap = rng.uniform(3.2, 6.2) if is_urban else rng.uniform(5.2, 8.8)
                pw = max(11.0, cell_w - gap)
                pd = max(11.0, cell_d - gap)
                px = ix0 + (px_i + 0.5) * cell_w + rng.uniform(-1.0, 1.0)
                py = iy0 + (py_i + 0.5) * cell_d + rng.uniform(-1.0, 1.0)
                pz = terrain_height(px, py, cfg)

                if is_urban:
                    r_norm = math.hypot(px, py) / half
                    roll = rng.random()
                    if r_norm < 0.44 and roll < 0.34:
                        btype = "commercial_tower"
                        floors = rng.randint(8, 18)
                        floor_h = 3.6
                        fragility = 0.90
                        facade_style = rng.choice([0, 2])
                        shape = rng.choice(["podium_tower", "L_wing", "stepped_tower"])
                    elif r_norm < 0.74 and roll < 0.68:
                        btype = "midrise_office"
                        floors = rng.randint(5, 9)
                        floor_h = 3.4
                        fragility = 1.06
                        facade_style = rng.choice([0, 1, 2])
                        shape = rng.choice(["L_wing", "slab", "courtyard"])
                    elif roll < 0.88:
                        btype = "residential_block"
                        floors = rng.randint(4, 8)
                        floor_h = 3.1
                        fragility = 1.15
                        facade_style = rng.choice([1, 3])
                        shape = rng.choice(["L_wing", "slab", "U_wing"])
                    else:
                        btype = "lowrise_retail"
                        floors = rng.randint(2, 4)
                        floor_h = 3.6
                        fragility = 1.18
                        facade_style = rng.choice([1, 3])
                        shape = "slab"
                else:
                    btype = "suburban_house"
                    floors = rng.randint(1, 2)
                    floor_h = 3.2
                    fragility = 1.16
                    facade_style = rng.choice([1, 3])
                    shape = "house_gable"
                    pw = min(pw, rng.uniform(11.0, 16.5))
                    pd = min(pd, rng.uniform(9.5, 14.0))

                height = round(floors * floor_h, 2)
                st_int, f_int, fl_d = evaluate_damage_field(px, py, dparams)
                grade = _intensity_to_grade(st_int, fragility, rng)
                on_fire = f_int > 0.42
                rem_h_ratio = round(rng.uniform(0.58, 0.82), 3) if grade == 4 else (round(rng.uniform(0.76, 0.94), 3) if grade == 3 else 1.0)

                tilt_x = tilt_y = 0.0
                if grade == 4:
                    ang = rng.uniform(0.0, math.tau)
                    mag = rng.uniform(7.0, 14.5)
                    tilt_x = round(math.cos(ang) * mag, 2)
                    tilt_y = round(math.sin(ang) * mag, 2)
                elif grade == 3:
                    ang = rng.uniform(0.0, math.tau)
                    mag = rng.uniform(1.6, 4.2)
                    tilt_x = round(math.cos(ang) * mag, 2)
                    tilt_y = round(math.sin(ang) * mag, 2)

                buildings.append(
                    {
                        "id": f"bldg_{b_idx:04d}",
                        "block_id": blk_id,
                        "type": btype,
                        "shape": shape,
                        "facade_style": facade_style,
                        "x": round(px, 2),
                        "y": round(py, 2),
                        "z": pz,
                        "w": round(pw, 2),
                        "d": round(pd, 2),
                        "h": height,
                        "rem_h_ratio": rem_h_ratio,
                        "floors": floors,
                        "damage_grade": grade,
                        "damage_label": DAMAGE_LABELS[grade],
                        "structural_intensity": round(st_int, 3),
                        "fire_intensity": round(f_int, 3),
                        "flood_depth": fl_d,
                        "on_fire": on_fire,
                        "powered": _is_powered(px, py) and grade <= 2,
                        "tilt_deg": [tilt_x, tilt_y],
                        "collapse_dir_rad": round(rng.uniform(0.0, math.tau), 3),
                        "in_physics_core": math.hypot(px - epi_xy[0], py - epi_xy[1]) < cfg.physics_core_radius_m,
                    }
                )
                b_idx += 1

    # Secondary fire pockets for Urban Earthquake + Secondary Fire
    if cfg.disaster == "earthquake" and cfg.secondary_fire and cfg.level >= 2:
        ex, ey = epi_xy
        damaged_core = [b for b in buildings if b["damage_grade"] >= 3 and math.hypot(b["x"] - ex, b["y"] - ey) < 250.0]
        rng.shuffle(damaged_core)
        chosen: list[dict[str, Any]] = []
        for b in damaged_core:
            if all(math.hypot(b["x"] - c["x"], b["y"] - c["y"]) > 70.0 for c in chosen):
                chosen.append(b)
                b["on_fire"] = True
                b["fire_intensity"] = round(rng.uniform(0.68, 0.98), 3)
                fire_sites.append(
                    {
                        "id": f"fire_{len(fire_sites):02d}",
                        "building_id": b["id"],
                        "x": b["x"],
                        "y": b["y"],
                        "z": b["z"] + (b["h"] * 0.22 if b["damage_grade"] < 5 else 2.6),
                        "radius_m": round(rng.uniform(9.5, 16.5), 1),
                        "plume_height_m": round(rng.uniform(36.0, 62.0), 1),
                        "wind_deg": cfg.wind_deg,
                    }
                )
            if len(fire_sites) >= 6:
                break
        for fs in fire_sites:
            for b in buildings:
                d = math.hypot(b["x"] - fs["x"], b["y"] - fs["y"])
                if d < fs["radius_m"] * 2.5:
                    b["fire_intensity"] = round(max(b["fire_intensity"], (1.0 - d / (fs["radius_m"] * 2.5)) * 0.88), 3)
            for t in trees:
                if math.hypot(t["x"] - fs["x"], t["y"] - fs["y"]) < fs["radius_m"] * 2.2:
                    t["state"] = "burned"
    elif cfg.disaster == "fire" and cfg.level >= 1:
        burning = [b for b in buildings if b["on_fire"]]
        rng.shuffle(burning)
        for b in burning[:10]:
            fire_sites.append(
                {
                    "id": f"fire_{len(fire_sites):02d}",
                    "building_id": b["id"],
                    "x": b["x"],
                    "y": b["y"],
                    "z": b["z"] + 2.5,
                    "radius_m": round(rng.uniform(11.0, 20.0), 1),
                    "plume_height_m": round(rng.uniform(38.0, 68.0), 1),
                    "wind_deg": cfg.wind_deg,
                }
            )

    # Road hazards placed strictly inside road segments (outside intersections)
    if cfg.disaster == "earthquake" and cfg.level >= 2:
        for seg in road_segments:
            seg_len = seg["end"] - seg["start"]
            if seg_len < 22.0:
                continue
            mid = 0.5 * (seg["start"] + seg["end"])
            hx, hy = (seg["coord"], mid) if seg["axis"] == "ns" else (mid, seg["coord"])
            st_int, _, _ = evaluate_damage_field(hx, hy, dparams)
            if st_int > 0.48 and rng.random() < 0.62:
                road_hazards.append(
                    {
                        "id": f"haz_{len(road_hazards):03d}",
                        "kind": rng.choice(["rubble_spill", "rubble_spill", "road_barrier_block"]),
                        "x": round(hx + rng.uniform(-2.2, 2.2), 2),
                        "y": round(hy + rng.uniform(-2.2, 2.2), 2),
                        "z": terrain_height(hx, hy, cfg),
                        "radius_m": round(rng.uniform(2.6, 4.8), 2),
                        "yaw": round((0.0 if seg["axis"] == "ns" else math.pi * 0.5) + rng.uniform(-0.4, 0.4), 3),
                    }
                )

    # Vehicles placed strictly inside non-intersection road segments with >= 8.5 m clearance from each other & hazards!
    v_idx = 0
    for seg in road_segments:
        seg_len = seg["end"] - seg["start"]
        if seg_len < 20.0:
            continue
        n_try = max(1, int(seg_len // (28.0 if seg["road_class"] == "arterial" else 42.0)))
        for _ in range(n_try):
            along = rng.uniform(seg["start"] + 8.0, seg["end"] - 8.0)
            lane_sign = rng.choice([-1.0, 1.0])
            lane_off = lane_sign * rng.uniform(2.1, max(2.3, seg["width"] * 0.34))
            vx, vy = (seg["coord"] + lane_off, along) if seg["axis"] == "ns" else (along, seg["coord"] + lane_off)
            # Enforce clearance from existing vehicles & road hazards
            if any(math.hypot(vx - pv["x"], vy - pv["y"]) < 8.8 for pv in vehicles):
                continue
            if any(math.hypot(vx - hz["x"], vy - hz["y"]) < hz["radius_m"] + 4.5 for hz in road_hazards):
                continue

            yaw = (math.pi * 0.5 if lane_sign > 0 else -math.pi * 0.5) if seg["axis"] == "ns" else (0.0 if lane_sign < 0 else math.pi)
            st_int, f_int, fl_d = evaluate_damage_field(vx, vy, dparams)
            near_fire = any(math.hypot(vx - fs["x"], vy - fs["y"]) < fs["radius_m"] * 1.9 for fs in fire_sites)

            vtype = rng.choices(["sedan", "suv", "hatch", "truck", "bus"], weights=[38, 26, 18, 11, 7])[0]
            if near_fire or f_int > 0.55:
                vstate = "burned"
            elif st_int > 0.56 and vtype in ("sedan", "suv", "hatch") and rng.random() < 0.44:
                vstate = "overturned"
                yaw += rng.uniform(-0.75, 0.75)
            elif st_int > 0.34 and rng.random() < 0.48:
                vstate = "skewed"
                yaw += rng.uniform(-0.45, 0.45)
            else:
                vstate = "stopped"

            vehicles.append(
                {
                    "id": f"veh_{v_idx:04d}",
                    "type": vtype,
                    "x": round(vx, 2),
                    "y": round(vy, 2),
                    "z": terrain_height(vx, vy, cfg),
                    "yaw": round(yaw, 3),
                    "state": vstate,
                    "color": rng.choice(["white", "silver", "charcoal", "navy", "crimson", "taxi_yellow", "olive"]),
                    "flood_depth": fl_d,
                    "in_physics_core": math.hypot(vx - epi_xy[0], vy - epi_xy[1]) < cfg.physics_core_radius_m,
                }
            )
            v_idx += 1

    # Clear spawn points at intersections free of hazards/vehicles
    spawn_points: list[list[float]] = []
    for junc in intersections:
        jx, jy = junc["x"], junc["y"]
        r_mid = math.hypot(jx, jy)
        if not (100.0 < r_mid < 420.0):
            continue
        if any(math.hypot(jx - hz["x"], jy - hz["y"]) < 10.0 for hz in road_hazards):
            continue
        if any(math.hypot(jx - v["x"], jy - v["y"]) < 7.0 for v in vehicles):
            continue
        spawn_points.append([round(jx, 2), round(jy, 2), round(terrain_height(jx, jy, cfg) + 0.5, 2)])
    rng.shuffle(spawn_points)
    spawn_points = spawn_points[:16]

    # Propose rich balanced survivor candidates (verified & raycast-occluded AFTER Blender settling!)
    # Occupancy_period weights commercial downtown (day) vs residential outer ring (night)
    proposals: list[dict[str, Any]] = []
    cand_idx = 0

    def _propose(x: float, y: float, z: float, pose: str, ctx: str, yaw: float, weight: float = 1.0) -> None:
        nonlocal cand_idx
        if abs(x) > half - 28.0 or abs(y) > half - 28.0:
            return
        proposals.append(
            {
                "id": f"cand_{cand_idx:04d}",
                "position": [round(x, 2), round(y, 2), round(z, 2)],
                "pose_label": pose,
                "context": ctx,
                "yaw_degrees": round(math.degrees(yaw) % 360.0, 1),
                "weight": round(weight, 2),
                # Verified dynamically in Blender post-settling via BVHTree + visibility raycasts
                "verified_static_collision": False,
            }
        )
        cand_idx += 1

    # 1. Open/semi-open plazas, parks, and clear sidewalk edges (ensures genuine unobstructed targets exist!)
    for blk in blocks:
        if blk["land_use"] in ("park", "plaza"):
            cx = 0.5 * (blk["x0"] + blk["x1"])
            cy = 0.5 * (blk["y0"] + blk["y1"])
            for _ in range(4):
                sx = rng.uniform(blk["x0"] + 6.0, blk["x1"] - 6.0)
                sy = rng.uniform(blk["y0"] + 6.0, blk["y1"] - 6.0)
                _propose(sx, sy, terrain_height(sx, sy, cfg), rng.choice(["upright", "upright", "crouched", "lying"]), "shelter_plaza", rng.uniform(0, math.tau), 1.3)
    for junc in intersections:
        if math.hypot(junc["x"] - epi_xy[0], junc["y"] - epi_xy[1]) < 320.0 and rng.random() < 0.45:
            ang = rng.uniform(0, math.tau)
            sx = junc["x"] + math.cos(ang) * (junc["w"] * 0.5 + 2.2)
            sy = junc["y"] + math.sin(ang) * (junc["d"] * 0.5 + 2.2)
            _propose(sx, sy, terrain_height(sx, sy, cfg), rng.choice(["upright", "crouched"]), "evacuation_route", ang, 1.2)

    # 2. Adjacent to collapsed / severe / heavy buildings (placed cleanly outside footprint along collapse_dir)
    for b in buildings:
        if b["damage_grade"] < 3:
            continue
        is_comm = b["type"] in ("commercial_tower", "midrise_office", "lowrise_retail")
        w_occ = 1.4 if (cfg.occupancy_period == "day" and is_comm) or (cfg.occupancy_period == "night" and not is_comm) else 0.75
        ang = b["collapse_dir_rad"] + rng.uniform(-0.55, 0.55)
        # True bounding-box directional extent + generous clear margin so survivor isn't buried inside solid mass
        dir_r = 0.5 * (abs(math.cos(ang)) * b["w"] + abs(math.sin(ang)) * b["d"])
        margin = rng.uniform(3.2, 6.2) if b["damage_grade"] == 5 else rng.uniform(2.2, 4.4)
        sx = b["x"] + math.cos(ang) * (dir_r + margin)
        sy = b["y"] + math.sin(ang) * (dir_r + margin)
        sz = terrain_height(sx, sy, cfg)
        pose = "under_rubble" if b["damage_grade"] == 5 else rng.choice(["lying", "crouched", "under_rubble"])
        ctx = "under_rubble" if pose == "under_rubble" else ("near_fire" if b["on_fire"] else "near_collapsed_building")
        _propose(sx, sy, sz, pose, ctx, ang, w_occ)

    # 3. Beside overturned vehicles (using side-door offset outside car hull so torso/arms are visibly emerging!)
    for v in vehicles:
        if v["state"] == "overturned":
            side_ang = v["yaw"] + math.pi * 0.5
            sx = v["x"] + math.cos(side_ang) * 1.55
            sy = v["y"] + math.sin(side_ang) * 1.55
            _propose(sx, sy, terrain_height(sx, sy, cfg), "in_overturned_car", "overturned_vehicle", side_ang, 1.25)

    # Fallback preliminary variants (overwritten by Blender's BVHTree-verified sampler during full build!)
    variants: dict[str, list[dict[str, Any]]] = {}
    for v_num in range(1, cfg.variant_count + 1):
        vrng = random.Random(cfg.seed * 31 + v_num * 997)
        pool = list(proposals)
        vrng.shuffle(pool)
        picked: list[dict[str, Any]] = []
        for c in pool:
            if len(picked) >= cfg.survivor_count:
                break
            cx, cy, cz = c["position"]
            if any(math.hypot(cx - p["position"][0], cy - p["position"][1]) < 15.0 for p in picked):
                continue
            occ = "unobstructed" if c["pose_label"] == "upright" else ("heavily_occluded" if c["pose_label"] in ("under_rubble", "in_overturned_car") else "partially_obstructed")
            picked.append(
                {
                    "survivor_id": f"surv_v{v_num}_{len(picked)+1:03d}",
                    "candidate_id": c["id"],
                    "position": [cx, cy, cz],
                    "yaw_degrees": c["yaw_degrees"],
                    "pose_label": c["pose_label"],
                    "occlusion": occ,
                    "visible_fraction": 0.85 if occ == "unobstructed" else (0.45 if occ == "partially_obstructed" else 0.14),
                    "context": c["context"],
                    "extents_m": [0.65, 0.55, 1.72] if c["pose_label"] == "upright" else [1.65, 0.65, 0.55],
                }
            )
        variants[f"v{v_num}"] = picked

    grade_counts = {DAMAGE_LABELS[g]: 0 for g in range(6)}
    for b in buildings:
        grade_counts[b["damage_label"]] += 1

    plan: dict[str, Any] = {
        "schema": "lingtu.disaster_world.plan.v2",
        "config": cfg.to_dict(),
        "world_id": cfg.world_slug(),
        "bounds_m": {"min": [-half, -half], "max": [half, half]},
        "disaster_model": dparams,
        "power_grid": {"blackout_center": [round(blackout_x, 1), round(blackout_y, 1)], "blackout_radius_m": round(blackout_r, 1)},
        "summary": {
            "blocks": len(blocks),
            "buildings": len(buildings),
            "roads": len(roads),
            "road_segments": len(road_segments),
            "intersections": len(intersections),
            "trees": len(trees),
            "vehicles": len(vehicles),
            "streetlamps": len(streetlamps),
            "street_props": len(street_props),
            "fire_sites": len(fire_sites),
            "road_hazards": len(road_hazards),
            "candidates": len(proposals),
            "survivors_per_variant": {k: len(v) for k, v in variants.items()},
            "damage_grade_counts": grade_counts,
        },
        "roads": roads,
        "road_segments": road_segments,
        "intersections": intersections,
        "blocks": blocks,
        "buildings": buildings,
        "trees": trees,
        "streetlamps": streetlamps,
        "street_props": street_props,
        "vehicles": vehicles,
        "fire_sites": fire_sites,
        "road_hazards": road_hazards,
        "spawn_points": spawn_points,
        "candidate_proposals": proposals,
        "candidates": proposals,
        "variants": variants,
    }
    plan["plan_sha256"] = hashlib.sha256(json.dumps(plan["summary"], sort_keys=True).encode()).hexdigest()
    return plan


def write_damage_map_svg(plan: dict[str, Any], out_path: Path) -> None:
    """Render a crisp 2D spatial damage map SVG modeled after DisasterWorld Fig. 7."""
    half = plan["bounds_m"]["max"][0]
    size_m = half * 2.0
    svg_w, svg_h = 920, 920
    pad = 40.0
    scale = (svg_w - 2 * pad) / size_m

    def sx(x: float) -> float:
        return pad + (x + half) * scale

    def sy(y: float) -> float:
        return pad + (half - y) * scale

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {svg_w} {svg_h}" width="{svg_w}" height="{svg_h}">',
        "<defs>",
        '<pattern id="hatch" width="6" height="6" patternTransform="rotate(45 0 0)" patternUnits="userSpaceOnUse">',
        '<line x1="0" y1="0" x2="0" y2="6" stroke="#f8d7da" stroke-width="1.3" stroke-opacity="0.55"/>',
        "</pattern>",
        "</defs>",
        f'<rect width="{svg_w}" height="{svg_h}" fill="#141923"/>',
        f'<rect x="{pad}" y="{pad}" width="{svg_w - 2*pad}" height="{svg_h - 2*pad}" fill="#1c222e" stroke="#334155" stroke-width="1.5"/>',
    ]

    # Active road segments & intersections (shows T-junctions & superblocks!)
    for seg in plan.get("road_segments", []):
        w_px = seg["width"] * scale
        if seg["axis"] == "ns":
            x = sx(seg["coord"]) - w_px * 0.5
            y = sy(seg["end"])
            h = (seg["end"] - seg["start"]) * scale
            parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w_px:.1f}" height="{h:.1f}" fill="#2b3344"/>')
        else:
            x = sx(seg["start"])
            y = sy(seg["coord"]) - w_px * 0.5
            w = (seg["end"] - seg["start"]) * scale
            parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{w_px:.1f}" fill="#2b3344"/>')
    for jc in plan.get("intersections", []):
        w_px, h_px = jc["w"] * scale, jc["d"] * scale
        parts.append(f'<rect x="{sx(jc["x"])-w_px*0.5:.1f}" y="{sy(jc["y"])-h_px*0.5:.1f}" width="{w_px:.1f}" height="{h_px:.1f}" fill="#323b4e"/>')

    for blk in plan["blocks"]:
        if blk["land_use"] in ("park", "plaza"):
            fill = "#1f3d2d" if blk["land_use"] == "park" else "#2a313e"
            parts.append(
                f'<rect x="{sx(blk["x0"]):.1f}" y="{sy(blk["y1"]):.1f}" width="{(blk["x1"]-blk["x0"])*scale:.1f}" height="{(blk["y1"]-blk["y0"])*scale:.1f}" fill="{fill}" rx="2"/>'
            )

    for b in plan["buildings"]:
        x = sx(b["x"] - b["w"] * 0.5)
        y = sy(b["y"] + b["d"] * 0.5)
        w, h = b["w"] * scale, b["d"] * scale
        g = b["damage_grade"]
        parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{DAMAGE_COLORS_HEX[g]}" stroke="#0f172a" stroke-width="0.6"/>')
        if g == 5:
            parts.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="url(#hatch)"/>')

    dm = plan["disaster_model"]
    if dm["disaster"] == "earthquake":
        ex, ey = dm["epicenter"]
        for r_m, dash in ((120, ""), (240, "6,4"), (370, "8,6")):
            parts.append(f'<circle cx="{sx(ex):.1f}" cy="{sy(ey):.1f}" r="{r_m * scale:.1f}" fill="none" stroke="#c084fc" stroke-width="2" stroke-dasharray="{dash}" stroke-opacity="0.85"/>')
        for sz in dm["soft_ground_zones"]:
            parts.append(f'<circle cx="{sx(sz["x"]):.1f}" cy="{sy(sz["y"]):.1f}" r="{sz["r"] * scale:.1f}" fill="none" stroke="#f59e0b" stroke-width="1.8" stroke-dasharray="5,4" stroke-opacity="0.75"/>')
        parts.append(f'<path d="M{sx(ex)-7:.1f},{sy(ey):.1f} h14 M{sx(ex):.1f},{sy(ey)-7:.1f} v14" stroke="#e9d5ff" stroke-width="2.6"/>')

    for fs in plan["fire_sites"]:
        parts.append(f'<circle cx="{sx(fs["x"]):.1f}" cy="{sy(fs["y"]):.1f}" r="{max(6.0, fs["radius_m"]*scale):.1f}" fill="#ff6b2c" fill-opacity="0.48" stroke="#ffbe55" stroke-width="1.6"/>')

    for sv in plan["variants"].get("v1", []):
        x, y, _ = sv["position"]
        col = "#f87171" if sv["occlusion"] == "heavily_occluded" else ("#fbbf24" if sv["occlusion"] == "partially_obstructed" else "#38bdf8")
        parts.append(f'<circle cx="{sx(x):.1f}" cy="{sy(y):.1f}" r="3.6" fill="{col}" stroke="#082f49" stroke-width="1"/>')

    sb_w = 200.0 * scale
    parts.append(f'<rect x="{pad+14:.1f}" y="{svg_h-pad-38:.1f}" width="{sb_w+24:.1f}" height="28" rx="5" fill="#0f172a" fill-opacity="0.82"/>')
    parts.append(f'<line x1="{pad+26:.1f}" y1="{svg_h-pad-18:.1f}" x2="{pad+26+sb_w:.1f}" y2="{svg_h-pad-18:.1f}" stroke="#f8fafc" stroke-width="2.5"/>')
    parts.append(f'<text x="{pad+26:.1f}" y="{svg_h-pad-23:.1f}" fill="#f8fafc" font-size="12" font-family="sans-serif">200 m</text>')
    parts.append(f'<rect x="{svg_w-pad-54:.1f}" y="{pad+12:.1f}" width="42" height="28" rx="5" fill="#0f172a" fill-opacity="0.82"/>')
    parts.append(f'<text x="{svg_w-pad-44:.1f}" y="{pad+31:.1f}" fill="#f8fafc" font-size="14" font-weight="bold" font-family="sans-serif">N ↑</text>')

    parts.append("</svg>")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(parts), encoding="utf-8")
