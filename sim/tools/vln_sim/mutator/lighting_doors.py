"""Filament-safe lighting presets and door/glass partition mutations."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Sequence

import numpy as np
from sim.tools.vln_sim.contracts import SemanticObject
from sim.tools.vln_sim.mutator.base_worlds import SpawnZone

MAX_ACTIVE_LIGHTS = 8

LIGHTING_PRESETS: tuple[str, ...] = (
    "bright_day",
    "golden_low_sun",
    "overcast_cool",
    "dim_night_emergency",
    "harsh_backlight",
)

DOOR_STATES: tuple[str, ...] = ("open", "half_open", "closed")


@dataclass(frozen=True)
class _LightingConfig:
    sky_rgb1: str
    sky_rgb2: str
    haze_rgba: str
    headlight_diffuse: str
    headlight_ambient: str
    headlight_specular: str
    key_dir: tuple[float, float, float]
    key_diffuse: tuple[float, float, float]
    key_specular: tuple[float, float, float]
    fill_dir: tuple[float, float, float]
    fill_diffuse: tuple[float, float, float]
    fill_specular: tuple[float, float, float]
    zone_diffuse: tuple[float, float, float]
    zone_specular: tuple[float, float, float]


_LIGHTING_CONFIGS: dict[str, _LightingConfig] = {
    "bright_day": _LightingConfig(
        sky_rgb1="0.72 0.82 0.94",
        sky_rgb2="0.34 0.50 0.72",
        haze_rgba="0.74 0.80 0.88 1",
        headlight_diffuse="0.18 0.19 0.20",
        headlight_ambient="0.24 0.25 0.28",
        headlight_specular="0.06 0.06 0.07",
        key_dir=(-0.34, 0.36, -0.87),
        key_diffuse=(0.90, 0.89, 0.86),
        key_specular=(0.28, 0.28, 0.26),
        fill_dir=(0.30, -0.34, -0.89),
        fill_diffuse=(0.28, 0.32, 0.38),
        fill_specular=(0.06, 0.07, 0.08),
        zone_diffuse=(0.24, 0.24, 0.25),
        zone_specular=(0.04, 0.04, 0.04),
    ),
    "golden_low_sun": _LightingConfig(
        sky_rgb1="0.82 0.70 0.56",
        sky_rgb2="0.32 0.38 0.56",
        haze_rgba="0.78 0.68 0.56 1",
        headlight_diffuse="0.14 0.13 0.11",
        headlight_ambient="0.18 0.16 0.15",
        headlight_specular="0.05 0.04 0.03",
        key_dir=(0.66, 0.48, -0.57),
        key_diffuse=(0.92, 0.66, 0.40),
        key_specular=(0.32, 0.23, 0.15),
        fill_dir=(-0.40, -0.32, -0.86),
        fill_diffuse=(0.20, 0.24, 0.34),
        fill_specular=(0.04, 0.05, 0.06),
        zone_diffuse=(0.26, 0.20, 0.14),
        zone_specular=(0.04, 0.03, 0.02),
    ),
    "overcast_cool": _LightingConfig(
        sky_rgb1="0.74 0.78 0.82",
        sky_rgb2="0.48 0.54 0.60",
        haze_rgba="0.72 0.76 0.80 1",
        headlight_diffuse="0.22 0.24 0.26",
        headlight_ambient="0.28 0.30 0.34",
        headlight_specular="0.05 0.06 0.06",
        key_dir=(-0.18, 0.22, -0.96),
        key_diffuse=(0.70, 0.74, 0.80),
        key_specular=(0.14, 0.15, 0.16),
        fill_dir=(0.20, -0.24, -0.95),
        fill_diffuse=(0.32, 0.35, 0.40),
        fill_specular=(0.05, 0.05, 0.06),
        zone_diffuse=(0.22, 0.24, 0.27),
        zone_specular=(0.03, 0.03, 0.04),
    ),
    "dim_night_emergency": _LightingConfig(
        sky_rgb1="0.18 0.22 0.30",
        sky_rgb2="0.10 0.12 0.18",
        haze_rgba="0.14 0.17 0.24 1",
        headlight_diffuse="0.08 0.09 0.11",
        headlight_ambient="0.08 0.09 0.12",
        headlight_specular="0.03 0.03 0.04",
        key_dir=(-0.28, 0.24, -0.93),
        key_diffuse=(0.16, 0.20, 0.30),
        key_specular=(0.06, 0.08, 0.12),
        fill_dir=(0.0, 0.0, 1.0),
        fill_diffuse=(0.06, 0.07, 0.09),
        fill_specular=(0.0, 0.0, 0.0),
        zone_diffuse=(0.56, 0.30, 0.14),
        zone_specular=(0.08, 0.05, 0.03),
    ),
    "harsh_backlight": _LightingConfig(
        sky_rgb1="0.86 0.84 0.78",
        sky_rgb2="0.34 0.42 0.54",
        haze_rgba="0.82 0.80 0.74 1",
        headlight_diffuse="0.10 0.10 0.11",
        headlight_ambient="0.12 0.13 0.15",
        headlight_specular="0.08 0.08 0.08",
        key_dir=(-0.74, -0.46, -0.49),
        key_diffuse=(1.12, 1.05, 0.94),
        key_specular=(0.46, 0.42, 0.38),
        fill_dir=(0.50, 0.32, -0.80),
        fill_diffuse=(0.16, 0.19, 0.24),
        fill_specular=(0.06, 0.07, 0.08),
        zone_diffuse=(0.18, 0.18, 0.19),
        zone_specular=(0.04, 0.04, 0.04),
    ),
}


@dataclass(frozen=True)
class LightingMutationResult:
    preset: str
    active_lights: int
    total_lights: int


@dataclass(frozen=True)
class DoorGlassMutationResult:
    glass_partitions_converted: int
    glass_partitions_inserted: int
    doors_randomized: int
    door_states: dict[str, str]
    added_objects: tuple[SemanticObject, ...]


def _fmt_vec3(v: Sequence[float]) -> str:
    return f"{v[0]:.3f} {v[1]:.3f} {v[2]:.3f}"


def _rot_z(v: tuple[float, float, float], ang: float) -> tuple[float, float, float]:
    c, s = math.cos(ang), math.sin(ang)
    rx = c * v[0] - s * v[1]
    ry = s * v[0] + c * v[1]
    norm = math.sqrt(rx * rx + ry * ry + v[2] * v[2]) or 1.0
    return (rx / norm, ry / norm, v[2] / norm)


def _scale_vec3(v: tuple[float, float, float], s: float) -> tuple[float, float, float]:
    return (max(0.0, v[0] * s), max(0.0, v[1] * s), max(0.0, v[2] * s))


def enforce_light_limit(xml_root: ET.Element, max_lights: int = MAX_ACTIVE_LIGHTS) -> int:
    """Guarantee at most `max_lights` active lights in the entire MJCF tree."""
    active_seen = 0
    for light in xml_root.iter("light"):
        is_active = light.get("active", "true").lower() != "false"
        if is_active:
            if active_seen < max_lights:
                active_seen += 1
            else:
                light.set("active", "false")
    return active_seen


class LightingMutator:
    """Applies Filament-calibrated lighting presets while enforcing <= 8 lights."""

    def apply(
        self,
        xml_root: ET.Element,
        *,
        preset: str = "auto",
        bounds_xy: tuple[float, float, float, float] = (-30.0, 30.0, -25.0, 25.0),
        floor_z_m: float = 0.0,
        world_kind: str = "indoor",
        rng: np.random.Generator | None = None,
    ) -> LightingMutationResult:
        gen = rng if rng is not None else np.random.default_rng(0)
        if preset == "auto":
            chosen = str(LIGHTING_PRESETS[int(gen.integers(0, len(LIGHTING_PRESETS)))])
        elif preset in _LIGHTING_CONFIGS:
            chosen = preset
        else:
            raise ValueError(f"unknown lighting_preset {preset!r} (expected 'auto' or {LIGHTING_PRESETS})")

        cfg = _LIGHTING_CONFIGS[chosen]
        az_jitter = float(gen.uniform(-0.42, 0.42))
        int_scale = float(gen.uniform(0.92, 1.08))

        # 1. Update <visual><headlight> and <rgba haze=...>.
        visual = xml_root.find("visual")
        if visual is None:
            visual = ET.SubElement(xml_root, "visual")
        headlight = visual.find("headlight")
        if headlight is None:
            headlight = ET.SubElement(visual, "headlight")
        headlight.set("diffuse", cfg.headlight_diffuse)
        headlight.set("ambient", cfg.headlight_ambient)
        headlight.set("specular", cfg.headlight_specular)

        rgba = visual.find("rgba")
        if rgba is None:
            rgba = ET.SubElement(visual, "rgba")
        rgba.set("haze", cfg.haze_rgba)

        # 2. Ensure a mid-tone Filament-safe skybox texture exists in <asset>.
        asset = xml_root.find("asset")
        if asset is None:
            asset = ET.SubElement(xml_root, "asset")
        sky_elem = None
        for tex in asset.findall("texture"):
            if tex.get("type") == "skybox":
                sky_elem = tex
                break
        if sky_elem is None:
            sky_elem = ET.SubElement(
                asset,
                "texture",
                {
                    "name": "mut_skybox",
                    "type": "skybox",
                    "builtin": "gradient",
                    "width": "512",
                    "height": "512",
                },
            )
        if sky_elem.get("builtin") == "gradient":
            sky_elem.set("rgb1", cfg.sky_rgb1)
            sky_elem.set("rgb2", cfg.sky_rgb2)

        # 3. Replace top-level <worldbody><light> entries with a <= 8 light rig.
        wb = xml_root.find("worldbody")
        if wb is None:
            wb = ET.SubElement(xml_root, "worldbody")
        for old_light in list(wb.findall("light")):
            wb.remove(old_light)

        x0, x1, y0, y1 = bounds_xy
        cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
        span_x, span_y = max(x1 - x0, 4.0), max(y1 - y0, 4.0)

        key_dir = _rot_z(cfg.key_dir, az_jitter)
        fill_dir = _rot_z(cfg.fill_dir, az_jitter)

        ET.SubElement(
            wb,
            "light",
            {
                "name": "mut_sun_key",
                "directional": "true",
                "pos": f"{cx - key_dir[0] * 40.0:.2f} {cy - key_dir[1] * 40.0:.2f} {floor_z_m + 45.0:.2f}",
                "dir": _fmt_vec3(key_dir),
                "diffuse": _fmt_vec3(_scale_vec3(cfg.key_diffuse, int_scale)),
                "specular": _fmt_vec3(_scale_vec3(cfg.key_specular, int_scale)),
                "castshadow": "true",
            },
        )
        ET.SubElement(
            wb,
            "light",
            {
                "name": "mut_sky_fill",
                "directional": "true",
                "pos": f"{cx:.2f} {cy:.2f} {floor_z_m + 35.0:.2f}",
                "dir": _fmt_vec3(fill_dir),
                "diffuse": _fmt_vec3(_scale_vec3(cfg.fill_diffuse, int_scale)),
                "specular": _fmt_vec3(_scale_vec3(cfg.fill_specular, int_scale)),
                "castshadow": "false",
            },
        )

        if world_kind == "indoor":
            # 4 quadrant ceiling lights + 2 directional lights = 6 active lights (<= 8).
            quads = (
                (x0 + 0.25 * span_x, y0 + 0.25 * span_y),
                (x0 + 0.75 * span_x, y0 + 0.25 * span_y),
                (x0 + 0.25 * span_x, y0 + 0.75 * span_y),
                (x0 + 0.75 * span_x, y0 + 0.75 * span_y),
            )
            for idx, (qx, qy) in enumerate(quads):
                ET.SubElement(
                    wb,
                    "light",
                    {
                        "name": f"mut_zone_fill_{idx}",
                        "directional": "false",
                        "pos": f"{qx:.2f} {qy:.2f} {floor_z_m + 5.2:.2f}",
                        "dir": "0 0 -1",
                        "diffuse": _fmt_vec3(_scale_vec3(cfg.zone_diffuse, int_scale)),
                        "specular": _fmt_vec3(cfg.zone_specular),
                        "castshadow": "false",
                        "attenuation": "1 0.018 0.0012",
                    },
                )
        elif chosen == "dim_night_emergency":
            # Add 2 warm outdoor emergency area lamps (total = 4 active lights <= 8).
            for idx, (lx, ly) in enumerate(((cx - 0.18 * span_x, cy), (cx + 0.18 * span_x, cy))):
                ET.SubElement(
                    wb,
                    "light",
                    {
                        "name": f"mut_emerg_{idx}",
                        "directional": "false",
                        "pos": f"{lx:.2f} {ly:.2f} {floor_z_m + 8.0:.2f}",
                        "dir": "0 0 -1",
                        "diffuse": _fmt_vec3(_scale_vec3(cfg.zone_diffuse, int_scale)),
                        "specular": _fmt_vec3(cfg.zone_specular),
                        "castshadow": "false",
                        "attenuation": "1 0.010 0.0006",
                    },
                )

        active_count = enforce_light_limit(xml_root, MAX_ACTIVE_LIGHTS)
        total_count = sum(1 for _ in xml_root.iter("light"))
        return LightingMutationResult(preset=chosen, active_lights=active_count, total_lights=total_count)


def _parse_vec(raw: str | None, default: tuple[float, ...]) -> tuple[float, ...]:
    if not raw:
        return default
    return tuple(float(tok) for tok in raw.split())


def _rotate_xy_about(px: float, py: float, hx: float, hy: float, angle: float) -> tuple[float, float]:
    c, s = math.cos(angle), math.sin(angle)
    rx, ry = px - hx, py - hy
    return (hx + c * rx - s * ry, hy + s * rx + c * ry)


def _ensure_glass_materials(xml_root: ET.Element) -> None:
    asset = xml_root.find("asset")
    if asset is None:
        asset = ET.SubElement(xml_root, "asset")
    existing = {m.get("name") for m in asset.findall("material")}
    mats = {
        "mut_glass_visual": {
            "rgba": "0.58 0.78 0.86 0.16",
            "roughness": "0.05",
            "metallic": "0.12",
            "reflectance": "0.28",
        },
        "mut_glass_proxy": {
            "rgba": "0.58 0.78 0.86 0.35",
            "roughness": "0.50",
        },
        "mut_glass_frame": {
            "rgba": "0.18 0.20 0.23 1",
            "metallic": "0.38",
            "roughness": "0.34",
        },
    }
    for name, attrs in mats.items():
        if name not in existing:
            ET.SubElement(asset, "material", {"name": name, **attrs})


class DoorGlassMutator:
    """Converts/inserts glass partitions (visual + group=4 proxy) and randomizes doors."""

    def apply(
        self,
        xml_root: ET.Element,
        *,
        glass_ratio: float = 0.25,
        door_randomize: bool = True,
        spawnable_zones: Sequence[SpawnZone] = (),
        existing_footprints: Sequence[tuple[float, float, float, float]] = (),
        safe_points_xy: Sequence[tuple[float, float]] = (),
        floor_z_m: float = 0.0,
        rng: np.random.Generator | None = None,
    ) -> DoorGlassMutationResult:
        wb = xml_root.find("worldbody")
        if wb is None:
            return DoorGlassMutationResult(0, 0, 0, {}, ())

        gen = rng if rng is not None else np.random.default_rng(0)
        _ensure_glass_materials(xml_root)

        converted = 0
        inserted = 0
        added_objs: list[SemanticObject] = []

        if glass_ratio > 0.0:
            converted, conv_objs = self._convert_partitions_to_glass(
                wb, glass_ratio, floor_z_m, gen
            )
            added_objs.extend(conv_objs)
            if converted == 0:
                inserted, ins_objs = self._insert_glass_panels(
                    wb,
                    glass_ratio,
                    spawnable_zones=spawnable_zones,
                    existing_footprints=existing_footprints,
                    safe_points_xy=safe_points_xy,
                    rng=gen,
                )
                added_objs.extend(ins_objs)

        door_states: dict[str, str] = {}
        if door_randomize:
            door_states = self._randomize_doors(wb, safe_points_xy=safe_points_xy, rng=gen)

        return DoorGlassMutationResult(
            glass_partitions_converted=converted,
            glass_partitions_inserted=inserted,
            doors_randomized=len(door_states),
            door_states=door_states,
            added_objects=tuple(added_objs),
        )

    def _convert_partitions_to_glass(
        self,
        wb: ET.Element,
        glass_ratio: float,
        floor_z_m: float,
        rng: np.random.Generator,
    ) -> tuple[int, list[SemanticObject]]:
        candidates: list[ET.Element] = []
        for g in wb.findall("geom"):
            name = g.get("name", "")
            lname = name.lower()
            if g.get("type") != "box" or g.get("contype") == "0" or g.get("group") == "4":
                continue
            if any(k in lname for k in ("perim_", "fence_", "lintel", "_gl_", "mut_", "gate_")):
                continue
            if "glass" in g.get("material", "").lower():
                continue
            pos = _parse_vec(g.get("pos"), (0.0, 0.0, 0.0))
            sz = _parse_vec(g.get("size"), (0.0, 0.0, 0.0))
            if len(pos) < 3 or len(sz) < 3:
                continue
            z_min, z_max = pos[2] - sz[2], pos[2] + sz[2]
            if z_max - z_min < 1.8 or z_min > floor_z_m + 0.30:
                continue
            if min(sz[0], sz[1]) <= 0.20 and max(sz[0], sz[1]) >= 0.65:
                candidates.append(g)

        if not candidates:
            return 0, []

        count = max(1, min(len(candidates), int(round(len(candidates) * glass_ratio))))
        order = rng.permutation(len(candidates))[:count]
        objs: list[SemanticObject] = []

        for idx in order:
            g = candidates[int(idx)]
            name = g.get("name", f"part_{idx}")
            pos = _parse_vec(g.get("pos"), (0.0, 0.0, 0.0))
            sz = _parse_vec(g.get("size"), (0.1, 0.1, 1.0))
            euler = g.get("euler")

            # Preserve exact physics collider in group=4 so LiDAR/OctoMap still blocks traversal.
            g.set("group", "4")
            g.set("contype", "1")
            g.set("conaffinity", "1")
            g.set("material", "mut_glass_proxy")

            # Emit low-alpha glass visual panel + top/bottom mullion rails in group=2.
            pane_sx = min(sz[0], 0.025) if sz[0] < sz[1] else sz[0]
            pane_sy = min(sz[1], 0.025) if sz[1] <= sz[0] else sz[1]
            pane_attrs = {
                "name": f"{name}_glass_vis",
                "type": "box",
                "pos": f"{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}",
                "size": f"{pane_sx:.4f} {pane_sy:.4f} {max(0.1, sz[2] - 0.08):.4f}",
                "material": "mut_glass_visual",
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            }
            if euler:
                pane_attrs["euler"] = euler
            ET.SubElement(wb, "geom", pane_attrs)

            for tag, z_rail in (("bot", pos[2] - sz[2] + 0.05), ("top", pos[2] + sz[2] - 0.05)):
                rail_attrs = {
                    "name": f"{name}_glass_{tag}",
                    "type": "box",
                    "pos": f"{pos[0]:.4f} {pos[1]:.4f} {z_rail:.4f}",
                    "size": f"{min(sz[0], 0.05) if sz[0] < sz[1] else sz[0]:.4f} "
                            f"{min(sz[1], 0.05) if sz[1] <= sz[0] else sz[1]:.4f} 0.0500",
                    "material": "mut_glass_frame",
                    "group": "2",
                    "contype": "0",
                    "conaffinity": "0",
                }
                if euler:
                    rail_attrs["euler"] = euler
                ET.SubElement(wb, "geom", rail_attrs)

            objs.append(
                SemanticObject(
                    id=f"{name}_glass",
                    semantic_class="glass_partition",
                    label_zh="玻璃隔断",
                    position_m=(pos[0], pos[1], pos[2]),
                    size_m=(2.0 * sz[0], 2.0 * sz[1], 2.0 * sz[2]),
                    yaw_rad=0.0,
                    collision=True,
                    searchable=True,
                )
            )

        return len(objs), objs

    def _insert_glass_panels(
        self,
        wb: ET.Element,
        glass_ratio: float,
        *,
        spawnable_zones: Sequence[SpawnZone],
        existing_footprints: Sequence[tuple[float, float, float, float]],
        safe_points_xy: Sequence[tuple[float, float]],
        rng: np.random.Generator,
    ) -> tuple[int, list[SemanticObject]]:
        zones = [z for z in spawnable_zones if z.area >= 12.0]
        if not zones:
            return 0, []

        count = max(1, min(3, int(round(3.0 * glass_ratio))))
        weights = np.array([z.area for z in zones], dtype=np.float64)
        weights /= weights.sum()
        placed: list[tuple[float, float]] = []
        objs: list[SemanticObject] = []

        for idx in range(count):
            for _ in range(120):
                zone = zones[int(rng.choice(len(zones), p=weights))]
                x0, x1, y0, y1 = zone.bounds_xy
                if x1 - x0 <= 2.8 or y1 - y0 <= 2.8:
                    continue
                cx = float(rng.uniform(x0 + 1.3, x1 - 1.3))
                cy = float(rng.uniform(y0 + 1.3, y1 - 1.3))
                if any(math.hypot(cx - sx, cy - sy) < 1.9 for sx, sy in safe_points_xy):
                    continue
                if any(math.hypot(cx - px, cy - py) < 3.0 for px, py in placed):
                    continue
                blocked = False
                for fx0, fy0, fx1, fy1 in existing_footprints:
                    if cx + 1.7 > fx0 and cx - 1.7 < fx1 and cy + 1.7 > fy0 and cy - 1.7 < fy1:
                        blocked = True
                        break
                if blocked:
                    continue

                yaw = 0.0 if zone.width_x >= zone.width_y else 0.5 * math.pi
                half_l, half_t, half_h = 0.90, 0.035, 1.05
                cz = zone.floor_z_m + half_h
                gid = f"mut_glass_panel_{idx:02d}"
                ET.SubElement(
                    wb,
                    "geom",
                    {
                        "name": f"{gid}_col",
                        "type": "box",
                        "pos": f"{cx:.4f} {cy:.4f} {cz:.4f}",
                        "euler": f"0.0000 0.0000 {yaw:.5f}",
                        "size": f"{half_l:.4f} {half_t:.4f} {half_h:.4f}",
                        "material": "mut_glass_proxy",
                        "group": "4",
                        "contype": "1",
                        "conaffinity": "1",
                        "condim": "3",
                    },
                )
                ET.SubElement(
                    wb,
                    "geom",
                    {
                        "name": f"{gid}_vis",
                        "type": "box",
                        "pos": f"{cx:.4f} {cy:.4f} {cz:.4f}",
                        "euler": f"0.0000 0.0000 {yaw:.5f}",
                        "size": f"{half_l - 0.03:.4f} 0.0180 {half_h - 0.06:.4f}",
                        "material": "mut_glass_visual",
                        "group": "2",
                        "contype": "0",
                        "conaffinity": "0",
                    },
                )
                ET.SubElement(
                    wb,
                    "geom",
                    {
                        "name": f"{gid}_base",
                        "type": "box",
                        "pos": f"{cx:.4f} {cy:.4f} {zone.floor_z_m + 0.05:.4f}",
                        "euler": f"0.0000 0.0000 {yaw:.5f}",
                        "size": f"{half_l:.4f} 0.0500 0.0500",
                        "material": "mut_glass_frame",
                        "group": "2",
                        "contype": "0",
                        "conaffinity": "0",
                    },
                )
                placed.append((cx, cy))
                objs.append(
                    SemanticObject(
                        id=gid,
                        semantic_class="glass_partition",
                        label_zh="玻璃隔断",
                        position_m=(cx, cy, cz),
                        size_m=(2.0 * half_l, 2.0 * half_t, 2.0 * half_h),
                        yaw_rad=yaw,
                        collision=True,
                        searchable=True,
                    )
                )
                break

        return len(objs), objs

    def _randomize_doors(
        self,
        wb: ET.Element,
        *,
        safe_points_xy: Sequence[tuple[float, float]],
        rng: np.random.Generator,
    ) -> dict[str, str]:
        geoms = wb.findall("geom")
        anchors: list[tuple[float, float]] = []
        centers: list[tuple[float, float]] = []
        for g in geoms:
            lname = g.get("name", "").lower()
            pos = _parse_vec(g.get("pos"), ())
            if len(pos) < 2:
                continue
            if "jamb" in lname or "gate_post" in lname:
                anchors.append((pos[0], pos[1]))
            if "thresh" in lname:
                centers.append((pos[0], pos[1]))

        door_indices = [
            i
            for i, g in enumerate(geoms)
            if any(k in g.get("name", "").lower() for k in ("_dleaf_", "gate_leaf_", "door_leaf", "door_panel"))
        ]
        if not door_indices:
            return {}

        # Sample states across open / half_open / closed, ensuring at least one non-open door.
        probs = np.array([0.35, 0.45, 0.20], dtype=np.float64)
        states = [str(DOOR_STATES[int(rng.choice(len(DOOR_STATES), p=probs))]) for _ in door_indices]
        if all(st == "open" for st in states):
            states[int(rng.integers(0, len(states)))] = "half_open"

        applied: dict[str, str] = {}
        for idx_pos, g_idx in enumerate(door_indices):
            leaf = geoms[g_idx]
            name = leaf.get("name", f"door_{idx_pos}")
            state = states[idx_pos]
            pos = _parse_vec(leaf.get("pos"), (0.0, 0.0, 1.0))
            sz = _parse_vec(leaf.get("size"), (0.4, 0.02, 1.0))
            if len(pos) < 3 or len(sz) < 3:
                continue

            # Identify hinge at the leaf endpoint closest to an architectural jamb or gate post.
            if sz[0] >= sz[1]:
                ep_a, ep_b = (pos[0] - sz[0], pos[1]), (pos[0] + sz[0], pos[1])
            else:
                ep_a, ep_b = (pos[0], pos[1] - sz[1]), (pos[0], pos[1] + sz[1])

            if anchors:
                da = min(math.hypot(ep_a[0] - ax, ep_a[1] - ay) for ax, ay in anchors)
                db = min(math.hypot(ep_b[0] - ax, ep_b[1] - ay) for ax, ay in anchors)
                hx, hy = ep_a if da <= db else ep_b
            else:
                hx, hy = ep_a

            # Compute doorway center to swing cleanly toward the opening.
            if centers:
                dcx, dcy = min(centers, key=lambda c: math.hypot(c[0] - hx, c[1] - hy))
            elif len(anchors) >= 2:
                nearest_two = sorted(anchors, key=lambda a: math.hypot(a[0] - hx, a[1] - hy))[:2]
                dcx = 0.5 * (nearest_two[0][0] + nearest_two[1][0])
                dcy = 0.5 * (nearest_two[0][1] + nearest_two[1][1])
            else:
                dcx, dcy = pos[0], pos[1]

            v_open = (pos[0] - hx, pos[1] - hy)
            v_door = (dcx - hx, dcy - hy)
            cross = v_open[0] * v_door[1] - v_open[1] * v_door[0]
            swing_sign = 1.0 if cross >= 0.0 else -1.0

            if state == "open":
                applied[name] = "open"
                continue

            angle = float(rng.uniform(0.55, 0.90) if state == "half_open" else rng.uniform(1.42, 1.56))
            delta_yaw = swing_sign * angle
            nx, ny = _rotate_xy_about(pos[0], pos[1], hx, hy, delta_yaw)

            # Never swing a solid door proxy directly onto a protected POI or spawn point.
            leaf_r = max(sz[0], sz[1])
            if any(math.hypot(nx - sx, ny - sy) < 0.55 + leaf_r for sx, sy in safe_points_xy):
                applied[name] = "open"
                continue

            old_euler = _parse_vec(leaf.get("euler"), (0.0, 0.0, 0.0))
            new_yaw = (old_euler[2] if len(old_euler) >= 3 else 0.0) + delta_yaw
            leaf.set("pos", f"{nx:.4f} {ny:.4f} {pos[2]:.4f}")
            leaf.set("euler", f"0.0000 0.0000 {new_yaw:.5f}")

            # Rotate paired office door trim geoms (dfr, dfrost, hdl) in lockstep with the leaf.
            prefix = name.split("_dleaf_")[0] if "_dleaf_" in name else ""
            if prefix:
                for comp in geoms[g_idx + 1 : min(len(geoms), g_idx + 4)]:
                    cname = comp.get("name", "")
                    if not cname.startswith(prefix) or not any(
                        t in cname for t in ("_dfr_", "_dfrost_", "_hdl_")
                    ):
                        break
                    cpos = _parse_vec(comp.get("pos"), (0.0, 0.0, 0.0))
                    if len(cpos) >= 3:
                        cnx, cny = _rotate_xy_about(cpos[0], cpos[1], hx, hy, delta_yaw)
                        comp.set("pos", f"{cnx:.4f} {cny:.4f} {cpos[2]:.4f}")
                        if comp.get("type") == "box":
                            comp.set("euler", f"0.0000 0.0000 {new_yaw:.5f}")

            # If visual-only glass leaf swung into the doorway, add a group=4 contype=1 proxy.
            if leaf.get("contype") == "0":
                ET.SubElement(
                    wb,
                    "geom",
                    {
                        "name": f"{name}_col_proxy",
                        "type": "box",
                        "pos": f"{nx:.4f} {ny:.4f} {pos[2]:.4f}",
                        "euler": f"0.0000 0.0000 {new_yaw:.5f}",
                        "size": f"{max(sz[0], 0.025):.4f} {max(sz[1], 0.025):.4f} {sz[2]:.4f}",
                        "material": "mut_glass_proxy",
                        "group": "4",
                        "contype": "1",
                        "conaffinity": "1",
                        "condim": "3",
                    },
                )

            applied[name] = state

        return applied
