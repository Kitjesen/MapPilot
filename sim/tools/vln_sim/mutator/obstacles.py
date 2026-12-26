"""Obstacle catalog, Poisson placement, adversarial blockers, and mocap crowd actors."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Sequence

import numpy as np
from sim.tools.vln_sim.contracts import SemanticObject
from sim.tools.vln_sim.mutator.base_worlds import SpawnZone


@dataclass(frozen=True)
class ObstacleTemplate:
    semantic_class: str
    label_zh: str
    shape: str  # "box" or "cylinder"
    size_m: tuple[float, float, float]  # (sx, sy, sz) full dimensions


OBSTACLE_CATALOG: dict[str, ObstacleTemplate] = {
    "parcel_box": ObstacleTemplate("parcel_box", "快递纸箱", "box", (0.56, 0.42, 0.44)),
    "crate_stack": ObstacleTemplate("crate_stack", "堆叠周转箱", "box", (0.64, 0.46, 0.68)),
    "traffic_cone": ObstacleTemplate("traffic_cone", "交通警示锥", "cylinder", (0.40, 0.40, 0.70)),
    "jersey_barrier": ObstacleTemplate("jersey_barrier", "水马护栏", "box", (1.40, 0.48, 0.80)),
    "wet_floor_sign": ObstacleTemplate("wet_floor_sign", "小心地滑牌", "box", (0.38, 0.34, 0.64)),
    "rolling_cart": ObstacleTemplate("rolling_cart", "移动物料车", "box", (0.86, 0.50, 0.86)),
    "potted_barrel": ObstacleTemplate("potted_barrel", "桶装绿植", "cylinder", (0.56, 0.56, 1.04)),
}

_OBSTACLE_MATERIALS: dict[str, dict[str, str]] = {
    "mut_obs_proxy": {"rgba": "0.55 0.55 0.58 0.45", "roughness": "0.80"},
    "mut_obs_cardboard": {"rgba": "0.66 0.50 0.33 1", "roughness": "0.88"},
    "mut_obs_tape": {"rgba": "0.82 0.72 0.52 1", "roughness": "0.52"},
    "mut_obs_label": {"rgba": "0.92 0.92 0.90 1", "roughness": "0.75"},
    "mut_obs_crate_blue": {"rgba": "0.14 0.36 0.64 1", "roughness": "0.55"},
    "mut_obs_crate_grey": {"rgba": "0.42 0.45 0.49 1", "roughness": "0.60"},
    "mut_obs_orange": {"rgba": "0.92 0.34 0.06 1", "roughness": "0.42"},
    "mut_obs_white_refl": {"rgba": "0.94 0.95 0.96 1", "roughness": "0.24", "metallic": "0.12"},
    "mut_obs_rubber": {"rgba": "0.14 0.14 0.15 1", "roughness": "0.90"},
    "mut_obs_yellow": {"rgba": "0.94 0.76 0.10 1", "roughness": "0.48"},
    "mut_obs_steel": {"rgba": "0.58 0.61 0.65 1", "roughness": "0.34", "metallic": "0.65"},
    "mut_obs_cart_tray": {"rgba": "0.24 0.28 0.34 1", "roughness": "0.46", "metallic": "0.35"},
    "mut_obs_barrel": {"rgba": "0.56 0.34 0.22 1", "roughness": "0.78"},
    "mut_obs_foliage": {"rgba": "0.20 0.44 0.22 1", "roughness": "0.86"},
    "mut_obs_soil": {"rgba": "0.18 0.14 0.11 1", "roughness": "0.96"},
    "mut_obs_danger_red": {"rgba": "0.82 0.14 0.12 1", "roughness": "0.45"},
}

_PED_SHIRT_PALETTE: tuple[tuple[str, str], ...] = (
    ("mut_ped_shirt_0", "0.22 0.42 0.68 1"),
    ("mut_ped_shirt_1", "0.68 0.24 0.22 1"),
    ("mut_ped_shirt_2", "0.24 0.54 0.38 1"),
    ("mut_ped_shirt_3", "0.74 0.56 0.22 1"),
    ("mut_ped_shirt_4", "0.44 0.34 0.60 1"),
    ("mut_ped_shirt_5", "0.28 0.30 0.34 1"),
)


def obstacle_radius_xy(size_m: tuple[float, float, float]) -> float:
    """Conservative XY circumradius for an obstacle of full size (sx, sy, sz)."""
    return 0.5 * math.hypot(size_m[0], size_m[1])


def _ensure_materials(xml_root: ET.Element, specs: dict[str, dict[str, str]]) -> None:
    asset = xml_root.find("asset")
    if asset is None:
        asset = ET.SubElement(xml_root, "asset")
    existing = {m.get("name") for m in asset.findall("material")}
    for name, attrs in specs.items():
        if name not in existing:
            ET.SubElement(asset, "material", {"name": name, **attrs})


def _local_to_world(
    cx: float,
    cy: float,
    floor_z: float,
    yaw: float,
    lx: float,
    ly: float,
    lz: float,
) -> tuple[float, float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return (cx + c * lx - s * ly, cy + s * lx + c * ly, floor_z + lz)


def _add_geom(
    wb: ET.Element,
    name: str,
    gtype: str,
    pos: tuple[float, float, float],
    size: str,
    material: str,
    *,
    yaw: float = 0.0,
    pitch: float = 0.0,
    solid: bool = False,
    group: int | None = None,
) -> None:
    attrs = {
        "name": name,
        "type": gtype,
        "pos": f"{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}",
        "size": size,
        "material": material,
    }
    if abs(yaw) > 1e-4 or abs(pitch) > 1e-4:
        attrs["euler"] = f"0.0000 {pitch:.5f} {yaw:.5f}"
    if solid:
        attrs["contype"] = "1"
        attrs["conaffinity"] = "1"
        attrs["condim"] = "3"
        attrs["group"] = str(4 if group is None else group)
    else:
        attrs["contype"] = "0"
        attrs["conaffinity"] = "0"
        attrs["group"] = str(2 if group is None else group)
    ET.SubElement(wb, "geom", attrs)


def _emit_catalog_obstacle(
    wb: ET.Element,
    obj_id: str,
    tmpl: ObstacleTemplate,
    cx: float,
    cy: float,
    floor_z: float,
    yaw: float,
) -> SemanticObject:
    """Emit a group=4 contype=1 collision proxy plus group=2 visual geoms."""
    sx, sy, sz = tmpl.size_m
    cls = tmpl.semantic_class

    # 1. Clean collision proxy in group=4 (visible to LiDAR/OctoMap, hidden from visual camera).
    if tmpl.shape == "cylinder":
        r = 0.5 * max(sx, sy)
        _add_geom(
            wb,
            f"{obj_id}_col",
            "cylinder",
            (cx, cy, floor_z + 0.5 * sz),
            f"{r:.4f} {0.5 * sz:.4f}",
            "mut_obs_proxy",
            solid=True,
            group=4,
        )
    else:
        _add_geom(
            wb,
            f"{obj_id}_col",
            "box",
            (cx, cy, floor_z + 0.5 * sz),
            f"{0.5 * sx:.4f} {0.5 * sy:.4f} {0.5 * sz:.4f}",
            "mut_obs_proxy",
            yaw=yaw,
            solid=True,
            group=4,
        )

    # 2. Multi-part visual appearance in group=2 contype=0.
    def _p(lx: float, ly: float, lz: float) -> tuple[float, float, float]:
        return _local_to_world(cx, cy, floor_z, yaw, lx, ly, lz)

    if cls == "parcel_box":
        _add_geom(wb, f"{obj_id}_body", "box", _p(0, 0, 0.5 * sz), f"{0.5 * sx:.4f} {0.5 * sy:.4f} {0.5 * sz:.4f}", "mut_obs_cardboard", yaw=yaw)
        _add_geom(wb, f"{obj_id}_tape", "box", _p(0, 0, sz + 0.002), f"{0.5 * sx:.4f} 0.0300 0.0030", "mut_obs_tape", yaw=yaw)
        _add_geom(wb, f"{obj_id}_lbl", "box", _p(0.5 * sx + 0.002, 0.05, 0.62 * sz), "0.0020 0.0800 0.0600", "mut_obs_label", yaw=yaw)
    elif cls == "crate_stack":
        _add_geom(wb, f"{obj_id}_bot", "box", _p(0, 0, 0.175), f"{0.5 * sx:.4f} {0.5 * sy:.4f} 0.1750", "mut_obs_crate_blue", yaw=yaw)
        _add_geom(wb, f"{obj_id}_rim1", "box", _p(0, 0, 0.340), f"{0.51 * sx:.4f} {0.51 * sy:.4f} 0.0180", "mut_obs_crate_grey", yaw=yaw)
        _add_geom(wb, f"{obj_id}_top", "box", _p(0.02, -0.01, 0.515), f"{0.46 * sx:.4f} {0.46 * sy:.4f} 0.1650", "mut_obs_crate_grey", yaw=yaw + 0.08)
    elif cls == "traffic_cone":
        _add_geom(wb, f"{obj_id}_base", "box", _p(0, 0, 0.020), "0.1800 0.1800 0.0200", "mut_obs_rubber", yaw=yaw)
        _add_geom(wb, f"{obj_id}_low", "cylinder", _p(0, 0, 0.160), "0.1350 0.1250", "mut_obs_orange")
        _add_geom(wb, f"{obj_id}_band", "cylinder", _p(0, 0, 0.380), "0.0950 0.0950", "mut_obs_white_refl")
        _add_geom(wb, f"{obj_id}_tip", "cylinder", _p(0, 0, 0.585), "0.0550 0.1150", "mut_obs_orange")
    elif cls == "jersey_barrier":
        _add_geom(wb, f"{obj_id}_base", "box", _p(0, 0, 0.160), f"{0.5 * sx:.4f} {0.5 * sy:.4f} 0.1600", "mut_obs_orange", yaw=yaw)
        _add_geom(wb, f"{obj_id}_mid", "box", _p(0, 0, 0.470), f"{0.49 * sx:.4f} {0.36 * sy:.4f} 0.1600", "mut_obs_white_refl", yaw=yaw)
        _add_geom(wb, f"{obj_id}_top", "box", _p(0, 0, 0.710), f"{0.48 * sx:.4f} {0.26 * sy:.4f} 0.0900", "mut_obs_orange", yaw=yaw)
    elif cls == "wet_floor_sign":
        _add_geom(wb, f"{obj_id}_a1", "box", _p(0.075, 0, 0.310), "0.0120 0.1500 0.3200", "mut_obs_yellow", yaw=yaw, pitch=-0.24)
        _add_geom(wb, f"{obj_id}_a2", "box", _p(-0.075, 0, 0.310), "0.0120 0.1500 0.3200", "mut_obs_yellow", yaw=yaw, pitch=0.24)
        _add_geom(wb, f"{obj_id}_warn", "box", _p(0.095, 0, 0.350), "0.0080 0.0650 0.0650", "mut_obs_danger_red", yaw=yaw, pitch=-0.24)
    elif cls == "rolling_cart":
        for wi, (wx, wy) in enumerate(((-0.34, -0.19), (0.34, -0.19), (-0.34, 0.19), (0.34, 0.19))):
            _add_geom(wb, f"{obj_id}_whl_{wi}", "cylinder", _p(wx, wy, 0.050), "0.0500 0.0250", "mut_obs_rubber")
            _add_geom(wb, f"{obj_id}_post_{wi}", "cylinder", _p(wx, wy, 0.450), "0.0160 0.3800", "mut_obs_steel")
        _add_geom(wb, f"{obj_id}_tray0", "box", _p(0, 0, 0.160), f"{0.46 * sx:.4f} {0.46 * sy:.4f} 0.0220", "mut_obs_cart_tray", yaw=yaw)
        _add_geom(wb, f"{obj_id}_tray1", "box", _p(0, 0, 0.740), f"{0.46 * sx:.4f} {0.46 * sy:.4f} 0.0220", "mut_obs_cart_tray", yaw=yaw)
        _add_geom(wb, f"{obj_id}_hdl", "box", _p(0.41, 0, 0.840), "0.0180 0.2100 0.0180", "mut_obs_steel", yaw=yaw)
    else:  # potted_barrel
        _add_geom(wb, f"{obj_id}_pot", "cylinder", _p(0, 0, 0.280), "0.2500 0.2800", "mut_obs_barrel")
        _add_geom(wb, f"{obj_id}_soil", "cylinder", _p(0, 0, 0.545), "0.2300 0.0200", "mut_obs_soil")
        _add_geom(wb, f"{obj_id}_leaf0", "sphere", _p(0, 0, 0.780), "0.2400", "mut_obs_foliage")
        _add_geom(wb, f"{obj_id}_leaf1", "sphere", _p(0.06, -0.04, 0.920), "0.1600", "mut_obs_foliage")

    return SemanticObject(
        id=obj_id,
        semantic_class=cls,
        label_zh=tmpl.label_zh,
        position_m=(cx, cy, floor_z + 0.5 * sz),
        size_m=tmpl.size_m,
        yaw_rad=yaw,
        collision=True,
        searchable=True,
    )


def inject_adversarial_blockers(
    xml_root: ET.Element,
    block_poses_xyzyaw: Sequence[tuple[float, float, float, float]],
    *,
    prefix: str = "mut_adv_block",
) -> tuple[list[SemanticObject], list[tuple[float, float]]]:
    """Place barrier+cone clusters (~1.6-1.7 m wide) perpendicular to route tangent."""
    wb = xml_root.find("worldbody")
    if wb is None or not block_poses_xyzyaw:
        return [], []
    _ensure_materials(xml_root, _OBSTACLE_MATERIALS)

    objects: list[SemanticObject] = []
    centers_xy: list[tuple[float, float]] = []

    for idx, pose in enumerate(block_poses_xyzyaw):
        bx, by, bz, route_yaw = (float(pose[0]), float(pose[1]), float(pose[2]), float(pose[3]))
        # Perpendicular to route tangent: barrier long axis aligns along local +Y of route_yaw.
        perp_yaw = route_yaw + 0.5 * math.pi
        bid = f"{prefix}_{idx:02d}"

        # Center barrier (1.06 m perpendicular x 0.42 m along route x 0.80 m tall).
        bar_tmpl = ObstacleTemplate("jersey_barrier", "施工路障", "box", (1.06, 0.42, 0.80))
        _emit_catalog_obstacle(wb, f"{bid}_bar", bar_tmpl, bx, by, bz, perp_yaw)

        # Flanking cones at +-0.66 m perpendicular -> total cluster width ~1.72 m.
        cone_tmpl = OBSTACLE_CATALOG["traffic_cone"]
        lat_x, lat_y = -math.sin(route_yaw), math.cos(route_yaw)
        for side_tag, sign in (("l", -1.0), ("r", 1.0)):
            cx = bx + sign * 0.66 * lat_x
            cy = by + sign * 0.66 * lat_y
            _emit_catalog_obstacle(wb, f"{bid}_cone_{side_tag}", cone_tmpl, cx, cy, bz, route_yaw)

        # High-visibility warning plank bridging the cluster visually.
        _add_geom(
            wb,
            f"{bid}_plank",
            "box",
            (bx, by, bz + 0.62),
            "0.7800 0.0300 0.0750",
            "mut_obs_yellow",
            yaw=perp_yaw,
            solid=False,
            group=2,
        )

        objects.append(
            SemanticObject(
                id=bid,
                semantic_class="adversarial_barrier",
                label_zh="施工路障",
                position_m=(bx, by, bz + 0.40),
                size_m=(0.44, 1.72, 0.80),
                yaw_rad=route_yaw,
                collision=True,
                searchable=True,
            )
        )
        centers_xy.append((bx, by))

    return objects, centers_xy


def inject_crowd_actors(
    xml_root: ET.Element,
    actor_names: Sequence[str],
    *,
    spawnable_zones: Sequence[SpawnZone] = (),
    existing_footprints: Sequence[tuple[float, float, float, float]] = (),
    safe_points_xy: Sequence[tuple[float, float]] = (),
    floor_z_m: float = 0.0,
    rng: np.random.Generator | None = None,
) -> dict[str, tuple[float, float, float]]:
    """Inject mocap pedestrian bodies (<body name=... mocap='true'>) for CrowdSchedule."""
    wb = xml_root.find("worldbody")
    if wb is None or not actor_names:
        return {}

    gen = rng if rng is not None else np.random.default_rng(0)
    ped_mats: dict[str, dict[str, str]] = {
        "mut_ped_skin": {"rgba": "0.84 0.68 0.56 1", "roughness": "0.78"},
        "mut_ped_pants": {"rgba": "0.18 0.21 0.28 1", "roughness": "0.86"},
    }
    for mname, rgba in _PED_SHIRT_PALETTE:
        ped_mats[mname] = {"rgba": rgba, "roughness": "0.80"}
    _ensure_materials(xml_root, ped_mats)

    existing_bodies = {b.get("name") for b in wb.findall("body")}
    placed: dict[str, tuple[float, float, float]] = {}
    placed_xy: list[tuple[float, float]] = []

    zones = [z for z in spawnable_zones if z.area >= 4.0]
    weights = np.array([z.area for z in zones], dtype=np.float64) if zones else None
    if weights is not None:
        weights /= weights.sum()

    for idx, actor_name in enumerate(actor_names):
        if actor_name in existing_bodies:
            continue
        px, py, pz = (float(idx) * 1.5, 0.0, floor_z_m)
        if zones and weights is not None:
            for _ in range(120):
                zone = zones[int(gen.choice(len(zones), p=weights))]
                x0, x1, y0, y1 = zone.bounds_xy
                if x1 - x0 <= 0.9 or y1 - y0 <= 0.9:
                    continue
                cand_x = float(gen.uniform(x0 + 0.45, x1 - 0.45))
                cand_y = float(gen.uniform(y0 + 0.45, y1 - 0.45))
                if any(math.hypot(cand_x - sx, cand_y - sy) < 1.2 for sx, sy in safe_points_xy):
                    continue
                if any(math.hypot(cand_x - ox, cand_y - oy) < 1.2 for ox, oy in placed_xy):
                    continue
                if not _aabb_clear(cand_x - 0.35, cand_y - 0.35, cand_x + 0.35, cand_y + 0.35, existing_footprints, 0.35):
                    continue
                px, py, pz = cand_x, cand_y, zone.floor_z_m
                break

        shirt_mat = _PED_SHIRT_PALETTE[idx % len(_PED_SHIRT_PALETTE)][0]
        body = ET.SubElement(
            wb,
            "body",
            {"name": actor_name, "mocap": "true", "pos": f"{px:.4f} {py:.4f} {pz:.4f}"},
        )
        # Keep contype=0 so static OctoMap builders never freeze moving actors as walls.
        ET.SubElement(
            body,
            "geom",
            {
                "name": f"{actor_name}_leg_l",
                "type": "capsule",
                "fromto": "0.0000 -0.0950 0.0800 0.0000 -0.0950 0.8200",
                "size": "0.0750",
                "material": "mut_ped_pants",
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "name": f"{actor_name}_leg_r",
                "type": "capsule",
                "fromto": "0.0000 0.0950 0.0800 0.0000 0.0950 0.8200",
                "size": "0.0750",
                "material": "mut_ped_pants",
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "name": f"{actor_name}_torso",
                "type": "capsule",
                "fromto": "0.0000 0.0000 0.8800 0.0000 0.0000 1.4000",
                "size": "0.1850",
                "material": shirt_mat,
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            },
        )
        ET.SubElement(
            body,
            "geom",
            {
                "name": f"{actor_name}_head",
                "type": "sphere",
                "pos": "0.0000 0.0000 1.6000",
                "size": "0.1150",
                "material": "mut_ped_skin",
                "group": "2",
                "contype": "0",
                "conaffinity": "0",
            },
        )
        placed[actor_name] = (px, py, pz)
        placed_xy.append((px, py))

    return placed


def _aabb_clear(
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    footprints: Sequence[tuple[float, float, float, float]],
    margin: float,
) -> bool:
    for fx0, fy0, fx1, fy1 in footprints:
        if x1 + margin > fx0 and x0 - margin < fx1 and y1 + margin > fy0 and y0 - margin < fy1:
            return False
    return True


def pick_auto_adversarial_block(
    spawnable_zones: Sequence[SpawnZone],
    existing_footprints: Sequence[tuple[float, float, float, float]],
    safe_points_xy: Sequence[tuple[float, float]],
    rng: np.random.Generator,
) -> tuple[float, float, float, float] | None:
    """Pick one deterministic corridor/road choke point away from POIs/spawns."""
    corridors = [z for z in spawnable_zones if z.micro_terrain_ok and min(z.width_x, z.width_y) >= 2.4]
    if not corridors:
        corridors = [z for z in spawnable_zones if min(z.width_x, z.width_y) >= 2.4]
    if not corridors:
        return None
    weights = np.array([z.area for z in corridors], dtype=np.float64)
    weights /= weights.sum()

    for _ in range(120):
        zone = corridors[int(rng.choice(len(corridors), p=weights))]
        x0, x1, y0, y1 = zone.bounds_xy
        along_x = zone.width_x >= zone.width_y
        yaw = 0.0 if along_x else 0.5 * math.pi
        margin_x = 1.1 if along_x else 1.0
        margin_y = 1.0 if along_x else 1.1
        if (x1 - x0) <= 2.0 * margin_x or (y1 - y0) <= 2.0 * margin_y:
            continue
        cx = float(rng.uniform(x0 + margin_x, x1 - margin_x))
        cy = float(rng.uniform(y0 + margin_y, y1 - margin_y))
        if any(math.hypot(cx - sx, cy - sy) < 2.2 for sx, sy in safe_points_xy):
            continue
        if not _aabb_clear(cx - 0.95, cy - 0.95, cx + 0.95, cy + 0.95, existing_footprints, 0.35):
            continue
        return (cx, cy, zone.floor_z_m, yaw)
    return None


class ObstacleMutator:
    """Poisson-style obstacle injector enforcing strict clearance from solids and POIs."""

    def place_random_obstacles(
        self,
        xml_root: ET.Element,
        *,
        obstacle_count: int,
        spawnable_zones: Sequence[SpawnZone],
        existing_footprints: Sequence[tuple[float, float, float, float]],
        safe_points_xy: Sequence[tuple[float, float]],
        clearance_m: float = 0.70,
        world_kind: str = "indoor",
        rng: np.random.Generator | None = None,
    ) -> list[SemanticObject]:
        wb = xml_root.find("worldbody")
        if wb is None or obstacle_count <= 0 or not spawnable_zones:
            return []

        gen = rng if rng is not None else np.random.default_rng(0)
        _ensure_materials(xml_root, _OBSTACLE_MATERIALS)
        min_clear = max(0.70, float(clearance_m))

        zones = [z for z in spawnable_zones if z.area >= 2.0]
        if not zones:
            return []
        zone_weights = np.array([z.area for z in zones], dtype=np.float64)
        zone_weights /= zone_weights.sum()

        if world_kind == "indoor":
            cls_pool = (
                "parcel_box",
                "crate_stack",
                "wet_floor_sign",
                "rolling_cart",
                "potted_barrel",
                "traffic_cone",
                "jersey_barrier",
            )
            cls_weights = np.array([0.20, 0.18, 0.16, 0.14, 0.14, 0.12, 0.06], dtype=np.float64)
        else:
            cls_pool = (
                "traffic_cone",
                "jersey_barrier",
                "crate_stack",
                "parcel_box",
                "rolling_cart",
                "potted_barrel",
                "wet_floor_sign",
            )
            cls_weights = np.array([0.22, 0.22, 0.18, 0.12, 0.10, 0.10, 0.06], dtype=np.float64)

        placed_objs: list[SemanticObject] = []
        placed_circles: list[tuple[float, float, float]] = []

        for idx in range(obstacle_count):
            cls_name = str(cls_pool[int(gen.choice(len(cls_pool), p=cls_weights))])
            tmpl = OBSTACLE_CATALOG[cls_name]
            r_obs = obstacle_radius_xy(tmpl.size_m)
            # Poisson disk minimum separation prevents pairwise overlap and preserves walk-around gaps.
            pair_gap = max(min_clear, 0.80)

            for _ in range(220):
                zone = zones[int(gen.choice(len(zones), p=zone_weights))]
                x0, x1, y0, y1 = zone.bounds_xy
                pad = r_obs + 0.12
                if (x1 - x0) <= 2.0 * pad or (y1 - y0) <= 2.0 * pad:
                    continue
                cx = float(gen.uniform(x0 + pad, x1 - pad))
                cy = float(gen.uniform(y0 + pad, y1 - pad))

                if any(math.hypot(cx - sx, cy - sy) < min_clear + r_obs for sx, sy in safe_points_xy):
                    continue
                if any(math.hypot(cx - ox, cy - oy) < r_obs + orad + pair_gap for ox, oy, orad in placed_circles):
                    continue
                if not _aabb_clear(cx - r_obs, cy - r_obs, cx + r_obs, cy + r_obs, existing_footprints, min_clear):
                    continue

                yaw = float(gen.uniform(-math.pi, math.pi))
                obj = _emit_catalog_obstacle(
                    wb,
                    f"mut_obs_{idx:03d}_{cls_name}",
                    tmpl,
                    cx,
                    cy,
                    zone.floor_z_m,
                    yaw,
                )
                placed_objs.append(obj)
                placed_circles.append((cx, cy, r_obs))
                break

        return placed_objs
