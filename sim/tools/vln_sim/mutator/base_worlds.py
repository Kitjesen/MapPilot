"""Built-in and generic base world loaders for the VLN SceneMutator."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from sim.tools.vln_sim.contracts import BaseWorldSpec, SemanticObject, read_json

BUILTIN_WORLDS: tuple[str, ...] = ("office_floor_3000m2", "factory_park_hf")

_OFFICE_CORRIDORS = frozenset(
    {"south_boulevard", "north_boulevard", "west_avenue", "east_avenue"}
)
_FACTORY_SURFACE_CLASSES = frozenset(
    {"road", "parking_area", "container_yard", "gravel_test_area"}
)
_FACTORY_NON_SEARCHABLE = frozenset(
    {
        "road",
        "parking_area",
        "container_yard",
        "gravel_test_area",
        "boundary_fence",
        "lane_marking",
        "lane_marker",
        "pedestrian_crossing",
        "parking_space",
        "drainage_ditch",
        "drainage_grate",
        "semantic_checkpoint",
        "curb",
        "speed_bump",
    }
)
_FACTORY_LABEL_ZH: dict[str, str] = {
    "main_factory_building": "主厂房",
    "warehouse_building": "仓库",
    "office_building": "办公楼",
    "guardhouse": "门岗亭",
    "shipping_container": "集装箱",
    "storage_tank": "储罐",
    "containment_bund": "罐区围堰",
    "loading_dock": "装卸平台",
    "loading_ramp": "装卸坡道",
    "gate": "大门",
    "gate_post": "门柱",
    "gate_canopy": "门棚",
    "traffic_cone": "交通锥",
    "jersey_barrier": "水马护栏",
    "pallet_stack": "托盘堆",
    "industrial_drum": "工业油桶",
    "equipment_cabinet": "设备柜",
    "fire_cabinet": "消防柜",
    "safety_bollard": "安全防撞柱",
    "safety_sign": "安全警示牌",
    "streetlight": "路灯",
    "parking_stop": "车位挡轮杆",
    "pipe_rack": "管架",
}
_OFFICE_DEFAULT_SIZES: dict[str, tuple[float, float, float]] = {
    "fire_extinguisher": (0.24, 0.24, 0.62),
    "parcel_box": (0.48, 0.38, 0.36),
    "plastic_crate": (0.54, 0.38, 0.32),
    "wet_floor_sign": (0.34, 0.32, 0.62),
    "hand_truck": (0.52, 0.48, 1.15),
    "tool_cart": (0.76, 0.44, 0.84),
    "storage_cart": (0.82, 0.46, 0.88),
    "coffee_cart": (0.86, 0.52, 0.92),
    "chalkboard": (0.52, 0.44, 1.10),
    "tool_chest": (0.64, 0.46, 0.92),
}


@dataclass(frozen=True)
class SpawnZone:
    """Walkable rectangular region in (x_min, x_max, y_min, y_max) coordinates."""

    zone_id: str
    bounds_xy: tuple[float, float, float, float]
    floor_z_m: float = 0.0
    micro_terrain_ok: bool = True
    label_zh: str = ""

    @property
    def width_x(self) -> float:
        return self.bounds_xy[1] - self.bounds_xy[0]

    @property
    def width_y(self) -> float:
        return self.bounds_xy[3] - self.bounds_xy[2]

    @property
    def area(self) -> float:
        return max(0.0, self.width_x) * max(0.0, self.width_y)


@dataclass(frozen=True)
class LoadedBaseWorld:
    spec: BaseWorldSpec
    objects: tuple[SemanticObject, ...]
    spawnable_zones: tuple[SpawnZone, ...]
    safe_points_xy: tuple[tuple[float, float], ...]
    default_spawn_xyz: tuple[float, float, float]
    pois: dict[str, tuple[float, float, float]]


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[4]


def list_base_worlds() -> tuple[str, ...]:
    return BUILTIN_WORLDS


def _parse_floats(raw: str | None, default: tuple[float, ...]) -> tuple[float, ...]:
    if not raw:
        return default
    return tuple(float(tok) for tok in raw.split())


def _yaw_from_geom(elem: ET.Element) -> float:
    euler = elem.get("euler")
    if euler:
        vals = _parse_floats(euler, (0.0, 0.0, 0.0))
        return vals[2] if len(vals) >= 3 else 0.0
    quat = elem.get("quat")
    if quat:
        w, x, y, z = _parse_floats(quat, (1.0, 0.0, 0.0, 0.0))[:4]
        return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return 0.0


def extract_solid_footprints_xy(
    worldbody: ET.Element,
    *,
    floor_z_m: float = 0.0,
) -> list[tuple[float, float, float, float]]:
    """Extract axis-aligned XY footprints of solid static collision obstacles."""
    footprints: list[tuple[float, float, float, float]] = []

    def _visit(parent: ET.Element, ox: float, oy: float, oz: float, oyaw: float) -> None:
        cyaw, syaw = math.cos(oyaw), math.sin(oyaw)
        for child in parent:
            if child.tag == "body":
                name = child.get("name", "")
                if child.get("mocap") == "true" or "robot" in name.lower():
                    continue
                if child.find("freejoint") is not None or child.find("joint") is not None:
                    continue
                bx, by, bz = _parse_floats(child.get("pos"), (0.0, 0.0, 0.0))[:3]
                wx = ox + cyaw * bx - syaw * by
                wy = oy + syaw * bx + cyaw * by
                wz = oz + bz
                _visit(child, wx, wy, wz, oyaw + _yaw_from_geom(child))
                continue

            if child.tag != "geom":
                continue
            if child.get("contype") == "0":
                continue
            gtype = child.get("type", "sphere")
            if gtype in ("plane", "hfield", "mesh"):
                continue

            px, py, pz = _parse_floats(child.get("pos"), (0.0, 0.0, 0.0))[:3]
            wx = ox + cyaw * px - syaw * py
            wy = oy + syaw * px + cyaw * py
            wz = oz + pz
            gyaw = oyaw + _yaw_from_geom(child)
            size = _parse_floats(child.get("size"), ())

            if gtype == "box" and len(size) >= 3:
                sx, sy, sz = size[0], size[1], size[2]
                z_min, z_max = wz - sz, wz + sz
                # Ignore ground slabs, road plates, raised floor slabs, and overhead lintels.
                if z_max <= floor_z_m + 0.08 or z_min >= 1.80:
                    continue
                if max(sx, sy) > 4.0 and z_max <= floor_z_m + 0.16:
                    continue
                c, s = abs(math.cos(gyaw)), abs(math.sin(gyaw))
                hx = c * sx + s * sy
                hy = s * sx + c * sy
                footprints.append((wx - hx, wy - hy, wx + hx, wy + hy))
            elif gtype == "cylinder" and len(size) >= 2:
                r, hz = size[0], size[1]
                z_min, z_max = wz - hz, wz + hz
                if z_max <= floor_z_m + 0.08 or z_min >= 1.80:
                    continue
                footprints.append((wx - r, wy - r, wx + r, wy + r))
            elif gtype == "sphere" and len(size) >= 1:
                r = size[0]
                if wz + r <= floor_z_m + 0.08 or wz - r >= 1.80:
                    continue
                footprints.append((wx - r, wy - r, wx + r, wy + r))
            elif gtype == "capsule" and len(size) >= 1:
                r = size[0]
                fromto = child.get("fromto")
                if fromto:
                    vals = _parse_floats(fromto, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
                    if len(vals) >= 6:
                        x0, y0, z0, x1, y1, z1 = vals[:6]
                        if max(z0, z1) + oz + r <= floor_z_m + 0.08:
                            continue
                        if min(z0, z1) + oz - r >= 1.80:
                            continue
                        wx0 = ox + cyaw * x0 - syaw * y0
                        wy0 = oy + syaw * x0 + cyaw * y0
                        wx1 = ox + cyaw * x1 - syaw * y1
                        wy1 = oy + syaw * x1 + cyaw * y1
                        footprints.append(
                            (min(wx0, wx1) - r, min(wy0, wy1) - r, max(wx0, wx1) + r, max(wy0, wy1) + r)
                        )
                elif len(size) >= 2:
                    hz = size[1]
                    if wz + hz + r <= floor_z_m + 0.08 or wz - hz - r >= 1.80:
                        continue
                    footprints.append((wx - r, wy - r, wx + r, wy + r))

    _visit(worldbody, 0.0, 0.0, 0.0, 0.0)
    return footprints


def _inset_zone(
    zone_id: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    margin: float,
    *,
    floor_z_m: float,
    micro_terrain_ok: bool,
    label_zh: str = "",
) -> SpawnZone | None:
    ix0, ix1 = x0 + margin, x1 - margin
    iy0, iy1 = y0 + margin, y1 - margin
    if ix1 - ix0 < 1.2 or iy1 - iy0 < 1.2:
        return None
    return SpawnZone(
        zone_id=zone_id,
        bounds_xy=(ix0, ix1, iy0, iy1),
        floor_z_m=floor_z_m,
        micro_terrain_ok=micro_terrain_ok,
        label_zh=label_zh,
    )


def _load_office_world(spec: BaseWorldSpec) -> LoadedBaseWorld:
    meta_path = Path(spec.semantic_entities_path) if spec.semantic_entities_path else None
    meta: dict[str, Any] = read_json(meta_path) if meta_path and meta_path.is_file() else {}

    raw_start = meta.get("default_start", [4.0, 4.5, 0.48])
    default_spawn = (float(raw_start[0]), float(raw_start[1]), float(raw_start[2]))

    pois: dict[str, tuple[float, float, float]] = {}
    safe_pts: list[tuple[float, float]] = [(default_spawn[0], default_spawn[1])]
    for pid, pdata in meta.get("pois", {}).items():
        xyz = pdata.get("xyz", [0.0, 0.0, 0.0])
        pt = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        pois[str(pid)] = pt
        safe_pts.append((pt[0], pt[1]))

    zones: list[SpawnZone] = []
    for rid, rdata in meta.get("rooms", {}).items():
        # layout_metadata.json stores room bounds as [x0, y0, x1, y1].
        b = rdata.get("bounds_xy", [])
        if len(b) != 4:
            continue
        x0, y0, x1, y1 = float(b[0]), float(b[1]), float(b[2]), float(b[3])
        is_corr = rid in _OFFICE_CORRIDORS
        z = _inset_zone(
            rid,
            x0,
            x1,
            y0,
            y1,
            0.35 if is_corr else 0.45,
            floor_z_m=float(rdata.get("floor_z", spec.floor_z_m)),
            micro_terrain_ok=is_corr,
            label_zh=str(rdata.get("label_zh", rid)),
        )
        if z is not None:
            zones.append(z)

    if not zones:
        b = spec.bounds_xy
        z = _inset_zone("main", b[0], b[1], b[2], b[3], 1.0, floor_z_m=spec.floor_z_m, micro_terrain_ok=True)
        if z is not None:
            zones.append(z)

    objects: list[SemanticObject] = []
    for item in meta.get("searchable_objects", []):
        cat = str(item.get("category", "object"))
        xyz = item.get("xyz", [0.0, 0.0, 0.0])
        sz = _OFFICE_DEFAULT_SIZES.get(cat, (0.32, 0.32, 0.32))
        objects.append(
            SemanticObject(
                id=str(item["id"]),
                semantic_class=cat,
                label_zh=str(item.get("label_zh", cat)),
                position_m=(float(xyz[0]), float(xyz[1]), float(xyz[2])),
                size_m=sz,
                yaw_rad=0.0,
                collision=False,
                searchable=True,
            )
        )

    return LoadedBaseWorld(
        spec=spec,
        objects=tuple(objects),
        spawnable_zones=tuple(zones),
        safe_points_xy=tuple(safe_pts),
        default_spawn_xyz=default_spawn,
        pois=pois,
    )


def _load_factory_world(spec: BaseWorldSpec) -> LoadedBaseWorld:
    sem_path = Path(spec.semantic_entities_path) if spec.semantic_entities_path else None
    sem: dict[str, Any] = read_json(sem_path) if sem_path and sem_path.is_file() else {}

    pois: dict[str, tuple[float, float, float]] = {}
    safe_pts: list[tuple[float, float]] = []
    for cp in sem.get("checkpoints", []):
        pos = cp.get("position_m", [0.0, 0.0, 0.0])
        pt = (float(pos[0]), float(pos[1]), float(pos[2]))
        pois[str(cp["id"])] = pt
        safe_pts.append((pt[0], pt[1]))

    gate = pois.get("checkpoint_gate", (0.0, -76.0, 0.0))
    default_spawn = (gate[0], gate[1], max(gate[2], spec.floor_z_m) + 0.48)
    if (default_spawn[0], default_spawn[1]) not in safe_pts:
        safe_pts.append((default_spawn[0], default_spawn[1]))

    zones: list[SpawnZone] = []
    objects: list[SemanticObject] = []
    for ent in sem.get("entities", []):
        eid = str(ent.get("id", ""))
        cls = str(ent.get("semantic_class", "object"))
        pos = ent.get("position_m")
        if not eid or not pos or len(pos) < 3:
            continue
        px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])

        if ent.get("shape") == "cylinder":
            r = float(ent.get("radius_m", 0.25))
            hh = float(ent.get("half_height_m", 0.35))
            sz = (max(2.0 * r, 0.05), max(2.0 * r, 0.05), max(2.0 * hh, 0.05))
        else:
            raw_sz = ent.get("size_m")
            if not raw_sz or len(raw_sz) < 3:
                continue
            sz = (
                max(float(raw_sz[0]), 0.05),
                max(float(raw_sz[1]), 0.05),
                max(float(raw_sz[2]), 0.02),
            )

        if cls in _FACTORY_SURFACE_CLASSES:
            top_z = pz + 0.5 * sz[2]
            margin = 0.65 if cls == "road" else 0.90
            z = _inset_zone(
                eid,
                px - 0.5 * sz[0],
                px + 0.5 * sz[0],
                py - 0.5 * sz[1],
                py + 0.5 * sz[1],
                margin,
                floor_z_m=top_z,
                micro_terrain_ok=(cls == "road"),
                label_zh=cls,
            )
            if z is not None:
                zones.append(z)
            continue

        objects.append(
            SemanticObject(
                id=eid,
                semantic_class=cls,
                label_zh=_FACTORY_LABEL_ZH.get(cls, cls),
                position_m=(px, py, pz),
                size_m=sz,
                yaw_rad=math.radians(float(ent.get("yaw_deg", 0.0))),
                collision=bool(ent.get("collision", True)),
                searchable=cls not in _FACTORY_NON_SEARCHABLE,
            )
        )

    if not zones:
        b = spec.bounds_xy
        z = _inset_zone("main", b[0], b[1], b[2], b[3], 2.0, floor_z_m=spec.floor_z_m, micro_terrain_ok=True)
        if z is not None:
            zones.append(z)

    return LoadedBaseWorld(
        spec=spec,
        objects=tuple(objects),
        spawnable_zones=tuple(zones),
        safe_points_xy=tuple(safe_pts),
        default_spawn_xyz=default_spawn,
        pois=pois,
    )


def _load_generic_world(spec: BaseWorldSpec) -> LoadedBaseWorld:
    mjcf = Path(spec.mjcf_path)
    if not mjcf.is_file():
        raise FileNotFoundError(f"MJCF file not found: {mjcf}")

    objects: list[SemanticObject] = []
    pois: dict[str, tuple[float, float, float]] = {}
    safe_pts: list[tuple[float, float]] = []

    if spec.semantic_entities_path and Path(spec.semantic_entities_path).is_file():
        data = read_json(Path(spec.semantic_entities_path))
        for raw_obj in data.get("objects", ()):
            objects.append(SemanticObject.from_dict(raw_obj))
        for pid, pval in data.get("pois", {}).items():
            if isinstance(pval, dict) and "xyz" in pval:
                xyz = pval["xyz"]
            elif isinstance(pval, (list, tuple)) and len(pval) >= 3:
                xyz = pval
            else:
                continue
            pt = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
            pois[str(pid)] = pt
            safe_pts.append((pt[0], pt[1]))

    b = spec.bounds_xy
    cx, cy = 0.5 * (b[0] + b[1]), 0.5 * (b[2] + b[3])
    default_spawn = (cx, cy, spec.floor_z_m + 0.48)
    root = ET.parse(mjcf).getroot()
    wb = root.find("worldbody")
    if wb is not None:
        for body in wb.findall("body"):
            if "robot" in body.get("name", "").lower():
                pos = _parse_floats(body.get("pos"), default_spawn)
                if len(pos) >= 3:
                    default_spawn = (pos[0], pos[1], pos[2])
                break
    safe_pts.append((default_spawn[0], default_spawn[1]))

    margin = max(spec.spawn_margin_m, 0.5)
    zone = _inset_zone(
        "world_free",
        b[0],
        b[1],
        b[2],
        b[3],
        margin,
        floor_z_m=spec.floor_z_m,
        micro_terrain_ok=True,
    )
    zones = (zone,) if zone is not None else (
        SpawnZone("world_free", b, floor_z_m=spec.floor_z_m, micro_terrain_ok=True),
    )
    return LoadedBaseWorld(
        spec=spec,
        objects=tuple(objects),
        spawnable_zones=zones,
        safe_points_xy=tuple(safe_pts),
        default_spawn_xyz=default_spawn,
        pois=pois,
    )


def _builtin_spec(world_id: str) -> BaseWorldSpec:
    root = _repo_root()
    if world_id == "office_floor_3000m2":
        pkg = root / "sim/packages/worlds/office_floor_3000m2"
        return BaseWorldSpec(
            world_id="office_floor_3000m2",
            mjcf_path=(pkg / "physics/office_floor_3000m2.xml").as_posix(),
            semantic_entities_path=(pkg / "layout_metadata.json").as_posix(),
            bounds_xy=(0.0, 60.0, 0.0, 50.0),
            floor_z_m=0.0,
            spawn_margin_m=0.70,
            kind="indoor",
        )
    if world_id == "factory_park_hf":
        pkg = root / "sim/packages/worlds/factory_park_hf"
        return BaseWorldSpec(
            world_id="factory_park_hf",
            mjcf_path=(pkg / "physics/factory_park_hf.xml").as_posix(),
            semantic_entities_path=(pkg / "generated/semantic-entities.json").as_posix(),
            bounds_xy=(-108.0, 108.0, -88.0, 88.0),
            floor_z_m=0.05,
            spawn_margin_m=0.70,
            kind="outdoor",
        )
    raise ValueError(f"unknown built-in world: {world_id!r} (expected one of {BUILTIN_WORLDS})")


def load_base_world(world_or_spec: str | BaseWorldSpec | LoadedBaseWorld) -> LoadedBaseWorld:
    """Load a built-in world by id or any generic MJCF via BaseWorldSpec."""
    if isinstance(world_or_spec, LoadedBaseWorld):
        return world_or_spec
    spec = _builtin_spec(world_or_spec) if isinstance(world_or_spec, str) else world_or_spec
    if not Path(spec.mjcf_path).is_file():
        raise FileNotFoundError(f"base world MJCF not found: {spec.mjcf_path}")
    if spec.world_id == "office_floor_3000m2":
        return _load_office_world(spec)
    if spec.world_id == "factory_park_hf":
        return _load_factory_world(spec)
    return _load_generic_world(spec)
