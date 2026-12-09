"""Single-source-of-truth 3.0.0 campus layout specs and collision validator."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

INTERIOR_FLOOR_Z = 0.005
INTERIOR_MAT_Z = 0.009
EXTERIOR_PAVING_Z = 0.020
EXTERIOR_GROUND_Z = 0.000
GAZEBO_DECK_TOP_Z = 0.024

_IGNORED_BASE_KEYWORDS = (
    "floor",
    "slab",
    "road",
    "paving",
    "roof",
    "upper",
    "lamp",
    "tray",
    "site_land",
    "curb",
    "drain",
)


@dataclass(frozen=True)
class SolidSpec:
    """Single MuJoCo group-4 collision primitive (box, cylinder, or capsule)."""

    name: str
    kind: str  # "box" | "cylinder" | "capsule"
    pos: tuple[float, float, float]
    size: tuple[float, ...]
    euler: tuple[float, float, float] = (0.0, 0.0, 0.0)
    is_floor_pad: bool = False

    def aabb(self) -> tuple[float, float, float, float, float, float]:
        px, py, pz = self.pos
        if self.kind == "box":
            sx, sy, sz = self.size[0], self.size[1], self.size[2]
        else:
            r, h = self.size[0], self.size[1]
            sx, sy = r, r
            sz = h + (r if self.kind == "capsule" else 0.0)
        return (px - sx, py - sy, pz - sz, px + sx, py + sy, pz + sz)


@dataclass(frozen=True)
class PropSpec:
    """Semantic object entry with physical collision solids and metadata."""

    prop_id: str
    zone: str
    category: str
    preset_key: str | None
    bounds_lo: tuple[float, float, float]
    bounds_hi: tuple[float, float, float]
    solids: tuple[SolidSpec, ...]
    yaw_deg: float = 0.0
    tags: tuple[str, ...] = ()

    @classmethod
    def from_box(
        cls,
        prop_id: str,
        zone: str,
        category: str,
        x0: float,
        x1: float,
        y0: float,
        y1: float,
        z0: float,
        z1: float,
        *,
        preset_key: str | None = None,
        yaw_deg: float = 0.0,
        tags: tuple[str, ...] = (),
        kind: str = "box",
        extra_solids: tuple[SolidSpec, ...] = (),
    ) -> PropSpec:
        cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
        sx, sy, sz = 0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)
        if kind == "cylinder":
            main = SolidSpec(
                name=f"v3_{prop_id}_body",
                kind="cylinder",
                pos=(round(cx, 4), round(cy, 4), round(cz, 4)),
                size=(round(max(sx, sy), 4), round(sz, 4)),
            )
        else:
            main = SolidSpec(
                name=f"v3_{prop_id}_body",
                kind="box",
                pos=(round(cx, 4), round(cy, 4), round(cz, 4)),
                size=(round(sx, 4), round(sy, 4), round(sz, 4)),
            )
        all_solids = (main, *extra_solids)
        aabbs = [s.aabb() for s in all_solids]
        lo = tuple(round(min(a[k] for a in aabbs), 4) for k in range(3))
        hi = tuple(round(max(a[k + 3] for a in aabbs), 4) for k in range(3))
        return cls(
            prop_id=prop_id,
            zone=zone,
            category=category,
            preset_key=preset_key,
            bounds_lo=(lo[0], lo[1], lo[2]),
            bounds_hi=(hi[0], hi[1], hi[2]),
            solids=all_solids,
            yaw_deg=yaw_deg,
            tags=tags,
        )


@dataclass(frozen=True)
class ZoneSpec:
    """Self-contained baked visual zone + architectural walls + semantic props."""

    zone_id: str
    room_type: str
    floor_bounds: tuple[float, float, float, float]  # x0, y0, x1, y1
    floor_z: float
    sign_text: str = ""
    sign_pos: tuple[float, float, float] | None = None
    sign_yaw_deg: float = 0.0
    arch_solids: tuple[SolidSpec, ...] = ()
    props: tuple[PropSpec, ...] = ()
    doorways: tuple[tuple[str, float], ...] = ()  # (door_id, width_m)
    floor_style: str = "concrete"
    is_exterior: bool = False
    extra: dict[str, Any] = field(default_factory=dict)

    def all_solids(self) -> list[SolidSpec]:
        out = list(self.arch_solids)
        for p in self.props:
            out.extend(p.solids)
        return out


def _box_solid(name: str, x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, **kw: Any) -> SolidSpec:
    return SolidSpec(
        name=name,
        kind="box",
        pos=(round(0.5 * (x0 + x1), 4), round(0.5 * (y0 + y1), 4), round(0.5 * (z0 + z1), 4)),
        size=(round(0.5 * (x1 - x0), 4), round(0.5 * (y1 - y0), 4), round(0.5 * (z1 - z0), 4)),
        **kw,
    )


def _cyl_solid(name: str, cx: float, cy: float, z0: float, z1: float, radius: float, **kw: Any) -> SolidSpec:
    return SolidSpec(
        name=name,
        kind="cylinder",
        pos=(round(cx, 4), round(cy, 4), round(0.5 * (z0 + z1), 4)),
        size=(round(radius, 4), round(0.5 * (z1 - z0), 4)),
        **kw,
    )


def _build_office_lounge() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    arch = (
        # West glass/aluminum partition (2.8m portal open at Y=[25.0..27.8])
        _box_solid("v3_off_wall_w_s", 64.45, 64.60, 20.30, 25.00, z0, 2.85),
        _box_solid("v3_off_wall_w_n", 64.45, 64.60, 27.80, 33.82, z0, 2.85),
        _box_solid("v3_off_hdr_w", 64.45, 64.60, 25.03, 27.77, 2.55, 2.95),
        # North glass/aluminum partition (3.0m portal open at X=[66.1..69.1])
        _box_solid("v3_off_wall_n_w", 64.63, 66.10, 33.85, 34.00, z0, 2.85),
        _box_solid("v3_off_wall_n_e", 69.10, 73.70, 33.85, 34.00, z0, 2.85),
        _box_solid("v3_off_hdr_n", 66.13, 69.07, 33.85, 34.00, 2.55, 2.95),
        # Acoustic timber feature backing panel along south wall
        _box_solid("v3_off_media_wall", 65.40, 69.60, 20.28, 20.38, z0, 2.40),
    )
    props = (
        PropSpec.from_box(
            "blue_sofa", "office_lounge", "sofa",
            65.20, 67.60, 22.80, 23.70, z0, 0.86,
            preset_key="blue_sofa", yaw_deg=180.0, tags=("blue", "seating", "lounge"),
            extra_solids=(_box_solid("v3_blue_sofa_chaise", 65.20, 66.05, 21.95, 22.80, z0, 0.48),),
        ),
        PropSpec.from_box(
            "coffee_table", "office_lounge", "table",
            66.15, 67.25, 21.55, 22.25, z0, 0.45,
            tags=("wood", "lounge"),
        ),
        PropSpec.from_box(
            "armchair_tan", "office_lounge", "chair",
            68.25, 69.15, 22.65, 23.55, z0, 0.85,
            yaw_deg=180.0, tags=("tan", "distractor", "seating"),
        ),
        PropSpec.from_box(
            "wall_tv", "office_lounge", "television",
            65.95, 67.55, 20.41, 20.55, 1.15, 2.05,
            preset_key="wall_tv", yaw_deg=0.0, tags=("black", "screen", "wall_mounted"),
        ),
        PropSpec.from_box(
            "media_credenza", "office_lounge", "cabinet",
            65.60, 67.90, 20.41, 20.86, z0, 0.52,
            tags=("oak", "credenza"),
        ),
        PropSpec.from_box(
            "framed_poster", "office_lounge", "wall_art",
            68.35, 69.45, 20.41, 20.49, 1.25, 2.02,
            tags=("distractor", "poster"),
        ),
        PropSpec.from_box(
            "office_desk_0", "office_lounge", "desk",
            71.40, 73.20, 21.60, 23.80, z0, 1.18,
            preset_key="office_desk", yaw_deg=90.0, tags=("office", "monitor"),
        ),
        PropSpec.from_box(
            "office_chair_0", "office_lounge", "chair",
            70.70, 71.32, 22.35, 22.98, z0, 1.08,
            yaw_deg=-90.0, tags=("office", "swivel"),
        ),
        PropSpec.from_box(
            "office_desk_1", "office_lounge", "desk",
            71.40, 73.20, 24.80, 27.00, z0, 1.18,
            preset_key="office_desk", yaw_deg=90.0, tags=("office", "monitor"),
        ),
        PropSpec.from_box(
            "office_chair_1", "office_lounge", "chair",
            70.70, 71.32, 25.55, 26.18, z0, 1.08,
            yaw_deg=-90.0, tags=("office", "swivel"),
        ),
        PropSpec.from_box(
            "pantry_counter", "office_lounge", "table",
            71.80, 73.30, 29.40, 31.80, z0, 1.25,
            tags=("pantry", "coffee_machine", "microwave"),
        ),
        PropSpec.from_box(
            "refrigerator", "office_lounge", "refrigerator",
            72.00, 73.10, 32.10, 33.05, z0, 1.92,
            preset_key="refrigerator", yaw_deg=180.0, tags=("silver", "appliance"),
        ),
        PropSpec.from_box(
            "potted_plant_office_0", "office_lounge", "potted plant",
            64.78, 65.42, 28.08, 28.72, z0, 1.38,
            preset_key="v3_potted_plant", kind="cylinder", tags=("green", "plant"),
        ),
        PropSpec.from_box(
            "potted_plant_office_1", "office_lounge", "potted plant",
            69.48, 70.12, 32.88, 33.52, z0, 1.38,
            preset_key="v3_potted_plant", kind="cylinder", tags=("green", "plant"),
        ),
    )
    return ZoneSpec(
        zone_id="office_lounge",
        room_type="office",
        floor_bounds=(64.60, 20.30, 73.70, 33.85),
        floor_z=INTERIOR_MAT_Z,
        sign_text="OFFICE & LOUNGE",
        sign_pos=(64.42, 26.40, 2.75),
        sign_yaw_deg=-90.0,
        arch_solids=arch,
        props=props,
        doorways=(("office_west_portal", 2.8), ("office_north_portal", 3.0)),
        floor_style="oak_wood",
    )


def _build_qc_lab() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    arch = (
        # North glazed partition (3.2m portal open at X=[75.5..78.7])
        _box_solid("v3_qc_wall_n_w", 74.50, 75.50, 39.05, 39.20, z0, 2.85),
        _box_solid("v3_qc_wall_n_e", 78.70, 88.80, 39.05, 39.20, z0, 2.85),
        _box_solid("v3_qc_hdr_n", 75.53, 78.67, 39.05, 39.20, 2.55, 2.95),
        # East glass partition leaving NE & SE access clear
        _box_solid("v3_qc_wall_e", 88.65, 88.80, 32.80, 39.02, z0, 2.85),
    )
    props = (
        PropSpec.from_box(
            "cmm_machine", "qc_lab", "cmm machine",
            81.80, 85.40, 31.80, 34.40, z0, 2.35,
            preset_key="cmm_machine", yaw_deg=0.0, tags=("metrology", "granite", "industrial"),
        ),
        PropSpec.from_box(
            "qc_workbench", "qc_lab", "workbench",
            75.20, 78.60, 31.00, 32.20, z0, 1.32,
            tags=("esd", "oscilloscope", "microscope"),
        ),
        PropSpec.from_box(
            "qc_stool", "qc_lab", "chair",
            76.60, 77.20, 32.60, 33.20, z0, 0.72,
            kind="cylinder", tags=("stool",),
        ),
        PropSpec.from_box(
            "blue_tool_cart", "qc_lab", "tool cart",
            75.20, 76.20, 36.20, 37.10, z0, 0.96,
            preset_key="blue_tool_cart", yaw_deg=90.0, tags=("blue", "distractor", "cart"),
        ),
        PropSpec.from_box(
            "lab_cabinet", "qc_lab", "cabinet",
            86.80, 88.20, 31.40, 36.00, z0, 2.12,
            tags=("glass", "instruments"),
        ),
    )
    return ZoneSpec(
        zone_id="qc_lab",
        room_type="qc_lab",
        floor_bounds=(74.50, 30.30, 88.65, 39.05),
        floor_z=INTERIOR_MAT_Z,
        sign_text="QC METROLOGY LAB",
        sign_pos=(77.10, 39.24, 2.75),
        sign_yaw_deg=180.0,
        arch_solids=arch,
        props=props,
        doorways=(("qc_north_portal", 3.2), ("qc_west_corridor", 4.5), ("qc_se_portal", 2.5)),
        floor_style="esd_epoxy",
    )


def _build_loading_dock() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    zg = EXTERIOR_PAVING_Z
    arch = (
        # Safety bollards flanking East Dock Door 0 (X=98.3, clear 6.0m doorway Y=[30..36])
        _cyl_solid("v3_dock_bollard_s", 98.30, 29.50, z0, 1.10, 0.14),
        _cyl_solid("v3_dock_bollard_n", 98.30, 36.50, z0, 1.10, 0.14),
    )
    props = (
        PropSpec.from_box(
            "forklift", "loading_dock", "forklift",
            91.80, 95.00, 22.20, 24.00, z0, 2.18,
            preset_key="forklift", yaw_deg=0.0, tags=("yellow", "vehicle", "industrial"),
        ),
        PropSpec.from_box(
            "v3_yellow_barrel_0", "loading_dock", "barrel",
            96.55, 97.25, 21.65, 22.35, z0, 0.96,
            preset_key="v3_yellow_barrel", kind="cylinder", tags=("yellow", "drum"),
        ),
        PropSpec.from_box(
            "v3_yellow_barrel_1", "loading_dock", "barrel",
            97.55, 98.25, 21.65, 22.35, z0, 0.96,
            preset_key="v3_yellow_barrel", kind="cylinder", tags=("yellow", "drum"),
        ),
        PropSpec.from_box(
            "v3_blue_barrel_0", "loading_dock", "barrel",
            96.55, 97.25, 22.75, 23.45, z0, 0.96,
            kind="cylinder", tags=("blue", "drum"),
        ),
        PropSpec.from_box(
            "pallet_crates_0", "loading_dock", "pallet",
            91.20, 94.20, 36.80, 38.60, z0, 1.38,
            tags=("wood", "cardboard", "cargo"),
        ),
        PropSpec.from_box(
            "pallet_crates_1", "loading_dock", "pallet",
            95.40, 98.00, 25.60, 28.00, z0, 1.38,
            tags=("wood", "cardboard", "cargo"),
        ),
        PropSpec.from_box(
            "pallet_jack", "loading_dock", "tool",
            91.20, 92.80, 34.00, 34.80, z0, 1.18,
            tags=("orange", "handling"),
        ),
        PropSpec.from_box(
            "fire_extinguisher_dock", "loading_dock", "fire extinguisher",
            97.80, 98.40, 28.35, 28.95, z0, 1.15,
            preset_key="fire_extinguisher", kind="cylinder", tags=("red", "safety"),
        ),
        # Exterior east dock apron (road3 top Z=0.020)
        PropSpec.from_box(
            "orange_cargo_crate", "loading_dock", "crate",
            106.00, 108.40, 24.00, 26.20, zg, 1.45,
            tags=("orange", "exterior", "distractor"),
        ),
        PropSpec.from_box(
            "exterior_pallet_stack", "loading_dock", "pallet",
            109.50, 112.00, 24.00, 26.00, zg, 1.35,
            tags=("wood", "exterior"),
        ),
        PropSpec.from_box(
            "blue_dumpster", "loading_dock", "shipping container",
            112.60, 114.90, 24.00, 26.50, zg, 1.48,
            tags=("blue", "exterior", "skip"),
        ),
        PropSpec.from_box(
            "safety_cone_dock_0", "loading_dock", "traffic cone",
            104.25, 104.75, 28.75, 29.25, zg, 0.72,
            kind="cylinder", tags=("orange", "safety"),
        ),
        PropSpec.from_box(
            "safety_cone_dock_1", "loading_dock", "traffic cone",
            104.25, 104.75, 36.65, 37.15, zg, 0.72,
            kind="cylinder", tags=("orange", "safety"),
        ),
    )
    return ZoneSpec(
        zone_id="loading_dock",
        room_type="loading_dock",
        floor_bounds=(90.60, 21.00, 98.60, 39.00),
        floor_z=INTERIOR_MAT_Z,
        sign_text="LOADING & DISPATCH",
        sign_pos=(98.60, 33.00, 3.80),
        sign_yaw_deg=90.0,
        arch_solids=arch,
        props=props,
        doorways=(("east_dock_door_0", 6.0), ("dock_west_aisle", 5.8)),
        floor_style="dock_stripes",
    )


def _build_electrical_room() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    arch = (
        # South steel-mesh partition (3.2m portal at X=[37.4..40.6])
        _box_solid("v3_elec_wall_s_w", 31.38, 37.40, 60.75, 60.90, z0, 2.85),
        _box_solid("v3_elec_wall_s_e", 40.60, 47.62, 60.75, 60.90, z0, 2.85),
        _box_solid("v3_elec_hdr_s", 37.43, 40.57, 60.75, 60.90, 2.55, 2.95),
        _box_solid("v3_elec_wall_w", 31.20, 31.35, 60.90, 67.20, z0, 2.85),
        _box_solid("v3_elec_wall_e", 47.65, 47.80, 60.90, 67.20, z0, 2.85),
    )
    props = (
        PropSpec.from_box(
            "server_rack_bank", "electrical_room", "server rack",
            32.00, 35.80, 65.50, 66.75, z0, 2.18,
            preset_key="server_rack", yaw_deg=180.0, tags=("black", "server", "led", "distractor"),
        ),
        PropSpec.from_box(
            "electrical_cabinet_bank", "electrical_room", "electrical cabinet",
            42.20, 46.70, 65.50, 66.75, z0, 2.12,
            preset_key="electrical_cabinet", yaw_deg=180.0, tags=("gray", "switchgear", "hazard"),
        ),
        PropSpec.from_box(
            "control_console", "electrical_room", "desk",
            32.10, 34.90, 61.90, 63.00, z0, 1.32,
            tags=("console", "monitors"),
        ),
        PropSpec.from_box(
            "control_chair", "electrical_room", "chair",
            33.15, 33.85, 63.15, 63.85, z0, 1.08,
            tags=("office", "swivel"),
        ),
        PropSpec.from_box(
            "fire_extinguisher_elec", "electrical_room", "fire extinguisher",
            41.10, 41.66, 61.35, 61.91, z0, 1.08,
            preset_key="fire_extinguisher", kind="cylinder", tags=("red", "safety"),
        ),
    )
    return ZoneSpec(
        zone_id="electrical_room",
        room_type="electrical_room",
        floor_bounds=(31.35, 60.90, 47.65, 67.20),
        floor_z=INTERIOR_MAT_Z,
        sign_text="ELECTRICAL & SERVER",
        sign_pos=(39.00, 60.70, 2.75),
        sign_yaw_deg=0.0,
        arch_solids=arch,
        props=props,
        doorways=(("elec_south_portal", 3.2),),
        floor_style="raised_grid",
    )


def _build_charging_bay() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    arch = (
        _cyl_solid("v3_chg_bollard_w", 50.85, 61.50, z0, 1.05, 0.14),
        _cyl_solid("v3_chg_bollard_e", 59.15, 61.50, z0, 1.05, 0.14),
    )
    props = (
        PropSpec.from_box(
            "charging_station_0", "charging_bay", "charging station",
            52.00, 53.20, 65.50, 66.70, z0, 1.72,
            preset_key="charging_station", yaw_deg=180.0, tags=("white", "teal", "charger"),
        ),
        PropSpec.from_box(
            "charging_station_1", "charging_bay", "charging station",
            54.40, 55.60, 65.50, 66.70, z0, 1.72,
            preset_key="charging_station", yaw_deg=180.0, tags=("white", "teal", "charger"),
        ),
        PropSpec.from_box(
            "green_safety_cabinet", "charging_bay", "cabinet",
            57.30, 58.90, 65.55, 66.65, z0, 1.98,
            tags=("green", "safety", "distractor"),
        ),
        PropSpec.from_box(
            "diagnostic_cart", "charging_bay", "tool cart",
            51.60, 52.60, 62.20, 63.00, z0, 1.02,
            tags=("yellow", "gray", "cart"),
        ),
    )
    return ZoneSpec(
        zone_id="charging_bay",
        room_type="charging_bay",
        floor_bounds=(50.60, 61.20, 59.40, 67.20),
        floor_z=INTERIOR_MAT_Z,
        sign_text="CHARGING & SERVICE",
        sign_pos=(55.00, 67.40, 3.00),
        sign_yaw_deg=180.0,
        arch_solids=arch,
        props=props,
        doorways=(("charging_open_front", 7.8),),
        floor_style="charging_pad",
    )


def _build_assembly_reception() -> ZoneSpec:
    z0 = INTERIOR_FLOOR_Z
    props = (
        PropSpec.from_box(
            "conveyor_belt", "assembly_reception", "conveyor belt",
            32.20, 39.40, 31.20, 32.30, z0, 0.98,
            preset_key="conveyor_belt", yaw_deg=0.0, tags=("blue", "tote", "automation"),
        ),
        PropSpec.from_box(
            "robot_arm_pedestal", "assembly_reception", "industrial machine",
            35.20, 36.40, 33.00, 34.20, z0, 2.05,
            tags=("orange", "robotic_arm", "automation"),
        ),
        PropSpec.from_box(
            "reception_kiosk", "assembly_reception", "desk",
            54.40, 57.00, 21.10, 22.40, z0, 2.08,
            tags=("reception", "directory", "screen"),
        ),
        PropSpec.from_box(
            "recycling_station", "assembly_reception", "cabinet",
            51.40, 53.40, 21.00, 21.80, z0, 0.94,
            tags=("bins", "waste"),
        ),
        PropSpec.from_box(
            "potted_plant_lobby_0", "assembly_reception", "potted plant",
            57.18, 57.82, 21.08, 21.72, z0, 1.38,
            preset_key="v3_potted_plant", kind="cylinder", tags=("green", "plant"),
        ),
        PropSpec.from_box(
            "fire_extinguisher_lobby", "assembly_reception", "fire extinguisher",
            49.45, 50.01, 24.75, 25.31, z0, 1.08,
            preset_key="fire_extinguisher", kind="cylinder", tags=("red", "safety"),
        ),
        PropSpec.from_box(
            "aisle_cone_0", "assembly_reception", "traffic cone",
            42.95, 43.45, 34.15, 34.65, z0, 0.72,
            kind="cylinder", tags=("orange", "safety"),
        ),
        PropSpec.from_box(
            "aisle_cone_1", "assembly_reception", "traffic cone",
            42.95, 43.45, 42.95, 43.45, z0, 0.72,
            kind="cylinder", tags=("orange", "safety"),
        ),
    )
    return ZoneSpec(
        zone_id="assembly_reception",
        room_type="assembly_area",
        floor_bounds=(31.20, 29.20, 41.80, 34.80),
        floor_z=INTERIOR_MAT_Z,
        arch_solids=(),
        props=props,
        doorways=(("assembly_aisle", 4.0),),
        floor_style="safety_lane",
    )


def _build_exterior_plaza() -> ZoneSpec:
    zg = EXTERIOR_PAVING_Z
    zd = GAZEBO_DECK_TOP_Z
    arch = (
        # Solid stone/wood patio deck at SE Break Gazebo (step <= 2.4 cm onto Z=0.024)
        _box_solid("v3_gazebo_deck", 103.50, 114.50, 3.50, 10.50, EXTERIOR_GROUND_Z, zd, is_floor_pad=True),
        # 4 Pergola timber columns + slatted overhead canopy (Z=2.65..2.98)
        _box_solid("v3_gazebo_post_sw", 104.05, 104.35, 4.05, 4.35, zd, 2.75),
        _box_solid("v3_gazebo_post_se", 113.65, 113.95, 4.05, 4.35, zd, 2.75),
        _box_solid("v3_gazebo_post_nw", 104.05, 104.35, 9.65, 9.95, zd, 2.75),
        _box_solid("v3_gazebo_post_ne", 113.65, 113.95, 9.65, 9.95, zd, 2.75),
        _box_solid("v3_gazebo_roof", 103.75, 114.25, 3.75, 10.25, 2.75, 2.98),
    )
    props = (
        PropSpec.from_box(
            "vending_machine", "exterior_plaza", "vending machine",
            64.60, 65.80, 18.70, 19.55, zg, 2.02,
            preset_key="vending_machine", yaw_deg=180.0, tags=("red", "beverage", "exterior"),
        ),
        PropSpec.from_box(
            "outdoor_bench_0", "exterior_plaza", "bench",
            67.00, 69.00, 18.80, 19.45, zg, 0.85,
            tags=("wood", "seating", "exterior"),
        ),
        PropSpec.from_box(
            "outdoor_bench_1", "exterior_plaza", "bench",
            53.20, 55.20, 18.80, 19.45, zg, 0.85,
            tags=("wood", "seating", "exterior"),
        ),
        PropSpec.from_box(
            "campus_map_sign", "exterior_plaza", "sign",
            55.80, 57.00, 18.85, 19.45, zg, 2.15,
            tags=("map", "sign", "exterior"),
        ),
        PropSpec.from_box(
            "planter_box_south_0", "exterior_plaza", "potted plant",
            65.95, 66.75, 18.75, 19.45, zg, 0.95,
            tags=("green", "plant", "exterior"),
        ),
        PropSpec.from_box(
            "planter_box_south_1", "exterior_plaza", "potted plant",
            52.00, 52.80, 18.75, 19.45, zg, 0.95,
            tags=("green", "plant", "exterior"),
        ),
        PropSpec.from_box(
            "picnic_table_0", "exterior_plaza", "table",
            105.60, 107.60, 5.80, 8.20, zd, 0.82,
            tags=("wood", "gazebo", "exterior"),
        ),
        PropSpec.from_box(
            "picnic_table_1", "exterior_plaza", "table",
            109.60, 111.60, 5.80, 8.20, zd, 0.82,
            tags=("wood", "gazebo", "exterior"),
        ),
        PropSpec.from_box(
            "outdoor_trash_bin", "exterior_plaza", "cabinet",
            104.50, 105.10, 8.60, 9.20, zd, 0.95,
            tags=("green", "bin", "exterior"),
        ),
        PropSpec.from_box(
            "bike_rack", "exterior_plaza", "bike rack",
            112.40, 113.60, 5.20, 7.60, zd, 1.15,
            tags=("metal", "bicycle", "exterior"),
        ),
    )
    return ZoneSpec(
        zone_id="exterior_plaza",
        room_type="exterior_yard",
        floor_bounds=(103.50, 3.50, 114.50, 10.50),
        floor_z=GAZEBO_DECK_TOP_Z,
        arch_solids=arch,
        props=props,
        doorways=(("gazebo_open_yard", 8.0),),
        floor_style="timber_deck",
        is_exterior=True,
    )


def build_v3_layout() -> list[ZoneSpec]:
    """Return the canonical 7-zone specification for factory_workshop@3.0.0."""
    return [
        _build_office_lounge(),
        _build_qc_lab(),
        _build_loading_dock(),
        _build_electrical_room(),
        _build_charging_bay(),
        _build_assembly_reception(),
        _build_exterior_plaza(),
    ]


def _load_base_aabbs(campus_xml: Path) -> list[tuple[str, tuple[float, float, float, float, float, float]]]:
    root = ET.parse(campus_xml).getroot()
    wb = root.find("worldbody")
    if wb is None:
        return []
    out: list[tuple[str, tuple[float, float, float, float, float, float]]] = []
    for geom in wb.findall("geom"):
        if geom.get("group") != "4":
            continue
        name = geom.get("name", "")
        if any(k in name for k in _IGNORED_BASE_KEYWORDS):
            continue
        pos = [float(x) for x in geom.get("pos", "0 0 0").split()]
        size = [float(x) for x in geom.get("size", "0 0 0").split()]
        sx = size[0] if len(size) > 0 else 0.0
        sy = size[1] if len(size) > 1 else sx
        sz = size[2] if len(size) > 2 else sy
        if pos[2] + sz < 0.05 or pos[2] - sz > 3.5:
            continue
        out.append((name, (pos[0] - sx, pos[1] - sy, pos[2] - sz, pos[0] + sx, pos[1] + sy, pos[2] + sz)))
    return out


def _aabb_overlap(
    a: tuple[float, float, float, float, float, float],
    b: tuple[float, float, float, float, float, float],
    margin: float = 0.05,
) -> bool:
    return (
        a[0] < b[3] + margin
        and a[3] + margin > b[0]
        and a[1] < b[4] + margin
        and a[4] + margin > b[1]
        and a[2] < b[5]
        and a[5] > b[2]
    )


def validate_layout(base_campus_xml: Path, zones: list[ZoneSpec] | None = None) -> dict[str, Any]:
    """Verify collision types, zero overlaps with 2.0.0/peers, doorways, and spawn clearance."""
    zones = zones if zones is not None else build_v3_layout()
    base_aabbs = _load_base_aabbs(base_campus_xml)
    errors: list[str] = []

    solids_with_zone: list[tuple[str, SolidSpec]] = []
    for z in zones:
        for s in z.all_solids():
            if s.kind not in {"box", "cylinder", "capsule"}:
                errors.append(f"invalid_solid_kind:{s.name}:{s.kind}")
            solids_with_zone.append((z.zone_id, s))
        for door_id, width in z.doorways:
            if width < 2.4:
                errors.append(f"doorway_too_narrow:{z.zone_id}:{door_id}:{width}")

    for _, s in solids_with_zone:
        if s.is_floor_pad:
            continue
        sa = s.aabb()
        for b_name, ba in base_aabbs:
            if _aabb_overlap(sa, ba, margin=0.05):
                errors.append(f"overlap_2_0_0:{s.name}<->{b_name}")

    for i in range(len(solids_with_zone)):
        zi, si = solids_with_zone[i]
        sai = si.aabb()
        for j in range(i + 1, len(solids_with_zone)):
            zj, sj = solids_with_zone[j]
            if si.is_floor_pad or sj.is_floor_pad:
                continue
            # Allow multi-solid parts of the exact same prop to touch/share faces
            if si.name.rsplit("_", 1)[0] == sj.name.rsplit("_", 1)[0]:
                continue
            if _aabb_overlap(sai, sj.aabb(), margin=0.02):
                errors.append(f"overlap_v3:{zi}.{si.name}<->{zj}.{sj.name}")

    spawns = ((61.0, 16.5), (61.0, 20.0))
    for sx, sy in spawns:
        for _, s in solids_with_zone:
            if s.is_floor_pad:
                continue
            ax0, ay0, _, ax1, ay1, _ = s.aabb()
            dx = max(ax0 - sx, 0.0, sx - ax1)
            dy = max(ay0 - sy, 0.0, sy - ay1)
            dist = math.hypot(dx, dy)
            if dist < 2.5:
                errors.append(f"spawn_clearance:{sx},{sy}->{s.name}:{dist:.2f}m")

    prop_count = sum(len(z.props) for z in zones)
    return {
        "ok": not errors,
        "errors": errors,
        "zone_count": len(zones),
        "prop_count": prop_count,
        "solid_count": len(solids_with_zone),
    }


def export_semantic_entities(zones: list[ZoneSpec] | None = None) -> dict[str, Any]:
    """Serialize v3 zones and props into a clean semantic-entities payload."""
    zones = zones if zones is not None else build_v3_layout()
    entities: list[dict[str, Any]] = []
    presets: dict[str, list[dict[str, Any]]] = {}
    for z in zones:
        for p in z.props:
            item = {
                "id": p.prop_id,
                "zone": z.zone_id,
                "room_type": z.room_type,
                "category": p.category,
                "preset_key": p.preset_key,
                "bounds_lo": list(p.bounds_lo),
                "bounds_hi": list(p.bounds_hi),
                "center": [round(0.5 * (p.bounds_lo[k] + p.bounds_hi[k]), 3) for k in range(3)],
                "yaw_deg": p.yaw_deg,
                "tags": list(p.tags),
            }
            entities.append(item)
            if p.preset_key:
                presets.setdefault(p.preset_key, []).append({
                    "id": p.prop_id,
                    "xy_lo": [p.bounds_lo[0], p.bounds_lo[1]],
                    "xy_hi": [p.bounds_hi[0], p.bounds_hi[1]],
                })
    return {
        "schema": "lingtu.sim.semantic-entities.v1",
        "world": "factory_workshop@3.0.0",
        "zones": [
            {
                "zone_id": z.zone_id,
                "room_type": z.room_type,
                "floor_bounds": list(z.floor_bounds),
                "doorways": [{"id": d, "width_m": w} for d, w in z.doorways],
                "is_exterior": z.is_exterior,
            }
            for z in zones
        ],
        "entities": entities,
        "target_presets": presets,
    }
