"""Furnished multi-room indoor layouts and CC0 Poly Haven visual dressing.

Provides solid architectural furniture colliders (`w_furn_*`, contype=1) for
the MuJoCo 4.1 interactive navigation benchmark so every scenario represents
a cluttered office, lounge, or workshop room rather than an empty corridor.
`render_studio_qual.py` reuses the exact same poses to attach CC0 3D meshes
and 3-layer PBR textures from `sim/packages/worlds/office_floor_3000m2/assets/`.
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
ASSETS_DIR = REPO_ROOT / "sim/packages/worlds/office_floor_3000m2/assets"
MANIFEST_PATH = ASSETS_DIR / "assets_manifest.json"

# (name, model_id, cx, cy, half_x, half_y, height_m, yaw_deg, mat_name, mesh_scale)
FurnItem = tuple[str, str, float, float, float, float, float, float, str, float]

_MAT_SPECS = {
    "furn_walnut": ("0.44 0.31 0.21 1", "0.10", "0.18"),
    "furn_oak": ("0.63 0.49 0.34 1", "0.08", "0.14"),
    "furn_slate": ("0.31 0.36 0.43 1", "0.06", "0.10"),
    "furn_taupe": ("0.56 0.51 0.46 1", "0.05", "0.08"),
    "furn_steel": ("0.36 0.39 0.42 1", "0.32", "0.42"),
    "furn_sage": ("0.24 0.42 0.30 1", "0.08", "0.12"),
    "furn_amber": ("0.78 0.58 0.14 1", "0.14", "0.22"),
    "furn_crimson": ("0.68 0.16 0.15 1", "0.22", "0.35"),
}


def load_cc0_manifest() -> dict[str, Any]:
    if not MANIFEST_PATH.exists():
        return {"models": {}, "pbr_textures": {}}
    return json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))


def _effective_sc(scenario: str, params: dict[str, Any]) -> str:
    if scenario == "I6_NegControl":
        return "I1_RequiredDoor" if params.get("neg_variant") == "open_door" else "I2_ShortDetour"
    return scenario


def room_furn_list(scenario: str, params: dict[str, Any]) -> list[FurnItem]:
    """Return solid furniture items kept >= 0.55 m clear of bypass centerlines."""
    sc = _effective_sc(scenario, params)
    if sc == "I1_RequiredDoor":
        return [
            ("w_furn_sofa_w", "sofa_02", 0.35, 1.80, 0.72, 0.34, 0.72, 180.0, "furn_slate", 0.85),
            ("w_furn_cab_w", "modern_wooden_cabinet", -1.25, -1.58, 0.56, 0.24, 0.68, 0.0, "furn_walnut", 0.58),
            ("w_furn_sign_w", "WetFloorSign_01", 1.55, -1.42, 0.16, 0.18, 0.62, -22.0, "furn_amber", 1.00),
            ("w_furn_plant_w", "pachira_aquatica_01", 1.60, 1.78, 0.24, 0.24, 0.72, 25.0, "furn_sage", 0.90),
            ("w_furn_sofa_e", "Sofa_01", 4.30, 1.82, 0.70, 0.32, 0.76, 180.0, "furn_taupe", 0.88),
            ("w_furn_shelf_e", "wooden_display_shelves_01", 5.65, 1.48, 0.22, 0.50, 1.42, 180.0, "furn_oak", 0.92),
            ("w_furn_side_e", "side_table_01", 5.20, -1.48, 0.26, 0.22, 0.54, 0.0, "furn_walnut", 0.96),
        ]
    if sc == "I2_ShortDetour":
        return [
            ("w_furn_sofa_n", "sofa_02", 1.65, 1.32, 0.78, 0.34, 0.72, 180.0, "furn_slate", 0.88),
            ("w_furn_shelf_w", "wooden_display_shelves_01", -0.85, 1.48, 0.52, 0.20, 1.38, 90.0, "furn_oak", 0.90),
            ("w_furn_cab_e", "modern_wooden_cabinet", 3.85, 1.40, 0.68, 0.24, 0.68, 180.0, "furn_walnut", 0.62),
            ("w_furn_plant_s", "pachira_aquatica_01", -0.65, -1.92, 0.24, 0.24, 0.70, 12.0, "furn_sage", 0.90),
            ("w_furn_side_s", "side_table_01", 3.65, -1.95, 0.26, 0.22, 0.54, 0.0, "furn_walnut", 0.96),
        ]
    if sc == "I3_BarricadeRevisit":
        return [
            ("w_furn_shelf_w", "wooden_display_shelves_01", -0.85, -1.32, 0.52, 0.20, 1.36, 90.0, "furn_oak", 0.90),
            ("w_furn_cart_s", "tool_cart", 1.65, -1.24, 0.54, 0.30, 0.88, 0.0, "furn_steel", 0.88),
            ("w_furn_ext_s", "korean_fire_extinguisher_01", 0.25, -1.35, 0.14, 0.16, 0.64, 0.0, "furn_crimson", 0.98),
            ("w_furn_shelf_e", "wooden_display_shelves_01", 3.45, -1.30, 0.52, 0.20, 1.36, -90.0, "furn_oak", 0.90),
            ("w_furn_cab_ne", "modern_wooden_cabinet", 3.35, 1.88, 0.62, 0.24, 0.68, 180.0, "furn_walnut", 0.58),
        ]
    if sc == "I4_LongDetourEasy":
        return [
            ("w_furn_shelf_sw", "wooden_display_shelves_01", -0.15, -2.98, 0.52, 0.20, 1.36, 90.0, "furn_oak", 0.90),
            ("w_furn_shelf_se", "wooden_display_shelves_01", 3.45, -2.98, 0.52, 0.20, 1.36, 90.0, "furn_oak", 0.90),
            ("w_furn_cart_w", "tool_cart", -0.85, -1.55, 0.52, 0.28, 0.88, 90.0, "furn_steel", 0.84),
            ("w_furn_sign_e", "WetFloorSign_01", 2.55, -1.22, 0.16, 0.18, 0.60, 18.0, "furn_amber", 0.98),
            ("w_furn_cab_e", "modern_wooden_cabinet", 3.95, -1.05, 0.24, 0.56, 0.68, -90.0, "furn_walnut", 0.58),
        ]
    if sc == "I5_ChairHidden":
        return [
            ("w_furn_sofa_n", "sofa_02", 1.60, 1.88, 0.78, 0.34, 0.72, 180.0, "furn_slate", 0.88),
            ("w_furn_cab_s", "modern_wooden_cabinet", 1.60, -1.78, 0.72, 0.22, 0.68, 0.0, "furn_walnut", 0.62),
            ("w_furn_plant_nw", "pachira_aquatica_01", -0.85, 1.82, 0.24, 0.24, 0.72, 15.0, "furn_sage", 0.90),
            ("w_furn_plant_ne", "pachira_aquatica_01", 3.75, 1.82, 0.24, 0.24, 0.72, -30.0, "furn_sage", 0.90),
            ("w_furn_side_se", "side_table_01", 3.75, -1.72, 0.26, 0.22, 0.54, 0.0, "furn_oak", 0.96),
        ]
    if sc == "I7_MultiStage":
        return [
            # Zone 1: Reception Lobby (x in [-1.2, 2.0])
            ("w_furn_z1_sofa", "sofa_02", 0.30, 1.80, 0.72, 0.34, 0.72, 180.0, "furn_slate", 0.85),
            ("w_furn_z1_cab", "modern_wooden_cabinet", 0.15, -1.90, 0.62, 0.22, 0.68, 0.0, "furn_walnut", 0.58),
            ("w_furn_z1_plant", "pachira_aquatica_01", 1.48, 1.78, 0.24, 0.24, 0.72, 20.0, "furn_sage", 0.88),
            # Zone 2: Office Lounge Corridor (x in [2.0, 5.2])
            ("w_furn_z2_shelf", "wooden_display_shelves_01", 2.75, 1.94, 0.50, 0.20, 1.38, 90.0, "furn_oak", 0.90),
            ("w_furn_z2_sofa", "Sofa_01", 3.45, -1.84, 0.68, 0.30, 0.76, 0.0, "furn_taupe", 0.86),
            ("w_furn_z2_sign", "WetFloorSign_01", 4.50, -1.92, 0.16, 0.18, 0.60, 15.0, "furn_amber", 0.98),
            ("w_furn_z2_plant", "pachira_aquatica_01", 5.55, 1.86, 0.24, 0.24, 0.72, -15.0, "furn_sage", 0.88),
            # Zone 3: Storage / Workshop Bay (x in [5.2, 8.8])
            ("w_furn_z3_shelf", "wooden_display_shelves_01", 6.75, 1.94, 0.52, 0.20, 1.38, 90.0, "furn_oak", 0.90),
            ("w_furn_z3_cart", "tool_cart", 7.95, 1.62, 0.52, 0.30, 0.88, -18.0, "furn_steel", 0.85),
            ("w_furn_z3_ext", "korean_fire_extinguisher_01", 8.15, -1.82, 0.14, 0.16, 0.64, 0.0, "furn_crimson", 0.98),
        ]
    return []


def add_room_furniture(
    root: ET.Element,
    wb: ET.Element,
    scenario: str,
    params: dict[str, Any],
    *,
    tag: str = "",
) -> list[FurnItem]:
    """Attach solid architectural furniture proxies (`w_furn_*`) to scenario XML."""
    if tag.endswith(("_ctrl", "_open", "_hid")):
        return []
    items = room_furn_list(scenario, params)
    if not items:
        return []
    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    existing_mats = {m.get("name") for m in asset.findall("material")}
    for mname, (rgba, spec, shin) in _MAT_SPECS.items():
        if mname not in existing_mats:
            ET.SubElement(asset, "material", name=mname, rgba=rgba, specular=spec, shininess=shin)
    for name, _mid, cx, cy, hx, hy, h, _yaw, mat, _sc in items:
        ET.SubElement(
            wb, "geom", name=name, type="box",
            pos=f"{cx:.3f} {cy:.3f} {h * 0.5:.3f}",
            size=f"{hx:.3f} {hy:.3f} {h * 0.5:.3f}",
            material=mat, contype="1", conaffinity="1",
        )
    # Add overhead doorway arch lintel in I1/I7 for clean visual framing (non-colliding high bar).
    sc = _effective_sc(scenario, params)
    if sc in ("I1_RequiredDoor", "I7_MultiStage"):
        dx = 2.20 if sc == "I1_RequiredDoor" else 2.00
        ET.SubElement(
            wb, "geom", name="door_lintel", type="box",
            pos=f"{dx:.3f} 0.06 1.24", size="0.09 0.72 0.09",
            material="furn_walnut", contype="0", conaffinity="0",
        )
    return items


def furn_footprints(scenario: str, params: dict[str, Any]) -> list[dict[str, Any]]:
    """Serialize furniture bounding footprints for bird's-eye plots."""
    return [
        {"name": n, "model": mid, "x": cx, "y": cy, "hx": hx, "hy": hy, "h": h}
        for n, mid, cx, cy, hx, hy, h, _yaw, _mat, _sc in room_furn_list(scenario, params)
    ]


def register_cc0_model(
    asset: ET.Element,
    wb: ET.Element,
    manifest: dict[str, Any],
    model_id: str,
    x: float,
    y: float,
    z: float,
    yaw_deg: float,
    scale: float,
    prefix: str,
    reg_meshes: set[str],
    reg_mats: set[str],
) -> None:
    """Register one Poly Haven CC0 model and attach group=2 visual geoms."""
    mdata = manifest.get("models", {}).get(model_id)
    if not mdata:
        return
    stag = f"{int(round(scale * 100))}"
    yaw_r = math.radians(yaw_deg)
    for idx, part in enumerate(mdata["parts"]):
        mname = f"{part['mesh_name']}_s{stag}"
        mat_name = f"cc0_mat_{part['mesh_name']}"
        obj_p = (ASSETS_DIR / part["obj"]).resolve()
        if not obj_p.exists():
            continue
        if mname not in reg_meshes:
            reg_meshes.add(mname)
            ET.SubElement(
                asset, "mesh", name=mname, file=str(obj_p),
                inertia="shell", scale=f"{scale:.4f} {scale:.4f} {scale:.4f}",
            )
        if mat_name not in reg_mats:
            reg_mats.add(mat_name)
            m = part["material"]
            rgba = m.get("base_rgba", [0.85, 0.85, 0.85, 1.0])
            met = float(m.get("metallic", 0.0))
            rgh = float(m.get("roughness", 0.65))
            has_rgb = "rgb" in m and (ASSETS_DIR / m["rgb"]).exists()
            rgb_str = f"0.94 0.94 0.94 {rgba[3]:.3f}" if has_rgb else f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}"
            mat_el = ET.SubElement(
                asset, "material", name=mat_name, rgba=rgb_str,
                metallic=f"{met:.2f}", roughness=f"{rgh:.2f}",
            )
            for role in ("rgb", "normal", "orm"):
                rel = m.get(role)
                if not rel:
                    continue
                tp = (ASSETS_DIR / rel).resolve()
                if not tp.exists():
                    continue
                tname = f"cc0_tex_{part['mesh_name']}_{role}"
                ET.SubElement(asset, "texture", name=tname, type="2d", file=str(tp))
                ET.SubElement(mat_el, "layer", texture=tname, role=role)
        attrib = {
            "name": f"{prefix}_p{idx}",
            "type": "mesh",
            "mesh": mname,
            "pos": f"{x:.4f} {y:.4f} {z:.4f}",
            "material": mat_name,
            "group": "2",
            "contype": "0",
            "conaffinity": "0",
        }
        if abs(yaw_deg) > 1e-3:
            attrib["euler"] = f"0 0 {yaw_r:.5f}"
        ET.SubElement(wb, "geom", **attrib)
