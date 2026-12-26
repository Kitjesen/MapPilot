"""Non-destructive unified Asset Hub scanner, deduplicator, and index generator.

Scans all existing local LingTu asset roots plus newly added external assets under
`sim/library/asset_hub/01_*..11_*` without moving or deleting any source files.
Generates `catalog.json`, per-category `INDEX.md`, root `README.md`, and `ATTRIBUTIONS.md`.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import struct
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from PIL import Image

from sim.tools.asset_hub import (
    ASSET_HUB_DIR,
    BIOMES,
    CATALOG_PATH,
    CATEGORIES,
    CATEGORY_BY_ID,
    CATEGORY_IDS,
    REPO_ROOT,
    THUMBNAILS_DIR,
    ensure_hub_dirs,
    format_authors,
    format_bytes,
    humanize_name,
    normalize_license,
    slugify,
    to_repo_posix,
)

# ---------------------------------------------------------------------------
# Fast header-only geometry & resolution inspection (no Blender startup)
# ---------------------------------------------------------------------------

MODEL_EXTS = {".glb", ".gltf", ".obj", ".dae", ".fbx"}
HDRI_EXTS = {".exr", ".hdr"}
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".webp", ".tif", ".tiff"}
PREVIEW_FILENAMES = (
    "thumbnail.png",
    "thumbnail.jpg",
    "thumbnail.jpeg",
    "preview.png",
    "preview.jpg",
    "preview.jpeg",
    "thumb.png",
    "thumb.jpg",
    "thumb.jpeg",
    "render.png",
    "render.jpg",
    "thumbnails/1.png",
    "thumbnails/1.jpg",
    "thumbnails/1.jpeg",
    "thumbnails/2.png",
    "thumbnails/2.jpg",
)


def _gltf_json_counts(doc: dict[str, Any]) -> tuple[int | None, int | None]:
    accessors = doc.get("accessors") or []
    meshes = doc.get("meshes") or []
    if not meshes or not accessors:
        return None, None
    total_verts = 0
    total_tris = 0
    for mesh in meshes:
        for prim in mesh.get("primitives") or []:
            attrs = prim.get("attributes") or {}
            pos_idx = attrs.get("POSITION")
            pos_count = 0
            if isinstance(pos_idx, int) and 0 <= pos_idx < len(accessors):
                pos_count = int(accessors[pos_idx].get("count", 0))
                total_verts += pos_count
            mode = int(prim.get("mode", 4))
            idx_acc = prim.get("indices")
            if isinstance(idx_acc, int) and 0 <= idx_acc < len(accessors):
                elem_count = int(accessors[idx_acc].get("count", 0))
            else:
                elem_count = pos_count
            if mode == 4:  # TRIANGLES
                total_tris += elem_count // 3
            elif mode in (5, 6) and elem_count >= 3:  # TRIANGLE_STRIP / FAN
                total_tris += elem_count - 2
    return (total_tris or None), (total_verts or None)


def _parse_glb_stats(path: Path) -> tuple[int | None, int | None]:
    try:
        with path.open("rb") as fh:
            header = fh.read(20)
            if len(header) < 20 or header[:4] != b"glTF":
                return None, None
            chunk_len, chunk_type = struct.unpack("<II", header[12:20])
            if chunk_type != 0x4E4F534A:  # 'JSON'
                return None, None
            raw_json = fh.read(chunk_len)
        doc = json.loads(raw_json.decode("utf-8", errors="replace"))
        return _gltf_json_counts(doc)
    except Exception:
        return None, None


def _parse_gltf_stats(path: Path) -> tuple[int | None, int | None, str | None]:
    try:
        doc = json.loads(path.read_text(encoding="utf-8"))
        tris, verts = _gltf_json_counts(doc)
        res = _infer_res_from_name(path.name)
        if not res:
            for img in doc.get("images") or []:
                uri = img.get("uri")
                if uri and not uri.startswith("data:"):
                    tex_path = (path.parent / uri).resolve()
                    res = _image_resolution(tex_path)
                    if res:
                        break
        return tris, verts, res
    except Exception:
        return None, None, _infer_res_from_name(path.name)


def _parse_obj_stats(paths: list[Path]) -> tuple[int | None, int | None]:
    total_verts = 0
    total_tris = 0
    for path in paths:
        if not path.is_file():
            continue
        try:
            with path.open("rb") as fh:
                for line in fh:
                    if line.startswith(b"v "):
                        total_verts += 1
                    elif line.startswith(b"f "):
                        n = len(line.split()) - 1
                        if n >= 3:
                            total_tris += n - 2
        except Exception:
            continue
    return (total_tris or None), (total_verts or None)


def _parse_dae_stats(path: Path) -> tuple[int | None, int | None]:
    try:
        txt = path.read_text(encoding="utf-8", errors="ignore")
        tris = sum(int(m) for m in re.findall(r"<(?:triangles|polylist)[^>]*\bcount=\"(\d+)\"", txt))
        verts = sum(
            int(m) // 3
            for m in re.findall(r"<float_array[^>]*positions[^>]*\bcount=\"(\d+)\"", txt, flags=re.I)
        )
        return (tris or None), (verts or None)
    except Exception:
        return None, None


def _image_resolution(path: Path) -> str | None:
    if not path.is_file():
        return None
    try:
        with Image.open(path) as im:
            return f"{im.width}x{im.height}"
    except Exception:
        return None


def _parse_exr_resolution(path: Path) -> str | None:
    """Fast pure-Python OpenEXR header parser reading `dataWindow` box2i (<0.1ms)."""
    try:
        with path.open("rb") as fh:
            buf = fh.read(8192)
        if len(buf) < 16 or buf[:4] != b"\x76\x2f\x31\x01":
            return _infer_res_from_name(path.name)
        pos = 8
        n = len(buf)
        while pos < n:
            if buf[pos] == 0:
                break
            name_end = buf.find(b"\x00", pos)
            if name_end < 0:
                break
            attr_name = buf[pos:name_end].decode("ascii", errors="ignore")
            pos = name_end + 1
            type_end = buf.find(b"\x00", pos)
            if type_end < 0 or type_end + 5 > n:
                break
            attr_type = buf[pos:type_end].decode("ascii", errors="ignore")
            pos = type_end + 1
            attr_size = struct.unpack_from("<i", buf, pos)[0]
            pos += 4
            if attr_name == "dataWindow" and attr_type == "box2i" and attr_size == 16 and pos + 16 <= n:
                xmin, ymin, xmax, ymax = struct.unpack_from("<iiii", buf, pos)
                w, h = xmax - xmin + 1, ymax - ymin + 1
                if w > 0 and h > 0:
                    return f"{w}x{h}"
            pos += attr_size
    except Exception:
        pass
    return _infer_res_from_name(path.name)


def _parse_hdr_resolution(path: Path) -> str | None:
    """Fast Radiance .hdr header resolution parser."""
    try:
        with path.open("rb") as fh:
            head = fh.read(2048).decode("ascii", errors="ignore")
        m = re.search(r"[-+]Y\s+(\d+)\s+[-+]X\s+(\d+)", head)
        if m:
            return f"{m.group(2)}x{m.group(1)}"
    except Exception:
        pass
    return _infer_res_from_name(path.name)


def _infer_res_from_name(name: str) -> str | None:
    m = re.search(r"(?:^|[_\-\s])(1k|2k|4k|8k|16k)(?:$|[_\-\s.])", name, flags=re.I)
    if m:
        return m.group(1).upper()
    m2 = re.search(r"(\d{3,4}x\d{3,4})", name, flags=re.I)
    if m2:
        return m2.group(1).lower()
    return None


def _dir_size_bytes(directory: Path) -> int:
    total = 0
    for root, _, files in os.walk(directory):
        for fname in files:
            try:
                total += (Path(root) / fname).stat().st_size
            except OSError:
                pass
    return total


def _files_size_bytes(files: list[Path]) -> int:
    total = 0
    for f in files:
        try:
            if f.is_file():
                total += f.stat().st_size
        except OSError:
            pass
    return total


def _find_bundled_preview(directory: Path, explicit: str | None = None) -> Path | None:
    if explicit:
        cand = (directory / explicit).resolve()
        if cand.is_file():
            return cand
    for name in PREVIEW_FILENAMES:
        cand = directory / name
        if cand.is_file():
            return cand
    return None


# ---------------------------------------------------------------------------
# Category & Biome Classification
# ---------------------------------------------------------------------------

EXPLICIT_CATEGORIES: dict[str, str] = {
    # 01_vehicles
    "box_truck": "01_vehicles",
    "forklift": "01_vehicles",
    "exterior_delivery_truck": "01_vehicles",
    "factory_parked_car": "01_vehicles",
    "procedural_car_sedan": "01_vehicles",
    "procedural_car_suv": "01_vehicles",
    "procedural_car_hatch": "01_vehicles",
    # 02_humans_survivors
    "walking_person": "02_humans_survivors",
    # 03_buildings_structures
    "service_door": "03_buildings_structures",
    "modular_chainlink_fence": "03_buildings_structures",
    "modular_factory_facade": "03_buildings_structures",
    "exterior_entry_gate": "03_buildings_structures",
    "exterior_facade_services": "03_buildings_structures",
    "exterior_guardhouse": "03_buildings_structures",
    "exterior_loading_bay": "03_buildings_structures",
    "factory_workshop_stairwell": "03_buildings_structures",
    "factory_workshop_building_shell": "03_buildings_structures",
    "stairwell_v9": "03_buildings_structures",
    "two_story_v14": "03_buildings_structures",
    # 04_rubble_destruction
    "rock_09": "04_rubble_destruction",
    "boulder_01": "04_rubble_destruction",
    "old_tyre": "04_rubble_destruction",
    # 05_emergency_rescue
    "concrete_road_barrier": "05_emergency_rescue",
    "concrete_road_barrier_02": "05_emergency_rescue",
    "flood_lights": "05_emergency_rescue",
    "portable_generator": "05_emergency_rescue",
    "ladder_sectioned_01": "05_emergency_rescue",
    "wetfloorsign_01": "05_emergency_rescue",
    "security_light": "05_emergency_rescue",
    "fire_alarm": "05_emergency_rescue",
    "korean_fire_extinguisher_01": "05_emergency_rescue",
    "first_aid": "05_emergency_rescue",
    "hard_hat": "05_emergency_rescue",
    "traffic_cone": "05_emergency_rescue",
    # 06_street_urban
    "boom_barrier": "06_street_urban",
    "fire_hydrant": "06_street_urban",
    "waste_container": "06_street_urban",
    "utility_box_01": "06_street_urban",
    "metal_trash_can": "06_street_urban",
    "modular_electricity_poles": "06_street_urban",
    "painted_wooden_bench": "06_street_urban",
    "street_lamp_01": "06_street_urban",
    "street_lamp_02": "06_street_urban",
    "trashbag": "06_street_urban",
    "water_manhole_cover": "06_street_urban",
    "exterior_street_light": "06_street_urban",
    # 07_industrial_indoor
    "electrical_cabinet": "07_industrial_indoor",
    "hvac": "07_industrial_indoor",
    "ph_barrel": "07_industrial_indoor",
    "ph_industrial_pipes": "07_industrial_indoor",
    "ph_storage_cart": "07_industrial_indoor",
    "pipe_valve": "07_industrial_indoor",
    "barrel_01": "07_industrial_indoor",
    "barrel_02": "07_industrial_indoor",
    "barrel_03": "07_industrial_indoor",
    "caged_hanging_light": "07_industrial_indoor",
    "industrial_storage_cart": "07_industrial_indoor",
    "modular_industrial_pipes_01": "07_industrial_indoor",
    "plastic_container": "07_industrial_indoor",
    "plastic_crate_02": "07_industrial_indoor",
    "exterior_aircon_unit": "07_industrial_indoor",
    "industrial_caged_sconce": "07_industrial_indoor",
    "industrial_pastic_container": "07_industrial_indoor",
    "metal_jerrycan": "07_industrial_indoor",
    "metal_jerrycan_green": "07_industrial_indoor",
    "metal_toolbox": "07_industrial_indoor",
    "modular_airduct_circular_01": "07_industrial_indoor",
    "modular_electric_cables": "07_industrial_indoor",
    "mounted_fluorescent_lights": "07_industrial_indoor",
    "old_military_compressor": "07_industrial_indoor",
    "old_military_crate": "07_industrial_indoor",
    "power_box_01": "07_industrial_indoor",
    "propane_tank": "07_industrial_indoor",
    "seeding_tray_01": "07_industrial_indoor",
    "small_lpg_tank": "07_industrial_indoor",
    "worn_metal_rack": "07_industrial_indoor",
    "wooden_crate_01": "07_industrial_indoor",
    "exterior_air_system": "07_industrial_indoor",
    "exterior_pallet_cargo": "07_industrial_indoor",
    "exterior_shipping_container": "07_industrial_indoor",
    "exterior_switchgear": "07_industrial_indoor",
    "factory_cnc_machinery": "07_industrial_indoor",
    "factory_warehouse_racks": "07_industrial_indoor",
    "factory_workstations": "07_industrial_indoor",
    "factory_upper_test_equipment": "07_industrial_indoor",
    "factory_ground_equipment": "07_industrial_indoor",
    "hand_truck": "07_industrial_indoor",
    # 08_vegetation_terrain
    "mountainside": "08_vegetation_terrain",
    "pine_tree_01": "08_vegetation_terrain",
    "fir_tree_01": "08_vegetation_terrain",
    "pine_sapling_medium": "08_vegetation_terrain",
    "jacaranda_tree": "08_vegetation_terrain",
    "tree_small_02": "08_vegetation_terrain",
    "root_cluster_01": "08_vegetation_terrain",
    "weed_plant_02": "08_vegetation_terrain",
    "bark_debris_01": "08_vegetation_terrain",
    "dead_tree_trunk": "08_vegetation_terrain",
    "dead_tree_trunk_02": "08_vegetation_terrain",
    "tree_stump_01": "08_vegetation_terrain",
    "exterior_shrub": "08_vegetation_terrain",
    "factory_exterior_tree": "08_vegetation_terrain",
    "factory_site_terrain_kit": "08_vegetation_terrain",
}


def _has_any_term(tokens: set[str], norm_text: str, terms: tuple[str, ...]) -> bool:
    for term in terms:
        if " " in term:
            if f" {term} " in norm_text:
                return True
        elif term in tokens:
            return True
    return False


def classify_category(slug: str, kind: str, name: str = "", tags: list[str] | None = None) -> str:
    """Assign one of the 11 canonical categories based on kind, explicit rules, and word-boundary terms."""
    if kind == "pbr_material":
        return "10_pbr_materials"
    if kind == "hdri":
        return "11_hdris_skies"
    if kind == "vdb_volume":
        return "09_vfx_pyro_vdb"

    key = slugify(slug)
    if key in EXPLICIT_CATEGORIES:
        return EXPLICIT_CATEGORIES[key]

    raw_hay = f"{key} {name.lower()} {' '.join(t.lower() for t in (tags or []))}"
    words = [w for w in re.split(r"[^a-z0-9]+", raw_hay) if w]
    tokens = set(words)
    norm_text = f" {' '.join(words)} "

    if _has_any_term(tokens, norm_text, ("ambulance", "fire truck", "fire engine", "sedan", "suv", "truck", "forklift", "vehicle", "bus", "car", "cars", "hatchback", "pickup", "wrecked car", "van", "police car")):
        return "01_vehicles"
    if _has_any_term(tokens, norm_text, ("human", "person", "survivor", "responder", "firefighter", "medic", "dummy", "pedestrian", "casualty", "makehuman")):
        return "02_humans_survivors"
    if _has_any_term(tokens, norm_text, ("facade", "guardhouse", "gate", "loading bay", "stairwell", "two story", "door", "doors", "building", "house", "bridge", "arch kit", "fence", "warehouse shell")):
        return "03_buildings_structures"
    if _has_any_term(tokens, norm_text, ("rock", "rocks", "boulder", "boulders", "cliff", "cliffs", "rubble", "debris", "collapsed", "ruin", "ruins", "crater", "wreckage", "tyre", "tire")):
        return "04_rubble_destruction"
    if _has_any_term(tokens, norm_text, ("flood light", "flood lights", "floodlight", "generator", "ladder", "extinguisher", "first aid", "stretcher", "cone", "barrier", "barriers", "wetfloorsign", "wet floor", "warning sign", "safety sign", "fire alarm", "hard hat", "rescue", "hazard", "emergency", "barricade", "medical")):
        return "05_emergency_rescue"
    if _has_any_term(tokens, norm_text, ("street lamp", "street light", "traffic light", "road sign", "electricity poles", "utility pole", "utility box", "bench", "trash", "trashbag", "dumpster", "waste container", "hydrant", "manhole", "street seating", "bollard", "bollards", "bus stop", "mailbox")):
        return "06_street_urban"
    if _has_any_term(tokens, norm_text, ("tree", "trees", "pine", "fir", "grass", "weed", "shrub", "fern", "stump", "root cluster", "trunk", "bark", "mountain", "mountainside", "plant", "botany", "calathea", "anthurium", "pachira", "foliage", "bush", "hedge")):
        return "08_vegetation_terrain"
    return "07_industrial_indoor"


def infer_biomes(category: str, slug: str, tags: list[str], used_in_disaster: bool) -> list[str]:
    """Assign relevant biome tags from B1..B8 using word-boundary tokens."""
    raw_hay = f"{slug.lower()} {' '.join(t.lower() for t in tags)}"
    words = [w for w in re.split(r"[^a-z0-9]+", raw_hay) if w]
    tokens = set(words)
    norm_text = f" {' '.join(words)} "
    biomes: list[str] = []

    def add(b: str) -> None:
        if b not in biomes:
            biomes.append(b)

    if category == "01_vehicles":
        add("B1")
        if _has_any_term(tokens, norm_text, ("forklift", "delivery", "truck", "cargo")):
            add("B3")
        else:
            add("B2")
        if _has_any_term(tokens, norm_text, ("ambulance", "fire", "rescue", "wreck")):
            add("B8")
    elif category == "02_humans_survivors":
        add("B1")
        add("B2")
        add("B4")
        add("B8")
    elif category == "03_buildings_structures":
        if _has_any_term(tokens, norm_text, ("factory", "industrial", "loading", "warehouse", "guardhouse", "service door")):
            add("B3")
        add("B1")
        if _has_any_term(tokens, norm_text, ("stairwell", "two story", "indoor")):
            add("B4")
    elif category == "04_rubble_destruction":
        if "moon" in tokens:
            add("B7")
        elif _has_any_term(tokens, norm_text, ("coast", "coastal", "cliff")):
            add("B6")
        elif "namaqualand" in tokens:
            add("B6")
            add("B7")
        else:
            add("B1")
            add("B6")
        if _has_any_term(tokens, norm_text, ("rubble", "debris", "collapsed", "tyre", "boulder", "rock 09")):
            add("B1")
            add("B8")
    elif category == "05_emergency_rescue":
        add("B1")
        add("B8")
        if _has_any_term(tokens, norm_text, ("wetfloorsign", "fire alarm", "extinguisher", "first aid", "hard hat")):
            add("B3")
            add("B4")
        else:
            add("B3")
    elif category == "06_street_urban":
        add("B1")
        add("B2")
        if _has_any_term(tokens, norm_text, ("hydrant", "waste", "barrier", "utility")):
            add("B3")
    elif category == "07_industrial_indoor":
        if _has_any_term(tokens, norm_text, ("office", "office floor", "sofa", "chair", "table", "lamp", "laptop", "vase", "book", "coffee", "tea", "clock", "copier", "clipboard", "chalkboard", "stapler", "kettle", "pillow", "pillows", "binder", "cabinet", "shelf", "shelves", "mon", "indoor")):
            add("B4")
        else:
            add("B3")
            if _has_any_term(tokens, norm_text, ("barrel", "crate", "tank", "propane", "lpg", "jerrycan", "cable", "container")):
                add("B1")
                add("B8")
    elif category == "08_vegetation_terrain":
        if _has_any_term(tokens, norm_text, ("potted", "anthurium", "calathea", "pachira")):
            add("B4")
            add("B2")
        elif _has_any_term(tokens, norm_text, ("mountain", "mountainside")):
            add("B5")
            add("B6")
        else:
            add("B2")
            add("B5")
            if used_in_disaster:
                add("B1")
    elif category == "09_vfx_pyro_vdb":
        add("B8")
        add("B1")
        add("B3")
    elif category == "10_pbr_materials":
        if _has_any_term(tokens, norm_text, ("snow", "sand", "cracked red")):
            add("B7")
        elif _has_any_term(tokens, norm_text, ("cliff", "coast", "rock", "rocks", "gravel", "mud")):
            add("B5")
            add("B6")
        elif _has_any_term(tokens, norm_text, ("walnut", "leather", "fabric", "denim", "parquet", "laminate", "marble", "oak", "terrazzo", "beige wall", "caban", "floor tiles")):
            add("B4")
        elif _has_any_term(tokens, norm_text, ("hangar", "metal sheet", "concrete floor")):
            add("B3")
            add("B1")
        elif _has_any_term(tokens, norm_text, ("rubble", "debris", "charred", "cracked", "plaster", "brick", "bricks", "asphalt", "sidewalk", "curb", "road")):
            add("B1")
            add("B8")
        else:
            add("B1")
            add("B2")
    elif category == "11_hdris_skies":
        if _has_any_term(tokens, norm_text, ("factory", "industrial")):
            add("B3")
            add("B1")
        elif _has_any_term(tokens, norm_text, ("forest", "meadow", "mountain", "pizzo")):
            add("B5")
            add("B6")
        elif _has_any_term(tokens, norm_text, ("sunset", "dusk", "night", "wreck")):
            add("B1")
            add("B8")
        elif _has_any_term(tokens, norm_text, ("cliff", "coast")):
            add("B6")
        else:
            add("B1")
            add("B2")

    return sorted(biomes) if biomes else ["B1"]


# ---------------------------------------------------------------------------
# Disaster World v8 usage loader
# ---------------------------------------------------------------------------

def _load_disaster_v8_usage(repo_root: Path) -> tuple[set[str], set[str]]:
    """Return normalized repo-relative file paths & parent asset dirs used by disaster_world."""
    tpl_path = repo_root / "sim" / "output" / "disaster_world" / "_asset_cache" / "asset_templates.json"
    used_files: set[str] = set()
    used_dirs: set[str] = set()
    if not tpl_path.is_file():
        return used_files, used_dirs

    def _collect(val: Any) -> None:
        if isinstance(val, dict):
            for v in val.values():
                _collect(v)
        elif isinstance(val, list):
            for v in val:
                _collect(v)
        elif isinstance(val, str) and ("/" in val or "\\" in val):
            p = Path(val)
            try:
                rel = p.resolve().relative_to(repo_root.resolve()).as_posix().lower()
            except Exception:
                norm = val.replace("\\", "/")
                idx = norm.lower().find("/lingtu/")
                rel = norm[idx + 8 :].lower() if idx >= 0 else norm.lower()
            used_files.add(rel)
            if p.is_dir():
                used_dirs.add(rel)
            else:
                parent = str(Path(rel).parent.as_posix()).lower()
                if parent and parent != ".":
                    used_dirs.add(parent)

    try:
        _collect(json.loads(tpl_path.read_text(encoding="utf-8")))
    except Exception:
        pass
    return used_files, used_dirs


def _is_used_in_disaster(
    primary_path: str,
    root_dir: str,
    maps: dict[str, str],
    used_files: set[str],
    used_dirs: set[str],
) -> bool:
    p_low = primary_path.lower()
    if p_low in used_files:
        return True
    for m_path in maps.values():
        if m_path.lower() in used_files:
            return True
    # Check pbr_1024 directory match specifically
    r_low = root_dir.lower()
    if r_low.endswith("disaster_world/_asset_cache/pbr_1024") and r_low in used_dirs:
        return True
    return False


# ---------------------------------------------------------------------------
# PBR map channel normalization
# ---------------------------------------------------------------------------

def _normalize_map_key(raw_key: str) -> str | None:
    k = raw_key.strip().lower()
    if k in ("albedo", "diff", "diffuse", "base", "basecolor", "base_color", "color", "col", "rgb", "alb"):
        return "albedo"
    if k in ("normal", "nor", "nor_gl", "nor_dx", "normal_gl", "normal_dx", "nrm", "bump"):
        return "normal"
    if k in ("roughness", "rough", "rgh"):
        return "roughness"
    if k in ("displacement", "disp", "height", "bump_height"):
        return "displacement"
    if k in ("orm", "arm", "ao_rough_metal", "packed"):
        return "orm"
    if k in ("ao", "occlusion", "ambient_occlusion"):
        return "ao"
    if k in ("metallic", "metal", "metalness"):
        return "metallic"
    if k in ("emissive", "emission"):
        return "emissive"
    if k in ("opacity", "alpha"):
        return "opacity"
    return None


def _detect_pbr_maps_in_dir(directory: Path, prefix: str | None = None) -> dict[str, Path]:
    """Detect PBR texture channels in a directory, optionally filtered by filename prefix."""
    found: dict[str, Path] = {}
    if not directory.is_dir():
        return found
    for f in sorted(directory.iterdir()):
        if not f.is_file() or f.suffix.lower() not in IMAGE_EXTS:
            continue
        stem = f.stem.lower()
        if prefix and not stem.startswith(prefix.lower()):
            continue
        # Skip previews/thumbnails
        if stem in ("preview", "thumbnail", "thumb", "render"):
            continue
        if any(tok in stem for tok in ("_diff", "_diffuse", "_albedo", "_basecolor", "_color", "_col", "_base", "_rgb", "_alb")):
            found.setdefault("albedo", f)
        elif any(tok in stem for tok in ("_nor_gl", "_normal_gl", "_normal", "_nor_dx", "_nor", "_nrm")):
            # Prefer OpenGL normal over DX if both exist
            if "normal" not in found or "_gl" in stem:
                found["normal"] = f
        elif any(tok in stem for tok in ("_rough", "_roughness", "_rgh")):
            found.setdefault("roughness", f)
        elif any(tok in stem for tok in ("_disp", "_displacement", "_height")):
            found.setdefault("displacement", f)
        elif any(tok in stem for tok in ("_orm", "_arm")):
            found.setdefault("orm", f)
        elif any(tok in stem for tok in ("_ao", "_occlusion")):
            found.setdefault("ao", f)
        elif any(tok in stem for tok in ("_metal", "_metallic")):
            found.setdefault("metallic", f)
    return found


# ---------------------------------------------------------------------------
# Asset record factory
# ---------------------------------------------------------------------------

def _make_record(
    *,
    asset_id: str,
    name: str,
    category: str,
    kind: str,
    fmt: str,
    primary_path: str,
    root_dir: str,
    size_bytes: int,
    source: str,
    origin: str,
    used_in_disaster_v8: bool,
    license_str: str = "CC0-1.0",
    author: str = "",
    source_url: str = "",
    biomes: list[str] | None = None,
    tags: list[str] | None = None,
    maps: dict[str, str] | None = None,
    has_physics_xml: bool = False,
    triangles: int | None = None,
    vertices: int | None = None,
    resolution: str | None = None,
    dedup_key: str | None = None,
    priority: int = 50,
    bundled_preview: str | None = None,
    variant_paths: list[str] | None = None,
) -> dict[str, Any]:
    clean_tags = sorted({t.strip().lower() for t in (tags or []) if t and t.strip()})
    valid_biomes = [b for b in (biomes or []) if b in BIOMES]
    if not valid_biomes:
        valid_biomes = infer_biomes(category, asset_id, clean_tags, used_in_disaster_v8)
    return {
        "id": slugify(asset_id),
        "name": name.strip() or humanize_name(asset_id),
        "category": category if category in CATEGORY_BY_ID else "07_industrial_indoor",
        "kind": kind,
        "format": fmt.lower().lstrip("."),
        "primary_path": primary_path,
        "root_dir": root_dir,
        "size_bytes": int(size_bytes),
        "source": source,
        "origin": origin,
        "used_in_disaster_v8": bool(used_in_disaster_v8),
        "license": normalize_license(license_str),
        "author": author.strip(),
        "source_url": source_url.strip(),
        "biomes": sorted(set(valid_biomes)),
        "tags": clean_tags,
        "maps": dict(maps or {}),
        "has_physics_xml": bool(has_physics_xml),
        "stats": {
            "triangles": triangles,
            "vertices": vertices,
            "resolution": resolution,
        },
        "thumbnail": None,
        "duplicate_paths": list(variant_paths or []),
        # Internal fields stripped before writing catalog.json (except bundled_preview kept for thumbnails.py)
        "_dedup_key": dedup_key,
        "_priority": priority,
        "_bundled_preview": bundled_preview,
    }


# ---------------------------------------------------------------------------
# Individual Root Scanners
# ---------------------------------------------------------------------------

def _semver_key(v: str) -> tuple[int, ...]:
    nums = [int(x) for x in re.findall(r"\d+", v)]
    return tuple(nums) if nums else (0,)


def _scan_industrial(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    base = repo_root / "sim" / "library" / "industrial"
    if not base.is_dir():
        return []
    records: list[dict[str, Any]] = []
    for asset_dir in sorted(p for p in base.iterdir() if p.is_dir()):
        ver_dirs = [d for d in asset_dir.iterdir() if d.is_dir() and (d / "model.glb").is_file()]
        if not ver_dirs:
            continue
        active = [d for d in ver_dirs if not (d / "RETIRED.md").is_file()]
        chosen = sorted(active or ver_dirs, key=lambda d: _semver_key(d.name))[-1]
        model_path = chosen / "model.glb"
        meta: dict[str, Any] = {}
        if (chosen / "asset.json").is_file():
            try:
                meta = json.loads((chosen / "asset.json").read_text(encoding="utf-8"))
            except Exception:
                meta = {}
        slug = asset_dir.name
        title_cn = str(meta.get("title") or "").strip()
        en_name = humanize_name(slug.removeprefix("ph_"))
        name = f"{title_cn} ({en_name})" if title_cn else en_name
        src_meta = meta.get("source") if isinstance(meta.get("source"), dict) else {}
        provider = str(src_meta.get("provider") or "").strip()
        lic = src_meta.get("license") or ("CC0-1.0" if provider.lower() == "poly haven" else "Internal")
        author = format_authors(src_meta.get("authors")) or provider or "LingTu"
        source_url = str(src_meta.get("source_url") or "").strip()
        tris, verts = _parse_glb_stats(model_path)
        if tris is None and isinstance(meta.get("geometry"), dict):
            tris = meta["geometry"].get("triangles")
        res = src_meta.get("resolution")
        if isinstance(res, str):
            res = res.upper()
        preview = _find_bundled_preview(chosen, meta.get("preview"))
        primary_rel = to_repo_posix(model_path, repo_root)
        root_rel = to_repo_posix(chosen, repo_root)
        has_phys = (chosen / "physics.xml").is_file()
        tags = ["industrial", "glb"]
        if isinstance(meta.get("category"), str):
            tags.append(meta["category"])
        if has_phys:
            tags.append("mujoco_physics")
        if provider:
            tags.append(slugify(provider))
        cat = classify_category(slug, "model_3d", name, tags)
        used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
        # Keep conditioned industrial GLBs distinct from raw Poly Haven glTF sources
        records.append(
            _make_record(
                asset_id=f"ind_{slug}",
                name=name,
                category=cat,
                kind="model_3d",
                fmt="glb",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=_dir_size_bytes(chosen),
                source="lingtu_industrial",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str=lic,
                author=author,
                source_url=source_url,
                tags=tags,
                has_physics_xml=has_phys,
                triangles=tris,
                vertices=verts,
                resolution=res,
                dedup_key=f"lingtu_industrial:{slug}",
                priority=85,
                bundled_preview=to_repo_posix(preview, repo_root) if preview else None,
            )
        )
    return records


def _pick_res_dir(asset_dir: Path) -> Path:
    res_order = {"8k": 4, "4k": 3, "2k": 2, "1k": 1}
    subdirs = [d for d in asset_dir.iterdir() if d.is_dir() and d.name.lower() in res_order]
    if subdirs:
        return sorted(subdirs, key=lambda d: res_order[d.name.lower()])[-1]
    return asset_dir


def _read_json_safe(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _scan_polyhaven_tree(
    repo_root: Path,
    models_root: Path | None,
    textures_root: Path | None,
    hdris_root: Path | None,
    used_files: set[str],
    used_dirs: set[str],
    base_priority: int,
) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []

    # 1. Models
    if models_root and models_root.is_dir():
        for entry in sorted(p for p in models_root.iterdir() if p.is_dir()):
            if entry.name.lower() in ("hdris", "textures", "models"):
                continue
            work_dir = _pick_res_dir(entry)
            gltfs = sorted(work_dir.glob("*.gltf")) + sorted(work_dir.glob("*.glb"))
            if not gltfs:
                continue
            primary = gltfs[0]
            src_json = _read_json_safe(work_dir / "source.json")
            ph_id = str(src_json.get("id") or src_json.get("asset_id") or entry.name)
            name = str(src_json.get("name") or humanize_name(ph_id))
            author = format_authors(src_json.get("authors")) or "Poly Haven"
            source_url = str(src_json.get("source_url") or f"https://polyhaven.com/a/{ph_id}")
            lic = str(src_json.get("license") or "CC0-1.0")
            if primary.suffix.lower() == ".gltf":
                tris, verts, res = _parse_gltf_stats(primary)
            else:
                tris, verts = _parse_glb_stats(primary)
                res = _infer_res_from_name(primary.name)
            res = str(src_json.get("resolution") or res or work_dir.name).upper() if (src_json.get("resolution") or res) else None
            primary_rel = to_repo_posix(primary, repo_root)
            root_rel = to_repo_posix(work_dir, repo_root)
            res_bonus = {"8K": 8, "4K": 6, "2K": 4, "1K": 1}.get(res or "", 0)
            tags = ["polyhaven", "cc0", "photogrammetry"]
            if res:
                tags.append(res.lower())
            cat = classify_category(ph_id, "model_3d", name, tags)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            preview = _find_bundled_preview(work_dir) or _find_bundled_preview(entry)
            records.append(
                _make_record(
                    asset_id=ph_id,
                    name=name,
                    category=cat,
                    kind="model_3d",
                    fmt=primary.suffix.lstrip("."),
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_dir_size_bytes(work_dir),
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str=lic,
                    author=author,
                    source_url=source_url,
                    tags=tags,
                    triangles=tris,
                    vertices=verts,
                    resolution=res,
                    dedup_key=f"model_3d:{slugify(ph_id)}",
                    priority=base_priority + res_bonus,
                    bundled_preview=to_repo_posix(preview, repo_root) if preview else None,
                )
            )

    # 2. Textures (PBR materials)
    if textures_root and textures_root.is_dir():
        for entry in sorted(p for p in textures_root.iterdir() if p.is_dir()):
            work_dir = _pick_res_dir(entry)
            found_maps = _detect_pbr_maps_in_dir(work_dir)
            if not found_maps:
                continue
            src_json = _read_json_safe(work_dir / "source.json")
            ph_id = str(src_json.get("asset_id") or src_json.get("id") or entry.name)
            name = str(src_json.get("name") or humanize_name(ph_id))
            author = format_authors(src_json.get("authors")) or "Poly Haven"
            source_url = str(src_json.get("source_url") or f"https://polyhaven.com/a/{ph_id}")
            lic = str(src_json.get("license") or "CC0-1.0")
            maps_rel = {k: to_repo_posix(v, repo_root) for k, v in found_maps.items()}
            primary_file = found_maps.get("albedo") or next(iter(found_maps.values()))
            primary_rel = to_repo_posix(primary_file, repo_root)
            root_rel = to_repo_posix(work_dir, repo_root)
            res = _image_resolution(primary_file) or _infer_res_from_name(primary_file.name)
            res_tag = str(src_json.get("resolution") or _infer_res_from_name(work_dir.name) or "").lower()
            res_bonus = {"8k": 8, "4k": 6, "2k": 4, "1k": 1}.get(res_tag, 0) + len(maps_rel)
            tags = ["polyhaven", "cc0", "pbr"]
            if res_tag:
                tags.append(res_tag)
            used = _is_used_in_disaster(primary_rel, root_rel, maps_rel, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"pbr_{ph_id}",
                    name=name,
                    category="10_pbr_materials",
                    kind="pbr_material",
                    fmt="pbr",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_dir_size_bytes(work_dir),
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str=lic,
                    author=author,
                    source_url=source_url,
                    tags=tags,
                    maps=maps_rel,
                    resolution=res,
                    dedup_key=f"pbr_material:{slugify(ph_id)}",
                    priority=base_priority + res_bonus,
                )
            )

    # 3. HDRIs
    if hdris_root and hdris_root.is_dir():
        for entry in sorted(p for p in hdris_root.iterdir() if p.is_dir()):
            work_dir = _pick_res_dir(entry)
            exrs = sorted(work_dir.glob("*.exr")) + sorted(work_dir.glob("*.hdr"))
            if not exrs:
                continue
            primary = exrs[0]
            src_json = _read_json_safe(work_dir / "source.json")
            ph_id = str(src_json.get("asset_id") or src_json.get("id") or entry.name)
            name = str(src_json.get("name") or humanize_name(ph_id))
            author = format_authors(src_json.get("authors")) or "Poly Haven"
            source_url = str(src_json.get("source_url") or f"https://polyhaven.com/a/{ph_id}")
            lic = str(src_json.get("license") or "CC0-1.0")
            res = _parse_exr_resolution(primary) if primary.suffix.lower() == ".exr" else _parse_hdr_resolution(primary)
            res_tag = str(src_json.get("resolution") or _infer_res_from_name(primary.name) or "").lower()
            res_bonus = {"8k": 8, "4k": 6, "2k": 4, "1k": 1}.get(res_tag, 0)
            primary_rel = to_repo_posix(primary, repo_root)
            root_rel = to_repo_posix(work_dir, repo_root)
            tags = ["polyhaven", "cc0", "hdri", "sky"]
            if res_tag:
                tags.append(res_tag)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"hdri_{ph_id}",
                    name=name,
                    category="11_hdris_skies",
                    kind="hdri",
                    fmt=primary.suffix.lstrip("."),
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_dir_size_bytes(work_dir),
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str=lic,
                    author=author,
                    source_url=source_url,
                    tags=tags,
                    resolution=res,
                    dedup_key=f"hdri:{slugify(ph_id)}",
                    priority=base_priority + res_bonus,
                )
            )

    return records


def _scan_factory_workshop(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    """Group factory_workshop/2.0.0/visual/native OBJs cleanly by asset/kit instead of raw subparts."""
    base = repo_root / "sim" / "packages" / "worlds" / "factory_workshop" / "2.0.0" / "visual" / "native"
    if not base.is_dir():
        return []

    objs = sorted(base.glob("*.obj"))
    if not objs:
        return []

    groups: dict[str, list[Path]] = defaultdict(list)
    group_meta: dict[str, tuple[str, str, list[str]]] = {}

    for obj in objs:
        stem = obj.stem
        if stem.startswith("exterior_parked_car"):
            gid = "factory_parked_car"
            group_meta[gid] = ("Factory Parked Car (3 Color Variants)", "01_vehicles", ["factory_workshop", "vehicle", "car"])
        elif stem.startswith("exterior_tree"):
            gid = "factory_exterior_tree"
            group_meta[gid] = ("Factory Exterior Tree (2 Variants)", "08_vegetation_terrain", ["factory_workshop", "tree", "vegetation"])
        elif stem.startswith("exterior_"):
            clean = re.sub(r"_\d+$", "", stem)
            gid = clean
            label = humanize_name(clean.removeprefix("exterior_"))
            cat = classify_category(clean, "model_3d", label, ["factory_workshop"])
            group_meta[gid] = (f"Factory {label}", cat, ["factory_workshop", "exterior"])
        elif stem in ("stair_A", "stair_B"):
            gid = "factory_workshop_stairwell"
            group_meta[gid] = ("Factory Workshop Stairwell Kit (A/B)", "03_buildings_structures", ["factory_workshop", "stairwell", "structure"])
        elif stem in ("exterior", "roof", "structure", "ground_slab", "upper_slab") or stem.startswith("shell_"):
            gid = "factory_workshop_building_shell"
            group_meta[gid] = ("Factory Workshop Building Shell", "03_buildings_structures", ["factory_workshop", "building", "structure"])
        elif stem.startswith("retained_cnc_") or stem == "retained_machines":
            gid = "factory_cnc_machinery"
            group_meta[gid] = ("Factory CNC Machinery Suite", "07_industrial_indoor", ["factory_workshop", "cnc", "machinery"])
        elif stem == "retained_warehouse":
            gid = "factory_warehouse_racks"
            group_meta[gid] = ("Factory Warehouse Racks & Storage", "07_industrial_indoor", ["factory_workshop", "warehouse", "rack"])
        elif stem == "retained_workstations":
            gid = "factory_workstations"
            group_meta[gid] = ("Factory Industrial Workstations", "07_industrial_indoor", ["factory_workshop", "workstation"])
        elif stem.startswith("upper_"):
            gid = "factory_upper_test_equipment"
            group_meta[gid] = ("Factory Upper Metrology & Test Cell", "07_industrial_indoor", ["factory_workshop", "metrology", "equipment"])
        elif stem in ("ground_equipment", "retained_services"):
            gid = "factory_ground_equipment"
            group_meta[gid] = ("Factory Ground Equipment & Services", "07_industrial_indoor", ["factory_workshop", "equipment"])
        elif stem.startswith("site_"):
            gid = "factory_site_terrain_kit"
            group_meta[gid] = ("Factory Site Paving & Groundcover Kit", "08_vegetation_terrain", ["factory_workshop", "terrain", "paving"])
        else:
            continue
        groups[gid].append(obj)

    records: list[dict[str, Any]] = []
    root_rel = to_repo_posix(base, repo_root)
    for gid, files in sorted(groups.items()):
        files_sorted = sorted(files)
        primary = files_sorted[0]
        related_files: list[Path] = []
        for f in files_sorted:
            related_files.append(f)
            png = f.with_suffix(".png")
            if png.is_file():
                related_files.append(png)
        tris, verts = _parse_obj_stats(files_sorted)
        res = _image_resolution(primary.with_suffix(".png"))
        title, cat, tags = group_meta[gid]
        primary_rel = to_repo_posix(primary, repo_root)
        variants = [to_repo_posix(f, repo_root) for f in files_sorted[1:]]
        used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
        records.append(
            _make_record(
                asset_id=gid,
                name=title,
                category=cat,
                kind="model_3d",
                fmt="obj",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=_files_size_bytes(related_files),
                source="factory_workshop",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str="Internal",
                author="LingTu Sim",
                tags=tags,
                triangles=tris,
                vertices=verts,
                resolution=res,
                dedup_key=f"factory_workshop:{gid}",
                priority=45,
                variant_paths=variants,
            )
        )
    return records


def _scan_office_floor(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    base = repo_root / "sim" / "packages" / "worlds" / "office_floor_3000m2" / "assets"
    if not base.is_dir():
        return []
    records: list[dict[str, Any]] = []
    manifest = _read_json_safe(base / "assets_manifest.json")

    # 1. Poly Haven CC0 models converted to grouped OBJ subparts
    models_map = manifest.get("models") if isinstance(manifest.get("models"), dict) else {}
    for model_id, entry in sorted(models_map.items()):
        parts = entry.get("parts") or []
        part_objs = [base / p["obj"] for p in parts if isinstance(p, dict) and p.get("obj") and (base / p["obj"]).is_file()]
        if not part_objs:
            continue
        related: list[Path] = list(part_objs)
        first_tex: Path | None = None
        for p in parts:
            mat = p.get("material") if isinstance(p, dict) else {}
            if isinstance(mat, dict):
                for tk in ("rgb", "normal", "orm"):
                    tv = mat.get(tk)
                    if tv and (base / tv).is_file():
                        tp = base / tv
                        related.append(tp)
                        if tk == "rgb" and first_tex is None:
                            first_tex = tp
        tris = sum(int(p.get("tris", 0)) for p in parts if isinstance(p, dict)) or None
        verts = sum(int(p.get("verts", 0)) for p in parts if isinstance(p, dict)) or None
        if tris is None:
            tris, verts = _parse_obj_stats(part_objs)
        res = _image_resolution(first_tex) if first_tex else None
        primary = part_objs[0]
        primary_rel = to_repo_posix(primary, repo_root)
        root_rel = to_repo_posix(primary.parent, repo_root)
        name = humanize_name(model_id)
        tags = ["office_floor", "polyhaven", "cc0", "indoor"]
        cat = classify_category(model_id, "model_3d", name, tags)
        used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
        records.append(
            _make_record(
                asset_id=model_id,
                name=name,
                category=cat,
                kind="model_3d",
                fmt="obj",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=_files_size_bytes(related),
                source="office_floor",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str="CC0-1.0",
                author="Poly Haven",
                source_url=f"https://polyhaven.com/a/{model_id}",
                tags=tags,
                triangles=tris,
                vertices=verts,
                resolution=res,
                dedup_key=f"model_3d:{slugify(model_id)}",
                priority=35,
                variant_paths=[to_repo_posix(p, repo_root) for p in part_objs[1:]],
            )
        )

    # 2. Custom multi-part meshes under assets/custom_meshes
    custom_dir = base / "custom_meshes"
    if custom_dir.is_dir():
        suffix_re = re.compile(r"_(body|trim|legs|top|drum|frame|dark|screen|stand|chrome|mesh|accent|chassis|cross|shell|stripe|face|rim)$")
        grouped: dict[str, list[Path]] = defaultdict(list)
        for obj in sorted(custom_dir.glob("*.obj")):
            stem = suffix_re.sub("", obj.stem)
            grouped[stem].append(obj)
        custom_titles = {
            "first_aid": "First Aid Kit",
            "hard_hat": "Safety Hard Hat",
            "traffic_cone": "Safety Traffic Cone",
            "server_rack": "Server Rack Cabinet",
            "cable_reel": "Industrial Cable Reel",
            "curved_mon": "Curved Desktop Monitor",
            "ergo_chair": "Ergonomic Office Chair",
            "espresso": "Espresso Machine",
            "boat_table": "Conference Boat Table",
            "exhibit": "Robot Exhibit Pedestal",
            "wall_clock": "Office Wall Clock (Custom)",
        }
        for stem, objs in sorted(grouped.items()):
            primary = objs[0]
            tris, verts = _parse_obj_stats(objs)
            primary_rel = to_repo_posix(primary, repo_root)
            root_rel = to_repo_posix(custom_dir, repo_root)
            aid = f"office_{stem}" if stem == "wall_clock" else stem
            name = custom_titles.get(stem, humanize_name(stem))
            tags = ["office_floor", "custom_mesh", "indoor"]
            cat = classify_category(stem, "model_3d", name, tags)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=aid,
                    name=name,
                    category=cat,
                    kind="model_3d",
                    fmt="obj",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_files_size_bytes(objs),
                    source="office_floor",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="Internal",
                    author="LingTu Sim",
                    tags=tags,
                    triangles=tris,
                    vertices=verts,
                    dedup_key=f"office_custom:{stem}",
                    priority=40,
                    variant_paths=[to_repo_posix(p, repo_root) for p in objs[1:]],
                )
            )

    # 3. Office PBR textures
    pbr_map = manifest.get("pbr_textures") if isinstance(manifest.get("pbr_textures"), dict) else {}
    for mat_id, entry in sorted(pbr_map.items()):
        if not isinstance(entry, dict):
            continue
        maps_rel: dict[str, str] = {}
        map_files: list[Path] = []
        for k, v in entry.items():
            if k == "id" or not isinstance(v, str):
                continue
            nk = _normalize_map_key(k)
            fp = base / v
            if nk and fp.is_file():
                maps_rel[nk] = to_repo_posix(fp, repo_root)
                map_files.append(fp)
        if not maps_rel:
            continue
        primary_file = (base / entry["rgb"]) if ("rgb" in entry and (base / entry["rgb"]).is_file()) else map_files[0]
        primary_rel = to_repo_posix(primary_file, repo_root)
        root_rel = to_repo_posix(primary_file.parent, repo_root)
        res = _image_resolution(primary_file)
        used = _is_used_in_disaster(primary_rel, root_rel, maps_rel, used_files, used_dirs)
        records.append(
            _make_record(
                asset_id=f"pbr_{mat_id}",
                name=humanize_name(mat_id),
                category="10_pbr_materials",
                kind="pbr_material",
                fmt="pbr",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=_files_size_bytes(map_files),
                source="office_floor",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str="CC0-1.0",
                author="Poly Haven",
                source_url=f"https://polyhaven.com/a/{mat_id}",
                tags=["office_floor", "polyhaven", "cc0", "pbr", "indoor"],
                maps=maps_rel,
                resolution=res,
                dedup_key=f"pbr_material:{slugify(mat_id)}",
                priority=35 + len(maps_rel),
            )
        )

    return records


def _scan_factory_park_surfaces(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    base = repo_root / "sim" / "packages" / "worlds" / "factory_park_hf" / "visual" / "surfaces"
    if not base.is_dir():
        return []
    src_data = _read_json_safe(base / "sources.json")
    grouped: dict[str, dict[str, Any]] = defaultdict(lambda: {"maps": {}, "files": [], "source_url": "", "license": "CC0-1.0"})
    for item in src_data.get("textures") or []:
        if not isinstance(item, dict):
            continue
        asset_name = item.get("asset")
        chan = _normalize_map_key(str(item.get("channel") or ""))
        fp = base / str(item.get("file") or "")
        if asset_name and chan and fp.is_file():
            grouped[asset_name]["maps"][chan] = to_repo_posix(fp, repo_root)
            grouped[asset_name]["files"].append(fp)
            if item.get("source"):
                grouped[asset_name]["source_url"] = str(item["source"])
            if item.get("license"):
                grouped[asset_name]["license"] = str(item["license"])

    records: list[dict[str, Any]] = []
    root_rel = to_repo_posix(base, repo_root)
    for mat_id, info in sorted(grouped.items()):
        maps_rel = info["maps"]
        files = info["files"]
        primary_rel = maps_rel.get("albedo") or next(iter(maps_rel.values()))
        primary_file = repo_root / primary_rel
        used = _is_used_in_disaster(primary_rel, root_rel, maps_rel, used_files, used_dirs)
        records.append(
            _make_record(
                asset_id=f"pbr_{mat_id}",
                name=humanize_name(mat_id),
                category="10_pbr_materials",
                kind="pbr_material",
                fmt="pbr",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=_files_size_bytes(files),
                source="polyhaven",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str=info["license"],
                author="Poly Haven",
                source_url=info["source_url"] or f"https://polyhaven.com/a/{mat_id}",
                tags=["factory_park_hf", "polyhaven", "cc0", "pbr"],
                maps=maps_rel,
                resolution=_image_resolution(primary_file),
                dedup_key=f"pbr_material:{slugify(mat_id)}",
                priority=52 + len(maps_rel),
            )
        )
    return records


def _scan_walking_person(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    base = repo_root / "sim" / "packages" / "scenarios" / "industrial_park_walking_person" / "physics" / "assets" / "walking_person"
    if not base.is_dir():
        return []
    objs = sorted(base.glob("*.obj"))
    if not objs:
        return []
    primary = (base / "body.obj") if (base / "body.obj").is_file() else objs[0]
    tris, verts = _parse_obj_stats(objs)
    primary_rel = to_repo_posix(primary, repo_root)
    root_rel = to_repo_posix(base, repo_root)
    res = _image_resolution(base / "skin_diffuse.png")
    used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
    return [
        _make_record(
            asset_id="walking_person",
            name="Walking Person / Survivor (MakeHuman)",
            category="02_humans_survivors",
            kind="model_3d",
            fmt="obj",
            primary_path=primary_rel,
            root_dir=root_rel,
            size_bytes=_dir_size_bytes(base),
            source="gazebo_fuel",
            origin="local_existing",
            used_in_disaster_v8=used,
            license_str="CC0-1.0",
            author="Open Robotics (OSRF) / MakeHuman",
            source_url="https://app.gazebosim.org/OpenRobotics/fuel/models/Walking%20person",
            tags=["human", "makehuman", "survivor", "pedestrian", "cc0"],
            triangles=tris,
            vertices=verts,
            resolution=res,
            dedup_key="model_3d:walking_person",
            priority=75,
            variant_paths=[to_repo_posix(o, repo_root) for o in objs if o != primary],
        )
    ]


def _scan_disaster_cache(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    cache = repo_root / "sim" / "output" / "disaster_world" / "_asset_cache"
    if not cache.is_dir():
        return []
    records: list[dict[str, Any]] = []

    # 1. polyhaven_disaster PBR sets
    dis_dir = cache / "polyhaven_disaster"
    if dis_dir.is_dir():
        manifest = _read_json_safe(dis_dir / "manifest.json")
        for role_dir in sorted(p for p in dis_dir.iterdir() if p.is_dir()):
            found_maps = _detect_pbr_maps_in_dir(role_dir)
            if not found_maps:
                continue
            role = role_dir.name
            m_entry = manifest.get(role) if isinstance(manifest.get(role), dict) else {}
            ph_slug = str(m_entry.get("slug") or role)
            maps_rel = {k: to_repo_posix(v, repo_root) for k, v in found_maps.items()}
            primary_file = found_maps.get("albedo") or next(iter(found_maps.values()))
            primary_rel = to_repo_posix(primary_file, repo_root)
            root_rel = to_repo_posix(role_dir, repo_root)
            used = _is_used_in_disaster(primary_rel, root_rel, maps_rel, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"pbr_{ph_slug}",
                    name=humanize_name(ph_slug),
                    category="10_pbr_materials",
                    kind="pbr_material",
                    fmt="pbr",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_dir_size_bytes(role_dir),
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="CC0-1.0",
                    author="Poly Haven",
                    source_url=f"https://polyhaven.com/a/{ph_slug}",
                    tags=["polyhaven", "disaster_cache", "cc0", "pbr", role],
                    maps=maps_rel,
                    resolution=_image_resolution(primary_file),
                    dedup_key=f"pbr_material:{slugify(ph_slug)}",
                    priority=45 + len(maps_rel),
                )
            )

    # 2. polyhaven_v6_models (and optional polyhaven_v7_trees)
    for sub_name in ("polyhaven_v6_models", "polyhaven_v7_trees"):
        v_dir = cache / sub_name
        if not v_dir.is_dir():
            continue
        for entry in sorted(p for p in v_dir.iterdir() if p.is_dir()):
            gltfs = sorted(entry.glob("*.gltf")) + sorted(entry.glob("*.glb"))
            if not gltfs:
                continue
            primary = gltfs[0]
            ph_id = entry.name
            if primary.suffix.lower() == ".gltf":
                tris, verts, res = _parse_gltf_stats(primary)
            else:
                tris, verts = _parse_glb_stats(primary)
                res = _infer_res_from_name(primary.name)
            primary_rel = to_repo_posix(primary, repo_root)
            root_rel = to_repo_posix(entry, repo_root)
            tags = ["polyhaven", "disaster_cache", "cc0"]
            if res:
                tags.append(res.lower())
            name = humanize_name(ph_id)
            cat = classify_category(ph_id, "model_3d", name, tags)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=ph_id,
                    name=name,
                    category=cat,
                    kind="model_3d",
                    fmt=primary.suffix.lstrip("."),
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_dir_size_bytes(entry),
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="CC0-1.0",
                    author="Poly Haven",
                    source_url=f"https://polyhaven.com/a/{ph_id}",
                    tags=tags,
                    triangles=tris,
                    vertices=verts,
                    resolution=res,
                    dedup_key=f"model_3d:{slugify(ph_id)}",
                    priority=50,
                )
            )

    # 3. Optional polyhaven_v7_hdri
    hdri_v7_dir = cache / "polyhaven_v7_hdri"
    if hdri_v7_dir.is_dir():
        for exr in sorted(hdri_v7_dir.glob("*.exr")) + sorted(hdri_v7_dir.glob("*.hdr")):
            stem = re.sub(r"_(1k|2k|4k|8k)$", "", exr.stem, flags=re.I)
            primary_rel = to_repo_posix(exr, repo_root)
            root_rel = to_repo_posix(hdri_v7_dir, repo_root)
            res = _parse_exr_resolution(exr) if exr.suffix.lower() == ".exr" else _parse_hdr_resolution(exr)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"hdri_{stem}",
                    name=humanize_name(stem),
                    category="11_hdris_skies",
                    kind="hdri",
                    fmt=exr.suffix.lstrip("."),
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=exr.stat().st_size,
                    source="polyhaven",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="CC0-1.0",
                    author="Poly Haven",
                    source_url=f"https://polyhaven.com/a/{stem}",
                    tags=["polyhaven", "disaster_cache", "hdri"],
                    resolution=res,
                    dedup_key=f"hdri:{slugify(stem)}",
                    priority=50,
                )
            )

    # 4. pyro_vdb volumes
    for vdb_dir_name in ("pyro_vdb_v8", "pyro_vdb_v7", "pyro_vdb"):
        vdb_dir = cache / vdb_dir_name
        if not vdb_dir.is_dir():
            continue
        for vdb in sorted(vdb_dir.glob("*.vdb")):
            primary_rel = to_repo_posix(vdb, repo_root)
            root_rel = to_repo_posix(vdb_dir, repo_root)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=vdb.stem,
                    name=f"Pyro Smoke/Fire Plume {vdb.stem.split('_')[-1]}",
                    category="09_vfx_pyro_vdb",
                    kind="vdb_volume",
                    fmt="vdb",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=vdb.stat().st_size,
                    source="openvdb",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="Internal",
                    author="LingTu Sim / OpenVDB",
                    tags=["pyro", "smoke", "fire", "vdb", "volume", "disaster_cache"],
                    dedup_key=f"vdb:{slugify(vdb.stem)}",
                    priority=60,
                )
            )
        break  # use the active pyro_vdb directory only

    # 5. pbr_1024 procedural PBR triplets (skip staging files starting with '_' or '.')
    pbr_dir = cache / "pbr_1024"
    if pbr_dir.is_dir():
        triplets: dict[str, dict[str, Path]] = defaultdict(dict)
        for img in sorted(pbr_dir.iterdir()):
            if not img.is_file() or img.name.startswith((".", "_")) or img.suffix.lower() not in IMAGE_EXTS:
                continue
            m = re.match(r"^(.+)_(alb|nrm|orm)$", img.stem)
            if not m:
                continue
            mat_key, chan_raw = m.group(1), m.group(2)
            chan = _normalize_map_key(chan_raw)
            if chan:
                triplets[mat_key][chan] = img
        root_rel = to_repo_posix(pbr_dir, repo_root)
        for mat_key, cmap in sorted(triplets.items()):
            maps_rel = {k: to_repo_posix(v, repo_root) for k, v in cmap.items()}
            primary_file = cmap.get("albedo") or next(iter(cmap.values()))
            primary_rel = to_repo_posix(primary_file, repo_root)
            used = _is_used_in_disaster(primary_rel, root_rel, maps_rel, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"pbr_proc_{mat_key}",
                    name=f"{humanize_name(mat_key)} (Procedural 1K)",
                    category="10_pbr_materials",
                    kind="pbr_material",
                    fmt="pbr",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_files_size_bytes(list(cmap.values())),
                    source="disaster_cache",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="Internal",
                    author="LingTu Procedural PBR",
                    tags=["procedural", "pbr", "disaster_cache", "1k"],
                    maps=maps_rel,
                    resolution=_image_resolution(primary_file) or "1024x1024",
                    dedup_key=f"pbr_proc:{slugify(mat_key)}",
                    priority=40,
                )
            )

    # 6. Procedural vehicles (car_sedan, car_suv, car_hatch)
    veh_dir = cache / "vehicles"
    if veh_dir.is_dir():
        veh_groups: dict[str, list[Path]] = defaultdict(list)
        for obj in sorted(veh_dir.glob("car_*.obj")):
            parts = obj.stem.split("_")
            if len(parts) >= 3:
                veh_groups[parts[1]].append(obj)
        root_rel = to_repo_posix(veh_dir, repo_root)
        for body_type, objs in sorted(veh_groups.items()):
            primary = next((o for o in objs if o.stem.endswith("_paint")), objs[0])
            tris, verts = _parse_obj_stats(objs)
            primary_rel = to_repo_posix(primary, repo_root)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"procedural_car_{body_type}",
                    name=f"Procedural {humanize_name(body_type)} (8-Part)",
                    category="01_vehicles",
                    kind="model_3d",
                    fmt="obj",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_files_size_bytes(objs),
                    source="disaster_cache",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="Internal",
                    author="LingTu Procedural",
                    tags=["vehicle", "car", body_type, "procedural", "disaster_cache"],
                    triangles=tris,
                    vertices=verts,
                    dedup_key=f"disaster_vehicle:{body_type}",
                    priority=45,
                    variant_paths=[to_repo_posix(o, repo_root) for o in objs if o != primary],
                )
            )

    # 7. Procedural trees (v0, v1, v2)
    tree_dir = cache / "trees"
    if tree_dir.is_dir():
        for v_dir in sorted(p for p in tree_dir.iterdir() if p.is_dir()):
            objs = sorted(v_dir.glob("*.obj"))
            if not objs:
                continue
            primary = next((o for o in objs if o.stem.endswith("_bark")), objs[0])
            tris, verts = _parse_obj_stats(objs)
            primary_rel = to_repo_posix(primary, repo_root)
            root_rel = to_repo_posix(v_dir, repo_root)
            used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
            records.append(
                _make_record(
                    asset_id=f"procedural_tree_{v_dir.name}",
                    name=f"Procedural Multi-Branch Tree ({v_dir.name.upper()})",
                    category="08_vegetation_terrain",
                    kind="model_3d",
                    fmt="obj",
                    primary_path=primary_rel,
                    root_dir=root_rel,
                    size_bytes=_files_size_bytes(objs),
                    source="disaster_cache",
                    origin="local_existing",
                    used_in_disaster_v8=used,
                    license_str="Internal",
                    author="LingTu Procedural",
                    tags=["tree", "vegetation", "procedural", "disaster_cache"],
                    triangles=tris,
                    vertices=verts,
                    dedup_key=f"disaster_tree:{v_dir.name}",
                    priority=45,
                    variant_paths=[to_repo_posix(o, repo_root) for o in objs if o != primary],
                )
            )

    return records


def _scan_subt_urban(repo_root: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    base = repo_root / "build" / "asset-research" / "subt-urban"
    if not base.is_dir():
        return []
    records: list[dict[str, Any]] = []
    root_rel = to_repo_posix(base, repo_root)
    for zpath in sorted(base.glob("*.zip")):
        meta = _read_json_safe(base / f"{zpath.stem}.source.json")
        name = str(meta.get("name") or humanize_name(zpath.stem))
        author = str(meta.get("owner") or "OpenRobotics")
        lic = str(meta.get("license_name") or "CC-BY-4.0")
        url = str(meta.get("url") or "")
        primary_rel = to_repo_posix(zpath, repo_root)
        tags = ["subt_urban", "gazebo_fuel", "archive", "building"]
        cat = classify_category(zpath.stem, "archive", name, tags)
        used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
        records.append(
            _make_record(
                asset_id=zpath.stem,
                name=name,
                category=cat,
                kind="archive",
                fmt="zip",
                primary_path=primary_rel,
                root_dir=root_rel,
                size_bytes=zpath.stat().st_size,
                source="gazebo_fuel",
                origin="local_existing",
                used_in_disaster_v8=used,
                license_str=lic,
                author=author,
                source_url=url,
                tags=tags,
                dedup_key=f"archive:{slugify(zpath.stem)}",
                priority=60,
            )
        )
    return records


# ---------------------------------------------------------------------------
# External New Asset Scanner (sim/library/asset_hub/01_*..11_*)
# ---------------------------------------------------------------------------

def _infer_kind_and_format(primary: Path | None, has_maps: bool, cat_id: str) -> tuple[str, str]:
    if primary is not None:
        ext = primary.suffix.lower()
        if ext in MODEL_EXTS:
            return "model_3d", ext.lstrip(".")
        if ext in HDRI_EXTS:
            return "hdri", ext.lstrip(".")
        if ext == ".vdb":
            return "vdb_volume", "vdb"
        if ext == ".zip":
            return "archive", "zip"
    if has_maps or cat_id == "10_pbr_materials":
        return "pbr_material", "pbr"
    if cat_id == "11_hdris_skies":
        return "hdri", "exr"
    if cat_id == "09_vfx_pyro_vdb":
        return "vdb_volume", "vdb"
    return "model_3d", "glb"


def _find_primary_in_external_dir(asset_dir: Path, cat_id: str) -> Path | None:
    priority_exts = [".glb", ".gltf", ".obj", ".dae", ".fbx", ".exr", ".hdr", ".vdb", ".zip"]
    if cat_id == "11_hdris_skies":
        priority_exts = [".exr", ".hdr"] + priority_exts
    elif cat_id == "09_vfx_pyro_vdb":
        priority_exts = [".vdb"] + priority_exts
    all_files = [p for p in sorted(asset_dir.rglob("*")) if p.is_file()]
    for ext in priority_exts:
        matches = [p for p in all_files if p.suffix.lower() == ext]
        if matches:
            # Prefer shallower file first
            matches.sort(key=lambda p: (len(p.relative_to(asset_dir).parts), p.name.lower()))
            return matches[0]
    return None


def _compute_stats_for_file(primary: Path | None, kind: str, maps_files: list[Path]) -> tuple[int | None, int | None, str | None]:
    if kind == "pbr_material":
        for p in ([primary] if primary else []) + maps_files:
            if p and p.is_file():
                res = _image_resolution(p)
                if res:
                    return None, None, res
        return None, None, None
    if primary is None or not primary.is_file():
        return None, None, None
    ext = primary.suffix.lower()
    if ext == ".glb":
        tris, verts = _parse_glb_stats(primary)
        return tris, verts, _infer_res_from_name(primary.name)
    if ext == ".gltf":
        return _parse_gltf_stats(primary)
    if ext == ".obj":
        tris, verts = _parse_obj_stats([primary])
        return tris, verts, _infer_res_from_name(primary.name)
    if ext == ".dae":
        tris, verts = _parse_dae_stats(primary)
        return tris, verts, _infer_res_from_name(primary.name)
    if ext == ".exr":
        return None, None, _parse_exr_resolution(primary)
    if ext == ".hdr":
        return None, None, _parse_hdr_resolution(primary)
    return None, None, _infer_res_from_name(primary.name)


def _scan_asset_hub_external(repo_root: Path, hub_dir: Path, used_files: set[str], used_dirs: set[str]) -> list[dict[str, Any]]:
    records: list[dict[str, Any]] = []
    if not hub_dir.is_dir():
        return records

    for cat_id in CATEGORY_IDS:
        cat_dir = hub_dir / cat_id
        if not cat_dir.is_dir():
            continue

        for entry in sorted(cat_dir.iterdir()):
            if entry.name.startswith(".") or entry.name in ("INDEX.md", "README.md"):
                continue

            # Case 1: Subfolder (with or without asset.json)
            if entry.is_dir():
                meta = _read_json_safe(entry / "asset.json")
                maps_raw = meta.get("maps") if isinstance(meta.get("maps"), dict) else {}
                maps_resolved: dict[str, Path] = {}
                for k, v in maps_raw.items():
                    if not isinstance(v, str) or not v.strip():
                        continue
                    nk = _normalize_map_key(k) or k.strip().lower()
                    cand = (entry / v).resolve()
                    if not cand.is_file():
                        cand = (repo_root / v).resolve()
                    if cand.is_file():
                        maps_resolved[nk] = cand

                if not maps_resolved and (cat_id == "10_pbr_materials" or meta.get("kind") == "pbr_material"):
                    maps_resolved = _detect_pbr_maps_in_dir(entry)

                primary_raw = (
                    meta.get("primary_file")
                    or meta.get("primary_path")
                    or meta.get("file")
                    or meta.get("model")
                )
                primary_file: Path | None = None
                if isinstance(primary_raw, str) and primary_raw.strip():
                    cand = (entry / primary_raw).resolve()
                    if not cand.is_file():
                        cand = (repo_root / primary_raw).resolve()
                    if cand.is_file():
                        primary_file = cand
                if primary_file is None:
                    primary_file = _find_primary_in_external_dir(entry, cat_id)
                if primary_file is None and maps_resolved:
                    primary_file = maps_resolved.get("albedo") or next(iter(maps_resolved.values()))
                if primary_file is None and not maps_resolved:
                    # Empty placeholder folder; skip gracefully
                    continue

                kind = str(meta.get("kind") or "").strip()
                fmt = str(meta.get("format") or "").strip()
                inferred_kind, inferred_fmt = _infer_kind_and_format(primary_file, bool(maps_resolved), cat_id)
                kind = kind or inferred_kind
                fmt = fmt or inferred_fmt

                asset_id = str(meta.get("id") or entry.name)
                name = str(meta.get("name") or meta.get("title") or humanize_name(asset_id))
                category = str(meta.get("category") or cat_id)
                if category not in CATEGORY_BY_ID:
                    category = cat_id

                src_val = meta.get("source")
                if isinstance(src_val, dict):
                    source = slugify(str(src_val.get("provider") or "external"))
                    author = format_authors(src_val.get("authors") or meta.get("author") or meta.get("authors"))
                    lic = str(src_val.get("license") or meta.get("license") or "CC0-1.0")
                    source_url = str(src_val.get("source_url") or meta.get("source_url") or meta.get("url") or "")
                else:
                    source = str(src_val or "external").strip()
                    author = format_authors(meta.get("author") or meta.get("authors"))
                    lic = str(meta.get("license") or "CC0-1.0")
                    source_url = str(meta.get("source_url") or meta.get("url") or "")

                maps_rel = {k: to_repo_posix(v, repo_root) for k, v in maps_resolved.items()}
                primary_rel = to_repo_posix(primary_file, repo_root) if primary_file else to_repo_posix(entry, repo_root)
                root_rel = to_repo_posix(entry, repo_root)

                explicit_thumb = meta.get("thumbnail") or meta.get("preview") or meta.get("thumbnail_file")
                preview = _find_bundled_preview(entry, explicit_thumb if isinstance(explicit_thumb, str) else None)

                tris, verts, res = _compute_stats_for_file(primary_file, kind, list(maps_resolved.values()))
                if isinstance(meta.get("stats"), dict):
                    st = meta["stats"]
                    tris = st.get("triangles") if st.get("triangles") is not None else tris
                    verts = st.get("vertices") if st.get("vertices") is not None else verts
                    res = st.get("resolution") or res

                has_phys = bool(meta.get("has_physics_xml")) or (entry / "physics.xml").is_file()
                tags = list(meta.get("tags") or [])
                if not tags:
                    tags = [slugify(source), "external_new"]
                biomes = list(meta.get("biomes") or [])
                used = bool(meta.get("used_in_disaster_v8")) or _is_used_in_disaster(
                    primary_rel, root_rel, maps_rel, used_files, used_dirs
                )

                # Align dedup key on Poly Haven URL slug when overlapping with local Poly Haven copies
                ph_match = re.search(r"polyhaven\.com/a/([^/?#]+)", source_url, flags=re.I)
                dedup_slug = slugify(ph_match.group(1)) if ph_match else slugify(asset_id)
                dedup_key = f"{kind}:{dedup_slug}"
                records.append(
                    _make_record(
                        asset_id=asset_id,
                        name=name,
                        category=category,
                        kind=kind,
                        fmt=fmt,
                        primary_path=primary_rel,
                        root_dir=root_rel,
                        size_bytes=_dir_size_bytes(entry),
                        source=source,
                        origin="external_new",
                        used_in_disaster_v8=used,
                        license_str=lic,
                        author=author,
                        source_url=source_url,
                        biomes=biomes,
                        tags=tags,
                        maps=maps_rel,
                        has_physics_xml=has_phys,
                        triangles=tris,
                        vertices=verts,
                        resolution=res,
                        dedup_key=dedup_key,
                        priority=100,
                        bundled_preview=to_repo_posix(preview, repo_root) if preview else None,
                    )
                )

            # Case 2: Standalone asset file directly under 01_*..11_*
            elif entry.is_file() and entry.suffix.lower() in (MODEL_EXTS | HDRI_EXTS | {".vdb", ".zip"}):
                kind, fmt = _infer_kind_and_format(entry, False, cat_id)
                tris, verts, res = _compute_stats_for_file(entry, kind, [])
                primary_rel = to_repo_posix(entry, repo_root)
                root_rel = to_repo_posix(cat_dir, repo_root)
                used = _is_used_in_disaster(primary_rel, root_rel, {}, used_files, used_dirs)
                records.append(
                    _make_record(
                        asset_id=entry.stem,
                        name=humanize_name(entry.stem),
                        category=cat_id,
                        kind=kind,
                        fmt=fmt,
                        primary_path=primary_rel,
                        root_dir=root_rel,
                        size_bytes=entry.stat().st_size,
                        source="external",
                        origin="external_new",
                        used_in_disaster_v8=used,
                        license_str="CC0-1.0",
                        tags=["external_new", fmt],
                        triangles=tris,
                        vertices=verts,
                        resolution=res,
                        dedup_key=f"{kind}:{slugify(entry.stem)}",
                        priority=95,
                    )
                )

    return records


# ---------------------------------------------------------------------------
# Deduplication & ID Uniqueness
# ---------------------------------------------------------------------------

def _deduplicate_records(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    by_key: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for rec in records:
        key = rec.get("_dedup_key") or f"{rec['kind']}:{rec['id']}"
        by_key[key].append(rec)

    merged: list[dict[str, Any]] = []
    for _, group in by_key.items():
        # Highest priority first; tie-break by larger size then lexical primary_path
        group.sort(key=lambda r: (r.get("_priority", 0), r.get("size_bytes", 0), r["primary_path"]), reverse=True)
        winner = dict(group[0])
        dup_paths = list(winner.get("duplicate_paths") or [])
        tags = set(winner.get("tags") or [])
        biomes = set(winner.get("biomes") or [])

        for loser in group[1:]:
            if loser["primary_path"] != winner["primary_path"] and loser["primary_path"] not in dup_paths:
                dup_paths.append(loser["primary_path"])
            for dp in loser.get("duplicate_paths") or []:
                if dp != winner["primary_path"] and dp not in dup_paths:
                    dup_paths.append(dp)
            winner["used_in_disaster_v8"] = winner["used_in_disaster_v8"] or loser["used_in_disaster_v8"]
            winner["has_physics_xml"] = winner["has_physics_xml"] or loser["has_physics_xml"]
            if (not winner["author"] or winner["author"] == "Poly Haven") and loser["author"] and loser["author"] != "Poly Haven":
                winner["author"] = loser["author"]
            if not winner["source_url"] and loser["source_url"]:
                winner["source_url"] = loser["source_url"]
            if not winner.get("_bundled_preview") and loser.get("_bundled_preview"):
                winner["_bundled_preview"] = loser["_bundled_preview"]
            tags.update(loser.get("tags") or [])
            biomes.update(loser.get("biomes") or [])

        winner["duplicate_paths"] = sorted(set(dup_paths))
        winner["tags"] = sorted(tags)
        winner["biomes"] = sorted(biomes)
        merged.append(winner)

    # Guarantee globally unique URL-safe `id` across all categories
    seen_ids: dict[str, int] = {}
    cat_order = {cid: idx for idx, cid in enumerate(CATEGORY_IDS)}
    merged.sort(key=lambda r: (cat_order.get(r["category"], 99), r["id"], r["primary_path"]))
    for rec in merged:
        base_id = rec["id"]
        if base_id not in seen_ids:
            seen_ids[base_id] = 1
        else:
            seen_ids[base_id] += 1
            rec["id"] = f"{base_id}_{seen_ids[base_id]}"
    return merged


# ---------------------------------------------------------------------------
# Markdown & Catalog Writers
# ---------------------------------------------------------------------------

def _rel_link(from_dir: Path, target_repo_posix: str, repo_root: Path) -> str:
    target = repo_root / target_repo_posix
    rel = os.path.relpath(target, from_dir).replace("\\", "/")
    return rel


def _write_category_index(cat: dict[str, str], assets: list[dict[str, Any]], hub_dir: Path, repo_root: Path) -> None:
    cat_dir = hub_dir / cat["id"]
    lines = [
        f"# {cat['id']} — {cat['label']} ({cat['en']})",
        "",
        f"> {cat['description']}",
        "",
        f"- **Assets**: {len(assets)}",
        f"- **Total Size**: {format_bytes(sum(a['size_bytes'] for a in assets))}",
        f"- **In DisasterWorld v8**: {sum(1 for a in assets if a['used_in_disaster_v8'])} 已接入 / {sum(1 for a in assets if not a['used_in_disaster_v8'])} 待启用",
        "",
    ]
    if not assets:
        lines.append("_No assets indexed in this category yet._")
    else:
        lines.extend(
            [
                "| ID | Name | Format | Stats | Size | Source | License | Disaster v8 | Primary Path |",
                "| :--- | :--- | :---: | :--- | ---: | :--- | :--- | :---: | :--- |",
            ]
        )
        for a in assets:
            st = a["stats"]
            stat_parts: list[str] = []
            if st.get("triangles"):
                stat_parts.append(f"{st['triangles']:,} tris")
            if st.get("resolution"):
                stat_parts.append(str(st["resolution"]))
            stat_str = " / ".join(stat_parts) if stat_parts else "—"
            status = "已接入" if a["used_in_disaster_v8"] else "待启用"
            rel = _rel_link(cat_dir, a["primary_path"], repo_root)
            short_path = Path(a["primary_path"]).name
            lines.append(
                f"| `{a['id']}` | {a['name']} | `{a['format']}` | {stat_str} | "
                f"{format_bytes(a['size_bytes'])} | `{a['source']}` | {a['license']} | {status} | "
                f"[{short_path}]({rel}) |"
            )
    lines.append("")
    (cat_dir / "INDEX.md").write_text("\n".join(lines), encoding="utf-8")


def _write_root_readme(catalog: dict[str, Any], hub_dir: Path) -> None:
    summary = catalog["summary"]
    lines = [
        "# LingTu Unified Asset Hub",
        "",
        "Canonical, non-destructive asset directory and catalog across all LingTu simulation worlds and external CC0/CC-BY asset packs.",
        "Existing assets remain in their original directories (`sim/library/industrial`, `sim/library/sources`, `build/planetary_assets`, `sim/packages/worlds`, `sim/output/disaster_world`) and are indexed here via [`catalog.json`](catalog.json).",
        "",
        "## Overview",
        "",
        f"- **Generated**: `{catalog['generated_at']}`",
        f"- **Total Assets**: **{summary['total_assets']}** (`{summary['by_origin'].get('local_existing', 0)}` local existing, `{summary['by_origin'].get('external_new', 0)}` external new)",
        f"- **Total Footprint**: **{format_bytes(summary['total_size_bytes'])}**",
        f"- **DisasterWorld v8 Status**: **{summary['used_in_disaster_v8']}** 已接入 / **{summary['total_assets'] - summary['used_in_disaster_v8']}** 待启用",
        f"- **Thumbnails Ready**: **{summary['thumbnails_ready']} / {summary['total_assets']}**",
        "",
        "## Categories",
        "",
        "| Category | Label | Assets | In Disaster v8 | Size | Index |",
        "| :--- | :--- | ---: | ---: | ---: | :--- |",
    ]
    for cat in CATEGORIES:
        cid = cat["id"]
        c_info = summary["by_category"].get(cid, {"count": 0, "size_bytes": 0, "used_in_disaster_v8": 0})
        lines.append(
            f"| `{cid}` | {cat['label']} ({cat['en']}) | {c_info['count']} | "
            f"{c_info['used_in_disaster_v8']} | {format_bytes(c_info['size_bytes'])} | "
            f"[INDEX.md]({cid}/INDEX.md) |"
        )

    lines.extend(
        [
            "",
            "## Breakdown by Kind",
            "",
            "| Kind | Count |",
            "| :--- | ---: |",
        ]
    )
    for kind, count in sorted(summary["by_kind"].items()):
        lines.append(f"| `{kind}` | {count} |")

    lines.extend(
        [
            "",
            "## CLI Commands",
            "",
            "```bash",
            "# Rebuild catalog.json, category INDEX.md, README.md, and ATTRIBUTIONS.md",
            "python -m sim.tools.asset_hub.indexer",
            "",
            "# Generate missing thumbnails (PBR composites, tone-mapped EXR HDRIs, bundled previews)",
            "python -m sim.tools.asset_hub.thumbnails",
            "",
            "# Force regenerate all thumbnails",
            "python -m sim.tools.asset_hub.thumbnails --force",
            "```",
            "",
            "## Adding New External Assets",
            "",
            "Place each new asset in its matching category folder `sim/library/asset_hub/<category>/<asset_slug>/` with an `asset.json` manifest (`id`, `name`, `primary_file` or `maps`, `source`, `license`, `author`, `source_url`, `biomes`, `tags`, optional `thumbnail`), then re-run `indexer` and `thumbnails`.",
            "",
            "See [`ATTRIBUTIONS.md`](ATTRIBUTIONS.md) for the compiled license and author attribution ledger.",
            "",
        ]
    )
    (hub_dir / "README.md").write_text("\n".join(lines), encoding="utf-8")


def _write_attributions(assets: list[dict[str, Any]], hub_dir: Path) -> None:
    by_license: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for a in assets:
        by_license[a["license"]].append(a)

    # Attribution-requiring licenses first, then permissive/CC0, then Internal
    lic_priority = {
        "CC-BY-4.0": 0,
        "CC-BY-3.0": 1,
        "CC-BY-SA-4.0": 2,
        "Apache-2.0": 3,
        "MIT": 4,
        "BSD-3-Clause": 5,
        "MIT-0": 6,
        "CC0-1.0": 7,
        "Internal": 9,
    }
    ordered_licenses = sorted(by_license.keys(), key=lambda x: (lic_priority.get(x, 8), x))

    lines = [
        "# Asset Hub Attributions & Licenses",
        "",
        "Auto-compiled license and author attribution ledger for all assets indexed in [`catalog.json`](catalog.json).",
        "",
        "## License Summary",
        "",
        "| License | Asset Count | Attribution Required |",
        "| :--- | ---: | :---: |",
    ]
    for lic in ordered_licenses:
        req = "Yes" if lic.startswith(("CC-BY", "Apache", "MIT", "BSD")) and lic != "MIT-0" else "No"
        lines.append(f"| `{lic}` | {len(by_license[lic])} | {req} |")
    lines.append("")

    for lic in ordered_licenses:
        items = by_license[lic]
        lines.append(f"## {lic} ({len(items)})")
        lines.append("")
        if lic == "Internal":
            lines.append("Internal LingTu procedural, industrial, and world-authored assets.")
            lines.append("")
            continue
        lines.extend(
            [
                "| Asset ID | Name | Category | Source | Author | Source URL |",
                "| :--- | :--- | :--- | :--- | :--- | :--- |",
            ]
        )
        for a in items:
            url_md = f"[link]({a['source_url']})" if a["source_url"] else "—"
            author = a["author"] or "—"
            lines.append(
                f"| `{a['id']}` | {a['name']} | `{a['category']}` | `{a['source']}` | {author} | {url_md} |"
            )
        lines.append("")

    (hub_dir / "ATTRIBUTIONS.md").write_text("\n".join(lines), encoding="utf-8")


# ---------------------------------------------------------------------------
# Main Orchestrator
# ---------------------------------------------------------------------------

def build_catalog(repo_root: Path = REPO_ROOT, hub_dir: Path = ASSET_HUB_DIR) -> dict[str, Any]:
    """Scan all local + external roots, deduplicate, and write catalog + Markdown indexes."""
    ensure_hub_dirs(hub_dir)
    used_files, used_dirs = _load_disaster_v8_usage(repo_root)

    raw_records: list[dict[str, Any]] = []
    raw_records.extend(_scan_industrial(repo_root, used_files, used_dirs))
    raw_records.extend(
        _scan_polyhaven_tree(
            repo_root,
            models_root=repo_root / "sim" / "library" / "sources" / "polyhaven",
            textures_root=repo_root / "sim" / "library" / "sources" / "polyhaven" / "textures",
            hdris_root=repo_root / "sim" / "library" / "sources" / "polyhaven" / "hdris",
            used_files=used_files,
            used_dirs=used_dirs,
            base_priority=70,
        )
    )
    raw_records.extend(
        _scan_polyhaven_tree(
            repo_root,
            models_root=repo_root / "build" / "planetary_assets" / "polyhaven" / "models",
            textures_root=repo_root / "build" / "planetary_assets" / "polyhaven" / "textures",
            hdris_root=repo_root / "build" / "planetary_assets" / "polyhaven" / "hdris",
            used_files=used_files,
            used_dirs=used_dirs,
            base_priority=65,
        )
    )
    raw_records.extend(_scan_factory_workshop(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_office_floor(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_factory_park_surfaces(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_walking_person(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_disaster_cache(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_subt_urban(repo_root, used_files, used_dirs))
    raw_records.extend(_scan_asset_hub_external(repo_root, hub_dir, used_files, used_dirs))

    deduped = _deduplicate_records(raw_records)

    thumbs_dir = hub_dir / "thumbnails"
    assets: list[dict[str, Any]] = []
    for rec in deduped:
        bundled_preview = rec.pop("_bundled_preview", None)
        rec.pop("_dedup_key", None)
        rec.pop("_priority", None)
        thumb_name = f"{rec['id']}.jpg"
        if (thumbs_dir / thumb_name).is_file():
            rec["thumbnail"] = thumb_name
            rec["thumb_source"] = "ready"
        else:
            rec["thumbnail"] = None
            rec["thumb_source"] = "pending_3d" if rec["kind"] == "model_3d" else "none"
        if bundled_preview:
            rec["preview_source"] = bundled_preview
        assets.append(rec)

    by_category: dict[str, dict[str, int]] = {
        c["id"]: {"count": 0, "size_bytes": 0, "used_in_disaster_v8": 0}
        for c in CATEGORIES
    }
    by_kind: dict[str, int] = defaultdict(int)
    by_origin: dict[str, int] = defaultdict(int)
    by_source: dict[str, int] = defaultdict(int)

    for a in assets:
        cinfo = by_category[a["category"]]
        cinfo["count"] += 1
        cinfo["size_bytes"] += a["size_bytes"]
        if a["used_in_disaster_v8"]:
            cinfo["used_in_disaster_v8"] += 1
        by_kind[a["kind"]] += 1
        by_origin[a["origin"]] += 1
        by_source[a["source"]] += 1

    catalog: dict[str, Any] = {
        "schema": "lingtu.sim.asset-hub.v1",
        "generated_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "categories": CATEGORIES,
        "biomes": BIOMES,
        "summary": {
            "total_assets": len(assets),
            "total_size_bytes": sum(a["size_bytes"] for a in assets),
            "used_in_disaster_v8": sum(1 for a in assets if a["used_in_disaster_v8"]),
            "thumbnails_ready": sum(1 for a in assets if a["thumbnail"]),
            "by_category": by_category,
            "by_kind": dict(sorted(by_kind.items())),
            "by_origin": dict(sorted(by_origin.items())),
            "by_source": dict(sorted(by_source.items())),
        },
        "assets": assets,
    }

    (hub_dir / "catalog.json").write_text(json.dumps(catalog, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    by_cat_assets: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for a in assets:
        by_cat_assets[a["category"]].append(a)
    for cat in CATEGORIES:
        _write_category_index(cat, by_cat_assets.get(cat["id"], []), hub_dir, repo_root)

    _write_root_readme(catalog, hub_dir)
    _write_attributions(assets, hub_dir)
    return catalog


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Build LingTu unified Asset Hub catalog and Markdown indexes.")
    ap.add_argument("--quiet", action="store_true", help="Suppress summary table output.")
    ap.add_argument("--json-summary", action="store_true", help="Print JSON summary to stdout.")
    args = ap.parse_args(argv)

    catalog = build_catalog()
    summary = catalog["summary"]
    if args.json_summary:
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    elif not args.quiet:
        print(
            f"[asset_hub.indexer] Indexed {summary['total_assets']} assets "
            f"({format_bytes(summary['total_size_bytes'])}) | "
            f"DisasterWorld v8: {summary['used_in_disaster_v8']} in use | "
            f"Thumbnails: {summary['thumbnails_ready']}/{summary['total_assets']}"
        )
        for cat in CATEGORIES:
            c = summary["by_category"][cat["id"]]
            print(
                f"  {cat['id']:24s} {cat['label']:8s} "
                f"count={c['count']:3d}  v8={c['used_in_disaster_v8']:2d}  size={format_bytes(c['size_bytes'])}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
