"""Fetch curated high-poly CC0/CC-BY PBR GLBs and free OpenVDB volumes into sim/library/asset_hub.

Track A downloads license-verified Objaverse 1.0 / TexVerse PBR GLB assets from
HuggingFace mirrors (no Sketchfab OAuth required).
Track B downloads official OpenVDB sample volumes and ungated JangaFX CC0 VDB
packs (retaining only 4 peak/representative frames per animated pack).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import gzip
import json
import os
import re
import struct
import tempfile
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import requests

REPO_ROOT = Path(__file__).resolve().parents[3]
ASSET_HUB_DIR = REPO_ROOT / "sim" / "library" / "asset_hub"
HF_HOSTS = ("https://hf-mirror.com", "https://huggingface.co")
USER_AGENT = "Mozilla/5.0 (Windows NT 10.0; Win64; x64) LingTuAssetHub/1.0"
ALLOWED_LICENSES = {"cc0": "CC0-1.0", "by": "CC-BY-4.0"}
MIN_GLB_BYTES = int(1.5 * 1024 * 1024)
MAX_GLB_BYTES = int(35.0 * 1024 * 1024)
VDB_MAGIC = b"\x20\x42\x44\x56\x00\x00\x00\x00"  # Little-endian 0x56444220 (" VDB") + 4 zero bytes


@dataclass(frozen=True)
class ModelSpec:
    id: str
    name: str
    category: str
    uid: str
    glb_path: str
    source: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]
    aesthetic_score: float | None = None


@dataclass(frozen=True)
class OpenVdbSpec:
    id: str
    name: str
    filename: str
    url: str
    resolution: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]


@dataclass(frozen=True)
class JangaFxPackSpec:
    id: str
    name: str
    mediafire_url: str
    keep_count: int
    pick_mode: str  # "peak_frames" or "distinct_sorted"
    biomes: tuple[str, ...]
    tags: tuple[str, ...]


CURATED_MODELS: tuple[ModelSpec, ...] = (
    # --- Destroyed / Burned / Wrecked Cars (01_vehicles) ---
    ModelSpec(
        id="objaverse_wreck_black_hatch",
        name="Black Car Wreck (Photogrammetry)",
        category="01_vehicles",
        uid="439ed74e05024e8995773d92e2607cac",
        glb_path="glbs/000-094/439ed74e05024e8995773d92e2607cac.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("car", "wreck", "damaged", "smashed", "photogrammetry", "pbr"),
        aesthetic_score=6.00,
    ),
    ModelSpec(
        id="objaverse_burnt_suv",
        name="Burnt Audi SUV Wreck (Photogrammetry)",
        category="01_vehicles",
        uid="3aeb4275cbec4daba93af13a27993567",
        glb_path="glbs/000-094/3aeb4275cbec4daba93af13a27993567.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("suv", "car", "wreck", "burned", "charred", "photogrammetry", "pbr"),
        aesthetic_score=5.56,
    ),
    ModelSpec(
        id="objaverse_burned_police_wreck",
        name="Burned Police Car Wrecks (Photogrammetry)",
        category="01_vehicles",
        uid="ad16f7085cb047b494997cf9efed5059",
        glb_path="glbs/000-048/ad16f7085cb047b494997cf9efed5059.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("police", "car", "wreck", "burned", "charred", "disaster", "pbr"),
        aesthetic_score=5.99,
    ),
    ModelSpec(
        id="objaverse_wrecked_car_vhu",
        name="Smashed Hatchback Car Wreck (Photogrammetry)",
        category="01_vehicles",
        uid="fc20c75ce15548d79b174142ec388f8e",
        glb_path="glbs/000-005/fc20c75ce15548d79b174142ec388f8e.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("car", "wreck", "crashed", "junkyard", "photogrammetry", "pbr"),
        aesthetic_score=6.10,
    ),
    ModelSpec(
        id="texverse_abandoned_hatchback",
        name="Derelict Rusted Abandoned Hatchback (PBR)",
        category="01_vehicles",
        uid="c25ccc5a116342218d02dd57607e3f71",
        glb_path="glbs/000-121/c25ccc5a116342218d02dd57607e3f71.glb",
        source="texverse",
        biomes=("B1", "B2", "B8"),
        tags=("car", "wreck", "abandoned", "rusted", "pbr"),
        aesthetic_score=6.75,
    ),
    ModelSpec(
        id="objaverse_destroyed_red_sedan",
        name="Destroyed Burned-Out Red Sedan",
        category="01_vehicles",
        uid="2964ff64db8646f1a61f3ef70092c041",
        glb_path="glbs/000-059/2964ff64db8646f1a61f3ef70092c041.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("car", "sedan", "wreck", "destroyed", "burned", "pbr"),
        aesthetic_score=6.66,
    ),
    # --- Fire Truck / Ambulance / Police SUV (01_vehicles) ---
    ModelSpec(
        id="objaverse_fire_engine_berliet",
        name="Fire Engine Rescue Truck (Berliet 770 KB)",
        category="01_vehicles",
        uid="a9ce75a690c84f06ba0934c2a27e7fcb",
        glb_path="glbs/000-101/a9ce75a690c84f06ba0934c2a27e7fcb.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("fire_truck", "fire_engine", "emergency", "rescue", "vehicle", "pbr"),
        aesthetic_score=6.25,
    ),
    ModelSpec(
        id="texverse_ambulance_highvis",
        name="High-Visibility Emergency Ambulance (PBR)",
        category="01_vehicles",
        uid="41574a23a9ae4c9d990ffe672af6281e",
        glb_path="glbs/000-113/41574a23a9ae4c9d990ffe672af6281e.glb",
        source="texverse",
        biomes=("B1", "B2", "B8"),
        tags=("ambulance", "emergency", "medical", "rescue", "vehicle", "pbr"),
        aesthetic_score=6.09,
    ),
    ModelSpec(
        id="objaverse_ambulance_box",
        name="Modern Box Emergency Ambulance",
        category="01_vehicles",
        uid="5200983a287d4b9e850bd11236629ec4",
        glb_path="glbs/000-146/5200983a287d4b9e850bd11236629ec4.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("ambulance", "emergency", "medical", "rescue", "vehicle", "pbr"),
        aesthetic_score=5.83,
    ),
    ModelSpec(
        id="objaverse_police_suv_expedition",
        name="Police Patrol SUV (Ford Expedition)",
        category="01_vehicles",
        uid="2bd82aa8ca92482882241a3762684509",
        glb_path="glbs/000-002/2bd82aa8ca92482882241a3762684509.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("police", "suv", "emergency", "patrol", "vehicle", "pbr"),
        aesthetic_score=6.57,
    ),
    # --- Construction & Heavy Machinery (01_vehicles) ---
    ModelSpec(
        id="texverse_tracked_excavator",
        name="Hydraulic Tracked Excavator (PBR)",
        category="01_vehicles",
        uid="5d08010ce3ea44cbb57cf8d86a0403f2",
        glb_path="glbs/000-084/5d08010ce3ea44cbb57cf8d86a0403f2.glb",
        source="texverse",
        biomes=("B1", "B2", "B5", "B8"),
        tags=("excavator", "construction", "heavy_machinery", "vehicle", "pbr"),
        aesthetic_score=6.14,
    ),
    ModelSpec(
        id="texverse_jcb_wheel_loader",
        name="JCB 409 Articulated Wheel Loader (PBR)",
        category="01_vehicles",
        uid="df9c3cfa98bb40598cfa7b96027db2a5",
        glb_path="glbs/000-000/df9c3cfa98bb40598cfa7b96027db2a5.glb",
        source="texverse",
        biomes=("B1", "B2", "B5", "B8"),
        tags=("loader", "construction", "heavy_machinery", "vehicle", "pbr"),
        aesthetic_score=5.95,
    ),
    ModelSpec(
        id="texverse_industrial_forklift",
        name="Weathered Industrial Forklift (PBR)",
        category="01_vehicles",
        uid="f550f917394449578f5930a46512f169",
        glb_path="glbs/000-046/f550f917394449578f5930a46512f169.glb",
        source="texverse",
        biomes=("B1", "B5", "B7"),
        tags=("forklift", "warehouse", "industrial", "construction", "vehicle", "pbr"),
        aesthetic_score=6.50,
    ),
    # --- Realistic Modern Sedan / SUV / Cargo Van / Motorcycle (01_vehicles) ---
    ModelSpec(
        id="texverse_suv_pajero_4wd",
        name="Dusty 4WD SUV (Mitsubishi Pajero PBR)",
        category="01_vehicles",
        uid="bec38f586d9349ee9c1f295b6f5569cb",
        glb_path="glbs/000-141/bec38f586d9349ee9c1f295b6f5569cb.glb",
        source="texverse",
        biomes=("B1", "B2", "B3", "B8"),
        tags=("suv", "4wd", "offroad", "vehicle", "modern", "pbr"),
        aesthetic_score=6.90,
    ),
    ModelSpec(
        id="texverse_sedan_bmw_m3",
        name="Realistic Coupe Sedan (BMW M3 E30 PBR)",
        category="01_vehicles",
        uid="6d67d12a2abe4e119842f65e46fa2f67",
        glb_path="glbs/000-134/6d67d12a2abe4e119842f65e46fa2f67.glb",
        source="texverse",
        biomes=("B1", "B2", "B8"),
        tags=("sedan", "car", "vehicle", "urban", "pbr"),
        aesthetic_score=6.22,
    ),
    ModelSpec(
        id="objaverse_cargo_van_asian",
        name="Compact Asian Cargo Van (Photogrammetry)",
        category="01_vehicles",
        uid="517a0a6371754860a91292f2be0c2d00",
        glb_path="glbs/000-068/517a0a6371754860a91292f2be0c2d00.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("van", "cargo_van", "asian", "urban", "photogrammetry", "vehicle", "pbr"),
        aesthetic_score=None,
    ),
    ModelSpec(
        id="texverse_sport_motorcycle",
        name="Modern Sport Motorcycle (PBR)",
        category="01_vehicles",
        uid="622a6275e0154c92969795ea4d7ae7f0",
        glb_path="glbs/000-115/622a6275e0154c92969795ea4d7ae7f0.glb",
        source="texverse",
        biomes=("B1", "B2", "B8"),
        tags=("motorcycle", "motorbike", "vehicle", "urban", "pbr"),
        aesthetic_score=7.31,
    ),
    # --- Concrete Rubble & Destruction Scans (04_rubble_destruction) ---
    ModelSpec(
        id="objaverse_concrete_rubble_pile",
        name="Concrete Rubble Debris Pile (Photogrammetry)",
        category="04_rubble_destruction",
        uid="3f161258ebde4bd8afc98e57c9e06890",
        glb_path="glbs/000-107/3f161258ebde4bd8afc98e57c9e06890.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("rubble", "concrete", "debris", "destruction", "photogrammetry", "pbr"),
        aesthetic_score=None,
    ),
    ModelSpec(
        id="objaverse_demolished_debris_scan",
        name="Demolished Building Concrete & Rebar Debris (Photogrammetry)",
        category="04_rubble_destruction",
        uid="f08a177759244ed4a944f61b1622c7c2",
        glb_path="glbs/000-125/f08a177759244ed4a944f61b1622c7c2.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("rubble", "concrete", "rebar", "demolition", "debris", "photogrammetry", "pbr"),
        aesthetic_score=None,
    ),
    # --- Emergency Rescue Props (05_emergency_rescue) ---
    ModelSpec(
        id="texverse_medical_relief_tent",
        name="Field Medical Relief Tent (PBR)",
        category="05_emergency_rescue",
        uid="6f00cbd2cfd54743bad4c056d04ba236",
        glb_path="glbs/000-090/6f00cbd2cfd54743bad4c056d04ba236.glb",
        source="texverse",
        biomes=("B1", "B2", "B3", "B8"),
        tags=("tent", "medical", "emergency", "rescue", "relief", "shelter", "pbr"),
        aesthetic_score=None,
    ),
    ModelSpec(
        id="texverse_ambulance_stretcher",
        name="Wheeled Ambulance Rescue Stretcher (PBR)",
        category="05_emergency_rescue",
        uid="156ae21c5a274ae5afd7ff3a733c6849",
        glb_path="glbs/000-154/156ae21c5a274ae5afd7ff3a733c6849.glb",
        source="texverse",
        biomes=("B1", "B2", "B7", "B8"),
        tags=("stretcher", "gurney", "medical", "emergency", "rescue", "pbr"),
        aesthetic_score=6.04,
    ),
    # --- Street & Urban Props (06_street_urban) ---
    ModelSpec(
        id="texverse_traffic_light_gantry",
        name="Weathered Cantilever Traffic Light Gantry (PBR)",
        category="06_street_urban",
        uid="93f2afaf987d43f8ab1cf4b1e9f31fdf",
        glb_path="glbs/000-134/93f2afaf987d43f8ab1cf4b1e9f31fdf.glb",
        source="texverse",
        biomes=("B1", "B2", "B8"),
        tags=("traffic_light", "gantry", "signal", "damaged", "street", "urban", "pbr"),
        aesthetic_score=None,
    ),
    ModelSpec(
        id="objaverse_traffic_light_damaged",
        name="Intact & Bent Disaster Traffic Signals",
        category="06_street_urban",
        uid="ac6a796f398e4443a7bf26bf633cb01b",
        glb_path="glbs/000-009/ac6a796f398e4443a7bf26bf633cb01b.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("traffic_light", "signal", "damaged", "bent", "street", "urban", "pbr"),
        aesthetic_score=5.89,
    ),
    ModelSpec(
        id="objaverse_hk_neon_shop_signs",
        name="Hong Kong Asian Neon Shop Signs",
        category="06_street_urban",
        uid="67c0de33320346969b84beb60cfe86d0",
        glb_path="glbs/000-008/67c0de33320346969b84beb60cfe86d0.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("neon", "shop_sign", "asian", "chinese", "hong_kong", "street", "urban", "pbr"),
        aesthetic_score=None,
    ),
    ModelSpec(
        id="objaverse_jp_vending_machine",
        name="Japanese Street Drink Vending Machine",
        category="06_street_urban",
        uid="4768555100004c75b5167d1aa02c683b",
        glb_path="glbs/000-152/4768555100004c75b5167d1aa02c683b.glb",
        source="objaverse",
        biomes=("B1", "B2", "B8"),
        tags=("vending_machine", "japanese", "asian", "street", "urban", "pbr"),
        aesthetic_score=None,
    ),
)

OPENVDB_MODELS: tuple[OpenVdbSpec, ...] = (
    OpenVdbSpec(
        id="openvdb_fire",
        name="OpenVDB Fire Plume Volume",
        filename="fire.vdb",
        url="https://media.githubusercontent.com/media/AcademySoftwareFoundation/openvdb-website/master/download/models/fire.vdb",
        resolution="161x364x153",
        biomes=("B1", "B2", "B3", "B8"),
        tags=("vdb", "fire", "flame", "pyro", "volumetric", "vfx"),
    ),
    OpenVdbSpec(
        id="openvdb_smoke",
        name="OpenVDB Compact Smoke Plume Volume",
        filename="smoke.vdb",
        url="https://media.githubusercontent.com/media/AcademySoftwareFoundation/openvdb-website/master/download/models/smoke.vdb",
        resolution="111x222x112",
        biomes=("B1", "B2", "B3", "B8"),
        tags=("vdb", "smoke", "plume", "volumetric", "vfx"),
    ),
    OpenVdbSpec(
        id="openvdb_smoke2",
        name="OpenVDB Tall Disaster Smoke Column Volume",
        filename="smoke2.vdb",
        url="https://media.githubusercontent.com/media/AcademySoftwareFoundation/openvdb-website/master/download/models/smoke2.vdb",
        resolution="191x610x178",
        biomes=("B1", "B2", "B5", "B8"),
        tags=("vdb", "smoke", "column", "disaster", "volumetric", "vfx"),
    ),
    OpenVdbSpec(
        id="openvdb_explosion",
        name="OpenVDB Fireball Explosion Volume",
        filename="explosion.vdb",
        url="https://media.githubusercontent.com/media/AcademySoftwareFoundation/openvdb-website/master/download/models/explosion.vdb",
        resolution="201x272x230",
        biomes=("B1", "B2", "B8"),
        tags=("vdb", "explosion", "fireball", "pyro", "smoke", "volumetric", "vfx"),
    ),
)

JANGAFX_PACKS: tuple[JangaFxPackSpec, ...] = (
    JangaFxPackSpec(
        id="jangafx_small_campfire",
        name="JangaFX EmberGen Small Campfire Pyro VDB (4 Peak Frames, CC0)",
        mediafire_url="https://www.mediafire.com/file/9xx9icyomy2txv7/SmallCampfireVDB.zip/file",
        keep_count=4,
        pick_mode="peak_frames",
        biomes=("B1", "B2", "B3", "B8"),
        tags=("vdb", "fire", "campfire", "pyro", "embergen", "volumetric", "vfx", "cc0"),
    ),
    JangaFxPackSpec(
        id="jangafx_cloud_pack",
        name="JangaFX EmberGen Volumetric Cloud Pack VDB (4 Variations, CC0)",
        mediafire_url="https://www.mediafire.com/file/879onggscuon7ew/CloudPackVDB.zip/file",
        keep_count=4,
        pick_mode="distinct_sorted",
        biomes=("B1", "B2", "B3", "B4", "B6", "B8"),
        tags=("vdb", "cloud", "sky", "fog", "embergen", "volumetric", "vfx", "cc0"),
    ),
)


def make_session() -> requests.Session:
    session = requests.Session()
    session.headers.update({"User-Agent": USER_AGENT})
    return session


def stream_download(session: requests.Session, urls: tuple[str, ...], dest: Path, timeout: int = 120) -> int:
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(dest.suffix + ".part")
    last_err: Exception | None = None
    for url in urls:
        try:
            with session.get(url, stream=True, timeout=timeout, allow_redirects=True) as r:
                r.raise_for_status()
                total = 0
                with open(tmp, "wb") as f:
                    for chunk in r.iter_content(chunk_size=1024 * 1024):
                        if chunk:
                            f.write(chunk)
                            total += len(chunk)
            os.replace(tmp, dest)
            return total
        except Exception as exc:
            last_err = exc
            if tmp.exists():
                tmp.unlink(missing_ok=True)
    raise RuntimeError(f"Download failed for {dest.name}: {last_err}")


def load_shard_meta(session: requests.Session, shard: str, meta_cache_dir: Path) -> dict[str, Any]:
    meta_cache_dir.mkdir(parents=True, exist_ok=True)
    cached = meta_cache_dir / f"{shard}.json.gz"
    if not (cached.exists() and cached.stat().st_size > 1000):
        urls = tuple(f"{h}/datasets/allenai/objaverse/resolve/main/metadata/{shard}.json.gz" for h in HF_HOSTS)
        stream_download(session, urls, cached, timeout=60)
    with gzip.open(cached, "rt", encoding="utf-8") as f:
        return json.load(f)


def inspect_glb(path: Path) -> dict[str, Any]:
    size = path.stat().st_size
    with open(path, "rb") as f:
        header = f.read(20)
        if len(header) < 20:
            raise ValueError("File shorter than 20-byte GLB header")
        magic, version, length, chunk_len, chunk_type = struct.unpack("<4sIIII", header)
        if magic != b"glTF":
            raise ValueError(f"Invalid GLB magic bytes: {magic!r}")
        if version != 2:
            raise ValueError(f"Unsupported glTF version: {version}")
        if chunk_type != 0x4E4F534A:  # "JSON"
            raise ValueError(f"First GLB chunk is not JSON: 0x{chunk_type:08x}")
        raw_json = f.read(chunk_len)

    gltf = json.loads(raw_json.decode("utf-8"))
    accessors = gltf.get("accessors") or []
    meshes = gltf.get("meshes") or []
    materials = gltf.get("materials") or []
    textures = gltf.get("textures") or []
    images = gltf.get("images") or []

    prim_count = 0
    tri_count = 0
    vert_count = 0
    for mesh in meshes:
        for prim in mesh.get("primitives") or []:
            prim_count += 1
            pos_idx = (prim.get("attributes") or {}).get("POSITION")
            if pos_idx is not None and pos_idx < len(accessors):
                vert_count += int(accessors[pos_idx].get("count") or 0)
            idx_acc = prim.get("indices")
            mode = prim.get("mode", 4)
            if idx_acc is not None and idx_acc < len(accessors) and mode == 4:
                tri_count += int(accessors[idx_acc].get("count") or 0) // 3
            elif pos_idx is not None and pos_idx < len(accessors) and mode == 4:
                tri_count += int(accessors[pos_idx].get("count") or 0) // 3

    pbr_count = sum(1 for m in materials if "pbrMetallicRoughness" in m)
    normal_maps = sum(1 for m in materials if "normalTexture" in m)
    mr_maps = sum(
        1 for m in materials if "metallicRoughnessTexture" in (m.get("pbrMetallicRoughness") or {})
    )
    return {
        "file_size_bytes": size,
        "glb_length_field": length,
        "meshes": len(meshes),
        "primitives": prim_count,
        "vertices": vert_count,
        "triangles": tri_count,
        "materials": len(materials),
        "pbr_materials": pbr_count,
        "textures": len(textures),
        "images": len(images),
        "normal_textured_materials": normal_maps,
        "metallic_roughness_materials": mr_maps,
    }


def inspect_vdb(path: Path) -> dict[str, Any]:
    size = path.stat().st_size
    with open(path, "rb") as f:
        head = f.read(65536)
    if len(head) < 16 or head[:8] != VDB_MAGIC:
        raise ValueError(f"Invalid OpenVDB magic bytes in {path.name}: {head[:8]!r}")
    file_version, lib_major, lib_minor = struct.unpack("<III", head[8:20])
    # Extract known standard OpenVDB grid names present as length-prefixed ASCII in header
    known = ("density", "temperature", "flame", "flames", "fuel", "heat", "vel", "velocity", "burn", "smoke", "scatter", "color", "Cd")
    found_grids = [g for g in known if re.search(rb"\b" + g.encode("ascii") + rb"\b", head)]
    return {
        "file_size_bytes": size,
        "vdb_file_version": file_version,
        "vdb_library_version": f"{lib_major}.{lib_minor}",
        "detected_grids": found_grids,
    }


def fetch_model(spec: ModelSpec, shard_meta: dict[str, Any], hub_dir: Path, verify_only: bool) -> dict[str, Any]:
    meta = shard_meta.get(spec.uid)
    if not meta:
        raise RuntimeError(f"Missing Objaverse metadata for {spec.uid}")

    raw_lic = (meta.get("license") or "").lower().strip()
    if raw_lic not in ALLOWED_LICENSES:
        raise PermissionError(f"Blocked non-CC0/CC-BY license {raw_lic!r} for {spec.uid}")
    license_spdx = ALLOWED_LICENSES[raw_lic]

    user = meta.get("user") or {}
    author = user.get("displayName") or user.get("username") or "Unknown"
    source_url = meta.get("viewerUrl") or f"https://sketchfab.com/3d-models/{spec.uid}"

    out_dir = hub_dir / spec.category / spec.id
    out_dir.mkdir(parents=True, exist_ok=True)
    glb_file = out_dir / "model.glb"

    session = make_session()
    if not verify_only:
        if not (glb_file.exists() and MIN_GLB_BYTES <= glb_file.stat().st_size <= MAX_GLB_BYTES):
            urls = tuple(f"{h}/datasets/allenai/objaverse/resolve/main/{spec.glb_path}" for h in HF_HOSTS)
            stream_download(session, urls, glb_file, timeout=180)

    if not glb_file.exists():
        raise FileNotFoundError(f"Expected GLB missing: {glb_file}")

    stats = inspect_glb(glb_file)
    if not (MIN_GLB_BYTES <= stats["file_size_bytes"] <= MAX_GLB_BYTES):
        raise ValueError(
            f"GLB size {stats['file_size_bytes']} outside [{MIN_GLB_BYTES}, {MAX_GLB_BYTES}] for {spec.id}"
        )

    # Fetch official Sketchfab preview thumbnail if available
    thumb_name: str | None = None
    thumb_file = out_dir / "thumb.jpg"
    if thumb_file.exists() and thumb_file.stat().st_size > 1000:
        thumb_name = "thumb.jpg"
    elif not verify_only:
        thumbs = (meta.get("thumbnails") or {}).get("images") or []
        thumb_url = None
        for t in sorted(thumbs, key=lambda x: x.get("width", 0), reverse=True):
            if t.get("width", 0) <= 1024:
                thumb_url = t.get("url")
                break
        if thumb_url:
            try:
                r = session.get(thumb_url, timeout=20)
                if r.status_code == 200 and len(r.content) > 1000:
                    thumb_file.write_bytes(r.content)
                    thumb_name = "thumb.jpg"
            except Exception:
                thumb_name = None

    asset_doc = {
        "id": spec.id,
        "name": spec.name,
        "category": spec.category,
        "kind": "model_3d",
        "format": "glb",
        "primary_file": "model.glb",
        "source": spec.source,
        "origin": "external_new",
        "license": license_spdx,
        "author": author,
        "source_url": source_url,
        "biomes": list(spec.biomes),
        "tags": list(spec.tags),
        "maps": {},
        "thumbnail": thumb_name,
        "uid": spec.uid,
        "metadata": {
            "sketchfab_title": meta.get("name"),
            "verified_license_code": raw_lic,
            "aesthetic_score": spec.aesthetic_score,
            "sketchfab_faces": meta.get("faceCount"),
            "sketchfab_vertices": meta.get("vertexCount"),
            "glb_stats": stats,
        },
    }
    (out_dir / "asset.json").write_text(json.dumps(asset_doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {
        "id": spec.id,
        "category": spec.category,
        "file": str(glb_file),
        "license": license_spdx,
        "author": author,
        "size_mb": round(stats["file_size_bytes"] / (1024 * 1024), 2),
        "triangles": stats["triangles"],
        "textures": stats["textures"],
        "pbr_materials": stats["pbr_materials"],
    }


def fetch_openvdb(spec: OpenVdbSpec, hub_dir: Path, verify_only: bool) -> dict[str, Any]:
    out_dir = hub_dir / "09_vfx_pyro_vdb" / spec.id
    out_dir.mkdir(parents=True, exist_ok=True)
    vdb_file = out_dir / spec.filename
    session = make_session()

    if not verify_only and not (vdb_file.exists() and vdb_file.stat().st_size > 100_000):
        stream_download(session, (spec.url,), vdb_file, timeout=240)

    stats = inspect_vdb(vdb_file)
    asset_doc = {
        "id": spec.id,
        "name": spec.name,
        "category": "09_vfx_pyro_vdb",
        "kind": "vdb_volume",
        "format": "vdb",
        "primary_file": spec.filename,
        "source": "openvdb",
        "origin": "external_new",
        "license": "MPL-2.0",
        "author": "Academy Software Foundation (OpenVDB)",
        "source_url": "https://www.openvdb.org/download/",
        "biomes": list(spec.biomes),
        "tags": list(spec.tags),
        "maps": {},
        "thumbnail": None,
        "metadata": {
            "voxel_resolution": spec.resolution,
            "frames": [spec.filename],
            **stats,
        },
    }
    (out_dir / "asset.json").write_text(json.dumps(asset_doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {
        "id": spec.id,
        "category": "09_vfx_pyro_vdb",
        "files": [spec.filename],
        "license": "MPL-2.0",
        "size_mb": round(stats["file_size_bytes"] / (1024 * 1024), 2),
        "grids": stats["detected_grids"],
    }


def resolve_mediafire_direct(session: requests.Session, page_url: str) -> str | None:
    """Return MediaFire's direct downloadButton href only if ungated (never bypass CAPTCHAs)."""
    r = session.get(page_url, timeout=30)
    if r.status_code != 200:
        return None
    m = re.search(r'<a[^>]*id="downloadButton"[^>]*href="(https://download\d*\.mediafire\.com/[^"]+)"', r.text)
    if not m:
        m = re.search(r'<a[^>]*href="(https://download\d*\.mediafire\.com/[^"]+)"[^>]*id="downloadButton"', r.text)
    return m.group(1) if m else None


def pick_zip_vdbs(entries: list[zipfile.ZipInfo], keep_count: int, mode: str) -> list[zipfile.ZipInfo]:
    vdbs = [z for z in entries if not z.is_dir() and z.filename.lower().endswith(".vdb") and "__macosx" not in z.filename.lower()]
    if len(vdbs) <= keep_count:
        return sorted(vdbs, key=lambda z: z.filename)
    vdbs_sorted = sorted(vdbs, key=lambda z: z.filename)
    if mode == "peak_frames":
        # Choose evenly spaced frames from the active middle-to-late 30%-90% window where flame/plume is mature
        n = len(vdbs_sorted)
        lo = int(n * 0.30)
        hi = max(lo + 1, int(n * 0.90))
        window = vdbs_sorted[lo:hi]
        step = (len(window) - 1) / max(1, keep_count - 1)
        return [window[round(i * step)] for i in range(keep_count)]
    # distinct_sorted: pick largest/richest variations spread across the pack
    step = (len(vdbs_sorted) - 1) / max(1, keep_count - 1)
    return [vdbs_sorted[round(i * step)] for i in range(keep_count)]


def fetch_jangafx_pack(spec: JangaFxPackSpec, hub_dir: Path, verify_only: bool) -> dict[str, Any]:
    out_dir = hub_dir / "09_vfx_pyro_vdb" / spec.id
    out_dir.mkdir(parents=True, exist_ok=True)
    existing_vdbs = sorted(out_dir.glob("*.vdb"))

    if not verify_only and len(existing_vdbs) < spec.keep_count:
        session = make_session()
        direct_url = resolve_mediafire_direct(session, spec.mediafire_url)
        if not direct_url:
            return {"id": spec.id, "skipped": True, "reason": "Direct download button unavailable or gated"}
        with tempfile.TemporaryDirectory(prefix="lingtu_vdb_") as tmpdir:
            zip_path = Path(tmpdir) / f"{spec.id}.zip"
            stream_download(session, (direct_url,), zip_path, timeout=300)
            with zipfile.ZipFile(zip_path, "r") as zf:
                chosen = pick_zip_vdbs(zf.infolist(), spec.keep_count, spec.pick_mode)
                if not chosen:
                    return {"id": spec.id, "skipped": True, "reason": "No .vdb files found in archive"}
                for info in chosen:
                    out_name = Path(info.filename).name
                    target = out_dir / out_name
                    with zf.open(info, "r") as src, open(target, "wb") as dst:
                        dst.write(src.read())
        existing_vdbs = sorted(out_dir.glob("*.vdb"))

    if not existing_vdbs:
        return {"id": spec.id, "skipped": True, "reason": "No verified .vdb files extracted"}

    frame_stats = []
    total_bytes = 0
    all_grids: set[str] = set()
    for p in existing_vdbs:
        st = inspect_vdb(p)
        total_bytes += st["file_size_bytes"]
        all_grids.update(st["detected_grids"])
        frame_stats.append({"file": p.name, **st})

    primary = existing_vdbs[len(existing_vdbs) // 2].name
    asset_doc = {
        "id": spec.id,
        "name": spec.name,
        "category": "09_vfx_pyro_vdb",
        "kind": "vdb_volume",
        "format": "vdb",
        "primary_file": primary,
        "source": "jangafx",
        "origin": "external_new",
        "license": "CC0-1.0",
        "author": "JangaFX (EmberGen)",
        "source_url": "https://jangafx.com/software/embergen/download/free-vdb-animations/",
        "biomes": list(spec.biomes),
        "tags": list(spec.tags),
        "maps": {},
        "thumbnail": None,
        "metadata": {
            "frames": [p.name for p in existing_vdbs],
            "total_size_bytes": total_bytes,
            "detected_grids": sorted(all_grids),
            "frame_stats": frame_stats,
        },
    }
    (out_dir / "asset.json").write_text(json.dumps(asset_doc, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {
        "id": spec.id,
        "category": "09_vfx_pyro_vdb",
        "files": [p.name for p in existing_vdbs],
        "license": "CC0-1.0",
        "size_mb": round(total_bytes / (1024 * 1024), 2),
        "grids": sorted(all_grids),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Fetch curated high-poly PBR GLBs and OpenVDB volumes.")
    parser.add_argument("--track", choices=("a", "b", "all"), default="all")
    parser.add_argument("--verify-only", action="store_true")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument(
        "--meta-cache-dir",
        type=Path,
        default=Path(tempfile.gettempdir()) / "lingtu_objaverse_meta_cache",
    )
    parser.add_argument("--hub-dir", type=Path, default=ASSET_HUB_DIR)
    args = parser.parse_args()

    summary: dict[str, Any] = {"track_a": [], "track_b": [], "errors": []}

    if args.track in ("a", "all"):
        shards = sorted({s.glb_path.split("/")[1] for s in CURATED_MODELS})
        print(f"[Track A] Verifying metadata across {len(shards)} Objaverse shards...")
        session = make_session()
        shard_maps: dict[str, dict[str, Any]] = {}
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as ex:
            futs = {ex.submit(load_shard_meta, session, sh, args.meta_cache_dir): sh for sh in shards}
            for fut in concurrent.futures.as_completed(futs):
                sh = futs[fut]
                shard_maps[sh] = fut.result()

        print(f"[Track A] Fetching & verifying {len(CURATED_MODELS)} curated GLB assets...")
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as ex:
            futs = {
                ex.submit(fetch_model, spec, shard_maps[spec.glb_path.split("/")[1]], args.hub_dir, args.verify_only): spec
                for spec in CURATED_MODELS
            }
            for fut in concurrent.futures.as_completed(futs):
                spec = futs[fut]
                try:
                    res = fut.result()
                    summary["track_a"].append(res)
                    print(
                        f"  OK {res['category']}/{res['id']}: {res['size_mb']:.2f} MB "
                        f"[{res['license']}] tris={res['triangles']:,} tex={res['textures']} by {res['author']}"
                    )
                except Exception as exc:
                    summary["errors"].append({"id": spec.id, "error": str(exc)})
                    print(f"  FAIL {spec.id}: {exc}")

    if args.track in ("b", "all"):
        print(f"[Track B] Fetching & verifying {len(OPENVDB_MODELS)} OpenVDB.org volumes + {len(JANGAFX_PACKS)} JangaFX CC0 packs...")
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as ex:
            vdb_futs = [ex.submit(fetch_openvdb, s, args.hub_dir, args.verify_only) for s in OPENVDB_MODELS]
            jfx_futs = [ex.submit(fetch_jangafx_pack, s, args.hub_dir, args.verify_only) for s in JANGAFX_PACKS]
            for fut in concurrent.futures.as_completed(vdb_futs + jfx_futs):
                try:
                    res = fut.result()
                    summary["track_b"].append(res)
                    if res.get("skipped"):
                        print(f"  SKIP {res['id']}: {res['reason']}")
                    else:
                        print(
                            f"  OK 09_vfx_pyro_vdb/{res['id']}: {res['size_mb']:.2f} MB "
                            f"[{res['license']}] files={res['files']} grids={res['grids']}"
                        )
                except Exception as exc:
                    summary["errors"].append({"id": "track_b", "error": str(exc)})
                    print(f"  FAIL Track B item: {exc}")

    total_a_mb = sum(x["size_mb"] for x in summary["track_a"])
    total_b_mb = sum(x["size_mb"] for x in summary["track_b"] if not x.get("skipped"))
    print(
        f"\nDONE: Track A = {len(summary['track_a'])} GLBs ({total_a_mb:.1f} MB), "
        f"Track B = {sum(1 for x in summary['track_b'] if not x.get('skipped'))} VDB packs ({total_b_mb:.1f} MB), "
        f"Total = {total_a_mb + total_b_mb:.1f} MB, Errors = {len(summary['errors'])}"
    )
    return 1 if summary["errors"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
