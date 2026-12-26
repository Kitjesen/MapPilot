#!/usr/bin/env python3
"""Fetch legally clean vehicles, emergency/rescue, medical, and SubT models
into sim/library/asset_hub/ from Gazebo Fuel, AWS RoboMaker Hospital World,
and Grab3D CC0.

Strict ownership: writes only to fuel_*, robomaker_*, and grab3d_* asset folders.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import re
import shutil
import ssl
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[3]
ASSET_HUB_ROOT = REPO_ROOT / "sim" / "library" / "asset_hub"

FUEL_API = "https://fuel.gazebosim.org/1.0"
FUEL_WEB = "https://app.gazebosim.org"
ROBOMAKER_REPO = "https://github.com/aws-robotics/aws-robomaker-hospital-world.git"
ROBOMAKER_WEB = "https://github.com/aws-robotics/aws-robomaker-hospital-world/tree/ros2/models"
ROBOMAKER_BRANCH = "ros2"
GRAB3D_API = "https://grab3d.com/api/v1/models.json"
USER_AGENT = "LingTu-AssetHub-Fetcher/1.0"

MAX_MODEL_BYTES = 50 * 1024 * 1024
SSL_CTX = ssl.create_default_context()


@dataclass(frozen=True)
class FuelSpec:
    asset_id: str
    owner: str
    model_name: str
    display_name: str
    category: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]
    source: str = "gazebo_fuel"


@dataclass(frozen=True)
class RoboMakerGitSpec:
    asset_id: str
    repo_dir: str
    display_name: str
    category: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]


@dataclass(frozen=True)
class Grab3DSpec:
    asset_id: str
    slug: str
    display_name: str
    category: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]
    prefer_light: bool = False


FUEL_MANIFEST: tuple[FuelSpec, ...] = (
    # 01_vehicles
    FuelSpec(
        "fuel_ambulance", "OpenRobotics", "Ambulance",
        "Emergency Ambulance", "01_vehicles",
        ("B1", "B2", "B8"), ("ambulance", "vehicle", "emergency", "rescue"),
    ),
    FuelSpec(
        "fuel_ambulance_2", "OpenRobotics", "Ambulance2",
        "Modern Emergency Ambulance", "01_vehicles",
        ("B1", "B2", "B8"), ("ambulance", "vehicle", "emergency", "rescue", "medical"),
    ),
    FuelSpec(
        "fuel_pickup", "OpenRobotics", "Pickup",
        "Utility Pickup Truck", "01_vehicles",
        ("B1", "B2", "B5", "B8"), ("pickup", "truck", "vehicle", "utility"),
    ),
    FuelSpec(
        "fuel_hatchback", "OpenRobotics", "Hatchback",
        "Urban Hatchback Sedan", "01_vehicles",
        ("B1", "B2", "B8"), ("hatchback", "car", "vehicle", "urban"),
    ),
    FuelSpec(
        "fuel_suv", "OpenRobotics", "SUV",
        "Sport Utility Vehicle", "01_vehicles",
        ("B1", "B2", "B5", "B8"), ("suv", "car", "vehicle", "urban"),
    ),
    FuelSpec(
        "fuel_bus", "OpenRobotics", "Bus",
        "City Transit Bus", "01_vehicles",
        ("B1", "B2", "B8"), ("bus", "transit", "vehicle", "urban"),
    ),
    FuelSpec(
        "fuel_fire_truck", "OpenRobotics", "Fire truck",
        "Emergency Fire Truck", "01_vehicles",
        ("B1", "B2", "B8"), ("fire_truck", "vehicle", "emergency", "rescue"),
    ),
    FuelSpec(
        "fuel_delivery_truck", "OpenRobotics", "TruckDelivery",
        "Box Delivery Truck", "01_vehicles",
        ("B1", "B2", "B5", "B8"), ("truck", "delivery", "vehicle", "logistics"),
    ),
    # 02_humans_survivors
    FuelSpec(
        "fuel_rescue_randy", "OpenRobotics", "Rescue Randy",
        "Rescue Randy Manikin", "02_humans_survivors",
        ("B2", "B4", "B6", "B8"), ("rescue_randy", "survivor", "manikin", "subt", "rescue"),
    ),
    FuelSpec(
        "fuel_rescue_randy_sitting", "OpenRobotics", "Rescue Randy Sitting",
        "Rescue Randy Sitting", "02_humans_survivors",
        ("B2", "B4", "B6", "B8"), ("rescue_randy", "survivor", "sitting", "subt", "rescue"),
    ),
    FuelSpec(
        "fuel_survivor_female", "OpenRobotics", "Survivor Female",
        "SubT Disaster Survivor (Female)", "02_humans_survivors",
        ("B2", "B4", "B6", "B8"), ("survivor", "human", "subt", "rescue"),
    ),
    FuelSpec(
        "fuel_survivor_male", "OpenRobotics", "Survivor Male",
        "SubT Disaster Survivor (Male)", "02_humans_survivors",
        ("B2", "B4", "B6", "B8"), ("survivor", "human", "subt", "rescue"),
    ),
    # 04_rubble_destruction
    FuelSpec(
        "fuel_collapsed_industrial", "OpenRobotics", "Collapsed industrial building",
        "Collapsed Industrial Building", "04_rubble_destruction",
        ("B2", "B4", "B6", "B8"), ("collapsed", "industrial", "rubble", "disaster"),
    ),
    FuelSpec(
        "fuel_collapsed_fire_station", "OpenRobotics", "Collapsed Fire Station",
        "Collapsed Fire Station", "04_rubble_destruction",
        ("B2", "B4", "B6", "B8"), ("collapsed", "fire_station", "rubble", "disaster"),
    ),
    FuelSpec(
        "fuel_collapsed_police_station", "OpenRobotics", "Collapsed police station",
        "Collapsed Police Station", "04_rubble_destruction",
        ("B2", "B4", "B6", "B8"), ("collapsed", "police_station", "rubble", "disaster"),
    ),
    FuelSpec(
        "fuel_collapsed_house", "OpenRobotics", "Collapsed House",
        "Collapsed Residential House", "04_rubble_destruction",
        ("B2", "B4", "B6", "B8"), ("collapsed", "house", "rubble", "disaster"),
    ),
    FuelSpec(
        "fuel_tunnel_wall_debris", "OpenRobotics", "Tunnel Wall Debris",
        "SubT Tunnel Wall Debris", "04_rubble_destruction",
        ("B4", "B6", "B8"), ("debris", "rubble", "tunnel", "subt", "disaster"),
    ),
    FuelSpec(
        "fuel_urban_wall_debris", "OpenRobotics", "Urban Wall Debris",
        "SubT Urban Wall Debris", "04_rubble_destruction",
        ("B2", "B4", "B6", "B8"), ("debris", "rubble", "urban", "subt", "disaster"),
    ),
    # 05_emergency_rescue
    FuelSpec(
        "fuel_construction_cone", "OpenRobotics", "Construction Cone",
        "Traffic Safety Cone", "05_emergency_rescue",
        ("B1", "B2", "B5", "B8"), ("cone", "construction", "safety", "hazard"),
    ),
    FuelSpec(
        "fuel_construction_barrel", "OpenRobotics", "Construction Barrel",
        "Construction Warning Barrel", "05_emergency_rescue",
        ("B1", "B2", "B5", "B8"), ("barrel", "construction", "safety", "hazard"),
    ),
    FuelSpec(
        "fuel_jersey_barrier", "OpenRobotics", "Jersey Barrier",
        "Concrete Jersey Barrier", "05_emergency_rescue",
        ("B1", "B2", "B5", "B8"), ("jersey_barrier", "barrier", "roadblock", "safety"),
    ),
    FuelSpec(
        "fuel_fire_extinguisher", "OpenRobotics", "FireExtinguisher",
        "SubT Fire Extinguisher", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("fire_extinguisher", "fire", "safety", "subt", "rescue"),
    ),
    FuelSpec(
        "fuel_emergency_tent", "OpenRobotics", "tent",
        "Emergency Command Tent", "05_emergency_rescue",
        ("B2", "B5", "B6", "B8"), ("tent", "shelter", "triage", "emergency", "rescue"),
    ),
    FuelSpec(
        "fuel_subt_backpack", "OpenRobotics", "Backpack",
        "SubT Emergency Backpack", "05_emergency_rescue",
        ("B2", "B4", "B6", "B8"), ("backpack", "subt", "artifact", "rescue"),
    ),
    FuelSpec(
        "fuel_generator", "OpenRobotics", "Generator",
        "Emergency Power Generator", "05_emergency_rescue",
        ("B2", "B5", "B6", "B8"), ("generator", "power", "emergency", "equipment"),
    ),
    FuelSpec(
        "fuel_climbing_helmet", "OpenRobotics", "Climbing Helmet With Light",
        "Rescue Helmet with Headlamp", "05_emergency_rescue",
        ("B4", "B6", "B8"), ("helmet", "headlamp", "subt", "safety", "rescue"),
    ),
    FuelSpec(
        "fuel_climbing_rope", "OpenRobotics", "Climbing Rope",
        "SubT Rescue Climbing Rope", "05_emergency_rescue",
        ("B4", "B6", "B8"), ("rope", "climbing_rope", "subt", "artifact", "rescue"),
    ),
    # 06_street_urban
    FuelSpec(
        "fuel_dumpster", "OpenRobotics", "Dumpster",
        "Urban Waste Dumpster", "06_street_urban",
        ("B1", "B2", "B5", "B8"), ("dumpster", "urban", "street", "waste"),
    ),
    FuelSpec(
        "fuel_stop_light", "OpenRobotics", "Stop light",
        "Traffic Signal Light", "06_street_urban",
        ("B1", "B2", "B8"), ("traffic_light", "stop_light", "street", "urban"),
    ),
    FuelSpec(
        "fuel_stop_sign", "OpenRobotics", "Stop Sign",
        "Road Stop Sign", "06_street_urban",
        ("B1", "B2", "B8"), ("stop_sign", "sign", "traffic", "street", "urban"),
    ),
    FuelSpec(
        "fuel_lamp_post", "OpenRobotics", "Lamp Post",
        "Urban Street Lamp Post", "06_street_urban",
        ("B1", "B2", "B8"), ("lamp_post", "street_light", "urban", "lighting"),
    ),
    FuelSpec(
        "fuel_fire_hydrant", "OpenRobotics", "Fire hydrant",
        "Street Fire Hydrant", "06_street_urban",
        ("B1", "B2", "B8"), ("fire_hydrant", "hydrant", "fire", "street", "urban"),
    ),
)

# AWS RoboMaker Hospital World medical models hosted on OpenRobotics Fuel
# (referenced directly in aws-robomaker-hospital-world/worlds/hospital.world).
ROBOMAKER_FUEL_MANIFEST: tuple[FuelSpec, ...] = (
    FuelSpec(
        "robomaker_trolley_bed", "OpenRobotics", "TrolleyBed",
        "Hospital Emergency Stretcher Bed", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("stretcher", "trolley_bed", "medical", "hospital", "rescue"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_patient_wheelchair", "OpenRobotics", "PatientWheelChair",
        "Medical Patient Wheelchair", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("wheelchair", "medical", "hospital", "triage"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_hospital_bed", "OpenRobotics", "MalePatientBed",
        "Hospital Patient Bed", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("hospital_bed", "medical", "triage", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_instrument_cart", "OpenRobotics", "InstrumentCart2",
        "Medical Instrument Cart", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("medical_cart", "instrument_cart", "hospital", "triage"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_surgical_trolley", "OpenRobotics", "SurgicalTrolleyMed",
        "Surgical Medicine Trolley", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("surgical_trolley", "medical_cart", "hospital", "emergency"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_xray_machine", "OpenRobotics", "XRayMachine",
        "Mobile X-Ray Machine", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("xray", "medical", "equipment", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_anesthesia_machine", "OpenRobotics", "AnesthesiaMachine",
        "Anesthesia Medical Workstation", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("anesthesia", "medical", "equipment", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_iv_stand", "OpenRobotics", "IVStand",
        "Medical IV Drip Stand", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("iv_stand", "medical", "triage", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_bp_monitor", "OpenRobotics", "BloodPressureMonitor",
        "Blood Pressure Vital Monitor", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("monitor", "vitals", "medical", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_storage_rack", "OpenRobotics", "StorageRackCoverOpen",
        "Medical Supply Storage Rack", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("storage_rack", "medical", "hospital", "supplies"),
        source="aws_robomaker_hospital_fuel",
    ),
    FuelSpec(
        "robomaker_scrubs", "OpenRobotics", "Scrubs",
        "Medical Scrubs Uniform Rack", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("scrubs", "medical", "ppe", "hospital"),
        source="aws_robomaker_hospital_fuel",
    ),
)

# AWS RoboMaker Hospital World models committed directly in the MIT-0 GitHub repo.
ROBOMAKER_GIT_MANIFEST: tuple[RoboMakerGitSpec, ...] = (
    RoboMakerGitSpec(
        "robomaker_nurses_station", "aws_robomaker_hospital_nursesstation_01",
        "Hospital Triage Nurses Station", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("nurses_station", "triage", "hospital", "medical"),
    ),
    RoboMakerGitSpec(
        "robomaker_hospital_sign", "aws_robomaker_hospital_hospitalsign_01",
        "Hospital Emergency Sign", "05_emergency_rescue",
        ("B1", "B2", "B8"), ("hospital_sign", "sign", "medical", "emergency"),
    ),
    RoboMakerGitSpec(
        "robomaker_privacy_curtain", "aws_robomaker_hospital_curtain_closed_01",
        "Medical Triage Privacy Curtain", "05_emergency_rescue",
        ("B1", "B2", "B6", "B8"), ("curtain", "triage", "hospital", "medical"),
    ),
    RoboMakerGitSpec(
        "robomaker_hospital_ramp", "aws_robomaker_hospital_ramp_01",
        "Hospital Accessibility Ramp", "05_emergency_rescue",
        ("B1", "B2", "B8"), ("ramp", "hospital", "accessibility", "medical"),
    ),
)

# Grab3D CC0 realistic urban & emergency props (style == "realistic", CC0-1.0).
GRAB3D_MANIFEST: tuple[Grab3DSpec, ...] = (
    Grab3DSpec(
        "grab3d_sandbags", "sandbags",
        "Emergency Sandbag Barrier", "05_emergency_rescue",
        ("B2", "B4", "B6", "B8"), ("sandbags", "flood", "barrier", "disaster", "emergency"),
    ),
    Grab3DSpec(
        "grab3d_construction_barricade", "construction-barricade",
        "Hazard Construction Barricade", "05_emergency_rescue",
        ("B1", "B2", "B5", "B8"), ("barricade", "construction", "hazard", "emergency"),
    ),
    Grab3DSpec(
        "grab3d_road_barrier", "road-barrier",
        "Red-White Road Closure Barrier", "05_emergency_rescue",
        ("B1", "B2", "B8"), ("road_barrier", "barricade", "roadwork", "safety"),
    ),
    Grab3DSpec(
        "grab3d_barbed_wire_fence", "barbed-wire-fence",
        "Perimeter Barbed Wire Fence", "05_emergency_rescue",
        ("B2", "B4", "B5", "B8"), ("fence", "barbed_wire", "perimeter", "security"),
    ),
    Grab3DSpec(
        "grab3d_bus_stop_shelter", "bus-stop-shelter",
        "Urban Bus Stop Shelter", "06_street_urban",
        ("B1", "B2", "B8"), ("bus_stop", "shelter", "street", "urban"),
    ),
    Grab3DSpec(
        "grab3d_traffic_light", "traffic-light",
        "Urban Traffic Signal Light (PBR)", "06_street_urban",
        ("B1", "B2", "B8"), ("traffic_light", "signal", "street", "urban"),
    ),
    Grab3DSpec(
        "grab3d_street_light", "street-light",
        "Urban Street Light Pole (PBR)", "06_street_urban",
        ("B1", "B2", "B8"), ("street_light", "lamp_post", "street", "urban"),
    ),
    Grab3DSpec(
        "grab3d_shipping_container", "shipping-container-proz",
        "Industrial Shipping Container", "06_street_urban",
        ("B1", "B2", "B5", "B8"), ("shipping_container", "cargo", "industrial", "urban"),
    ),
    Grab3DSpec(
        "grab3d_utility_cabinet", "utility-cabinet",
        "Roadside Electrical Utility Cabinet", "06_street_urban",
        ("B1", "B2", "B5", "B8"), ("utility_cabinet", "electrical", "street", "urban"),
    ),
    Grab3DSpec(
        "grab3d_chain_link_fence", "chain-link-fence",
        "Industrial Chain Link Fence", "06_street_urban",
        ("B1", "B2", "B5", "B8"), ("fence", "chain_link", "industrial", "urban"),
    ),
)


def normalize_license(raw: str | None) -> str:
    """Validate and normalize permissive open licenses; reject NC/ND/unknown."""
    text = (raw or "").strip()
    low = text.lower()
    if any(bad in low for bad in ("noncommercial", "non-commercial", "-nc", "noderiv", "-nd", "gpl")):
        raise ValueError(f"Disallowed license: {raw!r}")
    if "zero" in low or "cc0" in low or "public domain" in low:
        return "CC0-1.0"
    if "attribution" in low and "share" not in low:
        if "4.0" in low:
            return "CC-BY-4.0"
        if "3.0" in low:
            return "CC-BY-3.0"
        return "CC-BY-4.0"
    if low in ("cc-by-4.0", "cc-by"):
        return "CC-BY-4.0"
    if "apache" in low and "2" in low:
        return "Apache-2.0"
    if "mit-0" in low or "mit no attribution" in low:
        return "MIT-0"
    if low == "mit":
        return "MIT"
    raise ValueError(f"Unverified or unsupported license: {raw!r}")


def http_get_bytes(url: str, timeout: int = 45, retries: int = 3) -> bytes:
    last_err: Exception | None = None
    for attempt in range(retries):
        req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
        try:
            with urllib.request.urlopen(req, timeout=timeout, context=SSL_CTX) as resp:
                return resp.read()
        except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError, OSError) as exc:
            last_err = exc
            if isinstance(exc, urllib.error.HTTPError) and exc.code in (400, 403, 404):
                raise
            time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"GET failed after {retries} attempts for {url}: {last_err}")


def http_get_json(url: str, timeout: int = 30) -> Any:
    return json.loads(http_get_bytes(url, timeout=timeout).decode("utf-8", errors="replace"))


def flatten_single_root(dest: Path) -> None:
    """If an archive unpacked into a single wrapper directory, hoist its contents."""
    while True:
        entries = [p for p in dest.iterdir() if p.name != "__MACOSX"]
        if len(entries) == 1 and entries[0].is_dir():
            wrapper = entries[0]
            # Avoid flattening standard Gazebo model subdirectories.
            if wrapper.name.lower() in ("meshes", "materials", "thumbnails"):
                break
            tmp_move = dest / f"__hoist_{wrapper.name}"
            wrapper.rename(tmp_move)
            for child in list(tmp_move.iterdir()):
                child.rename(dest / child.name)
            tmp_move.rmdir()
        else:
            break


def extract_zip_safe(zip_path: Path, dest: Path) -> None:
    """Extract zip safely while preventing path traversal outside dest."""
    dest.mkdir(parents=True, exist_ok=True)
    resolved_dest = dest.resolve()
    with zipfile.ZipFile(zip_path, "r") as zf:
        for member in zf.infolist():
            if member.is_dir():
                continue
            target = (dest / member.filename).resolve()
            if not str(target).startswith(str(resolved_dest)):
                raise ValueError(f"Zip path traversal blocked: {member.filename}")
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(member, "r") as src, open(target, "wb") as dst:
                shutil.copyfileobj(src, dst)
    flatten_single_root(dest)


def sdf_visual_meshes(asset_dir: Path) -> list[str]:
    """Return normalized relative mesh paths referenced by <visual> tags in model.sdf."""
    sdf_files = sorted(asset_dir.glob("*.sdf"))
    found: list[str] = []
    for sdf in sdf_files:
        try:
            tree = ET.parse(sdf)
            root = tree.getroot()
        except ET.ParseError:
            continue
        for visual in root.iter("visual"):
            for uri_el in visual.iter("uri"):
                raw = (uri_el.text or "").strip()
                if not raw:
                    continue
                # Strip model://<Name>/ or file:// prefixes to relative path.
                rel = re.sub(r"^model://[^/]+/", "", raw)
                rel = re.sub(r"^file://", "", rel).lstrip("/")
                if rel and (asset_dir / rel).is_file():
                    found.append(rel.replace("\\", "/"))
    return found


def has_sibling_mtl(obj_path: Path, asset_dir: Path) -> bool:
    """Check if an OBJ has a corresponding .mtl file or mtllib reference on disk."""
    if obj_path.with_suffix(".mtl").is_file():
        return True
    try:
        with open(obj_path, "r", encoding="utf-8", errors="ignore") as f:
            for _ in range(40):
                line = f.readline()
                if not line:
                    break
                if line.lower().startswith("mtllib "):
                    mtl_name = line.split(None, 1)[1].strip()
                    if (obj_path.parent / mtl_name).is_file() or (asset_dir / mtl_name).is_file():
                        return True
    except OSError:
        pass
    return False


def pick_primary_mesh(asset_dir: Path) -> tuple[str, str]:
    """Select the best visual primary mesh (prefer OBJ with MTL, else DAE, else OBJ/GLB)."""
    sdf_vis = set(sdf_visual_meshes(asset_dir))
    candidates: list[Path] = []
    for ext in ("*.glb", "*.obj", "*.dae"):
        candidates.extend(asset_dir.rglob(ext))
    # Filter out macOS metadata and tiny empty files.
    candidates = [p for p in candidates if "__MACOSX" not in p.parts and p.stat().st_size > 0]
    if not candidates:
        raise FileNotFoundError(f"No .glb/.obj/.dae mesh found in {asset_dir}")

    def score(path: Path) -> tuple[int, int, int, int, int]:
        rel = path.relative_to(asset_dir).as_posix()
        low = rel.lower()
        is_collision = any(tok in low for tok in ("collision", "_col.", "/col_", "collider"))
        is_low_lod = "_low." in low or "lod" in low
        in_sdf_vis = rel in sdf_vis
        ext = path.suffix.lower()
        if ext == ".glb":
            fmt_rank = 4
        elif ext == ".obj" and has_sibling_mtl(path, asset_dir):
            fmt_rank = 3
        elif ext == ".dae":
            fmt_rank = 2
        else:
            fmt_rank = 1
        is_visual_named = "visual" in low
        return (
            0 if is_collision else 1,
            1 if in_sdf_vis else 0,
            fmt_rank,
            0 if is_low_lod else 1,
            1 if is_visual_named else 0,
        )

    best = max(candidates, key=lambda p: (score(p), p.stat().st_size))
    rel = best.relative_to(asset_dir).as_posix()
    return rel, best.suffix.lower().lstrip(".")


def pick_thumbnail(asset_dir: Path) -> str:
    """Select an existing local thumbnail image if present."""
    thumb_dir = asset_dir / "thumbnails"
    if thumb_dir.is_dir():
        # Gazebo Fuel renders 1.png..5.png; 1.png is canonical isometric view.
        for preferred in ("1.png", "3.png", "5.png", "thumb.webp", "thumb.jpg", "thumb.png"):
            cand = thumb_dir / preferred
            if cand.is_file() and cand.stat().st_size > 0:
                return cand.relative_to(asset_dir).as_posix()
        for ext in ("*.png", "*.webp", "*.jpg", "*.jpeg"):
            matches = sorted(thumb_dir.glob(ext))
            if matches:
                return matches[0].relative_to(asset_dir).as_posix()
    return ""


def folder_size_bytes(path: Path) -> int:
    return sum(p.stat().st_size for p in path.rglob("*") if p.is_file())


def write_asset_json(
    asset_dir: Path,
    *,
    asset_id: str,
    name: str,
    category: str,
    primary_file: str,
    fmt: str,
    source: str,
    license_id: str,
    author: str,
    source_url: str,
    biomes: tuple[str, ...],
    tags: tuple[str, ...],
    thumbnail: str,
) -> dict[str, Any]:
    primary_abs = asset_dir / primary_file
    if not primary_abs.is_file() or primary_abs.stat().st_size == 0:
        raise FileNotFoundError(f"Primary file missing or empty: {primary_abs}")
    if thumbnail and not (asset_dir / thumbnail).is_file():
        thumbnail = ""
    meta: dict[str, Any] = {
        "id": asset_id,
        "name": name,
        "category": category,
        "kind": "model_3d",
        "format": fmt,
        "primary_file": primary_file,
        "source": source,
        "origin": "external_new",
        "license": license_id,
        "author": author,
        "source_url": source_url,
        "biomes": list(biomes),
        "tags": list(tags),
        "maps": {},
        "thumbnail": thumbnail,
    }
    (asset_dir / "asset.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return meta


def fetch_fuel_item(spec: FuelSpec, hub_root: Path, max_bytes: int, overwrite: bool) -> dict[str, Any]:
    dest = hub_root / spec.category / spec.asset_id
    if dest.exists() and (dest / "asset.json").is_file() and not overwrite:
        existing = json.loads((dest / "asset.json").read_text(encoding="utf-8"))
        if (dest / existing["primary_file"]).is_file():
            return {"status": "cached", "meta": existing, "bytes": folder_size_bytes(dest)}

    enc_owner = urllib.parse.quote(spec.owner, safe="")
    enc_name = urllib.parse.quote(spec.model_name, safe="")
    meta_url = f"{FUEL_API}/{enc_owner}/models/{enc_name}"
    info = http_get_json(meta_url)

    license_id = normalize_license(info.get("license_name"))
    filesize = int(info.get("filesize") or 0)
    if filesize > max_bytes:
        raise ValueError(f"{spec.asset_id} exceeds size cap: {filesize / 1e6:.2f} MB")

    zip_url = f"{FUEL_API}/{enc_owner}/models/{enc_name}/tip/{enc_name}.zip"
    zip_data = http_get_bytes(zip_url, timeout=90)
    if len(zip_data) > max_bytes:
        raise ValueError(f"{spec.asset_id} zip exceeds size cap: {len(zip_data) / 1e6:.2f} MB")

    if dest.exists():
        shutil.rmtree(dest)
    with tempfile.TemporaryDirectory(prefix="lingtu_fuel_") as tmp:
        zip_path = Path(tmp) / "model.zip"
        zip_path.write_bytes(zip_data)
        extract_zip_safe(zip_path, dest)

    primary_file, fmt = pick_primary_mesh(dest)
    thumbnail = pick_thumbnail(dest)
    source_url = f"{FUEL_WEB}/{enc_owner}/fuel/models/{enc_name}"
    meta = write_asset_json(
        dest,
        asset_id=spec.asset_id,
        name=spec.display_name,
        category=spec.category,
        primary_file=primary_file,
        fmt=fmt,
        source=spec.source,
        license_id=license_id,
        author=spec.owner,
        source_url=source_url,
        biomes=spec.biomes,
        tags=spec.tags,
        thumbnail=thumbnail,
    )
    return {"status": "downloaded", "meta": meta, "bytes": folder_size_bytes(dest)}


def fetch_robomaker_git_batch(
    specs: tuple[RoboMakerGitSpec, ...], hub_root: Path, max_bytes: int, overwrite: bool
) -> list[dict[str, Any]]:
    results: list[dict[str, Any]] = []
    pending: list[RoboMakerGitSpec] = []
    for spec in specs:
        dest = hub_root / spec.category / spec.asset_id
        if dest.exists() and (dest / "asset.json").is_file() and not overwrite:
            existing = json.loads((dest / "asset.json").read_text(encoding="utf-8"))
            if (dest / existing["primary_file"]).is_file():
                results.append({"status": "cached", "meta": existing, "bytes": folder_size_bytes(dest)})
                continue
        pending.append(spec)

    if not pending:
        return results

    with tempfile.TemporaryDirectory(prefix="lingtu_robomaker_") as tmp:
        clone_dir = Path(tmp) / "repo"
        # Cone mode automatically includes root files like LICENSE alongside directories.
        sparse_paths = [f"models/{s.repo_dir}" for s in pending]
        subprocess.run(
            [
                "git", "clone", "--depth", "1", "--filter=blob:none",
                "--sparse", "--branch", ROBOMAKER_BRANCH, ROBOMAKER_REPO, str(clone_dir),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        subprocess.run(
            ["git", "-C", str(clone_dir), "sparse-checkout", "set", *sparse_paths],
            check=True,
            capture_output=True,
            text=True,
        )

        # Verify MIT-0 license text from the cloned repo itself.
        lic_file = clone_dir / "LICENSE"
        lic_text = lic_file.read_text(encoding="utf-8", errors="replace") if lic_file.is_file() else ""
        if "without restriction" not in lic_text.lower():
            raise ValueError("AWS RoboMaker Hospital World LICENSE verification failed")

        for spec in pending:
            src_dir = clone_dir / "models" / spec.repo_dir
            if not src_dir.is_dir():
                raise FileNotFoundError(f"Missing RoboMaker model directory: {src_dir}")
            size = folder_size_bytes(src_dir)
            if size > max_bytes:
                raise ValueError(f"{spec.asset_id} exceeds size cap: {size / 1e6:.2f} MB")

            dest = hub_root / spec.category / spec.asset_id
            if dest.exists():
                shutil.rmtree(dest)
            shutil.copytree(src_dir, dest)
            shutil.copy2(lic_file, dest / "LICENSE.txt")

            primary_file, fmt = pick_primary_mesh(dest)
            thumbnail = pick_thumbnail(dest)
            meta = write_asset_json(
                dest,
                asset_id=spec.asset_id,
                name=spec.display_name,
                category=spec.category,
                primary_file=primary_file,
                fmt=fmt,
                source="aws_robomaker_hospital_world",
                license_id="MIT-0",
                author="AWS RoboMaker",
                source_url=f"{ROBOMAKER_WEB}/{spec.repo_dir}",
                biomes=spec.biomes,
                tags=spec.tags,
                thumbnail=thumbnail,
            )
            results.append({"status": "downloaded", "meta": meta, "bytes": folder_size_bytes(dest)})

    return results


def fetch_grab3d_batch(
    specs: tuple[Grab3DSpec, ...], hub_root: Path, max_bytes: int, overwrite: bool
) -> list[dict[str, Any]]:
    results: list[dict[str, Any]] = []
    pending: list[Grab3DSpec] = []
    for spec in specs:
        dest = hub_root / spec.category / spec.asset_id
        if dest.exists() and (dest / "asset.json").is_file() and not overwrite:
            existing = json.loads((dest / "asset.json").read_text(encoding="utf-8"))
            if (dest / existing["primary_file"]).is_file():
                results.append({"status": "cached", "meta": existing, "bytes": folder_size_bytes(dest)})
                continue
        pending.append(spec)

    if not pending:
        return results

    catalog = http_get_json(GRAB3D_API, timeout=40)
    by_slug = {m.get("slug"): m for m in catalog.get("models", [])}

    def download_one(spec: Grab3DSpec) -> dict[str, Any]:
        item = by_slug.get(spec.slug)
        if not item:
            raise KeyError(f"Grab3D slug not found: {spec.slug}")
        if str(item.get("style", "")).lower() != "realistic":
            raise ValueError(f"Grab3D model {spec.slug} is not realistic: {item.get('style')!r}")
        license_id = normalize_license(item.get("license"))

        glbs = [f for f in item.get("files", []) if f.get("format") == "glb"]
        if not glbs:
            raise FileNotFoundError(f"No GLB file listed for Grab3D {spec.slug}")
        preferred_variant = "light" if spec.prefer_light else "full"
        chosen = next((f for f in glbs if f.get("variant") == preferred_variant), glbs[0])
        if int(chosen.get("bytes") or 0) > max_bytes:
            light = next((f for f in glbs if f.get("variant") == "light"), None)
            if light and int(light.get("bytes") or 0) <= max_bytes:
                chosen = light
            else:
                raise ValueError(f"{spec.asset_id} exceeds size cap")

        dest = hub_root / spec.category / spec.asset_id
        if dest.exists():
            shutil.rmtree(dest)
        (dest / "meshes").mkdir(parents=True, exist_ok=True)
        glb_name = Path(chosen["file"]).name
        glb_bytes = http_get_bytes(chosen["url"], timeout=90)
        if len(glb_bytes) > max_bytes or not glb_bytes.startswith(b"glTF"):
            raise ValueError(f"Invalid GLB payload for {spec.asset_id}")
        (dest / "meshes" / glb_name).write_bytes(glb_bytes)

        thumbnail = ""
        media = item.get("media") or {}
        thumb_url = media.get("thumbnailSmall") or media.get("og") or media.get("thumbnail")
        if thumb_url:
            try:
                ext = Path(urllib.parse.urlparse(thumb_url).path).suffix or ".webp"
                tbytes = http_get_bytes(thumb_url, timeout=30)
                if tbytes:
                    (dest / "thumbnails").mkdir(parents=True, exist_ok=True)
                    tname = f"thumb{ext}"
                    (dest / "thumbnails" / tname).write_bytes(tbytes)
                    thumbnail = f"thumbnails/{tname}"
            except Exception:
                thumbnail = ""

        meta = write_asset_json(
            dest,
            asset_id=spec.asset_id,
            name=spec.display_name,
            category=spec.category,
            primary_file=f"meshes/{glb_name}",
            fmt="glb",
            source="grab3d_cc0",
            license_id=license_id,
            author="Grab3D",
            source_url=item.get("page") or f"https://grab3d.com/models/{item.get('category')}/{spec.slug}/",
            biomes=spec.biomes,
            tags=spec.tags,
            thumbnail=thumbnail,
        )
        return {"status": "downloaded", "meta": meta, "bytes": folder_size_bytes(dest)}

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        futs = {pool.submit(download_one, s): s for s in pending}
        for fut in concurrent.futures.as_completed(futs):
            spec = futs[fut]
            try:
                results.append(fut.result())
            except Exception as exc:
                results.append({"status": "error", "id": spec.asset_id, "error": str(exc)})
    return results


def verify_owned_assets(hub_root: Path) -> list[dict[str, Any]]:
    """Verify every fuel_*, robomaker_*, and grab3d_* folder on disk."""
    prefixes = ("fuel_", "robomaker_", "grab3d_")
    report: list[dict[str, Any]] = []
    for cat_dir in sorted(hub_root.iterdir()):
        if not cat_dir.is_dir():
            continue
        for asset_dir in sorted(cat_dir.iterdir()):
            if not asset_dir.is_dir() or not asset_dir.name.startswith(prefixes):
                continue
            meta_path = asset_dir / "asset.json"
            if not meta_path.is_file():
                report.append({"id": asset_dir.name, "ok": False, "error": "missing asset.json"})
                continue
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            primary = asset_dir / meta.get("primary_file", "")
            thumb_rel = meta.get("thumbnail", "")
            thumb_ok = (not thumb_rel) or (asset_dir / thumb_rel).is_file()
            ok = primary.is_file() and primary.stat().st_size > 0 and thumb_ok
            report.append({
                "id": meta["id"],
                "category": meta["category"],
                "format": meta["format"],
                "license": meta["license"],
                "source": meta["source"],
                "primary_file": meta["primary_file"],
                "thumbnail": thumb_rel,
                "bytes": folder_size_bytes(asset_dir),
                "ok": ok,
            })
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description="Fetch robotics vehicles, rescue, medical, and SubT 3D assets.")
    parser.add_argument("--hub-root", type=Path, default=ASSET_HUB_ROOT, help="Target asset_hub directory.")
    parser.add_argument(
        "--sources",
        default="fuel,robomaker,grab3d",
        help="Comma-separated sources to fetch: fuel, robomaker, grab3d.",
    )
    parser.add_argument("--max-mb", type=float, default=50.0, help="Max size per asset in MB.")
    parser.add_argument("--overwrite", action="store_true", help="Re-download existing asset folders.")
    parser.add_argument("--verify-only", action="store_true", help="Verify existing downloaded assets only.")
    parser.add_argument("--workers", type=int, default=4, help="Parallel download workers.")
    args = parser.parse_args()

    hub_root: Path = args.hub_root
    hub_root.mkdir(parents=True, exist_ok=True)
    max_bytes = int(args.max_mb * 1024 * 1024)

    if args.verify_only:
        report = verify_owned_assets(hub_root)
        bad = [r for r in report if not r.get("ok")]
        total_mb = sum(r.get("bytes", 0) for r in report) / 1e6
        print(f"Verified {len(report)} assets ({len(bad)} failed), total {total_mb:.2f} MB")
        for r in bad:
            print("  FAIL:", r)
        return 1 if bad else 0

    selected = {s.strip().lower() for s in args.sources.split(",") if s.strip()}
    all_results: list[dict[str, Any]] = []

    fuel_specs: list[FuelSpec] = []
    if "fuel" in selected:
        fuel_specs.extend(FUEL_MANIFEST)
    if "robomaker" in selected:
        fuel_specs.extend(ROBOMAKER_FUEL_MANIFEST)

    if fuel_specs:
        print(f"[Fuel] Fetching {len(fuel_specs)} OpenRobotics / RoboMaker-Fuel models...")
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.workers) as pool:
            futs = {
                pool.submit(fetch_fuel_item, spec, hub_root, max_bytes, args.overwrite): spec
                for spec in fuel_specs
            }
            for fut in concurrent.futures.as_completed(futs):
                spec = futs[fut]
                try:
                    res = fut.result()
                    m = res["meta"]
                    print(
                        f"  [{res['status']}] {m['category']}/{m['id']} "
                        f"({m['format']}, {m['license']}, {res['bytes']/1e6:.2f} MB, "
                        f"mesh={m['primary_file']}, thumb={m['thumbnail'] or '-'})"
                    )
                    all_results.append(res)
                except Exception as exc:
                    print(f"  [ERROR] {spec.category}/{spec.asset_id}: {exc}", file=sys.stderr)
                    all_results.append({"status": "error", "id": spec.asset_id, "error": str(exc)})

    if "robomaker" in selected:
        print(f"[RoboMaker Git] Fetching {len(ROBOMAKER_GIT_MANIFEST)} MIT-0 models via sparse clone...")
        try:
            git_res = fetch_robomaker_git_batch(ROBOMAKER_GIT_MANIFEST, hub_root, max_bytes, args.overwrite)
            for res in git_res:
                m = res["meta"]
                print(
                    f"  [{res['status']}] {m['category']}/{m['id']} "
                    f"({m['format']}, {m['license']}, {res['bytes']/1e6:.2f} MB, mesh={m['primary_file']})"
                )
            all_results.extend(git_res)
        except Exception as exc:
            print(f"  [ERROR] RoboMaker Git batch failed: {exc}", file=sys.stderr)
            all_results.append({"status": "error", "id": "robomaker_git", "error": str(exc)})

    if "grab3d" in selected:
        print(f"[Grab3D] Fetching {len(GRAB3D_MANIFEST)} CC0 realistic GLB models...")
        try:
            g_res = fetch_grab3d_batch(GRAB3D_MANIFEST, hub_root, max_bytes, args.overwrite)
            for res in g_res:
                if res["status"] == "error":
                    print(f"  [ERROR] {res['id']}: {res['error']}", file=sys.stderr)
                else:
                    m = res["meta"]
                    print(
                        f"  [{res['status']}] {m['category']}/{m['id']} "
                        f"({m['format']}, {m['license']}, {res['bytes']/1e6:.2f} MB, "
                        f"mesh={m['primary_file']}, thumb={m['thumbnail'] or '-'})"
                    )
            all_results.extend(g_res)
        except Exception as exc:
            print(f"  [ERROR] Grab3D batch failed: {exc}", file=sys.stderr)
            all_results.append({"status": "error", "id": "grab3d", "error": str(exc)})

    errors = [r for r in all_results if r.get("status") == "error"]
    verified = verify_owned_assets(hub_root)
    bad = [r for r in verified if not r.get("ok")]
    total_mb = sum(r.get("bytes", 0) for r in verified) / 1e6
    print(f"\n=== SUMMARY: {len(verified)} verified assets ({len(bad)} invalid, {len(errors)} fetch errors), {total_mb:.2f} MB ===")
    return 1 if (errors or bad) else 0


if __name__ == "__main__":
    raise SystemExit(main())
