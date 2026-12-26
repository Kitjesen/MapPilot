"""Canonical Asset Hub constants, schema helpers, and public entry points."""
from __future__ import annotations

import re
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[3]
ASSET_HUB_DIR = REPO_ROOT / "sim" / "library" / "asset_hub"
THUMBNAILS_DIR = ASSET_HUB_DIR / "thumbnails"
CATALOG_PATH = ASSET_HUB_DIR / "catalog.json"

CATEGORIES: list[dict[str, str]] = [
    {
        "id": "01_vehicles",
        "label": "车辆载具",
        "en": "Vehicles",
        "description": "Sedans, trucks, ambulances, fire engines, buses, wrecked cars, forklifts",
    },
    {
        "id": "02_humans_survivors",
        "label": "人员幸存者",
        "en": "Humans & Survivors",
        "description": "MakeHuman characters, rescue dummies, survivors, emergency responders",
    },
    {
        "id": "03_buildings_structures",
        "label": "建筑结构",
        "en": "Buildings & Structures",
        "description": "Facades, guardhouses, gates, loading bays, stairwells, doors, arch kits",
    },
    {
        "id": "04_rubble_destruction",
        "label": "废墟碎块",
        "en": "Rubble & Destruction",
        "description": "Rocks, boulders, cliffs, rubble piles, collapsed industrial, debris",
    },
    {
        "id": "05_emergency_rescue",
        "label": "应急救援",
        "en": "Emergency & Rescue",
        "description": "Floodlights, generators, ladders, fire extinguishers, first aid, stretchers, cones, barriers, safety signs",
    },
    {
        "id": "06_street_urban",
        "label": "街道设施",
        "en": "Street & Urban",
        "description": "Streetlamps, traffic lights, road signs, utility poles, benches, trash cans/bags, dumpsters, hydrants, manholes",
    },
    {
        "id": "07_industrial_indoor",
        "label": "工业与室内",
        "en": "Industrial & Indoor",
        "description": "Shipping containers, pipes, valves, electrical cabinets, tanks, crates, barrels, lights, racks, servers, tools, office props",
    },
    {
        "id": "08_vegetation_terrain",
        "label": "植被与地形",
        "en": "Vegetation & Terrain",
        "description": "Trees, pines, firs, grass, weeds, shrubs, ferns, stumps, roots, dead trunks, bark, mountainside",
    },
    {
        "id": "09_vfx_pyro_vdb",
        "label": "火烟体积",
        "en": "VFX Pyro & VDB",
        "description": "OpenVDB .vdb fire, smoke, explosion, and plume volumes",
    },
    {
        "id": "10_pbr_materials",
        "label": "材质贴图",
        "en": "PBR Materials",
        "description": "PBR texture sets (albedo/diffuse, normal, roughness, displacement/ORM) and road decals",
    },
    {
        "id": "11_hdris_skies",
        "label": "环境天空",
        "en": "HDRIs & Skies",
        "description": ".exr and .hdr panoramic HDRI sky maps",
    },
]

CATEGORY_IDS: tuple[str, ...] = tuple(c["id"] for c in CATEGORIES)
CATEGORY_BY_ID: dict[str, dict[str, str]] = {c["id"]: c for c in CATEGORIES}

BIOMES: dict[str, str] = {
    "B1": "Urban Disaster / City Core",
    "B2": "Suburban / Residential Park",
    "B3": "Industrial / Factory / Warehouse",
    "B4": "Indoor / Office / Interior",
    "B5": "Forest / Woodland / Alpine",
    "B6": "Coastal / Cliff / Rocky Terrain",
    "B7": "Arid / Desert / Planetary",
    "B8": "Fire / Night / High-Hazard Rescue",
}


def slugify(text: str) -> str:
    """Convert an arbitrary identifier or filename into a lowercase URL-safe slug."""
    cleaned = re.sub(r"[^a-zA-Z0-9]+", "_", text.strip().lower()).strip("_")
    return cleaned or "asset"


def humanize_name(slug: str) -> str:
    """Convert a snake_case or kebab-case identifier into a clean display title."""
    raw = re.sub(r"[_\-]+", " ", slug).strip()
    acronyms = {"hvac", "lpg", "cnc", "pbr", "hdri", "vdb", "suv", "led", "ac", "usv", "uav", "vfx"}
    words: list[str] = []
    for token in raw.split():
        low = token.lower()
        if low in acronyms:
            words.append(low.upper())
        elif re.fullmatch(r"v\d+", low):
            words.append(token.upper())
        elif token.isdigit():
            words.append(token)
        else:
            words.append(token.capitalize())
    return " ".join(words) or slug


def to_repo_posix(path: Path, repo_root: Path = REPO_ROOT) -> str:
    """Return a repo-relative POSIX path string, falling back to resolved POSIX path."""
    try:
        return path.resolve().relative_to(repo_root.resolve()).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def format_bytes(size_bytes: int) -> str:
    """Format byte count as human-readable KB/MB/GB string."""
    if size_bytes < 1024:
        return f"{size_bytes} B"
    value = float(size_bytes)
    for unit in ("KB", "MB", "GB", "TB"):
        value /= 1024.0
        if value < 1024.0 or unit == "TB":
            return f"{value:.1f} {unit}" if value < 100 else f"{value:.0f} {unit}"
    return f"{size_bytes} B"


def ensure_hub_dirs(hub_dir: Path = ASSET_HUB_DIR) -> None:
    """Create canonical 11 category directories and thumbnails directory non-destructively."""
    hub_dir.mkdir(parents=True, exist_ok=True)
    for cat in CATEGORIES:
        (hub_dir / cat["id"]).mkdir(parents=True, exist_ok=True)
    (hub_dir / "thumbnails").mkdir(parents=True, exist_ok=True)


def normalize_license(raw: str | None) -> str:
    """Normalize license names to concise SPDX-like identifiers."""
    if not raw:
        return "Internal"
    s = raw.strip()
    low = s.lower()
    if "cc0" in low or "creative commons zero" in low or "public domain" in low:
        return "CC0-1.0"
    if "cc-by-sa" in low or "attribution-sharealike" in low:
        return "CC-BY-SA-4.0"
    if "cc-by" in low or "cc by" in low or "creative commons attribution" in low:
        if "3.0" in low:
            return "CC-BY-3.0"
        return "CC-BY-4.0"
    if "apache" in low:
        return "Apache-2.0"
    if "mit-0" in low or "mit no attribution" in low:
        return "MIT-0"
    if low == "mit" or "mit license" in low:
        return "MIT"
    if "bsd" in low:
        return "BSD-3-Clause"
    return s


def format_authors(raw: Any) -> str:
    """Normalize author field from string, list, or Poly Haven dict into a readable string."""
    if not raw:
        return ""
    if isinstance(raw, str):
        return raw.strip()
    if isinstance(raw, dict):
        return ", ".join(str(k).strip() for k in raw.keys() if str(k).strip())
    if isinstance(raw, (list, tuple)):
        return ", ".join(str(x).strip() for x in raw if str(x).strip())
    return str(raw).strip()


__all__ = [
    "ASSET_HUB_DIR",
    "BIOMES",
    "CATALOG_PATH",
    "CATEGORIES",
    "CATEGORY_BY_ID",
    "CATEGORY_IDS",
    "REPO_ROOT",
    "THUMBNAILS_DIR",
    "ensure_hub_dirs",
    "format_authors",
    "format_bytes",
    "humanize_name",
    "normalize_license",
    "slugify",
    "to_repo_posix",
]
