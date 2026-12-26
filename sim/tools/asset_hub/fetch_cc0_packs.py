"""Download CC0 disaster, urban, and weather assets from Poly Haven and ambientCG.

Populates ph_* and acg_* subfolders under sim/library/asset_hub/ with verified
2K assets, preview thumbnails, and asset.json manifests for automatic indexing.
Skips any Poly Haven slug already cached locally and supports idempotent reruns.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
from pathlib import Path
from typing import Any

USER_AGENT = "LingTu-AssetHub/1.0"
HTTP_TIMEOUT_S = 60
MAX_RETRIES = 2
REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_HUB_ROOT = REPO_ROOT / "sim" / "library" / "asset_hub"

LOCAL_POLYHAVEN_DIRS = (
    REPO_ROOT / "build" / "planetary_assets" / "polyhaven",
    REPO_ROOT / "sim" / "output" / "disaster_world" / "_asset_cache",
    REPO_ROOT / "sim" / "library" / "sources" / "polyhaven",
)

PH_MAP_KEYS = (
    ("albedo", ("Diffuse", "diff", "col")),
    ("normal", ("nor_gl",)),
    ("roughness", ("Rough", "rough")),
    ("displacement", ("Displacement", "disp")),
)

ACG_MAP_PATTERNS = (
    ("albedo", ("_color.", "_albedo.", "_diffuse.")),
    ("normal", ("_normalgl.",)),
    ("roughness", ("_roughness.",)),
    ("displacement", ("_displacement.", "_height.")),
    ("ao", ("_ambientocclusion.", "_ao.")),
    ("metalness", ("_metalness.", "_metallic.")),
    ("opacity", ("_opacity.", "_alpha.")),
)


@dataclass(frozen=True)
class AssetSpec:
    source: str  # "polyhaven" | "ambientcg"
    kind: str  # "hdri" | "pbr_material" | "model_3d"
    slug: str
    category: str
    biomes: tuple[str, ...]
    tags: tuple[str, ...]


CURATED_ASSETS: tuple[AssetSpec, ...] = (
    # 1. Poly Haven 2K EXR HDRIs (6 multi-climate skies, ~108 MB)
    AssetSpec("polyhaven", "hdri", "qwantani_night_puresky", "11_hdris_skies", ("B8",), ("night", "blackout", "sky")),
    AssetSpec("polyhaven", "hdri", "kloppenheim_02_puresky", "11_hdris_skies", ("B8",), ("night", "moonlit", "sky")),
    AssetSpec("polyhaven", "hdri", "snow_field_puresky", "11_hdris_skies", ("B6",), ("snow", "blizzard", "winter", "sky")),
    AssetSpec("polyhaven", "hdri", "evening_road_01_puresky", "11_hdris_skies", ("B1", "B2"), ("dusk", "evening", "urban", "sky")),
    AssetSpec("polyhaven", "hdri", "rogland_clear_night", "11_hdris_skies", ("B8",), ("night", "dark", "blackout", "stars")),
    AssetSpec("polyhaven", "hdri", "approaching_storm", "11_hdris_skies", ("B1", "B2", "B5"), ("storm", "overcast", "rain", "sky")),
    # 2. Poly Haven 2K PBR Disaster & Weather Textures (12 sets, ~128 MB)
    AssetSpec("polyhaven", "pbr_material", "damaged_concrete_floor", "10_pbr_materials", ("B1", "B3"), ("concrete", "damaged", "cracked", "urban")),
    AssetSpec("polyhaven", "pbr_material", "chipped_concrete", "10_pbr_materials", ("B1", "B3", "B4"), ("concrete", "chipped", "weathered", "disaster")),
    AssetSpec("polyhaven", "pbr_material", "brick_gravel", "10_pbr_materials", ("B1", "B3"), ("rubble", "brick", "gravel", "debris")),
    AssetSpec("polyhaven", "pbr_material", "asphalt_snow", "10_pbr_materials", ("B1", "B6"), ("asphalt", "snow", "winter", "road")),
    AssetSpec("polyhaven", "pbr_material", "corrugated_iron", "10_pbr_materials", ("B2", "B4"), ("metal", "corrugated", "industrial", "roofing")),
    AssetSpec("polyhaven", "pbr_material", "rusty_metal_04", "10_pbr_materials", ("B2", "B4"), ("metal", "rust", "corroded", "industrial")),
    AssetSpec("polyhaven", "pbr_material", "muddy_tracks", "10_pbr_materials", ("B5", "B7"), ("mud", "wet", "tracks", "flood")),
    AssetSpec("polyhaven", "pbr_material", "mud_cracked_dry_riverbed_002", "10_pbr_materials", ("B5", "B7"), ("mud", "cracked", "dry", "terrain")),
    AssetSpec("polyhaven", "pbr_material", "snow_03", "10_pbr_materials", ("B6",), ("snow", "trampled", "winter", "slush")),
    AssetSpec("polyhaven", "pbr_material", "road_damaged", "10_pbr_materials", ("B1", "B2", "B3"), ("road", "asphalt", "damaged", "crumbling")),
    AssetSpec("polyhaven", "pbr_material", "broken_brick_wall", "10_pbr_materials", ("B1", "B3"), ("brick", "broken", "wall", "ruin")),
    AssetSpec("polyhaven", "pbr_material", "rusty_corrugated_iron", "10_pbr_materials", ("B2", "B3", "B4"), ("metal", "rust", "corrugated", "shelter")),
    # 3. Poly Haven 2K glTF 3D Models (16 urban/disaster/industrial/vehicle/rescue models, ~174 MB)
    AssetSpec("polyhaven", "model_3d", "covered_car", "01_vehicles", ("B1", "B2"), ("vehicle", "car", "tarp", "abandoned")),
    AssetSpec("polyhaven", "model_3d", "rusted_wheel_rim_01", "01_vehicles", ("B1", "B3", "B4"), ("vehicle", "wreckage", "wheel", "rust")),
    AssetSpec("polyhaven", "model_3d", "cement_bag", "04_rubble_destruction", ("B1", "B3", "B4"), ("construction", "rubble", "cement", "debris")),
    AssetSpec("polyhaven", "model_3d", "barrel_stove", "04_rubble_destruction", ("B1", "B3", "B8"), ("barrel", "fire", "shelter", "urban")),
    AssetSpec("polyhaven", "model_3d", "korean_fire_extinguisher_01", "05_emergency_rescue", ("B1", "B2", "B4"), ("fire", "extinguisher", "emergency", "rescue")),
    AssetSpec("polyhaven", "model_3d", "fire_hydrant", "05_emergency_rescue", ("B1", "B2"), ("fire", "hydrant", "street", "emergency")),
    AssetSpec("polyhaven", "model_3d", "medical_box", "05_emergency_rescue", ("B1", "B3", "B4"), ("medical", "first_aid", "rescue", "emergency")),
    AssetSpec("polyhaven", "model_3d", "modular_fire_escape", "06_street_urban", ("B1", "B2", "B3"), ("urban", "building", "stairs", "evacuation")),
    AssetSpec("polyhaven", "model_3d", "utility_box_02", "06_street_urban", ("B1", "B2", "B8"), ("urban", "electrical", "utility", "street")),
    AssetSpec("polyhaven", "model_3d", "rollershutter_door", "06_street_urban", ("B1", "B2", "B4"), ("urban", "shutter", "storefront", "door")),
    AssetSpec("polyhaven", "model_3d", "korean_public_payphone_01", "06_street_urban", ("B1", "B2"), ("urban", "street", "payphone", "city")),
    AssetSpec("polyhaven", "model_3d", "portable_welding_cart", "07_industrial_indoor", ("B2", "B4"), ("industrial", "welding", "hazard", "gas_cylinder")),
    AssetSpec("polyhaven", "model_3d", "modular_pipes", "07_industrial_indoor", ("B2", "B4"), ("industrial", "pipes", "infrastructure", "plumbing")),
    AssetSpec("polyhaven", "model_3d", "overhead_crane", "07_industrial_indoor", ("B2", "B4"), ("industrial", "crane", "warehouse", "machinery")),
    AssetSpec("polyhaven", "model_3d", "tree_stump_02", "08_vegetation_terrain", ("B5", "B7"), ("tree", "stump", "fallen", "terrain")),
    AssetSpec("polyhaven", "model_3d", "root_cluster_02", "08_vegetation_terrain", ("B5", "B7"), ("roots", "fallen_tree", "debris", "terrain")),
    # 4. ambientCG 2K CC0 Disaster PBR & Decal Packs (8 packs, ~185 MB)
    AssetSpec("ambientcg", "pbr_material", "AsphaltDamageSet001", "10_pbr_materials", ("B1", "B2", "B3"), ("asphalt", "cracks", "potholes", "decal")),
    AssetSpec("ambientcg", "pbr_material", "AsphaltDamageSet002", "10_pbr_materials", ("B1", "B2", "B3"), ("asphalt", "damage", "scuffs", "decal")),
    AssetSpec("ambientcg", "pbr_material", "Asphalt016", "10_pbr_materials", ("B1", "B2"), ("asphalt", "road", "cracked", "urban")),
    AssetSpec("ambientcg", "pbr_material", "Asphalt022", "10_pbr_materials", ("B1", "B2"), ("asphalt", "road", "weathered", "urban")),
    AssetSpec("ambientcg", "pbr_material", "Concrete041D", "10_pbr_materials", ("B1", "B3", "B4"), ("concrete", "rebar", "collapsed", "disaster")),
    AssetSpec("ambientcg", "pbr_material", "Ground111", "10_pbr_materials", ("B1", "B3"), ("rubble", "brick", "debris", "urban")),
    AssetSpec("ambientcg", "pbr_material", "Ground050", "10_pbr_materials", ("B5", "B7"), ("mud", "puddle", "wet", "flood")),
    AssetSpec("ambientcg", "pbr_material", "Leaking012A", "10_pbr_materials", ("B1", "B4", "B5"), ("leaking", "water", "rain", "decal")),
)


def scan_existing_polyhaven_slugs() -> set[str]:
    """Collect Poly Haven slugs already present in local caches to avoid duplicates."""
    found: set[str] = set()
    ignored_dirs = {"hdris", "models", "textures", "1k", "2k", "4k", "8k", "pbr_1024", "pyro_vdb", "trees", "vehicles"}
    for base in LOCAL_POLYHAVEN_DIRS:
        if not base.exists():
            continue
        for path in base.rglob("*"):
            if path.is_dir():
                name = path.name.lower()
                if name not in ignored_dirs:
                    found.add(name)
            elif path.name == "manifest.json":
                try:
                    data = json.loads(path.read_text(encoding="utf-8"))
                except (OSError, json.JSONDecodeError):
                    continue
                if isinstance(data, dict):
                    for key, val in data.items():
                        found.add(str(key).lower())
                        if isinstance(val, dict) and "slug" in val:
                            found.add(str(val["slug"]).lower())
    return found


def http_get_bytes(url: str, expected_size: int | None = None) -> bytes:
    """Fetch URL bytes with retry and optional exact-size verification."""
    last_err: Exception | None = None
    for attempt in range(MAX_RETRIES + 1):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp:
                data = resp.read()
            if expected_size is not None and len(data) != expected_size:
                raise IOError(f"Size mismatch for {url}: got {len(data)}, expected {expected_size}")
            return data
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            last_err = exc
            if attempt < MAX_RETRIES:
                time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"Failed GET {url}: {last_err}") from last_err


def http_get_json(url: str) -> dict[str, Any]:
    return json.loads(http_get_bytes(url).decode("utf-8"))


def download_file(url: str, dest: Path, expected_size: int | None = None) -> int:
    """Stream a file to disk atomically with retry; skip if matching file exists."""
    if dest.exists():
        cur_size = dest.stat().st_size
        if (expected_size is not None and cur_size == expected_size) or (expected_size is None and cur_size > 0):
            return cur_size

    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(dest.name + ".part")
    last_err: Exception | None = None
    for attempt in range(MAX_RETRIES + 1):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            written = 0
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT_S) as resp, part.open("wb") as fh:
                while True:
                    chunk = resp.read(256 * 1024)
                    if not chunk:
                        break
                    fh.write(chunk)
                    written += len(chunk)
            if expected_size is not None and written != expected_size:
                raise IOError(f"Incomplete download {dest.name}: got {written}, expected {expected_size}")
            part.replace(dest)
            return written
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            last_err = exc
            if part.exists():
                part.unlink(missing_ok=True)
            if attempt < MAX_RETRIES:
                time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"Failed download {url} -> {dest}: {last_err}") from last_err


def folder_for_spec(hub_root: Path, spec: AssetSpec) -> Path:
    prefix = "ph_" if spec.source == "polyhaven" else "acg_"
    return hub_root / spec.category / f"{prefix}{spec.slug}"


def asset_id_for_spec(spec: AssetSpec) -> str:
    if spec.source == "ambientcg":
        return f"acg_{spec.slug.lower()}"
    kind_prefix = {"hdri": "ph_hdri", "pbr_material": "ph_mat", "model_3d": "ph_model"}[spec.kind]
    return f"{kind_prefix}_{spec.slug.lower()}"


def is_folder_complete(folder: Path) -> bool:
    meta_path = folder / "asset.json"
    if not meta_path.exists():
        return False
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    primary = meta.get("primary_file")
    thumb = meta.get("thumbnail")
    if not primary or not (folder / primary).is_file() or (folder / primary).stat().st_size == 0:
        return False
    if thumb and (not (folder / thumb).is_file() or (folder / thumb).stat().st_size == 0):
        return False
    for map_rel in (meta.get("maps") or {}).values():
        if map_rel and not (folder / map_rel).is_file():
            return False
    return True


def folder_size_bytes(folder: Path) -> int:
    return sum(p.stat().st_size for p in folder.rglob("*") if p.is_file())


def merge_tags(curated: tuple[str, ...], api_tags: list[str] | None) -> list[str]:
    merged: list[str] = []
    seen: set[str] = set()
    for tag in [*curated, *(api_tags or [])]:
        clean = str(tag).strip().lower()
        if clean and clean not in seen:
            seen.add(clean)
            merged.append(clean)
        if len(merged) >= 12:
            break
    return merged


def write_asset_json(folder: Path, payload: dict[str, Any]) -> None:
    (folder / "asset.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")


def download_polyhaven_thumb(slug: str, folder: Path) -> str:
    thumb_url = f"https://cdn.polyhaven.com/asset_img/thumbs/{slug}.png?height=512"
    download_file(thumb_url, folder / "thumb.png")
    return "thumb.png"


def fetch_polyhaven_asset(spec: AssetSpec, folder: Path) -> dict[str, Any]:
    info = http_get_json(f"https://api.polyhaven.com/info/{spec.slug}")
    files = http_get_json(f"https://api.polyhaven.com/files/{spec.slug}")
    folder.mkdir(parents=True, exist_ok=True)
    thumb_name = download_polyhaven_thumb(spec.slug, folder)
    maps: dict[str, str] = {}

    if spec.kind == "hdri":
        exr = files.get("hdri", {}).get("2k", {}).get("exr")
        if not exr or "url" not in exr:
            raise RuntimeError(f"No 2K EXR available for Poly Haven HDRI {spec.slug}")
        primary_file = Path(urllib.parse.urlparse(exr["url"]).path).name
        download_file(exr["url"], folder / primary_file, expected_size=exr.get("size"))
        fmt = "exr"

    elif spec.kind == "pbr_material":
        for map_role, candidate_keys in PH_MAP_KEYS:
            res_dict = None
            for key in candidate_keys:
                if key in files and "2k" in files[key]:
                    res_dict = files[key]["2k"]
                    break
            if not res_dict:
                continue
            chosen = None
            for ext in ("jpg", "png", "exr"):
                if ext in res_dict and "url" in res_dict[ext]:
                    chosen = res_dict[ext]
                    break
            if not chosen:
                continue
            fname = Path(urllib.parse.urlparse(chosen["url"]).path).name
            download_file(chosen["url"], folder / fname, expected_size=chosen.get("size"))
            maps[map_role] = fname
        if "albedo" not in maps:
            raise RuntimeError(f"No 2K albedo map found for Poly Haven texture {spec.slug}")
        primary_file = maps["albedo"]
        fmt = Path(primary_file).suffix.lstrip(".").lower() or "jpg"

    elif spec.kind == "model_3d":
        gltf_entry = files.get("gltf", {}).get("2k", {}).get("gltf")
        if not gltf_entry or "url" not in gltf_entry:
            raise RuntimeError(f"No 2K glTF available for Poly Haven model {spec.slug}")
        primary_file = Path(urllib.parse.urlparse(gltf_entry["url"]).path).name
        resolved_root = folder.resolve()
        downloads = [(primary_file, gltf_entry), *gltf_entry.get("include", {}).items()]
        for rel_name, item in downloads:
            target = (folder / rel_name).resolve()
            if not target.is_relative_to(resolved_root):
                raise ValueError(f"Refusing path outside asset folder: {rel_name}")
            download_file(item["url"], target, expected_size=item.get("size"))
        fmt = "gltf"

    else:
        raise ValueError(f"Unsupported kind: {spec.kind}")

    meta = {
        "id": asset_id_for_spec(spec),
        "name": info.get("name") or spec.slug.replace("_", " ").title(),
        "category": spec.category,
        "kind": spec.kind,
        "format": fmt,
        "primary_file": primary_file,
        "source": "polyhaven",
        "origin": "external_new",
        "license": "CC0-1.0",
        "author": "Poly Haven",
        "source_url": f"https://polyhaven.com/a/{spec.slug}",
        "biomes": list(spec.biomes),
        "tags": merge_tags(spec.tags, info.get("tags")),
        "maps": maps,
        "thumbnail": thumb_name,
    }
    write_asset_json(folder, meta)
    return meta


def map_acg_extracted_files(extracted_files: list[str]) -> dict[str, str]:
    """Identify standard PBR map slots from extracted ambientCG file names."""
    maps: dict[str, str] = {}
    for rel in sorted(extracted_files):
        lower = rel.lower()
        if not lower.endswith((".jpg", ".jpeg", ".png", ".exr", ".tif", ".tiff")):
            continue
        for role, patterns in ACG_MAP_PATTERNS:
            if role not in maps and any(pat in lower for pat in patterns):
                maps[role] = rel
                break
    return maps


def fetch_ambientcg_asset(spec: AssetSpec, folder: Path) -> dict[str, Any]:
    api_url = (
        f"https://ambientcg.com/api/v2/full_json?"
        f"id={urllib.parse.quote(spec.slug)}&include=downloadData,previewImage"
    )
    payload = http_get_json(api_url)
    found = payload.get("foundAssets") or []
    if not found:
        raise RuntimeError(f"ambientCG asset not found: {spec.slug}")
    asset = found[0]
    zips = (
        asset.get("downloadFolders", {})
        .get("default", {})
        .get("downloadFiletypeCategories", {})
        .get("zip", {})
        .get("downloads", [])
    )
    chosen = next((z for z in zips if z.get("attribute") == "2K-JPG"), None)
    if chosen is None:
        chosen = next((z for z in zips if str(z.get("attribute", "")).startswith("2K-")), None)
    if chosen is None or not chosen.get("downloadLink"):
        raise RuntimeError(f"No 2K ZIP found for ambientCG asset {spec.slug}")

    folder.mkdir(parents=True, exist_ok=True)
    previews = asset.get("previewImage") or {}
    preview_url = (
        previews.get("512-PNG")
        or previews.get("256-PNG")
        or previews.get("512-JPG-FFFFFF")
        or next(iter(previews.values()), None)
    )
    thumb_name = ""
    if preview_url:
        thumb_ext = ".png" if "png" in preview_url.lower() else ".jpg"
        thumb_name = f"thumb{thumb_ext}"
        download_file(preview_url, folder / thumb_name)

    zip_path = folder / f"_{spec.slug}_2k.zip"
    download_file(chosen["downloadLink"], zip_path, expected_size=chosen.get("size"))

    extracted: list[str] = []
    resolved_root = folder.resolve()
    try:
        with zipfile.ZipFile(zip_path, "r") as zf:
            for member in zf.infolist():
                if member.is_dir():
                    continue
                target = (folder / member.filename).resolve()
                if not target.is_relative_to(resolved_root):
                    raise ValueError(f"Zip entry escapes target folder: {member.filename}")
                target.parent.mkdir(parents=True, exist_ok=True)
                with zf.open(member, "r") as src, target.open("wb") as dst:
                    dst.write(src.read())
                extracted.append(target.relative_to(resolved_root).as_posix())
    finally:
        zip_path.unlink(missing_ok=True)

    maps = map_acg_extracted_files(extracted)
    primary_file = (
        maps.get("albedo")
        or maps.get("normal")
        or maps.get("opacity")
        or next((f for f in extracted if f.lower().endswith((".jpg", ".png"))), extracted[0])
    )
    fmt = Path(primary_file).suffix.lstrip(".").lower() or "jpg"

    meta = {
        "id": asset_id_for_spec(spec),
        "name": asset.get("displayName") or spec.slug,
        "category": spec.category,
        "kind": spec.kind,
        "format": fmt,
        "primary_file": primary_file,
        "source": "ambientcg",
        "origin": "external_new",
        "license": "CC0-1.0",
        "author": "ambientCG",
        "source_url": f"https://ambientcg.com/view?id={spec.slug}",
        "biomes": list(spec.biomes),
        "tags": merge_tags(spec.tags, asset.get("tags")),
        "maps": maps,
        "thumbnail": thumb_name,
    }
    write_asset_json(folder, meta)
    return meta


def process_spec(
    spec: AssetSpec,
    hub_root: Path,
    existing_ph: set[str],
    force: bool,
    dry_run: bool,
) -> dict[str, Any]:
    folder = folder_for_spec(hub_root, spec)
    if spec.source == "polyhaven" and spec.slug.lower() in existing_ph:
        return {
            "category": spec.category,
            "slug": spec.slug,
            "folder": folder.name,
            "mb": 0.0,
            "status": "skipped_local_dup",
            "error": "",
        }
    if not force and is_folder_complete(folder):
        return {
            "category": spec.category,
            "slug": spec.slug,
            "folder": folder.name,
            "mb": folder_size_bytes(folder) / 1e6,
            "status": "skipped_complete",
            "error": "",
        }
    if dry_run:
        return {
            "category": spec.category,
            "slug": spec.slug,
            "folder": folder.name,
            "mb": 0.0,
            "status": "planned",
            "error": "",
        }
    try:
        if spec.source == "polyhaven":
            fetch_polyhaven_asset(spec, folder)
        else:
            fetch_ambientcg_asset(spec, folder)
        return {
            "category": spec.category,
            "slug": spec.slug,
            "folder": folder.name,
            "mb": folder_size_bytes(folder) / 1e6,
            "status": "downloaded",
            "error": "",
        }
    except Exception as exc:
        return {
            "category": spec.category,
            "slug": spec.slug,
            "folder": folder.name,
            "mb": folder_size_bytes(folder) / 1e6 if folder.exists() else 0.0,
            "status": "failed",
            "error": str(exc),
        }


def filter_specs(groups: set[str]) -> list[AssetSpec]:
    selected: list[AssetSpec] = []
    for spec in CURATED_ASSETS:
        if spec.source == "ambientcg" and "ambientcg" in groups:
            selected.append(spec)
        elif spec.source == "polyhaven":
            group = {"hdri": "hdris", "pbr_material": "textures", "model_3d": "models"}[spec.kind]
            if group in groups:
                selected.append(spec)
    return selected


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-root", type=Path, default=DEFAULT_HUB_ROOT)
    parser.add_argument(
        "--groups",
        nargs="+",
        default=["hdris", "textures", "models", "ambientcg"],
        choices=["hdris", "textures", "models", "ambientcg"],
    )
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)

    existing_ph = scan_existing_polyhaven_slugs()
    specs = filter_specs(set(args.groups))
    print(f"Scanned {len(existing_ph)} existing local Poly Haven slugs. Processing {len(specs)} curated CC0 assets...")

    results: list[dict[str, Any]] = []
    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        future_map = {
            pool.submit(process_spec, spec, args.output_root, existing_ph, args.force, args.dry_run): spec
            for spec in specs
        }
        for fut in as_completed(future_map):
            res = fut.result()
            results.append(res)
            err_note = f" ({res['error']})" if res["error"] else ""
            print(
                f"  [{res['status']:17s}] {res['category']:22s} {res['folder']:38s} {res['mb']:6.2f} MB{err_note}",
                flush=True,
            )

    results.sort(key=lambda r: (r["category"], r["folder"]))
    total_mb = sum(r["mb"] for r in results)
    downloaded = sum(1 for r in results if r["status"] == "downloaded")
    skipped = sum(1 for r in results if r["status"].startswith("skipped"))
    failed = [r for r in results if r["status"] == "failed"]

    print("\n=== SUMMARY ===")
    print(f"Downloaded: {downloaded} | Skipped: {skipped} | Failed: {len(failed)} | Footprint: {total_mb:.2f} MB")
    if failed:
        for item in failed:
            print(f"  FAILED {item['slug']}: {item['error']}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
