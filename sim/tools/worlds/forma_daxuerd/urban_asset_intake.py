"""Download and verify CC0 urban 3D models, PBR maps, HDRI, and vehicles.

Outputs live under the given directory (typically gitignored build/daxuerd-urban-ue/external_assets/).
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import zipfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any
from urllib.parse import urlparse
from urllib.request import Request, urlopen

AGENT = "LingTu-AssetLibrary/0.1 (urban asset intake)"

POLYHAVEN_MODELS: tuple[tuple[str, str], ...] = (
    # Architecture
    ("modular_urban_apartments_facade", "2k"),
    ("modular_factory_facade", "2k"),
    ("rollershutter_door", "1k"),
    ("exterior_aircon_unit", "1k"),
    ("modular_metal_gutter", "1k"),
    # Trees & greenery
    ("jacaranda_tree", "2k"),
    ("tree_small_02", "1k"),
    ("planter_box_01", "1k"),
    ("planter_box_02", "1k"),
    # Street furniture & micro-entropy
    ("street_lamp_01", "1k"),
    ("modular_street_seating", "1k"),
    ("metal_trash_can", "1k"),
    ("water_manhole_cover", "1k"),
    ("utility_box_01", "1k"),
    ("fire_hydrant", "1k"),
    ("concrete_road_barrier_02", "1k"),
    ("CoffeeCart_01", "1k"),
    ("WetFloorSign_01", "1k"),
)

POLYHAVEN_TEXTURES: tuple[str, ...] = (
    "asphalt_04",
    "brick_pavement_02",
    "concrete_floor_worn_001",
    "brick_wall_005",
)

POLYHAVEN_HDRIS: tuple[tuple[str, str], ...] = (
    ("binnenalster", "2k"),
)

FUEL_VEHICLES: tuple[tuple[str, str, int], ...] = (
    ("OpenRobotics", "SUV", 4),
    ("OpenRobotics", "Hatchback", 3),
    ("OpenRobotics", "Pickup", 4),
)


def _fetch(url: str, timeout: int = 180) -> bytes:
    req = Request(url, headers={"User-Agent": AGENT})
    with urlopen(req, timeout=timeout) as resp:
        return resp.read()


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _save_checked(url: str, size: int, target: Path) -> dict[str, Any]:
    target = target.resolve()
    if not target.is_file() or target.stat().st_size != size:
        data = _fetch(url)
        if size > 0 and len(data) != size:
            raise ValueError(f"Incomplete download for {target.name}: {len(data)} != {size}")
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    return {
        "file": target,
        "bytes": int(target.stat().st_size),
        "sha256": _sha256_file(target),
        "url": url,
    }


def _intake_ph_model(asset_id: str, preferred_res: str, out_root: Path) -> dict[str, Any]:
    info = json.loads(_fetch(f"https://api.polyhaven.com/info/{asset_id}", timeout=60))
    files = json.loads(_fetch(f"https://api.polyhaven.com/files/{asset_id}", timeout=60))
    gltf_map = files.get("gltf", {})
    chosen_res = preferred_res if preferred_res in gltf_map else ("1k" if "1k" in gltf_map else next(iter(gltf_map)))
    item = gltf_map[chosen_res]["gltf"]
    folder = (out_root / "polyhaven" / "models" / asset_id / chosen_res).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    main_name = Path(urlparse(item["url"]).path).name
    records: list[dict[str, Any]] = []
    for rel_name, spec in [(main_name, item), *item.get("include", {}).items()]:
        target = (folder / rel_name).resolve()
        if not target.is_relative_to(folder):
            raise ValueError(f"Dependency escapes asset dir: {rel_name}")
        saved = _save_checked(spec["url"], int(spec["size"]), target)
        records.append({
            "path": saved["file"].relative_to(out_root.resolve()).as_posix(),
            "bytes": saved["bytes"],
            "sha256": saved["sha256"],
        })
    return {
        "id": asset_id,
        "provider": "Poly Haven",
        "kind": "model",
        "name": info.get("name", asset_id),
        "authors": info.get("authors", {}),
        "license": "CC0-1.0",
        "source_url": f"https://polyhaven.com/a/{asset_id}",
        "resolution": chosen_res,
        "dimensions_mm": info.get("dimensions"),
        "entry_file": (folder / main_name).relative_to(out_root.resolve()).as_posix(),
        "total_bytes": sum(r["bytes"] for r in records),
        "files": records,
    }


def _intake_ph_texture(asset_id: str, res: str, out_root: Path) -> dict[str, Any]:
    info = json.loads(_fetch(f"https://api.polyhaven.com/info/{asset_id}", timeout=60))
    files = json.loads(_fetch(f"https://api.polyhaven.com/files/{asset_id}", timeout=60))
    folder = (out_root / "polyhaven" / "textures" / asset_id / res).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    maps: dict[str, dict[str, Any]] = {}
    records: list[dict[str, Any]] = []
    for map_key, api_key in (("diff", "Diffuse"), ("nor_gl", "nor_gl"), ("rough", "Rough")):
        res_block = files.get(api_key, {}).get(res)
        if not res_block:
            res_block = files.get(api_key, {}).get("1k", {})
        fmt = "jpg" if "jpg" in res_block else ("png" if "png" in res_block else next(iter(res_block)))
        spec = res_block[fmt]
        fname = Path(urlparse(spec["url"]).path).name
        saved = _save_checked(spec["url"], int(spec["size"]), folder / fname)
        rel = saved["file"].relative_to(out_root.resolve()).as_posix()
        maps[map_key] = {"path": rel, "bytes": saved["bytes"], "sha256": saved["sha256"]}
        records.append(maps[map_key])
    return {
        "id": asset_id,
        "provider": "Poly Haven",
        "kind": "texture_pbr",
        "name": info.get("name", asset_id),
        "authors": info.get("authors", {}),
        "license": "CC0-1.0",
        "source_url": f"https://polyhaven.com/a/{asset_id}",
        "resolution": res,
        "maps": maps,
        "total_bytes": sum(r["bytes"] for r in records),
        "files": records,
    }


def _intake_ph_hdri(asset_id: str, res: str, out_root: Path) -> dict[str, Any]:
    info = json.loads(_fetch(f"https://api.polyhaven.com/info/{asset_id}", timeout=60))
    files = json.loads(_fetch(f"https://api.polyhaven.com/files/{asset_id}", timeout=60))
    hdri_map = files["hdri"]
    chosen = res if res in hdri_map else next(iter(hdri_map))
    spec = hdri_map[chosen]["exr"]
    folder = (out_root / "polyhaven" / "hdris" / asset_id / chosen).resolve()
    fname = Path(urlparse(spec["url"]).path).name
    saved = _save_checked(spec["url"], int(spec["size"]), folder / fname)
    rel = saved["file"].relative_to(out_root.resolve()).as_posix()
    return {
        "id": asset_id,
        "provider": "Poly Haven",
        "kind": "hdri",
        "name": info.get("name", asset_id),
        "authors": info.get("authors", {}),
        "license": "CC0-1.0",
        "source_url": f"https://polyhaven.com/a/{asset_id}",
        "resolution": chosen,
        "entry_file": rel,
        "total_bytes": saved["bytes"],
        "files": [{"path": rel, "bytes": saved["bytes"], "sha256": saved["sha256"]}],
    }


def _intake_fuel_vehicle(owner: str, name: str, version: int, out_root: Path) -> dict[str, Any]:
    url = f"https://fuel.gazebosim.org/1.0/{owner}/models/{name}/{version}/{name}.zip"
    folder = (out_root / "fuel" / name.lower()).resolve()
    marker = folder / ".extracted.ok"
    if not marker.is_file():
        blob = _fetch(url, timeout=180)
        folder.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(blob)) as zf:
            for member in zf.infolist():
                if member.is_dir():
                    continue
                target = (folder / member.filename).resolve()
                if not target.is_relative_to(folder):
                    raise ValueError(f"Zip entry escapes target dir: {member.filename}")
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(zf.read(member))
        marker.write_text(f"{len(blob)}\n", encoding="utf-8")

    records: list[dict[str, Any]] = []
    mesh_files: list[str] = []
    for p in sorted(folder.rglob("*")):
        if not p.is_file() or p.name == ".extracted.ok":
            continue
        rel = p.relative_to(out_root.resolve()).as_posix()
        records.append({"path": rel, "bytes": int(p.stat().st_size), "sha256": _sha256_file(p)})
        if p.suffix.lower() in {".obj", ".dae", ".glb", ".gltf", ".stl"}:
            mesh_files.append(rel)
    return {
        "id": f"fuel_{name.lower()}",
        "provider": f"Gazebo Fuel ({owner})",
        "kind": "vehicle",
        "name": name,
        "license": "CC0-1.0",
        "source_url": f"https://app.gazebosim.org/{owner}/fuel/models/{name}",
        "version": version,
        "download_url": url,
        "mesh_files": mesh_files,
        "total_bytes": sum(r["bytes"] for r in records),
        "files": records,
    }


def _write_attribution(entries: list[dict[str, Any]], out_root: Path) -> None:
    lines = [
        "# External CC0 Urban Assets — Attribution",
        "",
        "All assets listed below are downloaded directly from public CC0 sources and are stored locally under gitignored `build/daxuerd-urban-ue/external_assets/`.",
        "",
        "| ID | Kind | Provider | License | Size (MB) | Source |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for e in sorted(entries, key=lambda x: (x["kind"], x["id"])):
        mb = e["total_bytes"] / (1024 * 1024)
        lines.append(f"| `{e['id']}` | {e['kind']} | {e['provider']} | {e['license']} | {mb:.2f} | {e['source_url']} |")
    (out_root / "ATTRIBUTION.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_intake(out_root: Path) -> dict[str, Any]:
    out_root = out_root.resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    jobs: list[tuple[str, Any]] = []
    with ThreadPoolExecutor(max_workers=6) as pool:
        for aid, res in POLYHAVEN_MODELS:
            jobs.append((aid, pool.submit(_intake_ph_model, aid, res, out_root)))
        for tid in POLYHAVEN_TEXTURES:
            jobs.append((tid, pool.submit(_intake_ph_texture, tid, "2k", out_root)))
        for hid, res in POLYHAVEN_HDRIS:
            jobs.append((hid, pool.submit(_intake_ph_hdri, hid, res, out_root)))
        for owner, name, ver in FUEL_VEHICLES:
            jobs.append((f"fuel_{name.lower()}", pool.submit(_intake_fuel_vehicle, owner, name, ver, out_root)))

        entries: list[dict[str, Any]] = []
        errors: list[dict[str, str]] = []
        for label, fut in jobs:
            try:
                entry = fut.result()
                entries.append(entry)
                print(f"OK {label}: {entry['total_bytes'] / (1024*1024):.2f} MB", flush=True)
            except Exception as exc:
                errors.append({"id": label, "error": str(exc)})
                print(f"ERR {label}: {exc}", flush=True)

    entries.sort(key=lambda x: (x["kind"], x["id"]))
    _write_attribution(entries, out_root)
    inv = {
        "schema": "lingtu.sim.external-urban-assets.v1",
        "asset_count": len(entries),
        "error_count": len(errors),
        "total_bytes": sum(e["total_bytes"] for e in entries),
        "assets": entries,
        "errors": errors,
    }
    (out_root / "asset_inventory.json").write_text(json.dumps(inv, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    if errors:
        raise RuntimeError(f"Asset intake had {len(errors)} error(s): {errors}")
    return inv


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("build/daxuerd-urban-ue/external_assets"))
    args = parser.parse_args()
    inv = run_intake(args.output)
    print(json.dumps({"asset_count": inv["asset_count"], "total_mb": round(inv["total_bytes"] / (1024 * 1024), 2)}, indent=2))


if __name__ == "__main__":
    main()
