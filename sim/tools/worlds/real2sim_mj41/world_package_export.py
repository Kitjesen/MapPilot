"""Portable LingTu World Package exporter conforming to lingtu.sim.world-package.v1."""

from __future__ import annotations

import json
import math
import re
import shutil
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from .contracts import BuildingSpec, EvalSummary, SceneBlueprint, Stage3Report

_VALID_ID_RE = re.compile(r"[^A-Za-z0-9_.-]+")


def _sanitize_id(raw: str) -> str:
    cleaned = _VALID_ID_RE.sub("_", raw.strip()).strip("._-")
    if not cleaned or not cleaned[0].isalnum():
        cleaned = f"world_{cleaned or 'real2sim'}"
    return cleaned


def _yaml_scalar(value: Any) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if math.isfinite(value):
            return f"{value:.6g}"
        return "0.0"
    text = str(value)
    needs_quote = (
        not text
        or text in {"true", "false", "null", "yes", "no", "on", "off"}
        or text[0] in "-?:,[]{}#&*!|>'\"%@`"
        or any(ch in text for ch in (": ", " #", "\n", "\r", "\t"))
    )
    if needs_quote:
        return json.dumps(text, ensure_ascii=False)
    return text


def _dump_yaml_lines(obj: Any, indent: int = 0) -> list[str]:
    pad = " " * indent
    if isinstance(obj, dict):
        lines: list[str] = []
        for key, val in obj.items():
            if isinstance(val, dict):
                if not val:
                    lines.append(f"{pad}{key}: {{}}")
                else:
                    lines.append(f"{pad}{key}:")
                    lines.extend(_dump_yaml_lines(val, indent + 2))
            elif isinstance(val, list):
                if not val:
                    lines.append(f"{pad}{key}: []")
                elif all(isinstance(x, (int, float, bool)) for x in val):
                    inline = ", ".join(_yaml_scalar(x) for x in val)
                    lines.append(f"{pad}{key}: [{inline}]")
                else:
                    lines.append(f"{pad}{key}:")
                    lines.extend(_dump_yaml_lines(val, indent + 2))
            else:
                lines.append(f"{pad}{key}: {_yaml_scalar(val)}")
        return lines
    if isinstance(obj, list):
        lines = []
        for item in obj:
            if isinstance(item, dict):
                sub = _dump_yaml_lines(item, indent + 2)
                if sub:
                    first = sub[0].lstrip()
                    lines.append(f"{pad}- {first}")
                    lines.extend(sub[1:])
                else:
                    lines.append(f"{pad}- {{}}")
            elif isinstance(item, list):
                inline = ", ".join(_yaml_scalar(x) for x in item)
                lines.append(f"{pad}- [{inline}]")
            else:
                lines.append(f"{pad}- {_yaml_scalar(item)}")
        return lines
    return [f"{pad}{_yaml_scalar(obj)}"]


def dump_yaml(data: dict[str, Any]) -> str:
    """Serialize a manifest dictionary into standard YAML without external dependencies."""
    return "\n".join(_dump_yaml_lines(data)) + "\n"


def _rewrite_and_copy_mjcf_assets(
    source_mjcf: Path,
    package_root: Path,
    world_id: str,
) -> tuple[Path, list[Path]]:
    """Copy all MJCF-referenced textures/meshes/hfields into the package and rewrite to relative paths."""
    physics_dir = package_root / "physics"
    tex_dir = package_root / "assets" / "textures"
    mesh_dir = package_root / "assets" / "meshes"
    gen_dir = package_root / "generated"
    for d in (physics_dir, tex_dir, mesh_dir, gen_dir):
        d.mkdir(parents=True, exist_ok=True)

    tree = ET.parse(source_mjcf)
    root = tree.getroot()
    copied: dict[Path, Path] = {}

    def stage_file(raw_file: str, dest_dir: Path, rel_prefix: str) -> str:
        src = Path(raw_file)
        if not src.is_absolute():
            src = (source_mjcf.parent / src).resolve()
        if not src.is_file():
            raise FileNotFoundError(f"MJCF references missing asset file: {src}")
        if src not in copied:
            dst = dest_dir / src.name
            if dst.exists() and dst.resolve() != src.resolve():
                # Avoid filename collisions across subdirectories.
                dst = dest_dir / f"{src.parent.name}_{src.name}"
            if dst.resolve() != src.resolve():
                shutil.copy2(src, dst)
            copied[src] = dst
        dst = copied[src]
        return f"{rel_prefix}/{dst.name}"

    asset_elem = root.find("asset")
    if asset_elem is not None:
        for tex in asset_elem.findall("texture"):
            fattr = tex.get("file")
            if fattr:
                tex.set("file", stage_file(fattr, tex_dir, "../assets/textures"))
        for mesh in asset_elem.findall("mesh"):
            fattr = mesh.get("file")
            if fattr:
                mesh.set("file", stage_file(fattr, mesh_dir, "../assets/meshes"))
        for hf in asset_elem.findall("hfield"):
            fattr = hf.get("file")
            if fattr:
                hf.set("file", stage_file(fattr, gen_dir, "../generated"))

    out_mjcf = physics_dir / f"{world_id}.xml"
    ET.indent(tree, space="  ")
    tree.write(out_mjcf, encoding="utf-8", xml_declaration=False)
    return out_mjcf, list(copied.values())


def _build_entities_and_projections(
    blueprint: SceneBlueprint,
    buildings: list[BuildingSpec],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Emit schema-compliant world.package entities and world-visual entity projections."""
    manifest_entities: list[dict[str, Any]] = []
    proj_entities: list[dict[str, Any]] = []

    def add_box(
        eid: str,
        etype: str,
        sem_cls: str,
        pos: list[float],
        quat: list[float],
        half: tuple[float, float, float],
        mat_key: str,
        rgba: list[float],
        metallic: float,
        roughness: float,
    ) -> None:
        size_m = [max(0.02, round(2.0 * half[0], 4)), max(0.02, round(2.0 * half[1], 4)), max(0.02, round(2.0 * half[2], 4))]
        geom = {"shape": "box", "size_m": size_m}
        manifest_entities.append({
            "entity_id": eid,
            "entity_type": etype,
            "authority": "mujoco",
            "initial_transform": {"position_m": pos, "quaternion_wxyz": quat},
            "physics_proxy": "mujoco",
            "semantic_class": sem_cls,
            "collision": True,
            "geometry": geom,
            "visual": {
                "mode": "runtime",
                "material": {
                    "key": mat_key,
                    "base_color_rgba": rgba,
                    "metallic": metallic,
                    "roughness": roughness,
                },
            },
        })
        proj_entities.append({
            "entity_id": eid,
            "semantic_class": sem_cls,
            "authority": "mujoco",
            "transform": {"position_m": pos, "quaternion_wxyz": quat},
            "geometry": geom,
            "unreal": {
                "representation": "static_mesh",
                "component_class": "/Script/Engine.StaticMeshComponent",
                "asset_path": "/Engine/BasicShapes/Cube.Cube",
                "dimensions_m": size_m,
            },
            "material": {
                "source": "world_package",
                "key": mat_key,
                "pbr": {"base_color_rgba": rgba, "metallic": metallic, "roughness": roughness},
            },
        })

    def add_cyl(
        eid: str,
        etype: str,
        sem_cls: str,
        pos: list[float],
        rad: float,
        half_h: float,
        mat_key: str,
        rgba: list[float],
    ) -> None:
        r = max(0.02, round(rad, 4))
        hh = max(0.05, round(half_h, 4))
        geom = {"shape": "cylinder", "radius_m": r, "half_height_m": hh}
        quat = [1.0, 0.0, 0.0, 0.0]
        manifest_entities.append({
            "entity_id": eid,
            "entity_type": etype,
            "authority": "mujoco",
            "initial_transform": {"position_m": pos, "quaternion_wxyz": quat},
            "physics_proxy": "mujoco",
            "semantic_class": sem_cls,
            "collision": True,
            "geometry": geom,
            "visual": {
                "mode": "runtime",
                "material": {"key": mat_key, "base_color_rgba": rgba, "metallic": 0.2, "roughness": 0.7},
            },
        })
        proj_entities.append({
            "entity_id": eid,
            "semantic_class": sem_cls,
            "authority": "mujoco",
            "transform": {"position_m": pos, "quaternion_wxyz": quat},
            "geometry": geom,
            "unreal": {
                "representation": "static_mesh",
                "component_class": "/Script/Engine.StaticMeshComponent",
                "asset_path": "/Engine/BasicShapes/Cylinder.Cylinder",
                "dimensions_m": [round(2.0 * r, 4), round(2.0 * r, 4), round(2.0 * hh, 4)],
            },
            "material": {
                "source": "world_package",
                "key": mat_key,
                "pbr": {"base_color_rgba": rgba, "metallic": 0.2, "roughness": 0.7},
            },
        })

    for idx, b in enumerate(buildings):
        cx, cy, gz = b.pos
        q = [round(math.cos(0.5 * b.yaw), 5), 0.0, 0.0, round(math.sin(0.5 * b.yaw), 5)]
        add_box(
            f"bldg_{idx:03d}",
            "building",
            "building",
            [round(cx, 3), round(cy, 3), round(gz + 0.5 * b.wall_h, 3)],
            q,
            (b.hx, b.hy, 0.5 * b.wall_h),
            f"stucco_{b.style % 3}",
            [0.84, 0.80, 0.74, 1.0],
            0.0,
            0.84,
        )

    for idx, car in enumerate(blueprint.cars):
        add_box(
            f"car_{idx:03d}",
            car.body_type,
            "vehicle",
            [round(v, 3) for v in car.pos],
            [round(v, 5) for v in car.quat],
            car.half,
            f"car_paint_{car.paint % 5}",
            [0.24, 0.44, 0.70, 1.0],
            0.28,
            0.20,
        )

    for idx, fc in enumerate(blueprint.fences):
        cx, cy, gz = fc.pos
        q = [round(math.cos(0.5 * fc.yaw), 5), 0.0, 0.0, round(math.sin(0.5 * fc.yaw), 5)]
        add_box(
            f"fence_{idx:03d}",
            "fence",
            "fence",
            [round(cx, 3), round(cy, 3), round(gz + 0.5 * fc.h, 3)],
            q,
            (fc.hx, fc.hy, 0.5 * fc.h),
            "brick_wall",
            [0.62, 0.42, 0.34, 1.0],
            0.0,
            0.86,
        )

    for idx, cyl in enumerate(blueprint.poles + blueprint.trunks):
        add_cyl(
            f"{cyl.kind}_{idx:03d}",
            cyl.kind,
            cyl.kind,
            [round(v, 3) for v in cyl.pos],
            cyl.rad,
            cyl.half_h,
            "pole_metal" if cyl.kind == "pole" else "bark",
            [0.60, 0.64, 0.68, 1.0] if cyl.kind == "pole" else [0.38, 0.28, 0.20, 1.0],
        )

    return manifest_entities, proj_entities


def export_world_package(
    *,
    source_mjcf: Path,
    blueprint: SceneBlueprint,
    heightfield_npz: Path,
    target_dir: Path,
    world_id: str | None = None,
    version: str = "1.0.0",
    buildings: list[BuildingSpec] | None = None,
    eval_summaries: dict[str, EvalSummary] | None = None,
    stage3_report: Stage3Report | None = None,
) -> Path:
    """Export a self-contained, portable LingTu World Package directory."""
    wid = _sanitize_id(world_id or f"real2sim_{blueprint.scene_id}")
    package_root = target_dir.expanduser().resolve()
    package_root.mkdir(parents=True, exist_ok=True)

    out_mjcf, _ = _rewrite_and_copy_mjcf_assets(source_mjcf, package_root, wid)

    gen_dir = package_root / "generated"
    prov_dir = package_root / "provenance"
    vis_dir = package_root / "visual"
    for d in (gen_dir, prov_dir, vis_dir):
        d.mkdir(parents=True, exist_ok=True)

    # Copy heightfield.npz and emit a 16-bit PNG preview for Unreal/visual tooling parity.
    with np.load(heightfield_npz) as hf_data:
        z_grid = hf_data["z_grid"].astype(np.float32)
        g_res = float(hf_data["g_res"])
    z_min, z_max = float(np.nanmin(z_grid)), float(np.nanmax(z_grid))
    z_span = max(0.5, z_max - z_min)
    hf_npz_dst = gen_dir / "heightfield.npz"
    if hf_npz_dst.resolve() != heightfield_npz.resolve():
        shutil.copy2(heightfield_npz, hf_npz_dst)

    r16 = np.clip((z_grid.T - z_min) / z_span * 65535.0, 0, 65535).astype(np.uint16)
    r16_path = gen_dir / "heightfield_r16.png"
    Image.fromarray(r16).save(r16_path)

    # Ensure at least 3 terrain assets exist for lingtu.sim.world-visual-projection.v1.
    terrain_assets: list[dict[str, Any]] = [
        {"role": "physics_mjcf", "path": f"physics/{wid}.xml", "bytes": out_mjcf.stat().st_size, "collision": True},
        {"role": "heightfield_npz", "path": "generated/heightfield.npz", "bytes": hf_npz_dst.stat().st_size, "collision": False},
        {"role": "heightfield_r16", "path": "generated/heightfield_r16.png", "bytes": r16_path.stat().st_size, "collision": False},
    ]
    for hf_bin in sorted(gen_dir.glob("*.bin")):
        terrain_assets.append({
            "role": "mujoco_hfield_bin",
            "path": f"generated/{hf_bin.name}",
            "bytes": hf_bin.stat().st_size,
            "collision": True,
        })

    active_buildings = buildings if buildings is not None else blueprint.buildings
    manifest_entities, proj_entities = _build_entities_and_projections(blueprint, active_buildings)

    prov_rel = "provenance/world.provenance.json"
    proj_rel = "visual/world.visual-projection.json"
    provenance = {
        "schema": "lingtu.sim.real2sim-provenance.v1",
        "world_id": wid,
        "version": version,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "pipeline": "sim.tools.worlds.real2sim_mj41",
        "source_dataset": blueprint.source_dataset,
        "bounds_m": list(blueprint.bounds),
        "entity_counts": {
            "buildings": len(active_buildings),
            "cars": len(blueprint.cars),
            "fences": len(blueprint.fences),
            "trees": len(blueprint.trees),
            "hedges": len(blueprint.hedges),
            "poles": len(blueprint.poles),
            "trunks": len(blueprint.trunks),
            "overhangs": len(blueprint.overhangs),
        },
        "stage2_metrics": {k: v.to_dict() for k, v in (eval_summaries or {}).items()},
        "stage3_physics": stage3_report.to_dict() if stage3_report is not None else {},
    }
    (package_root / prov_rel).write_text(json.dumps(provenance, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    x0, x1, y0, y1 = blueprint.bounds
    clean_level = re.sub(r"[^A-Za-z0-9_]", "_", wid)
    projection = {
        "schema": "lingtu.sim.world-visual-projection.v1",
        "package": {
            "id": wid,
            "version": version,
            "manifest": "world.package.yaml",
            "provenance": prov_rel,
        },
        "binding": f"WorldVisual:{wid}",
        "level": f"/Game/RobotSim/Maps/{clean_level}",
        "units": {"length": "m", "up_axis": "Z", "handedness": "RH"},
        "terrain": {
            "grid_px": [int(z_grid.shape[0]), int(z_grid.shape[1])],
            "extent_m": [round(float(x1 - x0), 3), round(float(y1 - y0), 3)],
            "sample_spacing_m": [round(g_res, 4), round(g_res, 4)],
            "physics_bounds_m": {"min_m": [x0, y0, round(z_min, 3)], "max_m": [x1, y1, round(z_max, 3)]},
            "visual_bounds_m": {"min_m": [x0, y0, round(z_min, 3)], "max_m": [x1, y1, round(z_max + 9.0, 3)]},
            "assets": terrain_assets,
        },
        "entities": proj_entities,
        "spawn_alignment": {
            "position_m": [round(blueprint.robot[0], 3), round(blueprint.robot[1], 3), round(blueprint.robot[2], 3)],
            "aligned_to_heightmap": True,
        },
    }
    (package_root / proj_rel).write_text(json.dumps(projection, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    # Collect relative file inventory for content.files (excluding world.package.yaml itself).
    file_records: list[dict[str, Any]] = []
    for p in sorted(package_root.rglob("*")):
        if p.is_file() and p.name != "world.package.yaml":
            rel = p.relative_to(package_root).as_posix()
            size = p.stat().st_size
            if size >= 1:
                file_records.append({"path": rel, "size": size})

    manifest = {
        "schema": "lingtu.sim.world-package.v1",
        "id": wid,
        "version": version,
        "kind": "world",
        "description": f"Real2Sim MuJoCo 4.1.0 Filament PBR world reconstructed from {blueprint.scene_id}.",
        "physics": {
            "mjcf": f"physics/{wid}.xml",
            "global_policy": {
                "timestep_s": 0.004,
                "integrator": "implicitfast",
                "solver": "newton",
                "iterations": 50,
                "gravity_mps2": [0.0, 0.0, -9.81],
            },
        },
        "visual": {
            "binding": f"WorldVisual:{wid}",
            "level": f"/Game/RobotSim/Maps/{clean_level}",
            "projection": proj_rel,
        },
        "entities": manifest_entities,
        "provenance": {"path": prov_rel},
        "content": {
            "files": file_records,
            "provenance": {"path": prov_rel},
            "visual_projection": {"path": proj_rel},
        },
    }
    manifest_path = package_root / "world.package.yaml"
    manifest_path.write_text(dump_yaml(manifest), encoding="utf-8")
    return package_root
