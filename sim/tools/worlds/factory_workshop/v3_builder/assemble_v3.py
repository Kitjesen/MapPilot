"""Assemble factory_workshop@3.0.0 WorldPackage from 2.0.0 and Blender-baked v3 zones."""

from __future__ import annotations

import argparse
import copy
import json
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml
from sim.compat.engine.mujoco.engine import _strip_visual_only_scene_assets
from sim.tools.worlds.factory_workshop.v3_builder.layout import (
    SolidSpec,
    build_v3_layout,
    export_semantic_entities,
    validate_layout,
)
from sim.tools.worlds.factory_workshop.v3_builder.textures import generate_all_textures

REPO_ROOT = Path(__file__).resolve().parents[5]
BASE_PKG = REPO_ROOT / "sim/packages/worlds/factory_workshop/2.0.0"
DEFAULT_OUT_PKG = REPO_ROOT / "sim/packages/worlds/factory_workshop/3.0.0"
DEFAULT_BLENDER = Path(r"D:\Development\Blender\5.2\blender.exe")


def _fmt_vec(vals: tuple[float, ...]) -> str:
    return " ".join(f"{v:.4f}".rstrip("0").rstrip(".") if "." in f"{v:.4f}" else f"{v:.4f}" for v in vals).replace("-0 ", "0 ")


def _solid_element(s: SolidSpec) -> ET.Element:
    attrib = {
        "name": s.name,
        "type": s.kind,
        "pos": " ".join(f"{v:.4f}" for v in s.pos),
        "size": " ".join(f"{v:.4f}" for v in s.size),
        "group": "4",
        "contype": "1",
        "conaffinity": "1",
    }
    if any(abs(a) > 1e-6 for a in s.euler):
        attrib["euler"] = " ".join(f"{v:.5f}" for v in s.euler)
    return ET.Element("geom", attrib)


def _run_blender_bake(blender_exe: Path, out_visual: Path, tex_dir: Path, samples: int) -> None:
    if not blender_exe.is_file():
        raise FileNotFoundError(f"Blender executable not found: {blender_exe}")
    script = Path(__file__).resolve().with_name("blender_scene.py")
    cmd = [
        str(blender_exe),
        "--background",
        "--factory-startup",
        "--python",
        str(script),
        "--",
        "--output-dir",
        str(out_visual),
        "--tex-dir",
        str(tex_dir),
        "--samples",
        str(int(samples)),
    ]
    proc = subprocess.run(cmd, check=False, text=True)
    if proc.returncode != 0:
        raise RuntimeError(f"Blender bake failed with exit code {proc.returncode}")


def _verify_baked_assets(visual_dir: Path, zone_ids: list[str]) -> dict[str, Any]:
    import cv2

    stats: dict[str, Any] = {}
    for zid in zone_ids:
        obj = visual_dir / f"v3_{zid}.obj"
        png = visual_dir / f"v3_{zid}.png"
        if not obj.is_file() or obj.stat().st_size < 100:
            raise RuntimeError(f"Missing or empty baked mesh: {obj}")
        if not png.is_file() or png.stat().st_size < 1000:
            raise RuntimeError(f"Missing or empty baked texture: {png}")
        im = cv2.imread(str(png))
        if im is None or im.size == 0:
            raise RuntimeError(f"Failed to decode PNG: {png}")
        # Measure lit texels (ignore black UV gutter background pixels)
        nz = im[im.max(axis=2) > 4]
        lit_mean = float(nz.mean()) if nz.size else 0.0
        if not (25.0 <= lit_mean <= 245.0):
            raise RuntimeError(f"Baked lightmap brightness out of range for {zid}: lit_mean={lit_mean:.1f}")
        stats[zid] = {
            "obj_bytes": obj.stat().st_size,
            "png_bytes": png.stat().st_size,
            "lit_mean_rgb": round(lit_mean, 1),
        }
    return stats


def _verify_mujoco_compile(campus_xml: Path, expected_visuals: list[str], expected_solids: list[str]) -> dict[str, Any]:
    model = mujoco.MjModel.from_xml_path(str(campus_xml))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # Also verify headless physics-only visual stripping removes group-2 v3 assets cleanly
    tree = ET.parse(campus_xml)
    _strip_visual_only_scene_assets(tree.getroot())
    wb = tree.getroot().find("worldbody")
    remaining_names = {g.get("name", "") for g in wb.findall(".//geom")} if wb is not None else set()
    for vis_name in expected_visuals:
        if vis_name in remaining_names:
            raise RuntimeError(f"Group-2 visual {vis_name} was not stripped in physics-only mode")
    for sol_name in expected_solids:
        if sol_name not in remaining_names:
            raise RuntimeError(f"Group-4 collision {sol_name} missing after physics-only strip")

    return {
        "ngeom": int(model.ngeom),
        "nmesh": int(model.nmesh),
        "nv": int(model.nv),
        "headless_strip_ok": True,
    }


def assemble_v3(
    *,
    base_pkg: Path = BASE_PKG,
    out_pkg: Path = DEFAULT_OUT_PKG,
    blender_exe: Path = DEFAULT_BLENDER,
    samples: int = 48,
    skip_bake: bool = False,
) -> dict[str, Any]:
    t0 = time.monotonic()
    base_xml = (base_pkg / "physics/campus.xml").resolve()
    zones = build_v3_layout()
    validation = validate_layout(base_xml, zones)
    if not validation["ok"]:
        raise RuntimeError(f"Layout validation failed: {validation['errors'][:10]}")

    out_pkg = out_pkg.resolve()
    physics_dir = out_pkg / "physics"
    visual_dir = out_pkg / "visual/native"
    meta_dir = out_pkg / "metadata"
    for d in (physics_dir, visual_dir, meta_dir):
        d.mkdir(parents=True, exist_ok=True)

    tex_dir = REPO_ROOT / "artifacts/factory_workshop/v3_textures"
    generate_all_textures(tex_dir)
    if not skip_bake:
        _run_blender_bake(blender_exe, visual_dir, tex_dir, samples=samples)

    zone_ids = [z.zone_id for z in zones]
    bake_stats = _verify_baked_assets(visual_dir, zone_ids)

    # Transform 2.0.0 MJCF -> 3.0.0 MJCF (sharing 2.0.0 visual assets via relative path)
    tree = ET.parse(base_xml)
    root = tree.getroot()
    root.set("model", "DOSO factory workshop 3.0.0")
    asset = root.find("asset")
    wb = root.find("worldbody")
    if asset is None or wb is None:
        raise RuntimeError("Base 2.0.0 campus.xml missing <asset> or <worldbody>")

    for el in asset:
        f = el.get("file")
        if f and f.startswith("../visual/native/"):
            el.set("file", "../../2.0.0/visual/native/" + f[len("../visual/native/"):])

    expected_visuals: list[str] = []
    expected_solids: list[str] = []
    for zid in zone_ids:
        vname = f"v3_{zid}"
        gname = f"visual_{vname}"
        asset.append(ET.Element("mesh", {"name": vname, "file": f"../visual/native/{vname}.obj"}))
        asset.append(ET.Element("texture", {"name": vname, "type": "2d", "file": f"../visual/native/{vname}.png", "colorspace": "sRGB"}))
        asset.append(ET.Element("material", {"name": vname, "texture": vname, "emission": ".65", "specular": "0", "shininess": "0"}))
        wb.append(
            ET.Element(
                "geom",
                {
                    "name": gname,
                    "type": "mesh",
                    "mesh": vname,
                    "material": vname,
                    "group": "2",
                    "contype": "0",
                    "conaffinity": "0",
                    "pos": "0 0 0",
                },
            )
        )
        expected_visuals.append(gname)

    for z in zones:
        for s in z.all_solids():
            wb.append(_solid_element(s))
            expected_solids.append(s.name)

    ET.indent(tree, space="  ")
    out_xml = physics_dir / "campus.xml"
    tree.write(out_xml, encoding="utf-8", xml_declaration=True)

    # Write semantic entities metadata
    sem_payload = export_semantic_entities(zones)
    (meta_dir / "semantic-entities.json").write_text(json.dumps(sem_payload, indent=2) + "\n", encoding="utf-8")

    # Write world.package.yaml aligned with global_policy
    base_manifest = yaml.safe_load((base_pkg / "world.package.yaml").read_text(encoding="utf-8"))
    manifest = copy.deepcopy(base_manifest)
    manifest["version"] = "3.0.0"
    manifest["description"] = (
        "DOSO 120 x 90 m campus v3 extending 2.0.0 with Cycles-baked Office & Lounge, "
        "QC Metrology Lab, Loading & Dispatch Dock, Electrical & Server Room, Charging Bay, "
        "Assembly & Reception, and Outdoor Plaza & Gazebo."
    )
    (out_pkg / "world.package.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")

    compile_stats = _verify_mujoco_compile(out_xml, expected_visuals, expected_solids)
    install_record = {
        "world": "factory_workshop@3.0.0",
        "extends": "factory_workshop@2.0.0",
        "zone_count": validation["zone_count"],
        "prop_count": validation["prop_count"],
        "solid_count": validation["solid_count"],
        "bake_stats": bake_stats,
        "mujoco_compile": compile_stats,
        "elapsed_s": round(time.monotonic() - t0, 2),
    }
    (out_pkg / "INSTALLATION.json").write_text(json.dumps(install_record, indent=2) + "\n", encoding="utf-8")
    return install_record


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=48)
    parser.add_argument("--skip-bake", action="store_true")
    parser.add_argument("--blender", type=Path, default=DEFAULT_BLENDER)
    args = parser.parse_args()
    res = assemble_v3(samples=args.samples, skip_bake=args.skip_bake, blender_exe=args.blender)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
