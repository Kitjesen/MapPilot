"""Prepare the refined CC0 Walking person MJCF & textured OBJ assets for MuJoCo RGB-D follow."""

from __future__ import annotations

import argparse
import io
import os
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
from PIL import Image

FUEL_ZIP_URL = (
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Walking%20person/3/Walking%20person.zip"
)
ATTRIBUTION_TEXT = """Asset: Walking person (version 3)
Author / Publisher: Open Robotics (OSRF), originally exported via MakeHuman
Source: https://app.gazebosim.org/OpenRobotics/fuel/models/Walking%20person
License: Creative Commons Zero v1.0 Universal (CC0 1.0)
         https://creativecommons.org/publicdomain/zero/1.0/

Local conversion:
- Source COLLADA meshes/walking.dae converted to Wavefront OBJ sub-meshes per material.
- Upright Z-up, soles grounded at z=0.0, uniform scaled to 1.72 m height, oriented facing +Y.
- Diffuse textures converted to PNG (<=1024 px) for MuJoCo 2D texture mapping.
"""

# Parts retained from walking.dae (skip Teeth_Base internal geometry; keep visible human anatomy & clothes).
PARTS = (
    {
        "geom_id": "v2_Body-mesh",
        "name": "body",
        "src_tex": "young_lightskinned_male_diffuse.png",
        "dst_tex": "skin_diffuse.png",
        "max_tex": 1024,
        "decimate_ratio": 1.0,
        "bg_rgb": (182, 138, 114),
        "shininess": 0.10,
        "specular": 0.08,
    },
    {
        "geom_id": "v2_jeans01-mesh",
        "name": "jeans",
        "src_tex": "jeans_basic_diffuse.png",
        "dst_tex": "jeans_diffuse.png",
        "max_tex": 1024,
        "decimate_ratio": 1.0,
        "bg_rgb": (54, 86, 128),
        "shininess": 0.04,
        "specular": 0.04,
    },
    {
        "geom_id": "v2_tshirt02-mesh",
        "name": "tshirt",
        "src_tex": "tshirt02_texture.png",
        "dst_tex": "tshirt_diffuse.png",
        "max_tex": 1024,
        "decimate_ratio": 1.0,
        "bg_rgb": (218, 220, 222),
        "shininess": 0.04,
        "specular": 0.04,
    },
    {
        "geom_id": "v2_mhair02-mesh",
        "name": "hair",
        "src_tex": "male02_diffuse_black.png",
        "dst_tex": "hair_diffuse.png",
        "max_tex": 1024,
        "decimate_ratio": 1.0,
        "bg_rgb": (34, 30, 28),
        "shininess": 0.08,
        "specular": 0.06,
    },
    {
        "geom_id": "v2_Low-Poly-mesh",
        "name": "eyes",
        "src_tex": "green_eye.png",
        "dst_tex": "eyes_diffuse.png",
        "max_tex": 512,
        "decimate_ratio": 1.0,
        "bg_rgb": (230, 230, 230),
        "shininess": 0.30,
        "specular": 0.25,
    },
    {
        "geom_id": "v2_Eyebrow001-mesh",
        "name": "eyebrow",
        "src_tex": "eyebrow001.png",
        "dst_tex": "eyebrow_diffuse.png",
        "max_tex": 512,
        "decimate_ratio": 1.0,
        "bg_rgb": (176, 134, 110),
        "shininess": 0.04,
        "specular": 0.04,
    },
)


def download_and_extract(zip_path: Path, extract_dir: Path) -> None:
    zip_path.parent.mkdir(parents=True, exist_ok=True)
    if not zip_path.is_file() or not zipfile.is_zipfile(zip_path):
        req = urllib.request.Request(FUEL_ZIP_URL, headers={"User-Agent": "LingTu-AssetResearch"})
        with urllib.request.urlopen(req, timeout=90) as resp:
            zip_path.write_bytes(resp.read())
    dae_path = extract_dir / "meshes" / "walking.dae"
    if not dae_path.is_file():
        extract_dir.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(zip_path, "r") as zf:
            zf.extractall(extract_dir)


def _write_obj_part(
    out_obj: Path,
    vertices: np.ndarray,
    normals: np.ndarray | None,
    texcoords: np.ndarray | None,
    tri_v: np.ndarray,
    tri_n: np.ndarray | None,
    tri_t: np.ndarray | None,
) -> None:
    buf = io.StringIO()
    buf.write("# Converted from OpenRobotics Walking person (CC0-1.0)\n")
    for x, y, z in vertices:
        buf.write(f"v {x:.6f} {y:.6f} {z:.6f}\n")
    if texcoords is not None and len(texcoords) > 0:
        for u, v in texcoords:
            buf.write(f"vt {u:.6f} {v:.6f}\n")
    if normals is not None and len(normals) > 0:
        for nx, ny, nz in normals:
            buf.write(f"vn {nx:.6f} {ny:.6f} {nz:.6f}\n")

    has_t = tri_t is not None and texcoords is not None and len(texcoords) > 0
    has_n = tri_n is not None and normals is not None and len(normals) > 0
    for i in range(len(tri_v)):
        vs = tri_v[i] + 1
        if has_t and has_n:
            ts = tri_t[i] + 1
            ns = tri_n[i] + 1
            buf.write(
                f"f {vs[0]}/{ts[0]}/{ns[0]} {vs[1]}/{ts[1]}/{ns[1]} {vs[2]}/{ts[2]}/{ns[2]}\n"
            )
        elif has_t:
            ts = tri_t[i] + 1
            buf.write(f"f {vs[0]}/{ts[0]} {vs[1]}/{ts[1]} {vs[2]}/{ts[2]}\n")
        elif has_n:
            ns = tri_n[i] + 1
            buf.write(f"f {vs[0]}//{ns[0]} {vs[1]}//{ns[1]} {vs[2]}//{ns[2]}\n")
        else:
            buf.write(f"f {vs[0]} {vs[1]} {vs[2]}\n")
    out_obj.write_text(buf.getvalue(), encoding="utf-8")


def _decimate_in_blender(
    blender_exe: Path,
    obj_path: Path,
    ratio: float,
) -> None:
    if ratio >= 0.99 or not blender_exe.is_file():
        return
    script = f"""
import bpy
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.obj_import(filepath=r"{obj_path.as_posix()}", forward_axis='Y', up_axis='Z')
obj = next(o for o in bpy.data.objects if o.type == 'MESH')
bpy.context.view_layer.objects.active = obj
obj.select_set(True)
bpy.ops.object.shade_smooth()
mod = obj.modifiers.new(name='Decimate', type='DECIMATE')
mod.ratio = {ratio:.4f}
mod.use_collapse_triangulate = True
bpy.ops.object.modifier_apply(modifier=mod.name)
bpy.ops.wm.obj_export(
    filepath=r"{obj_path.as_posix()}",
    export_selected_objects=True,
    export_uv=True,
    export_normals=True,
    export_materials=False,
    export_triangulated_mesh=True,
    forward_axis='Y',
    up_axis='Z',
)
"""
    with tempfile.NamedTemporaryFile("w", suffix=".py", delete=False, encoding="utf-8") as fh:
        fh.write(script)
        script_path = Path(fh.name)
    try:
        subprocess.run(
            [
                str(blender_exe),
                "--factory-startup",
                "--background",
                "--python",
                str(script_path),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
    finally:
        script_path.unlink(missing_ok=True)


def _convert_texture(
    src_path: Path,
    dst_path: Path,
    max_size: int,
    bg_rgb: tuple[int, int, int],
    *,
    flip_v: bool,
) -> None:
    im = Image.open(src_path).convert("RGBA")
    bg = Image.new("RGBA", im.size, (*bg_rgb, 255))
    composited = Image.alpha_composite(bg, im).convert("RGB")
    if max(composited.size) > max_size:
        composited.thumbnail((max_size, max_size), Image.Resampling.LANCZOS)
    if flip_v:
        composited = composited.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
    composited.save(dst_path, format="PNG", optimize=True)


def convert_walking_person(
    extract_dir: Path,
    out_asset_dir: Path,
    target_height_m: float = 1.72,
    blender_exe: Path = Path(r"D:\Development\Blender\5.2\blender.exe"),
    flip_v: bool = False,
) -> dict[str, dict[str, object]]:
    import collada

    dae_path = extract_dir / "meshes" / "walking.dae"
    tex_dir = extract_dir / "materials" / "textures"
    c = collada.Collada(str(dae_path), ignore=[collada.DaeError])

    raw_parts: dict[str, dict[str, object]] = {}
    all_verts = []
    for bgeom in c.scene.objects("geometry"):
        gid = bgeom.original.id
        prims = list(bgeom.primitives())
        if not prims:
            continue
        prim = prims[0]
        triset = prim.triangleset() if hasattr(prim, "triangleset") else prim
        v = np.asarray(triset.vertex, dtype=np.float64)
        n = np.asarray(triset.normal, dtype=np.float64) if triset.normal is not None else None
        t = (
            np.asarray(triset.texcoordset[0], dtype=np.float64)
            if len(triset.texcoordset) > 0
            else None
        )
        vi = np.asarray(triset.vertex_index, dtype=np.int64)
        ni = np.asarray(triset.normal_index, dtype=np.int64) if triset.normal_index is not None else None
        ti = (
            np.asarray(triset.texcoord_indexset[0], dtype=np.int64)
            if len(triset.texcoord_indexset) > 0
            else None
        )
        raw_parts[gid] = {"v": v, "n": n, "t": t, "vi": vi, "ni": ni, "ti": ti}
        if gid in {p["geom_id"] for p in PARTS}:
            all_verts.append(v)

    stacked = np.vstack(all_verts)
    vmin = stacked.min(axis=0)
    vmax = stacked.max(axis=0)
    src_height = float(vmax[2] - vmin[2])
    scale = target_height_m / src_height
    center_x = 0.5 * float(vmin[0] + vmax[0])
    center_y = 0.5 * float(vmin[1] + vmax[1])
    base_z = float(vmin[2])

    out_asset_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, dict[str, object]] = {}

    for part in PARTS:
        gid = part["geom_id"]
        if gid not in raw_parts:
            raise RuntimeError(f"missing geometry {gid} in {dae_path}")
        data = raw_parts[gid]
        v = data["v"].copy()
        n = data["n"].copy() if data["n"] is not None else None

        # Walking.dae faces -Y; rotate 180 deg about Z so the person faces +Y (forward along follow track).
        v[:, 0] = -(v[:, 0] - center_x) * scale
        v[:, 1] = -(v[:, 1] - center_y) * scale
        v[:, 2] = (v[:, 2] - base_z) * scale
        if n is not None:
            n[:, 0] = -n[:, 0]
            n[:, 1] = -n[:, 1]

        obj_path = out_asset_dir / f"{part['name']}.obj"
        _write_obj_part(obj_path, v, n, data["t"], data["vi"], data["ni"], data["ti"])
        if float(part["decimate_ratio"]) < 0.99:
            _decimate_in_blender(blender_exe, obj_path, float(part["decimate_ratio"]))

        tex_dst = out_asset_dir / str(part["dst_tex"])
        _convert_texture(
            tex_dir / str(part["src_tex"]),
            tex_dst,
            int(part["max_tex"]),
            tuple(part["bg_rgb"]),
            flip_v=flip_v,
        )
        tris = sum(1 for ln in obj_path.read_text(encoding="utf-8").splitlines() if ln.startswith("f "))
        summary[str(part["name"])] = {
            "obj": obj_path.name,
            "tex": tex_dst.name,
            "tris": tris,
            "obj_kb": round(obj_path.stat().st_size / 1024.0, 1),
            "tex_kb": round(tex_dst.stat().st_size / 1024.0, 1),
        }

    (out_asset_dir / "ATTRIBUTION.txt").write_text(ATTRIBUTION_TEXT, encoding="utf-8")
    return summary


def write_person_rgbd_xml(
    xml_path: Path,
    asset_dir: Path | None = None,
    height_m: float = 1.72,
) -> None:
    rel_dir = (
        Path(os.path.relpath(asset_dir.resolve(), xml_path.resolve().parent)).as_posix()
        if asset_dir is not None
        else "assets/walking_person"
    )
    scale = height_m / 1.72
    cap_z0 = round(0.25 * scale, 4)
    cap_z1 = round(1.48 * scale, 4)
    cap_r = round(0.22 * scale, 4)
    asset_lines = []
    geom_lines = []
    for part in PARTS:
        name = part["name"]
        tex = part["dst_tex"]
        shininess = part["shininess"]
        specular = part["specular"]
        asset_lines.append(f'    <mesh name="{name}" file="{name}.obj"/>')
        asset_lines.append(f'    <texture name="{name}_tex" type="2d" file="{tex}"/>')
        asset_lines.append(
            f'    <material name="{name}_mat" texture="{name}_tex" '
            f'shininess="{shininess}" specular="{specular}"/>'
        )
        geom_lines.append(
            f'      <geom name="{name}" type="mesh" mesh="{name}" material="{name}_mat" '
            f'contype="0" conaffinity="0" group="0"/>'
        )

    xml = "\n".join(
        [
            '<mujoco model="lingtu_rgbd_person_walking">',
            f'  <compiler angle="radian" meshdir="{rel_dir}" texturedir="{rel_dir}"/>',
            "  <asset>",
            *asset_lines,
            "  </asset>",
            "  <worldbody>",
            '    <body name="proxy_root" mocap="true">',
            f"      <!-- Refined CC0 human walking pose ({height_m:.2f} m, facing +Y). Visual meshes stay in group 0 for RGB-D/LiDAR; clean collision hull in group 3. -->",
            *geom_lines,
            f'      <geom name="person_collision" type="capsule" fromto="0 0 {cap_z0:g} 0 0 {cap_z1:g}" size="{cap_r:g}" '
            'contype="1" conaffinity="1" rgba="0 0 0 0" group="3"/>',
            "    </body>",
            "  </worldbody>",
            "</mujoco>",
            "",
        ]
    )
    xml_path.write_text(xml, encoding="utf-8")


def main() -> int:
    repo_root = Path(__file__).resolve().parents[3]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--zip-path",
        type=Path,
        default=repo_root / "build/asset-research/walking-person-v3.zip",
    )
    parser.add_argument(
        "--extract-dir",
        type=Path,
        default=repo_root / "build/asset-research/walking-person-v3",
    )
    parser.add_argument(
        "--out-asset-dir",
        type=Path,
        default=repo_root
        / "sim/packages/scenarios/industrial_park_walking_person/physics/assets/walking_person",
    )
    parser.add_argument(
        "--xml-path",
        type=Path,
        default=repo_root
        / "sim/packages/scenarios/industrial_park_walking_person/physics/person_rgbd.xml",
    )
    parser.add_argument("--height-m", type=float, default=1.72)
    parser.add_argument("--flip-v", action="store_true")
    parser.add_argument(
        "--blender",
        type=Path,
        default=Path(os.environ.get("BLENDER_EXE", r"D:\Development\Blender\5.2\blender.exe")),
    )
    args = parser.parse_args()

    download_and_extract(args.zip_path, args.extract_dir)
    summary = convert_walking_person(
        args.extract_dir,
        args.out_asset_dir,
        target_height_m=args.height_m,
        blender_exe=args.blender,
        flip_v=args.flip_v,
    )
    write_person_rgbd_xml(args.xml_path, args.out_asset_dir, height_m=args.height_m)
    total_tris = sum(int(v["tris"]) for v in summary.values())
    print(f"Converted Walking person -> {args.xml_path} (total_tris={total_tris})")
    for k, v in summary.items():
        print(f"  {k}: {v['tris']} tris, obj={v['obj_kb']} KB, tex={v['tex_kb']} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
