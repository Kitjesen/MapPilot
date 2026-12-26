"""Assemble the external-asset CC0 Daxue Rd urban city in Blender 5.2 and render Cycles views.

Uses real Poly Haven 3D models & 2K PBR scanned textures, OpenRobotics Fuel CC0 vehicles,
Walking person v3, and exact MuJoCo CAD poses for Thunder V4.
"""

from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path
from typing import Any

import bpy  # type: ignore[import-not-found]
from mathutils import Matrix, Vector  # type: ignore[import-not-found]

REPO_ROOT = Path(__file__).resolve().parents[4]
WORK_DIR = (REPO_ROOT / "build" / "daxuerd-urban-ue").resolve()
EXT_ROOT = WORK_DIR / "external_assets"
RENDER_DIR = WORK_DIR / "renders"
POSES_JSON = WORK_DIR / "thunderv4_stand_poses.json"
WALKING_PERSON_DIR = (
    REPO_ROOT
    / "sim"
    / "packages"
    / "scenarios"
    / "industrial_park_walking_person"
    / "physics"
    / "assets"
    / "walking_person"
)


def _clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def _world_bbox(objs: list[Any]) -> tuple[Vector, Vector]:
    bpy.context.view_layer.update()
    bmin = Vector((1e9, 1e9, 1e9))
    bmax = Vector((-1e9, -1e9, -1e9))
    for o in objs:
        if o.type != "MESH":
            continue
        for c in o.bound_box:
            w = o.matrix_world @ Vector(c)
            bmin.x, bmin.y, bmin.z = min(bmin.x, w.x), min(bmin.y, w.y), min(bmin.z, w.z)
            bmax.x, bmax.y, bmax.z = max(bmax.x, w.x), max(bmax.y, w.y), max(bmax.z, w.z)
    return bmin, bmax


def _load_image(path: Path, non_color: bool = False) -> Any:
    img = bpy.data.images.load(str(path), check_existing=True)
    img.colorspace_settings.name = "Non-Color" if non_color else "sRGB"
    return img


def _make_pbr_mat(
    name: str,
    diff_path: Path,
    nor_path: Path | None = None,
    rough_path: Path | None = None,
    *,
    tint: tuple[float, float, float] | None = None,
    tint_fac: float = 0.0,
    blend_mode: str = "MULTIPLY",
    alpha_back_color: tuple[float, float, float] | None = None,
    rough_bias: float = 0.0,
    rough_value: float | None = None,
    metallic: float = 0.0,
    coat: float = 0.0,
    uv_scale: float = 1.0,
    add_wear_noise: bool = False,
) -> Any:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Metallic"].default_value = metallic
    if rough_value is not None:
        bsdf.inputs["Roughness"].default_value = rough_value
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = 0.08
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    tc = nt.nodes.new("ShaderNodeTexCoord")
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Scale"].default_value = (uv_scale, uv_scale, 1.0)
    nt.links.new(tc.outputs["UV"], mp.inputs["Vector"])

    td = nt.nodes.new("ShaderNodeTexImage")
    td.image = _load_image(diff_path, non_color=False)
    nt.links.new(mp.outputs["Vector"], td.inputs["Vector"])
    color_out = td.outputs["Color"]

    if tint is not None and tint_fac > 0.0:
        # In Blender 4+/5.2 ShaderNodeMix (RGBA), inputs[6]=A, inputs[7]=B, outputs[2]=Result.
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.blend_type = blend_mode
        mix.inputs[0].default_value = tint_fac
        mix.inputs[7].default_value = (*tint, 1.0)
        nt.links.new(color_out, mix.inputs[6])
        color_out = mix.outputs[2]

    if alpha_back_color is not None:
        amix = nt.nodes.new("ShaderNodeMix")
        amix.data_type = "RGBA"
        amix.blend_type = "MIX"
        amix.inputs[6].default_value = (*alpha_back_color, 1.0)
        nt.links.new(td.outputs["Alpha"], amix.inputs[0])
        nt.links.new(color_out, amix.inputs[7])
        color_out = amix.outputs[2]

    nt.links.new(color_out, bsdf.inputs["Base Color"])

    if rough_path is not None and rough_path.is_file():
        tr = nt.nodes.new("ShaderNodeTexImage")
        tr.image = _load_image(rough_path, non_color=True)
        nt.links.new(mp.outputs["Vector"], tr.inputs["Vector"])
        r_out = tr.outputs["Color"]
        if abs(rough_bias) > 1e-4 or add_wear_noise:
            if add_wear_noise:
                noise = nt.nodes.new("ShaderNodeTexNoise")
                noise.inputs["Scale"].default_value = 0.18
                noise.inputs["Detail"].default_value = 5.0
                noise.inputs["Roughness"].default_value = 0.65
                nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])
                rm = nt.nodes.new("ShaderNodeMapRange")
                rm.inputs["From Min"].default_value = 0.30
                rm.inputs["From Max"].default_value = 0.72
                rm.inputs["To Min"].default_value = -0.18 + rough_bias
                rm.inputs["To Max"].default_value = 0.08 + rough_bias
                nt.links.new(noise.outputs["Fac"], rm.inputs["Value"])
                add = nt.nodes.new("ShaderNodeMath")
                add.operation = "ADD"
                add.use_clamp = True
                nt.links.new(r_out, add.inputs[0])
                nt.links.new(rm.outputs["Result"], add.inputs[1])
                r_out = add.outputs["Value"]
            else:
                add = nt.nodes.new("ShaderNodeMath")
                add.operation = "ADD"
                add.use_clamp = True
                add.inputs[1].default_value = rough_bias
                nt.links.new(r_out, add.inputs[0])
                r_out = add.outputs["Value"]
        nt.links.new(r_out, bsdf.inputs["Roughness"])

    if nor_path is not None and nor_path.is_file():
        tn = nt.nodes.new("ShaderNodeTexImage")
        tn.image = _load_image(nor_path, non_color=True)
        nt.links.new(mp.outputs["Vector"], tn.inputs["Vector"])
        nm = nt.nodes.new("ShaderNodeNormalMap")
        nm.inputs["Strength"].default_value = 0.95
        nt.links.new(tn.outputs["Color"], nm.inputs["Color"])
        nt.links.new(nm.outputs["Normal"], bsdf.inputs["Normal"])
    return mat


def _make_simple_mat(
    name: str,
    rgba: tuple[float, float, float, float],
    *,
    metallic: float = 0.0,
    roughness: float = 0.5,
    coat: float = 0.0,
    emissive: tuple[float, float, float] | None = None,
    emissive_strength: float = 0.0,
) -> Any:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = rgba
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
    if emissive is not None and emissive_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*emissive, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emissive_strength
    return mat


def _make_box(
    name: str,
    center: tuple[float, float, float],
    size: tuple[float, float, float],
    mat: Any,
    col: Any,
    *,
    uv_tile_m: float = 2.5,
    subdiv_x: int = 1,
    subdiv_y: int = 1,
) -> Any:
    sx, sy, sz = size
    cx, cy, cz = center
    mesh = bpy.data.meshes.new(name)
    # Build box with world-space planar UVs on top & side faces.
    hx, hy, hz = 0.5 * sx, 0.5 * sy, 0.5 * sz
    verts = [
        (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
    ]
    faces = [
        (4, 5, 6, 7),  # top
        (0, 3, 2, 1),  # bottom
        (0, 1, 5, 4),  # -Y
        (2, 3, 7, 6),  # +Y
        (1, 2, 6, 5),  # +X
        (3, 0, 4, 7),  # -X
    ]
    mesh.from_pydata(verts, [], faces)
    uv_layer = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        nx, ny, nz = poly.normal
        for li in poly.loop_indices:
            v = mesh.vertices[mesh.loops[li].vertex_index].co
            wx, wy, wz = v.x + cx, v.y + cy, v.z + cz
            if abs(nz) > 0.5:
                uv_layer.data[li].uv = (wx / uv_tile_m, wy / uv_tile_m)
            elif abs(ny) > 0.5:
                uv_layer.data[li].uv = (wx / uv_tile_m, wz / uv_tile_m)
            else:
                uv_layer.data[li].uv = (wy / uv_tile_m, wz / uv_tile_m)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    obj.location = (cx, cy, cz)
    obj.data.materials.append(mat)
    col.objects.link(obj)
    return obj


def _import_gltf_group(
    gltf_path: Path,
    proto_name: str,
    *,
    target_height: float | None = None,
    target_length_x: float | None = None,
    rotate_z_deg: float = 0.0,
) -> tuple[list[Any], Vector, Vector]:
    """Import a glTF once, normalize scale/origin (bottom z=0, centered XY), return mesh objs."""
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=str(gltf_path))
    added = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in added if o.type == "MESH"]
    empties = [o for o in added if o.type != "MESH"]

    # Detach meshes with baked world transforms so instancing is trivial and exact.
    bpy.context.view_layer.update()
    for m in meshes:
        mw = m.matrix_world.copy()
        m.parent = None
        m.matrix_world = mw
    for e in empties:
        bpy.data.objects.remove(e, do_unlink=True)

    bmin, bmax = _world_bbox(meshes)
    sz = bmax - bmin
    scale = 1.0
    if target_height is not None and sz.z > 1e-4:
        scale = target_height / sz.z
    elif target_length_x is not None and max(sz.x, sz.y) > 1e-4:
        scale = target_length_x / max(sz.x, sz.y)

    cx = 0.5 * (bmin.x + bmax.x)
    cy = 0.5 * (bmin.y + bmax.y)
    cz = bmin.z
    rot_m = Matrix.Rotation(math.radians(rotate_z_deg), 4, "Z")
    xf = rot_m @ Matrix.Scale(scale, 4) @ Matrix.Translation((-cx, -cy, -cz))

    for m in meshes:
        m.matrix_world = xf @ m.matrix_world
        m["proto"] = proto_name
    bmin2, bmax2 = _world_bbox(meshes)
    return meshes, bmin2, bmax2


def _place_instances(
    proto_meshes: list[Any],
    col: Any,
    name_prefix: str,
    location: tuple[float, float, float],
    *,
    yaw_deg: float = 0.0,
    scale: float = 1.0,
) -> list[Any]:
    """Place linked mesh-data instances (zero vertex duplication!)."""
    xf = Matrix.Translation(location) @ Matrix.Rotation(math.radians(yaw_deg), 4, "Z") @ Matrix.Scale(scale, 4)
    placed = []
    for i, src in enumerate(proto_meshes):
        inst = bpy.data.objects.new(f"{name_prefix}_{i}", src.data)
        inst.matrix_world = xf @ src.matrix_world
        col.objects.link(inst)
        placed.append(inst)
    return placed


def _hide_proto(proto_meshes: list[Any]) -> None:
    for m in proto_meshes:
        bpy.context.scene.collection.objects.unlink(m) if m.name in bpy.context.scene.collection.objects else None
        for c in list(m.users_collection):
            c.objects.unlink(m)


def _import_fuel_vehicle(name: str, target_length_m: float, body_tint: tuple[float, float, float]) -> list[Any]:
    vdir = EXT_ROOT / "fuel" / name
    obj_path = vdir / "meshes" / f"{name}.obj"
    before = set(bpy.data.objects)
    bpy.ops.wm.obj_import(filepath=str(obj_path), forward_axis="Y", up_axis="Z")
    meshes = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
    bpy.context.view_layer.update()

    bmin, bmax = _world_bbox(meshes)
    sz = bmax - bmin
    # Vehicle length in Fuel OBJ is along Y; rotate -90 deg around Z so front faces +X.
    scale = target_length_m / max(sz.x, sz.y, 1e-4)
    cx = 0.5 * (bmin.x + bmax.x)
    cy = 0.5 * (bmin.y + bmax.y)
    xf = Matrix.Rotation(math.radians(-90.0), 4, "Z") @ Matrix.Scale(scale, 4) @ Matrix.Translation((-cx, -cy, -bmin.z))
    for m in meshes:
        m.matrix_world = xf @ m.matrix_world

    # Rebind PNG textures cleanly (Fuel MTL uses model:// URI paths).
    tex_dir = vdir / "materials" / "textures"
    body_tex = tex_dir / f"{name}.png"
    wheel_candidates = list(tex_dir.glob("wheel*.png")) + list(tex_dir.glob("wheel*.jpg"))
    wheel_tex = wheel_candidates[0] if wheel_candidates else None
    for m in meshes:
        for slot in m.material_slots:
            if not slot.material:
                continue
            mn = slot.material.name.lower()
            if "wheel" in mn and wheel_tex is not None:
                slot.material = _make_pbr_mat(f"mat_{name}_wheel", wheel_tex, rough_bias=0.15, metallic=0.15)
            elif body_tex.is_file():
                slot.material = _make_pbr_mat(
                    f"mat_{name}_body_{int(body_tint[0]*100)}",
                    body_tex,
                    tint=body_tint,
                    tint_fac=0.55 if name == "suv" else 0.72,
                    blend_mode="MULTIPLY",
                    alpha_back_color=(0.04, 0.05, 0.07) if name == "hatchback" else None,
                    rough_value=0.20,
                    metallic=0.55,
                    coat=0.88,
                )
    return meshes


def _import_walking_person() -> list[Any]:
    parts = [p for p in sorted(WALKING_PERSON_DIR.glob("*.obj")) if p.is_file()]
    before = set(bpy.data.objects)
    for p in parts:
        bpy.ops.wm.obj_import(filepath=str(p), forward_axis="Y", up_axis="Z")
    meshes = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
    for m in meshes:
        stem = m.name.split(".")[0].lower()
        tex = WALKING_PERSON_DIR / f"{stem}_diffuse.png"
        if not tex.is_file():
            # Fallback match by prefix.
            matches = list(WALKING_PERSON_DIR.glob(f"{stem}*diffuse*.png"))
            tex = matches[0] if matches else None
        if tex is not None and tex.is_file():
            mat = _make_pbr_mat(f"mat_person_{stem}", tex, rough_bias=0.20, metallic=0.0)
        else:
            mat = _make_simple_mat(f"mat_person_{stem}", (0.72, 0.56, 0.44, 1.0), roughness=0.65)
        m.data.materials.clear()
        m.data.materials.append(mat)
    bmin, bmax = _world_bbox(meshes)
    sz = bmax - bmin
    scale = 1.72 / max(sz.z, 1e-4)
    cx = 0.5 * (bmin.x + bmax.x)
    cy = 0.5 * (bmin.y + bmax.y)
    xf = Matrix.Scale(scale, 4) @ Matrix.Translation((-cx, -cy, -bmin.z))
    for m in meshes:
        m.matrix_world = xf @ m.matrix_world
    return meshes


def _mount_thunder_v4(col: Any, world_xy: tuple[float, float]) -> list[Any]:
    """Mount exact MuJoCo-posed Thunder V4 visual meshes exported directly from mesh_vert + geom_xmat."""
    tv4_manifest = WORK_DIR / "tv4_posed" / "manifest.json"
    data = json.loads(tv4_manifest.read_text(encoding="utf-8"))
    mat_shell = _make_simple_mat("mat_tv4_shell", (0.86, 0.88, 0.91, 1.0), metallic=0.20, roughness=0.26, coat=0.55)
    mat_dark = _make_simple_mat("mat_tv4_dark", (0.14, 0.16, 0.19, 1.0), metallic=0.72, roughness=0.28)
    mat_rubber = _make_simple_mat("mat_tv4_rubber", (0.045, 0.048, 0.052, 1.0), metallic=0.0, roughness=0.86)
    mat_sensor = _make_simple_mat("mat_tv4_sensor", (0.05, 0.06, 0.08, 1.0), metallic=0.55, roughness=0.12, coat=0.7)

    objs = []
    for item in data["meshes"]:
        fp = Path(item["file"])
        if not fp.is_file():
            continue
        before = set(bpy.data.objects)
        # Preserve MuJoCo RH Z-up world coordinates verbatim (no axis swap!).
        bpy.ops.wm.obj_import(filepath=str(fp), forward_axis="Y", up_axis="Z")
        added = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
        if not added:
            continue
        o = added[0]
        o.name = f"tv4_{item['name']}"
        nm = item["name"].lower()
        if "foot" in nm or "wheel" in nm:
            mat = mat_rubber
        elif "lidar" in nm or "camera" in nm:
            mat = mat_sensor
        elif "base" in nm or "cover" in nm or "shell" in nm:
            mat = mat_shell
        else:
            mat = mat_dark
        o.data.materials.clear()
        o.data.materials.append(mat)
        for c in list(o.users_collection):
            c.objects.unlink(o)
        col.objects.link(o)
        objs.append(o)

    bmin, _ = _world_bbox(objs)
    shift = Matrix.Translation((world_xy[0], world_xy[1], -bmin.z))
    for o in objs:
        o.matrix_world = shift @ o.matrix_world
    return objs


def _setup_world_and_cycles(samples: int = 48) -> str:
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    device_used = "CPU"
    try:
        prefs.compute_device_type = "CUDA"
        prefs.get_devices()
        cuda_devs = [d for d in prefs.devices if d.type == "CUDA"]
        if cuda_devs:
            for d in prefs.devices:
                d.use = d.type == "CUDA"
            scene.cycles.device = "GPU"
            device_used = f"CUDA:{cuda_devs[0].name}"
    except Exception:
        scene.cycles.device = "CPU"

    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 3
    scene.cycles.transparent_max_bounces = 8

    scene.render.resolution_x = 1600
    scene.render.resolution_y = 900
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"

    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = -0.68

    # Real sunlit urban HDRI + matching warm afternoon directional sun casting long shadows.
    world = bpy.data.worlds.new("DaxueRdWorld")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputWorld")
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Strength"].default_value = 0.68
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = _load_image(EXT_ROOT / "polyhaven" / "hdris" / "binnenalster" / "2k" / "binnenalster_2k.exr", non_color=False)
    tc = nt.nodes.new("ShaderNodeTexCoord")
    mp = nt.nodes.new("ShaderNodeMapping")
    mp.inputs["Rotation"].default_value = (0.0, 0.0, math.radians(38.0))
    nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"])
    nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
    nt.links.new(env.outputs["Color"], bg.inputs["Color"])
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])

    sun_data = bpy.data.lights.new("SunAfternoon", type="SUN")
    sun_data.energy = 5.4
    sun_data.color = (1.0, 0.88, 0.72)
    sun_data.angle = math.radians(1.2)
    sun_obj = bpy.data.objects.new("SunAfternoon", sun_data)
    sun_obj.rotation_euler = (math.radians(68.0), 0.0, math.radians(122.0))
    scene.collection.objects.link(sun_obj)
    return device_used


def _render_view(name: str, pos: tuple[float, float, float], target: tuple[float, float, float], lens_mm: float = 32.0) -> Path:
    cam_data = bpy.data.cameras.new(name)
    cam_data.lens = lens_mm
    cam_data.clip_start = 0.1
    cam_data.clip_end = 500.0
    cam_obj = bpy.data.objects.new(name, cam_data)
    cam_obj.location = pos
    direction = Vector(target) - Vector(pos)
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.collection.objects.link(cam_obj)
    bpy.context.scene.camera = cam_obj
    out_path = RENDER_DIR / f"{name}.png"
    bpy.context.scene.render.filepath = str(out_path)
    t0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    print(f"RENDERED {name}: {time.perf_counter() - t0:.2f}s -> {out_path}", flush=True)
    return out_path


def _compose_2x2(paths: list[Path], out_path: Path) -> None:
    imgs = [bpy.data.images.load(str(p)) for p in paths]
    w, h = imgs[0].size[0], imgs[0].size[1]
    hw, hh = w // 2, h // 2
    comp = bpy.data.images.new("showcase_2x2", width=w, height=h, alpha=False)
    dst = [0.0] * (w * h * 4)
    # Copy downsampled 2x2 tiles (Blender image buffers are bottom-to-top!).
    coords = [(0, hh), (hw, hh), (0, 0), (hw, 0)]
    for im, (ox, oy) in zip(imgs, coords):
        im.scale(hw, hh)
        px = list(im.pixels)
        for row in range(hh):
            src_start = row * hw * 4
            dst_start = ((oy + row) * w + ox) * 4
            dst[dst_start : dst_start + hw * 4] = px[src_start : src_start + hw * 4]
    comp.pixels[:] = dst
    comp.filepath_raw = str(out_path)
    comp.file_format = "PNG"
    comp.save()


def build_city() -> None:
    t_start = time.perf_counter()
    RENDER_DIR.mkdir(parents=True, exist_ok=True)
    _clear_scene()

    col_ground = bpy.data.collections.new("Ground")
    col_bld = bpy.data.collections.new("Buildings")
    col_props = bpy.data.collections.new("StreetProps")
    col_trees = bpy.data.collections.new("Trees")
    col_veh = bpy.data.collections.new("Vehicles")
    col_ped = bpy.data.collections.new("Pedestrians")
    col_robot = bpy.data.collections.new("ThunderV4")
    for c in (col_ground, col_bld, col_props, col_trees, col_veh, col_ped, col_robot):
        bpy.context.scene.collection.children.link(c)

    # ---- 1. Photogrammetry PBR Ground, Bike Lanes, Curbs, Sidewalks ----
    tx = EXT_ROOT / "polyhaven" / "textures"
    mat_asphalt = _make_pbr_mat(
        "mat_asphalt_04",
        tx / "asphalt_04" / "2k" / "asphalt_04_diff_2k.jpg",
        tx / "asphalt_04" / "2k" / "asphalt_04_nor_gl_2k.jpg",
        tx / "asphalt_04" / "2k" / "asphalt_04_rough_2k.jpg",
        tint=(0.30, 0.31, 0.34), tint_fac=1.0, blend_mode="MULTIPLY", rough_bias=-0.16, add_wear_noise=True,
    )
    mat_bike = _make_pbr_mat(
        "mat_bikelane_emerald",
        tx / "asphalt_04" / "2k" / "asphalt_04_diff_2k.jpg",
        tx / "asphalt_04" / "2k" / "asphalt_04_nor_gl_2k.jpg",
        tx / "asphalt_04" / "2k" / "asphalt_04_rough_2k.jpg",
        tint=(0.06, 0.32, 0.21), tint_fac=1.0, blend_mode="MULTIPLY", rough_bias=-0.14, add_wear_noise=True,
    )
    mat_sidewalk = _make_pbr_mat(
        "mat_sidewalk_brick",
        tx / "brick_pavement_02" / "2k" / "brick_pavement_02_diff_2k.jpg",
        tx / "brick_pavement_02" / "2k" / "brick_pavement_02_nor_gl_2k.jpg",
        tx / "brick_pavement_02" / "2k" / "brick_pavement_02_rough_2k.jpg",
        tint=(0.76, 0.74, 0.70), tint_fac=1.0, blend_mode="MULTIPLY", rough_bias=-0.04,
    )
    mat_curb = _make_pbr_mat(
        "mat_curb_concrete",
        tx / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_diff_2k.jpg",
        tx / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_nor_gl_2k.jpg",
        tx / "concrete_floor_worn_001" / "2k" / "concrete_floor_worn_001_rough_2k.jpg",
        tint=(0.68, 0.66, 0.62), tint_fac=1.0, blend_mode="MULTIPLY",
    )
    mat_brick_back = _make_pbr_mat(
        "mat_brick_wall_005",
        tx / "brick_wall_005" / "2k" / "brick_wall_005_diff_2k.jpg",
        tx / "brick_wall_005" / "2k" / "brick_wall_005_nor_gl_2k.jpg",
        tx / "brick_wall_005" / "2k" / "brick_wall_005_rough_2k.jpg",
        tint=(0.66, 0.56, 0.50), tint_fac=1.0, blend_mode="MULTIPLY",
    )
    mat_paint = _make_simple_mat("mat_road_paint_w", (0.86, 0.84, 0.80, 1.0), roughness=0.72)
    mat_tactile = _make_simple_mat("mat_tactile_yellow", (0.78, 0.60, 0.14, 1.0), roughness=0.62)
    mat_shop_warm = _make_simple_mat("mat_shop_warm_glow", (1.0, 0.78, 0.46, 1.0), roughness=0.4, emissive=(1.0, 0.72, 0.36), emissive_strength=2.2)

    _make_box("road_main", (76.0, 0.0, -0.05), (200.0, 7.2, 0.10), mat_asphalt, col_ground, uv_tile_m=3.2)
    _make_box("outer_skirt", (76.0, 0.0, -0.14), (420.0, 320.0, 0.08), mat_asphalt, col_ground, uv_tile_m=6.0)
    _make_box("bikelane_s", (76.0, -4.50, -0.048), (200.0, 1.80, 0.10), mat_bike, col_ground, uv_tile_m=2.6)
    _make_box("bikelane_n", (76.0, 4.50, -0.048), (200.0, 1.80, 0.10), mat_bike, col_ground, uv_tile_m=2.6)

    for side in (-1.0, 1.0):
        # Curbs split around crosswalk ramps x ∈ [68, 74].
        _make_box(f"curb_{int(side)}_a", (22.0, side * 5.55, 0.07), (92.0, 0.30, 0.14), mat_curb, col_ground, uv_tile_m=2.4)
        _make_box(f"curb_{int(side)}_b", (125.0, side * 5.55, 0.07), (102.0, 0.30, 0.14), mat_curb, col_ground, uv_tile_m=2.4)
        _make_box(f"curb_ramp_{int(side)}", (71.0, side * 5.55, 0.015), (6.0, 0.30, 0.03), mat_curb, col_ground, uv_tile_m=2.0)
        _make_box(f"sidewalk_{int(side)}", (76.0, side * 9.35, 0.07), (200.0, 7.30, 0.14), mat_sidewalk, col_ground, uv_tile_m=2.2)
        _make_box(f"tactile_{int(side)}", (76.0, side * 6.08, 0.143), (200.0, 0.32, 0.008), mat_tactile, col_ground, uv_tile_m=1.2)
        _make_box(f"edge_w_{int(side)}", (76.0, side * 3.60, 0.004), (200.0, 0.13, 0.006), mat_paint, col_ground, uv_tile_m=2.0)
        _make_box(f"bike_edge_w_{int(side)}", (76.0, side * 5.31, 0.004), (200.0, 0.11, 0.006), mat_paint, col_ground, uv_tile_m=2.0)

    for dx in range(-14, 168, 8):
        if 66 <= dx <= 76:
            continue
        _make_box(f"dash_{dx}", (float(dx), 0.0, 0.004), (3.4, 0.14, 0.006), mat_paint, col_ground, uv_tile_m=2.0)
    for sy in (-2.9, -2.0, -1.1, -0.2, 0.7, 1.6, 2.5):
        _make_box(f"zebra_{sy:.1f}", (71.0, sy, 0.005), (4.6, 0.44, 0.007), mat_paint, col_ground, uv_tile_m=2.0)

    # ---- 2. Import External Poly Haven Architecture, Foliage & Street Props ----
    print("IMPORTING external modular assets...", flush=True)
    pm = EXT_ROOT / "polyhaven" / "models"
    apt_proto, _, apt_max = _import_gltf_group(pm / "modular_urban_apartments_facade" / "2k" / "modular_urban_apartments_facade_2k.gltf", "apt")
    lamp_proto, _, _ = _import_gltf_group(pm / "street_lamp_01" / "1k" / "street_lamp_01_1k.gltf", "lamp", target_height=4.75)
    seat_proto, _, _ = _import_gltf_group(pm / "modular_street_seating" / "1k" / "modular_street_seating_1k.gltf", "seat", target_height=0.90)
    trash_proto, _, _ = _import_gltf_group(pm / "metal_trash_can" / "1k" / "metal_trash_can_1k.gltf", "trash", target_height=0.92)
    mh_proto, _, _ = _import_gltf_group(pm / "water_manhole_cover" / "1k" / "water_manhole_cover_1k.gltf", "manhole", target_length_x=0.72)
    ubox_proto, _, _ = _import_gltf_group(pm / "utility_box_01" / "1k" / "utility_box_01_1k.gltf", "ubox", target_height=1.22)
    hyd_proto, _, _ = _import_gltf_group(pm / "fire_hydrant" / "1k" / "fire_hydrant_1k.gltf", "hydrant", target_height=0.82)
    bar_proto, _, _ = _import_gltf_group(pm / "concrete_road_barrier_02" / "1k" / "concrete_road_barrier_02_1k.gltf", "barrier", target_height=0.90)
    cart_proto, _, _ = _import_gltf_group(pm / "CoffeeCart_01" / "1k" / "CoffeeCart_01_1k.gltf", "coffee_cart", target_height=1.78)
    wfs_proto, _, _ = _import_gltf_group(pm / "WetFloorSign_01" / "1k" / "WetFloorSign_01_1k.gltf", "wet_sign", target_height=0.64)
    pbox1_proto, _, _ = _import_gltf_group(pm / "planter_box_01" / "1k" / "planter_box_01_1k.gltf", "planter1", target_height=0.45)
    pbox2_proto, _, _ = _import_gltf_group(pm / "planter_box_02" / "1k" / "planter_box_02_1k.gltf", "planter2", target_height=0.48)
    ac_proto, _, _ = _import_gltf_group(pm / "exterior_aircon_unit" / "1k" / "exterior_aircon_unit_1k.gltf", "ac", target_height=0.82)
    shutter_proto, _, _ = _import_gltf_group(pm / "rollershutter_door" / "1k" / "rollershutter_door_1k.gltf", "shutter", target_height=2.65)
    jac_proto, _, _ = _import_gltf_group(pm / "jacaranda_tree" / "2k" / "jacaranda_tree_2k.gltf", "jacaranda", target_height=10.5)
    tsm_proto, _, _ = _import_gltf_group(pm / "tree_small_02" / "1k" / "tree_small_02_1k.gltf", "tree_small", target_height=5.2)

    all_protos = [
        apt_proto, lamp_proto, seat_proto, trash_proto, mh_proto, ubox_proto,
        hyd_proto, bar_proto, cart_proto, wfs_proto, pbox1_proto, pbox2_proto, ac_proto,
        shutter_proto, jac_proto, tsm_proto,
    ]
    for grp in all_protos:
        _hide_proto(grp)

    # ---- 3. Place Continuous Urban Architecture (linked instances, solid backing, no protruding bars) ----
    apt_w = max(40.0, float(apt_max.x))
    for i, x_ctr in enumerate((14.0, 14.0 + apt_w - 0.5, 14.0 + 2 * apt_w - 1.0)):
        _place_instances(apt_proto, col_bld, f"bld_N_apt_{i}", (x_ctr, 15.2, 0.14), yaw_deg=0.0)
        _make_box(f"bld_N_back_{i}", (x_ctr, 16.5, 8.6), (apt_w + 1.0, 2.4, 17.0), mat_brick_back, col_bld, uv_tile_m=3.4)
        _place_instances(apt_proto, col_bld, f"bld_S_apt_{i}", (x_ctr, -15.2, 0.14), yaw_deg=180.0)
        _make_box(f"bld_S_back_{i}", (x_ctr, -16.5, 8.6), (apt_w + 1.0, 2.4, 17.0), mat_brick_back, col_bld, uv_tile_m=3.4)

    # Street-level shutters & wall AC units along North & South shopfronts.
    for x in (18.0, 32.0, 48.0, 62.0, 82.0):
        _place_instances(shutter_proto, col_props, f"shutter_N_{int(x)}", (x, 12.15, 0.14), yaw_deg=0.0)
        _place_instances(ac_proto, col_props, f"ac_N_{int(x)}", (x + 2.4, 12.15, 4.35), yaw_deg=0.0)
        _place_instances(ac_proto, col_props, f"ac_S_{int(x)}", (x + 1.8, -12.15, 4.65), yaw_deg=180.0)

    # ---- 4. Real Photogrammetry Trees (linked instances -> 1x BVH memory!) ----
    south_trees = [6.0, 28.0, 50.0, 72.0, 94.0, 116.0]
    north_trees = [18.0, 40.0, 62.0, 84.0, 106.0]
    for i, tx_pos in enumerate(south_trees):
        if i % 2 == 0:
            _place_instances(jac_proto, col_trees, f"tree_S_jac_{i}", (tx_pos, -8.35, 0.14), yaw_deg=i * 67.0, scale=0.92 + 0.08 * (i % 3))
        else:
            _place_instances(tsm_proto, col_trees, f"tree_S_sm_{i}", (tx_pos, -7.85, 0.14), yaw_deg=i * 53.0, scale=0.95 + 0.10 * (i % 2))
    for i, tx_pos in enumerate(north_trees):
        if i % 2 == 0:
            _place_instances(jac_proto, col_trees, f"tree_N_jac_{i}", (tx_pos, 8.35, 0.14), yaw_deg=i * 83.0 + 30.0, scale=0.95 + 0.08 * (i % 3))
        else:
            _place_instances(tsm_proto, col_trees, f"tree_N_sm_{i}", (tx_pos, 7.85, 0.14), yaw_deg=i * 41.0, scale=1.0 + 0.12 * (i % 2))

    # ---- 5. Streetlamps, Furniture, Manholes & Micro-Entropy ----
    for i, lx in enumerate(range(-4, 156, 22)):
        _place_instances(lamp_proto, col_props, f"lamp_S_{i}", (float(lx), -5.88, 0.14), yaw_deg=90.0)
        _place_instances(lamp_proto, col_props, f"lamp_N_{i}", (float(lx + 11), 5.88, 0.14), yaw_deg=-90.0)

    for i, mx in enumerate((16.0, 36.0, 58.0, 82.0, 108.0)):
        # Sink 6.8 cm tall manhole mesh so only the top ~1 cm iron lid sits flush on asphalt.
        _place_instances(mh_proto, col_props, f"manhole_S_{i}", (mx, -2.95, -0.056), yaw_deg=i * 35.0)
        _place_instances(mh_proto, col_props, f"manhole_N_{i}", (mx + 10.0, 2.95, -0.056), yaw_deg=i * 45.0)

    _place_instances(cart_proto, col_props, "coffee_S_hero", (36.8, -8.55, 0.14), yaw_deg=180.0)
    _place_instances(cart_proto, col_props, "coffee_N_1", (29.5, 9.65, 0.14), yaw_deg=0.0)
    _place_instances(cart_proto, col_props, "coffee_N_2", (56.5, 9.65, 0.14), yaw_deg=0.0)
    for sx, sy, syaw in ((33.5, -8.6, 180.0), (42.5, -8.6, 180.0), (24.5, 9.6, 0.0), (47.5, 9.6, 0.0), (61.5, 9.6, 0.0)):
        _place_instances(seat_proto, col_props, f"seating_{int(sx)}_{int(sy)}", (sx, sy, 0.14), yaw_deg=syaw)
    for px, py in ((31.2, -7.8), (39.8, -7.8), (52.5, -7.8), (22.5, 8.8), (44.0, 8.8), (64.5, 8.8)):
        proto = pbox1_proto if int(px) % 2 == 0 else pbox2_proto
        _place_instances(proto, col_props, f"planter_{int(px)}", (px, py, 0.14), yaw_deg=0.0)
    for tx_p, ty_p in ((34.6, -7.25), (54.0, -7.25), (27.0, 7.2), (59.5, 7.2)):
        _place_instances(trash_proto, col_props, f"trash_{int(tx_p)}", (tx_p, ty_p, 0.14), yaw_deg=90.0)
    for ux, uy, uyaw in ((21.5, -9.2, 180.0), (65.0, -9.2, 180.0), (77.0, 9.2, 0.0)):
        _place_instances(ubox_proto, col_props, f"ubox_{int(ux)}", (ux, uy, 0.14), yaw_deg=uyaw)
    for hx, hy in ((31.2, -6.55), (65.8, -6.55), (75.5, 6.55)):
        _place_instances(hyd_proto, col_props, f"hydrant_{int(hx)}", (hx, hy, 0.14), yaw_deg=0.0)
    for bx, by in ((66.5, -6.4), (75.4, -6.4), (66.5, 6.4), (75.4, 6.4)):
        _place_instances(bar_proto, col_props, f"barrier_{int(bx)}_{int(by)}", (bx, by, 0.14), yaw_deg=90.0)
    _place_instances(wfs_proto, col_props, "wet_sign_cafe", (35.8, -7.6, 0.14), yaw_deg=25.0)

    # ---- 6. Real OpenRobotics Fuel CC0 Vehicles (aligned to daxuerd_forma lanes) ----
    suv_proto = _import_fuel_vehicle("suv", 4.65, (0.28, 0.34, 0.42))
    hb_proto = _import_fuel_vehicle("hatchback", 4.20, (0.82, 0.84, 0.86))
    _hide_proto(suv_proto)
    _hide_proto(hb_proto)
    _place_instances(hb_proto, col_veh, "veh_ev0_hb", (12.0, -1.85, 0.0), yaw_deg=0.0)
    _place_instances(suv_proto, col_veh, "veh_ev1_suv", (54.0, -1.85, 0.0), yaw_deg=0.0)
    _place_instances(hb_proto, col_veh, "veh_ev2_hb", (42.0, 1.85, 0.0), yaw_deg=180.0)
    _place_instances(suv_proto, col_veh, "veh_ev3_suv", (82.0, 1.85, 0.0), yaw_deg=180.0)

    # ---- 7. Real Walking Person v3 Pedestrians ----
    if WALKING_PERSON_DIR.is_dir():
        ped_proto = _import_walking_person()
        _hide_proto(ped_proto)
        for i, (px, py, pz, pyaw) in enumerate((
            (33.8, 7.6, 0.14, 180.0),
            (46.5, -8.35, 0.14, -90.0),
            (51.8, 7.9, 0.14, 90.0),
            (71.0, -1.2, 0.0, 0.0),
        )):
            _place_instances(ped_proto, col_ped, f"ped_{i}", (px, py, pz), yaw_deg=pyaw)

    # ---- 8. Export Robot-Free Environment GLB (excluding 3.8M-tri tree instances for compact UE import) ----
    env_blend = WORK_DIR / "daxuerd_urban_city.blend"
    bpy.ops.wm.save_as_mainfile(filepath=str(env_blend))

    env_glb = WORK_DIR / "daxuerd_urban_env.glb"
    bpy.ops.object.select_all(action="DESELECT")
    for c in (col_ground, col_bld, col_props, col_veh, col_ped):
        for o in c.objects:
            o.select_set(True)
    t_glb = time.perf_counter()
    bpy.ops.export_scene.gltf(
        filepath=str(env_glb),
        export_format="GLB",
        use_selection=True,
        export_apply=False,
        export_texcoords=True,
        export_normals=True,
        export_materials="EXPORT",
    )
    print(f"EXPORTED GLB {env_glb}: {env_glb.stat().st_size / (1024*1024):.2f} MB in {time.perf_counter() - t_glb:.2f}s", flush=True)

    # ---- 9. Mount Exact High-Poly CAD Thunder V4 & Render 4 Cycles Views ----
    _mount_thunder_v4(col_robot, (30.0, -4.50))
    samples = int(os.environ.get("DAXUERD_CYCLES_SAMPLES", "48"))
    device = _setup_world_and_cycles(samples=samples)
    print(f"CYCLES DEVICE: {device}, samples={samples}", flush=True)

    views = [
        ("01_hero_corridor", (24.6, -5.05, 1.38), (38.5, -1.6, 1.65), 30.0),
        ("02_thunder_macro_street", (28.35, -6.10, 0.72), (30.15, -4.35, 0.42), 38.0),
        ("03_crosswalk_traffic", (36.5, -5.85, 1.72), (48.0, 1.2, 1.65), 32.0),
        ("04_aerial_urban_block", (11.0, -10.8, 9.2), (48.0, 1.0, 2.2), 28.0),
    ]
    out_paths = [_render_view(nm, pos, tgt, lens) for nm, pos, tgt, lens in views]
    showcase = RENDER_DIR / "daxuerd_urban_showcase_2x2.png"
    _compose_2x2(out_paths, showcase)

    report = {
        "device": device,
        "samples": samples,
        "total_wall_s": round(time.perf_counter() - t_start, 2),
        "env_blend": str(env_blend),
        "env_glb": str(env_glb),
        "env_glb_bytes": int(env_glb.stat().st_size),
        "renders": [str(p) for p in out_paths],
        "showcase": str(showcase),
    }
    (WORK_DIR / "blender_build_report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    build_city()
