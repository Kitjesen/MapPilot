"""Blender 4.5 LTS Cycles OptiX GPU path-tracing renderer for office_floor_3000m2 + ThunderV4.

Usage (inside Blender 4.5):
  blender --background --python render_cycles_office.py -- \
    --bundle <cycles_bundle.json> --mode stills --out-dir <dir> --samples 64
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import sys
import time
import xml.etree.ElementTree as ET
from typing import Any

import bmesh
import bpy
from mathutils import Euler, Matrix, Quaternion, Vector


def discover_r35_rig(explicit: pathlib.Path | None = None) -> pathlib.Path | None:
    """Locate thunder_r35_rig.blend via explicit arg, env var, local assets, or scratch cache."""
    if explicit is not None:
        return explicit if explicit.exists() else None
    env_rig = os.environ.get("LINGTU_R35_RIG", "").strip()
    if env_rig:
        p = pathlib.Path(env_rig)
        if p.exists():
            return p
    script_dir = pathlib.Path(__file__).resolve().parent
    candidates = [
        script_dir / "assets" / "thunder_r35_rig.blend",
        script_dir / "thunder_r35_rig.blend",
        script_dir.parents[3] / "artifacts" / "thunder_r35_rig.blend",
        pathlib.Path(
            r"C:\Users\99563\.gemini\antigravity\brain\194ddb42-d0f9-4cb0-aaf3-8405e9063590\scratch\thunder_r35_rig.blend"
        ),
    ]
    for cand in candidates:
        if cand.exists():
            return cand
    brain_root = pathlib.Path.home() / ".gemini" / "antigravity" / "brain"
    if brain_root.exists():
        matches = sorted(
            brain_root.glob("*/scratch/thunder_r35_rig.blend"),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        if matches:
            return matches[0]
    return None


def parse_args() -> argparse.Namespace:
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    parser = argparse.ArgumentParser(description="Cycles OptiX GPU renderer for office_floor_3000m2.")
    parser.add_argument("--bundle", type=pathlib.Path, required=True)
    parser.add_argument("--mode", choices=["stills", "video"], default="stills")
    parser.add_argument("--out-dir", type=pathlib.Path, required=True)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--samples", type=int, default=64)
    parser.add_argument("--start-frame", type=int, default=0)
    parser.add_argument("--end-frame", type=int, default=-1)
    parser.add_argument("--shot-filter", type=str, default="")
    parser.add_argument(
        "--r35-rig",
        type=pathlib.Path,
        default=None,
        help="Optional path to thunder_r35_rig.blend (auto-discovered if omitted; falls back to STLs).",
    )
    parser.add_argument("--save-blend", type=pathlib.Path, default=None)
    return parser.parse_args(argv)


def parse_floats(val: str | None, default: list[float]) -> list[float]:
    if not val:
        return list(default)
    return [float(x) for x in val.strip().split()]


def mujoco_euler_to_quat(rx: float, ry: float, rz: float) -> Quaternion:
    """Convert MuJoCo default intrinsic XYZ euler (radians) to Blender Quaternion."""
    mat = (
        Matrix.Rotation(rx, 4, "X")
        @ Matrix.Rotation(ry, 4, "Y")
        @ Matrix.Rotation(rz, 4, "Z")
    )
    return mat.to_quaternion()


def clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def configure_cycles(
    scene: bpy.types.Scene,
    width: int,
    height: int,
    samples: int,
    motion_blur: bool = False,
) -> None:
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    device_type = "OPTIX"
    try:
        prefs.compute_device_type = "OPTIX"
        prefs.get_devices()
        optix_gpus = [d for d in prefs.devices if d.type == "OPTIX"]
        if optix_gpus:
            for d in prefs.devices:
                d.use = d.type == "OPTIX"
        else:
            device_type = "CUDA"
            prefs.compute_device_type = "CUDA"
            prefs.get_devices()
            for d in prefs.devices:
                d.use = d.type == "CUDA"
    except Exception as exc:
        print(f"[WARN] GPU init fallback: {exc}")
        device_type = "CPU"

    scene.cycles.device = "GPU" if device_type in ("OPTIX", "CUDA") else "CPU"
    scene.render.use_persistent_data = True
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.018 if samples >= 48 else 0.025
    scene.cycles.adaptive_min_samples = max(8, samples // 4)
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
    scene.cycles.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    scene.cycles.denoising_prefilter = "ACCURATE"
    if hasattr(scene.cycles, "denoising_use_gpu"):
        scene.cycles.denoising_use_gpu = True

    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 4
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 6
    scene.cycles.transparent_max_bounces = 10
    scene.cycles.volume_bounces = 0
    scene.cycles.caustics_reflective = False
    scene.cycles.caustics_refractive = False
    scene.cycles.sample_clamp_direct = 14.0
    scene.cycles.sample_clamp_indirect = 7.0
    if hasattr(scene.cycles, "use_guiding"):
        scene.cycles.use_guiding = False

    scene.render.resolution_x = width
    scene.render.resolution_y = height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.compression = 15
    scene.render.use_motion_blur = motion_blur
    scene.render.motion_blur_shutter = 0.5

    # AgX Filmic color management
    scene.view_settings.view_transform = "AgX"
    for look_name in ("AgX - Medium High Contrast", "AgX - Base Contrast", "None"):
        try:
            scene.view_settings.look = look_name
            break
        except Exception:
            continue
    scene.view_settings.exposure = 0.42
    scene.view_settings.gamma = 1.0

    # Subtle cinema optical finishing: restrained Fog Glow, hairline lens CA/distortion, and soft edge vignette
    scene.use_nodes = True
    nt = scene.node_tree
    nt.nodes.clear()
    rl = nt.nodes.new("CompositorNodeRLayers")
    glare = nt.nodes.new("CompositorNodeGlare")
    glare.glare_type = "FOG_GLOW"
    glare.quality = "HIGH"
    if "Threshold" in glare.inputs:
        glare.inputs["Threshold"].default_value = 1.55
    else:
        glare.threshold = 1.55
    if "Strength" in glare.inputs:
        glare.inputs["Strength"].default_value = 0.14
    elif hasattr(glare, "mix"):
        glare.mix = -0.84
    if "Size" in glare.inputs:
        glare.inputs["Size"].default_value = 7
    elif hasattr(glare, "size"):
        glare.size = 7

    lens = nt.nodes.new("CompositorNodeLensdist")
    lens.inputs["Fit"].default_value = True
    lens.inputs["Distortion"].default_value = -0.004
    lens.inputs["Dispersion"].default_value = 0.0018

    mask = nt.nodes.new("CompositorNodeEllipseMask")
    mask.inputs["Size"].default_value = (1.18, 1.12)
    blur = nt.nodes.new("CompositorNodeBlur")
    blur.filter_type = "GAUSS"
    blur.inputs["Size"].default_value = (240.0, 240.0)
    mrange = nt.nodes.new("CompositorNodeMapRange")
    mrange.use_clamp = True
    mrange.inputs["From Min"].default_value = 0.0
    mrange.inputs["From Max"].default_value = 1.0
    mrange.inputs["To Min"].default_value = 0.85
    mrange.inputs["To Max"].default_value = 1.0

    vig = nt.nodes.new("CompositorNodeMixRGB")
    vig.blend_type = "MULTIPLY"
    vig.inputs["Fac"].default_value = 1.0

    comp = nt.nodes.new("CompositorNodeComposite")
    nt.links.new(rl.outputs["Image"], glare.inputs["Image"])
    nt.links.new(glare.outputs["Image"], lens.inputs["Image"])
    nt.links.new(mask.outputs["Mask"], blur.inputs["Image"])
    nt.links.new(blur.outputs["Image"], mrange.inputs["Value"])
    nt.links.new(lens.outputs["Image"], vig.inputs[1])
    nt.links.new(mrange.outputs["Value"], vig.inputs[2])
    nt.links.new(vig.outputs["Image"], comp.inputs["Image"])
    print(
        f"[Cycles] device={scene.cycles.device} ({device_type}) {width}x{height} @ {samples} spp "
        f"(AgX, mb={motion_blur})"
    )


def build_nishita_world(scene: bpy.types.Scene) -> None:
    """Create physical Nishita golden-afternoon sun sky streaming through 18F curtain walls."""
    world = bpy.data.worlds.new("Office_Nishita_World")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()

    sky = nt.nodes.new("ShaderNodeTexSky")
    sky.sky_type = "NISHITA"
    sky.sun_disc = True
    sky.sun_size = math.radians(1.1)
    sky.sun_intensity = 1.24
    sky.sun_elevation = math.radians(18.5)
    # South-Southeast afternoon sun: streams diagonally through South AND East curtain walls!
    sky.sun_rotation = math.radians(142.0)
    sky.altitude = 65.0
    sky.air_density = 1.0
    sky.dust_density = 0.58
    sky.ozone_density = 2.25

    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs["Strength"].default_value = 0.40

    out = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(sky.outputs["Color"], bg.inputs["Color"])
    nt.links.new(bg.outputs["Background"], out.inputs["Surface"])


def make_unit_box_mesh() -> bpy.types.Mesh:
    """Create a [-1, +1]^3 cube mesh with right-side-up [0,1] face UVs on all 6 faces."""
    mesh = bpy.data.meshes.new("UnitBox_MJ")
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2.0)
    uv_layer = bm.loops.layers.uv.new("UVMap")
    for face in bm.faces:
        n = face.normal
        for loop in face.loops:
            x, y, z = loop.vert.co
            if abs(n.z) > 0.5:
                u = (x + 1.0) * 0.5
                v = (y + 1.0) * 0.5 if n.z > 0 else (-y + 1.0) * 0.5
            elif abs(n.y) > 0.5:
                # Match MuJoCo mjr_box UV mapping: both +Y and -Y map u along +X
                u = (x + 1.0) * 0.5
                v = (z + 1.0) * 0.5
            else:
                u = (y + 1.0) * 0.5 if n.x > 0 else (-y + 1.0) * 0.5
                v = (z + 1.0) * 0.5
            loop[uv_layer].uv = (u, v)
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def make_unit_cyl_mesh(segments: int = 24) -> bpy.types.Mesh:
    """Create a unit cylinder (radius=1, z in [-1, +1]) with smooth sides & flat caps."""
    mesh = bpy.data.meshes.new("UnitCyl_MJ")
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=segments,
        radius1=1.0,
        radius2=1.0,
        depth=2.0,
    )
    uv_layer = bm.loops.layers.uv.new("UVMap")
    for face in bm.faces:
        is_side = abs(face.normal.z) < 0.5
        face.smooth = is_side
        for loop in face.loops:
            x, y, z = loop.vert.co
            if is_side:
                u = (math.atan2(y, x) / (2.0 * math.pi)) + 0.5
                v = (z + 1.0) * 0.5
            else:
                u = (x + 1.0) * 0.5
                v = (y + 1.0) * 0.5
            loop[uv_layer].uv = (u, v)
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def make_unit_capsule_mesh(radius: float, half_len: float, segments: int = 16) -> bpy.types.Mesh:
    mesh = bpy.data.meshes.new("Capsule_MJ")
    bm = bmesh.new()
    bmesh.ops.create_cone(
        bm,
        cap_ends=True,
        cap_tris=False,
        segments=segments,
        radius1=radius,
        radius2=radius,
        depth=max(2.0 * half_len, 1e-4),
    )
    for f in bm.faces:
        f.smooth = True
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def build_skyline_backdrop(world_dir: pathlib.Path, col: bpy.types.Collection) -> None:
    """Build real 3D 18F CBD architectural glass skyscraper towers outside all 4 facades (never blocks sun!)."""
    import random

    rng = random.Random(20261217)

    # Architectural curtain-wall glass tower shader with horizontal floor spandrels & realistic sky/sun reflections
    def make_tower_mat(name: str, glass_col: tuple[float, float, float], spandrel_col: tuple[float, float, float], rough: float, met: float) -> bpy.types.Material:
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        geom = nt.nodes.new("ShaderNodeNewGeometry")
        sep = nt.nodes.new("ShaderNodeSeparateXYZ")
        nt.links.new(geom.outputs["Position"], sep.inputs["Vector"])

        # Architectural curtain-wall glass grid (subtle vertical mullions + horizontal floor slabs, zero zebra stripes!)
        wave_z = nt.nodes.new("ShaderNodeTexWave")
        wave_z.wave_type = "BANDS"
        wave_z.bands_direction = "Z"
        wave_z.inputs["Scale"].default_value = 0.24
        nt.links.new(geom.outputs["Position"], wave_z.inputs["Vector"])

        band_z = nt.nodes.new("ShaderNodeMapRange")
        band_z.clamp = True
        band_z.inputs["From Min"].default_value = 0.78
        band_z.inputs["From Max"].default_value = 0.86
        band_z.inputs["To Min"].default_value = 0.0
        band_z.inputs["To Max"].default_value = 1.0
        nt.links.new(wave_z.outputs["Fac"], band_z.inputs["Value"])

        wave_x = nt.nodes.new("ShaderNodeTexWave")
        wave_x.wave_type = "BANDS"
        wave_x.bands_direction = "DIAGONAL"
        wave_x.inputs["Scale"].default_value = 0.35
        nt.links.new(geom.outputs["Position"], wave_x.inputs["Vector"])

        band_x = nt.nodes.new("ShaderNodeMapRange")
        band_x.clamp = True
        band_x.inputs["From Min"].default_value = 0.88
        band_x.inputs["From Max"].default_value = 0.94
        band_x.inputs["To Min"].default_value = 0.0
        band_x.inputs["To Max"].default_value = 0.8
        nt.links.new(wave_x.outputs["Fac"], band_x.inputs["Value"])

        band = nt.nodes.new("ShaderNodeMath")
        band.operation = "MAXIMUM"
        nt.links.new(band_z.outputs["Result"], band.inputs[0])
        nt.links.new(band_x.outputs["Result"], band.inputs[1])

        col_mix = nt.nodes.new("ShaderNodeMix")
        col_mix.data_type = "RGBA"
        col_mix.inputs["A"].default_value = (*glass_col, 1.0)
        col_mix.inputs["B"].default_value = (*spandrel_col, 1.0)
        nt.links.new(band.outputs["Value"], col_mix.inputs["Factor"])
        nt.links.new(col_mix.outputs["Result"], bsdf.inputs["Base Color"])

        r_mix = nt.nodes.new("ShaderNodeMapRange")
        r_mix.clamp = True
        r_mix.inputs["From Min"].default_value = 0.0
        r_mix.inputs["From Max"].default_value = 1.0
        r_mix.inputs["To Min"].default_value = rough
        r_mix.inputs["To Max"].default_value = 0.52
        nt.links.new(band.outputs["Value"], r_mix.inputs["Value"])
        nt.links.new(r_mix.outputs["Result"], bsdf.inputs["Roughness"])

        bsdf.inputs["Metallic"].default_value = met
        bsdf.inputs["Coat Weight"].default_value = 0.72
        bsdf.inputs["Coat Roughness"].default_value = 0.04
        return mat

    tower_mats = [
        make_tower_mat("CBD_GlassBlue", (0.10, 0.18, 0.28), (0.20, 0.25, 0.30), 0.06, 0.58),
        make_tower_mat("CBD_GlassSilver", (0.22, 0.27, 0.33), (0.36, 0.39, 0.43), 0.08, 0.68),
        make_tower_mat("CBD_WarmStone", (0.42, 0.38, 0.34), (0.18, 0.22, 0.28), 0.28, 0.16),
        make_tower_mat("CBD_DarkSteel", (0.07, 0.10, 0.14), (0.17, 0.20, 0.25), 0.09, 0.65),
    ]

    unit_tower = make_unit_box_mesh()
    unit_tower.materials.append(tower_mats[0])

    # Place 44 realistic spaced 3D high-rise towers 75..165m away so crisp azure sky breaks between towers!
    tower_specs: list[tuple[float, float, float, float, float, int]] = []
    for x in range(-35, 110, 24):
        dist = rng.uniform(76.0, 128.0)
        w = rng.uniform(13.0, 20.0)
        d = rng.uniform(12.0, 18.0)
        top_z = rng.uniform(4.0, 38.0)
        tower_specs.append((x + rng.uniform(-4.0, 4.0), -dist, w, d, top_z, rng.randrange(len(tower_mats))))
    for x in range(-45, 120, 32):
        dist = rng.uniform(135.0, 175.0)
        tower_specs.append((x + rng.uniform(-5.0, 5.0), -dist, rng.uniform(16.0, 24.0), rng.uniform(14.0, 20.0), rng.uniform(14.0, 56.0), rng.randrange(len(tower_mats))))
    for y in range(-30, 88, 22):
        dist = rng.uniform(76.0, 128.0)
        w = rng.uniform(13.0, 20.0)
        d = rng.uniform(12.0, 19.0)
        top_z = rng.uniform(5.0, 36.0)
        tower_specs.append((60.0 + dist, y + rng.uniform(-4.0, 4.0), w, d, top_z, rng.randrange(len(tower_mats))))
    for y in range(-40, 96, 32):
        dist = rng.uniform(138.0, 178.0)
        tower_specs.append((60.0 + dist, y + rng.uniform(-5.0, 5.0), rng.uniform(16.0, 24.0), rng.uniform(14.0, 22.0), rng.uniform(16.0, 58.0), rng.randrange(len(tower_mats))))
    for x in range(-25, 95, 24):
        dist = rng.uniform(78.0, 140.0)
        tower_specs.append((x, 50.0 + dist, rng.uniform(13.0, 20.0), rng.uniform(13.0, 18.0), rng.uniform(6.0, 42.0), rng.randrange(len(tower_mats))))
    for y in range(-20, 75, 24):
        dist = rng.uniform(78.0, 138.0)
        tower_specs.append((-dist, y, rng.uniform(13.0, 20.0), rng.uniform(13.0, 18.0), rng.uniform(6.0, 42.0), rng.randrange(len(tower_mats))))

    z_base = -58.0
    for idx, (tx, ty, tw, td, top_z, midx) in enumerate(tower_specs):
        h = top_z - z_base
        obj = bpy.data.objects.new(f"CBD_Tower_{idx:02d}", unit_tower)
        obj.location = (tx, ty, z_base + 0.5 * h)
        obj.scale = (0.5 * tw, 0.5 * td, 0.5 * h)
        obj.visible_shadow = False
        obj.visible_diffuse = False
        obj.visible_camera = True
        obj.visible_glossy = True
        obj.visible_transmission = True
        col.objects.link(obj)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = tower_mats[midx]

        # Stepped architectural crown / penthouse setback on taller towers
        if top_z > 24.0:
            crown_h = rng.uniform(3.5, 9.0)
            cobj = bpy.data.objects.new(f"CBD_Crown_{idx:02d}", unit_tower)
            cobj.location = (tx, ty, top_z + 0.5 * crown_h)
            cobj.scale = (0.34 * tw, 0.34 * td, 0.5 * crown_h)
            cobj.visible_shadow = False
            cobj.visible_diffuse = False
            cobj.visible_camera = True
            cobj.visible_glossy = True
            cobj.visible_transmission = True
            col.objects.link(cobj)
            cobj.material_slots[0].link = "OBJECT"
            cobj.material_slots[0].material = tower_mats[(midx + 1) % len(tower_mats)]

    # Distant ground urban plane far below at z=-58m so looking slightly downward never reveals an empty void
    gmat = bpy.data.materials.new("CBD_UrbanGround")
    gmat.use_nodes = True
    gmat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.14, 0.16, 0.19, 1.0)
    gmat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.85
    gobj = bpy.data.objects.new("CBD_UrbanGround", unit_tower)
    gobj.location = (30.0, 25.0, -58.5)
    gobj.scale = (260.0, 260.0, 0.5)
    gobj.visible_shadow = False
    gobj.visible_diffuse = False
    col.objects.link(gobj)
    gobj.material_slots[0].link = "OBJECT"
    gobj.material_slots[0].material = gmat


class MaterialLibrary:
    """Convert MuJoCo XML materials & 3-layer PBR maps into physically based Cycles BSDF graphs."""

    # Non-emitter architectural surfaces whose fake MuJoCo ambient emission MUST be zeroed in Cycles
    NO_FAKE_EMISSION = {
        "wall_plaster",
        "wall_exterior",
        "ceiling_acoustic_mat",
        "cafe_subway_tile_mat",
        "agile_whiteboard_mat",
        "agile_whiteboard_flip_mat",
        "roller_blind_mat",
        "wayfinding_mat",
    }

    # True light emitters with calibrated physical emission strength (AgX linear)
    TRUE_EMITTERS = {
        "led_daylight": 8.5,
        "led_warm_bright": 10.0,
        "led_warm": 6.5,
        "pendant_opal_glow": 7.5,
        "led_cyan": 5.0,
        "led_status_green": 3.8,
        "led_status_amber": 3.4,
        "exit_sign_mat": 4.2,
        "exit_sign_flip_mat": 4.2,
        "dock_green": 2.4,
        "dcim_wall_mat": 2.2,
        "world_clocks_mat": 2.0,
        "tablet_horizon_mat": 2.0,
        "tablet_nova_mat": 2.0,
        "tablet_studio_mat": 2.0,
        "cafe_menu_mat": 1.3,
        "lobby_dir_mat": 1.7,
        "ide_code_mat": 1.8,
        "ide_cad_mat": 1.8,
        "noc_map_mat": 2.0,
        "noc_cloud3d_mat": 2.0,
        "noc_cameras_mat": 1.9,
        "noc_fleet_kpi_mat": 2.0,
        "noc_alerts_mat": 2.0,
        "noc_power_heat_mat": 2.0,
    }

    def __init__(self, xml_root: ET.Element, world_dir: pathlib.Path) -> None:
        self.world_dir = world_dir
        self.textures: dict[str, pathlib.Path] = {}
        self.mat_defs: dict[str, dict[str, Any]] = {}
        self.cache: dict[tuple[str, bool], bpy.types.Material] = {}
        self.image_cache: dict[tuple[str, str], bpy.types.Image] = {}

        asset = xml_root.find("asset")
        for tx in asset.findall("texture"):
            f = tx.attrib.get("file")
            if f:
                p = (world_dir / f).resolve()
                if p.exists():
                    self.textures[tx.attrib["name"]] = p

        for m in asset.findall("material"):
            name = m.attrib["name"]
            layers: dict[str, str] = {}
            if "texture" in m.attrib:
                layers["rgb"] = m.attrib["texture"]
            for ly in m.findall("layer"):
                role = ly.attrib.get("role", "rgb")
                layers[role] = ly.attrib["texture"]
            self.mat_defs[name] = {
                "name": name,
                "rgba": parse_floats(m.attrib.get("rgba"), [0.8, 0.8, 0.8, 1.0]),
                "roughness": float(m.attrib.get("roughness", "0.5")),
                "metallic": float(m.attrib.get("metallic", "0.0")),
                "reflectance": float(m.attrib.get("reflectance", "0.0")),
                "emission": float(m.attrib.get("emission", "0.0")),
                "texrepeat": parse_floats(m.attrib.get("texrepeat"), [1.0, 1.0]),
                "texuniform": m.attrib.get("texuniform", "false").lower() == "true",
                "layers": layers,
            }

    def load_image(self, tex_name: str, colorspace: str) -> bpy.types.Image | None:
        path = self.textures.get(tex_name)
        if not path:
            return None
        key = (str(path), colorspace)
        if key in self.image_cache:
            return self.image_cache[key]
        img = bpy.data.images.load(str(path), check_existing=False)
        try:
            img.colorspace_settings.name = colorspace
        except Exception:
            pass
        self.image_cache[key] = img
        return img

    def get(self, mat_name: str, is_mesh: bool = False) -> bpy.types.Material:
        key = (mat_name, is_mesh)
        if key in self.cache:
            return self.cache[key]

        md = self.mat_defs.get(mat_name)
        if md is None and mat_name != "glass_vitrine":
            mat = bpy.data.materials.new(mat_name)
            mat.use_nodes = True
            self.cache[key] = mat
            return mat

        full_name = f"{mat_name}__mesh" if is_mesh else mat_name
        mat = bpy.data.materials.new(full_name)
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")

        rgba = md["rgba"] if md is not None else [1.0, 1.0, 1.0, 0.25]
        alpha = rgba[3]

        # 1. Architectural glass (window panes, frameless interior walls, & low-iron museum display vitrines)
        if mat_name in ("window_sky", "glass_wall", "glass_clear", "glass_tint", "glass_vitrine") or "glass" in mat_name:
            lp = nt.nodes.new("ShaderNodeLightPath")
            transp_shadow = nt.nodes.new("ShaderNodeBsdfTransparent")
            transp_shadow.inputs["Color"].default_value = (0.98, 0.99, 1.0, 1.0)

            transp_view = nt.nodes.new("ShaderNodeBsdfTransparent")
            if mat_name == "window_sky":
                transp_view.inputs["Color"].default_value = (0.95, 0.98, 1.0, 1.0)
                fresnel_blend = 0.09
            elif mat_name == "glass_vitrine":
                transp_view.inputs["Color"].default_value = (0.96, 0.99, 1.0, 1.0)
                fresnel_blend = 0.05
            elif mat_name == "glass_frosted":
                transp_view.inputs["Color"].default_value = (0.82, 0.87, 0.90, 1.0)
                fresnel_blend = 0.14
            else:
                transp_view.inputs["Color"].default_value = (0.90, 0.96, 0.98, 1.0)
                fresnel_blend = 0.11

            glossy = nt.nodes.new("ShaderNodeBsdfGlossy")
            glossy.inputs["Color"].default_value = (0.96, 0.98, 1.0, 1.0)
            glossy.inputs["Roughness"].default_value = 0.28 if mat_name == "glass_frosted" else 0.02

            lw = nt.nodes.new("ShaderNodeLayerWeight")
            lw.inputs["Blend"].default_value = fresnel_blend

            mix_glass = nt.nodes.new("ShaderNodeMixShader")
            nt.links.new(lw.outputs["Fresnel"], mix_glass.inputs["Fac"])
            nt.links.new(transp_view.outputs["BSDF"], mix_glass.inputs[1])
            nt.links.new(glossy.outputs["BSDF"], mix_glass.inputs[2])

            mix_shadow = nt.nodes.new("ShaderNodeMixShader")
            nt.links.new(lp.outputs["Is Shadow Ray"], mix_shadow.inputs["Fac"])
            nt.links.new(mix_glass.outputs["Shader"], mix_shadow.inputs[1])
            nt.links.new(transp_shadow.outputs["BSDF"], mix_shadow.inputs[2])
            nt.links.new(mix_shadow.outputs["Shader"], out.inputs["Surface"])

            self.cache[key] = mat
            return mat

        # 1b. Designer frosted opal milk-glass pendant globes (warm glowing core -> creamy rim, never blown-out white)
        if mat_name == "pendant_opal_glow":
            lw = nt.nodes.new("ShaderNodeLayerWeight")
            lw.inputs["Blend"].default_value = 0.38
            col_mix = nt.nodes.new("ShaderNodeMix")
            col_mix.data_type = "RGBA"
            col_mix.inputs["A"].default_value = (1.0, 0.87, 0.66, 1.0)
            col_mix.inputs["B"].default_value = (0.88, 0.78, 0.64, 1.0)
            nt.links.new(lw.outputs["Facing"], col_mix.inputs["Factor"])

            str_map = nt.nodes.new("ShaderNodeMapRange")
            str_map.clamp = True
            str_map.inputs["From Min"].default_value = 0.0
            str_map.inputs["From Max"].default_value = 1.0
            str_map.inputs["To Min"].default_value = 1.65
            str_map.inputs["To Max"].default_value = 0.55
            nt.links.new(lw.outputs["Facing"], str_map.inputs["Value"])

            bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
            bsdf.inputs["Base Color"].default_value = (0.95, 0.90, 0.82, 1.0)
            bsdf.inputs["Roughness"].default_value = 0.24
            bsdf.inputs["Coat Weight"].default_value = 0.60
            bsdf.inputs["Coat Roughness"].default_value = 0.09
            nt.links.new(col_mix.outputs["Result"], bsdf.inputs["Emission Color"])
            nt.links.new(str_map.outputs["Result"], bsdf.inputs["Emission Strength"])
            nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])
            self.cache[key] = mat
            return mat

        # 2. Translucent woven solar roller blinds (filters sunlight softly!)
        if mat_name == "roller_blind_mat":
            lp = nt.nodes.new("ShaderNodeLightPath")
            bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
            bsdf.inputs["Base Color"].default_value = (0.76, 0.75, 0.72, 1.0)
            bsdf.inputs["Roughness"].default_value = 0.88
            transl = nt.nodes.new("ShaderNodeBsdfTranslucent")
            transl.inputs["Color"].default_value = (0.88, 0.85, 0.78, 1.0)
            mix_fab = nt.nodes.new("ShaderNodeMixShader")
            mix_fab.inputs["Fac"].default_value = 0.42
            nt.links.new(bsdf.outputs["BSDF"], mix_fab.inputs[1])
            nt.links.new(transl.outputs["BSDF"], mix_fab.inputs[2])

            transp_sh = nt.nodes.new("ShaderNodeBsdfTransparent")
            transp_sh.inputs["Color"].default_value = (0.62, 0.60, 0.56, 1.0)
            mix_sh = nt.nodes.new("ShaderNodeMixShader")
            nt.links.new(lp.outputs["Is Shadow Ray"], mix_sh.inputs["Fac"])
            nt.links.new(mix_fab.outputs["Shader"], mix_sh.inputs[1])
            nt.links.new(transp_sh.outputs["BSDF"], mix_sh.inputs[2])
            nt.links.new(mix_sh.outputs["Shader"], out.inputs["Surface"])
            self.cache[key] = mat
            return mat

        # 3. Standard & 3-layer PBR Principled BSDF materials
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

        # Coordinate vector setup:
        # - Mesh .obj assets -> UV
        # - Primitives with texuniform="true" -> World Position meters + BOX projection (zero scale stretch!)
        # - Primitives with texuniform="false" (screens/signs/art) -> Face UV [0,1]
        use_world_box = (not is_mesh) and md["texuniform"]
        mapping = nt.nodes.new("ShaderNodeMapping")
        if use_world_box:
            geom = nt.nodes.new("ShaderNodeNewGeometry")
            ru, rv = md["texrepeat"][0], md["texrepeat"][1]
            # MuJoCo texrepeat is tiles-per-meter; scale cleanly for crisp real-world tile size
            mapping.inputs["Scale"].default_value = (ru, rv, ru)
            nt.links.new(geom.outputs["Position"], mapping.inputs["Vector"])
        else:
            tc = nt.nodes.new("ShaderNodeTexCoord")
            if is_mesh:
                mapping.inputs["Scale"].default_value = (1.0, 1.0, 1.0)
            else:
                ru, rv = md["texrepeat"][0], md["texrepeat"][1]
                mapping.inputs["Scale"].default_value = (ru, rv, 1.0)
            nt.links.new(tc.outputs["UV"], mapping.inputs["Vector"])

        layers = md["layers"]

        # Base color + RGB texture + tint (with crisp Cycles overrides for IDE screens & R35 showroom signage)
        tint_col = (rgba[0], rgba[1], rgba[2], 1.0)
        color_socket = None
        if "rgb" in layers:
            img_rgb = None
            orig_tex = self.textures.get(layers["rgb"])
            if orig_tex is not None:
                override_map = {
                    "ide_code.png": self.world_dir / "textures" / "cycles_ide_code.png",
                    "showroom_wall.png": self.world_dir / "textures" / "cycles_showroom_wall.png",
                }
                ov_path = override_map.get(orig_tex.name)
                if ov_path is not None and ov_path.exists():
                    img_rgb = bpy.data.images.load(str(ov_path), check_existing=True)
                    img_rgb.colorspace_settings.name = "sRGB"
            if img_rgb is None:
                img_rgb = self.load_image(layers["rgb"], "sRGB")
            if img_rgb is not None:
                tn = nt.nodes.new("ShaderNodeTexImage")
                tn.image = img_rgb
                if use_world_box:
                    tn.projection = "BOX"
                    tn.projection_blend = 0.06
                nt.links.new(mapping.outputs["Vector"], tn.inputs["Vector"])
                if max(abs(rgba[0] - 1.0), abs(rgba[1] - 1.0), abs(rgba[2] - 1.0)) > 0.02:
                    mul = nt.nodes.new("ShaderNodeMix")
                    mul.data_type = "RGBA"
                    mul.blend_type = "MULTIPLY"
                    mul.inputs["Factor"].default_value = 1.0
                    mul.inputs["B"].default_value = tint_col
                    nt.links.new(tn.outputs["Color"], mul.inputs["A"])
                    color_socket = mul.outputs["Result"]
                else:
                    color_socket = tn.outputs["Color"]

        # ORM map (R=AO, G=Roughness, B=Metallic)
        has_orm = False
        if "orm" in layers:
            img_orm = self.load_image(layers["orm"], "Non-Color")
            if img_orm is not None:
                has_orm = True
                tn_orm = nt.nodes.new("ShaderNodeTexImage")
                tn_orm.image = img_orm
                if use_world_box:
                    tn_orm.projection = "BOX"
                    tn_orm.projection_blend = 0.06
                nt.links.new(mapping.outputs["Vector"], tn_orm.inputs["Vector"])
                sep = nt.nodes.new("ShaderNodeSeparateColor")
                nt.links.new(tn_orm.outputs["Color"], sep.inputs["Color"])

                # Multiply AO gently into base color
                if color_socket is not None:
                    ao_mul = nt.nodes.new("ShaderNodeMix")
                    ao_mul.data_type = "RGBA"
                    ao_mul.blend_type = "MULTIPLY"
                    ao_mul.inputs["Factor"].default_value = 0.42
                    nt.links.new(color_socket, ao_mul.inputs["A"])
                    nt.links.new(sep.outputs["Red"], ao_mul.inputs["B"])
                    color_socket = ao_mul.outputs["Result"]

                # Calibrate roughness map around XML architectural finish
                mr = nt.nodes.new("ShaderNodeMapRange")
                target_r = md["roughness"]
                mr.inputs["From Min"].default_value = 0.0
                mr.inputs["From Max"].default_value = 1.0
                mr.inputs["To Min"].default_value = max(0.06, target_r * 0.55)
                mr.inputs["To Max"].default_value = min(0.95, max(target_r * 1.25, target_r + 0.12))
                nt.links.new(sep.outputs["Green"], mr.inputs["Value"])
                nt.links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])

                if md["metallic"] > 0.05:
                    nt.links.new(sep.outputs["Blue"], bsdf.inputs["Metallic"])
                else:
                    bsdf.inputs["Metallic"].default_value = md["metallic"]

        if color_socket is not None:
            nt.links.new(color_socket, bsdf.inputs["Base Color"])
        else:
            bsdf.inputs["Base Color"].default_value = tint_col

        if not has_orm:
            # Architectural surface polish calibration with procedural micro-roughness breakup!
            r_val = md["roughness"]
            if mat_name in ("floor_stone", "floor_corridor", "floor_concrete", "marble_white"):
                r_val = min(r_val, 0.22)
                bsdf.inputs["Coat Weight"].default_value = 0.38
                bsdf.inputs["Coat Roughness"].default_value = 0.09
            elif mat_name in ("floor_oak", "floor_exec_walnut", "walnut_wood", "oak_wood"):
                r_val = min(r_val, 0.36)
                bsdf.inputs["Coat Weight"].default_value = 0.20
                bsdf.inputs["Coat Roughness"].default_value = 0.16
            elif mat_name == "cafe_subway_tile_mat":
                r_val = 0.14
                bsdf.inputs["Coat Weight"].default_value = 0.55
                bsdf.inputs["Coat Roughness"].default_value = 0.06
            base_r = max(0.04, min(0.96, r_val))
            if (not is_mesh) and mat_name.startswith("floor_"):
                g_pos = nt.nodes.new("ShaderNodeNewGeometry")
                noise = nt.nodes.new("ShaderNodeTexNoise")
                noise.inputs["Scale"].default_value = 0.85
                noise.inputs["Detail"].default_value = 5.0
                noise.inputs["Roughness"].default_value = 0.62
                nt.links.new(g_pos.outputs["Position"], noise.inputs["Vector"])
                mr_r = nt.nodes.new("ShaderNodeMapRange")
                mr_r.clamp = True
                mr_r.inputs["From Min"].default_value = 0.25
                mr_r.inputs["From Max"].default_value = 0.78
                mr_r.inputs["To Min"].default_value = max(0.05, base_r - 0.05)
                mr_r.inputs["To Max"].default_value = min(0.55, base_r + 0.09)
                nt.links.new(noise.outputs["Fac"], mr_r.inputs["Value"])
                nt.links.new(mr_r.outputs["Result"], bsdf.inputs["Roughness"])
            else:
                bsdf.inputs["Roughness"].default_value = base_r
            bsdf.inputs["Metallic"].default_value = md["metallic"]

        # Normal map + V-Ray style architectural Bevel micro-catchlights on sharp edges
        bevel_mats = {
            "marble_white", "walnut_wood", "oak_wood", "mullion_dark",
            "metal_steel", "wall_plaster", "wall_exterior", "floor_stone", "floor_corridor", "rack_black",
        }
        use_bevel = (not is_mesh) and (mat_name in bevel_mats)
        bevel_node = None
        if use_bevel:
            bevel_node = nt.nodes.new("ShaderNodeBevel")
            bevel_node.samples = 4
            bevel_node.inputs["Radius"].default_value = 0.0055 if mat_name == "rack_black" else 0.0045

        # Subtle micro-relief bump for matte drywall orange-peel & powder-coated rack steel
        micro_bump = None
        if (not is_mesh) and mat_name in ("wall_plaster", "wall_exterior", "rack_black"):
            gp = nt.nodes.new("ShaderNodeNewGeometry")
            ns = nt.nodes.new("ShaderNodeTexNoise")
            ns.inputs["Scale"].default_value = 185.0 if mat_name == "rack_black" else 74.0
            ns.inputs["Detail"].default_value = 5.0 if mat_name == "rack_black" else 4.0
            ns.inputs["Roughness"].default_value = 0.62
            nt.links.new(gp.outputs["Position"], ns.inputs["Vector"])
            micro_bump = nt.nodes.new("ShaderNodeBump")
            micro_bump.inputs["Strength"].default_value = 0.065 if mat_name == "rack_black" else 0.05
            micro_bump.inputs["Distance"].default_value = 0.0012 if mat_name == "rack_black" else 0.002
            nt.links.new(ns.outputs["Fac"], micro_bump.inputs["Height"])
            if mat_name == "rack_black":
                bsdf.inputs["Metallic"].default_value = 0.38
                mr_rk = nt.nodes.new("ShaderNodeMapRange")
                mr_rk.clamp = True
                mr_rk.inputs["From Min"].default_value = 0.25
                mr_rk.inputs["From Max"].default_value = 0.78
                mr_rk.inputs["To Min"].default_value = 0.34
                mr_rk.inputs["To Max"].default_value = 0.46
                nt.links.new(ns.outputs["Fac"], mr_rk.inputs["Value"])
                nt.links.new(mr_rk.outputs["Result"], bsdf.inputs["Roughness"])

        if "normal" in layers:
            img_nrm = self.load_image(layers["normal"], "Non-Color")
            if img_nrm is not None:
                tn_nrm = nt.nodes.new("ShaderNodeTexImage")
                tn_nrm.image = img_nrm
                if use_world_box:
                    tn_nrm.projection = "BOX"
                    tn_nrm.projection_blend = 0.06
                nt.links.new(mapping.outputs["Vector"], tn_nrm.inputs["Vector"])
                nm = nt.nodes.new("ShaderNodeNormalMap")
                nm.inputs["Strength"].default_value = 0.58 if not is_mesh else 0.72
                nt.links.new(tn_nrm.outputs["Color"], nm.inputs["Color"])
                n_out = nm.outputs["Normal"]
                if micro_bump is not None:
                    nt.links.new(n_out, micro_bump.inputs["Normal"])
                    n_out = micro_bump.outputs["Normal"]
                if bevel_node is not None:
                    nt.links.new(n_out, bevel_node.inputs["Normal"])
                    nt.links.new(bevel_node.outputs["Normal"], bsdf.inputs["Normal"])
                else:
                    nt.links.new(n_out, bsdf.inputs["Normal"])
        elif micro_bump is not None and bevel_node is not None:
            nt.links.new(micro_bump.outputs["Normal"], bevel_node.inputs["Normal"])
            nt.links.new(bevel_node.outputs["Normal"], bsdf.inputs["Normal"])
        elif micro_bump is not None:
            nt.links.new(micro_bump.outputs["Normal"], bsdf.inputs["Normal"])
        elif bevel_node is not None:
            nt.links.new(bevel_node.outputs["Normal"], bsdf.inputs["Normal"])

        # Lift dark café dining-chair upholstery slightly so tufted espresso leather shows rich detail
        if "dining_chair" in mat_name or "leather_brown" in mat_name:
            bsdf.inputs["Roughness"].default_value = 0.38
            bsdf.inputs["Coat Weight"].default_value = 0.14
            if color_socket is not None:
                hsv = nt.nodes.new("ShaderNodeHueSaturation")
                hsv.inputs["Value"].default_value = 1.65
                hsv.inputs["Saturation"].default_value = 1.12
                nt.links.new(color_socket, hsv.inputs["Color"])
                nt.links.new(hsv.outputs["Color"], bsdf.inputs["Base Color"])

        # True emissive surfaces ONLY (never fake-emissive walls or ceilings!)
        if mat_name in self.TRUE_EMITTERS:
            em_str = self.TRUE_EMITTERS[mat_name]
            if color_socket is not None:
                nt.links.new(color_socket, bsdf.inputs["Emission Color"])
            else:
                bsdf.inputs["Emission Color"].default_value = tint_col
            bsdf.inputs["Emission Strength"].default_value = em_str
            # Screens get sleek glossy glass cover reflection
            if any(k in mat_name for k in ("screen", "ide_", "noc_", "dcim_", "tablet_", "lobby_dir", "world_clocks")):
                bsdf.inputs["Roughness"].default_value = 0.10
                bsdf.inputs["Coat Weight"].default_value = 0.80
                bsdf.inputs["Coat Roughness"].default_value = 0.04
        elif mat_name not in self.NO_FAKE_EMISSION and md["emission"] > 0.25:
            if color_socket is not None:
                nt.links.new(color_socket, bsdf.inputs["Emission Color"])
            else:
                bsdf.inputs["Emission Color"].default_value = tint_col
            bsdf.inputs["Emission Strength"].default_value = md["emission"] * 2.5

        if alpha < 0.96 and mat_name != "ceiling_acoustic_mat":
            bsdf.inputs["Alpha"].default_value = alpha

        self.cache[key] = mat
        return mat


def add_pierced_perimeter_wall(
    name: str,
    axis: str,
    fixed_coord: float,
    thickness: float,
    span_min: float,
    span_max: float,
    z_max: float,
    openings: list[tuple[float, float, float, float]],
    unit_box: bpy.types.Mesh,
    mat: bpy.types.Material,
    col: bpy.types.Collection,
) -> None:
    """Build true pierced perimeter wall piers + sill + header so Nishita sunlight enters every window bay."""

    def spawn_slab(tag: str, s0: float, s1: float, z0: float, z1: float) -> None:
        if s1 - s0 < 0.02 or z1 - z0 < 0.02:
            return
        sm = 0.5 * (s0 + s1)
        sh = 0.5 * (s1 - s0)
        zm = 0.5 * (z0 + z1)
        zh = 0.5 * (z1 - z0)
        obj = bpy.data.objects.new(f"{name}_{tag}", unit_box)
        if axis == "x":
            obj.location = (sm, fixed_coord, zm)
            obj.scale = (sh, thickness * 0.5, zh)
        else:
            obj.location = (fixed_coord, sm, zm)
            obj.scale = (thickness * 0.5, sh, zh)
        obj.data = unit_box
        if len(obj.material_slots) == 0:
            pass
        col.objects.link(obj)
        # Assign per-object material slot
        obj.data = unit_box
        if not unit_box.materials:
            unit_box.materials.append(mat)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = mat

    if not openings:
        spawn_slab("full", span_min, span_max, 0.0, z_max)
        return

    openings_sorted = sorted(openings, key=lambda o: o[0])
    sill_z = min(o[2] for o in openings_sorted)
    hdr_z = max(o[3] for o in openings_sorted)

    # Bottom continuous spandrel sill + top lintel header
    spawn_slab("sill", span_min, span_max, 0.0, sill_z)
    spawn_slab("hdr", span_min, span_max, hdr_z, z_max)

    # Solid wall piers between windows
    cur = span_min
    for idx, (o0, o1, oz0, oz1) in enumerate(openings_sorted):
        if o0 > cur + 0.02:
            spawn_slab(f"pier_{idx}", cur, o0, sill_z, hdr_z)
        cur = max(cur, o1)
    if span_max > cur + 0.02:
        spawn_slab("pier_end", cur, span_max, sill_z, hdr_z)


def spawn_architectural_light(
    col: bpy.types.Collection,
    name: str,
    ltype: str,
    loc: tuple[float, float, float],
    energy: float,
    color: tuple[float, float, float],
    size_x: float = 0.4,
    size_y: float = 0.4,
    spread_deg: float = 110.0,
    spot_deg: float = 65.0,
) -> None:
    ldata = bpy.data.lights.new(name=name, type=ltype)
    ldata.energy = energy
    ldata.color = color
    if ltype == "AREA":
        ldata.shape = "RECTANGLE"
        ldata.size = size_x
        ldata.size_y = size_y
        if hasattr(ldata, "spread"):
            ldata.spread = math.radians(spread_deg)
    elif ltype == "POINT":
        ldata.shadow_soft_size = size_x
    elif ltype == "SPOT":
        ldata.spot_size = math.radians(spot_deg)
        ldata.spot_blend = 0.55
        ldata.shadow_soft_size = size_x
    obj = bpy.data.objects.new(name, ldata)
    obj.location = loc
    if hasattr(obj, "visible_camera"):
        obj.visible_camera = False
    if hasattr(obj, "visible_glossy"):
        obj.visible_glossy = False
    col.objects.link(obj)


def import_office_world(
    xml_path: pathlib.Path,
    world_dir: pathlib.Path,
    col_world: bpy.types.Collection,
    col_lights: bpy.types.Collection,
) -> None:
    """Import all 3,394 office geoms with linked mesh instancing, pierced windows, and real Cycles lights."""
    t0 = time.perf_counter()
    root = ET.parse(xml_path).getroot()
    asset = root.find("asset")
    wb = root.find("worldbody")

    mat_lib = MaterialLibrary(root, world_dir)
    unit_box = make_unit_box_mesh()
    unit_cyl = make_unit_cyl_mesh(24)
    # Give shared primitives 1 material slot so per-object override works cleanly with zero mesh copying!
    fallback_mat = bpy.data.materials.new("DefaultSlot")
    unit_box.materials.append(fallback_mat)
    unit_cyl.materials.append(fallback_mat)

    # 1. Pre-load unique .obj meshes once (deduplicated data-blocks)
    mesh_defs: dict[str, tuple[pathlib.Path, list[float]]] = {}
    for ms in asset.findall("mesh"):
        f = ms.attrib.get("file")
        if not f:
            continue
        p = (world_dir / "assets" / f).resolve()
        sc = parse_floats(ms.attrib.get("scale"), [1.0, 1.0, 1.0])
        if p.exists():
            mesh_defs[ms.attrib["name"]] = (p, sc)

    loaded_obj_meshes: dict[str, bpy.types.Mesh] = {}
    unique_files = sorted({str(p) for p, _ in mesh_defs.values()})
    for fp in unique_files:
        before = set(bpy.data.objects)
        try:
            bpy.ops.wm.obj_import(filepath=fp, forward_axis="Y", up_axis="Z")
        except Exception as exc:
            print(f"[WARN] OBJ import failed {fp}: {exc}")
            continue
        added = [o for o in bpy.data.objects if o not in before]
        mesh_objs = [o for o in added if o.type == "MESH"]
        if not mesh_objs:
            for o in added:
                bpy.data.objects.remove(o, do_unlink=True)
            continue
        # Merge sub-objects if an OBJ contained multiple parts
        if len(mesh_objs) > 1:
            bpy.ops.object.select_all(action="DESELECT")
            for o in mesh_objs:
                o.select_set(True)
            bpy.context.view_layer.objects.active = mesh_objs[0]
            bpy.ops.object.join()
        mobj = mesh_objs[0]
        mdata = mobj.data
        mdata.materials.clear()
        mdata.materials.append(fallback_mat)
        # Smooth shading on curved CC0 meshes while keeping sharp edges clean
        mdata.polygons.foreach_set("use_smooth", [True] * len(mdata.polygons))
        loaded_obj_meshes[fp] = mdata
        for o in list(bpy.data.objects):
            if o not in before:
                bpy.data.objects.remove(o, do_unlink=True)

    print(f"[World] Cached {len(loaded_obj_meshes)} unique OBJ meshes in {time.perf_counter() - t0:.2f}s")

    # 2. Scan all 26 exterior window openings (win_*_sky_*) so we pierce real openings in perim_* walls!
    geoms = wb.findall("geom")
    win_openings: dict[str, list[tuple[float, float, float, float]]] = {
        "perim_south": [],
        "perim_north": [],
        "perim_west": [],
        "perim_east": [],
    }
    for g in geoms:
        gname = g.attrib.get("name", "")
        if "_sky_" in gname and gname.startswith("win_"):
            pos = parse_floats(g.attrib.get("pos"), [0, 0, 0])
            sz = parse_floats(g.attrib.get("size"), [1, 1, 1])
            z0, z1 = pos[2] - sz[2], pos[2] + sz[2]
            if pos[1] < 1.0:
                win_openings["perim_south"].append((pos[0] - sz[0], pos[0] + sz[0], z0, z1))
            elif pos[1] > 49.0:
                win_openings["perim_north"].append((pos[0] - sz[0], pos[0] + sz[0], z0, z1))
            elif pos[0] < 1.0:
                win_openings["perim_west"].append((pos[1] - sz[1], pos[1] + sz[1], z0, z1))
            elif pos[0] > 59.0:
                win_openings["perim_east"].append((pos[1] - sz[1], pos[1] + sz[1], z0, z1))

    # 3. Spawn every visual world geom + physically placed Cycles architectural lights
    n_spawned = 0
    n_lights = 0
    for g in geoms:
        gname = g.attrib.get("name", f"geom_{n_spawned}")
        grp = int(g.attrib.get("group", "0"))
        # Skip hidden physics proxies (group 4) and flat skyline stickers (replaced by real open windows + backdrop)
        if grp == 4:
            continue
        if "_sky_" in gname and gname.startswith("win_"):
            continue
        # Replaced with crisp right-facing Swiss analog clocks in add_architectural_details()
        if gname.startswith("wall_clock_"):
            continue

        gtype = g.attrib.get("type", "box")
        mname = g.attrib.get("material", "")
        pos = parse_floats(g.attrib.get("pos"), [0.0, 0.0, 0.0])
        euler = parse_floats(g.attrib.get("euler"), [0.0, 0.0, 0.0])
        sz = parse_floats(g.attrib.get("size"), [0.5, 0.5, 0.5])

        # Pierce real open window bays out of the 4 exterior walls!
        if gname in win_openings:
            mat = mat_lib.get(mname, is_mesh=False)
            if gname == "perim_south":
                add_pierced_perimeter_wall(gname, "x", 0.11, 0.22, 0.0, 60.0, 2.98, win_openings[gname], unit_box, mat, col_world)
            elif gname == "perim_north":
                add_pierced_perimeter_wall(gname, "x", 49.89, 0.22, 0.0, 60.0, 2.98, win_openings[gname], unit_box, mat, col_world)
            elif gname == "perim_west":
                add_pierced_perimeter_wall(gname, "y", 0.11, 0.22, 0.0, 50.0, 2.98, win_openings[gname], unit_box, mat, col_world)
            elif gname == "perim_east":
                add_pierced_perimeter_wall(gname, "y", 59.89, 0.22, 0.0, 50.0, 2.98, win_openings[gname], unit_box, mat, col_world)
            n_spawned += 1
            continue

        obj = None
        is_mesh = False
        if gtype == "box":
            obj = bpy.data.objects.new(gname, unit_box)
            obj.location = tuple(pos)
            obj.scale = tuple(sz)
            obj.rotation_mode = "QUATERNION"
            obj.rotation_quaternion = mujoco_euler_to_quat(*euler)
        elif gtype == "cylinder":
            obj = bpy.data.objects.new(gname, unit_cyl)
            obj.location = tuple(pos)
            obj.scale = (sz[0], sz[0], sz[1])
            obj.rotation_mode = "QUATERNION"
            obj.rotation_quaternion = mujoco_euler_to_quat(*euler)
        elif gtype == "capsule":
            ft = parse_floats(g.attrib.get("fromto"), [])
            if len(ft) == 6:
                p0 = Vector(ft[:3])
                p1 = Vector(ft[3:])
                dv = p1 - p0
                length = dv.length
                mid = 0.5 * (p0 + p1)
                cm = make_unit_capsule_mesh(sz[0], 0.5 * length)
                cm.materials.append(fallback_mat)
                obj = bpy.data.objects.new(gname, cm)
                obj.location = mid
                obj.rotation_mode = "QUATERNION"
                obj.rotation_quaternion = Vector((0.0, 0.0, 1.0)).rotation_difference(dv.normalized())
        elif gtype == "mesh":
            ms_name = g.attrib.get("mesh", "")
            mdef = mesh_defs.get(ms_name)
            if mdef is None:
                continue
            fp, msc = mdef
            mdata = loaded_obj_meshes.get(str(fp))
            if mdata is None:
                continue
            is_mesh = True
            obj = bpy.data.objects.new(gname, mdata)
            obj.location = tuple(pos)
            obj.scale = tuple(msc)
            obj.rotation_mode = "QUATERNION"
            obj.rotation_quaternion = mujoco_euler_to_quat(*euler)

        if obj is None:
            continue

        # Architectural hero material overrides & -X/+X sign UV unflip
        eff_mat_name = mname
        if mname.endswith("_flip_mat") and gtype == "box" and sz[0] < sz[1]:
            eff_mat_name = mname.replace("_flip_mat", "_mat")
        elif gname.startswith("show_case_g_"):
            eff_mat_name = "glass_vitrine"

        if gname == "srv_aisle_gl":
            if ("__aisle_glass__", False) not in mat_lib.cache:
                gmat = bpy.data.materials.new("Server_Containment_Glass")
                gmat.use_nodes = True
                gnt = gmat.node_tree
                gnt.nodes.clear()
                gout = gnt.nodes.new("ShaderNodeOutputMaterial")
                glp = gnt.nodes.new("ShaderNodeLightPath")
                gtr = gnt.nodes.new("ShaderNodeBsdfTransparent")
                gtr.inputs["Color"].default_value = (0.94, 0.96, 0.98, 1.0)
                ggl = gnt.nodes.new("ShaderNodeBsdfGlossy")
                ggl.inputs["Color"].default_value = (0.86, 0.90, 0.94, 1.0)
                ggl.inputs["Roughness"].default_value = 0.24
                glw = gnt.nodes.new("ShaderNodeLayerWeight")
                glw.inputs["Blend"].default_value = 0.045
                gmix = gnt.nodes.new("ShaderNodeMixShader")
                gnt.links.new(glw.outputs["Fresnel"], gmix.inputs["Fac"])
                gnt.links.new(gtr.outputs["BSDF"], gmix.inputs[1])
                gnt.links.new(ggl.outputs["BSDF"], gmix.inputs[2])
                gsh = gnt.nodes.new("ShaderNodeMixShader")
                gnt.links.new(glp.outputs["Is Shadow Ray"], gsh.inputs["Fac"])
                gnt.links.new(gmix.outputs["Shader"], gsh.inputs[1])
                gnt.links.new(gtr.outputs["BSDF"], gsh.inputs[2])
                gnt.links.new(gsh.outputs["Shader"], gout.inputs["Surface"])
                mat_lib.cache[("__aisle_glass__", False)] = gmat
            mat = mat_lib.cache[("__aisle_glass__", False)]
        elif gname.startswith("elev_door_"):
            if ("__elev_stainless__", False) not in mat_lib.cache:
                emat = bpy.data.materials.new("Brushed_Stainless_Elevator")
                emat.use_nodes = True
                ent = emat.node_tree
                ebsdf = ent.nodes["Principled BSDF"]
                ebsdf.inputs["Base Color"].default_value = (0.68, 0.70, 0.73, 1.0)
                ebsdf.inputs["Metallic"].default_value = 0.93
                ebsdf.inputs["Roughness"].default_value = 0.22
                ebsdf.inputs["Anisotropic"].default_value = 0.50
                bev = ent.nodes.new("ShaderNodeBevel")
                bev.samples = 4
                bev.inputs["Radius"].default_value = 0.004
                ent.links.new(bev.outputs["Normal"], ebsdf.inputs["Normal"])
                mat_lib.cache[("__elev_stainless__", False)] = emat
            mat = mat_lib.cache[("__elev_stainless__", False)]
        elif gname.startswith("custom_exhibit_chassis_"):
            if ("__exhibit_titanium__", True) not in mat_lib.cache:
                tmat = bpy.data.materials.new("Exhibit_BrushedTitanium")
                tmat.use_nodes = True
                tbsdf = tmat.node_tree.nodes["Principled BSDF"]
                tbsdf.inputs["Base Color"].default_value = (0.58, 0.62, 0.67, 1.0)
                tbsdf.inputs["Metallic"].default_value = 0.86
                tbsdf.inputs["Roughness"].default_value = 0.22
                tbsdf.inputs["Coat Weight"].default_value = 0.42
                tbsdf.inputs["Coat Roughness"].default_value = 0.06
                mat_lib.cache[("__exhibit_titanium__", True)] = tmat
            mat = mat_lib.cache[("__exhibit_titanium__", True)]
        else:
            mat = mat_lib.get(eff_mat_name, is_mesh=is_mesh)
        col_world.objects.link(obj)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = mat
        if gname.startswith("potted_plant_01_") and mname.endswith("_p0"):
            sub = obj.modifiers.new("SmoothPot", type="SUBSURF")
            sub.levels = 1
            sub.render_levels = 1

        # Prevent acoustic ceiling slab from casting dark downward roof occlusion on exterior sun? No, keep real ceiling shadow!
        # Spawn real Cycles architectural lights at actual light fixtures!
        if gname.startswith("ceil_trf_l"):
            # Recessed ceiling troffer panel
            spawn_architectural_light(
                col_lights, f"L_{gname}", "AREA",
                (pos[0], pos[1], pos[2] - 0.03),
                energy=78.0, color=(1.0, 0.96, 0.91),
                size_x=max(0.25, sz[0] * 1.9), size_y=max(0.25, sz[1] * 1.9), spread_deg=110.0,
            )
            n_lights += 1
        elif gname.startswith("ceil_bp_led"):
            # Suspended R&D linear architectural pendant bar
            spawn_architectural_light(
                col_lights, f"L_{gname}", "AREA",
                (pos[0], pos[1], pos[2] - 0.04),
                energy=135.0, color=(0.98, 0.97, 0.95),
                size_x=max(0.2, sz[0] * 1.9), size_y=max(0.2, sz[1] * 1.9), spread_deg=118.0,
            )
            n_lights += 1
        elif gname.startswith("ceil_led_gl"):
            # Recessed corridor linear LED strip (every 2nd strip to keep Cycles light-tree super clean & fast)
            if n_spawned % 2 == 0:
                spawn_architectural_light(
                    col_lights, f"L_{gname}", "AREA",
                    (pos[0], pos[1], pos[2] - 0.03),
                    energy=52.0, color=(0.99, 0.95, 0.89),
                    size_x=max(0.18, sz[0] * 1.8), size_y=max(0.18, sz[1] * 1.8), spread_deg=120.0,
                )
                n_lights += 1
        elif gname.startswith(("ceil_rec_bulb", "ceil_caf_bulb", "ceil_hor_bulb")):
            # Warm 2900K brass opal glass pendant globes
            spawn_architectural_light(
                col_lights, f"L_{gname}", "POINT",
                (pos[0], pos[1], pos[2] - 0.14),
                energy=95.0, color=(1.0, 0.84, 0.64),
                size_x=0.18,
            )
            n_lights += 1
        elif gname.startswith("ceil_can_l"):
            # Showroom / gallery recessed architectural spot downlights
            spawn_architectural_light(
                col_lights, f"L_{gname}", "SPOT",
                (pos[0], pos[1], pos[2] - 0.04),
                energy=160.0, color=(1.0, 0.91, 0.78),
                size_x=0.09, spot_deg=72.0,
            )
            n_lights += 1

        n_spawned += 1

    # Add curated accent fill lights inside interior deep rooms (Server Room cool rack glow, Showroom gallery truss spots, Lobby marble wash)
    extra_spots = [
        ("L_lobby_hero_wash", "AREA", (8.6, 7.6, 2.76), 140.0, (1.0, 0.94, 0.86), 2.4, 1.4),
        ("L_cafe_counter_wash", "AREA", (8.2, 25.0, 2.74), 120.0, (1.0, 0.88, 0.72), 2.6, 1.2),
        ("L_server_cold_1", "AREA", (26.0, 41.2, 2.74), 95.0, (0.82, 0.92, 1.0), 1.4, 2.8),
        ("L_server_cold_2", "AREA", (26.0, 45.2, 2.74), 95.0, (0.82, 0.92, 1.0), 1.4, 2.8),
        ("L_server_ramp_key", "AREA", (26.0, 36.8, 2.74), 85.0, (0.94, 0.96, 1.0), 1.8, 1.6),
        ("L_showroom_key_1", "AREA", (52.5, 9.2, 2.72), 165.0, (1.0, 0.95, 0.88), 2.4, 2.2),
        ("L_studio_gantry_key", "AREA", (52.2, 25.2, 2.74), 135.0, (0.97, 0.97, 1.0), 2.6, 2.0),
        ("L_boardroom_table", "AREA", (25.5, 6.6, 2.74), 125.0, (1.0, 0.93, 0.82), 3.6, 1.2),
    ]
    for nm, lt, loc, en, col_rgb, sx, sy in extra_spots:
        spawn_architectural_light(col_lights, nm, lt, loc, en, col_rgb, sx, sy, spread_deg=105.0)
        n_lights += 1

    build_skyline_backdrop(world_dir, col_world)

    # Framed minimalist architectural artwork on Lobby west wall next to clock (adds gallery poise to 01_lobby_hero)
    art_frame = bpy.data.objects.new("Lobby_West_Art_Frame", unit_box)
    art_frame.location = (0.24, 12.1, 1.62)
    art_frame.scale = (0.025, 0.88, 0.56)
    col_world.objects.link(art_frame)
    art_frame.material_slots[0].link = "OBJECT"
    art_frame.material_slots[0].material = mat_lib.get("mullion_dark", is_mesh=False)

    art_mat = bpy.data.materials.new("Lobby_Modern_Canvas")
    art_mat.use_nodes = True
    ant = art_mat.node_tree
    ant.nodes.clear()
    aout = ant.nodes.new("ShaderNodeOutputMaterial")
    absdf = ant.nodes.new("ShaderNodeBsdfPrincipled")
    absdf.inputs["Roughness"].default_value = 0.72
    ntex = ant.nodes.new("ShaderNodeTexWave")
    ntex.wave_type = "RINGS"
    ntex.rings_direction = "SPHERICAL"
    ntex.inputs["Scale"].default_value = 2.6
    ntex.inputs["Distortion"].default_value = 3.2
    atc = ant.nodes.new("ShaderNodeTexCoord")
    ant.links.new(atc.outputs["UV"], ntex.inputs["Vector"])
    ramp = ant.nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.15
    ramp.color_ramp.elements[0].color = (0.09, 0.17, 0.28, 1.0)
    ramp.color_ramp.elements[1].position = 0.82
    ramp.color_ramp.elements[1].color = (0.76, 0.62, 0.42, 1.0)
    e_mid = ramp.color_ramp.elements.new(0.48)
    e_mid.color = (0.88, 0.86, 0.82, 1.0)
    ant.links.new(ntex.outputs["Fac"], ramp.inputs["Fac"])
    ant.links.new(ramp.outputs["Color"], absdf.inputs["Base Color"])
    ant.links.new(absdf.outputs["BSDF"], aout.inputs["Surface"])

    art_canvas = bpy.data.objects.new("Lobby_West_Art_Canvas", unit_box)
    art_canvas.location = (0.258, 12.1, 1.62)
    art_canvas.scale = (0.012, 0.82, 0.50)
    col_world.objects.link(art_canvas)
    art_canvas.material_slots[0].link = "OBJECT"
    art_canvas.material_slots[0].material = art_mat

    # Clocks, MEP fixtures, railing flanges, switches & rack LEDs live inside office_floor_3000m2.xml
    # so MuJoCo RGB-D, LiDAR, and Cycles share a single source of truth.
    print(f"[World] Built {n_spawned} geoms + {n_lights} real Cycles lights in {time.perf_counter() - t0:.2f}s")


def add_architectural_details(
    col_world: bpy.types.Collection,
    unit_box: bpy.types.Mesh,
    unit_cyl: bpy.types.Mesh,
    mat_lib: MaterialLibrary,
    world_dir: pathlib.Path,
) -> None:
    """Add real analog wall clocks, ceiling MEP fixtures, railing anchor flanges, switches & rack LEDs."""
    def put(name: str, mesh: bpy.types.Mesh, loc, scale, mat, rot_quat=None):
        o = bpy.data.objects.new(name, mesh)
        o.location = loc
        o.scale = scale
        if rot_quat is not None:
            o.rotation_mode = "QUATERNION"
            o.rotation_quaternion = rot_quat
        col_world.objects.link(o)
        o.material_slots[0].link = "OBJECT"
        o.material_slots[0].material = mat
        return o

    # Shared architectural fixture materials
    def make_solid_mat(name: str, rgba, metal: float = 0.0, rough: float = 0.4, emit=None, emit_str: float = 0.0):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        b = m.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (*rgba, 1.0)
        b.inputs["Metallic"].default_value = metal
        b.inputs["Roughness"].default_value = rough
        if emit is not None and emit_str > 0.0:
            b.inputs["Emission Color"].default_value = (*emit, 1.0)
            b.inputs["Emission Strength"].default_value = emit_str
        return m

    mat_alu = make_solid_mat("MEP_BrushedAlu", (0.72, 0.74, 0.76), metal=0.86, rough=0.26)
    mat_white_mep = make_solid_mat("MEP_PowderWhite", (0.86, 0.85, 0.82), metal=0.0, rough=0.38)
    mat_dark_vent = make_solid_mat("MEP_VentRecess", (0.04, 0.045, 0.055), metal=0.25, rough=0.72)
    mat_chrome_flange = make_solid_mat("Railing_StainlessFlange", (0.74, 0.76, 0.79), metal=0.95, rough=0.18)
    mat_led_g = make_solid_mat("Rack_StatusGreen", (0.12, 0.95, 0.42), emit=(0.12, 0.95, 0.42), emit_str=3.5)
    mat_led_a = make_solid_mat("Rack_StatusAmber", (1.0, 0.62, 0.14), emit=(1.0, 0.62, 0.14), emit_str=3.2)

    # 1. Right-facing Swiss architectural analog wall clocks (Lobby + NOC)
    dial_path = world_dir / "textures" / "cycles_clock_dial.png"
    if dial_path.exists():
        dial_mat = bpy.data.materials.new("Clock_Dial_Mat")
        dial_mat.use_nodes = True
        dnt = dial_mat.node_tree
        dbsdf = dnt.nodes["Principled BSDF"]
        dbsdf.inputs["Roughness"].default_value = 0.22
        dbsdf.inputs["Coat Weight"].default_value = 0.78
        dbsdf.inputs["Coat Roughness"].default_value = 0.04
        dtex = dnt.nodes.new("ShaderNodeTexImage")
        dtex.image = bpy.data.images.load(str(dial_path), check_existing=True)
        dtex.image.colorspace_settings.name = "sRGB"
        dnt.links.new(dtex.outputs["Color"], dbsdf.inputs["Base Color"])

        # Build clean flat disc with upright planar UV facing -Y
        disc = bpy.data.meshes.new("Clock_Dial_Disc")
        bm = bmesh.new()
        segs = 48
        uv_l = bm.loops.layers.uv.new("UVMap")
        vs = [bm.verts.new((math.cos(2 * math.pi * i / segs), 0.0, math.sin(2 * math.pi * i / segs))) for i in range(segs)]
        f = bm.faces.new(vs)
        for lp in f.loops:
            lp[uv_l].uv = (0.5 + 0.5 * lp.vert.co.x, 0.5 + 0.5 * lp.vert.co.z)
        bm.to_mesh(disc)
        bm.free()
        disc.materials.append(dial_mat)

        rot_face_ny = Matrix.Rotation(math.pi / 2.0, 4, "X").to_quaternion()
        for cname, (cx, cy, cz) in (("Lobby_Clock", (8.20, 13.34, 2.02)), ("NOC_Clock", (50.00, 49.64, 2.08))):
            put(f"{cname}_Bezel", unit_cyl, (cx, cy, cz), (0.215, 0.215, 0.022), mat_alu, rot_face_ny)
            put(f"{cname}_Face", disc, (cx, cy - 0.024, cz), (0.195, 1.0, 0.195), dial_mat)

    # 2. Stainless steel anchor baseplate flanges under all 6 server ramp railing posts
    for idx, (px, py) in enumerate((
        (24.62, 37.05), (24.62, 38.00), (24.62, 38.95),
        (27.38, 37.05), (27.38, 38.00), (27.38, 38.95),
    )):
        fz = 0.12 if py >= 37.95 else 0.12 * max(0.0, (py - 35.9) / 2.05)
        put(f"Ramp_Flange_{idx}", unit_cyl, (px, py, fz + 0.006), (0.056, 0.056, 0.008), mat_chrome_flange)
        put(f"Ramp_Collar_{idx}", unit_cyl, (px, py, fz + 0.018), (0.032, 0.032, 0.012), mat_alu)

    # 3. Wall light switches & electrical outlets on hero matte drywall planes
    for sname, loc, sc in (
        ("Switch_Server1805", (24.08, 35.81, 1.24), (0.045, 0.008, 0.068)),
        ("Switch_LobbyWest", (0.23, 10.65, 1.24), (0.008, 0.045, 0.068)),
        ("Outlet_LobbyWest", (0.23, 10.65, 0.34), (0.008, 0.062, 0.042)),
    ):
        put(sname, unit_box, loc, sc, mat_white_mep)

    # 4. Ceiling MEP fixtures (AC supply diffusers, fire sprinklers, smoke detectors) at z ~ 2.976
    diffusers = [
        (6.4, 9.2), (12.2, 9.2), (9.0, 23.0), (14.2, 23.0),
        (24.0, 25.0), (31.0, 25.0), (26.0, 41.0), (26.0, 46.0),
        (50.0, 7.6), (55.0, 10.5),
    ]
    for i, (dx, dy) in enumerate(diffusers):
        put(f"MEP_DiffFrame_{i}", unit_box, (dx, dy, 2.978), (0.29, 0.29, 0.010), mat_white_mep)
        put(f"MEP_DiffSlot_{i}", unit_box, (dx, dy, 2.972), (0.23, 0.23, 0.006), mat_dark_vent)
        put(f"MEP_DiffCore_{i}", unit_box, (dx, dy, 2.968), (0.14, 0.14, 0.005), mat_white_mep)

    sprinklers = [
        (5.0, 6.2), (10.5, 11.0), (7.5, 25.5), (12.5, 21.0),
        (25.5, 22.0), (29.5, 28.0), (24.5, 43.0), (27.5, 39.2),
        (48.5, 9.8), (53.5, 6.8),
    ]
    for i, (sx, sy) in enumerate(sprinklers):
        put(f"MEP_Sprinkler_{i}", unit_cyl, (sx, sy, 2.972), (0.032, 0.032, 0.008), mat_chrome_flange)
        put(f"MEP_SmokeDet_{i}", unit_cyl, (sx + 1.1, sy - 0.8, 2.966), (0.068, 0.068, 0.018), mat_white_mep)

    # 5. Server room foreground right rack trim & live status LEDs (south face of rack_e1_cab at y=40.20)
    for lx in (28.36, 28.58, 29.82, 30.04):
        put(f"Rack_E1_Trim_{lx:.2f}", unit_box, (lx, 40.195, 1.19), (0.018, 0.006, 0.98), mat_alu)
    for i, (lx, lz, m) in enumerate((
        (28.44, 1.88, mat_led_g), (28.49, 1.88, mat_led_g),
        (28.44, 1.82, mat_led_a), (28.49, 1.82, mat_led_g),
    )):
        put(f"Rack_E1_LED_{i}", unit_box, (lx, 40.188, lz), (0.012, 0.006, 0.009), m)


def create_thunderv4_materials() -> dict[str, bpy.types.Material]:
    """Create industrial carbon-graphite, machined titanium-aluminum, rubber & optical LiDAR shaders."""
    mats: dict[str, bpy.types.Material] = {}

    def make_pbr(
        name: str,
        color: tuple[float, float, float],
        metallic: float,
        roughness: float,
        coat: float = 0.0,
        coat_rough: float = 0.1,
        aniso: float = 0.0,
        bump_scale: float = 0.0,
        bump_str: float = 0.0,
    ) -> bpy.types.Material:
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        nt = mat.node_tree
        bsdf = nt.nodes["Principled BSDF"]
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = roughness
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = coat_rough
        bsdf.inputs["Anisotropic"].default_value = aniso
        if bump_scale > 0.0 and bump_str > 0.0:
            tc = nt.nodes.new("ShaderNodeTexCoord")
            checker = nt.nodes.new("ShaderNodeTexChecker")
            checker.inputs["Scale"].default_value = bump_scale
            checker.inputs["Color1"].default_value = (0.045, 0.056, 0.078, 1.0)
            checker.inputs["Color2"].default_value = (0.072, 0.088, 0.118, 1.0)
            bump = nt.nodes.new("ShaderNodeBump")
            bump.inputs["Strength"].default_value = bump_str
            bump.inputs["Distance"].default_value = 0.001
            nt.links.new(tc.outputs["Object"], checker.inputs["Vector"])
            nt.links.new(checker.outputs["Color"], bsdf.inputs["Base Color"])
            nt.links.new(checker.outputs["Fac"], bump.inputs["Height"])
            nt.links.new(bump.outputs["Normal"], bsdf.inputs["Normal"])
        return mat

    mats["chassis"] = make_pbr(
        "ThunderV4_CarbonChassis",
        color=(0.055, 0.068, 0.095),
        metallic=0.22,
        roughness=0.28,
        coat=0.55,
        coat_rough=0.12,
        bump_scale=180.0,
        bump_str=0.06,
    )
    mats["hip"] = make_pbr(
        "ThunderV4_MachinedGunmetal",
        color=(0.24, 0.27, 0.32),
        metallic=0.82,
        roughness=0.35,
        coat=0.08,
        aniso=0.0,
    )
    mats["leg"] = make_pbr(
        "ThunderV4_AerospaceSlate",
        color=(0.11, 0.135, 0.175),
        metallic=0.68,
        roughness=0.33,
        coat=0.18,
    )
    mats["foot"] = make_pbr(
        "ThunderV4_VulcanizedRubber",
        color=(0.022, 0.024, 0.028),
        metallic=0.0,
        roughness=0.78,
    )
    mats["lidar"] = make_pbr(
        "ThunderV4_ObsidianLiDAR",
        color=(0.015, 0.018, 0.024),
        metallic=0.18,
        roughness=0.045,
        coat=1.0,
        coat_rough=0.02,
    )
    mats["camera"] = make_pbr(
        "ThunderV4_DepthCamera",
        color=(0.16, 0.18, 0.21),
        metallic=0.84,
        roughness=0.26,
    )
    return mats


def import_thunderv4(
    links: list[dict[str, Any]],
    col_robot: bpy.types.Collection,
    r35_rig: pathlib.Path | None = None,
) -> dict[str, bpy.types.Object]:
    """Import articulated ThunderV4 flagship R35 rig (.blend) or fallback to STL meshes."""
    if r35_rig is not None and r35_rig.exists():
        with bpy.data.libraries.load(str(r35_rig), link=False) as (data_from, data_to):
            data_to.objects = [n for n in data_from.objects if n.startswith("R35_")]
        robot_objs: dict[str, bpy.types.Object] = {}
        for obj in data_to.objects:
            if obj is None:
                continue
            bname = obj.name.removeprefix("R35_")
            col_robot.objects.link(obj)
            obj.hide_render = False
            obj.hide_viewport = False
            obj.rotation_mode = "QUATERNION"
            robot_objs[bname] = obj
        print(f"[Robot] Loaded {len(robot_objs)} articulated R35 flagship links from {r35_rig.name}")
        upgrade_r35_materials(robot_objs)
        return robot_objs

    mats = create_thunderv4_materials()
    robot_objs = {}
    for lk in links:
        bname = lk["body"]
        stl_path = lk["stl"]
        before = set(bpy.data.objects)
        bpy.ops.wm.stl_import(filepath=stl_path, forward_axis="Y", up_axis="Z")
        added = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
        if not added:
            continue
        obj = added[0]
        obj.name = f"Robot_{bname}"
        # Move into robot collection cleanly
        for c in list(obj.users_collection):
            c.objects.unlink(obj)
        col_robot.objects.link(obj)
        obj.rotation_mode = "QUATERNION"
        # Clean welded STL normals + 32-deg EdgeSplit for razor-crisp CNC chamfer edges (zero triangle pinches!)
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(obj.data)
        bm.free()
        obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
        es = obj.modifiers.new(name="SharpCADEdges", type="EDGE_SPLIT")
        es.use_edge_angle = True
        es.split_angle = math.radians(32.0)
        # Assign industrial material by link role
        bl = bname.lower()
        if "base" in bl:
            mat = mats["chassis"]
            # Subtle cyan-white robotic status light brow bar parented to base_link
            led_mesh = make_unit_box_mesh()
            led_mat = bpy.data.materials.new("ThunderV4_StatusLED")
            led_mat.use_nodes = True
            lbsdf = led_mat.node_tree.nodes["Principled BSDF"]
            lbsdf.inputs["Base Color"].default_value = (0.35, 0.88, 1.0, 1.0)
            lbsdf.inputs["Emission Color"].default_value = (0.35, 0.88, 1.0, 1.0)
            lbsdf.inputs["Emission Strength"].default_value = 5.5
            led_mesh.materials.append(led_mat)
            led_obj = bpy.data.objects.new("Robot_StatusLED_Brow", led_mesh)
            led_obj.parent = obj
            led_obj.location = (0.422, 0.0, 0.118)
            led_obj.scale = (0.008, 0.072, 0.007)
            col_robot.objects.link(led_obj)
        elif "hip" in bl:
            mat = mats["hip"]
        elif "foot" in bl:
            mat = mats["foot"]
        elif "lidar" in bl:
            mat = mats["lidar"]
        elif "camera" in bl:
            mat = mats["camera"]
        else:
            mat = mats["leg"]
        obj.data.materials.clear()
        obj.data.materials.append(mat)
        robot_objs[bname] = obj
    print(f"[Robot] Loaded {len(robot_objs)} ThunderV4 visual STL links")
    return robot_objs


def upgrade_r35_materials(robot_objs: dict[str, bpy.types.Object]) -> None:
    """Elevate R35 studio preview shaders to real optics, anodized metal grain, crevice AO & tire rubber."""
    seen: set[int] = set()
    n_upgraded = 0
    for obj in robot_objs.values():
        if obj.data is None or not hasattr(obj.data, "materials"):
            continue
        for mat in obj.data.materials:
            if mat is None or mat.as_pointer() in seen or not mat.use_nodes:
                continue
            seen.add(mat.as_pointer())
            nt = mat.node_tree
            bsdfs = [n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"]
            if not bsdfs:
                continue
            b = bsdfs[0]
            mn = mat.name

            # 1. Optical AR-coated camera visor, nose pod & LiDAR dome (deep obsidian cavity + sapphire reflection)
            if mn in ("sensor", "V081_device_dark"):
                b.inputs["Base Color"].default_value = (0.005, 0.008, 0.013, 1.0)
                b.inputs["Metallic"].default_value = 0.14 if mn == "V081_device_dark" else 0.08
                b.inputs["Roughness"].default_value = 0.032 if mn == "V081_device_dark" else 0.016
                if "Specular IOR Level" in b.inputs:
                    b.inputs["Specular IOR Level"].default_value = 0.85
                b.inputs["Coat Weight"].default_value = 1.0
                b.inputs["Coat Roughness"].default_value = 0.014
                if "Coat IOR" in b.inputs:
                    b.inputs["Coat IOR"].default_value = 1.58
                if "Coat Tint" in b.inputs:
                    b.inputs["Coat Tint"].default_value = (0.68, 0.82, 1.0, 1.0)
                n_upgraded += 1
                continue

            # 2. Refined frosted opal side status bar & battery LEDs (never blow out under AgX)
            if mn == "R34_opal_PC_status_light":
                b.inputs["Emission Strength"].default_value = 2.2
                n_upgraded += 1
                continue
            if mn == "emissive_battery_led_green":
                b.inputs["Emission Strength"].default_value = 3.8
                n_upgraded += 1
                continue

            # 3. Vulcanized tire & TPU elastomer rubber (micro-grain, satin sheen, readable dark charcoal)
            is_rubber = any(k in mn for k in ("rubber", "Rubber", "TPU_"))
            is_silver = mn in (
                "R26_satin_titanium_continuous_shell", "V081_head_silver",
                "R21_satin_silver", "R21_satin_silver.001", "silver",
            )
            is_dark_metal = mn in (
                "R21_graphite_wave_face", "graphite",
                "R49_Titanium_BlueGrey_Guard", "R50_Restored_original_cap_screws", "静态展示_深灰金属",
            )
            if not (is_rubber or is_silver or is_dark_metal):
                continue

            tc = nt.nodes.new("ShaderNodeTexCoord")
            noise = nt.nodes.new("ShaderNodeTexNoise")
            noise.inputs["Detail"].default_value = 6.0
            noise.inputs["Roughness"].default_value = 0.64
            nt.links.new(tc.outputs["Object"], noise.inputs["Vector"])

            bump = nt.nodes.new("ShaderNodeBump")
            nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
            if not b.inputs["Normal"].is_linked:
                nt.links.new(bump.outputs["Normal"], b.inputs["Normal"])

            mr_r = nt.nodes.new("ShaderNodeMapRange")
            mr_r.clamp = True
            mr_r.inputs["From Min"].default_value = 0.25
            mr_r.inputs["From Max"].default_value = 0.78
            nt.links.new(noise.outputs["Fac"], mr_r.inputs["Value"])

            if is_rubber:
                if mn == "rubber":
                    b.inputs["Base Color"].default_value = (0.024, 0.027, 0.032, 1.0)
                elif "Black rubber" in mn:
                    b.inputs["Base Color"].default_value = (0.022, 0.025, 0.029, 1.0)
                noise.inputs["Scale"].default_value = 680.0
                bump.inputs["Strength"].default_value = 0.14
                bump.inputs["Distance"].default_value = 0.0005
                mr_r.inputs["To Min"].default_value = 0.44
                mr_r.inputs["To Max"].default_value = 0.62
                b.inputs["Coat Weight"].default_value = 0.10
                b.inputs["Coat Roughness"].default_value = 0.35
            else:
                # Bead-blasted anodized titanium/aluminum & CNC gunmetal with subtle crevice AO darkening
                noise.inputs["Scale"].default_value = 920.0
                bump.inputs["Strength"].default_value = 0.045
                bump.inputs["Distance"].default_value = 0.0003
                if is_silver:
                    b.inputs["Metallic"].default_value = 0.80 if "R26" in mn or "V081" in mn or mn == "silver" else 0.70
                    mr_r.inputs["To Min"].default_value = 0.19
                    mr_r.inputs["To Max"].default_value = 0.29
                    b.inputs["Coat Weight"].default_value = 0.38
                    b.inputs["Coat Roughness"].default_value = 0.09
                else:
                    b.inputs["Metallic"].default_value = 0.86 if "R50" in mn else 0.62
                    mr_r.inputs["To Min"].default_value = 0.23
                    mr_r.inputs["To Max"].default_value = 0.36
                    b.inputs["Coat Weight"].default_value = 0.24
                    b.inputs["Coat Roughness"].default_value = 0.12

                if not b.inputs["Base Color"].is_linked:
                    bc = tuple(b.inputs["Base Color"].default_value)
                    ao = nt.nodes.new("ShaderNodeAmbientOcclusion")
                    ao.samples = 8
                    ao.inputs["Distance"].default_value = 0.055
                    ao.inputs["Color"].default_value = bc
                    mul = nt.nodes.new("ShaderNodeMix")
                    mul.data_type = "RGBA"
                    mul.blend_type = "MULTIPLY"
                    mul.inputs["Factor"].default_value = 0.38
                    mul.inputs["A"].default_value = bc
                    nt.links.new(ao.outputs["AO"], mul.inputs["B"])
                    nt.links.new(mul.outputs["Result"], b.inputs["Base Color"])

            nt.links.new(mr_r.outputs["Result"], b.inputs["Roughness"])
            n_upgraded += 1
    print(f"[Robot] Upgraded {n_upgraded} R35 flagship shaders (AR optics, anodized metal, AO, tire rubber)")


def apply_robot_pose(robot_objs: dict[str, bpy.types.Object], poses: dict[str, list[float]]) -> None:
    for bname, obj in robot_objs.items():
        pq = poses.get(bname)
        if pq is None:
            continue
        obj.location = (pq[0], pq[1], pq[2])
        obj.rotation_quaternion = Quaternion((pq[3], pq[4], pq[5], pq[6]))


def build_web_trajectory_ribbon(
    path_pts: list[list[float]],
    path_s: list[float],
    col_fx: bpy.types.Collection,
    mode: str = "tour",
) -> tuple[bpy.types.Object, bpy.types.Node, bpy.types.Node]:
    """1:1 Web UI trajectoryRibbon.ts: flat frameless translucent blue floor light-ribbon with travelling pulse."""
    mesh = bpy.data.meshes.new("Web_TrajectoryRibbon")
    bm = bmesh.new()
    half_w = 0.14  # Sleek 0.28 m translucent architectural light-ribbon
    z_lift = 0.014

    n = len(path_pts)
    left_v = []
    right_v = []
    for i in range(n):
        p = Vector(path_pts[i])
        if i == 0:
            t = Vector(path_pts[1]) - p
        elif i == n - 1:
            t = p - Vector(path_pts[i - 1])
        else:
            t = Vector(path_pts[i + 1]) - Vector(path_pts[i - 1])
        t.z = 0.0
        if t.length < 1e-6:
            t = Vector((1.0, 0.0, 0.0))
        else:
            t.normalize()
        side = Vector((-t.y, t.x, 0.0)) * half_w
        v_l = bm.verts.new((p.x + side.x, p.y + side.y, p.z + z_lift))
        v_r = bm.verts.new((p.x - side.x, p.y - side.y, p.z + z_lift))
        left_v.append(v_l)
        right_v.append(v_r)

    uv_layer = bm.loops.layers.uv.new("UVMap")
    for i in range(n - 1):
        f = bm.faces.new((left_v[i], right_v[i], right_v[i + 1], left_v[i + 1]))
        f.smooth = True
        s0, s1 = path_s[i], path_s[i + 1]
        for loop, uv in zip(f.loops, [(s0, 0.0), (s0, 1.0), (s1, 1.0), (s1, 0.0)]):
            loop[uv_layer].uv = uv

    bm.to_mesh(mesh)
    bm.free()

    # Cycles shader replicating Web trajectoryRibbon.ts:
    # feathered outer edge (|2v-1| > 0.72 -> 0), restrained cobalt/sky core, parabolic travelling pulse,
    # and clean ahead-only window (fading in right ahead of robot, zero clutter behind!).
    mat = bpy.data.materials.new("Web_TrajectoryRibbon_Mat")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    tc = nt.nodes.new("ShaderNodeTexCoord")
    sep_uv = nt.nodes.new("ShaderNodeSeparateXYZ")
    nt.links.new(tc.outputs["UV"], sep_uv.inputs["Vector"])

    val_cur_s = nt.nodes.new("ShaderNodeValue")
    val_cur_s.name = "CurrentS"
    val_cur_s.outputs[0].default_value = 0.0

    val_phase = nt.nodes.new("ShaderNodeValue")
    val_phase.name = "PulsePhase"
    val_phase.outputs[0].default_value = 0.0

    # ahead = u - current_s
    sub_ahead = nt.nodes.new("ShaderNodeMath")
    sub_ahead.operation = "SUBTRACT"
    nt.links.new(sep_uv.outputs["X"], sub_ahead.inputs[0])
    nt.links.new(val_cur_s.outputs[0], sub_ahead.inputs[1])

    # Fade in smoothly ahead of ThunderV4's front legs [0.35 m .. 0.95 m]
    mr_in = nt.nodes.new("ShaderNodeMapRange")
    mr_in.clamp = True
    mr_in.interpolation_type = "SMOOTHSTEP"
    mr_in.inputs["From Min"].default_value = 0.32
    mr_in.inputs["From Max"].default_value = 0.95
    mr_in.inputs["To Min"].default_value = 0.0
    mr_in.inputs["To Max"].default_value = 1.0
    nt.links.new(sub_ahead.outputs["Value"], mr_in.inputs["Value"])

    # Clean ahead-only window [8.5 m .. 15.0 m] -> 0.0 so return-home tracks NEVER cross/overlap in Lobby!
    mr_far = nt.nodes.new("ShaderNodeMapRange")
    mr_far.clamp = True
    mr_far.interpolation_type = "SMOOTHSTEP"
    mr_far.inputs["From Min"].default_value = 8.5
    mr_far.inputs["From Max"].default_value = 15.0
    mr_far.inputs["To Min"].default_value = 1.0
    mr_far.inputs["To Max"].default_value = 0.0
    nt.links.new(sub_ahead.outputs["Value"], mr_far.inputs["Value"])

    ahead_mask = nt.nodes.new("ShaderNodeMath")
    ahead_mask.operation = "MULTIPLY"
    nt.links.new(mr_in.outputs["Result"], ahead_mask.inputs[0])
    nt.links.new(mr_far.outputs["Result"], ahead_mask.inputs[1])

    ribbon_mask = ahead_mask
    if mode == "explore":
        # Subtle trailing explored wake behind robot [-10.0m .. -0.35m] so finale frames show explored path cleanly
        tr_far = nt.nodes.new("ShaderNodeMapRange")
        tr_far.clamp = True
        tr_far.interpolation_type = "SMOOTHSTEP"
        tr_far.inputs["From Min"].default_value = -10.5
        tr_far.inputs["From Max"].default_value = -1.2
        tr_far.inputs["To Min"].default_value = 0.0
        tr_far.inputs["To Max"].default_value = 0.52
        nt.links.new(sub_ahead.outputs["Value"], tr_far.inputs["Value"])

        tr_near = nt.nodes.new("ShaderNodeMapRange")
        tr_near.clamp = True
        tr_near.interpolation_type = "SMOOTHSTEP"
        tr_near.inputs["From Min"].default_value = -0.85
        tr_near.inputs["From Max"].default_value = -0.28
        tr_near.inputs["To Min"].default_value = 1.0
        tr_near.inputs["To Max"].default_value = 0.0
        nt.links.new(sub_ahead.outputs["Value"], tr_near.inputs["Value"])

        trail_mask = nt.nodes.new("ShaderNodeMath")
        trail_mask.operation = "MULTIPLY"
        nt.links.new(tr_far.outputs["Result"], trail_mask.inputs[0])
        nt.links.new(tr_near.outputs["Result"], trail_mask.inputs[1])

        ribbon_mask = nt.nodes.new("ShaderNodeMath")
        ribbon_mask.operation = "MAXIMUM"
        nt.links.new(ahead_mask.outputs["Value"], ribbon_mask.inputs[0])
        nt.links.new(trail_mask.outputs["Value"], ribbon_mask.inputs[1])

    # Across-width coordinate: abs_v = |2*v - 1| in [0, 1]
    mul_v2 = nt.nodes.new("ShaderNodeMath")
    mul_v2.operation = "MULTIPLY"
    mul_v2.inputs[1].default_value = 2.0
    nt.links.new(sep_uv.outputs["Y"], mul_v2.inputs[0])
    sub_v1 = nt.nodes.new("ShaderNodeMath")
    sub_v1.operation = "SUBTRACT"
    sub_v1.inputs[1].default_value = 1.0
    nt.links.new(mul_v2.outputs["Value"], sub_v1.inputs[0])
    abs_v = nt.nodes.new("ShaderNodeMath")
    abs_v.operation = "ABSOLUTE"
    nt.links.new(sub_v1.outputs["Value"], abs_v.inputs[0])

    # Feathered soft edge: 1 inside |vSide| <= 0.65, smoothly 0 at 1.0
    edge_feather = nt.nodes.new("ShaderNodeMapRange")
    edge_feather.clamp = True
    edge_feather.interpolation_type = "SMOOTHSTEP"
    edge_feather.inputs["From Min"].default_value = 0.62
    edge_feather.inputs["From Max"].default_value = 1.0
    edge_feather.inputs["To Min"].default_value = 1.0
    edge_feather.inputs["To Max"].default_value = 0.0
    nt.links.new(abs_v.outputs["Value"], edge_feather.inputs["Value"])

    # Center spine glow: (1 - abs_v)^2
    inv_v = nt.nodes.new("ShaderNodeMath")
    inv_v.operation = "SUBTRACT"
    inv_v.inputs[0].default_value = 1.0
    nt.links.new(abs_v.outputs["Value"], inv_v.inputs[1])
    spine = nt.nodes.new("ShaderNodeMath")
    spine.operation = "POWER"
    spine.inputs[1].default_value = 2.2
    nt.links.new(inv_v.outputs["Value"], spine.inputs[0])

    # Parabolic travelling crescent pulse: sin((u - phase - 0.22 * abs_v^2) * 2*pi / 3.4)
    abs_v2 = nt.nodes.new("ShaderNodeMath")
    abs_v2.operation = "POWER"
    abs_v2.inputs[1].default_value = 2.0
    nt.links.new(abs_v.outputs["Value"], abs_v2.inputs[0])
    parab = nt.nodes.new("ShaderNodeMath")
    parab.operation = "MULTIPLY"
    parab.inputs[1].default_value = 0.26
    nt.links.new(abs_v2.outputs["Value"], parab.inputs[0])

    u_minus_phase = nt.nodes.new("ShaderNodeMath")
    u_minus_phase.operation = "SUBTRACT"
    nt.links.new(sep_uv.outputs["X"], u_minus_phase.inputs[0])
    nt.links.new(val_phase.outputs[0], u_minus_phase.inputs[1])

    wave_pos = nt.nodes.new("ShaderNodeMath")
    wave_pos.operation = "SUBTRACT"
    nt.links.new(u_minus_phase.outputs["Value"], wave_pos.inputs[0])
    nt.links.new(parab.outputs["Value"], wave_pos.inputs[1])

    wave_freq = nt.nodes.new("ShaderNodeMath")
    wave_freq.operation = "MULTIPLY"
    wave_freq.inputs[1].default_value = (2.0 * math.pi) / 3.4
    nt.links.new(wave_pos.outputs["Value"], wave_freq.inputs[0])

    wave_sin = nt.nodes.new("ShaderNodeMath")
    wave_sin.operation = "SINE"
    nt.links.new(wave_freq.outputs["Value"], wave_sin.inputs[0])

    pulse_band = nt.nodes.new("ShaderNodeMapRange")
    pulse_band.clamp = True
    pulse_band.interpolation_type = "SMOOTHSTEP"
    pulse_band.inputs["From Min"].default_value = 0.55
    pulse_band.inputs["From Max"].default_value = 1.0
    pulse_band.inputs["To Min"].default_value = 0.0
    pulse_band.inputs["To Max"].default_value = 1.0
    nt.links.new(wave_sin.outputs["Value"], pulse_band.inputs["Value"])

    # Color ramp: refined Web cobalt #1d4ed8 -> sky #3b82f6 -> soft sky shimmer #93c5fd (never harsh clipped white!)
    col_core = nt.nodes.new("ShaderNodeMix")
    col_core.data_type = "RGBA"
    col_core.inputs["A"].default_value = (0.018, 0.12, 0.68, 1.0)
    col_core.inputs["B"].default_value = (0.06, 0.34, 0.94, 1.0)
    nt.links.new(spine.outputs["Value"], col_core.inputs["Factor"])

    col_pulse = nt.nodes.new("ShaderNodeMix")
    col_pulse.data_type = "RGBA"
    col_pulse.inputs["B"].default_value = (0.28, 0.68, 0.98, 1.0)
    nt.links.new(pulse_band.outputs["Result"], col_pulse.inputs["Factor"])
    nt.links.new(col_core.outputs["Result"], col_pulse.inputs["A"])

    # Restrained projected floor-light opacity so real wood/terrazzo & contact shadows dominate cleanly
    op1 = nt.nodes.new("ShaderNodeMath")
    op1.operation = "MULTIPLY_ADD"
    op1.inputs[1].default_value = 0.09
    op1.inputs[2].default_value = 0.13
    nt.links.new(spine.outputs["Value"], op1.inputs[0])

    op2 = nt.nodes.new("ShaderNodeMath")
    op2.operation = "MULTIPLY_ADD"
    op2.inputs[1].default_value = 0.07
    nt.links.new(pulse_band.outputs["Result"], op2.inputs[0])
    nt.links.new(op1.outputs["Value"], op2.inputs[2])

    op3 = nt.nodes.new("ShaderNodeMath")
    op3.operation = "MULTIPLY"
    nt.links.new(op2.outputs["Value"], op3.inputs[0])
    nt.links.new(edge_feather.outputs["Result"], op3.inputs[1])

    final_alpha = nt.nodes.new("ShaderNodeMath")
    final_alpha.operation = "MULTIPLY"
    nt.links.new(op3.outputs["Value"], final_alpha.inputs[0])
    nt.links.new(ribbon_mask.outputs["Value"], final_alpha.inputs[1])

    # Restrained silk emission 0.68 + 0.28 * pulse (never blows out to white under AgX!)
    em_str = nt.nodes.new("ShaderNodeMath")
    em_str.operation = "MULTIPLY_ADD"
    em_str.inputs[1].default_value = 0.28
    em_str.inputs[2].default_value = 0.68
    nt.links.new(pulse_band.outputs["Result"], em_str.inputs[0])

    em = nt.nodes.new("ShaderNodeEmission")
    nt.links.new(col_pulse.outputs["Result"], em.inputs["Color"])
    nt.links.new(em_str.outputs["Value"], em.inputs["Strength"])

    transp = nt.nodes.new("ShaderNodeBsdfTransparent")
    mix = nt.nodes.new("ShaderNodeMixShader")
    nt.links.new(final_alpha.outputs["Value"], mix.inputs["Fac"])
    nt.links.new(transp.outputs["BSDF"], mix.inputs[1])
    nt.links.new(em.outputs["Emission"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])

    mesh.materials.append(mat)
    obj = bpy.data.objects.new("Web_TrajectoryRibbon", mesh)
    obj.visible_shadow = False
    obj.visible_diffuse = False
    obj.visible_glossy = True
    col_fx.objects.link(obj)
    return obj, val_cur_s, val_phase


def make_translucent_ring_mat(name: str, rgb: tuple[float, float, float], alpha: float, emission: float = 1.2) -> bpy.types.Material:
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    tr = nt.nodes.new("ShaderNodeBsdfTransparent")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*rgb, 1.0)
    em.inputs["Strength"].default_value = emission
    mix = nt.nodes.new("ShaderNodeMixShader")
    mix.inputs["Fac"].default_value = alpha
    nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
    nt.links.new(em.outputs["Emission"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
    return mat


def make_pin_head_mat(name: str, rgb: tuple[float, float, float]) -> bpy.types.Material:
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.16
    bsdf.inputs["Coat Weight"].default_value = 0.85
    bsdf.inputs["Coat Roughness"].default_value = 0.05
    bsdf.inputs["Emission Color"].default_value = (*rgb, 1.0)
    bsdf.inputs["Emission Strength"].default_value = 0.65
    return mat


def make_annulus_mesh(name: str, r_in: float, r_out: float, segs: int = 48, dashed: bool = False) -> bpy.types.Mesh:
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    for i in range(segs):
        if dashed and (i % 2 == 1):
            continue
        a0 = 2.0 * math.pi * (i / segs)
        a1 = 2.0 * math.pi * ((i + 1) / segs)
        v0 = bm.verts.new((r_in * math.cos(a0), r_in * math.sin(a0), 0.0))
        v1 = bm.verts.new((r_out * math.cos(a0), r_out * math.sin(a0), 0.0))
        v2 = bm.verts.new((r_out * math.cos(a1), r_out * math.sin(a1), 0.0))
        v3 = bm.verts.new((r_in * math.cos(a1), r_in * math.sin(a1), 0.0))
        bm.faces.new((v0, v1, v2, v3))
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def build_web_waypoints_and_robot_ring(
    waypoints: list[dict[str, Any]],
    col_fx: bpy.types.Collection,
) -> tuple[list[dict[str, Any]], bpy.types.Object, dict[str, bpy.types.Material]]:
    """1:1 Web goalMarker.ts slender waypoint pins + robotFxLayer.ts quiet footprint ring."""
    blue_rgb = (0.04, 0.24, 0.90)   # #2563eb linear
    green_rgb = (0.015, 0.56, 0.28)  # #059669 linear
    sky_rgb = (0.14, 0.52, 0.98)     # #38bdf8 linear
    white_rgb = (0.95, 0.97, 1.0)

    fx_mats = {
        "ring_pending": make_translucent_ring_mat("Web_WP_RingPending", blue_rgb, alpha=0.52, emission=1.3),
        "ring_reached": make_translucent_ring_mat("Web_WP_RingReached", green_rgb, alpha=0.52, emission=1.3),
        "fill_pending": make_translucent_ring_mat("Web_WP_FillPending", blue_rgb, alpha=0.07, emission=1.0),
        "fill_reached": make_translucent_ring_mat("Web_WP_FillReached", green_rgb, alpha=0.07, emission=1.0),
        "head_pending": make_pin_head_mat("Web_WP_HeadPending", blue_rgb),
        "head_reached": make_pin_head_mat("Web_WP_HeadReached", green_rgb),
        "stem": make_pin_head_mat("Web_WP_Stem", (0.72, 0.78, 0.86)),
        "white_halo": make_translucent_ring_mat("Web_WP_WhiteHalo", white_rgb, alpha=0.92, emission=1.8),
        "robot_ring": make_translucent_ring_mat("Web_Robot_Ring", sky_rgb, alpha=0.34, emission=1.25),
    }

    # Sleek architectural floor-projected Web waypoint geometry (zero bulky vertical lollipop sticks!)
    m_tol_ring = make_annulus_mesh("Web_WP_TolRing", 0.425, 0.450, segs=48, dashed=True)
    m_tol_fill = make_annulus_mesh("Web_WP_TolFill", 0.11, 0.425, segs=40, dashed=False)
    m_bull = make_annulus_mesh("Web_WP_Bull", 0.055, 0.095, segs=32, dashed=False)
    m_dot = make_annulus_mesh("Web_WP_Dot", 0.0, 0.032, segs=24, dashed=False)
    m_hover = make_annulus_mesh("Web_WP_HoverRing", 0.135, 0.152, segs=36, dashed=False)
    m_tgt_outer = make_annulus_mesh("Web_Tgt_Outer", 0.49, 0.535, segs=48, dashed=True)
    m_tgt_inner = make_annulus_mesh("Web_Tgt_Inner", 0.22, 0.255, segs=40, dashed=False)
    m_tgt_fill = make_annulus_mesh("Web_Tgt_Fill", 0.08, 0.49, segs=40, dashed=False)
    m_tgt_halo = make_annulus_mesh("Web_Tgt_Halo", 0.30, 0.34, segs=48, dashed=False)

    for m in (m_tol_ring, m_tol_fill, m_bull, m_dot, m_hover, m_tgt_outer, m_tgt_inner, m_tgt_fill, m_tgt_halo):
        m.materials.append(fx_mats["ring_pending"])

    amber_rgb = (0.96, 0.48, 0.04)  # Target candidate pulse amber
    emerald_rgb = (0.02, 0.68, 0.34)  # Confirmed target lock emerald

    def make_wp_anim_mat(
        mname: str,
        col_a: tuple[float, float, float],
        col_b: tuple[float, float, float],
        alpha: float,
        emission: float,
        use_detect_pulse: bool = False,
    ) -> tuple[bpy.types.Material, bpy.types.Node, bpy.types.Node | None, bpy.types.Node | None]:
        mat = bpy.data.materials.new(mname)
        mat.use_nodes = True
        nt = mat.node_tree
        nt.nodes.clear()
        out = nt.nodes.new("ShaderNodeOutputMaterial")
        val_r = nt.nodes.new("ShaderNodeValue")
        val_r.name = "Reached"
        val_r.outputs[0].default_value = 0.0
        cmix = nt.nodes.new("ShaderNodeMix")
        cmix.data_type = "RGBA"
        cmix.inputs["A"].default_value = (*col_a, 1.0)
        cmix.inputs["B"].default_value = (*col_b, 1.0)
        nt.links.new(val_r.outputs[0], cmix.inputs["Factor"])
        tr = nt.nodes.new("ShaderNodeBsdfTransparent")
        em = nt.nodes.new("ShaderNodeEmission")
        nt.links.new(cmix.outputs["Result"], em.inputs["Color"])
        smix = nt.nodes.new("ShaderNodeMixShader")
        val_d = None
        val_p = None
        if use_detect_pulse:
            val_d = nt.nodes.new("ShaderNodeValue")
            val_d.name = "Detected"
            val_d.outputs[0].default_value = 1.0
            val_p = nt.nodes.new("ShaderNodeValue")
            val_p.name = "Pulse"
            val_p.outputs[0].default_value = 1.0
            em_mul = nt.nodes.new("ShaderNodeMath")
            em_mul.operation = "MULTIPLY"
            em_mul.inputs[1].default_value = emission
            nt.links.new(val_p.outputs[0], em_mul.inputs[0])
            nt.links.new(em_mul.outputs["Value"], em.inputs["Strength"])

            alpha_map = nt.nodes.new("ShaderNodeMapRange")
            alpha_map.inputs["From Min"].default_value = 0.0
            alpha_map.inputs["From Max"].default_value = 1.0
            alpha_map.inputs["To Min"].default_value = alpha * 0.14
            alpha_map.inputs["To Max"].default_value = alpha
            nt.links.new(val_d.outputs[0], alpha_map.inputs["Value"])
            nt.links.new(alpha_map.outputs["Result"], smix.inputs["Fac"])
        else:
            em.inputs["Strength"].default_value = emission
            smix.inputs["Fac"].default_value = alpha
        nt.links.new(tr.outputs["BSDF"], smix.inputs[1])
        nt.links.new(em.outputs["Emission"], smix.inputs[2])
        nt.links.new(smix.outputs["Shader"], out.inputs["Surface"])
        return mat, val_r, val_d, val_p

    wp_records = []
    for wp in waypoints:
        wx, wy, wz = wp["xyz"]
        kind = wp.get("kind", "waypoint")
        tag = f"WP_{wp['index']}_{wp['id']}"

        def add_part(
            suffix: str,
            mdata: bpy.types.Mesh,
            loc: tuple[float, float, float],
            sc=(1.0, 1.0, 1.0),
            mat=None,
            prefix: str = tag,
        ):
            o = bpy.data.objects.new(f"{prefix}_{suffix}", mdata)
            o.location = loc
            o.scale = sc
            o.visible_shadow = False
            o.visible_diffuse = False
            col_fx.objects.link(o)
            o.material_slots[0].link = "OBJECT"
            o.material_slots[0].material = mat
            return o

        if kind == "target":
            rmat, rval, dval, pval = make_wp_anim_mat(f"{tag}_RingMat", amber_rgb, emerald_rgb, alpha=0.68, emission=1.7, use_detect_pulse=True)
            fmat, fval, dfval, pfval = make_wp_anim_mat(f"{tag}_FillMat", amber_rgb, emerald_rgb, alpha=0.11, emission=1.1, use_detect_pulse=True)
            t3d = wp.get("target_3d") or [wx, wy, wz + 0.35]
            halo_z = max(wz + 0.68, float(t3d[2]) + 0.42)
            add_part("tgt_outer", m_tgt_outer, (wx, wy, wz + 0.014), mat=rmat)
            add_part("tgt_fill", m_tgt_fill, (wx, wy, wz + 0.011), mat=fmat)
            add_part("tgt_inner", m_tgt_inner, (wx, wy, wz + 0.015), mat=rmat)
            add_part("tgt_halo", m_tgt_halo, (float(t3d[0]), float(t3d[1]), halo_z), mat=rmat)
            add_part("tgt_dot", m_bull, (wx, wy, wz + 0.016), mat=fx_mats["white_halo"])
            wp_records.append(
                {
                    "kind": "target",
                    "detected_t": float(wp.get("detected_t", 0.0)),
                    "reached_t": float(wp["reached_t"]),
                    "val_nodes": [rval, fval],
                    "det_nodes": [dval, dfval],
                    "pulse_nodes": [pval, pfval],
                }
            )
        else:
            ring_alpha = 0.38 if kind == "checkpoint" else 0.52
            fill_alpha = 0.045 if kind == "checkpoint" else 0.065
            rmat, rval, _, _ = make_wp_anim_mat(f"{tag}_RingMat", blue_rgb, green_rgb, alpha=ring_alpha, emission=1.25)
            fmat, fval, _, _ = make_wp_anim_mat(f"{tag}_FillMat", blue_rgb, green_rgb, alpha=fill_alpha, emission=1.0)
            add_part("ring", m_tol_ring, (wx, wy, wz + 0.012), mat=rmat)
            add_part("fill", m_tol_fill, (wx, wy, wz + 0.011), mat=fmat)
            add_part("bull", m_bull, (wx, wy, wz + 0.013), mat=rmat)
            add_part("dot", m_dot, (wx, wy, wz + 0.014), mat=fx_mats["white_halo"])
            add_part("hover", m_hover, (wx, wy, wz + 0.045), mat=rmat)
            wp_records.append(
                {
                    "kind": kind,
                    "reached_t": float(wp["reached_t"]),
                    "val_nodes": [rval, fval],
                    "det_nodes": [],
                    "pulse_nodes": [],
                }
            )

    # Robot quiet sky-blue footprint ring (robotFxLayer.ts)
    m_rr = make_annulus_mesh("Web_RobotFootprintRing", 0.360, 0.388, segs=48, dashed=False)
    m_rr.materials.append(fx_mats["robot_ring"])
    robot_ring = bpy.data.objects.new("Web_RobotFootprintRing", m_rr)
    robot_ring.visible_shadow = False
    robot_ring.visible_diffuse = False
    col_fx.objects.link(robot_ring)
    return wp_records, robot_ring, fx_mats


def update_web_fx(
    state: dict[str, Any],
    val_cur_s: bpy.types.Node,
    val_phase: bpy.types.Node,
    wp_records: list[dict[str, Any]],
    robot_ring: bpy.types.Object,
    fx_mats: dict[str, bpy.types.Material],
) -> None:
    t = float(state["t"])
    val_cur_s.outputs[0].default_value = float(state["path_s"])
    val_phase.outputs[0].default_value = t * 1.9

    rx, ry, _ = state["robot_xyz"]
    # Keep robot ring right on floor plane (0.12 m on server room platform, smoothly interpolated on ramp)
    fz = 0.0
    if 20.1 <= rx <= 31.9 and ry >= 37.95:
        fz = 0.12
    elif 24.4 <= rx <= 27.6 and 35.9 <= ry < 37.95:
        fz = 0.12 * max(0.0, min(1.0, (ry - 35.9) / 2.05))
    robot_ring.location = (rx, ry, fz + 0.011)

    pulse = 0.78 + 0.22 * math.sin(t * 3.8)
    for rec in wp_records:
        v = 1.0 if t >= rec["reached_t"] else 0.0
        for vn in rec["val_nodes"]:
            vn.outputs[0].default_value = v
        d = 1.0 if t >= rec.get("detected_t", 0.0) else 0.0
        for dn in rec.get("det_nodes", []):
            dn.outputs[0].default_value = d
        for pn in rec.get("pulse_nodes", []):
            pn.outputs[0].default_value = pulse


def setup_camera(scene: bpy.types.Scene) -> bpy.types.Object:
    cdata = bpy.data.cameras.new("CinemaCam")
    cdata.sensor_width = 36.0
    cdata.clip_start = 0.08
    cdata.clip_end = 250.0
    cdata.dof.use_dof = True
    cdata.dof.aperture_fstop = 5.6
    cobj = bpy.data.objects.new("CinemaCam", cdata)
    scene.collection.objects.link(cobj)
    scene.camera = cobj
    return cobj


def aim_camera(cam: bpy.types.Object, pos: list[float], target: list[float], lens_mm: float) -> None:
    p = Vector(pos)
    t = Vector(target)
    direction = t - p
    cam.location = p
    cam.rotation_mode = "QUATERNION"
    cam.rotation_quaternion = direction.to_track_quat("-Z", "Y")
    cam.data.lens = lens_mm
    cam.data.dof.focus_distance = max(1.2, direction.length)


def main() -> None:
    args = parse_args()
    bundle = json.loads(args.bundle.read_text(encoding="utf-8"))
    world_xml = pathlib.Path(bundle["world_xml"])
    world_dir = pathlib.Path(bundle["world_dir"])

    clear_scene()
    scene = bpy.context.scene
    is_explore = bundle.get("mode", "tour") == "explore"
    configure_cycles(scene, args.width, args.height, args.samples, motion_blur=(args.mode == "video" and not is_explore))
    build_nishita_world(scene)

    col_world = bpy.data.collections.new("Office_3000m2")
    col_lights = bpy.data.collections.new("Office_Lights")
    col_robot = bpy.data.collections.new("ThunderV4")
    col_fx = bpy.data.collections.new("Web_Nav_FX")
    for c in (col_world, col_lights, col_robot, col_fx):
        scene.collection.children.link(c)

    import_office_world(world_xml, world_dir, col_world, col_lights)
    resolved_rig = discover_r35_rig(args.r35_rig)
    if resolved_rig is not None:
        print(f"[Robot] Using R35 rig: {resolved_rig}")
    else:
        print("[Robot] thunder_r35_rig.blend not found; falling back to ThunderV4 STL links")
    robot_objs = import_thunderv4(bundle["robot_links"], col_robot, r35_rig=resolved_rig)
    _, val_cur_s, val_phase = build_web_trajectory_ribbon(
        bundle["path_points"], bundle["path_s"], col_fx, mode=bundle.get("mode", "tour")
    )
    wp_records, robot_ring, fx_mats = build_web_waypoints_and_robot_ring(bundle["waypoints"], col_fx)
    cam = setup_camera(scene)

    args.out_dir.mkdir(parents=True, exist_ok=True)

    if args.save_blend:
        args.save_blend.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(args.save_blend))

    if args.mode == "stills":
        stills = bundle["hero_stills"]
        if args.shot_filter:
            wanted = set(args.shot_filter.split(","))
            stills = [s for s in stills if s["id"] in wanted]
        t_all = time.perf_counter()
        for shot in stills:
            st = shot["state"]
            apply_robot_pose(robot_objs, st["poses"])
            update_web_fx(st, val_cur_s, val_phase, wp_records, robot_ring, fx_mats)
            aim_camera(cam, shot["cam_pos"], shot["cam_target"], float(shot["lens_mm"]))
            out_png = args.out_dir / f"{shot['id']}.png"
            scene.render.filepath = str(out_png)
            ts = time.perf_counter()
            bpy.ops.render.render(write_still=True)
            print(f"[Still] {shot['id']} rendered in {time.perf_counter() - ts:.2f}s -> {out_png}")
        print(f"[Done] Rendered {len(stills)} hero stills in {time.perf_counter() - t_all:.1f}s")
    else:
        frames = bundle["video_frames"]
        s_idx = max(0, args.start_frame)
        e_idx = len(frames) if args.end_frame < 0 else min(len(frames), args.end_frame)
        t_key = time.perf_counter()
        # Keyframe every dynamic channel onto Blender's timeline so Cycles OptiX persistent_data keeps
        # all 3,254 static meshes + 303 PBR textures pinned in RTX VRAM across the ENTIRE movie!
        for idx in range(s_idx, e_idx):
            fr = frames[idx]
            st = fr["state"]
            apply_robot_pose(robot_objs, st["poses"])
            update_web_fx(st, val_cur_s, val_phase, wp_records, robot_ring, fx_mats)
            aim_camera(cam, fr["cam_pos"], fr["cam_target"], float(fr["lens_mm"]))

            for obj in robot_objs.values():
                obj.keyframe_insert(data_path="location", frame=idx)
                obj.keyframe_insert(data_path="rotation_quaternion", frame=idx)
            robot_ring.keyframe_insert(data_path="location", frame=idx)
            cam.keyframe_insert(data_path="location", frame=idx)
            cam.keyframe_insert(data_path="rotation_quaternion", frame=idx)
            cam.data.keyframe_insert(data_path="lens", frame=idx)
            cam.data.dof.keyframe_insert(data_path="focus_distance", frame=idx)
            val_cur_s.outputs[0].keyframe_insert(data_path="default_value", frame=idx)
            val_phase.outputs[0].keyframe_insert(data_path="default_value", frame=idx)
            for rec in wp_records:
                for vn in rec["val_nodes"]:
                    vn.outputs[0].keyframe_insert(data_path="default_value", frame=idx)
                for dn in rec.get("det_nodes", []):
                    dn.outputs[0].keyframe_insert(data_path="default_value", frame=idx)
                for pn in rec.get("pulse_nodes", []):
                    pn.outputs[0].keyframe_insert(data_path="default_value", frame=idx)

        # Keep camera/clip cuts crisp (constant interpolation right across clip jumps)
        cut_prev_frames = {
            float(idx - 1)
            for idx in range(s_idx + 1, e_idx)
            if frames[idx].get("clip_id") != frames[idx - 1].get("clip_id")
        }
        if cut_prev_frames:
            anim_targets = [*list(robot_objs.values()), cam, cam.data, cam.data.dof, robot_ring]
            for tgt_id in anim_targets:
                ad = getattr(tgt_id, "animation_data", None)
                if ad and ad.action and ad.action.fcurves:
                    for fcu in ad.action.fcurves:
                        for kp in fcu.keyframe_points:
                            if round(kp.co.x) in cut_prev_frames:
                                kp.interpolation = "CONSTANT"
        print(f"[Video] Keyframed {e_idx - s_idx} frames in {time.perf_counter() - t_key:.2f}s; starting OptiX animation render...")

        scene.frame_start = s_idx
        scene.frame_end = e_idx - 1
        scene.frame_step = 1
        scene.render.filepath = str(args.out_dir / "frame_#####")
        t_all = time.perf_counter()
        bpy.ops.render.render(animation=True)
        elapsed = time.perf_counter() - t_all
        n_done = max(1, e_idx - s_idx)
        print(f"[Done] Rendered {n_done} video frames in {elapsed:.1f}s ({elapsed/n_done:.2f}s/f) -> {args.out_dir}")


if __name__ == "__main__":
    main()
