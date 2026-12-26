"""Procedural Blender 4.5 Cycles synthetic glass dataset generator for low-mounted robots.

Generates paired photorealistic RGB images (`rgb/*.png`), pixel-perfect binary
glass masks (`mask/*.png`, 0=non-glass, 255=glass), and `metadata.jsonl` across
6 commercial building archetypes tailored to quadruped robots (Go2 / DOSO camera
height 0.36-0.58 m, pitch -22 to +12 deg):
  1. frameless_double_door : DOSO-style frameless tempered double doors, H-handles,
                             floor patch hinges, bright porcelain floor + LED glare
  2. open_frameless_door   : Same doors swung open (side glass leaves visible, clear
                             center doorway + intense floor LED glare)
  3. framed_corridor       : Aluminum-framed office glass partition corridor + chairs/desks
  4. dark_lobby_reflection : Night / dim reflective lobby glass with strong interior reflection
  5. stairwell_glass       : Multi-level staircase + glass balustrade / curtain wall
  6. hard_negative_glare   : Zero-glass open corridor / glossy marble floor + LED glare (mask=0)

Run inside Blender 4.5 headless (or via GemCAD `blender_studio_render`):
  blender --background --python tools/glass_dataset/synth_blender_glass.py -- \
      --out test_results/glass/synthetic_samples/blender_cycles --count 24 --seed 42
"""

from __future__ import annotations

import json
import math
import os
import random
import sys
from pathlib import Path

import bpy
from mathutils import Euler, Vector


def _parse_args() -> dict:
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    cfg = {
        "out": os.environ.get(
            "GLASS_SYNTH_OUT",
            r"d:\inovxio\brain\lingtu\third_party\research\glass\datasets\lingtu_glass_train_v1\blender_cycles_12arch",
        ),
        "count": int(os.environ.get("GLASS_SYNTH_COUNT", "504")),
        "seed": int(os.environ.get("GLASS_SYNTH_SEED", "2028")),
        "width": int(os.environ.get("GLASS_SYNTH_W", "640")),
        "height": int(os.environ.get("GLASS_SYNTH_H", "480")),
        "samples": int(os.environ.get("GLASS_SYNTH_SAMPLES", "14")),
    }
    i = 0
    while i < len(argv):
        k = argv[i]
        if k == "--out" and i + 1 < len(argv):
            cfg["out"] = argv[i + 1]
            i += 2
        elif k == "--count" and i + 1 < len(argv):
            cfg["count"] = int(argv[i + 1])
            i += 2
        elif k == "--seed" and i + 1 < len(argv):
            cfg["seed"] = int(argv[i + 1])
            i += 2
        elif k == "--width" and i + 1 < len(argv):
            cfg["width"] = int(argv[i + 1])
            i += 2
        elif k == "--height" and i + 1 < len(argv):
            cfg["height"] = int(argv[i + 1])
            i += 2
        elif k == "--samples" and i + 1 < len(argv):
            cfg["samples"] = int(argv[i + 1])
            i += 2
        else:
            i += 1
    return cfg


def _configure_cycles(scene, width: int, height: int, samples: int) -> str:
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = width
    scene.render.resolution_y = height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.03
    scene.cycles.max_bounces = 8
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 8
    scene.cycles.transparent_max_bounces = 8
    scene.cycles.sample_clamp_indirect = 8.0
    try:
        scene.cycles.use_denoising = True
    except Exception:
        pass

    # Prefer RTX GPU (OPTIX -> CUDA -> HIP) when available, fall back to CPU.
    used_device = "CPU"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for dev_type in ("OPTIX", "CUDA", "HIP"):
            try:
                prefs.compute_device_type = dev_type
                prefs.get_devices()
                gpus = [d for d in prefs.devices if d.type == dev_type]
                if gpus:
                    for d in prefs.devices:
                        d.use = d.type == dev_type
                    scene.cycles.device = "GPU"
                    used_device = dev_type
                    break
            except Exception:
                continue
    except Exception:
        pass
    if used_device == "CPU":
        scene.cycles.device = "CPU"
    return used_device


def _clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def _set_input(node, names: tuple[str, ...], val) -> None:
    for n in names:
        if n in node.inputs:
            node.inputs[n].default_value = val
            return


def _make_principled(
    name: str,
    color: tuple[float, float, float, float],
    roughness: float = 0.45,
    metallic: float = 0.0,
    coat: float = 0.0,
    spec: float = 0.5,
):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    _set_input(bsdf, ("Base Color",), color)
    _set_input(bsdf, ("Roughness",), roughness)
    _set_input(bsdf, ("Metallic",), metallic)
    _set_input(bsdf, ("Coat Weight", "Clearcoat"), coat)
    _set_input(bsdf, ("Specular IOR Level", "Specular"), spec)
    return mat


def _make_porcelain_tile_mat(
    name: str,
    base_rgb: tuple[float, float, float],
    grout_rgb: tuple[float, float, float],
    roughness: float,
    tile_scale: float = 1.6,
):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    tex_coord = nt.nodes.new("ShaderNodeTexCoord")
    brick = nt.nodes.new("ShaderNodeTexBrick")
    brick.offset = 0.0
    brick.inputs["Color1"].default_value = (*base_rgb, 1.0)
    brick.inputs["Color2"].default_value = (
        max(0.0, base_rgb[0] * 0.96),
        max(0.0, base_rgb[1] * 0.96),
        max(0.0, base_rgb[2] * 0.96),
        1.0,
    )
    brick.inputs["Mortar"].default_value = (*grout_rgb, 1.0)
    brick.inputs["Scale"].default_value = tile_scale
    brick.inputs["Mortar Size"].default_value = 0.008
    brick.inputs["Mortar Smooth"].default_value = 0.1
    brick.inputs["Brick Width"].default_value = 1.0
    brick.inputs["Row Height"].default_value = 1.0
    nt.links.new(tex_coord.outputs["Object"], brick.inputs["Vector"])
    nt.links.new(brick.outputs["Color"], bsdf.inputs["Base Color"])

    # Subtle polished ceramic noise variation on roughness for realistic LED sheen.
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = 4.5
    noise.inputs["Detail"].default_value = 4.0
    mr = nt.nodes.new("ShaderNodeMapRange")
    mr.inputs["From Min"].default_value = 0.25
    mr.inputs["From Max"].default_value = 0.75
    mr.inputs["To Min"].default_value = max(0.02, roughness * 0.65)
    mr.inputs["To Max"].default_value = min(0.60, roughness * 1.45)
    nt.links.new(tex_coord.outputs["Object"], noise.inputs["Vector"])
    nt.links.new(noise.outputs["Fac"], mr.inputs["Value"])
    nt.links.new(mr.outputs["Result"], bsdf.inputs["Roughness"])
    _set_input(bsdf, ("Coat Weight", "Clearcoat"), 0.75 if roughness < 0.14 else 0.15)
    _set_input(bsdf, ("Coat Roughness", "Clearcoat Roughness"), 0.03)
    return mat


def _make_glass_mat(
    name: str,
    tint: tuple[float, float, float] = (0.93, 0.98, 0.96),
    roughness: float = 0.015,
    ior: float = 1.52,
    reflect_boost: float = 0.18,
    frosted: bool = False,
):
    """Physically grounded architectural tempered glass shader.

    Mixes Transparent BSDF + sharp Glossy BSDF via Fresnel + subtle green tint
    so Cycles renders realistic interior reflections, edge sheen, and clean
    background transmission without noisy dark glass artifacts at 28 samples.
    """
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    out = nt.nodes.new("ShaderNodeOutputMaterial")
    mix = nt.nodes.new("ShaderNodeMixShader")
    trans = nt.nodes.new("ShaderNodeBsdfTransparent")
    gloss = nt.nodes.new("ShaderNodeBsdfGlossy")
    fresnel = nt.nodes.new("ShaderNodeFresnel")
    add_r = nt.nodes.new("ShaderNodeMath")
    clamp_r = nt.nodes.new("ShaderNodeClamp")

    trans.inputs["Color"].default_value = (*tint, 1.0)
    gloss.inputs["Color"].default_value = (0.96, 0.99, 1.0, 1.0)
    gloss.inputs["Roughness"].default_value = 0.16 if frosted else roughness
    fresnel.inputs["IOR"].default_value = ior

    add_r.operation = "ADD"
    add_r.inputs[1].default_value = reflect_boost
    clamp_r.inputs["Min"].default_value = 0.06
    clamp_r.inputs["Max"].default_value = 0.78

    nt.links.new(fresnel.outputs["Fac"], add_r.inputs[0])
    nt.links.new(add_r.outputs["Value"], clamp_r.inputs["Value"])
    nt.links.new(clamp_r.outputs["Result"], mix.inputs["Fac"])
    nt.links.new(trans.outputs["BSDF"], mix.inputs[1])
    nt.links.new(gloss.outputs["BSDF"], mix.inputs[2])
    nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
    return mat


def _make_emission_mat(name: str, rgb: tuple[float, float, float], strength: float):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs["Color"].default_value = (*rgb, 1.0)
    em.inputs["Strength"].default_value = strength
    nt.links.new(em.outputs["Emission"], out.inputs["Surface"])
    return mat


def _add_box(name: str, center: tuple[float, float, float], size: tuple[float, float, float], mat, rot_z: float = 0.0):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=center)
    obj = bpy.context.active_object
    obj.name = name
    obj.scale = size
    obj.rotation_euler = (0.0, 0.0, rot_z)
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)
    return obj


def _add_cyl(name: str, center: tuple[float, float, float], radius: float, depth: float, mat, rot=(0.0, 0.0, 0.0)):
    bpy.ops.mesh.primitive_cylinder_add(vertices=18, radius=radius, depth=depth, location=center, rotation=rot)
    obj = bpy.context.active_object
    obj.name = name
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)
    return obj


def _add_area_light(name: str, loc, size_x: float, size_y: float, energy: float, color=(1.0, 0.98, 0.95), rot=(0.0, 0.0, 0.0)):
    ld = bpy.data.lights.new(name=name, type="AREA")
    ld.shape = "RECTANGLE"
    ld.size = size_x
    ld.size_y = size_y
    ld.energy = energy
    ld.color = color
    obj = bpy.data.objects.new(name=name, object_data=ld)
    bpy.context.collection.objects.link(obj)
    obj.location = loc
    obj.rotation_euler = rot
    return obj


def _add_door_leaf_with_handle(
    prefix: str,
    hinge_xy: tuple[float, float],
    width: float,
    height: float,
    thickness: float,
    open_rad: float,
    side_sign: float,
    glass_mat,
    handle_mat,
    metal_mat,
    glass_objs: list,
    add_frost_strip: bool = False,
) -> None:
    """Create a realistic frameless tempered glass door leaf hinged at `hinge_xy`.

    `side_sign = +1` extends along +Y from hinge; `-1` extends along -Y.
    `open_rad` swings the leaf around Z. Includes floor/top stainless patch
    fittings and a matte-black tubular H-handle (NOT labeled as glass!).
    """
    hx, hy = hinge_xy
    # Pivot empty so door + hardware rotate together cleanly.
    piv = bpy.data.objects.new(f"{prefix}_pivot", None)
    bpy.context.collection.objects.link(piv)
    piv.location = (hx, hy, 0.0)
    piv.rotation_euler = (0.0, 0.0, open_rad)

    mid_y = side_sign * (width * 0.5)
    # Glass leaf (starts 1.2 cm off floor for floor-spring clearance)
    leaf = _add_box(f"{prefix}_glass", (0.0, mid_y, height * 0.5 + 0.01), (thickness, width - 0.008, height - 0.015), glass_mat)
    leaf.parent = piv
    glass_objs.append(leaf)

    # Bottom & top stainless steel patch fittings near hinge
    pf_y = side_sign * 0.085
    bot_pf = _add_box(f"{prefix}_patch_bot", (0.0, pf_y, 0.045), (thickness + 0.016, 0.16, 0.065), metal_mat)
    bot_pf.parent = piv
    top_pf = _add_box(f"{prefix}_patch_top", (0.0, pf_y, height - 0.045), (thickness + 0.016, 0.16, 0.065), metal_mat)
    top_pf.parent = piv

    # Matte-black vertical tubular H-handle on both sides of the glass near the latch edge
    handle_y = side_sign * (width - 0.11)
    h_len = 0.85
    h_z = 0.92
    for sx in (-1.0, 1.0):
        bar = _add_cyl(f"{prefix}_hbar_{sx:+.0f}", (sx * 0.055, handle_y, h_z), 0.016, h_len, handle_mat)
        bar.parent = piv
        for sz in (-0.28, 0.28):
            st = _add_cyl(
                f"{prefix}_hst_{sx:+.0f}_{sz:+.2f}",
                (sx * 0.028, handle_y, h_z + sz),
                0.012,
                0.056,
                handle_mat,
                rot=(0.0, math.pi * 0.5, 0.0),
            )
            st.parent = piv

    # Optional faint horizontal safety strip at z ~ 1.05 m (still glass!)
    if add_frost_strip:
        fmat = _make_glass_mat(f"{prefix}_frost", tint=(0.90, 0.93, 0.95), roughness=0.22, reflect_boost=0.35, frosted=True)
        strip = _add_box(f"{prefix}_strip", (0.0, mid_y, 1.05), (thickness + 0.002, width - 0.01, 0.07), fmat)
        strip.parent = piv
        glass_objs.append(strip)


def _build_room_shell(
    rng: random.Random,
    half_w: float,
    x_min: float,
    x_max: float,
    ceil_h: float,
    night: bool,
    glossy_floor: bool,
):
    wall_palettes = [
        (0.58, 0.54, 0.48),  # warm travertine marble
        (0.32, 0.35, 0.39),  # modern dark slate concrete
        (0.68, 0.67, 0.64),  # matte warm architectural gray
        (0.22, 0.28, 0.36),  # deep corporate slate
        (0.54, 0.44, 0.34),  # wood-tone lobby paneling
    ]
    w_rgb = rng.choice(wall_palettes)
    f_rgb = rng.choice([(0.52, 0.50, 0.47), (0.34, 0.36, 0.40), (0.62, 0.60, 0.56), (0.24, 0.25, 0.28)])
    g_rgb = (f_rgb[0] * 0.55, f_rgb[1] * 0.55, f_rgb[2] * 0.55)

    floor_rough = rng.uniform(0.025, 0.07) if glossy_floor else rng.uniform(0.25, 0.45)
    floor_mat = _make_porcelain_tile_mat("FloorTile", f_rgb, g_rgb, floor_rough, tile_scale=rng.uniform(1.2, 2.0))
    wall_mat = _make_principled("WallMat", (*w_rgb, 1.0), roughness=rng.uniform(0.32, 0.65))
    ceil_mat = _make_principled("CeilMat", (0.62, 0.64, 0.66, 1.0), roughness=0.75)
    led_mat = _make_emission_mat(
        "LedPanel",
        (0.95, 0.97, 1.0) if not night else (1.0, 0.88, 0.72),
        rng.uniform(5.0, 9.0) if not night else rng.uniform(2.5, 4.5),
    )

    lx = x_max - x_min
    cx = 0.5 * (x_min + x_max)
    _add_box("Floor", (cx, 0.0, -0.05), (lx + 1.0, 2.0 * half_w + 1.0, 0.10), floor_mat)
    _add_box("Ceiling", (cx, 0.0, ceil_h + 0.05), (lx + 1.0, 2.0 * half_w + 1.0, 0.10), ceil_mat)
    _add_box("WallLeft", (cx, half_w + 0.08, ceil_h * 0.5), (lx + 1.0, 0.16, ceil_h), wall_mat)
    _add_box("WallRight", (cx, -half_w - 0.08, ceil_h * 0.5), (lx + 1.0, 0.16, ceil_h), wall_mat)
    _add_box("WallBack", (x_max + 0.08, 0.0, ceil_h * 0.5), (0.16, 2.0 * half_w + 1.0, ceil_h), wall_mat)
    _add_box("WallBehindCam", (x_min - 0.08, 0.0, ceil_h * 0.5), (0.16, 2.0 * half_w + 1.0, ceil_h), wall_mat)

    # Dark baseboard skirting along side walls for grounded architectural contrast
    skirt_mat = _make_principled("Skirting", (0.09, 0.10, 0.11, 1.0), roughness=0.35, metallic=0.2)
    _add_box("SkirtL", (cx, half_w - 0.01, 0.06), (lx, 0.02, 0.12), skirt_mat)
    _add_box("SkirtR", (cx, -half_w + 0.01, 0.06), (lx, 0.02, 0.12), skirt_mat)

    # Recessed ceiling LED panel grid (balanced exposure so porcelain glare pops without washout)
    x_led = x_min + 1.3
    idx = 0
    while x_led < x_max - 0.8:
        for ly in (-half_w * 0.46, half_w * 0.46):
            _add_box(f"Led_{idx}", (x_led, ly, ceil_h - 0.01), (0.55, 0.55, 0.02), led_mat)
            _add_area_light(
                f"Light_{idx}",
                (x_led, ly, ceil_h - 0.05),
                0.55,
                0.55,
                rng.uniform(16.0, 32.0) if not night else rng.uniform(5.0, 12.0),
                color=(0.96, 0.98, 1.0) if not night else (1.0, 0.88, 0.74),
            )
            idx += 1
        x_led += 2.4

    # Rich corporate background props behind glass (reception wall, desk, chairs, plant, signage)
    accent_colors = [
        (0.04, 0.14, 0.48),  # deep royal blue reception wall (DOSO lobby style!)
        (0.11, 0.16, 0.22),  # charcoal corporate lobby
        (0.36, 0.24, 0.15),  # walnut timber accent wall
        (0.10, 0.26, 0.20),  # deep forest architectural green
        (0.45, 0.16, 0.14),  # terracotta brick accent
    ]
    accent_mat = _make_principled("AccentWall", (*rng.choice(accent_colors), 1.0), roughness=0.42)
    desk_mat = _make_principled("DeskMat", (0.76, 0.76, 0.74, 1.0), roughness=0.25)
    chair_mat = _make_principled("ChairMat", (0.14, 0.15, 0.18, 1.0), roughness=0.55)
    pot_mat = _make_principled("PotMat", (0.28, 0.26, 0.24, 1.0), roughness=0.45)
    leaf_mat = _make_principled("PlantLeaf", (0.09, 0.24, 0.10, 1.0), roughness=0.40)

    _add_box("AccentBack", (x_max - 0.02, 0.0, ceil_h * 0.5), (0.06, 2.0 * half_w - 0.4, ceil_h - 0.1), accent_mat)
    desk_x = x_max - rng.uniform(1.6, 2.8)
    desk_y = rng.uniform(-0.35, 0.35)
    _add_box("ReceptionDesk", (desk_x, desk_y, 0.48), (0.65, rng.uniform(1.6, 2.5), 0.96), desk_mat)
    _add_box("DeskTrim", (desk_x - 0.33, desk_y, 0.10), (0.03, rng.uniform(1.5, 2.3), 0.14), skirt_mat)
    # Potted lobby plant & dark visitor chairs behind glass
    plant_y = desk_y + rng.choice([-1.25, 1.25])
    _add_cyl("PlantPot", (desk_x + 0.1, plant_y, 0.24), 0.18, 0.48, pot_mat)
    bpy.ops.mesh.primitive_ico_sphere_add(subdivisions=2, radius=0.34, location=(desk_x + 0.1, plant_y, 0.85))
    fol = bpy.context.active_object
    fol.name = "PlantFoliage"
    fol.scale = (1.0, 1.0, 1.35)
    fol.data.materials.append(leaf_mat)
    for cy_off in (-0.55, 0.55):
        _add_box(f"ChairSeat_{cy_off:+.2f}", (desk_x + 0.65, desk_y + cy_off, 0.44), (0.44, 0.44, 0.07), chair_mat)
        _add_box(f"ChairBack_{cy_off:+.2f}", (desk_x + 0.84, desk_y + cy_off, 0.72), (0.07, 0.44, 0.52), chair_mat)
    # Glowing corporate backlit signage behind glass
    sign_mat = _make_emission_mat("WallSign", (0.95, 0.98, 1.0), rng.uniform(2.5, 5.5))
    _add_box("SignBar", (x_max - 0.06, desk_y, 1.75), (0.03, rng.uniform(1.2, 1.9), 0.22), sign_mat)

    # World ambient (kept low so interior contrast stays realistic)
    world = bpy.data.worlds.new("World")
    bpy.context.scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        amb = rng.uniform(0.01, 0.04) if night else rng.uniform(0.05, 0.12)
        bg.inputs["Color"].default_value = (amb, amb * 1.02, amb * 1.06, 1.0)
        bg.inputs["Strength"].default_value = 1.0

    return wall_mat, floor_mat


def _build_scene(archetype: str, rng: random.Random) -> tuple[list, dict]:
    _clear_scene()
    glass_objs: list = []
    night = archetype == "dark_lobby_reflection"
    glossy_floor = archetype in ("frameless_double_door", "open_frameless_door", "hard_negative_glare") or rng.random() < 0.65

    half_w = rng.uniform(2.1, 3.0)
    ceil_h = rng.uniform(2.7, 3.3)
    x_min, x_max = -2.0, rng.uniform(7.5, 10.0)
    wall_mat, _ = _build_room_shell(rng, half_w, x_min, x_max, ceil_h, night, glossy_floor)

    frame_mat = _make_principled("AlumFrame", (0.10, 0.11, 0.13, 1.0), roughness=0.28, metallic=0.82)
    handle_mat = _make_principled("BlackHandle", (0.04, 0.04, 0.05, 1.0), roughness=0.22, metallic=0.75)
    steel_mat = _make_principled("StainlessSteel", (0.76, 0.78, 0.80, 1.0), roughness=0.18, metallic=0.92)
    glass_tints = [
        (rng.uniform(0.91, 0.96), rng.uniform(0.96, 1.00), rng.uniform(0.94, 0.99)),  # standard green-tinted tempered
        (rng.uniform(0.96, 0.99), rng.uniform(0.97, 1.00), rng.uniform(0.97, 1.00)),  # ultra-clear low-iron glass
        (rng.uniform(0.76, 0.86), rng.uniform(0.80, 0.88), rng.uniform(0.82, 0.90)),  # smoke/gray office glass
        (rng.uniform(0.85, 0.92), rng.uniform(0.82, 0.88), rng.uniform(0.76, 0.84)),  # warm bronze lobby glass
    ]
    glass_mat = _make_glass_mat(
        "ArchGlass",
        tint=rng.choice(glass_tints),
        roughness=rng.uniform(0.008, 0.025),
        reflect_boost=rng.uniform(0.28, 0.48) if night else rng.uniform(0.11, 0.28),
    )

    door_x = rng.uniform(2.0, 3.5)
    cam_x = rng.uniform(-0.5, 0.7)
    cam_y = rng.uniform(-1.1, 1.1)
    cam_z = rng.uniform(0.32, 0.68)  # Covers Go2, DOSO, and mid-height AMR viewpoints
    # Oblique viewing angles up to +-35 deg yaw, not always dead-center!
    look_x = door_x + rng.uniform(-0.1, 1.2)
    look_y = rng.uniform(-1.1, 1.1)
    pitch_target_deg = rng.uniform(-22.0, -3.0) if rng.random() < 0.55 else rng.uniform(-2.0, 12.0)
    horiz_d = max(0.8, math.hypot(look_x - cam_x, look_y - cam_y))
    look_z = cam_z + horiz_d * math.tan(math.radians(pitch_target_deg))

    if archetype in ("frameless_double_door", "open_frameless_door"):
        # Side masonry/marble jamb piers framing a 1.9-2.2 m double glass entrance
        door_half = rng.uniform(0.92, 1.12)
        _add_box("JambLeft", (door_x, 0.5 * (door_half + half_w), ceil_h * 0.5), (0.28, half_w - door_half, ceil_h), wall_mat)
        _add_box("JambRight", (door_x, -0.5 * (door_half + half_w), ceil_h * 0.5), (0.28, half_w - door_half, ceil_h), wall_mat)
        # Overhead glass transom above door
        door_h = rng.uniform(2.15, 2.35)
        transom = _add_box(
            "TopTransomGlass",
            (door_x, 0.0, 0.5 * (door_h + ceil_h)),
            (0.012, door_half * 2.0, ceil_h - door_h - 0.02),
            glass_mat,
        )
        glass_objs.append(transom)
        _add_box("TransomTrack", (door_x, 0.0, ceil_h - 0.025), (0.04, door_half * 2.0, 0.05), frame_mat)

        if archetype == "frameless_double_door":
            open_l = rng.uniform(-0.04, 0.04)
            open_r = rng.uniform(-0.04, 0.04)
        else:
            # Doors swung open inward ~75-95 deg (like the user's DOSO lobby photo!)
            open_l = rng.uniform(1.25, 1.55)
            open_r = -rng.uniform(1.25, 1.55)

        add_strip = rng.random() < 0.35
        _add_door_leaf_with_handle(
            "DoorL", (door_x, door_half), door_half - 0.004, door_h, 0.012, open_l, -1.0,
            glass_mat, handle_mat, steel_mat, glass_objs, add_frost_strip=add_strip,
        )
        _add_door_leaf_with_handle(
            "DoorR", (door_x, -door_half), door_half - 0.004, door_h, 0.012, open_r, +1.0,
            glass_mat, handle_mat, steel_mat, glass_objs, add_frost_strip=add_strip,
        )

    elif archetype == "framed_corridor":
        # Full-height aluminum-mullion glass partition wall angled across or beside corridor
        angle = rng.uniform(-0.55, 0.55)
        piv = bpy.data.objects.new("CurtainPiv", None)
        bpy.context.collection.objects.link(piv)
        piv.location = (door_x, 0.0, 0.0)
        piv.rotation_euler = (0.0, 0.0, angle)

        n_panes = 4
        pane_w = (2.0 * half_w) / n_panes
        for i in range(n_panes):
            py = -half_w + (i + 0.5) * pane_w
            g = _add_box(f"CurtainGlass_{i}", (0.0, py, ceil_h * 0.5), (0.012, pane_w - 0.06, ceil_h - 0.12), glass_mat)
            g.parent = piv
            glass_objs.append(g)
            m = _add_box(f"Mullion_{i}", (0.0, -half_w + i * pane_w, ceil_h * 0.5), (0.06, 0.055, ceil_h), frame_mat)
            m.parent = piv
        # Top/bottom aluminum tracks + optional low half-wall baseboard
        has_half_wall = rng.random() < 0.45
        if has_half_wall:
            hw_h = rng.uniform(0.55, 0.90)
            hw = _add_box("HalfWall", (0.0, 0.0, hw_h * 0.5), (0.14, 2.0 * half_w, hw_h), wall_mat)
            hw.parent = piv
            sill = _add_box("HalfWallSill", (0.0, 0.0, hw_h + 0.02), (0.16, 2.0 * half_w, 0.04), frame_mat)
            sill.parent = piv
        else:
            bot_t = _add_box("BotTrack", (0.0, 0.0, 0.03), (0.06, 2.0 * half_w, 0.06), frame_mat)
            bot_t.parent = piv
        top_t = _add_box("TopTrack", (0.0, 0.0, ceil_h - 0.03), (0.06, 2.0 * half_w, 0.06), frame_mat)
        top_t.parent = piv

    elif archetype == "dark_lobby_reflection":
        # Dark modern lobby with wide glass wall + strong interior reflective signage behind camera
        back_glow = _make_emission_mat("BehindCamGlow", (0.95, 0.90, 0.82), 8.0)
        _add_box("ReflectBoard", (x_min + 0.2, rng.uniform(-1.0, 1.0), 1.4), (0.04, 1.6, 1.2), back_glow)
        # Wide glass partition with dark steel mullions
        for i, py in enumerate((-1.5, 0.0, 1.5)):
            g = _add_box(f"DarkGlass_{i}", (door_x, py, ceil_h * 0.5), (0.012, 1.44, ceil_h - 0.10), glass_mat)
            glass_objs.append(g)
            _add_box(f"DarkMul_{i}", (door_x, py - 0.75, ceil_h * 0.5), (0.06, 0.05, ceil_h), frame_mat)
        _add_box("DarkMulEnd", (door_x, 2.25, ceil_h * 0.5), (0.06, 0.05, ceil_h), frame_mat)

    elif archetype == "stairwell_glass":
        # Concrete staircase rising behind a floor-to-ceiling glass balustrade + curtain wall
        step_mat = _make_principled("StairConcrete", (0.58, 0.59, 0.60, 1.0), roughness=0.55)
        nosing_mat = _make_principled("StairNosing", (0.85, 0.65, 0.12, 1.0), roughness=0.35)
        for s in range(9):
            sx = door_x + 0.85 + s * 0.32
            sz = (s + 1) * 0.18
            _add_box(f"Step_{s}", (sx, 0.2, sz * 0.5), (0.34, 2.4, sz), step_mat)
            _add_box(f"Nose_{s}", (sx - 0.16, 0.2, sz + 0.004), (0.03, 2.4, 0.008), nosing_mat)
        # Glass balustrade + stairwell partition at door_x
        bal_h = rng.uniform(1.15, 2.60)
        bal = _add_box("StairGlass", (door_x, 0.0, bal_h * 0.5 + 0.04), (0.015, 2.0 * half_w - 0.3, bal_h), glass_mat)
        glass_objs.append(bal)
        _add_box("HandrailTop", (door_x, 0.0, bal_h + 0.06), (0.05, 2.0 * half_w - 0.2, 0.045), steel_mat)
        for py in (-1.4, 0.0, 1.4):
            _add_cyl(f"BalPost_{py:+.1f}", (door_x, py, (bal_h + 0.05) * 0.5), 0.022, bal_h + 0.05, steel_mat)

    elif archetype == "hard_negative_glare":
        # Pure ZERO-GLASS hard negative: wide open corridor doorway + intense porcelain glare + shiny dark pillar
        door_half = rng.uniform(0.95, 1.25)
        _add_box("OpenJambL", (door_x, 0.5 * (door_half + half_w), ceil_h * 0.5), (0.28, half_w - door_half, ceil_h), wall_mat)
        _add_box("OpenJambR", (door_x, -0.5 * (door_half + half_w), ceil_h * 0.5), (0.28, half_w - door_half, ceil_h), wall_mat)
        _add_box("OpenHeader", (door_x, 0.0, ceil_h - 0.30), (0.28, door_half * 2.0, 0.60), wall_mat)
        # Shiny metallic elevator/cabinet panel on side wall (NOT glass!)
        shiny_metal = _make_principled("ShinyMetalDoor", (0.32, 0.34, 0.38, 1.0), roughness=0.08, metallic=0.92)
        _add_box("SideElevator", (door_x + 1.4, half_w - 0.04, 1.15), (1.1, 0.06, 2.3), shiny_metal)
        look_z = rng.uniform(0.15, 0.55)  # Aim slightly downward into floor glare

    elif archetype == "automatic_sliding_door":
        # Mall / office sensor sliding glass doors: fixed side panels + sliding center panels
        # (closed, half-open, or wide-open) + overhead dark sensor header box + safety stripes.
        door_h = rng.uniform(2.15, 2.35)
        _add_box("SlideHeader", (door_x, 0.0, door_h + 0.14), (0.18, 2.0 * half_w, 0.28), frame_mat)
        _add_box("SensorBox", (door_x - 0.11, 0.0, door_h + 0.12), (0.06, 0.26, 0.06), handle_mat)
        _add_box("SlideTopWall", (door_x, 0.0, 0.5 * (door_h + 0.28 + ceil_h)), (0.20, 2.0 * half_w, max(0.05, ceil_h - door_h - 0.28)), wall_mat)
        # Fixed sidelights
        side_w = max(0.45, half_w - 0.95)
        for sgn in (-1.0, 1.0):
            sy = sgn * (0.95 + side_w * 0.5)
            sg = _add_box(f"SideLight_{sgn:+.0f}", (door_x, sy, door_h * 0.5), (0.012, side_w - 0.04, door_h - 0.04), glass_mat)
            glass_objs.append(sg)
            _add_box(f"SideFrameOut_{sgn:+.0f}", (door_x, sgn * (0.95 + side_w), door_h * 0.5), (0.05, 0.05, door_h), frame_mat)
        # Sliding center leaves (closed / half-open / open)
        slide_gap = rng.choice([0.0, 0.0, 0.35, 0.80])
        for sgn in (-1.0, 1.0):
            ly = sgn * (0.475 + slide_gap)
            lx = door_x - 0.025
            lf = _add_box(f"SlideLeaf_{sgn:+.0f}", (lx, ly, door_h * 0.5), (0.012, 0.93, door_h - 0.05), glass_mat)
            glass_objs.append(lf)
            # Thin aluminum perimeter stiles around sliding leaf
            _add_box(f"StileIn_{sgn:+.0f}", (lx, ly - sgn * 0.465, door_h * 0.5), (0.035, 0.032, door_h), frame_mat)
            _add_box(f"StileBot_{sgn:+.0f}", (lx, ly, 0.035), (0.035, 0.95, 0.07), frame_mat)
            fmat = _make_glass_mat(f"SlideFrost_{sgn:+.0f}", tint=(0.90, 0.94, 0.96), roughness=0.22, reflect_boost=0.35, frosted=True)
            fs = _add_box(f"SlideStripe_{sgn:+.0f}", (lx, ly, 1.02), (0.015, 0.91, 0.08), fmat)
            glass_objs.append(fs)

    elif archetype == "backlit_curtain_wall":
        # Strong daytime outdoor backlit floor-to-ceiling storefront/atrium curtain wall
        # (bright sky + outdoor building silhouettes behind glass, matching UT-SRL art_room/doom_hall!).
        sky_em = _make_emission_mat("OutdoorSky", (0.88, 0.94, 1.0), rng.uniform(10.0, 18.0))
        bldg_mat = _make_principled("OutdoorBldg", (0.28, 0.32, 0.36, 1.0), roughness=0.75)
        tree_mat = _make_principled("OutdoorTree", (0.08, 0.22, 0.09, 1.0), roughness=0.65)
        _add_box("BrightSkyBackdrop", (x_max - 0.12, 0.0, ceil_h * 0.5), (0.05, 2.0 * half_w + 1.0, ceil_h), sky_em)
        for bi in range(4):
            bx = x_max - rng.uniform(0.6, 2.2)
            by = rng.uniform(-half_w * 0.9, half_w * 0.9)
            bh = rng.uniform(1.2, 2.6)
            _add_box(f"ExtBldg_{bi}", (bx, by, bh * 0.5), (0.4, rng.uniform(0.6, 1.3), bh), bldg_mat)
            _add_cyl(f"ExtTree_{bi}", (bx - 0.4, by + 0.5, 0.8), rng.uniform(0.25, 0.45), 1.6, tree_mat)
        # Wide backlit glass curtain wall with vertical mullions
        n_p = rng.choice([3, 4, 5])
        pw = (2.0 * half_w) / n_p
        for i in range(n_p):
            py = -half_w + (i + 0.5) * pw
            g = _add_box(f"BacklitGlass_{i}", (door_x, py, ceil_h * 0.5), (0.014, pw - 0.05, ceil_h - 0.12), glass_mat)
            glass_objs.append(g)
            _add_box(f"BacklitMul_{i}", (door_x, -half_w + i * pw, ceil_h * 0.5), (0.07, 0.055, ceil_h), frame_mat)
        _add_box("BacklitTransom", (door_x, 0.0, rng.uniform(1.85, 2.20)), (0.07, 2.0 * half_w, 0.05), frame_mat)
        _add_box("BacklitSill", (door_x, 0.0, 0.05), (0.08, 2.0 * half_w, 0.10), frame_mat)

    elif archetype == "l_corner_glass_room":
        # 90-degree L-shaped frameless glass conference room corner inside an open office.
        cx_c = door_x + 0.2
        cy_c = rng.uniform(-0.4, 0.4)
        # Front glass wall (along Y) and side glass wall (along X) meeting at a clean glass corner
        g_front = _add_box("CornerGlassFront", (cx_c, cy_c + 1.25, ceil_h * 0.5), (0.012, 2.48, ceil_h - 0.08), glass_mat)
        g_side = _add_box("CornerGlassSide", (cx_c + 1.35, cy_c, ceil_h * 0.5), (2.68, 0.012, ceil_h - 0.08), glass_mat)
        glass_objs.extend([g_front, g_side])
        _add_box("CornerTopFront", (cx_c, cy_c + 1.25, ceil_h - 0.025), (0.04, 2.52, 0.05), frame_mat)
        _add_box("CornerBotFront", (cx_c, cy_c + 1.25, 0.025), (0.04, 2.52, 0.05), frame_mat)
        _add_box("CornerTopSide", (cx_c + 1.35, cy_c, ceil_h - 0.025), (2.72, 0.04, 0.05), frame_mat)
        _add_box("CornerBotSide", (cx_c + 1.35, cy_c, 0.025), (2.72, 0.04, 0.05), frame_mat)
        # Conference table & glowing screen inside glass room
        tbl_mat = _make_principled("ConfTable", (0.45, 0.30, 0.18, 1.0), roughness=0.25)
        _add_box("ConfTableTop", (cx_c + 1.3, cy_c + 1.2, 0.74), (1.6, 0.9, 0.05), tbl_mat)
        _add_box("ConfTableLeg", (cx_c + 1.3, cy_c + 1.2, 0.36), (1.1, 0.45, 0.72), handle_mat)

    elif archetype == "elevator_glass_balcony":
        # 2F atrium glass balustrade overlooking an open double-height gallery with stainless clamps.
        bal_h = rng.uniform(1.05, 1.25)
        for i, py in enumerate((-1.45, 0.0, 1.45)):
            g = _add_box(f"BalGlass_{i}", (door_x, py, 0.14 + bal_h * 0.5), (0.015, 1.38, bal_h), glass_mat)
            glass_objs.append(g)
            # Stainless glass spider clamps near bottom
            for dy in (-0.45, 0.45):
                _add_cyl(f"Clamp_{i}_{dy:+.2f}", (door_x, py + dy, 0.20), 0.028, 0.06, steel_mat, rot=(0.0, math.pi * 0.5, 0.0))
        _add_box("BalCurb", (door_x, 0.0, 0.07), (0.16, 2.0 * half_w, 0.14), wall_mat)
        _add_box("BalRail", (door_x, 0.0, 0.14 + bal_h + 0.03), (0.05, 2.0 * half_w, 0.05), steel_mat)
        # Opposite gallery balcony parapet across atrium void
        _add_box("OppParapet", (x_max - 1.2, 0.0, 0.55), (0.25, 2.0 * half_w, 1.10), wall_mat)

    elif archetype == "glass_door_with_clutter":
        # Glass partition / frameless door PARTIALLY OCCLUDED by real foreground obstacles
        # (trash bin, caution cone/sign, potted plant, office chair) -> teaches sharp occlusion masks!
        door_half = rng.uniform(0.95, 1.10)
        door_h = rng.uniform(2.15, 2.30)
        _add_box("CJambL", (door_x, 0.5 * (door_half + half_w), ceil_h * 0.5), (0.24, half_w - door_half, ceil_h), wall_mat)
        _add_box("CJambR", (door_x, -0.5 * (door_half + half_w), ceil_h * 0.5), (0.24, half_w - door_half, ceil_h), wall_mat)
        _add_door_leaf_with_handle("CDoorL", (door_x, door_half), door_half - 0.004, door_h, 0.012, 0.0, -1.0, glass_mat, handle_mat, steel_mat, glass_objs)
        _add_door_leaf_with_handle("CDoorR", (door_x, -door_half), door_half - 0.004, door_h, 0.012, 0.0, +1.0, glass_mat, handle_mat, steel_mat, glass_objs)
        # Foreground clutter between camera and glass door (NOT glass!)
        cone_mat = _make_principled("YellowSign", (0.90, 0.72, 0.06, 1.0), roughness=0.32)
        box_mat = _make_principled("CardboardBox", (0.55, 0.40, 0.24, 1.0), roughness=0.75)
        bin_mat = _make_principled("TrashBin", (0.20, 0.22, 0.24, 1.0), roughness=0.35, metallic=0.6)
        _add_box("WetFloorSign", (door_x - rng.uniform(0.5, 0.9), rng.uniform(-0.55, 0.55), 0.30), (0.24, 0.30, 0.60), cone_mat, rot_z=rng.uniform(-0.4, 0.4))
        _add_box("DeliveryBox", (door_x - rng.uniform(0.4, 0.8), rng.uniform(-0.8, 0.8), 0.22), (0.42, 0.36, 0.44), box_mat, rot_z=rng.uniform(-0.5, 0.5))
        _add_cyl("LobbyBin", (door_x - 0.45, rng.choice([-0.95, 0.95]), 0.36), 0.17, 0.72, bin_mat)

    elif archetype == "hard_negative_mirror_poster":
        # Pure ZERO-GLASS hard negative: framed wall posters, glossy black TV screen on solid wall,
        # shiny dark aluminum trim & whiteboard (prevents false positives on glossy non-glass rectangles!).
        tv_mat = _make_principled("GlossyTV", (0.02, 0.02, 0.03, 1.0), roughness=0.04, metallic=0.1, coat=0.9)
        wb_mat = _make_principled("Whiteboard", (0.90, 0.91, 0.92, 1.0), roughness=0.06, coat=0.8)
        poster_mat = _make_principled("Poster", (0.18, 0.42, 0.68, 1.0), roughness=0.12, coat=0.6)
        _add_box("SolidBackTV", (door_x + 0.6, rng.uniform(-0.5, 0.5), 1.25), (0.05, 1.50, 0.88), tv_mat)
        _add_box("TVBezel", (door_x + 0.62, 0.0, 1.25), (0.04, 1.56, 0.94), frame_mat)
        _add_box("WallWhiteboard", (door_x - 0.3, half_w - 0.03, 1.20), (1.80, 0.04, 1.05), wb_mat)
        _add_box("WallPoster", (door_x - 0.3, -half_w + 0.03, 1.15), (1.10, 0.04, 1.40), poster_mat)
        # Solid dividing pillar in the middle (opaque!)
        _add_box("CenterPillar", (door_x, rng.uniform(-0.8, 0.8), ceil_h * 0.5), (0.42, 0.42, ceil_h), wall_mat)

    # Camera setup matching Intel RealSense D435i / D455f (~69 deg horizontal FOV)
    cam_data = bpy.data.cameras.new("RobotCam")
    cam_data.sensor_width = 36.0
    cam_data.lens = rng.uniform(24.0, 29.0)  # ~64-73 deg HFOV
    cam_obj = bpy.data.objects.new("RobotCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = (cam_x, cam_y, cam_z)
    direction = Vector((look_x - cam_x, look_y - cam_y, look_z - cam_z))
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    # Small roll perturbation simulating quadruped walking gait
    cam_obj.rotation_euler.rotate_axis("Z", rng.uniform(-0.04, 0.04))
    bpy.context.scene.camera = cam_obj

    pitch_deg = math.degrees(math.atan2(direction.z, math.hypot(direction.x, direction.y)))
    meta = {
        "archetype": archetype,
        "cam_xyz": [round(cam_x, 3), round(cam_y, 3), round(cam_z, 3)],
        "pitch_deg": round(pitch_deg, 1),
        "door_x": round(door_x, 3),
        "night": night,
        "glossy_floor": glossy_floor,
        "has_glass": len(glass_objs) > 0,
    }
    return glass_objs, meta


def _render_exact_mask(scene, glass_objs: list, out_path: Path) -> None:
    """Fast 1-sample zero-bounce binary mask pass: glass=white, all opaque=black."""
    white_em = _make_emission_mat("__MaskWhite", (1.0, 1.0, 1.0), 1.0)
    black_em = _make_emission_mat("__MaskBlack", (0.0, 0.0, 0.0), 0.0)
    glass_set = set(glass_objs)

    for obj in bpy.data.objects:
        if obj.type != "MESH":
            continue
        mat = white_em if obj in glass_set else black_em
        obj.data.materials.clear()
        obj.data.materials.append(mat)

    if scene.world and scene.world.use_nodes:
        bg = scene.world.node_tree.nodes.get("Background")
        if bg:
            bg.inputs["Color"].default_value = (0.0, 0.0, 0.0, 1.0)
            bg.inputs["Strength"].default_value = 0.0

    scene.cycles.samples = 1
    scene.cycles.use_adaptive_sampling = False
    scene.cycles.max_bounces = 0
    scene.cycles.diffuse_bounces = 0
    scene.cycles.glossy_bounces = 0
    scene.cycles.transmission_bounces = 0
    try:
        scene.cycles.use_denoising = False
    except Exception:
        pass
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.0
    scene.render.image_settings.color_mode = "BW"
    scene.render.filepath = str(out_path)
    bpy.ops.render.render(write_still=True)


def main() -> None:
    cfg = _parse_args()
    out_dir = Path(cfg["out"])
    rgb_dir = out_dir / "rgb"
    mask_dir = out_dir / "mask"
    rgb_dir.mkdir(parents=True, exist_ok=True)
    mask_dir.mkdir(parents=True, exist_ok=True)

    rng = random.Random(cfg["seed"])
    archetypes = [
        "frameless_double_door",
        "open_frameless_door",
        "framed_corridor",
        "dark_lobby_reflection",
        "stairwell_glass",
        "automatic_sliding_door",
        "backlit_curtain_wall",
        "l_corner_glass_room",
        "elevator_glass_balcony",
        "glass_door_with_clutter",
        "hard_negative_glare",
        "hard_negative_mirror_poster",
    ]
    meta_path = out_dir / "metadata.jsonl"
    used_dev = "CPU"
    for idx in range(cfg["count"]):
        arch = archetypes[idx % len(archetypes)]
        stem = f"syn_{idx:04d}_{arch}"
        rgb_p = rgb_dir / f"{stem}.png"
        mask_p = mask_dir / f"{stem}.png"
        # Resume cleanly if both RGB and mask already exist on disk.
        if rgb_p.is_file() and mask_p.is_file() and rgb_p.stat().st_size > 1024 and mask_p.stat().st_size > 256:
            # Advance rng deterministically per index even when skipped? Keep simple: skip cleanly.
            continue
        glass_objs, meta = _build_scene(arch, rng)
        scene = bpy.context.scene
        used_dev = _configure_cycles(scene, cfg["width"], cfg["height"], cfg["samples"])
        try:
            scene.view_settings.view_transform = "AgX"
            scene.view_settings.look = "AgX - Medium High Contrast"
            scene.view_settings.exposure = rng.uniform(-0.65, 0.05)
        except Exception:
            scene.view_settings.view_transform = "Filmic"
            scene.view_settings.exposure = rng.uniform(-0.65, 0.05)
        scene.render.image_settings.color_mode = "RGB"

        scene.render.filepath = str(rgb_p)
        bpy.ops.render.render(write_still=True)

        _render_exact_mask(scene, glass_objs, mask_p)
        meta["id"] = stem
        meta["rgb"] = f"rgb/{stem}.png"
        meta["mask"] = f"mask/{stem}.png"
        meta["device"] = used_dev
        with meta_path.open("a", encoding="utf-8") as mf:
            mf.write(json.dumps(meta, ensure_ascii=False) + "\n")
        print(f"[{idx + 1}/{cfg['count']}] {stem} ({used_dev}) pitch={meta['pitch_deg']}deg", flush=True)

    print(f"SYNTH_BLENDER_DONE: target={cfg['count']} pairs in {out_dir} (device={used_dev})", flush=True)


if __name__ == "__main__":
    main()
