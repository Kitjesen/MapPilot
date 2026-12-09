"""Blender 5.2 Cycles OPTIX builder and lightmap baker for factory_workshop@3.0.0."""

from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path
from typing import Any

import bmesh
import bpy
import mathutils

REPO_ROOT = Path(__file__).resolve().parents[5]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sim.tools.worlds.factory_workshop.v3_builder.layout import ZoneSpec, build_v3_layout


def _clear_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0


def _configure_cycles(samples: int = 48) -> str:
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.02
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.diffuse_bounces = 3
    scene.cycles.glossy_bounces = 2
    scene.cycles.transmission_bounces = 2
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.0
    scene.view_settings.gamma = 1.0

    world = bpy.data.worlds.new("v3_world")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs["Color"].default_value = (0.72, 0.77, 0.81, 1.0)
        bg.inputs["Strength"].default_value = 0.45

    prefs = bpy.context.preferences.addons["cycles"].preferences
    for backend in ("OPTIX", "CUDA", "NONE"):
        try:
            prefs.compute_device_type = backend
            prefs.get_devices()
            usable = [d for d in prefs.devices if d.type in ("OPTIX", "CUDA")]
            if usable:
                for d in prefs.devices:
                    d.use = d.type in ("OPTIX", "CUDA")
                scene.cycles.device = "GPU"
                return backend
        except Exception:
            continue
    scene.cycles.device = "CPU"
    return "CPU"


def _make_pbr_mat(
    name: str,
    color: tuple[float, float, float],
    *,
    roughness: float = 0.55,
    metallic: float = 0.0,
    emission: tuple[float, float, float] | None = None,
    emission_strength: float = 0.0,
    noise_scale: float = 18.0,
    noise_var: float = 0.06,
) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if emission is not None and emission_strength > 0.0:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = emission_strength

    if noise_var > 0.0:
        texcoord = nodes.new("ShaderNodeTexCoord")
        noise = nodes.new("ShaderNodeTexNoise")
        noise.inputs["Scale"].default_value = noise_scale
        noise.inputs["Detail"].default_value = 6.0
        mix = nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        c_lo = tuple(max(0.0, v * (1.0 - noise_var)) for v in color)
        c_hi = tuple(min(1.0, v * (1.0 + noise_var)) for v in color)
        mix.inputs[6].default_value = (*c_lo, 1.0)
        mix.inputs[7].default_value = (*c_hi, 1.0)
        links.new(texcoord.outputs["Object"], noise.inputs["Vector"])
        links.new(noise.outputs["Fac"], mix.inputs["Factor"])
        links.new(mix.outputs[2], bsdf.inputs["Base Color"])
    else:
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    return mat


def _make_tex_mat(name: str, img_path: Path, *, emission_strength: float = 0.55, roughness: float = 0.35) -> bpy.types.Material:
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    bsdf = nodes.get("Principled BSDF")
    bsdf.inputs["Roughness"].default_value = roughness
    uv = nodes.new("ShaderNodeUVMap")
    uv.uv_map = "UVMap"
    tex = nodes.new("ShaderNodeTexImage")
    img = bpy.data.images.load(str(img_path), check_existing=True)
    img.colorspace_settings.name = "sRGB"
    tex.image = img
    links.new(uv.outputs["UV"], tex.inputs["Vector"])
    links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    if emission_strength > 0.0:
        links.new(tex.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = emission_strength
    return mat


def _build_palette(tex_dir: Path) -> dict[str, bpy.types.Material]:
    p = {
        "oak": _make_pbr_mat("m_oak", (0.52, 0.35, 0.19), roughness=0.48, noise_scale=28.0, noise_var=0.14),
        "walnut": _make_pbr_mat("m_walnut", (0.30, 0.19, 0.11), roughness=0.42, noise_scale=30.0, noise_var=0.14),
        "timber": _make_pbr_mat("m_timber", (0.42, 0.28, 0.16), roughness=0.68, noise_scale=22.0, noise_var=0.15),
        "white_matte": _make_pbr_mat("m_white", (0.83, 0.85, 0.83), roughness=0.55, noise_var=0.04),
        "off_white": _make_pbr_mat("m_offwhite", (0.74, 0.76, 0.75), roughness=0.60, noise_var=0.05),
        "slate": _make_pbr_mat("m_slate", (0.24, 0.27, 0.30), roughness=0.52, noise_var=0.06),
        "dark_steel": _make_pbr_mat("m_dsteel", (0.22, 0.25, 0.28), roughness=0.36, metallic=0.68, noise_var=0.07),
        "aluminum": _make_pbr_mat("m_alu", (0.62, 0.66, 0.68), roughness=0.30, metallic=0.85, noise_var=0.05),
        "stainless": _make_pbr_mat("m_inox", (0.68, 0.72, 0.74), roughness=0.25, metallic=0.90, noise_var=0.04),
        "granite": _make_pbr_mat("m_granite", (0.14, 0.15, 0.16), roughness=0.32, noise_scale=65.0, noise_var=0.18),
        "concrete": _make_pbr_mat("m_concrete", (0.48, 0.50, 0.49), roughness=0.82, noise_scale=16.0, noise_var=0.10),
        "epoxy_blue": _make_pbr_mat("m_epoxy", (0.31, 0.39, 0.44), roughness=0.38, noise_scale=24.0, noise_var=0.08),
        "raised_floor": _make_pbr_mat("m_raised", (0.27, 0.30, 0.33), roughness=0.52, noise_scale=34.0, noise_var=0.10),
        "charging_pad_mat": _make_pbr_mat("m_chg_pad", (0.26, 0.33, 0.35), roughness=0.62, noise_scale=20.0, noise_var=0.08),
        "navy": _make_pbr_mat("m_navy", (0.09, 0.20, 0.38), roughness=0.85, noise_scale=40.0, noise_var=0.10),
        "tan": _make_pbr_mat("m_tan", (0.64, 0.46, 0.28), roughness=0.82, noise_scale=35.0, noise_var=0.10),
        "red_paint": _make_pbr_mat("m_red", (0.68, 0.08, 0.05), roughness=0.38, metallic=0.15, noise_var=0.05),
        "blue_paint": _make_pbr_mat("m_blue", (0.08, 0.26, 0.62), roughness=0.38, metallic=0.15, noise_var=0.05),
        "yellow_paint": _make_pbr_mat("m_yellow", (0.86, 0.60, 0.07), roughness=0.40, noise_var=0.05),
        "orange_paint": _make_pbr_mat("m_orange", (0.84, 0.30, 0.06), roughness=0.42, noise_var=0.05),
        "teal_paint": _make_pbr_mat("m_teal", (0.09, 0.44, 0.45), roughness=0.40, noise_var=0.05),
        "green_paint": _make_pbr_mat("m_green", (0.12, 0.42, 0.21), roughness=0.42, noise_var=0.05),
        "foliage": _make_pbr_mat("m_leaf", (0.14, 0.38, 0.14), roughness=0.68, noise_scale=42.0, noise_var=0.24),
        "foliage_alt": _make_pbr_mat("m_leaf2", (0.18, 0.45, 0.17), roughness=0.65, noise_scale=42.0, noise_var=0.22),
        "soil": _make_pbr_mat("m_soil", (0.14, 0.10, 0.07), roughness=0.95, noise_var=0.15),
        "carton": _make_pbr_mat("m_carton", (0.62, 0.47, 0.29), roughness=0.82, noise_scale=20.0, noise_var=0.10),
        "packing_tape": _make_pbr_mat("m_tape", (0.80, 0.72, 0.56), roughness=0.35, noise_var=0.04),
        "rubber": _make_pbr_mat("m_rubber", (0.08, 0.09, 0.10), roughness=0.85, noise_var=0.04),
        "frosted": _make_pbr_mat("m_frosted", (0.68, 0.78, 0.82), roughness=0.25, emission=(0.55, 0.68, 0.72), emission_strength=0.18, noise_var=0.0),
        "led_green": _make_pbr_mat("m_led_g", (0.1, 0.9, 0.35), roughness=0.2, emission=(0.15, 0.95, 0.4), emission_strength=1.8, noise_var=0.0),
        "led_cyan": _make_pbr_mat("m_led_c", (0.12, 0.78, 0.92), roughness=0.2, emission=(0.15, 0.82, 0.96), emission_strength=1.5, noise_var=0.0),
        "amber_glow": _make_pbr_mat("m_amber", (0.95, 0.58, 0.05), roughness=0.2, emission=(1.0, 0.6, 0.05), emission_strength=1.8, noise_var=0.0),
    }
    for key in ("sign_office", "sign_qc", "sign_elec", "sign_dock", "sign_charge"):
        p[key] = _make_tex_mat(f"m_{key}", tex_dir / f"{key}.png", emission_strength=0.65, roughness=0.40)
    for key in ("screen_dashboard", "screen_campus_map", "screen_scope", "vending_front", "safety_poster", "freight_label"):
        em = 0.65 if ("screen" in key or key == "vending_front") else 0.0
        p[key] = _make_tex_mat(f"m_{key}", tex_dir / f"{key}.png", emission_strength=em, roughness=0.35)
    return p


def _ensure_uv(obj: bpy.types.Object) -> None:
    if "UVMap" not in obj.data.uv_layers:
        obj.data.uv_layers.new(name="UVMap")
    if "BakeUV" not in obj.data.uv_layers:
        obj.data.uv_layers.new(name="BakeUV")


def _set_planar_uv(obj: bpy.types.Object, face_normal: str = "-Y") -> None:
    """Assign oriented [0..1] planar UVs on UVMap so sign/screen text reads left-to-right."""
    me = obj.data
    _ensure_uv(obj)
    uv_layer = me.uv_layers["UVMap"]
    verts = me.vertices
    if not verts:
        return
    if face_normal in ("-X", "+X"):
        u_idx, v_idx = 1, 2
        flip_u = face_normal == "-X"  # looking +X toward -X face has -Y on right
    else:
        u_idx, v_idx = 0, 2
        flip_u = face_normal == "+Y"  # looking -Y toward +Y face has -X on right
    us = [v.co[u_idx] for v in verts]
    vs = [v.co[v_idx] for v in verts]
    u0, u1 = min(us), max(us)
    v0, v1 = min(vs), max(vs)
    du, dv = max(1e-5, u1 - u0), max(1e-5, v1 - v0)
    for poly in me.polygons:
        for li in poly.loop_indices:
            co = verts[me.loops[li].vertex_index].co
            u = (co[u_idx] - u0) / du
            if flip_u:
                u = 1.0 - u
            v = (co[v_idx] - v0) / dv
            uv_layer.data[li].uv = (u, v)


def _add_box(
    objs: list[bpy.types.Object],
    name: str,
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float,
    mat: bpy.types.Material,
    *,
    bevel: float = 0.0,
    yaw_deg: float = 0.0,
    planar_uv: str = "",
) -> bpy.types.Object:
    cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
    dx, dy, dz = max(1e-4, x1 - x0), max(1e-4, y1 - y0), max(1e-4, z1 - z0)
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=(dx, dy, dz), verts=bm.verts)
    if bevel > 0.0:
        b = min(bevel, 0.25 * min(dx, dy, dz))
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=b, segments=2, affect="EDGES")
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.location = (cx, cy, cz)
    if abs(yaw_deg) > 1e-4:
        obj.rotation_euler = (0.0, 0.0, math.radians(yaw_deg))
    obj.data.materials.append(mat)
    if planar_uv:
        _set_planar_uv(obj, planar_uv)
    else:
        _ensure_uv(obj)
    objs.append(obj)
    return obj


def _add_cyl(
    objs: list[bpy.types.Object],
    name: str,
    cx: float, cy: float, z0: float, z1: float, radius: float,
    mat: bpy.types.Material,
    *,
    segs: int = 20,
    axis: str = "Z",
    length: float | None = None,
) -> bpy.types.Object:
    bm = bmesh.new()
    depth = length if length is not None else max(1e-4, z1 - z0)
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=radius, radius2=radius, depth=depth)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.location = (cx, cy, 0.5 * (z0 + z1))
    if axis == "X":
        obj.rotation_euler = (0.0, math.pi / 2.0, 0.0)
    elif axis == "Y":
        obj.rotation_euler = (math.pi / 2.0, 0.0, 0.0)
    obj.data.materials.append(mat)
    _ensure_uv(obj)
    objs.append(obj)
    return obj


def _add_cone(
    objs: list[bpy.types.Object],
    name: str,
    cx: float, cy: float, z0: float, z1: float, r1: float, r2: float,
    mat: bpy.types.Material,
    segs: int = 18,
) -> bpy.types.Object:
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=max(1e-4, z1 - z0))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.location = (cx, cy, 0.5 * (z0 + z1))
    obj.data.materials.append(mat)
    _ensure_uv(obj)
    objs.append(obj)
    return obj


def _add_ico(objs: list[bpy.types.Object], name: str, cx: float, cy: float, cz: float, rx: float, ry: float, rz: float, mat: bpy.types.Material) -> None:
    bm = bmesh.new()
    bmesh.ops.create_icosphere(bm, subdivisions=2, radius=1.0)
    bmesh.ops.scale(bm, vec=(rx, ry, rz), verts=bm.verts)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    obj.location = (cx, cy, cz)
    obj.data.materials.append(mat)
    _ensure_uv(obj)
    objs.append(obj)


def _add_glass_wall_seg(objs: list[bpy.types.Object], prefix: str, x0: float, x1: float, y0: float, y1: float, z0: float, mat_frame: bpy.types.Material, mat_knee: bpy.types.Material, mat_frost: bpy.types.Material) -> None:
    # Low solid knee wall + brushed mullions + transom frame (clear sightlines inside)
    _add_box(objs, f"{prefix}_knee", x0, x1, y0, y1, z0, z0 + 0.88, mat_knee, bevel=0.01)
    _add_box(objs, f"{prefix}_sill", x0, x1, y0, y1, z0 + 0.88, z0 + 0.94, mat_frame)
    _add_box(objs, f"{prefix}_top", x0, x1, y0, y1, z0 + 2.40, z0 + 2.84, mat_frame, bevel=0.01)
    # Subtle safety stripe at eye level + vertical mullions
    _add_box(objs, f"{prefix}_stripe", x0, x1, y0, y1, z0 + 1.38, z0 + 1.43, mat_frost)
    span_x, span_y = x1 - x0, y1 - y0
    if span_x >= span_y:
        n_bars = max(2, int(round(span_x / 1.4)) + 1)
        for i in range(n_bars):
            px = x0 + 0.04 + (span_x - 0.08) * (i / max(1, n_bars - 1))
            _add_box(objs, f"{prefix}_m{i}", px - 0.03, px + 0.03, y0, y1, z0 + 0.94, z0 + 2.40, mat_frame)
    else:
        n_bars = max(2, int(round(span_y / 1.4)) + 1)
        for i in range(n_bars):
            py = y0 + 0.04 + (span_y - 0.08) * (i / max(1, n_bars - 1))
            _add_box(objs, f"{prefix}_m{i}", x0, x1, py - 0.03, py + 0.03, z0 + 0.94, z0 + 2.40, mat_frame)


def _add_sign_board(objs: list[bpy.types.Object], name: str, cx: float, cy: float, cz: float, w: float, h: float, mat_frame: bpy.types.Material, mat_face: bpy.types.Material, face_dir: str) -> None:
    if face_dir in ("N", "S"):
        _add_box(objs, f"{name}_bk", cx - 0.5 * w, cx + 0.5 * w, cy - 0.04, cy + 0.04, cz - 0.5 * h, cz + 0.5 * h, mat_frame, bevel=0.01)
        dy = 0.043 if face_dir == "N" else -0.043
        norm = "+Y" if face_dir == "N" else "-Y"
        _add_box(objs, f"{name}_fc", cx - 0.48 * w, cx + 0.48 * w, cy + dy - 0.004, cy + dy + 0.004, cz - 0.46 * h, cz + 0.46 * h, mat_face, planar_uv=norm)
    else:
        _add_box(objs, f"{name}_bk", cx - 0.04, cx + 0.04, cy - 0.5 * w, cy + 0.5 * w, cz - 0.5 * h, cz + 0.5 * h, mat_frame, bevel=0.01)
        dx = 0.043 if face_dir == "E" else -0.043
        norm = "+X" if face_dir == "E" else "-X"
        _add_box(objs, f"{name}_fc", cx + dx - 0.004, cx + dx + 0.004, cy - 0.48 * w, cy + 0.48 * w, cz - 0.46 * h, cz + 0.46 * h, mat_face, planar_uv=norm)


def _add_potted_plant(objs: list[bpy.types.Object], name: str, cx: float, cy: float, z0: float, pm: dict[str, bpy.types.Material]) -> None:
    _add_cone(objs, f"{name}_pot", cx, cy, z0, z0 + 0.44, 0.18, 0.26, pm["off_white"], segs=22)
    _add_cyl(objs, f"{name}_rim", cx, cy, z0 + 0.42, z0 + 0.46, 0.27, pm["white_matte"], segs=22)
    _add_cyl(objs, f"{name}_soil", cx, cy, z0 + 0.41, z0 + 0.45, 0.24, pm["soil"], segs=16)
    _add_cyl(objs, f"{name}_stem", cx, cy, z0 + 0.44, z0 + 0.94, 0.028, pm["timber"], segs=10)
    clusters = (
        (0.0, 0.0, 1.18, 0.16, pm["foliage_alt"]),
        (0.11, 0.08, 1.06, 0.14, pm["foliage"]),
        (-0.12, 0.09, 1.04, 0.14, pm["foliage_alt"]),
        (0.09, -0.11, 1.01, 0.13, pm["foliage"]),
        (-0.09, -0.10, 1.10, 0.14, pm["foliage"]),
        (0.16, -0.02, 0.91, 0.12, pm["foliage_alt"]),
        (-0.15, -0.03, 0.92, 0.12, pm["foliage"]),
        (0.02, 0.15, 0.95, 0.12, pm["foliage_alt"]),
        (0.02, -0.16, 0.90, 0.11, pm["foliage"]),
        (0.0, 0.0, 0.86, 0.13, pm["foliage"]),
    )
    for i, (dx, dy, zz, rr, m) in enumerate(clusters):
        _add_ico(objs, f"{name}_lf{i}", cx + dx, cy + dy, z0 + zz, rr, rr, rr * 0.68, m)


def _add_extinguisher(objs: list[bpy.types.Object], name: str, cx: float, cy: float, z0: float, pm: dict[str, bpy.types.Material]) -> None:
    _add_cyl(objs, f"{name}_base", cx, cy, z0, z0 + 0.05, 0.18, pm["yellow_paint"], segs=18)
    _add_cyl(objs, f"{name}_tank", cx, cy, z0 + 0.05, z0 + 0.74, 0.11, pm["red_paint"], segs=20)
    _add_ico(objs, f"{name}_dome", cx, cy, z0 + 0.74, 0.11, 0.11, 0.09, pm["red_paint"])
    _add_cyl(objs, f"{name}_neck", cx, cy, z0 + 0.82, z0 + 0.94, 0.035, pm["stainless"], segs=12)
    _add_box(objs, f"{name}_horn", cx + 0.08, cx + 0.19, cy - 0.03, cy + 0.03, z0 + 0.65, z0 + 0.84, pm["rubber"], bevel=0.01)


def _add_cone_prop(objs: list[bpy.types.Object], name: str, cx: float, cy: float, z0: float, pm: dict[str, bpy.types.Material]) -> None:
    _add_box(objs, f"{name}_base", cx - 0.20, cx + 0.20, cy - 0.20, cy + 0.20, z0, z0 + 0.04, pm["rubber"], bevel=0.01)
    _add_cone(objs, f"{name}_c1", cx, cy, z0 + 0.04, z0 + 0.70, 0.15, 0.035, pm["orange_paint"], segs=16)
    _add_cone(objs, f"{name}_band", cx, cy, z0 + 0.32, z0 + 0.48, 0.105, 0.075, pm["white_matte"], segs=16)


def _add_office_desk_station(objs: list[bpy.types.Object], name: str, x0: float, x1: float, y0: float, y1: float, z0: float, pm: dict[str, bpy.types.Material]) -> None:
    # Desk faces -X (legs on sides, dual monitors on east edge facing -X)
    _add_box(objs, f"{name}_top", x0, x1, y0, y1, z0 + 0.71, z0 + 0.76, pm["oak"], bevel=0.015)
    for lx in (x0 + 0.08, x1 - 0.08):
        for ly in (y0 + 0.08, y1 - 0.08):
            _add_box(objs, f"{name}_leg_{lx:.1f}_{ly:.1f}", lx - 0.03, lx + 0.03, ly - 0.03, ly + 0.03, z0, z0 + 0.71, pm["dark_steel"])
    # Pedestal drawer unit
    _add_box(objs, f"{name}_ped", x0 + 0.12, x1 - 0.12, y0 + 0.08, y0 + 0.56, z0 + 0.05, z0 + 0.69, pm["slate"], bevel=0.01)
    # Two widescreen monitors on east edge facing -X
    cy = 0.5 * (y0 + y1)
    for idx, my in enumerate((cy - 0.40, cy + 0.40)):
        _add_box(objs, f"{name}_stand{idx}", x1 - 0.34, x1 - 0.18, my - 0.08, my + 0.08, z0 + 0.76, z0 + 0.79, pm["dark_steel"])
        _add_cyl(objs, f"{name}_post{idx}", x1 - 0.25, my, z0 + 0.78, z0 + 0.98, 0.025, pm["aluminum"], segs=12)
        _add_box(objs, f"{name}_bez{idx}", x1 - 0.30, x1 - 0.24, my - 0.34, my + 0.34, z0 + 0.84, z0 + 1.18, pm["dark_steel"], bevel=0.008)
        _add_box(objs, f"{name}_scr{idx}", x1 - 0.305, x1 - 0.295, my - 0.32, my + 0.32, z0 + 0.86, z0 + 1.16, pm["screen_dashboard"], planar_uv="-X")
    # Keyboard tray
    _add_box(objs, f"{name}_kb", x0 + 0.24, x0 + 0.42, cy - 0.24, cy + 0.24, z0 + 0.76, z0 + 0.78, pm["dark_steel"], bevel=0.005)


def _add_swivel_chair(objs: list[bpy.types.Object], name: str, cx: float, cy: float, z0: float, face_dir: str, pm: dict[str, bpy.types.Material]) -> None:
    # 5-star caster base
    _add_cyl(objs, f"{name}_stem", cx, cy, z0 + 0.06, z0 + 0.45, 0.032, pm["aluminum"], segs=12)
    for k in range(5):
        ang = k * (2.0 * math.pi / 5.0)
        ex, ey = cx + 0.25 * math.cos(ang), cy + 0.25 * math.sin(ang)
        _add_box(objs, f"{name}_arm{k}", min(cx, ex) - 0.02, max(cx, ex) + 0.02, min(cy, ey) - 0.02, max(cy, ey) + 0.02, z0 + 0.04, z0 + 0.08, pm["dark_steel"])
        _add_cyl(objs, f"{name}_whl{k}", ex, ey, z0, z0 + 0.05, 0.03, pm["rubber"], segs=10)
    _add_box(objs, f"{name}_seat", cx - 0.25, cx + 0.25, cy - 0.25, cy + 0.25, z0 + 0.44, z0 + 0.52, pm["slate"], bevel=0.025)
    # Backrest opposite facing side
    if face_dir == "E":
        _add_box(objs, f"{name}_back", cx - 0.26, cx - 0.18, cy - 0.22, cy + 0.22, z0 + 0.54, z0 + 1.06, pm["navy"], bevel=0.02)
    else:
        _add_box(objs, f"{name}_back", cx - 0.22, cx + 0.22, cy + 0.18, cy + 0.26, z0 + 0.54, z0 + 1.06, pm["navy"], bevel=0.02)


def _build_zone_office(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    # Oak laminate floor mat with brushed aluminum perimeter threshold trim
    _add_box(objs, "off_floor", 64.60, 73.70, 20.30, 33.85, 0.006, 0.009, pm["oak"])
    _add_box(objs, "off_trim_w", 64.52, 64.60, 25.00, 27.80, 0.0055, 0.0095, pm["aluminum"])
    _add_box(objs, "off_trim_n", 66.10, 69.10, 33.85, 33.93, 0.0055, 0.0095, pm["aluminum"])
    # Glazed partitions + overhead portals
    _add_glass_wall_seg(objs, "off_ws", 64.45, 64.60, 20.30, 25.00, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_glass_wall_seg(objs, "off_wn", 64.45, 64.60, 27.80, 33.82, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_box(objs, "off_hdr_w", 64.44, 64.61, 25.02, 27.78, 2.55, 2.95, pm["dark_steel"], bevel=0.015)
    _add_glass_wall_seg(objs, "off_nw", 64.63, 66.10, 33.85, 34.00, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_glass_wall_seg(objs, "off_ne", 69.10, 73.70, 33.85, 34.00, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_box(objs, "off_hdr_n", 66.12, 69.08, 33.84, 34.01, 2.55, 2.95, pm["dark_steel"], bevel=0.015)
    _add_sign_board(objs, "off_sign_w", 64.40, 26.40, 2.75, 2.40, 0.42, pm["dark_steel"], pm["sign_office"], "W")
    _add_sign_board(objs, "off_sign_n", 67.60, 34.06, 2.75, 2.40, 0.42, pm["dark_steel"], pm["sign_office"], "N")

    # Feature timber wall along south edge + TV + Credenza + Poster
    _add_box(objs, "off_media_wall", 65.40, 69.60, 20.28, 20.38, z0, 2.38, pm["walnut"], bevel=0.015)
    _add_box(objs, "off_tv_bezel", 65.95, 67.55, 20.41, 20.52, 1.15, 2.05, pm["dark_steel"], bevel=0.015)
    _add_box(objs, "off_tv_scr", 66.02, 67.48, 20.52, 20.54, 1.22, 1.98, pm["screen_dashboard"], planar_uv="+Y")
    _add_box(objs, "off_cred", 65.60, 67.90, 20.41, 20.86, z0 + 0.08, 0.52, pm["oak"], bevel=0.015)
    _add_box(objs, "off_cred_leg", 65.70, 67.80, 20.46, 20.80, z0, z0 + 0.08, pm["dark_steel"])
    _add_box(objs, "off_poster_fr", 68.35, 69.45, 20.41, 20.46, 1.25, 2.02, pm["dark_steel"], bevel=0.01)
    _add_box(objs, "off_poster_im", 68.40, 69.40, 20.46, 20.48, 1.30, 1.97, pm["safety_poster"], planar_uv="+Y")

    # Navy L-shaped Sofa (facing south toward TV) + Coffee Table + Tan Armchair
    _add_box(objs, "sofa_base", 65.20, 67.60, 22.80, 23.68, z0 + 0.08, z0 + 0.42, pm["navy"], bevel=0.03)
    _add_box(objs, "sofa_back", 65.20, 67.60, 23.42, 23.70, z0 + 0.40, z0 + 0.85, pm["navy"], bevel=0.03)
    _add_box(objs, "sofa_arm_l", 65.20, 65.42, 22.78, 23.68, z0 + 0.40, z0 + 0.64, pm["navy"], bevel=0.025)
    _add_box(objs, "sofa_arm_r", 67.38, 67.60, 22.78, 23.68, z0 + 0.40, z0 + 0.64, pm["navy"], bevel=0.025)
    _add_box(objs, "sofa_chaise", 65.20, 66.05, 21.95, 22.82, z0 + 0.08, z0 + 0.44, pm["navy"], bevel=0.03)
    for lx in (65.28, 67.52):
        for ly in (22.88, 23.60):
            _add_cyl(objs, f"sofa_leg_{lx:.1f}_{ly:.1f}", lx, ly, z0, z0 + 0.09, 0.03, pm["walnut"], segs=10)
    _add_box(objs, "ct_top", 66.15, 67.25, 21.55, 22.25, z0 + 0.39, z0 + 0.45, pm["oak"], bevel=0.015)
    for lx in (66.22, 67.18):
        for ly in (21.62, 22.18):
            _add_cyl(objs, f"ct_leg_{lx:.1f}_{ly:.1f}", lx, ly, z0, z0 + 0.39, 0.025, pm["dark_steel"], segs=10)
    # Mugs on coffee table
    _add_cyl(objs, "ct_mug0", 66.55, 21.90, z0 + 0.45, z0 + 0.56, 0.045, pm["white_matte"], segs=14)
    _add_cyl(objs, "ct_mug1", 66.85, 21.85, z0 + 0.45, z0 + 0.56, 0.045, pm["teal_paint"], segs=14)
    # Single-seat Tan Armchair distractor
    _add_box(objs, "arm_base", 68.25, 69.15, 22.65, 23.52, z0 + 0.08, z0 + 0.42, pm["tan"], bevel=0.03)
    _add_box(objs, "arm_back", 68.25, 69.15, 23.26, 23.55, z0 + 0.40, z0 + 0.85, pm["tan"], bevel=0.03)
    _add_box(objs, "arm_l", 68.25, 68.43, 22.65, 23.52, z0 + 0.40, z0 + 0.64, pm["tan"], bevel=0.025)
    _add_box(objs, "arm_r", 68.97, 69.15, 22.65, 23.52, z0 + 0.40, z0 + 0.64, pm["tan"], bevel=0.025)

    # Dual office desks & chairs + pantry & fridge + potted plants
    _add_office_desk_station(objs, "desk0", 71.40, 73.20, 21.60, 23.80, z0, pm)
    _add_swivel_chair(objs, "chair0", 71.00, 22.66, z0, "E", pm)
    _add_office_desk_station(objs, "desk1", 71.40, 73.20, 24.80, 27.00, z0, pm)
    _add_swivel_chair(objs, "chair1", 71.00, 25.86, z0, "E", pm)
    # Pantry counter + coffee maker + microwave
    _add_box(objs, "pantry_cab", 71.85, 73.30, 29.40, 31.80, z0, z0 + 0.86, pm["off_white"], bevel=0.015)
    _add_box(objs, "pantry_top", 71.80, 73.32, 29.38, 31.82, z0 + 0.86, z0 + 0.91, pm["walnut"], bevel=0.01)
    _add_box(objs, "coffee_mkr", 72.15, 72.65, 29.65, 30.10, z0 + 0.91, z0 + 1.28, pm["dark_steel"], bevel=0.015)
    _add_box(objs, "microwave", 72.10, 72.65, 30.70, 31.35, z0 + 0.91, z0 + 1.23, pm["stainless"], bevel=0.01)
    # Stainless Refrigerator
    _add_box(objs, "fridge_body", 72.02, 73.10, 32.10, 33.05, z0, 1.92, pm["stainless"], bevel=0.025)
    _add_box(objs, "fridge_gap", 71.99, 72.04, 32.12, 33.03, 1.24, 1.28, pm["dark_steel"])
    _add_box(objs, "fridge_h1", 71.95, 72.01, 32.92, 32.98, 1.35, 1.80, pm["aluminum"], bevel=0.008)
    _add_box(objs, "fridge_h2", 71.95, 72.01, 32.92, 32.98, 0.70, 1.18, pm["aluminum"], bevel=0.008)
    _add_potted_plant(objs, "off_plant0", 65.10, 28.40, z0, pm)
    _add_potted_plant(objs, "off_plant1", 69.80, 33.20, z0, pm)
    return objs


def _build_zone_qc(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    _add_box(objs, "qc_floor", 74.50, 88.65, 30.30, 39.05, 0.006, 0.009, pm["epoxy_blue"])
    _add_box(objs, "qc_trim_n", 75.50, 78.70, 39.05, 39.13, 0.0055, 0.0095, pm["yellow_paint"])
    _add_glass_wall_seg(objs, "qc_nw", 74.50, 75.50, 39.05, 39.20, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_glass_wall_seg(objs, "qc_ne", 78.70, 88.80, 39.05, 39.20, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_box(objs, "qc_hdr_n", 75.52, 78.68, 39.04, 39.21, 2.55, 2.95, pm["dark_steel"], bevel=0.015)
    _add_glass_wall_seg(objs, "qc_e", 88.65, 88.80, 32.80, 39.02, z0, pm["dark_steel"], pm["off_white"], pm["frosted"])
    _add_sign_board(objs, "qc_sign_n", 77.10, 39.25, 2.75, 2.60, 0.42, pm["dark_steel"], pm["sign_qc"], "N")

    # Granite CMM Machine
    _add_box(objs, "cmm_legs", 82.00, 85.20, 32.00, 34.20, z0, 0.65, pm["dark_steel"], bevel=0.02)
    _add_box(objs, "cmm_table", 81.80, 85.40, 31.80, 34.40, 0.65, 0.94, pm["granite"], bevel=0.02)
    _add_box(objs, "cmm_col_l", 83.20, 83.80, 31.85, 32.20, 0.94, 2.15, pm["off_white"], bevel=0.02)
    _add_box(objs, "cmm_col_r", 83.20, 83.80, 34.00, 34.35, 0.94, 2.15, pm["off_white"], bevel=0.02)
    _add_box(objs, "cmm_beam", 83.15, 83.85, 31.82, 34.38, 2.05, 2.35, pm["teal_paint"], bevel=0.02)
    _add_box(objs, "cmm_head", 83.30, 83.75, 32.90, 33.30, 1.35, 2.10, pm["aluminum"], bevel=0.015)
    _add_cyl(objs, "cmm_probe", 83.52, 33.10, 1.05, 1.35, 0.03, pm["stainless"], segs=12)
    _add_cyl(objs, "cmm_tower", 83.52, 34.18, 2.35, 2.58, 0.045, pm["led_green"], segs=12)

    # QC ESD Workbench + Oscilloscope + Microscope + Stool
    _add_box(objs, "qc_frame", 75.28, 78.52, 31.08, 32.12, z0, 0.80, pm["slate"], bevel=0.01)
    _add_box(objs, "qc_top", 75.20, 78.60, 31.00, 32.20, 0.80, 0.86, pm["epoxy_blue"], bevel=0.015)
    _add_box(objs, "qc_riser", 75.30, 78.50, 31.05, 31.38, 0.86, 1.32, pm["dark_steel"], bevel=0.01)
    _add_box(objs, "qc_scope_box", 75.60, 76.25, 31.38, 31.82, 0.86, 1.16, pm["off_white"], bevel=0.01)
    _add_box(objs, "qc_scope_scr", 75.66, 76.14, 31.82, 31.84, 0.90, 1.12, pm["screen_scope"], planar_uv="+Y")
    _add_box(objs, "qc_micro_base", 77.20, 77.60, 31.45, 31.85, 0.86, 0.92, pm["white_matte"])
    _add_cyl(objs, "qc_micro_arm", 77.40, 31.58, 0.92, 1.24, 0.04, pm["aluminum"], segs=12)
    _add_cyl(objs, "qc_stool_base", 76.90, 32.90, z0, 0.06, 0.24, pm["dark_steel"], segs=18)
    _add_cyl(objs, "qc_stool_stem", 76.90, 32.90, 0.06, 0.60, 0.03, pm["aluminum"], segs=12)
    _add_cyl(objs, "qc_stool_pad", 76.90, 32.90, 0.60, 0.70, 0.20, pm["rubber"], segs=18)

    # Blue rolling tool cart (color distractor vs red tool cart)
    _add_box(objs, "btcart_body", 75.25, 76.15, 36.24, 37.06, z0 + 0.14, 0.92, pm["blue_paint"], bevel=0.02)
    _add_box(objs, "btcart_top", 75.22, 76.18, 36.22, 37.08, 0.92, 0.96, pm["rubber"], bevel=0.01)
    for k in range(5):
        dz = 0.20 + k * 0.135
        _add_box(objs, f"btcart_dr{k}", 75.32, 76.08, 37.06, 37.09, dz, dz + 0.10, pm["aluminum"], bevel=0.005)
    for wx in (75.35, 76.05):
        for wy in (36.34, 36.96):
            _add_cyl(objs, f"btcart_w_{wx:.1f}_{wy:.1f}", wx, wy, z0, z0 + 0.14, 0.06, pm["rubber"], segs=14)
    # Metrology lab cabinet with interior shelves instead of flat glowing lightbox
    _add_box(objs, "lab_cab_back", 87.92, 88.20, 31.40, 36.00, z0, 2.12, pm["slate"], bevel=0.015)
    _add_box(objs, "lab_cab_bot", 86.80, 88.20, 31.40, 36.00, z0, 0.82, pm["off_white"], bevel=0.015)
    _add_box(objs, "lab_cab_top", 86.80, 88.20, 31.40, 36.00, 1.98, 2.12, pm["off_white"], bevel=0.015)
    for sy in (31.40, 33.65, 35.88):
        _add_box(objs, f"lab_cab_p_{sy:.1f}", 86.80, 87.95, sy, sy + 0.12, 0.82, 1.98, pm["dark_steel"])
    for sz in (1.20, 1.58):
        _add_box(objs, f"lab_cab_sh_{sz:.1f}", 86.90, 87.92, 31.52, 35.88, sz, sz + 0.04, pm["aluminum"])
    for idx, py in enumerate((32.1, 32.9, 34.4, 35.2)):
        _add_box(objs, f"lab_inst_{idx}", 87.15, 87.65, py - 0.18, py + 0.18, 0.84, 1.08, pm["teal_paint"] if idx % 2 else pm["blue_paint"], bevel=0.01)
    return objs


def _build_zone_dock(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    zg = 0.020
    _add_box(objs, "dock_floor", 90.60, 98.60, 21.00, 39.00, 0.006, 0.009, pm["concrete"])
    _add_box(objs, "dock_stripe_s", 90.60, 98.60, 29.40, 29.62, 0.0092, 0.011, pm["yellow_paint"])
    _add_box(objs, "dock_stripe_n", 90.60, 98.60, 36.38, 36.60, 0.0092, 0.011, pm["yellow_paint"])
    _add_cyl(objs, "dock_bol_s", 98.30, 29.50, z0, 1.10, 0.14, pm["yellow_paint"], segs=18)
    _add_cyl(objs, "dock_bol_n", 98.30, 36.50, z0, 1.10, 0.14, pm["yellow_paint"], segs=18)
    _add_sign_board(objs, "dock_sign", 98.58, 33.00, 3.80, 3.40, 0.55, pm["dark_steel"], pm["sign_dock"], "W")

    # Yellow Counterbalance Forklift (rear West X=91.8, forks pointing East X=95.0)
    _add_box(objs, "fl_chassis", 91.85, 93.85, 22.38, 23.82, z0 + 0.25, 1.08, pm["yellow_paint"], bevel=0.04)
    _add_box(objs, "fl_cw", 91.80, 92.45, 22.38, 23.82, z0 + 0.30, 1.25, pm["dark_steel"], bevel=0.05)
    _add_box(objs, "fl_seat", 92.55, 93.15, 22.75, 23.45, 1.08, 1.48, pm["rubber"], bevel=0.025)
    for rx in (92.30, 93.60):
        for ry in (22.46, 23.74):
            _add_cyl(objs, f"fl_post_{rx:.1f}_{ry:.1f}", rx, ry, 1.08, 2.08, 0.04, pm["dark_steel"], segs=10)
    _add_box(objs, "fl_cage", 92.22, 93.68, 22.40, 23.80, 2.06, 2.14, pm["dark_steel"], bevel=0.015)
    _add_cyl(objs, "fl_beacon", 92.95, 23.10, 2.14, 2.26, 0.06, pm["amber_glow"], segs=12)
    _add_box(objs, "fl_mast_l", 93.86, 94.04, 22.62, 22.76, z0 + 0.18, 2.18, pm["dark_steel"], bevel=0.01)
    _add_box(objs, "fl_mast_r", 93.86, 94.04, 23.44, 23.58, z0 + 0.18, 2.18, pm["dark_steel"], bevel=0.01)
    _add_box(objs, "fl_fork_l", 94.00, 95.00, 22.72, 22.88, z0 + 0.06, z0 + 0.12, pm["stainless"])
    _add_box(objs, "fl_fork_r", 94.00, 95.00, 23.32, 23.48, z0 + 0.06, z0 + 0.12, pm["stainless"])
    for wx, rad in ((92.22, 0.25), (93.56, 0.34)):
        for wy in (22.28, 23.92):
            _add_cyl(objs, f"fl_whl_{wx:.1f}_{wy:.1f}", wx, wy, z0 + rad, z0 + rad, rad, pm["rubber"], segs=20, axis="Y", length=0.18)

    # Chemical Barrels (2 yellow + 1 blue)
    for bname, cx, cy, mat in (
        ("bar_y0", 96.90, 22.00, pm["yellow_paint"]),
        ("bar_y1", 97.90, 22.00, pm["yellow_paint"]),
        ("bar_b0", 96.90, 23.10, pm["blue_paint"]),
    ):
        _add_cyl(objs, bname, cx, cy, z0, z0 + 0.94, 0.31, mat, segs=22)
        _add_cyl(objs, f"{bname}_r1", cx, cy, z0 + 0.30, z0 + 0.35, 0.325, mat, segs=22)
        _add_cyl(objs, f"{bname}_r2", cx, cy, z0 + 0.62, z0 + 0.67, 0.325, mat, segs=22)

    # Stacked Wooden Pallets & Crates + Packing Tape + Shipping Barcode Labels
    for pname, x0, x1, y0, y1, zb in (
        ("pal0", 91.20, 94.20, 36.80, 38.60, z0),
        ("pal1", 95.40, 98.00, 25.60, 28.00, z0),
        ("ext_pal", 109.50, 112.00, 24.00, 26.00, zg),
    ):
        for r in range(3):
            rx0 = x0 + r * ((x1 - x0) / 3.0) + 0.04
            _add_box(objs, f"{pname}_run{r}", rx0, rx0 + 0.14, y0, y1, zb, zb + 0.11, pm["timber"])
        for d in range(5):
            dy0 = y0 + d * ((y1 - y0 - 0.18) / 4.0)
            _add_box(objs, f"{pname}_slat{d}", x0, x1, dy0, dy0 + 0.18, zb + 0.11, zb + 0.16, pm["timber"], bevel=0.005)
        mx = 0.5 * (x0 + x1)
        for ci, (cx0, cx1, top_z) in enumerate(((x0 + 0.14, mx - 0.08, zb + 1.05), (mx + 0.08, x1 - 0.14, zb + 1.35))):
            _add_box(objs, f"{pname}_c{ci}", cx0, cx1, y0 + 0.14, y1 - 0.14, zb + 0.16, top_z, pm["carton"], bevel=0.015)
            cy_m = 0.5 * (y0 + y1)
            _add_box(objs, f"{pname}_tp{ci}", cx0 + 0.04, cx1 - 0.04, cy_m - 0.04, cy_m + 0.04, top_z, top_z + 0.006, pm["packing_tape"])
            _add_box(objs, f"{pname}_lbl{ci}", cx0 + 0.18, cx0 + 0.48, y0 + 0.132, y0 + 0.142, zb + 0.55, zb + 0.78, pm["freight_label"], planar_uv="-Y")
            _add_box(objs, f"{pname}_lbln{ci}", cx0 + 0.18, cx0 + 0.48, y1 - 0.142, y1 - 0.132, zb + 0.55, zb + 0.78, pm["freight_label"], planar_uv="+Y")
    _add_box(objs, "pjack_f1", 91.25, 92.45, 34.08, 34.24, z0 + 0.05, z0 + 0.14, pm["orange_paint"])
    _add_box(objs, "pjack_f2", 91.25, 92.45, 34.56, 34.72, z0 + 0.05, z0 + 0.14, pm["orange_paint"])
    _add_box(objs, "pjack_hd", 92.45, 92.75, 34.12, 34.68, z0 + 0.08, z0 + 1.16, pm["dark_steel"])
    _add_extinguisher(objs, "dock_ext", 98.10, 28.65, z0, pm)

    # East Exterior Apron crates, blue dumpster, safety cones
    _add_box(objs, "ext_crate_or", 106.00, 108.40, 24.00, 26.20, zg, zg + 1.42, pm["orange_paint"], bevel=0.03)
    _add_box(objs, "ext_dumpster", 112.60, 114.90, 24.00, 26.50, zg, zg + 1.38, pm["blue_paint"], bevel=0.03)
    _add_box(objs, "ext_dump_lid", 112.65, 114.85, 24.05, 26.45, zg + 1.38, zg + 1.48, pm["rubber"])
    _add_cone_prop(objs, "dock_cone0", 104.50, 29.00, zg, pm)
    _add_cone_prop(objs, "dock_cone1", 104.50, 36.90, zg, pm)
    return objs


def _build_zone_elec(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    _add_box(objs, "elec_floor", 31.35, 47.65, 60.90, 67.20, 0.006, 0.009, pm["raised_floor"])
    _add_box(objs, "elec_trim_s", 37.40, 40.60, 60.75, 60.85, 0.0055, 0.0095, pm["yellow_paint"])
    _add_glass_wall_seg(objs, "elec_sw", 31.38, 37.40, 60.75, 60.90, z0, pm["dark_steel"], pm["slate"], pm["frosted"])
    _add_glass_wall_seg(objs, "elec_se", 40.60, 47.62, 60.75, 60.90, z0, pm["dark_steel"], pm["slate"], pm["frosted"])
    _add_box(objs, "elec_hdr_s", 37.42, 40.58, 60.74, 60.91, 2.55, 2.95, pm["dark_steel"], bevel=0.015)
    _add_glass_wall_seg(objs, "elec_w", 31.20, 31.35, 60.90, 67.20, z0, pm["dark_steel"], pm["slate"], pm["frosted"])
    _add_glass_wall_seg(objs, "elec_e", 47.65, 47.80, 60.90, 67.20, z0, pm["dark_steel"], pm["slate"], pm["frosted"])
    _add_sign_board(objs, "elec_sign_s", 39.00, 60.68, 2.75, 2.80, 0.42, pm["dark_steel"], pm["sign_elec"], "S")

    # 4 Black 42U IT Server Racks (front facing -Y with horizontal blade units & LEDs)
    for k in range(4):
        rx0 = 32.02 + k * 0.95
        _add_box(objs, f"srv_cab{k}", rx0, rx0 + 0.88, 65.52, 66.74, z0, 2.18, pm["dark_steel"], bevel=0.02)
        _add_box(objs, f"srv_door{k}", rx0 + 0.06, rx0 + 0.82, 65.49, 65.53, z0 + 0.08, 2.10, pm["slate"])
        for u in range(9):
            uz = z0 + 0.22 + u * 0.20
            _add_box(objs, f"srv_u{k}_{u}", rx0 + 0.12, rx0 + 0.76, 65.47, 65.50, uz, uz + 0.13, pm["dark_steel"])
            _add_box(objs, f"srv_ledg{k}_{u}", rx0 + 0.16, rx0 + 0.24, 65.46, 65.48, uz + 0.04, uz + 0.08, pm["led_green"] if u % 2 == 0 else pm["led_cyan"])

    # 3 HV Grey Switchgear Panels (front facing -Y with plinth, door frames, digital meter & vents)
    for k in range(3):
        ex0 = 42.25 + k * 1.48
        _add_box(objs, f"hv_plinth{k}", ex0, ex0 + 1.38, 65.52, 66.74, z0, z0 + 0.12, pm["dark_steel"])
        _add_box(objs, f"hv_cab{k}", ex0, ex0 + 1.38, 65.52, 66.74, z0 + 0.12, 2.12, pm["off_white"], bevel=0.02)
        _add_box(objs, f"hv_louver{k}", ex0 + 0.14, ex0 + 0.62, 65.49, 65.53, 0.35, 0.72, pm["slate"])
        _add_box(objs, f"hv_meter{k}", ex0 + 0.78, ex0 + 1.22, 65.49, 65.53, 1.56, 1.84, pm["screen_dashboard"], planar_uv="-Y")
        _add_box(objs, f"hv_hz{k}", ex0 + 0.18, ex0 + 0.60, 65.49, 65.53, 1.46, 1.84, pm["safety_poster"], planar_uv="-Y")
        _add_box(objs, f"hv_sw{k}", ex0 + 0.88, ex0 + 1.12, 65.48, 65.52, 1.18, 1.38, pm["red_paint"])

    # Control Console + Chair + Fire Extinguisher
    _add_box(objs, "ctrl_desk", 32.10, 34.90, 61.90, 63.00, z0, 0.78, pm["slate"], bevel=0.02)
    for m in range(3):
        mx0 = 32.35 + m * 0.80
        _add_box(objs, f"ctrl_mon{m}", mx0, mx0 + 0.72, 62.12, 62.24, 0.86, 1.30, pm["dark_steel"], bevel=0.01)
        _add_box(objs, f"ctrl_scr{m}", mx0 + 0.04, mx0 + 0.68, 62.24, 62.26, 0.90, 1.26, pm["screen_dashboard"], planar_uv="+Y")
    _add_swivel_chair(objs, "ctrl_chair", 33.50, 63.48, z0, "S", pm)
    _add_extinguisher(objs, "elec_ext", 41.38, 61.63, z0, pm)
    return objs


def _build_zone_charging(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    _add_box(objs, "chg_floor", 50.60, 59.40, 61.20, 67.20, 0.006, 0.009, pm["charging_pad_mat"])
    _add_box(objs, "chg_stripe_w", 50.60, 50.76, 61.20, 67.20, 0.0092, 0.011, pm["yellow_paint"])
    _add_box(objs, "chg_stripe_e", 59.24, 59.40, 61.20, 67.20, 0.0092, 0.011, pm["yellow_paint"])
    _add_box(objs, "chg_stripe_s", 50.60, 59.40, 61.20, 61.36, 0.0092, 0.011, pm["yellow_paint"])
    _add_box(objs, "chg_pad0", 51.60, 53.60, 63.60, 65.30, 0.0092, 0.011, pm["teal_paint"])
    _add_box(objs, "chg_pad1", 54.00, 56.00, 63.60, 65.30, 0.0092, 0.011, pm["teal_paint"])
    _add_cyl(objs, "chg_bol_w", 50.85, 61.50, z0, 1.05, 0.14, pm["yellow_paint"], segs=18)
    _add_cyl(objs, "chg_bol_e", 59.15, 61.50, z0, 1.05, 0.14, pm["yellow_paint"], segs=18)
    _add_sign_board(objs, "chg_sign", 55.00, 67.35, 3.00, 2.80, 0.45, pm["dark_steel"], pm["sign_charge"], "S")

    for i, cx0 in enumerate((52.00, 54.40)):
        _add_box(objs, f"chg_base{i}", cx0, cx0 + 1.20, 65.50, 66.70, z0, z0 + 0.14, pm["dark_steel"], bevel=0.02)
        _add_box(objs, f"chg_col{i}", cx0 + 0.16, cx0 + 1.04, 65.72, 66.52, z0 + 0.14, 1.62, pm["white_matte"], bevel=0.03)
        _add_box(objs, f"chg_top{i}", cx0 + 0.18, cx0 + 1.02, 65.74, 66.50, 1.62, 1.72, pm["teal_paint"], bevel=0.02)
        _add_box(objs, f"chg_scr{i}", cx0 + 0.34, cx0 + 0.86, 65.69, 65.73, 1.10, 1.48, pm["screen_dashboard"], planar_uv="-Y")
        _add_box(objs, f"chg_ring{i}", cx0 + 0.32, cx0 + 0.88, 65.68, 65.72, 1.50, 1.56, pm["led_green"])
        _add_cyl(objs, f"chg_cbl{i}", cx0 + 1.08, 66.10, 0.90, 0.90, 0.18, pm["orange_paint"], segs=14, axis="X", length=0.10)

    # Green Flammable/Battery Safety Cabinet with plinth, doors, handles & vents
    _add_box(objs, "grn_plinth", 57.32, 58.88, 65.55, 66.65, z0, z0 + 0.10, pm["dark_steel"])
    _add_box(objs, "grn_cab", 57.30, 58.90, 65.55, 66.65, z0 + 0.10, 1.98, pm["green_paint"], bevel=0.02)
    _add_box(objs, "grn_seam", 58.08, 58.12, 65.52, 65.56, 0.22, 1.88, pm["dark_steel"])
    _add_box(objs, "grn_h1", 57.95, 58.02, 65.49, 65.55, 0.95, 1.18, pm["stainless"])
    _add_box(objs, "grn_h2", 58.18, 58.25, 65.49, 65.55, 0.95, 1.18, pm["stainless"])
    _add_box(objs, "grn_vent0", 57.46, 57.90, 65.52, 65.56, 0.24, 0.42, pm["slate"])
    _add_box(objs, "grn_vent1", 58.30, 58.74, 65.52, 65.56, 0.24, 0.42, pm["slate"])
    _add_box(objs, "grn_hz", 57.85, 58.35, 65.52, 65.56, 1.38, 1.78, pm["safety_poster"], planar_uv="-Y")

    # Rolling Battery Diagnostic Cart (grounded on wheels + steel push handle + top meter)
    for wx in (51.72, 52.48):
        for wy in (62.30, 62.90):
            _add_cyl(objs, f"dcart_w_{wx:.2f}_{wy:.2f}", wx, wy, z0 + 0.06, z0 + 0.06, 0.06, pm["rubber"], segs=16, axis="Y", length=0.05)
    _add_box(objs, "diag_cart", 51.65, 52.55, 62.22, 62.98, z0 + 0.12, 0.86, pm["yellow_paint"], bevel=0.02)
    _add_box(objs, "diag_top", 51.63, 52.57, 62.20, 63.00, 0.86, 0.91, pm["dark_steel"], bevel=0.01)
    for k in range(3):
        dz = 0.22 + k * 0.20
        _add_box(objs, f"diag_dr{k}", 51.73, 52.47, 62.19, 62.23, dz, dz + 0.15, pm["slate"])
    _add_box(objs, "diag_meter", 51.82, 52.38, 62.38, 62.82, 0.91, 1.04, pm["slate"], bevel=0.01)
    _add_box(objs, "diag_scr", 51.86, 52.34, 62.36, 62.40, 0.93, 1.02, pm["screen_scope"], planar_uv="-Y")
    _add_cyl(objs, "diag_hdl", 52.62, 62.60, 0.90, 0.90, 0.02, pm["stainless"], segs=12, axis="Y", length=0.68)
    return objs


def _build_zone_assembly(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    z0 = 0.005
    _add_box(objs, "asm_floor", 31.20, 41.80, 29.20, 34.80, 0.006, 0.009, pm["concrete"])
    _add_box(objs, "asm_lane_s", 31.20, 41.80, 29.20, 29.36, 0.0092, 0.011, pm["yellow_paint"])
    _add_box(objs, "asm_lane_n", 31.20, 41.80, 34.64, 34.80, 0.0092, 0.011, pm["yellow_paint"])

    # Roller Conveyor Belt + Blue Tote Crates
    _add_box(objs, "conv_rail_s", 32.20, 39.40, 31.20, 31.32, 0.62, 0.78, pm["slate"], bevel=0.01)
    _add_box(objs, "conv_rail_n", 32.20, 39.40, 32.18, 32.30, 0.62, 0.78, pm["slate"], bevel=0.01)
    _add_box(objs, "conv_belt", 32.22, 39.38, 31.32, 32.18, 0.64, 0.70, pm["rubber"])
    for lx in (32.4, 34.6, 36.8, 39.1):
        for ly in (31.28, 32.22):
            _add_box(objs, f"conv_leg_{lx:.1f}_{ly:.1f}", lx - 0.04, lx + 0.04, ly - 0.04, ly + 0.04, z0, 0.64, pm["dark_steel"])
    for tx in (32.8, 34.3, 35.8, 37.3, 38.7):
        _add_box(objs, f"conv_tote_{tx:.1f}", tx - 0.30, tx + 0.30, 31.48, 32.02, 0.70, 0.96, pm["blue_paint"], bevel=0.015)

    # Articulated Orange Robot Arm Pedestal
    _add_cyl(objs, "arm_ped", 35.80, 33.60, z0, 0.85, 0.42, pm["dark_steel"], segs=22)
    _add_cyl(objs, "arm_turret", 35.80, 33.60, 0.85, 1.15, 0.24, pm["orange_paint"], segs=20)
    _add_box(objs, "arm_lower", 35.65, 35.95, 33.30, 33.65, 1.15, 1.85, pm["orange_paint"], bevel=0.03)
    _add_box(objs, "arm_upper", 35.68, 35.92, 32.85, 33.55, 1.78, 2.02, pm["white_matte"], bevel=0.025)

    # Reception Kiosk + Campus Map Totem + Recycling + Plant + Extinguisher + Cones
    _add_box(objs, "rec_desk", 54.40, 56.20, 21.15, 22.35, z0, 1.08, pm["oak"], bevel=0.02)
    _add_box(objs, "rec_trim", 54.38, 56.22, 22.25, 22.40, z0 + 0.05, 1.12, pm["white_matte"], bevel=0.01)
    _add_box(objs, "rec_totem", 56.25, 57.00, 21.20, 22.30, z0, 2.08, pm["dark_steel"], bevel=0.02)
    _add_box(objs, "rec_map", 56.32, 56.92, 22.30, 22.33, 0.85, 1.85, pm["screen_campus_map"], planar_uv="+Y")
    for idx, (col, dx) in enumerate(((pm["blue_paint"], 51.45), (pm["green_paint"], 52.10), (pm["slate"], 52.75))):
        _add_box(objs, f"recyc{idx}", dx, dx + 0.58, 21.02, 21.78, z0, 0.92, col, bevel=0.02)
    _add_potted_plant(objs, "lobby_plant", 57.50, 21.40, z0, pm)
    _add_extinguisher(objs, "lobby_ext", 49.73, 25.03, z0, pm)
    _add_cone_prop(objs, "aisle_cone0", 43.20, 34.40, z0, pm)
    _add_cone_prop(objs, "aisle_cone1", 43.20, 43.20, z0, pm)
    return objs


def _build_zone_exterior(tex_dir: Path, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    objs: list[bpy.types.Object] = []
    zg = 0.020
    zd = 0.024
    # Vending Machine (South-facing front at Y=18.70)
    _add_box(objs, "vend_body", 64.62, 65.78, 18.74, 19.55, zg, zg + 2.00, pm["red_paint"], bevel=0.025)
    _add_box(objs, "vend_face", 64.70, 65.70, 18.70, 18.75, zg + 0.08, zg + 1.94, pm["vending_front"], planar_uv="-Y")
    # Outdoor Benches
    for i, bx0 in enumerate((67.00, 53.20)):
        _add_box(objs, f"bench_leg_l{i}", bx0 + 0.12, bx0 + 0.24, 18.88, 19.38, zg, zg + 0.40, pm["dark_steel"])
        _add_box(objs, f"bench_leg_r{i}", bx0 + 1.76, bx0 + 1.88, 18.88, 19.38, zg, zg + 0.40, pm["dark_steel"])
        _add_box(objs, f"bench_seat{i}", bx0, bx0 + 2.00, 18.80, 19.35, zg + 0.40, zg + 0.48, pm["timber"], bevel=0.015)
        _add_box(objs, f"bench_back{i}", bx0, bx0 + 2.00, 19.34, 19.44, zg + 0.50, zg + 0.84, pm["timber"], bevel=0.015)
    # Campus Map Sign + Planters
    _add_box(objs, "cmap_base", 55.82, 56.98, 18.86, 19.44, zg, zg + 0.35, pm["dark_steel"], bevel=0.02)
    _add_box(objs, "cmap_box", 55.88, 56.92, 18.92, 19.38, zg + 0.35, zg + 2.12, pm["slate"], bevel=0.02)
    _add_box(objs, "cmap_scr", 55.95, 56.85, 18.88, 18.93, zg + 0.75, zg + 1.95, pm["screen_campus_map"], planar_uv="-Y")
    for idx, px0 in enumerate((65.95, 52.00)):
        _add_box(objs, f"ex_planter{idx}", px0, px0 + 0.80, 18.75, 19.45, zg, zg + 0.44, pm["off_white"], bevel=0.02)
        _add_box(objs, f"ex_rim{idx}", px0 - 0.02, px0 + 0.82, 18.73, 19.47, zg + 0.42, zg + 0.47, pm["slate"])
        _add_box(objs, f"ex_soil{idx}", px0 + 0.06, px0 + 0.74, 18.81, 19.39, zg + 0.42, zg + 0.46, pm["soil"])
        pcx = px0 + 0.40
        for fi, (dx, dy, zz, rr, m) in enumerate((
            (0.0, 0.0, 0.72, 0.20, pm["foliage"]),
            (-0.18, -0.10, 0.62, 0.16, pm["foliage_alt"]),
            (0.18, -0.08, 0.64, 0.16, pm["foliage"]),
            (-0.12, 0.14, 0.63, 0.15, pm["foliage"]),
            (0.14, 0.12, 0.60, 0.15, pm["foliage_alt"]),
            (0.0, 0.0, 0.84, 0.14, pm["foliage_alt"]),
        )):
            _add_ico(objs, f"ex_bush{idx}_{fi}", pcx + dx, 19.10 + dy, zg + zz, rr, rr, rr * 0.78, m)

    # SE Break Gazebo Patio + Slatted Timber Pergola + Picnic Tables + Bike Rack
    _add_box(objs, "gaz_deck", 103.50, 114.50, 3.50, 10.50, 0.001, zd, pm["timber"], bevel=0.01)
    for px, py in ((104.20, 4.20), (113.80, 4.20), (104.20, 9.80), (113.80, 9.80)):
        _add_box(objs, f"gaz_post_{px:.0f}_{py:.0f}", px - 0.14, px + 0.14, py - 0.14, py + 0.14, zd, 2.75, pm["timber"], bevel=0.015)
    _add_box(objs, "gaz_beam_s", 103.80, 114.20, 4.05, 4.35, 2.75, 2.95, pm["timber"], bevel=0.01)
    _add_box(objs, "gaz_beam_n", 103.80, 114.20, 9.65, 9.95, 2.75, 2.95, pm["timber"], bevel=0.01)
    for sx in range(13):
        rx = 104.10 + sx * 0.82
        _add_box(objs, f"gaz_slat{sx}", rx - 0.06, rx + 0.06, 3.80, 10.20, 2.86, 2.98, pm["walnut"])
    for i, tx0 in enumerate((105.60, 109.60)):
        _add_box(objs, f"pic_top{i}", tx0 + 0.30, tx0 + 1.70, 5.85, 8.15, zd + 0.72, zd + 0.79, pm["oak"], bevel=0.015)
        _add_box(objs, f"pic_b0{i}", tx0, tx0 + 0.38, 5.95, 8.05, zd + 0.40, zd + 0.46, pm["oak"], bevel=0.01)
        _add_box(objs, f"pic_b1{i}", tx0 + 1.62, tx0 + 2.00, 5.95, 8.05, zd + 0.40, zd + 0.46, pm["oak"], bevel=0.01)
        for ly in (6.15, 7.85):
            _add_box(objs, f"pic_leg{i}_{ly:.1f}", tx0 + 0.25, tx0 + 1.75, ly - 0.05, ly + 0.05, zd, zd + 0.72, pm["dark_steel"])
    _add_box(objs, "gaz_bin", 104.52, 105.08, 8.62, 9.18, zd, zd + 0.92, pm["green_paint"], bevel=0.02)
    _add_box(objs, "bike_rack_b", 112.45, 113.55, 5.25, 7.55, zd, zd + 0.06, pm["dark_steel"])
    for by in (5.80, 6.95):
        _add_cyl(objs, f"bike_wh_f_{by:.1f}", 112.68, by, zd + 0.32, zd + 0.32, 0.30, pm["rubber"], segs=18, axis="Y", length=0.05)
        _add_cyl(objs, f"bike_wh_r_{by:.1f}", 113.38, by, zd + 0.32, zd + 0.32, 0.30, pm["rubber"], segs=18, axis="Y", length=0.05)
        _add_box(objs, f"bike_fr_{by:.1f}", 112.70, 113.36, by - 0.04, by + 0.04, zd + 0.38, zd + 0.92, pm["blue_paint"], bevel=0.01)
    return objs


def _add_bounce_floor_and_lights(zone: ZoneSpec, pm: dict[str, bpy.types.Material]) -> list[bpy.types.Object]:
    """Temporary indirect bounce concrete floor + matched area/sun lights for realistic baking."""
    temp_objs: list[bpy.types.Object] = []
    x0, y0, x1, y1 = zone.floor_bounds
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    w, h = max(12.0, (x1 - x0) + 14.0), max(12.0, (y1 - y0) + 14.0)
    z_floor = 0.018 if zone.is_exterior else 0.004
    _add_box(temp_objs, "tmp_bounce_floor", cx - 0.5 * w, cx + 0.5 * w, cy - 0.5 * h, cy + 0.5 * h, z_floor - 0.02, z_floor, pm["concrete"])

    # Overhead area light panels calibrated to match 2.0.0 lightmap brightness
    ldata = bpy.data.lights.new(name=f"key_{zone.zone_id}", type="AREA")
    ldata.shape = "RECTANGLE"
    ldata.size = max(4.0, (x1 - x0) * 0.75)
    ldata.size_y = max(4.0, (y1 - y0) * 0.75)
    ldata.energy = 1100.0 if zone.is_exterior else 850.0
    ldata.color = (1.0, 0.98, 0.94) if zone.is_exterior else (0.98, 0.99, 1.0)
    lobj = bpy.data.objects.new(name=f"key_{zone.zone_id}", object_data=ldata)
    bpy.context.collection.objects.link(lobj)
    lobj.location = (cx, cy, 4.9 if not zone.is_exterior else 6.8)
    temp_objs.append(lobj)

    fill_data = bpy.data.lights.new(name=f"fill_{zone.zone_id}", type="AREA")
    fill_data.size = 6.0
    fill_data.energy = 420.0
    fill_obj = bpy.data.objects.new(name=f"fill_{zone.zone_id}", object_data=fill_data)
    bpy.context.collection.objects.link(fill_obj)
    fill_obj.location = (x0 - 3.0, y0 - 3.0, 3.6)
    fill_obj.rotation_euler = (math.radians(38.0), 0.0, math.radians(-42.0))
    temp_objs.append(fill_obj)
    return temp_objs


def _bake_and_export_zone(
    zone: ZoneSpec,
    builders: dict[str, Any],
    tex_dir: Path,
    out_dir: Path,
    samples: int,
) -> dict[str, Any]:
    _clear_scene()
    backend = _configure_cycles(samples=samples)
    pm = _build_palette(tex_dir)
    objs = builders[zone.zone_id](tex_dir, pm)
    temp_objs = _add_bounce_floor_and_lights(zone, pm)

    # Join zone visual geometry into 1 object
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objs:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.join()
    joined = bpy.context.view_layer.objects.active
    joined.name = f"v3_{zone.zone_id}"

    # Smart-UV pack into BakeUV (keeping existing UVMap intact for image textures!)
    joined.data.uv_layers.active = joined.data.uv_layers["BakeUV"]
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(66.0), island_margin=0.004, scale_to_bounds=True)
    bpy.ops.object.mode_set(mode="OBJECT")

    # Create bake target image & wire unlinked TexImage node on every material slot
    bake_img = bpy.data.images.new(name=f"v3_{zone.zone_id}", width=2048, height=2048, alpha=False)
    bake_img.colorspace_settings.name = "sRGB"
    for mat in joined.data.materials:
        if mat is None or not mat.use_nodes:
            continue
        nodes = mat.node_tree.nodes
        t = nodes.new("ShaderNodeTexImage")
        t.image = bake_img
        uv_node = nodes.new("ShaderNodeUVMap")
        uv_node.uv_map = "BakeUV"
        mat.node_tree.links.new(uv_node.outputs["UV"], t.inputs["Vector"])
        for n in nodes:
            n.select = False
        t.select = True
        nodes.active = t

    scene = bpy.context.scene
    scene.render.bake.use_pass_direct = True
    scene.render.bake.use_pass_indirect = True
    scene.render.bake.use_pass_diffuse = True
    scene.render.bake.use_pass_glossy = True
    scene.render.bake.use_pass_emit = True
    scene.render.bake.margin = 6
    bpy.ops.object.select_all(action="DESELECT")
    joined.select_set(True)
    bpy.context.view_layer.objects.active = joined
    bpy.ops.object.bake(type="COMBINED")

    out_png = out_dir / f"v3_{zone.zone_id}.png"
    bake_img.filepath_raw = str(out_png)
    bake_img.file_format = "PNG"
    bake_img.save()

    # Delete temporary bounce floor & lights; promote BakeUV -> sole UVMap before OBJ export
    for t in temp_objs:
        bpy.data.objects.remove(t, do_unlink=True)
    uv_orig = joined.data.uv_layers.get("UVMap")
    if uv_orig is not None:
        joined.data.uv_layers.remove(uv_orig)
    joined.data.uv_layers["BakeUV"].name = "UVMap"

    out_obj = out_dir / f"v3_{zone.zone_id}.obj"
    bpy.ops.object.select_all(action="DESELECT")
    joined.select_set(True)
    bpy.ops.wm.obj_export(
        filepath=str(out_obj),
        export_selected_objects=True,
        apply_modifiers=True,
        forward_axis="Y",
        up_axis="Z",
        export_uv=True,
        export_normals=True,
        export_materials=False,
        export_triangulated_mesh=True,
    )
    return {
        "zone": zone.zone_id,
        "backend": backend,
        "verts": len(joined.data.vertices),
        "polys": len(joined.data.polygons),
        "obj": str(out_obj),
        "png": str(out_png),
    }


def main() -> int:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--tex-dir", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=48)
    parser.add_argument("--only-zone", default="")
    args = parser.parse_args(argv)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    zones = build_v3_layout()
    builders = {
        "office_lounge": _build_zone_office,
        "qc_lab": _build_zone_qc,
        "loading_dock": _build_zone_dock,
        "electrical_room": _build_zone_elec,
        "charging_bay": _build_zone_charging,
        "assembly_reception": _build_zone_assembly,
        "exterior_plaza": _build_zone_exterior,
    }
    for zone in zones:
        if args.only_zone and zone.zone_id != args.only_zone:
            continue
        stat = _bake_and_export_zone(zone, builders, args.tex_dir.resolve(), args.output_dir.resolve(), args.samples)
        print(f"BAKED {stat['zone']}: backend={stat['backend']} verts={stat['verts']} polys={stat['polys']}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
