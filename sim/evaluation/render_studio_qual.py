#!/usr/bin/env python3
"""Render studio-lit, zero-text MuJoCo 4.1 frames and exact 3D projection metadata.

Uses procedural architectural textures (terrazzo floor, matte plaster walls, timber trim)
and daylight 3-point lighting with soft shadows. All decorative trims use contype=0/conaffinity=0
so contact physics match the benchmark identically. Zero OpenCV text is baked onto renders.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from decision.semantic_navigation.agentic_harness import extract_navigable_trajectories
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.evaluation.interactive_nav_full_eval import (
    OB_FOVY_DEG,
    OB_H,
    OB_W,
    _boot,
    _build_scenario_xml,
    _k_from_fovy,
    _render_ob,
    _sample_params,
    _steer_toward,
    _yaw_from_quat,
)
from sim.evaluation.office_scene_props import (
    ASSETS_DIR,
    load_cc0_manifest,
    register_cc0_model,
    room_furn_list,
)

QUAL_W, QUAL_H = 1280, 720
CC0_MANIFEST = load_cc0_manifest()

SKILL_BUILDER = Path("C:/Users/99563/.gemini/config/skills/mujoco-studio-video/scripts/scene_builder.py")


def _load_tex_helper(tex_dir: Path) -> dict[str, Path]:
    spec = importlib.util.spec_from_file_location("studio_sb", str(SKILL_BUILDER))
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Cannot load {SKILL_BUILDER}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.ensure_architectural_textures(tex_dir)


def _add_pbr_floor(asset: ET.Element, name: str, folder_key: str, repeat: str, rgba: str) -> None:
    pbr = CC0_MANIFEST.get("pbr_textures", {}).get(folder_key)
    if not pbr:
        ET.SubElement(asset, "material", name=name, rgba=rgba, reflectance="0.02", specular="0.10", shininess="0.14")
        return
    mat = ET.SubElement(
        asset, "material", name=name, rgba=rgba, texrepeat=repeat, texuniform="true",
        reflectance="0.03", specular="0.14", shininess="0.20",
    )
    for role in ("rgb", "normal", "orm"):
        rel = pbr.get(role)
        if not rel or not (ASSETS_DIR / rel).exists():
            continue
        tname = f"pbr_{folder_key}_{role}"
        ET.SubElement(asset, "texture", name=tname, type="2d", file=str((ASSETS_DIR / rel).resolve()))
        ET.SubElement(mat, "layer", texture=tname, role=role)


def _upgrade_studio_xml(
    xml_path: Path,
    tex_paths: dict[str, Path],
    scenario: str,
    params: dict[str, Any],
    *,
    add_baseboard: bool = True,
) -> Path:
    """Replace flat checker floor & proxy boxes with PBR architectural zones and CC0 3D meshes."""
    tree = ET.parse(xml_path)
    root = tree.getroot()

    vis = root.find("visual")
    if vis is None:
        vis = ET.SubElement(root, "visual")
    glob = vis.find("global")
    if glob is not None:
        glob.set("offwidth", str(QUAL_W))
        glob.set("offheight", str(QUAL_H))
        glob.set("fovy", f"{OB_FOVY_DEG:.1f}")
    else:
        ET.SubElement(vis, "global", offwidth=str(QUAL_W), offheight=str(QUAL_H), fovy=f"{OB_FOVY_DEG:.1f}")
    qual = vis.find("quality")
    if qual is None:
        ET.SubElement(vis, "quality", shadowsize="2048", offsamples="4")
    else:
        qual.set("shadowsize", "2048")
        qual.set("offsamples", "4")
    hl = vis.find("headlight")
    if hl is not None:
        hl.set("diffuse", "0.14 0.15 0.17")
        hl.set("ambient", "0.18 0.20 0.22")
        hl.set("specular", "0.10 0.10 0.12")
    if vis.find("rgba") is None:
        ET.SubElement(vis, "rgba", haze="0.86 0.88 0.91 1")
    mp = vis.find("map")
    if mp is not None:
        mp.set("fogstart", "18")
        mp.set("fogend", "55")
        mp.set("shadowclip", "1.0")

    asset = root.find("asset")
    if asset is None:
        asset = ET.SubElement(root, "asset")
    # Clear old checker floor texture/material while preserving object materials.
    for old_t in list(asset.findall("texture")):
        if old_t.get("name") == "tex_floor":
            asset.remove(old_t)
    for old_m in list(asset.findall("material")):
        if old_m.get("name") in ("mat_floor", "wall_hi", "wall_low", "door_teal", "box_card", "crate_heavy"):
            asset.remove(old_m)

    ET.SubElement(
        asset, "texture", name="sky", type="skybox", builtin="gradient",
        rgb1="0.97 0.98 0.99", rgb2="0.90 0.93 0.96", width="512", height="512",
    )
    ET.SubElement(asset, "texture", name="tex_floor", type="2d", file=str(tex_paths["terrazzo_floor"].resolve()))
    ET.SubElement(asset, "texture", name="tex_wall", type="2d", file=str(tex_paths["landing_stone"].resolve()))
    ET.SubElement(
        asset, "material", name="mat_floor", rgba="0.89 0.90 0.92 1",
        reflectance="0.0", shininess="0.05", specular="0.02",
    )
    _add_pbr_floor(asset, "mat_z_terrazzo", "terrazzo_tiles", "0.85 0.85", "0.94 0.93 0.90 1")
    _add_pbr_floor(asset, "mat_z_oak", "herringbone_parquet", "0.75 0.75", "0.92 0.88 0.82 1")
    _add_pbr_floor(asset, "mat_z_conc", "hangar_concrete_floor", "0.70 0.70", "0.88 0.89 0.90 1")
    ET.SubElement(
        asset, "material", name="wall_hi", texture="tex_wall", rgba="0.96 0.95 0.92 1",
        texrepeat="0.9 0.9", texuniform="true", reflectance="0.01", specular="0.05", shininess="0.08",
    )
    ET.SubElement(
        asset, "material", name="wall_low", rgba="0.78 0.81 0.84 1",
        reflectance="0.01", specular="0.05", shininess="0.08",
    )
    ET.SubElement(
        asset, "material", name="door_teal", rgba="0.12 0.39 0.49 1",
        reflectance="0.04", specular="0.20", shininess="0.30",
    )
    ET.SubElement(
        asset, "material", name="box_card", rgba="0.72 0.52 0.28 1",
        reflectance="0.01", specular="0.05", shininess="0.08",
    )
    ET.SubElement(
        asset, "material", name="crate_heavy", rgba="0.68 0.20 0.15 1",
        reflectance="0.02", specular="0.12", shininess="0.18",
    )
    ET.SubElement(
        asset, "material", name="mat_trim", rgba="0.26 0.28 0.32 1",
        reflectance="0.03", specular="0.14", shininess="0.22",
    )
    ET.SubElement(
        asset, "material", name="mat_brass", rgba="0.78 0.64 0.26 1",
        reflectance="0.22", specular="0.68", shininess="0.65",
    )

    wb = root.find("worldbody")
    assert wb is not None
    for old_l in list(wb.findall("light")):
        wb.remove(old_l)
    # Balanced studio lighting (total irradiance ~0.88) so terrazzo mortar joints and soft shadows read cleanly.
    ET.SubElement(
        wb, "light", pos="3.5 -6.5 9.5", dir="-0.28 0.55 -0.82",
        diffuse="0.54 0.52 0.49", specular="0.22 0.22 0.20", directional="true", castshadow="true",
    )
    ET.SubElement(
        wb, "light", pos="-5.0 5.5 6.5", dir="0.48 -0.45 -0.75",
        diffuse="0.16 0.19 0.24", specular="0.08 0.10 0.12", directional="true", castshadow="false",
    )
    ET.SubElement(
        wb, "light", pos="4.0 3.0 3.2", dir="-0.30 -0.35 -0.60",
        diffuse="0.12 0.14 0.16", specular="0.10 0.10 0.12", directional="true", castshadow="false",
    )

    if add_baseboard:
        for g in list(wb.findall("geom")):
            gn = g.get("name") or ""
            if gn == "floor":
                g.set("size", "45 45 0.1")
            if gn.startswith("w_furn_"):
                # Keep exact solid collider in group 4 (hidden visually, active for physics & depth).
                g.set("group", "4")
                continue
            if gn.startswith("w_"):
                pos = [float(v) for v in (g.get("pos") or "0 0 0").split()]
                sz = [float(v) for v in (g.get("size") or "0 0 0").split()]
                ET.SubElement(
                    wb, "geom", name=f"trim_{gn}", type="box",
                    pos=f"{pos[0]:.3f} {pos[1]:.3f} 0.045",
                    size=f"{sz[0] + 0.008:.3f} {sz[1] + 0.008:.3f} 0.045",
                    material="mat_trim", contype="0", conaffinity="0",
                )
        door_b = wb.find("body[@name='door_1']")
        if door_b is not None:
            ET.SubElement(
                door_b, "geom", name="door_handle_f", type="sphere",
                pos="-0.055 -0.96 0.56", size="0.032", material="mat_brass", contype="0", conaffinity="0",
            )
            ET.SubElement(
                door_b, "geom", name="door_handle_b", type="sphere",
                pos="0.055 -0.96 0.56", size="0.032", material="mat_brass", contype="0", conaffinity="0",
            )

        # Architectural zone flooring slabs (non-colliding thin overlays at z=0.002 m).
        if scenario == "I7_MultiStage":
            ET.SubElement(wb, "geom", name="slab_z1", type="box", pos="0.40 0.0 0.002", size="1.60 2.20 0.002", material="mat_z_terrazzo", group="2", contype="0", conaffinity="0")
            ET.SubElement(wb, "geom", name="slab_z2", type="box", pos="3.60 0.0 0.002", size="1.60 2.20 0.002", material="mat_z_oak", group="2", contype="0", conaffinity="0")
            ET.SubElement(wb, "geom", name="slab_z3", type="box", pos="7.00 0.0 0.002", size="1.80 2.20 0.002", material="mat_z_conc", group="2", contype="0", conaffinity="0")
        elif scenario == "I1_RequiredDoor":
            ET.SubElement(wb, "geom", name="slab_w", type="box", pos="0.05 0.15 0.002", size="2.15 2.15 0.002", material="mat_z_terrazzo", group="2", contype="0", conaffinity="0")
            ET.SubElement(wb, "geom", name="slab_e", type="box", pos="4.30 0.15 0.002", size="2.10 2.15 0.002", material="mat_z_oak", group="2", contype="0", conaffinity="0")
        elif scenario == "I5_ChairHidden":
            ET.SubElement(wb, "geom", name="slab_lounge", type="box", pos="1.80 0.12 0.002", size="3.60 2.15 0.002", material="mat_z_oak", group="2", contype="0", conaffinity="0")

        # Dress every furniture pose + decorative wall props with real Poly Haven CC0 meshes.
        reg_m: set[str] = set()
        reg_mat: set[str] = set()
        for name, mid, cx, cy, _hx, _hy, _h, yaw_d, _mat, sc in room_furn_list(scenario, params):
            use_mid = "potted_plant_01" if mid == "pachira_aquatica_01" else mid
            use_sc = 0.65 if mid == "pachira_aquatica_01" else sc
            register_cc0_model(asset, wb, CC0_MANIFEST, use_mid, cx, cy, 0.0, yaw_d, use_sc, f"vis_{name}", reg_m, reg_mat)
        if scenario in ("I7_MultiStage", "I1_RequiredDoor"):
            dx = 2.00 if scenario == "I7_MultiStage" else 2.20
            # Vertical walnut jamb casings tying the doorway lintel cleanly to the floor.
            ET.SubElement(wb, "geom", name="door_jamb_l", type="box", pos=f"{dx:.3f} 0.72 0.60", size="0.095 0.045 0.60", material="furn_walnut", contype="0", conaffinity="0")
            ET.SubElement(wb, "geom", name="door_jamb_r", type="box", pos=f"{dx:.3f} -0.60 0.60", size="0.095 0.045 0.60", material="furn_walnut", contype="0", conaffinity="0")
            register_cc0_model(asset, wb, CC0_MANIFEST, "hanging_picture_frame_01", 0.35, 2.13, 0.88, 90.0, 0.72, "vis_pic_n", reg_m, reg_mat)
            register_cc0_model(asset, wb, CC0_MANIFEST, "wall_clock", 3.55 if scenario == "I7_MultiStage" else 4.25, 2.16, 0.96, 180.0, 1.0, "vis_clk_n", reg_m, reg_mat)
        # Dress interactive obstacles with realistic CC0 industrial/household meshes.
        lbox = wb.find("body[@name='light_box']")
        if lbox is not None:
            for g in lbox.findall("geom"):
                g.set("group", "4")
            bx_p = [float(v) for v in (lbox.get("pos") or "0 0 0").split()]
            register_cc0_model(asset, lbox, CC0_MANIFEST, "cardboard_box_01", 0.0, 0.0, -bx_p[2], 0.0, 0.96, "vis_lbox", reg_m, reg_mat)
        hcrate = wb.find("body[@name='heavy_crate']")
        if hcrate is not None:
            for g in hcrate.findall("geom"):
                g.set("group", "4")
            hc_p = [float(v) for v in (hcrate.get("pos") or "0 0 0").split()]
            # Two steel tool chests side-by-side match the 0.56 x 1.10 x 0.72 m heavy barricade footprint.
            register_cc0_model(asset, hcrate, CC0_MANIFEST, "metal_tool_chest", 0.0, -0.27, -hc_p[2], 90.0, 1.06, "vis_hc_a", reg_m, reg_mat)
            register_cc0_model(asset, hcrate, CC0_MANIFEST, "metal_tool_chest", 0.0, 0.27, -hc_p[2], 90.0, 1.06, "vis_hc_b", reg_m, reg_mat)
        hblk = wb.find("body[@name='hidden_block']")
        if hblk is not None:
            for g in hblk.findall("geom"):
                g.set("group", "4")
            hb_p = [float(v) for v in (hblk.get("pos") or "0 0 0").split()]
            register_cc0_model(asset, hblk, CC0_MANIFEST, "metal_tool_chest", 0.0, -0.22, -hb_p[2], 90.0, 0.96, "vis_hb_a", reg_m, reg_mat)
            register_cc0_model(asset, hblk, CC0_MANIFEST, "metal_tool_chest", 0.0, 0.22, -hb_p[2], 90.0, 0.96, "vis_hb_b", reg_m, reg_mat)
        mch = wb.find("body[@name='mid_chair']")
        if mch is not None:
            for g in mch.findall("geom"):
                g.set("group", "4")
            register_cc0_model(asset, mch, CC0_MANIFEST, "dining_chair_02", 0.0, 0.0, 0.0, 90.0, 0.96, "vis_chair", reg_m, reg_mat)

    out_xml = xml_path.with_name(xml_path.stem + "_studio.xml")
    ET.indent(root, space="  ")
    out_xml.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return out_xml


def _cam_matrix_from_scene(ren: mujoco.Renderer, lookat: tuple[float, float, float], dist: float, az: float, el: float) -> np.ndarray:
    """Read exact OpenCV-basis cam_to_world matrix (+X right, +Y down, +Z fwd) from active MuJoCo scene."""
    if hasattr(ren.scene, "camera") and len(ren.scene.camera) > 0:
        gl = ren.scene.camera[0]
        gfwd = np.asarray(gl.forward, dtype=np.float64)
        gup = np.asarray(gl.up, dtype=np.float64)
        if np.linalg.norm(gfwd) > 1e-6:
            gfwd /= float(np.linalg.norm(gfwd))
            gright = np.cross(gfwd, gup)
            if np.linalg.norm(gright) > 1e-6:
                gright /= float(np.linalg.norm(gright))
                gdown = np.cross(gfwd, gright)
                gdown /= max(1e-8, float(np.linalg.norm(gdown)))
                T = np.eye(4, dtype=np.float64)
                T[:3, :3] = np.stack([gright, gdown, gfwd], axis=1)
                T[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
                return T
    az_r, el_r = math.radians(az), math.radians(el)
    lk = np.array(lookat, dtype=np.float64)
    offset = np.array([math.cos(el_r) * math.cos(az_r), math.cos(el_r) * math.sin(az_r), -math.sin(el_r)]) * dist
    eye = lk - offset
    fwd = lk - eye
    fwd /= max(1e-8, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    right /= max(1e-8, float(np.linalg.norm(right)))
    down = np.cross(fwd, right)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.stack([right, down, fwd], axis=1)
    T[:3, 3] = eye
    return T


def _render_ext(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    opt: mujoco.MjvOption,
    lookat: tuple[float, float, float],
    dist: float,
    az: float,
    el: float,
    out_png: Path,
    *,
    w: int = QUAL_W,
    h: int = QUAL_H,
) -> dict[str, Any]:
    ren = mujoco.Renderer(model, width=w, height=h)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = np.array(lookat, dtype=np.float64)
        cam.distance = dist
        cam.azimuth = az
        cam.elevation = el
        ren.disable_depth_rendering()
        opt_vis = mujoco.MjvOption()
        opt_vis.geomgroup[:] = opt.geomgroup[:]
        opt_vis.geomgroup[2] = 1
        opt_vis.geomgroup[4] = 0
        ren.update_scene(data, camera=cam, scene_option=opt_vis)
        rgb = ren.render()
        cam_t = _cam_matrix_from_scene(ren, lookat, dist, az, el)
        k_ext = _k_from_fovy(float(model.vis.global_.fovy), w, h)
        out_png.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_png), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        return {
            "width": w,
            "height": h,
            "fovy_deg": round(float(model.vis.global_.fovy), 2),
            "K": [[round(float(v), 4) for v in row] for row in k_ext],
            "cam_to_world": [[round(float(v), 6) for v in row] for row in cam_t],
            "lookat": list(lookat),
            "distance": dist,
            "azimuth": az,
            "elevation": el,
        }
    finally:
        ren.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Render studio-lit MuJoCo 4.1 qualitative images + projection JSON")
    parser.add_argument("--out-dir", type=str, required=True)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    tex_dir = REPO_ROOT / "build" / "studio_textures"
    tex_paths = _load_tex_helper(tex_dir)
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])

    meta: dict[str, Any] = {"renders": {}}

    with tempfile.TemporaryDirectory(prefix="studio_qual_") as td:
        tmp = Path(td)

        # 1. Hero I7_MultiStage isometric overview (robot poised in Room 1 looking at ajar door, box, crate)
        p7 = _sample_params("I7_MultiStage", 0)
        x7 = _upgrade_studio_xml(_build_scenario_xml("I7_MultiStage", p7, tmp, tag="_hero"), tex_paths, "I7_MultiStage", p7)
        e7, opt7, _ = _boot(x7, (0.35, 0.0), 0.0, policy_path)
        opt7.geomgroup[2] = 1
        opt7.geomgroup[4] = 0
        m7, d7 = e7._model, e7._data
        assert m7 is not None and d7 is not None
        jid7 = mujoco.mj_name2id(m7, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
        d7.qpos[m7.jnt_qposadr[jid7]] = math.radians(p7["door_deg"])
        mujoco.mj_forward(m7, d7)
        for _ in range(25):
            e7.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        st7 = e7.get_robot_state()
        rx7, ry7, rz7 = float(st7.position[0]), float(st7.position[1]), float(st7.position[2])
        hero_cam = _render_ext(m7, d7, opt7, (3.35, -0.05, 0.30), 7.3, 120.0, -31.0, out_dir / "hero_i7.png")
        meta["renders"]["hero_i7"] = {
            "cam": hero_cam,
            "robot_xyz": [round(rx7, 4), round(ry7, 4), round(rz7, 4)],
            "door_xyz": [2.00, 0.12, 0.56],
            "box_xyz": [4.25, float(p7["box_y_jit"]), 0.34],
            "crate_xyz": [5.85, 0.00, 0.72],
            "goal_xyz": [7.20, float(p7["goal_y"]), 0.05],
            "push_path_xyz": [[rx7, ry7, 0.025], [1.95, 0.05, 0.025], [3.35, 0.0, 0.025]],
            "box_bypass_xyz": [[3.35, 0.0, 0.025], [3.75, 0.35, 0.025], [3.85, 1.32, 0.025], [4.95, 1.32, 0.025], [5.10, 0.0, 0.025]],
            "crate_bypass_xyz": [[5.10, 0.0, 0.025], [5.00, -1.48, 0.025], [6.55, -1.48, 0.025], [7.20, float(p7["goal_y"]), 0.025]],
            "crate_abort_xyz": [[5.10, 0.0, 0.025], [5.52, 0.0, 0.025]],
        }

        # 2. Studio I7 mid-mission shot (robot inside Room 2 approaching light box & red crate)
        for _ in range(int(7.2 / float(e7._control_dt))):
            st = e7.get_robot_state()
            rx, ry = float(st.position[0]), float(st.position[1])
            yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
            if rx >= 2.75:
                break
            e7.step(_steer_toward(3.55, -0.05, rx, ry, yaw, max_vx=0.48))
        st_m = e7.get_robot_state()
        rxm, rym, rzm = float(st_m.position[0]), float(st_m.position[1]), float(st_m.position[2])
        yawm = _yaw_from_quat(*[float(v) for v in st_m.orientation])
        ob7_ren = mujoco.Renderer(m7, width=OB_W, height=OB_H)
        try:
            ob7_bgr, _, ob7_ct = _render_ob(ob7_ren, d7, rxm, rym, rzm, yawm, opt7, pitch_deg=-6.0, want_rgb=True)
            if ob7_bgr is not None:
                cv2.imwrite(str(out_dir / "onboard_i7.png"), ob7_bgr)
        finally:
            ob7_ren.close()
        i7_cam = _render_ext(m7, d7, opt7, (3.85, 0.0, 0.35), 6.2, 114.0, -32.0, out_dir / "studio_i7.png")
        meta["renders"]["studio_i7"] = {
            "cam": i7_cam,
            "robot_xyz": [round(rxm, 4), round(rym, 4), round(rzm, 4)],
            "box_xyz": [4.25, float(p7["box_y_jit"]), 0.34],
            "crate_xyz": [5.85, 0.00, 0.72],
            "goal_xyz": [7.20, float(p7["goal_y"]), 0.05],
            "box_bypass_xyz": [[rxm, rym, 0.025], [3.75, 0.35, 0.025], [3.85, 1.32, 0.025], [4.95, 1.32, 0.025], [5.10, 0.0, 0.025]],
            "crate_bypass_xyz": [[5.10, 0.0, 0.025], [5.00, -1.48, 0.025], [6.55, -1.48, 0.025], [7.20, float(p7["goal_y"]), 0.025]],
            "onboard_cam": ob7_ct.tolist(),
        }

        # 3. Studio I1_RequiredDoor pushing ajar door
        p1 = _sample_params("I1_RequiredDoor", 0)
        x1 = _upgrade_studio_xml(_build_scenario_xml("I1_RequiredDoor", p1, tmp, tag="_st1"), tex_paths, "I1_RequiredDoor", p1)
        e1, opt1, _ = _boot(x1, (0.0, p1["init_y"]), p1["init_yaw"], policy_path)
        opt1.geomgroup[2] = 1
        opt1.geomgroup[4] = 0
        m1, d1 = e1._model, e1._data
        assert m1 is not None and d1 is not None
        jid1 = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
        d1.qpos[m1.jnt_qposadr[jid1]] = math.radians(p1["door_deg"])
        mujoco.mj_forward(m1, d1)
        for _ in range(18):
            e1.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        for _ in range(int(5.0 / float(e1._control_dt))):
            st = e1.get_robot_state()
            rx, ry = float(st.position[0]), float(st.position[1])
            yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
            if rx >= 1.48:
                break
            e1.step(_steer_toward(3.75, -0.05, rx, ry, yaw, max_vx=0.48))
        st1 = e1.get_robot_state()
        rx1, ry1, rz1 = float(st1.position[0]), float(st1.position[1]), float(st1.position[2])
        yaw1 = _yaw_from_quat(*[float(v) for v in st1.orientation])
        ob1_ren = mujoco.Renderer(m1, width=OB_W, height=OB_H)
        try:
            ob1_bgr, _, ob1_ct = _render_ob(ob1_ren, d1, rx1, ry1, rz1, yaw1, opt1, pitch_deg=-5.0, want_rgb=True)
            if ob1_bgr is not None:
                cv2.imwrite(str(out_dir / "onboard_i1.png"), ob1_bgr)
        finally:
            ob1_ren.close()
        i1_cam = _render_ext(m1, d1, opt1, (1.80, 0.08, 0.42), 4.65, 134.0, -35.0, out_dir / "studio_i1.png")
        meta["renders"]["studio_i1"] = {
            "cam": i1_cam,
            "robot_xyz": [round(rx1, 4), round(ry1, 4), round(rz1, 4)],
            "door_xyz": [2.20, 0.12, 0.56],
            "goal_xyz": [3.40, 0.05 + float(p1["goal_y"]), 0.025],
            "push_path_xyz": [[rx1, ry1, 0.025], [2.20, 0.05, 0.025], [3.40, 0.05, 0.025]],
            "onboard_cam": ob1_ct.tolist(),
        }

        # 4. Studio I5_ChairHidden zero-prior 4-state candidates + raw depth & exact polylines
        p5 = _sample_params("I5_ChairHidden", 0)
        x5 = _upgrade_studio_xml(_build_scenario_xml("I5_ChairHidden", p5, tmp, tag="_st5"), tex_paths, "I5_ChairHidden", p5)
        e5, opt5, k5 = _boot(x5, (0.0, p5["init_y"]), p5["init_yaw"], policy_path)
        opt5.geomgroup[2] = 1
        opt5.geomgroup[4] = 0
        m5, d5 = e5._model, e5._data
        assert m5 is not None and d5 is not None
        for _ in range(18):
            e5.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
        st5 = e5.get_robot_state()
        rx5, ry5, rz5 = float(st5.position[0]), float(st5.position[1]), float(st5.position[2])
        yaw5 = _yaw_from_quat(*[float(v) for v in st5.orientation])
        goal5 = (3.20, 0.10 + float(p5["goal_y"]))
        ob5_ren = mujoco.Renderer(m5, width=OB_W, height=OB_H)
        try:
            ob5_bgr, d5_img, ct5 = _render_ob(ob5_ren, d5, rx5, ry5, rz5, yaw5, opt5, pitch_deg=-8.0, want_rgb=True)
            if ob5_bgr is not None:
                cv2.imwrite(str(out_dir / "onboard_i5.png"), ob5_bgr)
            np.save(out_dir / "studio_i5_depth.npy", d5_img)
        finally:
            ob5_ren.close()
        cands5 = extract_navigable_trajectories(
            d5_img, k5, ct5, robot_xy=(rx5, ry5), robot_yaw=yaw5, robot_z=rz5,
            curvatures=(-0.48, -0.22, 0.0, 0.22, 0.48),
            s_curves=((-0.55, 0.55), (0.55, -0.55)),
            goal_xy=goal5, max_range_m=3.0, include_blocked=True,
        )
        (out_dir / "studio_i5_cands.json").write_text(json.dumps({
            "K": k5.tolist(),
            "cam_to_world": ct5.tolist(),
            "width": OB_W,
            "height": OB_H,
            "goal_xy": list(goal5),
            "candidates": cands5,
        }, indent=2), encoding="utf-8")
        i5_cam = _render_ext(m5, d5, opt5, (1.58, 0.08, 0.38), 4.40, 108.0, -28.0, out_dir / "studio_i5.png")
        meta["renders"]["studio_i5"] = {
            "cam": i5_cam,
            "robot_xyz": [round(rx5, 4), round(ry5, 4), round(rz5, 4)],
            "chair_xyz": [1.60, float(p5["chair_y"]), 0.44],
            "hidden_xyz": [2.45, float(p5["chair_y"]), 0.32],
            "goal_xyz": [goal5[0], goal5[1], 0.025],
            "onboard_K": k5.tolist(),
            "onboard_cam": ct5.tolist(),
        }

    (out_dir / "studio_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"[studio] rendered hero_i7, studio_i1, studio_i5, studio_i7 + onboard insets -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
