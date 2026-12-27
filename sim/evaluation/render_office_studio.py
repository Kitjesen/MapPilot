#!/usr/bin/env python3
"""Render photorealistic 3,000 m2 office_floor_3000m2 frames and 3D projection metadata.

Directly renders the real 12-room CC0/PBR MuJoCo 4.1 office building overlays (zero baked
OpenCV text, zero shoebox rooms). Exports exact OpenCV-basis cam_to_world, K, and real 4-state
Bullpen candidate polylines for vector overlays inside `generate_figures.py`.
"""

from __future__ import annotations

import argparse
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
from sim.evaluation.office_interactive_world import (
    OfficeFloorPlanner,
    build_office_scenario_xml,
    office_scenario_meta,
    reset_office_seed,
)
from sim.evaluation.office_nav_full_eval import (
    OB_H,
    OB_W,
    _boot_office,
    _k_from_fovy,
    _render_ob,
    _rpy_from_quat,
    _sample_params,
    _steer_toward,
)

QUAL_W, QUAL_H = 1280, 720


def _cam_mat(ren: mujoco.Renderer, lookat: tuple[float, float, float], dist: float, az: float, el: float) -> np.ndarray:
    if hasattr(ren.scene, "camera") and len(ren.scene.camera) > 0:
        gl = ren.scene.camera[0]
        gf = np.asarray(gl.forward, dtype=np.float64)
        gu = np.asarray(gl.up, dtype=np.float64)
        if np.linalg.norm(gf) > 1e-6:
            gf /= float(np.linalg.norm(gf))
            gr = np.cross(gf, gu)
            if np.linalg.norm(gr) > 1e-6:
                gr /= float(np.linalg.norm(gr))
                gd = np.cross(gf, gr)
                gd /= max(1e-8, float(np.linalg.norm(gd)))
                tf = np.eye(4, dtype=np.float64)
                tf[:3, :3] = np.stack([gr, gd, gf], axis=1)
                tf[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
                return tf
    az_r, el_r = math.radians(az), math.radians(el)
    lk = np.array(lookat, dtype=np.float64)
    eye = lk - np.array([math.cos(el_r) * math.cos(az_r), math.cos(el_r) * math.sin(az_r), -math.sin(el_r)]) * dist
    fwd = (lk - eye) / max(1e-8, float(np.linalg.norm(lk - eye)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    right /= max(1e-8, float(np.linalg.norm(right)))
    down = np.cross(fwd, right)
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = np.stack([right, down, fwd], axis=1)
    tf[:3, 3] = eye
    return tf


def _strip_ceil_for_cutaway(xml_path: Path) -> Path:
    """Create a cutaway copy hiding suspended ceiling/lighting geoms (ceil_*) for overhead shots."""
    tree = ET.parse(xml_path)
    root = tree.getroot()
    wb = root.find("worldbody")
    assert wb is not None
    for g in list(wb.findall("geom")):
        name = (g.get("name") or "").lower()
        if name.startswith("ceil_") or name == "recep_logo_plaque" or (g.get("material") or "") == "logo_wall_mat":
            g.set("group", "3")
    cut_p = xml_path.with_name(xml_path.stem + "_cut.xml")
    cut_p.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")
    return cut_p


def _render_ext(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    lookat: tuple[float, float, float],
    dist: float,
    az: float,
    el: float,
    out_png: Path,
    *,
    fovy_override: float | None = None,
) -> dict[str, Any]:
    prev_fovy = float(model.vis.global_.fovy)
    if fovy_override is not None:
        model.vis.global_.fovy = fovy_override
    ren = mujoco.Renderer(model, width=QUAL_W, height=QUAL_H)
    try:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = np.array(lookat, dtype=np.float64)
        cam.distance = dist
        cam.azimuth = az
        cam.elevation = el
        opt_v = mujoco.MjvOption()
        opt_v.geomgroup[2] = 1
        opt_v.geomgroup[3] = 0
        opt_v.geomgroup[4] = 0  # Hide proxy boxes; show CC0 meshes only.
        opt_v.geomgroup[5] = 1
        ren.disable_depth_rendering()
        ren.update_scene(data, camera=cam, scene_option=opt_v)
        rgb = ren.render()
        cam_t = _cam_mat(ren, lookat, dist, az, el)
        k_ext = _k_from_fovy(float(model.vis.global_.fovy), QUAL_W, QUAL_H)
        out_png.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_png), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        return {
            "width": QUAL_W,
            "height": QUAL_H,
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
        model.vis.global_.fovy = prev_fovy


def _vis_opt() -> mujoco.MjvOption:
    ov = mujoco.MjvOption()
    ov.geomgroup[2] = 1
    ov.geomgroup[3] = 0
    ov.geomgroup[4] = 0
    ov.geomgroup[5] = 1
    return ov


def main() -> None:
    parser = argparse.ArgumentParser(description="Render photorealistic 3,000 m2 office qualitative frames")
    parser.add_argument("--out-dir", type=str, required=True)
    args = parser.parse_args()
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    planner = OfficeFloorPlanner()
    meta: dict[str, Any] = {"world": "office_floor_3000m2", "renders": {}}

    with tempfile.TemporaryDirectory(prefix="office_studio_") as td:
        tmp = Path(td)

        # 1. Hero O8_GrandOfficeTour architectural cutaway spanning Reception -> Bullpen -> Server Room.
        p8 = _sample_params("O8_GrandOfficeTour", 0)
        m8 = office_scenario_meta("O8_GrandOfficeTour", p8)
        x8 = _strip_ceil_for_cutaway(build_office_scenario_xml("O8_GrandOfficeTour", p8, tmp / "o8_hero.xml"))
        e8, _opt8, _ = _boot_office(x8, m8["init_xy"], m8["init_yaw"], policy_path)
        reset_office_seed("O8_GrandOfficeTour", p8, e8._model, e8._data)
        for _ in range(18):
            e8.step(VelocityCommand(0.0, 0.0, 0.0))
        st8 = e8.get_robot_state()
        rx8, ry8, rz8 = float(st8.position[0]), float(st8.position[1]), float(st8.position[2])
        hero_cam = _render_ext(e8._model, e8._data, (22.0, 26.0, 0.6), 44.0, -56.0, -40.0, out_dir / "hero_office_o8.png", fovy_override=46.0)
        er = m8["extra_rects"]
        w_s1 = planner.plan(m8["init_xy"], m8["stage2_start"], extra_rects=er)
        w_s2 = planner.plan(m8["stage2_start"], m8["stage3_start"], extra_rects=er)
        w_s3d = planner.plan(m8["stage3_start"], (26.0, 34.4), blocked_boxes=[m8["crate_portal"]], extra_rects=er)
        w_s4 = planner.plan((26.0, 34.4), m8["goal_xy"], extra_rects=er)
        def _zpath(pts: list[tuple[float, float]] | None, z_fn: Any = None) -> list[list[float]]:
            return [[round(x, 3), round(y, 3), round(float(z_fn(y) if z_fn else 0.08), 3)] for x, y in (pts or [])]
        meta["renders"]["hero_office_o8"] = {
            "cam": hero_cam,
            "robot_xyz": [round(rx8, 3), round(ry8, 3), round(rz8, 3)],
            "door1_xyz": [16.0, 8.6, 0.65],
            "box_xyz": [26.5, 21.2, 0.36],
            "crate_xyz": [26.5, 28.8, 0.56],
            "door2_xyz": [26.0, 36.5, 0.65],
            "goal_xyz": [m8["goal_xy"][0], m8["goal_xy"][1], 0.22],
            "s1_xyz": _zpath(w_s1[0] if w_s1 else None),
            "s2_xyz": _zpath(w_s2[0] if w_s2 else None),
            "s3_probe_xyz": [[26.5, 25.0, 0.08], [26.5, 28.2, 0.08]],
            "s3_detour_xyz": _zpath(w_s3d[0] if w_s3d else None),
            "s4_xyz": _zpath(w_s4[0] if w_s4 else None, z_fn=lambda y: 0.20 if y >= 39.0 else (0.08 if y <= 37.0 else 0.08 + 0.06 * (y - 37.0))),
        }
        ob8_ren = mujoco.Renderer(e8._model, width=OB_W, height=OB_H)
        try:
            _, _, y8 = _rpy_from_quat(*[float(v) for v in st8.orientation])
            ob8, _, _ = _render_ob(ob8_ren, e8._data, rx8, ry8, rz8, y8, _vis_opt(), pitch_deg=-5.0, want_rgb=True)
            if ob8 is not None:
                cv2.imwrite(str(out_dir / "onboard_o8.png"), ob8)
        finally:
            ob8_ren.close()

        # 2. O1_ServerRoomDoor: quadruped poised before hinged door facing +0.12 m ramp & server racks.
        p1 = _sample_params("O1_ServerRoomDoor", 0)
        m1 = office_scenario_meta("O1_ServerRoomDoor", p1)
        x1 = _strip_ceil_for_cutaway(build_office_scenario_xml("O1_ServerRoomDoor", p1, tmp / "o1_st.xml"))
        e1, _opt1, _ = _boot_office(x1, m1["init_xy"], m1["init_yaw"], policy_path)
        reset_office_seed("O1_ServerRoomDoor", p1, e1._model, e1._data)
        for _ in range(18):
            e1.step(VelocityCommand(0.0, 0.0, 0.0))
        for _ in range(int(2.2 / float(e1._control_dt))):
            st = e1.get_robot_state()
            rx, ry = float(st.position[0]), float(st.position[1])
            _, _, yw = _rpy_from_quat(*[float(v) for v in st.orientation])
            if ry >= 35.15:
                break
            e1.step(_steer_toward(26.0, 38.5, rx, ry, yw, max_vx=0.48))
        st1 = e1.get_robot_state()
        rx1, ry1, rz1 = float(st1.position[0]), float(st1.position[1]), float(st1.position[2])
        _, _, y1 = _rpy_from_quat(*[float(v) for v in st1.orientation])
        ob1_ren = mujoco.Renderer(e1._model, width=OB_W, height=OB_H)
        try:
            ob1, _, _ = _render_ob(ob1_ren, e1._data, rx1, ry1, rz1, y1, _vis_opt(), pitch_deg=-3.0, want_rgb=True)
            if ob1 is not None:
                cv2.imwrite(str(out_dir / "onboard_o1.png"), ob1)
        finally:
            ob1_ren.close()
        c1 = _render_ext(e1._model, e1._data, (26.0, 37.8, 0.55), 8.2, 52.0, -34.0, out_dir / "studio_o1.png", fovy_override=50.0)
        meta["renders"]["studio_o1"] = {
            "cam": c1,
            "door_xyz": [26.0, 36.5, 0.62],
            "goal_xyz": [26.0, 44.0, 0.20],
            "push_path_xyz": [[rx1, ry1, 0.08], [26.0, 37.0, 0.08], [26.0, 39.0, 0.20], [26.0, 44.0, 0.20]],
        }

        # 3. O6_BullpenZeroPrior: real cluttered Engineering Bullpen + 4-state S-curve candidates.
        p6 = _sample_params("O6_BullpenZeroPrior", 0)
        m6 = office_scenario_meta("O6_BullpenZeroPrior", p6)
        x6 = _strip_ceil_for_cutaway(build_office_scenario_xml("O6_BullpenZeroPrior", p6, tmp / "o6_st.xml"))
        e6, opt6, k6 = _boot_office(x6, m6["init_xy"], m6["init_yaw"], policy_path)
        reset_office_seed("O6_BullpenZeroPrior", p6, e6._model, e6._data)
        for _ in range(18):
            e6.step(VelocityCommand(0.0, 0.0, 0.0))
        st6 = e6.get_robot_state()
        rx6, ry6, rz6 = float(st6.position[0]), float(st6.position[1]), float(st6.position[2])
        _, _, y6 = _rpy_from_quat(*[float(v) for v in st6.orientation])
        ob6_ren = mujoco.Renderer(e6._model, width=OB_W, height=OB_H)
        try:
            _ob6, d6_img, ct6 = _render_ob(ob6_ren, e6._data, rx6, ry6, rz6, y6, opt6, pitch_deg=-8.0, want_rgb=True)
            ob6_vis, _, _ = _render_ob(ob6_ren, e6._data, rx6, ry6, rz6, y6, _vis_opt(), pitch_deg=-8.0, want_rgb=True)
            if ob6_vis is not None:
                cv2.imwrite(str(out_dir / "onboard_o6.png"), ob6_vis)
        finally:
            ob6_ren.close()
        cands6 = extract_navigable_trajectories(
            d6_img, k6, ct6, robot_xy=(rx6, ry6), robot_yaw=y6, robot_z=rz6,
            curvatures=(-0.48, -0.22, 0.0, 0.22, 0.48),
            s_curves=((-0.55, 0.55), (0.55, -0.55)),
            goal_xy=m6["goal_xy"], max_range_m=3.0, include_blocked=True,
        )
        (out_dir / "studio_o6_cands.json").write_text(json.dumps({"K": k6.tolist(), "cam_to_world": ct6.tolist(), "width": OB_W, "height": OB_H, "goal_xy": list(m6["goal_xy"]), "candidates": cands6}, indent=2), encoding="utf-8")
        c6 = _render_ext(e6._model, e6._data, (27.6, 25.0, 0.55), 8.8, 128.0, -34.0, out_dir / "studio_o6.png", fovy_override=50.0)
        meta["renders"]["studio_o6"] = {"cam": c6, "chair_xyz": [m6["chair_xy"][0], m6["chair_xy"][1], 0.48], "hidden_xyz": [m6["hid_xy"][0], m6["hid_xy"][1], 0.40], "goal_xyz": [m6["goal_xy"][0], m6["goal_xy"][1], 0.08]}

        # 4. O3_LibraryBarricadeRevisit: Library doorway blocked by steel tool chest + West Ave detour.
        p3 = _sample_params("O3_LibraryBarricadeRevisit", 0)
        m3 = office_scenario_meta("O3_LibraryBarricadeRevisit", p3)
        x3 = _strip_ceil_for_cutaway(build_office_scenario_xml("O3_LibraryBarricadeRevisit", p3, tmp / "o3_st.xml"))
        e3, _opt3, _ = _boot_office(x3, m3["init_xy"], m3["init_yaw"], policy_path)
        reset_office_seed("O3_LibraryBarricadeRevisit", p3, e3._model, e3._data)
        for _ in range(18):
            e3.step(VelocityCommand(0.0, 0.0, 0.0))
        st3 = e3.get_robot_state()
        rx3, ry3, rz3 = float(st3.position[0]), float(st3.position[1]), float(st3.position[2])
        _, _, y3 = _rpy_from_quat(*[float(v) for v in st3.orientation])
        ob3_ren = mujoco.Renderer(e3._model, width=OB_W, height=OB_H)
        try:
            ob3, _, _ = _render_ob(ob3_ren, e3._data, rx3, ry3, rz3, y3, _vis_opt(), pitch_deg=-6.0, want_rgb=True)
            if ob3 is not None:
                cv2.imwrite(str(out_dir / "onboard_o3.png"), ob3)
        finally:
            ob3_ren.close()
        w3d = planner.plan(m3["init_xy"], m3["goal_xy"], blocked_boxes=[m3["portal"]])
        c3 = _render_ext(e3._model, e3._data, (14.2, 38.2, 0.55), 11.5, 48.0, -38.0, out_dir / "studio_o3.png", fovy_override=50.0)
        meta["renders"]["studio_o3"] = {"cam": c3, "crate_xyz": [m3["crate_xy"][0], m3["crate_xy"][1], 0.55], "detour_xyz": _zpath(w3d[0] if w3d else None)}

    (out_dir / "studio_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    print(f"[office_studio] rendered hero_office_o8, studio_o1, studio_o3, studio_o6 + onboard insets -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
