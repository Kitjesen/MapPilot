#!/usr/bin/env python3
"""MuJoCo 4.1 interactive navigation benchmark (MultINav-Agent + INOVG + VLMnav/VTInstructor).

Evaluates 4 scenarios with real ThunderV4 ONNX RL locomotion:
- I1_channel_door_unlock: avoid_only vs selective_interactive on an ajar hinged door + depth verify.
- I2_selective_detour_vs_push: push_always vs selective_interactive when a free detour is cheaper.
- I3_heavy_barricade_abort: low-speed probe stall aborts push, marks immovable + taboo, and detours.
- I4_scurve_bypass_and_container: S-curve & external SCAN path bypass + container reveal cue.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from decision.semantic_navigation.agentic_harness import (
    annotate_scout_frame,
    extract_navigable_trajectories,
)
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine

OUT_W, OUT_H = 640, 360
OB_W, OB_H = 320, 240
OB_FOVY = 54.0
OB_FX = OB_H / (2.0 * math.tan(math.radians(OB_FOVY) / 2.0))
OB_K = np.array(
    [[OB_FX, 0.0, (OB_W - 1) * 0.5], [0.0, OB_FX, (OB_H - 1) * 0.5], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    ]
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def _steer_toward(tx: float, ty: float, rx: float, ry: float, yaw: float, max_vx: float = 0.48) -> VelocityCommand:
    dx, dy = tx - rx, ty - ry
    dist = math.hypot(dx, dy)
    if dist < 0.08:
        return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0)
    err = _wrap(math.atan2(dy, dx) - yaw)
    wz = max(-0.85, min(0.85, 1.45 * err))
    vx = 0.05 if abs(err) > 0.78 else max(0.18, min(max_vx, dist * 0.75)) * max(0.25, math.cos(err))
    return VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)


def _base_scene_root(model_name: str) -> tuple[ET.Element, ET.Element]:
    root = ET.Element("mujoco", model=model_name)
    ET.SubElement(root, "compiler", angle="radian", coordinate="local")
    ET.SubElement(root, "option", timestep="0.002", gravity="0 0 -9.81", integrator="implicitfast")
    ET.SubElement(root, "size", memory="64M")

    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "headlight", diffuse="0.22 0.23 0.25", ambient="0.20 0.22 0.25", specular="0.06 0.06 0.08")
    ET.SubElement(vis, "map", znear="0.02", zfar="40.0")
    ET.SubElement(vis, "global", offwidth="960", offheight="540")

    asset = ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="tex_floor", type="2d", builtin="checker", width="256", height="256", rgb1="0.62 0.64 0.66", rgb2="0.56 0.58 0.61")
    ET.SubElement(asset, "material", name="mat_floor", texture="tex_floor", texrepeat="12 12", reflectance="0.02", specular="0.08", shininess="0.12")
    ET.SubElement(asset, "material", name="wall_hi", rgba="0.80 0.82 0.85 1", specular="0.08")
    ET.SubElement(asset, "material", name="wall_low", rgba="0.68 0.72 0.76 1", specular="0.08")
    ET.SubElement(asset, "material", name="door_teal", rgba="0.18 0.44 0.52 1", specular="0.15")
    ET.SubElement(asset, "material", name="box_card", rgba="0.78 0.60 0.36 1", specular="0.06")
    ET.SubElement(asset, "material", name="crate_heavy", rgba="0.82 0.26 0.16 1", specular="0.10")

    wb = ET.SubElement(root, "worldbody")
    ET.SubElement(wb, "light", pos="2.0 -2.5 5.5", dir="0.0 0.4 -1.0", diffuse="0.55 0.54 0.52", specular="0.12 0.12 0.12", castshadow="true")
    ET.SubElement(wb, "light", pos="2.0 3.0 4.0", dir="0.0 -0.4 -1.0", diffuse="0.26 0.28 0.32", castshadow="false")
    ET.SubElement(wb, "geom", name="floor", type="plane", size="14 14 0.1", material="mat_floor", condim="3", friction="1.0 0.02 0.005")
    return root, wb


def _add_wall(wb: ET.Element, name: str, cx: float, cy: float, sx: float, sy: float, h: float, mat: str = "wall_hi") -> None:
    ET.SubElement(
        wb,
        "geom",
        name=name,
        type="box",
        pos=f"{cx:.3f} {cy:.3f} {h * 0.5:.3f}",
        size=f"{sx:.3f} {sy:.3f} {h * 0.5:.3f}",
        material=mat,
        contype="1",
        conaffinity="1",
    )


def _boot_engine(xml_path: Path, init_xy: tuple[float, float] = (0.0, 0.0)) -> tuple[MuJoCoEngine, mujoco.MjvOption]:
    policy_path = resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"]
    rc = RobotConfig.default_thunder_v4()
    rc.init_position = [float(init_xy[0]), float(init_xy[1]), 0.50]
    rc.policy_path = str(policy_path)
    engine = MuJoCoEngine(robot_config=rc, headless=True, drive_mode="policy")
    engine.load(xml_path=str(xml_path))
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    opt = mujoco.MjvOption()
    # Merged ThunderV4 model stores visual STL meshes in group 5 and collision geoms in group 3.
    opt.geomgroup[3] = 0
    opt.geomgroup[5] = 1
    return engine, opt


def _body_xy(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> np.ndarray:
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    return data.xpos[bid][:2].copy() if bid >= 0 else np.zeros(2)


def _joint_deg(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> float:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    if jid < 0:
        return 0.0
    return math.degrees(abs(float(data.qpos[model.jnt_qposadr[jid]])))


def _cam_transform(eye: np.ndarray, lookat: np.ndarray) -> np.ndarray:
    fwd = lookat - eye
    fwd /= max(1e-8, float(np.linalg.norm(fwd)))
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    if float(np.linalg.norm(right)) < 1e-6:
        right = np.array([0.0, -1.0, 0.0])
    right /= max(1e-8, float(np.linalg.norm(right)))
    down = np.cross(fwd, right)
    down /= max(1e-8, float(np.linalg.norm(down)))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.stack([right, down, fwd], axis=1)
    T[:3, 3] = eye
    return T


def _render_onboard(
    ren: mujoco.Renderer,
    data: mujoco.MjData,
    rx: float,
    ry: float,
    rz: float,
    yaw: float,
    opt: mujoco.MjvOption,
    *,
    pitch_deg: float = -12.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    eye = np.array([rx + 0.48 * math.cos(yaw), ry + 0.48 * math.sin(yaw), rz + 0.16], dtype=np.float64)
    el = math.radians(pitch_deg)
    fwd = np.array([math.cos(el) * math.cos(yaw), math.cos(el) * math.sin(yaw), math.sin(el)], dtype=np.float64)
    dist = 2.6
    lookat = eye + fwd * dist
    cam.lookat[:] = lookat
    cam.distance = dist
    cam.azimuth = math.degrees(yaw)
    cam.elevation = pitch_deg

    ren.disable_depth_rendering()
    ren.update_scene(data, camera=cam, scene_option=opt)
    bgr = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)

    ren.enable_depth_rendering()
    ren.update_scene(data, camera=cam, scene_option=opt)
    depth = ren.render().astype(np.float32)
    ren.disable_depth_rendering()
    cam_t = _cam_transform(eye, lookat)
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
                cam_t = np.eye(4, dtype=np.float64)
                cam_t[:3, :3] = np.stack([gright, gdown, gfwd], axis=1)
                cam_t[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
    return bgr, depth, cam_t


def _render_tile(
    ren: mujoco.Renderer,
    data: mujoco.MjData,
    opt: mujoco.MjvOption,
    lookat: tuple[float, float, float],
    dist: float,
    title: str,
    subtitle: str,
    onboard_bgr: np.ndarray | None = None,
) -> np.ndarray:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = np.array(lookat, dtype=np.float64)
    cam.distance = dist
    cam.azimuth = 102.0
    cam.elevation = -31.0
    ren.disable_depth_rendering()
    ren.update_scene(data, camera=cam, scene_option=opt)
    frame = cv2.cvtColor(ren.render(), cv2.COLOR_RGB2BGR)
    if onboard_bgr is not None:
        inset = cv2.resize(onboard_bgr, (240, 180), interpolation=cv2.INTER_AREA)
        frame[12:192, OUT_W - 252 : OUT_W - 12] = inset
        cv2.rectangle(frame, (OUT_W - 252, 12), (OUT_W - 12, 192), (240, 245, 250), 2)

    pil = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil, "RGBA")
    draw.rounded_rectangle([12, 12, 368, 72], radius=8, fill=(20, 24, 30, 200))
    draw.text((22, 18), title, font=_load_font(16, bold=True), fill=(248, 250, 252, 255))
    draw.text((22, 44), subtitle, font=_load_font(13, bold=False), fill=(204, 214, 224, 255))
    return cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)


def _run_i1_door(tmp_dir: Path, save_tile: bool) -> tuple[dict[str, Any], np.ndarray | None]:
    root, wb = _base_scene_root("bench_i1_door")
    _add_wall(wb, "w_north", 2.0, 2.30, 4.2, 0.08, 1.35)
    _add_wall(wb, "w_south", 2.0, -2.00, 4.2, 0.08, 0.45, mat="wall_low")
    _add_wall(wb, "w_west_bg", -2.1, 0.15, 0.08, 2.25, 1.35)
    _add_wall(wb, "w_jamb_s", 2.2, -1.35, 0.08, 0.65, 1.05, mat="wall_low")
    _add_wall(wb, "w_jamb_n", 2.2, 1.60, 0.08, 0.65, 1.25)

    door = ET.SubElement(wb, "body", name="door_1", pos="2.20 0.70 0.0")
    ET.SubElement(door, "joint", name="door_hinge", type="hinge", axis="0 0 1", range="-0.15 1.65", damping="0.65", frictionloss="0.03")
    ET.SubElement(door, "geom", name="door_leaf", type="box", pos="0.0 -0.58 0.56", size="0.03 0.54 0.54", mass="0.75", material="door_teal", friction="0.45 0.02 0.01")
    xml_path = tmp_dir / "i1_door.xml"
    ET.indent(root, space="  ")
    xml_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")

    # Baseline avoid_only treats closed portal edge as infinite cost.
    avoid_mem = OnlineSceneMemory()
    avoid_mem.interactions.upsert_node("door_1", "door", "channel", (2.2, 0.12), state="immovable", radius_m=0.80)
    avoid_cost = avoid_mem.interactions.edge_cost_penalty((0.0, 0.0), (3.8, 0.05))
    avoid_ok = math.isfinite(avoid_cost)

    engine, opt = _boot_engine(xml_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
    data.qpos[model.jnt_qposadr[jid]] = 0.20
    mujoco.mj_forward(model, data)
    for _ in range(25):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))

    mem = OnlineSceneMemory()
    mem.interactions.upsert_node("door_1", "door", "channel", (2.2, 0.12), state="ajar", radius_m=0.80)
    router = NarrationRouter()
    action = mem.interactions.select_action((0.0, 0.0), (3.8, 0.05))
    cue = router.on_trajectory_cue(action.to_dict(), (0.0, 0.0), 0.0) if action is not None else None

    dt = float(engine._control_dt)
    fallen = False
    max_door = 0.0
    reached = False
    ob_ren = mujoco.Renderer(model, width=OB_W, height=OB_H)
    st_ren = mujoco.Renderer(model, width=OUT_W, height=OUT_H) if save_tile else None
    tile = None
    onboard_snap = None
    for _ in range(int(12.0 / dt)):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.24:
            fallen = True
            break
        door_deg = _joint_deg(model, data, "door_hinge")
        max_door = max(max_door, door_deg)
        if save_tile and tile is None and door_deg > 35.0 and rx > 2.0:
            onboard_snap, _, _ = _render_onboard(ob_ren, data, rx, ry, rz, yaw, opt)
            tile = _render_tile(
                st_ren,
                data,
                opt,
                (2.2, 0.15, 0.45),
                4.8,
                "I1 · 通道推门与深度核验",
                f"门开 {door_deg:.0f}° · 绕不通时轻推解锁",
                onboard_snap,
            )
        if rx >= 3.45:
            reached = True
            break
        engine.step(_steer_toward(3.75, 0.05, rx, ry, yaw, max_vx=0.45))

    # Turn around past doorway and verify open portal clearance via live depth probes.
    verify = {"verified": False, "state": "ajar", "clearance_m": 0.0}
    if reached and not fallen:
        for _ in range(int(6.0 / dt)):
            st = engine.get_robot_state()
            rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
            if rz < 0.24:
                fallen = True
                break
            err = _wrap(math.pi - yaw)
            if abs(err) < 0.18:
                _, depth, cam_t = _render_onboard(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-4.0)
                verify = mem.interactions.verify_portal_clear("door_1", depth, OB_K, cam_t, robot_z=rz, ts=12.0)
                break
            engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=max(-0.85, min(0.85, 1.8 * err))))

    if save_tile and tile is None and st_ren is not None:
        tile = _render_tile(st_ren, data, opt, (2.2, 0.15, 0.45), 4.8, "I1 · 通道推门与深度核验", f"门开 {max_door:.0f}° · 核验 {verify['state']}", onboard_snap)
    passed = (
        (not avoid_ok)
        and action is not None
        and action.kind == "UNLOCK_ROUTE"
        and reached
        and max_door >= 65.0
        and bool(verify["verified"])
        and verify["state"] == "open"
        and (not fallen)
    )
    return (
        {
            "name": "I1_channel_door_unlock",
            "before": {"avoid_only_success": avoid_ok},
            "after": {
                "action": action.kind if action else "",
                "max_door_deg": round(max_door, 1),
                "reached": reached,
                "portal_verify": verify,
                "cue": cue.text if cue else "",
                "robot_fallen": fallen,
            },
            "passed": bool(passed),
        },
        tile,
    )


def _run_i2_selective(tmp_dir: Path, save_tile: bool) -> tuple[dict[str, Any], np.ndarray | None]:
    root, wb = _base_scene_root("bench_i2_selective")
    _add_wall(wb, "w_north", 1.8, 1.85, 3.6, 0.08, 1.30)
    _add_wall(wb, "w_south", 1.8, -2.35, 3.6, 0.08, 0.42, mat="wall_low")
    box = ET.SubElement(wb, "body", name="light_box", pos="1.65 0.00 0.16")
    ET.SubElement(box, "freejoint", name="light_box_root")
    ET.SubElement(box, "geom", name="light_box_geom", type="box", size="0.22 0.22 0.16", mass="0.65", material="box_card", friction="0.38 0.02 0.01")
    xml_path = tmp_dir / "i2_selective.xml"
    ET.indent(root, space="  ")
    xml_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")

    # Selective mode first on untouched box.
    engine, opt = _boot_engine(xml_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    for _ in range(20):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    init_box = _body_xy(model, data, "light_box")

    mem = OnlineSceneMemory()
    mem.interactions.upsert_node("box_1", "box", "movable_clutter", (1.65, 0.0), radius_m=0.55, state="blocked", interaction_cost_m=4.5)
    act_sel = mem.interactions.select_action((0.0, 0.0), (3.4, 0.0), free_path_m=4.8, interact_path_m=3.4)
    dt = float(engine._control_dt)
    fallen = False
    sel_max_disp = 0.0
    sel_reached = False
    st_ren = mujoco.Renderer(model, width=OUT_W, height=OUT_H) if save_tile else None
    tile = None
    waypoints = [(1.20, -1.25), (2.35, -1.25), (3.35, 0.0)]
    wp_i = 0
    for _ in range(int(16.0 / dt)):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.24:
            fallen = True
            break
        sel_max_disp = max(sel_max_disp, float(np.linalg.norm(_body_xy(model, data, "light_box") - init_box)))
        tx, ty = waypoints[wp_i]
        if math.hypot(rx - tx, ry - ty) < 0.35:
            wp_i += 1
            if wp_i >= len(waypoints):
                sel_reached = True
                break
            tx, ty = waypoints[wp_i]
        if save_tile and tile is None and rx > 1.75:
            tile = _render_tile(
                st_ren,
                data,
                opt,
                (1.75, -0.45, 0.35),
                4.9,
                "I2 · 选择性绕行 vs 盲推",
                f"箱位移 {sel_max_disp:.3f} m · 绕路更省直接避开",
            )
        engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.48))

    # Baseline push_always drives straight through the movable box.
    base_eng, _ = _boot_engine(xml_path)
    bm, bd = base_eng._model, base_eng._data
    assert bm is not None and bd is not None
    for _ in range(20):
        base_eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    init_b = _body_xy(bm, bd, "light_box")
    push_disp = 0.0
    for _ in range(int(6.5 / dt)):
        st = base_eng.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.24:
            break
        push_disp = max(push_disp, float(np.linalg.norm(_body_xy(bm, bd, "light_box") - init_b)))
        if rx >= 2.25:
            break
        base_eng.step(_steer_toward(2.6, 0.0, rx, ry, yaw, max_vx=0.44))

    passed = (
        push_disp >= 0.05
        and act_sel is not None
        and act_sel.kind == "DETOUR_FREE"
        and sel_reached
        and sel_max_disp < 0.02
        and (not fallen)
    )
    return (
        {
            "name": "I2_selective_detour_vs_push",
            "before": {"push_always_box_disp_m": round(push_disp, 3), "unnecessary_interactions": 1},
            "after": {
                "action": act_sel.kind if act_sel else "",
                "selective_box_disp_m": round(sel_max_disp, 3),
                "unnecessary_interactions": 0,
                "reached": sel_reached,
                "robot_fallen": fallen,
            },
            "passed": bool(passed),
        },
        tile,
    )


def _run_i3_abort(tmp_dir: Path, save_tile: bool) -> tuple[dict[str, Any], np.ndarray | None]:
    root, wb = _base_scene_root("bench_i3_abort")
    _add_wall(wb, "w_north", 1.6, 2.20, 3.6, 0.08, 1.30)
    _add_wall(wb, "w_south", 1.6, -1.60, 3.6, 0.08, 0.42, mat="wall_low")
    crate = ET.SubElement(wb, "body", name="heavy_crate", pos="1.15 0.00 0.36")
    ET.SubElement(crate, "freejoint", name="heavy_crate_root")
    ET.SubElement(crate, "geom", name="heavy_crate_geom", type="box", size="0.28 0.55 0.36", mass="24.0", material="crate_heavy", friction="1.0 0.05 0.02")
    ET.SubElement(crate, "geom", name="heavy_stripe", type="box", pos="-0.282 0 0.08", size="0.005 0.48 0.06", rgba="0.96 0.90 0.22 1", contype="0", conaffinity="0")
    xml_path = tmp_dir / "i3_abort.xml"
    ET.indent(root, space="  ")
    xml_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")

    engine, opt = _boot_engine(xml_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    for _ in range(20):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    init_crate = _body_xy(model, data, "heavy_crate")

    mem = OnlineSceneMemory()
    mem.interactions.upsert_node("barricade_1", "box", "movable_clutter", (1.15, 0.0), radius_m=0.65, state="uncertain")
    router = NarrationRouter()
    dt = float(engine._control_dt)
    fallen = False
    crate_disp = 0.0
    stall_steps = 0
    anchor_x = 0.0

    # Low-speed contact probe (0.25 m/s) aborts once crate refuses to move.
    for i in range(int(4.2 / dt)):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        if rz < 0.24:
            fallen = True
            break
        crate_disp = max(crate_disp, float(np.linalg.norm(_body_xy(model, data, "heavy_crate") - init_crate)))
        if i % 15 == 0:
            if abs(rx - anchor_x) < 0.03 and rx > 0.35:
                stall_steps += 1
            else:
                anchor_x = rx
                stall_steps = 0
            if stall_steps >= 2:
                break
        engine.step(VelocityCommand(linear_x=0.25, linear_y=0.0, angular_z=0.0))

    stalled = crate_disp < 0.03
    node = mem.record_interaction_outcome("barricade_1", displaced_m=crate_disp, stalled=stalled, ts=4.0)
    cue = router.on_trajectory_cue(node.to_dict(), (anchor_x, 0.0), 4.0) if node is not None else None
    taboos = mem.metacognition.active_taboo_zones(now_ts=4.0)
    next_action = mem.interactions.select_action((anchor_x, 0.0), (2.9, 0.20), free_path_m=3.6)

    # Back off briefly then detour cleanly via +Y open lane.
    for _ in range(int(0.8 / dt)):
        engine.step(VelocityCommand(linear_x=-0.26, linear_y=0.0, angular_z=0.0))
    st_ren = mujoco.Renderer(model, width=OUT_W, height=OUT_H) if save_tile else None
    tile = None
    waypoints = [(1.10, 1.25), (2.15, 1.15), (2.85, 0.25)]
    wp_i = 0
    reached = False
    for _ in range(int(16.0 / dt)):
        st = engine.get_robot_state()
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.24:
            fallen = True
            break
        tx, ty = waypoints[wp_i]
        if math.hypot(rx - tx, ry - ty) < 0.38:
            wp_i += 1
            if wp_i >= len(waypoints):
                reached = True
                break
            tx, ty = waypoints[wp_i]
        if save_tile and tile is None and rx > 1.2 and ry > 0.7:
            tile = _render_tile(
                st_ren,
                data,
                opt,
                (1.45, 0.45, 0.40),
                4.9,
                "I3 · 重障失速撤退与禁忌绕行",
                f"箱位移 {crate_disp:.3f} m · 已标不可推并绕开",
            )
        engine.step(_steer_toward(tx, ty, rx, ry, yaw, max_vx=0.48))

    passed = (
        node is not None
        and node.state == "immovable"
        and len(taboos) >= 1
        and next_action is not None
        and next_action.kind == "DETOUR_FREE"
        and reached
        and (not fallen)
    )
    return (
        {
            "name": "I3_heavy_barricade_abort",
            "before": {"probe_crate_disp_m": round(crate_disp, 3), "stalled": stalled},
            "after": {
                "node_state": node.state if node else "",
                "taboo_count": len(taboos),
                "next_action": next_action.kind if next_action else "",
                "cue": cue.text if cue else "",
                "reached": reached,
                "robot_fallen": fallen,
            },
            "passed": bool(passed),
        },
        tile,
    )


def _run_i4_scurve(tmp_dir: Path, save_tile: bool) -> tuple[dict[str, Any], np.ndarray | None]:
    root, wb = _base_scene_root("bench_i4_scurve")
    _add_wall(wb, "w_north", 2.0, 2.35, 4.0, 0.08, 1.35)
    _add_wall(wb, "w_south", 2.0, -2.10, 4.0, 0.08, 0.42, mat="wall_low")
    chair = ET.SubElement(wb, "body", name="mid_chair", pos="1.75 0.00 0.0")
    ET.SubElement(chair, "geom", type="box", pos="0 0 0.44", size="0.22 0.24 0.04", rgba="0.26 0.34 0.44 1")
    ET.SubElement(chair, "geom", type="box", pos="-0.19 0 0.80", size="0.04 0.24 0.32", rgba="0.22 0.29 0.38 1")
    for lx in (-0.17, 0.17):
        for ly in (-0.19, 0.19):
            ET.SubElement(chair, "geom", type="box", pos=f"{lx:.2f} {ly:.2f} 0.21", size="0.025 0.025 0.21", rgba="0.18 0.20 0.22 1")
    xml_path = tmp_dir / "i4_scurve.xml"
    ET.indent(root, space="  ")
    xml_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")

    engine, opt = _boot_engine(xml_path)
    model, data = engine._model, engine._data
    assert model is not None and data is not None
    for _ in range(25):
        engine.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
    st = engine.get_robot_state()
    rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
    yaw = _yaw_from_quat(*[float(v) for v in st.orientation])
    fallen = rz < 0.24

    ob_ren = mujoco.Renderer(model, width=OB_W, height=OB_H)
    bgr, depth, cam_t = _render_onboard(ob_ren, data, rx, ry, rz, yaw, opt, pitch_deg=-13.0)
    occ = np.zeros((30, 30), dtype=np.int8)
    # Mark chair center footprint on local occupancy grid covering x in [-1, 5], y in [-3, 3].
    occ[13:17, 13:15] = 100
    ext_path = [(rx, ry), (0.95, 0.85), (2.25, 0.95), (3.05, 0.95)]
    arcs = extract_navigable_trajectories(
        depth,
        OB_K,
        cam_t,
        robot_xy=(rx, ry),
        robot_yaw=yaw,
        robot_z=rz,
        ground_z=0.02,
        curvatures=(-0.48, 0.0, 0.48),
        s_curves=((-0.55, 0.55), (0.55, -0.55)),
        external_paths=[ext_path],
        occ_grid=occ,
        occ_origin_xy=(-1.0, -3.0),
        occ_res_m=0.20,
    )
    straight = [a for a in arcs if a["shape"] == "arc" and abs(a["curvature"]) < 1e-3]
    scurves = [a for a in arcs if a["shape"] == "s_curve" and not a["blocked_by_obstacle"]]
    externals = [a for a in arcs if a["shape"] == "external" and not a["blocked_by_obstacle"]]

    mem = OnlineSceneMemory()
    mem.interactions.upsert_node("cabinet_1", "cabinet", "container", (3.1, 0.9), state="closed")
    mem.interactions.upsert_node("drawer_1", "drawer", "container", (2.6, -0.8), state="checked_empty")
    c_act = mem.interactions.select_action((rx, ry), (3.1, 0.9), target_label="red mug", exposed_exhausted=True)
    router = NarrationRouter()
    cue = router.on_trajectory_cue(c_act.to_dict(), (rx, ry), 1.0) if c_act is not None else None
    sc_cue = router.on_trajectory_cue(scurves[0], (rx, ry), 25.0) if scurves else None

    tile = None
    if save_tile:
        st_ren = mujoco.Renderer(model, width=OUT_W, height=OUT_H)
        vis_ob = annotate_scout_frame(bgr, arcs, K=OB_K, cam_to_world=cam_t, ground_z=0.02)
        tile = _render_tile(
            st_ren,
            data,
            opt,
            (1.65, 0.15, 0.40),
            4.8,
            "I4 · S弯绕椅 / 外部路径 / 容器提示",
            f"S弯 {len(scurves)} 条 · 外部路径 {len(externals)} 条 · 需开柜协作",
            vis_ob,
        )

    passed = (
        bool(straight and straight[0]["blocked_by_obstacle"])
        and len(scurves) >= 1
        and len(externals) >= 1
        and c_act is not None
        and c_act.kind == "REVEAL_CONTAINER"
        and c_act.node_id == "cabinet_1"
        and c_act.requires_human is True
        and cue is not None
        and "储物柜" in cue.text
        and (not fallen)
    )
    return (
        {
            "name": "I4_scurve_bypass_and_container",
            "before": {"straight_blocked": bool(straight and straight[0]["blocked_by_obstacle"])},
            "after": {
                "clear_scurves": len(scurves),
                "clear_external_paths": len(externals),
                "container_action": c_act.to_dict() if c_act else None,
                "container_cue": cue.text if cue else "",
                "scurve_cue": sc_cue.text if sc_cue else "",
                "robot_fallen": fallen,
            },
            "passed": bool(passed),
        },
        tile,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 4.1 interactive navigation benchmark")
    parser.add_argument("--json", action="store_true", help="Print JSON summary only")
    parser.add_argument("--save-keyframes", type=str, default="", help="Optional 2x2 PNG contact sheet path")
    args = parser.parse_args()

    save_tile = bool(args.save_keyframes)
    tmp_dir = REPO_ROOT / "build" / "interactive_nav_bench_tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)

    results: list[dict[str, Any]] = []
    tiles: list[np.ndarray] = []
    for runner in (_run_i1_door, _run_i2_selective, _run_i3_abort, _run_i4_scurve):
        res, tile = runner(tmp_dir, save_tile)
        results.append(res)
        if tile is not None:
            tiles.append(tile)

    if save_tile and len(tiles) == 4:
        out_png = Path(args.save_keyframes)
        out_png.parent.mkdir(parents=True, exist_ok=True)
        sheet = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
        cv2.imwrite(str(out_png), sheet)

    fallen_count = sum(1 for r in results if r["after"].get("robot_fallen"))
    passed_count = sum(1 for r in results if r["passed"])
    summary = {
        "mujoco_version": mujoco.__version__,
        "total": len(results),
        "passed": passed_count,
        "all_passed": passed_count == len(results),
        "robot_fallen_count": fallen_count,
        "keyframes": str(args.save_keyframes) if save_tile else "",
        "results": results,
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if not summary["all_passed"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
