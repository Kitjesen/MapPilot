"""End-to-end LingTu Real2Sim (Agentic RSR x MuJoCo 4.1.0 Filament PBR) closed-loop pipeline."""

from __future__ import annotations

import argparse
import json
import math
import re
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import imageio
import mujoco
import numpy as np
from PIL import Image

from . import assets_procedural, colliders, evaluator_masked, filament_renderer
from .contracts import (
    AssetBundle,
    BuildingSpec,
    CameraSpec,
    ColliderBundle,
    EvalSummary,
    RenderOptions,
    SceneBlueprint,
    Stage3Report,
    VideoFrameSpec,
)
from .stage1_ingest import ingest_point_cloud, resolve_default_semantickitti_dir
from .world_package_export import export_world_package

_TAG_NAME_RE = re.compile(r"<\s*([a-zA-Z0-9_:-]+)\b[^>]*\bname\s*=\s*\"([^\"]+)\"")


def _dedupe_asset_xml(snippets: list[str]) -> list[str]:
    """Keep the first declaration for each (xml_tag, name) pair to avoid duplicate MuJoCo assets."""
    seen: set[tuple[str, str]] = set()
    out: list[str] = []
    for raw in snippets:
        s = raw.strip()
        if not s:
            continue
        m = _TAG_NAME_RE.search(s)
        if m:
            key = (m.group(1), m.group(2))
            if key in seen:
                continue
            seen.add(key)
        out.append(s)
    return out


def _robot_body_xml(bp: SceneBlueprint, *, show_colliders: bool = False, include_free_probe: bool = False) -> list[str]:
    rx, ry, rz, ryaw = bp.robot
    rq = f"{math.cos(ryaw * 0.5):.5f} 0 0 {math.sin(ryaw * 0.5):.5f}"
    col_mat = 'material="robot_col"' if show_colliders else 'rgba="0 0 0 0"'
    rob_col = (
        f'<geom name="rob_col_f" type="cylinder" pos="0.17 0 0.06" size="0.31 0.24" {col_mat} contype="2" conaffinity="1" group="1"/>'
        f'<geom name="rob_col_r" type="cylinder" pos="-0.17 0 0.06" size="0.31 0.24" {col_mat} contype="2" conaffinity="1" group="1"/>'
    )
    items = [
        f"""
    <body name="quadruped" pos="{rx:.3f} {ry:.3f} {rz + 0.45:.3f}" quat="{rq}">
      <geom name="rob_chassis" type="box" pos="0 0 0" size="0.36 0.17 0.09" material="robot_body" contype="0" conaffinity="0"/>
      <geom name="rob_stripe" type="box" pos="0 0 0.092" size="0.28 0.10 0.01" material="robot_accent" contype="0" conaffinity="0"/>
      <geom name="rob_head" type="box" pos="0.32 0 0.04" size="0.09 0.12 0.06" material="robot_dark" contype="0" conaffinity="0"/>
      <geom name="rob_lidar" type="cylinder" pos="0.22 0 0.15" size="0.06 0.055" material="robot_dark" contype="0" conaffinity="0"/>
      <geom name="rob_leg_fl" type="capsule" fromto="0.26 0.18 -0.04 0.26 0.19 -0.43" size="0.036" material="robot_dark" contype="0" conaffinity="0"/>
      <geom name="rob_leg_fr" type="capsule" fromto="0.26 -0.18 -0.04 0.26 -0.19 -0.43" size="0.036" material="robot_dark" contype="0" conaffinity="0"/>
      <geom name="rob_leg_rl" type="capsule" fromto="-0.26 0.18 -0.04 -0.26 0.19 -0.43" size="0.036" material="robot_dark" contype="0" conaffinity="0"/>
      <geom name="rob_leg_rr" type="capsule" fromto="-0.26 -0.18 -0.04 -0.26 -0.19 -0.43" size="0.036" material="robot_dark" contype="0" conaffinity="0"/>
      {rob_col}
    </body>""".strip()
    ]
    if include_free_probe:
        items.append(
            f"""
    <body name="stage3_road_probe_sled" pos="{rx + 2.0 * math.cos(ryaw):.3f} {ry + 2.0 * math.sin(ryaw):.3f} {rz + 0.18:.3f}" quat="{rq}">
      <freejoint name="probe_free"/>
      <geom name="probe_box" type="box" size="0.34 0.22 0.12" mass="18.0" friction="0.90 0.02 0.01" rgba="0 0 0 0" contype="1" conaffinity="1"/>
    </body>""".strip()
        )
    return items


def compose_scene_xml(
    blueprint: SceneBlueprint,
    asset_bundle: AssetBundle,
    collider_bundle: ColliderBundle | None = None,
    *,
    model_name: str = "lingtu_real2sim_mj41",
    show_visual: bool = True,
    show_colliders: bool = False,
    include_free_probe: bool = False,
    include_robot: bool = True,
    haze_rgba: str = "0.78 0.86 0.94 1",
) -> str:
    """Compile a self-contained MuJoCo 4.1.0 Filament PBR MJCF from AssetBundle + ColliderBundle."""
    x0, x1, y0, y1 = blueprint.bounds
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    extent = max(25.0, 0.55 * math.hypot(x1 - x0, y1 - y0))

    raw_assets: list[str] = []
    # Collider materials precede asset_bundle so overlay/col-only opacities take precedence.
    if collider_bundle is not None:
        raw_assets.extend(collider_bundle.asset_xml)
    raw_assets.extend(asset_bundle.material_xml)
    raw_assets.extend(asset_bundle.mesh_asset_xml)
    for mname, mpath in asset_bundle.mesh_files.items():
        if mpath.exists() and mpath.stat().st_size > 64:
            mesh_tag_name = mname if mname.startswith("m_") else f"m_{mname}"
            raw_assets.append(f'<mesh name="{mesh_tag_name}" file="{mpath.as_posix()}"/>')
    # Fallback matte collider materials if neither arch-assets nor colliders emitted them.
    raw_assets.extend([
        '<material name="col_ground" rgba="0.32 0.54 0.52 1.0" roughness="0.92" metallic="0.0"/>',
        '<material name="col_car" rgba="0.90 0.40 0.18 0.42" roughness="0.88" metallic="0.0"/>',
        '<material name="col_wall" rgba="0.46 0.34 0.80 0.32" roughness="0.92" metallic="0.0"/>',
        '<material name="col_cyl" rgba="0.94 0.74 0.16 0.80" roughness="0.88" metallic="0.0"/>',
        '<material name="col_overhang" rgba="0.16 0.72 0.62 0.55" roughness="0.90" metallic="0.0"/>',
        '<material name="robot_col" rgba="0.06 0.82 0.92 0.52" roughness="0.82" metallic="0.0"/>',
        '<material name="robot_body" rgba="0.94 0.96 0.98 1" roughness="0.26" metallic="0.22"/>',
        '<material name="robot_dark" rgba="0.18 0.21 0.26 1" roughness="0.44" metallic="0.25"/>',
        '<material name="robot_accent" rgba="0.04 0.78 0.96 1" roughness="0.28" emission="0.22"/>',
    ])
    assets = _dedupe_asset_xml(raw_assets)

    body: list[str] = list(asset_bundle.lighting_xml)
    if show_visual:
        if not any('name="studio_plinth"' in item for item in asset_bundle.visual_body_xml):
            body.append(
                f'<geom name="studio_plinth" type="plane" pos="{cx:.2f} {cy:.2f} {blueprint.z_apron:.3f}" '
                f'size="280 280 0.1" material="mat_plinth" contype="0" conaffinity="0"/>'
            )
        body.extend(asset_bundle.visual_body_xml)
    if collider_bundle is not None:
        body.extend(collider_bundle.body_xml)
    if include_robot:
        body.extend(_robot_body_xml(blueprint, show_colliders=show_colliders, include_free_probe=include_free_probe))

    return f"""<mujoco model="{model_name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.004" gravity="0 0 -9.81" integrator="implicitfast" solver="Newton" iterations="50"/>
  <statistic extent="{extent:.1f}" center="{cx:.2f} {cy:.2f} 0"/>
  <visual>
    <headlight diffuse="0.06 0.07 0.08" ambient="0.06 0.07 0.09" specular="0.05 0.05 0.06"/>
    <rgba haze="{haze_rgba}"/>
    <quality shadowsize="4096"/>
    <global offwidth="1920" offheight="1080" fovy="46"/>
    <map znear="0.003" zfar="25" fogstart="1.9" fogend="5.2"/>
  </visual>
  <asset>
    {chr(10).join("    " + a for a in assets)}
  </asset>
  <worldbody>
    {chr(10).join("    " + b for b in body)}
  </worldbody>
</mujoco>
"""


def run_quadruped_smoke_test(
    world_mjcf: Path,
    blueprint: SceneBlueprint,
    *,
    sim_duration_s: float = 4.0,
    settle_s: float = 0.5,
) -> dict[str, Any]:
    """Run a dynamic 4-foot quadruped locomotion & obstacle-clearance smoke test on the exported world MJCF."""
    tree = ET.parse(world_mjcf)
    root = tree.getroot()
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError(f"MJCF missing <worldbody>: {world_mjcf}")

    # Remove static decorative quadruped body if present so our dynamic test rig owns the corridor pose.
    for b in list(worldbody.findall("body")):
        if b.get("name") == "quadruped":
            worldbody.remove(b)

    rx, ry, rz, ryaw = blueprint.robot
    rq = f"{math.cos(ryaw * 0.5):.6f} 0 0 {math.sin(ryaw * 0.5):.6f}"
    rig = ET.SubElement(worldbody, "body", {
        "name": "smoke_quadruped",
        "pos": f"{rx:.4f} {ry:.4f} {rz + 0.44:.4f}",
        "quat": rq,
    })
    ET.SubElement(rig, "freejoint", {"name": "smoke_quad_free"})
    ET.SubElement(rig, "geom", {
        "name": "smoke_chassis",
        "type": "box",
        "pos": "0 0 0",
        "size": "0.34 0.17 0.08",
        "mass": "14.0",
        "contype": "2",
        "conaffinity": "1",
        "friction": "0.60 0.02 0.01",
    })
    for fname, fx, fy in (
        ("smoke_foot_fl", 0.27, 0.19),
        ("smoke_foot_fr", 0.27, -0.19),
        ("smoke_foot_rl", -0.27, 0.19),
        ("smoke_foot_rr", -0.27, -0.19),
    ):
        leg = ET.SubElement(rig, "body", {"name": f"{fname}_body", "pos": f"{fx:.3f} {fy:.3f} -0.37"})
        ET.SubElement(leg, "joint", {
            "name": f"{fname}_susp",
            "type": "slide",
            "axis": "0 0 1",
            "limited": "true",
            "range": "-0.06 0.06",
            "stiffness": "650",
            "damping": "45",
        })
        ET.SubElement(leg, "geom", {
            "name": fname,
            "type": "sphere",
            "pos": "0 0 0",
            "size": "0.045",
            "mass": "1.0",
            "contype": "2",
            "conaffinity": "1",
            "priority": "1",
            "friction": "0.12 0.01 0.01",
            "solref": "0.02 1.0",
        })

    # Write temporary sibling XML inside the World Package physics/ dir so relative asset paths stay intact.
    tmp_xml = world_mjcf.parent / "_quadruped_smoke_tmp.xml"
    tree.write(tmp_xml, encoding="utf-8", xml_declaration=False)
    try:
        model = mujoco.MjModel.from_xml_path(str(tmp_xml))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "smoke_quadruped")
        chassis_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "smoke_chassis")
        foot_gids = {
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n)
            for n in ("smoke_foot_fl", "smoke_foot_fr", "smoke_foot_rl", "smoke_foot_rr")
        }
        ground_gids = {
            g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("col_ground")
        }
        obstacle_gids = [
            g for g in range(model.ngeom)
            if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith(
                ("col_car_", "col_bldg_", "col_fence_", "col_cyl_")
            )
        ]

        dt = float(model.opt.timestep)
        settle_steps = max(1, int(round(settle_s / dt)))
        for _ in range(settle_steps):
            mujoco.mj_step(model, data)

        settle_feet: set[int] = set()
        for ci in range(data.ncon):
            con = data.contact[ci]
            g1, g2 = int(con.geom1), int(con.geom2)
            if g1 in foot_gids and g2 in ground_gids:
                settle_feet.add(g1)
            elif g2 in foot_gids and g1 in ground_gids:
                settle_feet.add(g2)

        start_pos = data.xpos[bid].copy()
        path_arr = np.array(blueprint.path, dtype=np.float64) if blueprint.path else np.array([[rx, ry, rz], [rx + 15.0, ry, rz]])
        vel6 = np.zeros(6, dtype=np.float64)
        fromto = np.zeros(6, dtype=np.float64)

        walk_steps = max(1, int(round(sim_duration_s / dt)))
        min_obs_clr = 99.0
        obs_contacts = 0
        max_tilt = 0.0
        grounded_steps = 0
        finite_ok = True
        total_mass = float(model.body_subtreemass[bid])
        target_speed = 2.2

        for step in range(walk_steps):
            pos = data.xpos[bid]
            # Look ahead along corridor waypoints.
            dists = np.hypot(path_arr[:, 0] - pos[0], path_arr[:, 1] - pos[1])
            nearest = int(np.argmin(dists))
            target_idx = min(len(path_arr) - 1, nearest + 3)
            tx, ty = float(path_arr[target_idx, 0]), float(path_arr[target_idx, 1])
            dx, dy = tx - float(pos[0]), ty - float(pos[1])
            norm = max(math.hypot(dx, dy), 1e-4)
            dir_x, dir_y = dx / norm, dy / norm
            des_yaw = math.atan2(dir_y, dir_x)

            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, bid, vel6, 0)
            vx, vy = float(vel6[3]), float(vel6[4])
            wz = float(vel6[2])
            rmat = data.xmat[bid].reshape(3, 3)
            cur_yaw = math.atan2(float(rmat[1, 0]), float(rmat[0, 0]))
            yaw_err = math.atan2(math.sin(des_yaw - cur_yaw), math.cos(des_yaw - cur_yaw))

            # Gentle planar locomotion drive + upright damping while gravity keeps feet on <hfield>.
            fx = np.clip(total_mass * 4.0 * (target_speed * dir_x - vx), -240.0, 240.0)
            fy = np.clip(total_mass * 4.0 * (target_speed * dir_y - vy), -240.0, 240.0)
            tz = np.clip(18.0 * yaw_err - 4.0 * wz, -25.0, 25.0)
            data.xfrc_applied[bid, :] = [fx, fy, 0.0, 0.0, 0.0, tz]

            mujoco.mj_step(model, data)
            if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
                finite_ok = False
                break

            up_z = float(np.clip(data.xmat[bid].reshape(3, 3)[2, 2], -1.0, 1.0))
            max_tilt = max(max_tilt, math.acos(up_z))

            touching_feet: set[int] = set()
            for ci in range(data.ncon):
                con = data.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                if g1 in foot_gids and g2 in ground_gids:
                    touching_feet.add(g1)
                elif g2 in foot_gids and g1 in ground_gids:
                    touching_feet.add(g2)
                elif (g1 == chassis_gid or g1 in foot_gids) and g2 in obstacle_gids:
                    obs_contacts += 1
                elif (g2 == chassis_gid or g2 in foot_gids) and g1 in obstacle_gids:
                    obs_contacts += 1
            if len(touching_feet) >= 2:
                grounded_steps += 1

            if step % 25 == 0 and obstacle_gids:
                for g in obstacle_gids:
                    d_obs = float(mujoco.mj_geomDistance(model, data, chassis_gid, g, 50.0, fromto))
                    if d_obs < min_obs_clr:
                        min_obs_clr = d_obs

        end_pos = data.xpos[bid].copy()
        dist_m = float(math.hypot(end_pos[0] - start_pos[0], end_pos[1] - start_pos[1]))
        contact_frac = grounded_steps / max(1, walk_steps)
        min_req_dist = min(5.0, 0.55 * target_speed * sim_duration_s)
        passed = bool(
            finite_ok
            and len(settle_feet) >= 3
            and dist_m >= min_req_dist
            and contact_frac >= 0.70
            and max_tilt <= 0.35
            and obs_contacts == 0
            and min_obs_clr > 0.30
        )
        return {
            "passed": passed,
            "finite_state": finite_ok,
            "settled_feet_in_contact": len(settle_feet),
            "distance_traveled_m": round(dist_m, 3),
            "stance_contact_fraction": round(contact_frac, 3),
            "max_body_tilt_rad": round(max_tilt, 4),
            "min_obstacle_clearance_m": round(min_obs_clr, 3),
            "obstacle_contacts": int(obs_contacts),
            "start_pos_m": [round(float(v), 3) for v in start_pos],
            "end_pos_m": [round(float(v), 3) for v in end_pos],
        }
    finally:
        if tmp_xml.exists():
            tmp_xml.unlink()


def _render_showcase_and_flythrough(
    *,
    blueprint: SceneBlueprint,
    xml_r0: Path,
    xml_r2: Path,
    xml_r3: Path,
    xml_both_vis: Path,
    xml_col_only: Path,
    eval_r0: EvalSummary,
    eval_r2: EvalSummary,
    eval_r3: EvalSummary,
    stage3: Stage3Report,
    out_dir: Path,
    render_video: bool = True,
    file_prefix: str = "rsr_mj41_round4",
) -> dict[str, Path]:
    """Render 1920x1080 comparison showcase, street close-up, and 8s 1024x576 flythrough MP4."""
    out_dir.mkdir(parents=True, exist_ok=True)
    rx, ry, rz, ryaw = blueprint.robot
    hdeg = math.degrees(ryaw)

    hero_cam = CameraSpec("hero", (46.0, 2.0, rz + 1.5), 46.0, -146.0, -24.0, 46.0)
    chase_cam = CameraSpec(
        "chase",
        (rx + 8.5 * math.cos(ryaw), ry + 8.5 * math.sin(ryaw), rz + 1.15),
        13.8,
        round(hdeg - 8.0, 2),
        -16.0,
        46.0,
    )

    panel_dir = out_dir / "showcase_panels"
    panel_opts = RenderOptions(width=960, height=540, render_depth=False)
    r0_paths, _ = filament_renderer.render_scene_views(xml_r0, [hero_cam], panel_dir / "r0", options=panel_opts)
    r2_paths, _ = filament_renderer.render_scene_views(xml_r2, [hero_cam], panel_dir / "r2", options=panel_opts)
    r3_paths, _ = filament_renderer.render_scene_views(xml_r3, [hero_cam, chase_cam], panel_dir / "r3", options=panel_opts)
    bo_paths, _ = filament_renderer.render_scene_views(xml_both_vis, [hero_cam], panel_dir / "bo", options=panel_opts)

    p1 = np.asarray(Image.open(r0_paths[0]))
    p2 = np.asarray(Image.open(r2_paths[0]))
    p3 = np.asarray(Image.open(r3_paths[0]))
    p4 = np.asarray(Image.open(bo_paths[0]))

    p1 = filament_renderer.add_badge(
        p1,
        "Round 0 · Clay Baseline",
        f"Depth {eval_r0.depth_mae_mean_m:.2f}m · Mask {eval_r0.masked_depth_mae_mean_m:.2f}m · Loss {eval_r0.normalized_loss:.2f}",
        (249, 115, 22),
    )
    p2 = filament_renderer.add_badge(
        p2,
        "Round 2 · Box-Car / Sphere-Tree",
        f"Depth {eval_r2.depth_mae_mean_m:.2f}m · Mask {eval_r2.masked_depth_mae_mean_m:.2f}m · Loss {eval_r2.normalized_loss:.2f}",
        (56, 189, 248),
    )
    p3 = filament_renderer.add_badge(
        p3,
        "Round 4 · Refined PBR Street",
        f"Depth {eval_r3.depth_mae_mean_m:.2f}m · Mask {eval_r3.masked_depth_mae_mean_m:.2f}m · IoU {eval_r3.foreground_iou_mean:.2f}",
        (34, 197, 94),
    )
    drift_mm = stage3.static_probe_drift_m * 1000.0
    hero_car = stage3.hero_clearance_m.get("car_obb", stage3.hero_clearance_m.get("car_m", 0.0))
    hero_wall = stage3.hero_clearance_m.get("wall_box", stage3.hero_clearance_m.get("wall_m", 0.0))
    s3_sub = f"3s Drift {drift_mm:.1f}mm · Car {hero_car:.2f}m · Wall {hero_wall:.2f}m"
    p4 = filament_renderer.add_badge(p4, "Stage 3 · Physics Colliders", s3_sub, (168, 85, 247))

    showcase_path = out_dir / f"{file_prefix}_showcase.png"
    Image.fromarray(np.vstack([np.hstack([p1, p2]), np.hstack([p3, p4])])).save(showcase_path)

    # Dedicated 1920x1080 street-level close-up for fine visual inspection
    closeup_opts = RenderOptions(width=1920, height=1080, render_depth=False)
    closeup_paths, _ = filament_renderer.render_scene_views(xml_r3, [chase_cam], panel_dir / "r3_closeup", options=closeup_opts)
    closeup_path = out_dir / f"{file_prefix}_closeup.png"
    closeup_img = filament_renderer.add_badge(
        np.asarray(Image.open(closeup_paths[0])),
        "Round 4 · Street-Level PBR",
        f"Oriented Walls · Continuous Hedges · Sleek Cars · Loss {eval_r3.normalized_loss:.2f}",
        (34, 197, 94),
    )
    Image.fromarray(closeup_img).save(closeup_path)

    deliverables: dict[str, Path] = {
        "showcase_png": showcase_path,
        "closeup_png": closeup_path,
    }

    if not render_video:
        return deliverables

    # 8.0s 1024x576 @ 25fps (200 frames across 3 clean subprocess segments)
    frame_dir = out_dir / "vid_frames"
    frame_dir.mkdir(parents=True, exist_ok=True)
    drive = [p for p in blueprint.path if 12.0 <= p[0] <= 90.0]
    if len(drive) < 2:
        drive = blueprint.path or [(rx, ry, rz), (rx + 20.0, ry, rz)]

    n_frames = 200
    seg_r3: list[VideoFrameSpec] = []
    seg_bo: list[VideoFrameSpec] = []
    seg_co: list[VideoFrameSpec] = []

    car_n = len(blueprint.cars)
    wall_n = stage3.collision_geoms.get("wall_boxes", len(blueprint.buildings) + len(blueprint.fences))
    cyl_n = stage3.collision_geoms.get("cylinders", len(blueprint.poles) + len(blueprint.trunks))

    for fi in range(n_frames):
        u = fi / (n_frames - 1)
        pf = u * (len(drive) - 1)
        i0 = int(pf)
        i1 = min(len(drive) - 1, i0 + 1)
        a = pf - i0
        fx = drive[i0][0] * (1.0 - a) + drive[i1][0] * a
        fy = drive[i0][1] * (1.0 - a) + drive[i1][1] * a
        fz = drive[i0][2] * (1.0 - a) + drive[i1][2] * a
        jn = min(len(drive) - 1, i0 + 2)
        fyaw = math.atan2(drive[jn][1] - drive[i0][1], drive[jn][0] - drive[i0][0])
        fdeg = math.degrees(fyaw)
        quad_pose = ([fx, fy, fz + 0.45], [math.cos(fyaw * 0.5), 0.0, 0.0, math.sin(fyaw * 0.5)])

        if fi < 88:
            s = fi / 87.0
            cam = CameraSpec(
                f"f_{fi:03d}",
                (fx + 8.5 * math.cos(fyaw), fy + 8.5 * math.sin(fyaw), fz + 1.15),
                13.0 + 13.0 * s,
                fdeg - 8.0 + 16.0 * s,
                -16.0 - 8.0 * s,
                46.0,
            )
            seg_r3.append(VideoFrameSpec(
                frame_index=fi,
                camera=cam,
                body_poses={"quadruped": quad_pose},
                badge_title="Round 4 · Street PBR",
                badge_subtitle=f"x={fx:.1f}m · Oriented Walls & Continuous Hedges",
                badge_accent=(34, 197, 94),
                reflections=True,
            ))
        elif fi < 148:
            s = (fi - 88) / 59.0
            cam = CameraSpec(
                f"f_{fi:03d}",
                (fx + 4.0 * math.cos(fyaw), fy + 4.0 * math.sin(fyaw), fz + 1.4),
                26.0 + 20.0 * s,
                fdeg + 8.0 + 26.0 * s,
                -24.0 - 5.0 * s,
                46.0,
            )
            seg_bo.append(VideoFrameSpec(
                frame_index=fi,
                camera=cam,
                body_poses={"quadruped": quad_pose},
                badge_title="PBR + Stage 3 Colliders",
                badge_subtitle=f"Cars {car_n} · Walls {wall_n} · Poles {cyl_n}",
                badge_accent=(249, 115, 22),
                reflections=True,
            ))
        else:
            s = (fi - 148) / 51.0
            cam = CameraSpec(
                f"f_{fi:03d}",
                (48.0, 2.0, fz + 1.2),
                48.0 + 18.0 * s,
                -146.0 + 18.0 * s,
                -27.0 - 8.0 * s,
                46.0,
            )
            seg_co.append(VideoFrameSpec(
                frame_index=fi,
                camera=cam,
                body_poses={"quadruped": quad_pose},
                badge_title="Stage 3 Physics World",
                badge_subtitle=f"Exact Terrain · 3s Drift {drift_mm:.1f}mm",
                badge_accent=(168, 85, 247),
                reflections=False,
            ))

    vid_opts = RenderOptions(width=1024, height=576, render_depth=False)
    all_frame_paths: list[Path] = []
    all_frame_paths.extend(filament_renderer.render_video_segment(xml_r3, seg_r3, frame_dir, options=vid_opts))
    all_frame_paths.extend(filament_renderer.render_video_segment(xml_both_vis, seg_bo, frame_dir, options=vid_opts))
    all_frame_paths.extend(filament_renderer.render_video_segment(xml_col_only, seg_co, frame_dir, options=vid_opts))

    mp4_path = out_dir / f"{file_prefix}_flythrough.mp4"
    writer = imageio.get_writer(str(mp4_path), fps=25, codec="libx264", quality=8, macro_block_size=16)
    kfs: list[np.ndarray] = []
    for fi, fp in enumerate(all_frame_paths):
        arr = np.asarray(Image.open(fp))
        writer.append_data(arr)
        if fi in (20, 74, 128, 185):
            kfs.append(arr)
    writer.close()

    kf_path = out_dir / f"{file_prefix}_keyframes.png"
    if len(kfs) == 4:
        Image.fromarray(np.vstack([np.hstack([kfs[0], kfs[1]]), np.hstack([kfs[2], kfs[3]])])).save(kf_path)
        deliverables["keyframes_png"] = kf_path
    deliverables["flythrough_mp4"] = mp4_path
    return deliverables


def run_full_pipeline(
    *,
    source: Path | None = None,
    work_dir: Path,
    world_pkg_dir: Path | None = None,
    clay_mesh_dir: Path | None = None,
    mode: str = "auto",
    scene_id: str | None = None,
    lighting_preset: str = "golden_afternoon",
    render_showcase: bool = True,
    render_video: bool = True,
    force_stage1: bool = False,
) -> dict[str, Any]:
    """Run Stage 1 -> Stage 2 (Round 0/2/4) -> Stage 3 -> World Package export -> smoke test."""
    t0 = time.perf_counter()
    resolved_source = source if source is not None else resolve_default_semantickitti_dir()
    if resolved_source is None:
        raise ValueError("Provide --source <pcd_or_dir> or set LINGTU_BENCH_ROOT")
    work_dir = work_dir.expanduser().resolve()
    work_dir.mkdir(parents=True, exist_ok=True)

    # Stage 1: Frozen metric reference delivery + SceneBlueprint
    stage1_dir = work_dir / "stage1_delivery"
    blueprint = ingest_point_cloud(
        resolved_source,
        stage1_dir,
        mode=mode,
        scene_id=scene_id,
        force_rebuild=force_stage1,
    )
    heightfield_npz = stage1_dir / "heightfield.npz"
    bldg_pts = (
        np.load(blueprint.building_points_path)
        if blueprint.building_points_path and Path(blueprint.building_points_path).is_file()
        else None
    )
    overhang_pts = (
        np.load(blueprint.overhang_points_path)
        if blueprint.overhang_points_path and Path(blueprint.overhang_points_path).is_file()
        else None
    )

    # Stage 2: Evaluate Round 0 clay baseline, Round 2 legacy box/sphere, Round 3 upgraded PBR
    eval_opts = RenderOptions(width=640, height=360, render_depth=True)
    round_specs = [
        ("round_00_clay_baseline", "round0_clay"),
        ("round_02_legacy", "round2_legacy"),
        ("round_03_upgraded_pbr", "round3"),
    ]
    evals: dict[str, EvalSummary] = {}
    round_xmls: dict[str, Path] = {}
    round_assets: dict[str, AssetBundle] = {}

    for rname, amode in round_specs:
        rdir = work_dir / rname
        rdir.mkdir(parents=True, exist_ok=True)
        ab = assets_procedural.build_scene_assets(
            blueprint,
            rdir / "assets",
            mode=amode,
            lighting_preset=lighting_preset,
            building_pts=bldg_pts,
            clay_mesh_dir=clay_mesh_dir,
            show_colliders=False,
        )
        round_assets[rname] = ab
        xml_str = compose_scene_xml(
            blueprint,
            ab,
            None,
            model_name=f"lingtu_{rname}",
            show_visual=True,
            show_colliders=False,
        )
        xml_path = rdir / "candidate.xml"
        xml_path.write_text(xml_str, encoding="utf-8")
        round_xmls[rname] = xml_path

        render_dir = rdir / "render"
        rgb_paths, _ = filament_renderer.render_scene_views(xml_path, blueprint.cameras, render_dir, options=eval_opts)
        summary = evaluator_masked.evaluate_round(stage1_dir, render_dir, rdir / "eval", rname)
        evals[rname] = summary

        if len(rgb_paths) >= 4:
            imgs = [np.asarray(Image.open(p)) for p in rgb_paths[:4]]
            grid = np.vstack([np.hstack([imgs[0], imgs[1]]), np.hstack([imgs[2], imgs[3]])])
            Image.fromarray(grid).save(rdir / "views_4panel.png")

    # Stage 3: Build non-convex <hfield> + oriented obstacle + overhang colliders & verify physics
    s3_dir = work_dir / "stage3_physics"
    s3_dir.mkdir(parents=True, exist_ok=True)
    r3_assets = round_assets["round_03_upgraded_pbr"]
    r3_buildings: list[BuildingSpec] = r3_assets.buildings or blueprint.buildings

    col_exact = colliders.build_collider_bundle(
        blueprint,
        heightfield_npz,
        s3_dir / "colliders",
        buildings=r3_buildings,
        overhang_pts=overhang_pts,
        show_colliders=False,
        show_visual=True,
        display_inflate=0.0,
    )
    col_overlay = colliders.build_collider_bundle(
        blueprint,
        heightfield_npz,
        s3_dir / "colliders",
        buildings=r3_buildings,
        overhang_pts=overhang_pts,
        show_colliders=True,
        show_visual=True,
        collider_alpha=0.40,
        display_inflate=0.06,
    )
    col_only = colliders.build_collider_bundle(
        blueprint,
        heightfield_npz,
        s3_dir / "colliders",
        buildings=r3_buildings,
        overhang_pts=overhang_pts,
        show_colliders=True,
        show_visual=False,
        collider_alpha=1.0,
        display_inflate=0.0,
    )

    final_mjcf = s3_dir / "rsr_mj41_round3_scene.xml"
    final_mjcf.write_text(
        compose_scene_xml(blueprint, r3_assets, col_exact, model_name="lingtu_rsr_round3_final", show_visual=True, show_colliders=False),
        encoding="utf-8",
    )
    probe_mjcf = s3_dir / "stage3_probe_hfield.xml"
    probe_mjcf.write_text(
        compose_scene_xml(
            blueprint, r3_assets, col_exact, model_name="lingtu_rsr_round3_probe",
            show_visual=True, show_colliders=False, include_free_probe=True,
        ),
        encoding="utf-8",
    )
    both_vis_mjcf = s3_dir / "stage3_pbr_plus_colliders.xml"
    both_vis_mjcf.write_text(
        compose_scene_xml(blueprint, r3_assets, col_overlay, model_name="lingtu_rsr_round3_overlay", show_visual=True, show_colliders=True),
        encoding="utf-8",
    )
    col_only_mjcf = s3_dir / "stage3_colliders_only.xml"
    col_only_mjcf.write_text(
        compose_scene_xml(blueprint, r3_assets, col_only, model_name="lingtu_rsr_round3_colonly", show_visual=False, show_colliders=True),
        encoding="utf-8",
    )
    stage3_rep = colliders.run_stage3_verification(
        final_mjcf,
        probe_mjcf,
        blueprint,
        s3_dir,
    )

    # Export portable LingTu World Package
    pkg_dir = world_pkg_dir or (work_dir / "world_package" / f"real2sim_{blueprint.scene_id}")
    exported_pkg = export_world_package(
        source_mjcf=final_mjcf,
        blueprint=blueprint,
        heightfield_npz=heightfield_npz,
        target_dir=pkg_dir,
        world_id=f"real2sim_{blueprint.scene_id}",
        buildings=r3_buildings,
        eval_summaries=evals,
        stage3_report=stage3_rep,
    )
    pkg_mjcf = exported_pkg / "physics" / f"real2sim_{blueprint.scene_id}.xml"

    # Run dynamic quadruped locomotion/clearance smoke test directly on the exported portable World Package!
    quad_smoke = run_quadruped_smoke_test(pkg_mjcf, blueprint)

    deliverables: dict[str, str] = {}
    if render_showcase:
        vis_paths = _render_showcase_and_flythrough(
            blueprint=blueprint,
            xml_r0=round_xmls["round_00_clay_baseline"],
            xml_r2=round_xmls["round_02_legacy"],
            xml_r3=round_xmls["round_03_upgraded_pbr"],
            xml_both_vis=both_vis_mjcf,
            xml_col_only=col_only_mjcf,
            eval_r0=evals["round_00_clay_baseline"],
            eval_r2=evals["round_02_legacy"],
            eval_r3=evals["round_03_upgraded_pbr"],
            stage3=stage3_rep,
            out_dir=work_dir / "deliverables",
            render_video=render_video,
        )
        deliverables = {k: str(v) for k, v in vis_paths.items()}

    report = {
        "mujoco_version": mujoco.__version__,
        "wall_time_s": round(time.perf_counter() - t0, 2),
        "scene_id": blueprint.scene_id,
        "source_dataset": blueprint.source_dataset,
        "stage2_rounds": {k: v.to_dict() for k, v in evals.items()},
        "stage3_physics": stage3_rep.to_dict(),
        "quadruped_smoke_test": quad_smoke,
        "world_package_dir": str(exported_pkg),
        "world_package_mjcf": str(pkg_mjcf),
        "deliverables": deliverables,
    }
    report_path = work_dir / "real2sim_mj41_report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    report["report_path"] = str(report_path)
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="LingTu Real2Sim MuJoCo 4.1.0 Filament PBR Pipeline")
    parser.add_argument("--source", type=Path, default=None, help="PCD file/dir (or set LINGTU_BENCH_ROOT)")
    parser.add_argument("--work-dir", type=Path, required=True)
    parser.add_argument("--world-pkg-dir", type=Path, default=None)
    parser.add_argument("--clay-mesh-dir", type=Path, default=None)
    parser.add_argument("--mode", choices=["auto", "semantickitti", "generic"], default="auto")
    parser.add_argument("--scene-id", type=str, default=None)
    parser.add_argument("--lighting", type=str, default="golden_afternoon")
    parser.add_argument("--skip-showcase", action="store_true")
    parser.add_argument("--skip-video", action="store_true")
    parser.add_argument("--force-stage1", action="store_true")
    args = parser.parse_args(argv)

    rep = run_full_pipeline(
        source=args.source,
        work_dir=args.work_dir,
        world_pkg_dir=args.world_pkg_dir,
        clay_mesh_dir=args.clay_mesh_dir,
        mode=args.mode,
        scene_id=args.scene_id,
        lighting_preset=args.lighting,
        render_showcase=not args.skip_showcase,
        render_video=not args.skip_video,
        force_stage1=args.force_stage1,
    )
    print(json.dumps({
        "scene_id": rep["scene_id"],
        "wall_time_s": rep["wall_time_s"],
        "stage3_static_passed": rep["stage3_physics"]["static_probe_passed"],
        "quadruped_smoke_passed": rep["quadruped_smoke_test"]["passed"],
        "world_package_dir": rep["world_package_dir"],
        "report_path": rep["report_path"],
    }, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
