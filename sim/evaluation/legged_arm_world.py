"""MuJoCo 4.1.0 overlay attaching the official AgileX PiPER 6-DoF arm + parallel gripper
to ThunderV4 and injecting articulated latched lever-handle push/pull doors into office_floor_3000m2.

Read-only sources:
- `sim/packages/robots/doso/thunder_v4/mjcf/thunderv4.xml`
- `sim/packages/robots/agilex/piper/` (official `agilexrobotics/piper_ros` meshes + kinematics)
- `sim/packages/worlds/office_floor_3000m2/physics/office_floor_3000m2.xml`
"""

from __future__ import annotations

import copy
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from sim.compat.engine.mujoco.engine import _freeze_scene_euler_orientations, resolve_scene_asset_paths
from sim.evaluation.office_interactive_world import (
    OFFICE_XML,
    PORTALS,
    _add_jambs,
    _ensure_mats,
    _rewrite_asset_paths,
    _strip_static_leaves,
    _tune_visual_for_eval,
)
from sim.evaluation.render_office_studio import _strip_ceil_for_cutaway

ROBOT_XML = (
    Path(__file__).resolve().parents[1]
    / "packages" / "robots" / "doso" / "thunder_v4" / "mjcf" / "thunderv4.xml"
)
PIPER_ASSET_DIR = Path(__file__).resolve().parents[1] / "packages" / "robots" / "agilex" / "piper"
PIPER_MESH_DIR = PIPER_ASSET_DIR / "meshes"

# Official AgileX PiPER mounting on ThunderV4 top deck (total arm+gripper mass ~4.67 kg).
ARM_MOUNT_POS = (0.14, 0.0, 0.153)
ARM_JOINT_NAMES = (
    "piper_joint1", "piper_joint2", "piper_joint3",
    "piper_joint4", "piper_joint5", "piper_joint6",
)
ARM_GRIP_NAMES = ("piper_joint7", "piper_joint8")
ARM_ACTUATOR_NAMES = (*ARM_JOINT_NAMES, "piper_grip_l", "piper_grip_r")
PIPER_MESH_FILES = (
    "base_link.STL", "link1.STL", "link2.STL", "link3.STL", "link4.STL",
    "link5.STL", "link6.STL", "gripper_base.STL", "link7.STL", "link8.STL",
)

LEVER_HEIGHT_Z = 0.72
LEVER_LEN_M = 0.13
LEVER_UNLATCH_DEG = 22.0


def _ensure_arm_materials(asset: ET.Element) -> None:
    mats = {
        "piper_shell": ("0.86 0.88 0.91 1", "0.45", "0.35"),
        "piper_dark": ("0.16 0.18 0.21 1", "0.35", "0.25"),
        "piper_jaw": ("0.24 0.27 0.31 1", "0.40", "0.30"),
        "piper_accent": ("0.88 0.48 0.10 1", "0.45", "0.35"),
    }
    existing = {el.get("name") for el in asset.findall("material")}
    for name, (rgba, spec, shin) in mats.items():
        if name not in existing:
            ET.SubElement(asset, "material", name=name, rgba=rgba, specular=spec, shininess=shin)


def attach_manipulator_arm(robot_root: ET.Element) -> None:
    """Attach the official AgileX PiPER 6-DoF arm + parallel gripper onto ThunderV4 base_link."""
    # Remove keyframes so MuJoCoEngine initializes the 16 leg joints via _apply_standing_pose().
    for kf in list(robot_root.findall("keyframe")):
        robot_root.remove(kf)

    asset = robot_root.find("asset")
    if asset is None:
        asset = ET.SubElement(robot_root, "asset")
    _ensure_arm_materials(asset)
    existing_meshes = {el.get("name") for el in asset.findall("mesh")}
    for fn in PIPER_MESH_FILES:
        stem = fn.rsplit(".", 1)[0]
        mname = f"piper_{stem}_mesh"
        if mname not in existing_meshes:
            ET.SubElement(asset, "mesh", name=mname, file=(PIPER_MESH_DIR / fn).resolve().as_posix())

    wb = robot_root.find("worldbody")
    assert wb is not None
    base_link = next((b for b in wb.findall("body") if b.get("name") == "base_link"), None)
    assert base_link is not None, "base_link missing from thunderv4.xml"

    # Official agilexrobotics/piper_ros kinematic chain (all arm revolute joints rotate about local +Z).
    mx, my, mz = ARM_MOUNT_POS
    pbase = ET.SubElement(base_link, "body", name="piper_base_link", pos=f"{mx:.3f} {my:.3f} {mz:.3f}")
    ET.SubElement(pbase, "inertial", pos="-0.004 0 0.043", mass="1.02", diaginertia="0.0020 0.0020 0.0022")
    ET.SubElement(
        pbase, "geom", name="piper_mount_flange", type="cylinder", pos="0 0 0.004", size="0.064 0.004",
        material="piper_dark", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        pbase, "geom", name="piper_mount_ring", type="cylinder", pos="0 0 0.009", size="0.056 0.002",
        material="piper_accent", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        pbase, "geom", name="piper_base_visual", type="mesh", mesh="piper_base_link_mesh",
        material="piper_dark", contype="0", conaffinity="0", group="2", density="0",
    )

    l1 = ET.SubElement(pbase, "body", name="piper_link1", pos="0 0 0.123")
    ET.SubElement(
        l1, "inertial", pos="0.000121505 0.000104632 -0.00438597",
        quat="0.682111 0.730899 0.0143111 -0.0175062", mass="0.71",
        diaginertia="0.000489262 0.000439887 0.000404551",
    )
    ET.SubElement(
        l1, "joint", name="piper_joint1", pos="0 0 0", axis="0 0 1",
        limited="true", range="-2.618 2.618", damping="0.8", armature="0.015",
    )
    ET.SubElement(
        l1, "geom", name="piper_link1_visual", type="mesh", mesh="piper_link1_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l1, "geom", name="piper_link1_col", type="cylinder", pos="0 0 -0.010", size="0.044 0.042",
        contype="1", conaffinity="1", group="4", mass="0.0",
    )

    l2 = ET.SubElement(l1, "body", name="piper_link2", pos="0 0 0", quat="0.0356735 -0.0356786 -0.706207 -0.706205")
    ET.SubElement(
        l2, "inertial", pos="0.198666 -0.0109269 0.00142122",
        quat="0.510131 0.475585 0.525075 0.48773", mass="1.17",
        diaginertia="0.0679032 0.067745 0.00111966",
    )
    ET.SubElement(
        l2, "joint", name="piper_joint2", pos="0 0 0", axis="0 0 1",
        limited="true", range="0 3.14158", damping="0.9", armature="0.020",
    )
    ET.SubElement(
        l2, "geom", name="piper_link2_visual", type="mesh", mesh="piper_link2_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l2, "geom", name="piper_link2_col", type="capsule", fromto="0 0 0 0.285 0 0", size="0.032",
        contype="1", conaffinity="1", group="4", mass="0.0",
    )

    l3 = ET.SubElement(l2, "body", name="piper_link3", pos="0.28503 0 0", quat="0.637536 0 0 -0.77042")
    ET.SubElement(
        l3, "inertial", pos="-0.0202738 -0.133915 -0.000458683",
        quat="0.706282 0.705111 0.0532202 0.0339395", mass="0.5",
        diaginertia="0.0138227 0.0138032 0.000244685",
    )
    ET.SubElement(
        l3, "joint", name="piper_joint3", pos="0 0 0", axis="0 0 1",
        limited="true", range="-2.967 0", damping="0.7", armature="0.015",
    )
    ET.SubElement(
        l3, "geom", name="piper_link3_visual", type="mesh", mesh="piper_link3_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l3, "geom", name="piper_link3_col", type="capsule", fromto="0 0 0 -0.018 -0.210 0", size="0.025",
        contype="1", conaffinity="1", group="4", mass="0.0",
    )

    l4 = ET.SubElement(l3, "body", name="piper_link4", pos="-0.021984 -0.25075 0", quat="0.707105 0.707108 0 0")
    ET.SubElement(
        l4, "inertial", pos="-9.66636e-05 0.000876064 -0.00496881",
        quat="0.714689 -0.0948484 0.0635223 0.690064", mass="0.38",
        diaginertia="0.000191586 0.000185052 0.000152863",
    )
    ET.SubElement(
        l4, "joint", name="piper_joint4", pos="0 0 0", axis="0 0 1",
        limited="true", range="-1.832 1.832", damping="0.4", armature="0.008",
    )
    ET.SubElement(
        l4, "geom", name="piper_link4_visual", type="mesh", mesh="piper_link4_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l4, "geom", name="piper_link4_col", type="sphere", pos="0 0 0", size="0.030",
        contype="1", conaffinity="1", group="4", mass="0.0",
    )

    l5 = ET.SubElement(l4, "body", name="piper_link5", pos="0 0 0", quat="0.707105 -0.707108 0 0")
    ET.SubElement(
        l5, "inertial", pos="-4.10554e-05 -0.0566487 -0.00372058",
        quat="0.709589 0.704614 0.00134613 -0.00132656", mass="0.383",
        diaginertia="0.00166169 0.00164328 0.000185028",
    )
    ET.SubElement(
        l5, "joint", name="piper_joint5", pos="0 0 0", axis="0 0 1",
        limited="true", range="-1.22 1.22", damping="0.35", armature="0.006",
    )
    ET.SubElement(
        l5, "geom", name="piper_link5_visual", type="mesh", mesh="piper_link5_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l5, "geom", name="piper_link5_col", type="capsule", fromto="0 -0.030 0 0 -0.085 0", size="0.024",
        contype="1", conaffinity="1", group="4", mass="0.0",
    )

    l6 = ET.SubElement(l5, "body", name="piper_link6", pos="8.8259e-05 -0.091 0", quat="0.707105 0.707108 0 0")
    ET.SubElement(
        l6, "inertial", pos="-0.000182345 7.94104e-05 0.0316214",
        quat="0.999977 6.30554e-05 0.00678017 0.000789386", mass="0.456991",
        diaginertia="0.000938039 0.000723068 0.000395388",
    )
    ET.SubElement(
        l6, "joint", name="piper_joint6", pos="0 0 0", axis="0 0 1",
        limited="true", range="-3.14158 3.14158", damping="0.3", armature="0.006",
    )
    ET.SubElement(
        l6, "geom", name="piper_link6_visual", type="mesh", mesh="piper_link6_mesh",
        material="piper_shell", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l6, "geom", name="piper_gripper_base_visual", type="mesh", mesh="piper_gripper_base_mesh",
        material="piper_dark", contype="0", conaffinity="0", group="2", density="0",
    )
    ET.SubElement(
        l6, "geom", name="piper_palm_col", type="box", pos="0 0 0.032", size="0.028 0.058 0.030",
        contype="1", conaffinity="1", group="4", friction="1.0 0.01 0.002", mass="0.0",
    )
    # Ry(-90) aligns +X_ee with +Z_link6 (forward) and +Y_ee with +Y_link6 (jaw axis).
    ET.SubElement(
        l6, "site", name="ee_site", pos="0 0 0.108", quat="0.707107 0 -0.707107 0",
        size="0.010", rgba="0.1 0.85 0.35 1", group="4",
    )
    # Mount wrist camera behind/above gripper_base, pitched ~29 deg down onto jaws + lever bar.
    ET.SubElement(
        l6, "camera", name="wrist_camera", pos="0 0.095 -0.055",
        xyaxes="-1 0 0 0 0.872 0.490", fovy="72",
    )

    # Parallel jaw fingers: joint7 slides 0 -> +0.0475, joint8 slides -0.0475 -> 0 (95 mm stroke).
    jaw_specs = (
        ("l", "piper_link7", "piper_joint7", "piper_link7_mesh", "0.707105 0.707108 0 0", "0 0 1", "0.0 0.0475"),
        ("r", "piper_link8", "piper_joint8", "piper_link8_mesh", "-2.59734e-06 -2.59735e-06 -0.707108 -0.707105", "0 0 -1", "-0.0475 0.0"),
    )
    for side, bname, jname, mname, quat, axis, jrange in jaw_specs:
        fb = ET.SubElement(l6, "body", name=bname, pos="0 0 0.1358", quat=quat)
        ET.SubElement(
            fb, "inertial", pos="0.000651232 -0.049193 0.00972259",
            quat="0.477798 0.572974 -0.518028 0.418398", mass="0.025",
            diaginertia="7.74531e-05 7.36783e-05 5.0886e-06",
        )
        ET.SubElement(
            fb, "joint", name=jname, pos="0 0 0", axis=axis, type="slide",
            limited="true", range=jrange, damping="4.0", armature="0.05",
        )
        ET.SubElement(
            fb, "geom", name=f"piper_jaw_{side}_visual", type="mesh", mesh=mname,
            material="piper_jaw", contype="0", conaffinity="0", group="2", density="0",
        )
        ET.SubElement(
            fb, "geom", name=f"piper_jaw_{side}_pad", type="box",
            pos="0 -0.036 0.007", size="0.022 0.036 0.007",
            contype="1", conaffinity="1", group="4",
            condim="4", friction="2.2 0.02 0.005", solref="0.004 1", mass="0.0",
        )
        # Subtle anti-slip tip lip hooks behind horizontal lever bar during heavy pulls.
        ET.SubElement(
            fb, "geom", name=f"piper_jaw_{side}_lip", type="box",
            pos="0 -0.006 -0.005", size="0.022 0.008 0.007",
            contype="1", conaffinity="1", group="4",
            condim="4", friction="2.2 0.02 0.005", solref="0.004 1", mass="0.0",
        )

    # Exclude internal arm self-collisions to keep contacts crisp and solver fast.
    contact = robot_root.find("contact")
    if contact is None:
        contact = ET.SubElement(robot_root, "contact")
    pairs = (
        ("base_link", "piper_base_link"),
        ("base_link", "piper_link1"),
        ("base_link", "piper_link2"),
        ("piper_base_link", "piper_link1"),
        ("piper_base_link", "piper_link2"),
        ("piper_link1", "piper_link2"),
        ("piper_link2", "piper_link3"),
        ("piper_link3", "piper_link4"),
        ("piper_link3", "piper_link5"),
        ("piper_link3", "piper_link6"),
        ("piper_link4", "piper_link5"),
        ("piper_link4", "piper_link6"),
        ("piper_link5", "piper_link6"),
        ("piper_link5", "piper_link7"),
        ("piper_link5", "piper_link8"),
        ("piper_link6", "piper_link7"),
        ("piper_link6", "piper_link8"),
        ("piper_link7", "piper_link8"),
    )
    for b1, b2 in pairs:
        ET.SubElement(contact, "exclude", body1=b1, body2=b2)

    # Real AgileX PiPER gripper fingers are mechanically coupled (q7 == -q8) so loads stay centered.
    eq = robot_root.find("equality")
    if eq is None:
        eq = ET.SubElement(robot_root, "equality")
    ET.SubElement(
        eq, "joint", name="piper_gripper_sync",
        joint1="piper_joint7", joint2="piper_joint8",
        polycoef="0 -1 0 0 0", solref="0.004 1",
    )

    # Append 8 dedicated PiPER torque motor actuators AFTER the 16 ThunderV4 leg/wheel motors.
    act = robot_root.find("actuator")
    assert act is not None
    limits = (40.0, 55.0, 45.0, 25.0, 20.0, 18.0)
    for jn, lim in zip(ARM_JOINT_NAMES, limits):
        ET.SubElement(act, "motor", name=jn, joint=jn, gear="1", ctrllimited="true", ctrlrange=f"{-lim:.0f} {lim:.0f}")
    ET.SubElement(act, "motor", name="piper_grip_l", joint="piper_joint7", gear="1", ctrllimited="true", ctrlrange="-55 55")
    ET.SubElement(act, "motor", name="piper_grip_r", joint="piper_joint8", gear="1", ctrllimited="true", ctrlrange="-55 55")

    # Append observable wrist force/torque sensors at ee_site.
    sensor = robot_root.find("sensor")
    if sensor is None:
        sensor = ET.SubElement(robot_root, "sensor")
    ET.SubElement(sensor, "force", name="ee_force", site="ee_site")
    ET.SubElement(sensor, "torque", name="ee_torque", site="ee_site")


attach_piper_arm = attach_manipulator_arm


def add_latched_lever_door(
    wb: ET.Element,
    portal_key: str = "horizon_n",
    *,
    swing_mode: str = "pull",
    hinge_side: str = "west",
    deadbolted: bool = False,
    door_mass: float = 2.6,
    door_damping: float = 1.4,
    door_stiffness: float = 0.0,
    handle_z: float = LEVER_HEIGHT_Z,
) -> dict[str, Any]:
    """Add an articulated hinged door with a spring-loaded brass lever handle."""
    sp = PORTALS[portal_key]
    _strip_static_leaves(wb, sp)
    _add_jambs(wb, sp, portal_key)

    assert sp.axis == "h", "add_latched_lever_door currently supports horizontal portals (e.g. horizon_n)"
    assert hinge_side in ("west", "east"), f"Unsupported hinge_side: {hinge_side}"
    leaf_w = max(0.95, (sp.gap_max - sp.gap_min) - 0.08)
    half_w = 0.5 * leaf_w
    z_mid = sp.door_z0 + 0.5 * sp.door_h
    hz = 0.5 * sp.door_h
    sgn_x = 1.0 if hinge_side == "west" else -1.0

    # Robot approaches from south (-Y) looking north (+Y).
    # West hinge: pull -> angle < 0 (-Y), push -> angle > 0 (+Y).
    # East hinge: pull -> angle > 0 (-Y), push -> angle < 0 (+Y).
    bx = (sp.gap_min + 0.035) if hinge_side == "west" else (sp.gap_max - 0.035)
    by = sp.wall_coord - 0.045 if swing_mode == "pull" else sp.wall_coord + 0.045
    if hinge_side == "west":
        rng_deg = (-98.0, 1.0) if swing_mode == "pull" else (-1.0, 98.0)
    else:
        rng_deg = (-1.0, 98.0) if swing_mode == "pull" else (-98.0, 1.0)

    door_body = ET.SubElement(wb, "body", name="door_1", pos=f"{bx:.3f} {by:.3f} 0.000")
    hj_attrib = dict(
        name="door_hinge",
        type="hinge",
        axis="0 0 1",
        limited="true",
        range=f"{math.radians(rng_deg[0]):.4f} {math.radians(rng_deg[1]):.4f}",
        damping=f"{door_damping:.3f}",
        armature="0.06",
    )
    if door_stiffness > 0.0:
        hj_attrib["stiffness"] = f"{door_stiffness:.3f}"
        hj_attrib["springref"] = "0.0"
    ET.SubElement(door_body, "joint", **hj_attrib)
    ET.SubElement(
        door_body, "geom", name="door_1_panel", type="box",
        pos=f"{sgn_x * half_w:.3f} 0.000 {z_mid:.3f}", size=f"{half_w:.3f} 0.028 {hz:.3f}",
        mass=f"{door_mass:.3f}", material="door_teal", contype="1", conaffinity="1",
        condim="3", friction="0.45 0.01 0.005",
    )

    # Articulated brass lever handle mounted on south face (-Y) near free outer edge.
    hx_local = sgn_x * (leaf_w - 0.14)
    hy_local = -0.112
    lever = ET.SubElement(door_body, "body", name="door_lever", pos=f"{hx_local:.3f} {hy_local:.3f} {handle_z:.3f}")
    ET.SubElement(lever, "inertial", pos=f"{-sgn_x * LEVER_LEN_M * 0.5:.3f} 0 0", mass="0.22", diaginertia="0.0002 0.0006 0.0006")
    # Axis pushes lever bar pointing toward hinge downward (-Z) for positive angle on both sides.
    h_axis = "0 -1 0" if hinge_side == "west" else "0 1 0"
    ET.SubElement(
        lever, "joint", name="door_handle_joint", type="hinge", axis=h_axis,
        limited="true", range="0.0 0.85", stiffness="1.2", damping="0.22", armature="0.004",
    )
    # Spindle shaft spacing lever out from door face for clean gripper jaw clearance.
    ET.SubElement(
        lever, "geom", name="door_lever_spindle", type="cylinder",
        pos="0 0.048 0", quat="0.707107 0.707107 0 0", size="0.022 0.048",
        material="mat_brass", contype="0", conaffinity="0",
    )
    ET.SubElement(
        lever, "geom", name="door_lever_bar", type="capsule",
        fromto=f"0 0 0 {-sgn_x * LEVER_LEN_M:.3f} 0 0", size="0.020",
        material="mat_brass", contype="1", conaffinity="1",
        condim="4", friction="2.2 0.02 0.005", solref="0.004 1",
    )
    # Back-side decorative visual knob (non-colliding).
    ET.SubElement(
        door_body, "geom", name="door_1_hb", type="sphere",
        pos=f"{hx_local:.3f} 0.055 {handle_z:.3f}", size="0.030",
        material="mat_brass", contype="0", conaffinity="0",
    )

    return {
        "portal_key": portal_key,
        "swing_mode": swing_mode,
        "hinge_side": hinge_side,
        "deadbolted": bool(deadbolted),
        "door_stiffness": float(door_stiffness),
        "hinge_xy": (round(bx, 3), round(by, 3)),
        "leaf_width_m": round(leaf_w, 3),
        "handle_xy": (round(bx + hx_local - sgn_x * 0.5 * LEVER_LEN_M, 3), round(by + hy_local, 3)),
        "handle_z": float(handle_z),
        "handle_radius_m": round(abs(hx_local) - 0.5 * LEVER_LEN_M, 3),
    }


def step_door_latch_physics(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    deadbolted: bool,
    latch_state: dict[str, Any],
    door_jid: int,
    handle_jid: int,
    unlatch_deg: float = LEVER_UNLATCH_DEG,
) -> None:
    """Apply physical latch-bolt holding torque on door_hinge via generalized forces only."""
    d_qadr = int(model.jnt_qposadr[door_jid])
    d_dadr = int(model.jnt_dofadr[door_jid])
    h_qadr = int(model.jnt_qposadr[handle_jid])
    door_rad = float(data.qpos[d_qadr])
    door_vel = float(data.qvel[d_dadr])
    handle_deg = math.degrees(float(data.qpos[h_qadr]))

    if not deadbolted:
        if handle_deg >= unlatch_deg or abs(math.degrees(door_rad)) >= 5.0:
            latch_state["unlatched"] = True
    if deadbolted or not latch_state.get("unlatched", False):
        tau = -900.0 * door_rad - 45.0 * door_vel
        data.qfrc_applied[d_dadr] = max(-140.0, min(140.0, tau))
    else:
        data.qfrc_applied[d_dadr] = 0.0


def build_legged_arm_office_xml(
    out_path: Path,
    *,
    portal_key: str = "horizon_n",
    swing_mode: str = "pull",
    hinge_side: str = "west",
    deadbolted: bool = False,
    cutaway_visual: bool = False,
    door_mass: float = 2.6,
    door_damping: float = 1.4,
    door_stiffness: float = 0.0,
    handle_z: float = LEVER_HEIGHT_Z,
) -> tuple[Path, dict[str, Any]]:
    """Merge ThunderV4+6-DoF-arm and office_floor_3000m2 latched-door overlay into one XML."""
    robot_root = ET.parse(ROBOT_XML).getroot()
    attach_manipulator_arm(robot_root)
    # Normalize robot mesh paths so the merged XML works from any temp directory.
    r_comp = robot_root.find("compiler")
    meshdir = (ROBOT_XML.parent / (r_comp.get("meshdir", "") if r_comp is not None else "")).resolve()
    if r_comp is not None and "meshdir" in r_comp.attrib:
        del r_comp.attrib["meshdir"]
    for m in robot_root.findall("./asset/mesh[@file]"):
        fp = Path(m.attrib["file"])
        if not fp.is_absolute():
            m.set("file", (meshdir / fp).resolve().as_posix())

    scene_root = ET.parse(OFFICE_XML).getroot()
    _rewrite_asset_paths(scene_root)
    _tune_visual_for_eval(scene_root)
    opt = scene_root.find("option")
    if opt is not None:
        opt.set("timestep", "0.005")
        opt.set("integrator", "implicitfast")

    s_wb = scene_root.find("worldbody")
    s_asset = scene_root.find("asset")
    assert s_wb is not None and s_asset is not None
    _ensure_mats(s_asset)
    for b in list(s_wb.findall("body")):
        if b.get("name") == "robot_placeholder":
            s_wb.remove(b)

    door_info = add_latched_lever_door(
        s_wb, portal_key=portal_key, swing_mode=swing_mode, hinge_side=hinge_side,
        deadbolted=deadbolted, door_mass=door_mass, door_damping=door_damping,
        door_stiffness=door_stiffness, handle_z=handle_z,
    )
    if cutaway_visual:
        tmp_s = out_path.with_suffix(".scene_tmp.xml")
        tmp_s.parent.mkdir(parents=True, exist_ok=True)
        tmp_s.write_text(ET.tostring(scene_root, encoding="unicode"), encoding="utf-8")
        cut_p = _strip_ceil_for_cutaway(tmp_s)
        scene_root = ET.parse(cut_p).getroot()
        s_wb = scene_root.find("worldbody")
        s_asset = scene_root.find("asset")
        cut_p.unlink(missing_ok=True)
        tmp_s.unlink(missing_ok=True)

    _freeze_scene_euler_orientations(scene_root, mujoco)
    resolve_scene_asset_paths(scene_root, out_path)

    # Merge scene option/size/visual/assets/worldbody into robot_root.
    for tag in ("option", "size", "visual"):
        s_el = scene_root.find(tag)
        if s_el is not None:
            r_el = robot_root.find(tag)
            if r_el is not None:
                idx = list(robot_root).index(r_el)
                robot_root.remove(r_el)
                robot_root.insert(idx, copy.deepcopy(s_el))
            else:
                robot_root.insert(1, copy.deepcopy(s_el))

    r_asset = robot_root.find("asset")
    assert r_asset is not None and s_asset is not None
    existing_keys = {(c.tag, c.attrib.get("name")) for c in list(r_asset)}
    for child in list(s_asset):
        key = (child.tag, child.attrib.get("name"))
        if key not in existing_keys:
            r_asset.append(copy.deepcopy(child))
            existing_keys.add(key)

    r_wb = robot_root.find("worldbody")
    assert r_wb is not None and s_wb is not None
    for child in list(r_wb):
        if child.tag == "geom" and (child.get("name") in ("ground", "floor") or child.get("type") == "plane"):
            r_wb.remove(child)
    for child in list(s_wb):
        if child.tag == "body" and child.get("name") in ("robot_placeholder", "base_link"):
            continue
        r_wb.append(copy.deepcopy(child))

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(ET.tostring(robot_root, encoding="unicode"), encoding="utf-8")
    return out_path, door_info
