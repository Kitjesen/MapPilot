"""Focused regression tests for multi-geom contacts, fallback geometry keys, and wheel brake."""

from __future__ import annotations

import math
from pathlib import Path

import mujoco
import numpy as np
import pytest
import yaml
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence
from sim.scripts.mujoco.native_navigation_acceptance import _component_native_environment

pytestmark = [pytest.mark.sim]

ROOT = Path(__file__).resolve().parents[2]
CTS_POLICY = (
    ROOT
    / "sim/packages/controllers/doso/thunder_v4/cts_moe/policy/policy_locomotion_v0_0_14v_m1001.onnx"
)


def test_raised_floor_and_multi_geom_contacts() -> None:
    xml = """
    <mujoco>
      <worldbody>
        <geom name="srv_raised_floor" type="box" pos="0 0 -0.1" size="2 2 0.1"/>
        <geom name="srv_apron_e" type="box" pos="0.45 0 0.10" size="0.05 0.5 0.10"/>
        <geom name="ramp_post_2152" type="cylinder" pos="0.075 0.30 0.40" size="0.05 0.40"/>
        <body name="base_link" pos="0 0 0.25">
          <freejoint/>
          <geom name="torso" type="sphere" size="0.14"/>
          <body name="FR_wheel" pos="0.20 0 -0.145">
            <geom name="fr_wheel_g" type="sphere" size="0.10"/>
          </body>
        </body>
      </worldbody>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)

    # Rest wheel on srv_raised_floor only (clear of apron and post).
    data.qpos[0:3] = [0.0, 0.0, 0.245]
    mujoco.mj_forward(model, data)
    ev = _PhysicalMotionEvidence()
    ev.observe_contacts(model, data, base_body="base_link")
    assert ev.entity_contact_steps == 0
    assert ev.contacts_by_geom == {}

    # Simultaneously graze srv_apron_e (FR_wheel) and ramp_post_2152 (base_link).
    data.time = 12.5
    data.qpos[0:3] = [0.15, 0.14, 0.245]
    mujoco.mj_forward(model, data)
    ev.observe_contacts(model, data, base_body="base_link")
    assert ev.entity_contact_steps == 1
    assert set(ev.contacts_by_geom) == {"srv_apron_e", "ramp_post_2152"}
    assert ev.contacts_by_geom["srv_apron_e"]["steps"] == 1
    assert ev.contacts_by_geom["srv_apron_e"]["robot_bodies"] == ["FR_wheel"]
    assert ev.contacts_by_geom["ramp_post_2152"]["steps"] == 1
    assert ev.contacts_by_geom["ramp_post_2152"]["robot_bodies"] == ["base_link"]
    assert ev.contacts_by_geom["ramp_post_2152"]["first_sim_time_s"] == pytest.approx(12.5)
    assert ev.contacts_by_geom["ramp_post_2152"]["min_distance_m"] <= 0.0

    # Second step adds only the post hit while keeping first_contact_geom unchanged.
    first_geom = ev.first_contact_geom
    data.time = 13.0
    data.qpos[0:3] = [0.0, 0.14, 0.245]
    mujoco.mj_forward(model, data)
    ev.observe_contacts(model, data, base_body="base_link")
    assert ev.first_contact_geom == first_geom
    assert ev.entity_contact_steps == 2
    assert ev.contacts_by_geom["srv_apron_e"]["steps"] == 1
    assert ev.contacts_by_geom["ramp_post_2152"]["steps"] == 2
    assert ev.contacts_by_geom["ramp_post_2152"]["last_sim_time_s"] == pytest.approx(13.0)


def test_component_native_env_fallback_m_keys() -> None:
    robot_cfg = yaml.safe_load(
        (ROOT / "config/robots/doso/thunder_v4/robot.yaml").read_text(encoding="utf-8")
    ) or {}
    geom = dict(robot_cfg.get("geometry") or {})
    pkg_cfg = yaml.safe_load(
        (ROOT / "sim/packages/robots/doso/thunder_v4/robot.package.yaml").read_text(encoding="utf-8")
    ) or {}
    nav_geom = dict(pkg_cfg.get("navigation_geometry") or {})
    manifest = {
        "collision_geometry": {
            "vehicle_length_m": geom.get("vehicle_length", 1.0),
            "vehicle_width_m": geom.get("vehicle_width", 0.6),
            "collision_hard_margin_m": geom.get("collision_hard_margin", 0.05),
            "collision_cylinder_radius_m": nav_geom["collision_cylinder_radius_m"],
            "collision_cylinder_offset_m": nav_geom["collision_cylinder_offset_m"],
            "collision_clearance_below_m": nav_geom["collision_clearance_below_m"],
            "collision_clearance_above_m": nav_geom["collision_clearance_above_m"],
        }
    }
    env = _component_native_environment(manifest)
    assert float(env["LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M"]) == pytest.approx(0.32)
    assert float(env["LINGTU_NAV_COLLISION_CYLINDER_OFFSET_M"]) == pytest.approx(0.23)
    assert float(env["LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M"]) == pytest.approx(0.05)
    assert float(env["LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M"]) == pytest.approx(0.35)
    assert float(env["LINGTU_TELEOP_OBSTACLE_MARGIN_M"]) == pytest.approx(0.05)


def test_wheel_brake_holds_thunder_on_slope(tmp_path: Path) -> None:
    if not CTS_POLICY.is_file():
        pytest.skip("CTS MoE ONNX policy artifact not present")
    slope_xml = tmp_path / "slope_3_4deg.xml"
    # 3.43 deg (0.059928 rad) ramp matching office_floor_3000m2 srv_ramp.
    slope_xml.write_text(
        """
        <mujoco>
          <compiler angle="radian"/>
          <worldbody>
            <geom name="srv_ramp" type="box" pos="0 0 -0.10" euler="0 0.059928 0"
                  size="10 5 0.10" friction="1.0 0.005 0.0001"/>
          </worldbody>
        </mujoco>
        """,
        encoding="utf-8",
    )
    cfg = RobotConfig.default_thunder_v4()
    cfg.init_position = [0.0, 0.0, 0.0]
    engine = MuJoCoEngine(
        robot_config=cfg,
        headless=True,
        drive_mode="policy",
        initial_keyframe="v4_board_stand",
    )
    try:
        engine.load(str(slope_xml))
        if not engine.has_policy:
            engine.switch_policy(str(CTS_POLICY))
        engine.reset()
        # Let robot settle on the ramp under idle command so brake latches.
        for _ in range(50):
            engine.step(VelocityCommand(0.0, 0.0, 0.0))
        assert engine._wheel_brake_qpos_mj is not None
        p0 = np.asarray(engine.get_robot_state().position[:2], dtype=np.float64)
        for _ in range(250):  # 5.0 s at 50 Hz
            engine.step(VelocityCommand(0.0, 0.0, 0.0))
        p1 = np.asarray(engine.get_robot_state().position[:2], dtype=np.float64)
        assert math.hypot(float(p1[0] - p0[0]), float(p1[1] - p0[1])) < 0.05

        # Nonzero command releases brake immediately and moves forward.
        for _ in range(50):  # 1.0 s at 50 Hz
            engine.step(VelocityCommand(0.4, 0.0, 0.0))
        assert engine._wheel_brake_qpos_mj is None
        p2 = np.asarray(engine.get_robot_state().position[:2], dtype=np.float64)
        assert math.hypot(float(p2[0] - p1[0]), float(p2[1] - p1[1])) > 0.15
    finally:
        engine.close()
