from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.runtime.control import policy_loader
from sim.runtime.control.thunder import legacy_policy as thunder_legacy
from sim.scripts.mujoco import native_dds_sensors as sensors
from sim.scripts.mujoco import native_navigation_acceptance as acceptance
from sim.scripts.mujoco import native_navigation_video as navigation_video
from sim.scripts.mujoco import saved_map_plan_gate

from lingtu.assembly.config.maps import default_map_settings, mapd_environment

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("name", ["obstacle_5", "acceptance_box"])
def test_motion_log_records_scene_contacts(name):
    import mujoco
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    model = mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
      <geom name="{name}" type="box" pos="0 0 .4" size=".3 .3 .3"/>
      <body name="base_link" pos=".35 0 .4"><freejoint/>
        <geom name="robot" type="sphere" size=".1"/>
      </body></worldbody></mujoco>''')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 1
    recorded = sensors._acceptance_contacts(model, data)
    assert any(name in (r["geom1"], r["geom2"]) and r["distance_m"] < 0 for r in recorded)


def test_stair_evidence_requires_floor_and_real_model_restore():
    leg = {"goal": [5.9, 0.0, 1.15], "profile_sequence": ["stairs_up", "restore"]}
    limits = {"max_goal_height_error_m": 0.15}
    def event(requirement, profile):
        return {"task_id": "t", "requirement": requirement, "phase": "ready",
                "requested_profile": profile, "active_profile": profile}
    report = {"events": [event("stairs_up", "stairs.onnx"), event("restore", "flat.onnx")]}
    samples = [{"live": {"position_m": [5.9, 0.0, 1.15]}}]
    def evaluate():
        return acceptance._stair_leg_evidence(leg, samples, report, "t", "flat.onnx", limits)
    assert not evaluate()["blockers"]
    samples[0]["live"]["position_m"][2] = 0.4
    assert "goal_height_error" in evaluate()["blockers"]
    report["events"].pop()
    assert "profile_sequence_incomplete" in evaluate()["blockers"]
    report["events"] = [event("stairs_up", "flat.onnx"), event("restore", "flat.onnx")]
    assert "stair_model_did_not_change" in evaluate()["blockers"]


def test_stair_manifest_uses_unified_policy():
    import yaml

    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/stairs.json")
    controller = yaml.safe_load((ROOT / "sim/packages/controllers/doso/thunder_v4/cts_moe/controller.package.yaml")
                                .read_text(encoding="utf-8"))
    policy = controller["policy"]
    assert all(profile["artifact"] == policy["artifact"]
               and profile["manifest"] == policy["manifest"]
               for profile in policy["profiles"].values())
    assert manifest["goals"][0]["profile_sequence"] == ["stairs_up", "restore"]
    assert manifest["goals"][1]["profile_sequence"] == ["stairs_down", "restore"]


def test_stair_height_without_profile_sequence():
    leg = {"goal": [5.9, 0.0, 1.155]}
    limits = {"max_goal_height_error_m": 0.15}
    samples = [{"live": {"position_m": [5.9, 0.0, 0.465]}}]
    result = acceptance._stair_leg_evidence(leg, samples, {}, "t", "v39.onnx", limits)
    assert result["blockers"] == ["goal_height_error"]
    samples[0]["live"]["position_m"][2] = 1.155
    assert not acceptance._stair_leg_evidence(leg, samples, {}, "t", "v39.onnx", limits)["blockers"]


def test_multifloor_fixture_writes_real_stair_poi_records(tmp_path):
    count = saved_map_plan_gate._write_multifloor_stair_annotations(
        tmp_path, "multifloor_stack_3", 123
    )
    assert count == 2
    rows = (tmp_path / "pois.tsv").read_text(encoding="utf-8").splitlines()
    assert len(rows) == 2
    for row in rows:
        fields = row.split("\t")
        assert len(fields) == 8
        assert fields[0].startswith("stair:multifloor_l")
        tags = json.loads(fields[7])
        stair = tags["stair"]
        assert tags["schema_version"] == "lingtu.stair.v1"
        assert stair["content_epoch"] == 123
        assert stair["geometry"]["recognized"] is True
        assert len(stair["geometry"]["surfaces"]) == 19
        assert stair["geometry"]["surfaces"][0]["s_min"] == pytest.approx(-1.44)
        assert stair["geometry"]["surfaces"][-1]["s_max"] == pytest.approx(
            saved_map_plan_gate._multifloor_run_length(
                saved_map_plan_gate.stair_scene_profile("multifloor_stack_3")
            )
            + 1.44
        )


def test_dynamic_pedestrian_is_physical_visible_and_moves_in_sim_time(tmp_path):
    import mujoco
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    world = tmp_path / "world.xml"
    world.write_text('''<mujoco><worldbody>
      <geom name="ground" type="plane" size="10 10 .1"/>
      <body name="base_link" pos="0 0 .9"><freejoint/>
        <geom name="robot" type="sphere" size=".2"/>
      </body></worldbody></mujoco>''', encoding="utf-8")
    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/local_scan_pedestrian.json")
    manifest["dynamic_obstacle"].update(start_xyz=[2, -1, 0], end_xyz=[2, 1, 0], start_s=0, duration_s=2)
    scene, arguments = acceptance._prepare_dynamic_obstacle(manifest, world, tmp_path)
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    args = sensors._build_parser().parse_args(arguments)
    motion = sensors.LinearMocapMotion.attach(
        model, body_name=args.mocap_motion_body, start_xyz=(2, -1, 0),
        end_xyz=(2, 1, 0), start_s=args.mocap_motion_start_s,
        duration_s=args.mocap_motion_duration_s,
    )
    actor_id = model.body(args.mocap_motion_body).id
    motion.update(data, 1.0)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.xpos[actor_id], [2, 0, 0])
    hit = np.array([-1], dtype=np.int32)
    distance = mujoco.mj_ray(model, data, np.array([0., 0., .9]), np.array([1., 0., 0.]),
                            None, True, model.body("base_link").id, hit)
    assert distance == pytest.approx(1.7)
    assert model.geom(hit[0]).name == "acceptance_pedestrian__person"
    assert model.geom_contype[hit[0]] and model.geom_conaffinity[hit[0]]
    data.qpos[:3] = [2, 0, .9]
    mujoco.mj_forward(model, data)
    contacts = _PhysicalMotionEvidence()
    contacts.observe_contacts(model, data)
    assert contacts.entity_contact_steps == 1
    assert contacts.first_contact_geom == "acceptance_pedestrian__person"
    assert contacts.first_contact["robot_geom"] == "robot"
    assert contacts.first_contact["sim_time_s"] == data.time
    first_contact = contacts.first_contact.copy()
    data.time = 0.1
    contacts.observe_contacts(model, data)
    assert contacts.first_contact == first_contact
    motion.update(data, 2.0)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.xpos[actor_id], [2, 1, 0])


@pytest.mark.parametrize(("surface", "body", "geom"), [
    ("step_03", "FR_foot", "FR_wheel"),
    ("upper_landing", "left_wheel_link", "left_drive_wheel"),
    ("ground", "RL_foot", "RL_wheel"),
    ("floor_level_2", "FR_foot", "FR_wheel"),
    ("fw_r2_site_paving_1", "FR_foot", "FR_wheel"),
    ("road_spine", "FR_foot", "FR_wheel"),
    ("ramp", "FR_foot", "FR_wheel"),
    ("west_ramp", "FR_foot", "FR_wheel"),
    ("site_ramp_01", "FR_foot", "FR_wheel"),
    ("ground", "base_link", "front_support"),
    ("ground", "base_link", "rear_support"),
])
def test_physical_contact_allows_foot_and_wheel_tread_support(surface, body, geom):
    import mujoco
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    support = f'<geom name="{geom}" type="sphere" size=".1" pos="0 0 .195"/>'
    if body != "base_link":
        support = f'<body name="{body}">{support}</body>'
    surface_shape = 'type="plane" size="1 1 .05" pos="0 0 .1"' if surface == "ground" else (
        'type="box" size="1 1 .05" pos="0 0 .05"'
    )
    model = mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
      <geom name="{surface}" {surface_shape}/>
      <body name="base_link"><freejoint/>
        <geom name="robot_body" type="sphere" size=".1" pos="0 0 1"/>
        {support}
      </body></worldbody></mujoco>''')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon > 0
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 0
    assert evidence.first_contact is None


@pytest.mark.parametrize("roll", [0.0, 0.1, 0.3])
def test_physical_contact_allows_cylinder_wheel_on_landing(roll):
    import mujoco
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    wheel_z = .72 + .093 * math.cos(roll) + .025585 * math.sin(roll) - .001
    model = mujoco.MjModel.from_xml_string(f'''<mujoco><compiler angle="radian"/>
      <worldbody><geom name="upper_landing" type="box" size=".85 2.2 .36" pos="5.85 0 .36"/>
        <body name="base_link"><freejoint/>
          <geom name="robot_body" type="sphere" size=".1" pos="5.57 0 1.18"/>
          <body name="RL_foot"><geom name="RL_wheel" type="cylinder" size=".093 .025585"
            pos="5.92 -.166 {wheel_z}" euler="{math.pi / 2 - roll} 0 0"/></body>
        </body></worldbody></mujoco>''')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon > 0
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 0


def _recorded_box_contact(monkeypatch, *, point, robot_center, normal=(0, 0, -1),
                          surface="floor", body="RL_foot", rotation=None, size=(4, 1.5, .025), shape="box"):
    import mujoco

    part = '<geom name="recorded_wheel" type="cylinder" size=".093 .025585"/>'
    if body != "base_link":
        part = f'<body name="{body}">{part}</body>'
    model = mujoco.MjModel.from_xml_string(f'''<mujoco><compiler angle="radian"/>
      <worldbody><geom name="{surface}" type="{shape}" size="{' '.join(map(str, size))}" pos="3 0 -.025"/>
        <body name="base_link"><freejoint/>
          <geom name="robot_body" type="sphere" size=".1" pos="0 0 2"/>
          {part}
        </body></worldbody></mujoco>''')
    actual = mujoco.MjData(model)
    mujoco.mj_kinematics(model, actual)
    robot = model.geom("recorded_wheel").id
    env = model.geom(surface).id
    positions, rotations = actual.geom_xpos.copy(), actual.geom_xmat.copy()
    positions[robot] = robot_center
    if rotation is not None:
        rotations[env] = np.asarray(rotation).reshape(9)
    contact = SimpleNamespace(geom1=robot, geom2=env, dist=-.00010158559723795527,
                              pos=np.array(point), frame=np.r_[-np.array(normal), np.zeros(6)],
                              efc_address=58)
    data = SimpleNamespace(ncon=1, contact=[contact], time=11.24,
                           geom_xpos=positions, geom_xmat=rotations,
                           xpos=actual.xpos.copy(), qpos=actual.qpos.copy())
    force = np.array([62.53919222680619, -3.773571652451386, 12.698275453512396,
                      -.0017216891205928597, 0, 0])
    monkeypatch.setattr(mujoco, "mj_contactForce", lambda model, data, index, output: output.__setitem__(slice(None), force))
    return model, data, robot, env


def test_recorded_wheel_on_box_top_keeps_reverse_solver_normal_as_diagnostic(monkeypatch):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    # r5-point-clean: the floor top is z=0; side faces are over a metre away.
    model, data, robot, env = _recorded_box_contact(
        monkeypatch, point=(1.8837205873817573, .40041903573161797, .00004850691669992445),
        robot_center=(1.883640456770352, .39478082550722077, .09623083750485223),
        normal=(-.001003162299815205, .00017502682984687094, -.9999994815153702))
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 0
    assert evidence.support_normal_disagreements == 1
    first = evidence.first_support_normal_disagreement
    assert first["robot_geom"] == "recorded_wheel"
    assert first["normal_to_robot_xyz"][2] < 0
    assert first["raw_contact"]["normal_force_n"] == pytest.approx(62.53919222680619)
    assert first["raw_contact"]["qpos"] == data.qpos.tolist()
    assert first["raw_contact"]["geom1"]["position_m"] == data.geom_xpos[robot].tolist()
    assert first["raw_contact"]["geom2"]["rotation"] == data.geom_xmat[env].tolist()
    data.time += .1
    data.qpos[0] = .7
    evidence.observe_contacts(model, data)
    assert evidence.support_normal_disagreements == 2
    assert evidence.first_support_normal_disagreement is first
    assert first["sim_time_s"] == 11.24
    assert first["raw_contact"]["qpos"][0] == 0


@pytest.mark.parametrize(("point", "center", "body", "surface"), [
    ((7, 0, -.025), (7.1, 0, -.025), "RL_foot", "floor"),
    ((3, 0, -.05), (3, 0, -.15), "RL_foot", "floor"),
    ((3, 0, 0), (3, 0, -.01), "RL_foot", "floor"),
    ((3, 0, 0), (3, 0, .1), "base_link", "floor"),
    ((3, 0, 0), (3, 0, .1), "FR_calf", "floor"),
    ((3, 0, 0), (3, 0, .1), "RL_foot", "obstacle_box"),
])
def test_box_support_never_clears_side_bottom_body_or_unknown_surface(monkeypatch, point, center, body, surface):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    model, data, _, _ = _recorded_box_contact(
        monkeypatch, point=point, robot_center=center, normal=(0, 0, 1), body=body, surface=surface)
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 1
    assert evidence.first_contact["raw_contact"]["normal_force_n"] > 0


@pytest.mark.parametrize("normal_z", [-1, 1])
@pytest.mark.parametrize("shape", ["corner", "plane"])
def test_ambiguous_box_edges_and_other_geometries_keep_original_normal_rule(monkeypatch, normal_z, shape):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    model, data, _, _ = _recorded_box_contact(
        monkeypatch, point=(7, 0, 0) if shape == "corner" else (3, 0, -.025),
        robot_center=(7.1, 0, .1), normal=(0, 0, normal_z),
        shape="box" if shape == "corner" else "plane")
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == (normal_z < 0)
    assert evidence.support_normal_disagreements == 0


@pytest.mark.parametrize("pitch", [.3, math.pi / 2])
def test_box_support_uses_world_faces_and_equivalent_asset_axes(monkeypatch, pitch):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    c, s = math.cos(pitch), math.sin(pitch)
    rotation = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    # At 90 degrees, exchanging local X/Z extents preserves the exact world box.
    swapped = pitch == math.pi / 2
    normal = np.array([0, 0, 1]) if swapped else rotation[:, 2]
    point = np.array([3, 0, -.025]) + .025 * normal
    model, data, _, _ = _recorded_box_contact(
        monkeypatch, point=point, robot_center=point + .1 * normal,
        rotation=rotation, size=(.025, 1.5, 4) if swapped else (4, 1.5, .025))
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 0
    assert evidence.support_normal_disagreements == 1


@pytest.mark.parametrize("normal_z", [-1, 1])
def test_recorded_deck_edge_uses_solver_normal_within_penetration(monkeypatch, normal_z):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    model, data, _, _ = _recorded_box_contact(
        monkeypatch, point=(7 - 6.67225594e-8, 0, -1.757185819398853e-6),
        robot_center=(7.01027682635749, 0, .09551619755608186),
        normal=(0, 0, normal_z))
    data.contact[0].dist = -3.516904265852182e-6
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == (normal_z < 0)
    assert evidence.support_normal_disagreements == 0


@pytest.mark.parametrize(("surface", "body", "position"), [
    ("ground", "base_link", "0 0 .195"),
    ("step_03", "FR_calf", "0 0 .195"),
    ("step_03", "FR_foot", "-1.095 0 .05"),
    ("obstacle_box", "FR_foot", "0 0 .195"),
])
def test_physical_contact_detects_body_ground_and_foot_riser(surface, body, position):
    import mujoco
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    part = f'<geom name="contact_part" type="sphere" size=".1" pos="{position}"/>'
    if body != "base_link":
        part = f'<body name="{body}">{part}</body>'
    surface_shape = 'type="plane" size="1 1 .05" pos="0 0 .1"' if surface == "ground" else (
        'type="box" size="1 1 .05" pos="0 0 .05"'
    )
    model = mujoco.MjModel.from_xml_string(f'''<mujoco><worldbody>
      <geom name="{surface}" {surface_shape}/>
      <body name="base_link"><freejoint/>
        <geom name="robot_body" type="sphere" size=".1" pos="0 0 1"/>
        {part}
      </body></worldbody></mujoco>''')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    assert data.ncon > 0
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 1
    assert evidence.first_contact_geom == surface
    assert evidence.first_contact["robot_geom"] == "contact_part"
    assert evidence.first_contact["robot_body"] == body
    assert evidence.first_contact["normal_to_robot_xyz"][2] == pytest.approx(
        0.0 if position.startswith("-1.095") else 1.0,
    )


@pytest.mark.parametrize(("surface", "normal_z"), [
    ("step_01", 0.336),
    ("step_12", 0.448),
])
def test_step_top_edge_wheel_rollover_is_support_without_disagreement(
    monkeypatch, surface, normal_z,
):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    normal_x = -math.sqrt(1.0 - normal_z * normal_z)
    model, data, _, _ = _recorded_box_contact(
        monkeypatch,
        point=(-1.0 + 1e-4, 0.0, -1e-4),
        robot_center=(-1.05, 0.0, 0.06),
        normal=(normal_x, 0.0, normal_z),
        surface=surface,
        body="FR_foot",
    )
    data.contact[0].dist = -0.002
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 0
    assert evidence.support_normal_disagreements == 0
    assert evidence.first_contact is None


@pytest.mark.parametrize(("surface", "point", "robot_center", "normal", "body"), [
    # Head-on riser strike on step_stack_l1_01 (mid-riser, normal_z ~= 0, wheel below top).
    ("step_stack_l1_01", (-1.0, 0.0, -0.025), (-1.08, 0.0, -0.025), (-1.0, 0.0, 0.0), "FR_foot"),
    # Top-front edge strike with horizontal normal (normal_z ~= 0, wheel below top).
    ("step_stack_l1_01", (-1.0 + 1e-4, 0.0, -1e-4), (-1.08, 0.0, -0.01), (-1.0, 0.0, 0.0), "FR_foot"),
    # Edge contact with wheel center below step top plane fails condition (c).
    ("step_01", (-1.0 + 1e-4, 0.0, -1e-4), (-1.05, 0.0, -0.005), (-0.894, 0.0, 0.448), "FR_foot"),
    # Edge contact with normal_z <= 0.20 or downward normal fails condition (d).
    ("step_01", (-1.0 + 1e-4, 0.0, -1e-4), (-1.05, 0.0, 0.06), (-0.98, 0.0, 0.20), "FR_foot"),
    ("step_01", (-1.0 + 1e-4, 0.0, -1e-4), (-1.05, 0.0, 0.06), (0.0, 0.0, -0.448), "FR_foot"),
    # Non-support body parts (calf / base_link) remain collisions on step edges and ramps.
    ("step_01", (-1.0 + 1e-4, 0.0, -1e-4), (-1.05, 0.0, 0.06), (-0.894, 0.0, 0.448), "FR_calf"),
    ("ramp", (3.0, 0.0, 0.0), (3.0, 0.0, 0.1), (0.0, 0.0, 1.0), "base_link"),
    # Non-step box edges keep the strict normal_z > 0.5 rule.
    ("floor", (-1.0 + 1e-4, 0.0, -1e-4), (-1.05, 0.0, 0.06), (-0.894, 0.0, 0.448), "FR_foot"),
])
def test_step_edge_and_riser_negative_contacts_remain_collisions(
    monkeypatch, surface, point, robot_center, normal, body,
):
    from sim.scripts.mujoco.formal_feeder import _PhysicalMotionEvidence

    model, data, _, _ = _recorded_box_contact(
        monkeypatch,
        point=point,
        robot_center=robot_center,
        normal=normal,
        surface=surface,
        body=body,
    )
    data.contact[0].dist = -0.002
    evidence = _PhysicalMotionEvidence()
    evidence.observe_contacts(model, data)
    assert evidence.entity_contact_steps == 1
    assert evidence.first_contact_geom == surface


def test_nav_3d_course_ramp_slopes_upward_from_ground_to_raised_landing():
    import mujoco

    model = mujoco.MjModel.from_xml_path(
        str(ROOT / "sim/packages/worlds/nav_3d_course/physics/nav_3d_course.xml")
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ramp_id = model.geom("ramp").id
    pos = data.geom_xpos[ramp_id]
    rot = data.geom_xmat[ramp_id].reshape(3, 3)
    sx, _, sz = model.geom_size[ramp_id]
    west_top = pos + rot @ np.array([-sx, 0.0, sz])
    east_top = pos + rot @ np.array([sx, 0.0, sz])
    landing_id = model.geom("raised_landing").id
    landing_top_z = float(data.geom_xpos[landing_id][2] + model.geom_size[landing_id][2])
    assert west_top[0] == pytest.approx(15.7, abs=0.02)
    assert east_top[0] == pytest.approx(19.3, abs=0.02)
    assert west_top[2] == pytest.approx(0.0, abs=0.005)
    assert east_top[2] == pytest.approx(landing_top_z, abs=0.005)


def test_dynamic_acceptance_requires_actual_sensed_encounter_and_resumed_motion(tmp_path):
    manifest = {"dynamic_obstacle": {"enabled": True}, "start": [0, 0], "goal": [0, 4]}
    report = {"mocap_motion": {"motion_started": True, "motion_completed": True}}
    rows = []
    for actor_x, robot_y, speed, stopped in [(-1, .5, .4, False), (0, 1, 0, True), (1, 2, .4, False)]:
        rows.append({
            "driving": True, "x": 0, "y": robot_y,
            "mocap_pose": {"position_m": [actor_x, 2, 0]},
            "lidar_world": [[actor_x, 2, .9]], "input_gate": {"ready": True},
            "odom_prior_velocity": {"valid": True, "velocity_mps": [0, speed, 0]},
            "local_diagnostics": {"final_safety": {"stopped": stopped, "reason": "brake_blocked"}},
        })
    log = tmp_path / "motion.jsonl"

    def evaluate():
        log.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
        return acceptance._dynamic_obstacle_evidence(manifest, report, log)

    assert evaluate()["blockers"] == []
    assert evaluate()["avoidance"] == "obstacle_stop"
    # Planner-owned local_blocked* zero commands leave final_safety.stopped=False.
    rows[1]["local_diagnostics"] = {
        "near_field_stop": False,
        "reason": "local_blocked_replan",
        "final_safety": {"stopped": False, "reason": "zero_command"},
    }
    assert evaluate()["blockers"] == []
    assert evaluate()["avoidance"] == "obstacle_stop"
    # SCAN predictive yield holds zero velocity while prediction_count > 0.
    rows[1]["cmd"] = [0.0, 0.0, 0.0]
    rows[1]["local_diagnostics"] = {
        "near_field_stop": False,
        "prediction_count": 1,
        "reason": "spline_control_ready",
        "final_safety": {"stopped": False, "reason": "accepted"},
    }
    assert evaluate()["blockers"] == []
    assert evaluate()["avoidance"] == "obstacle_stop"
    rows[1]["cmd"] = [0.5, 0.0, 0.0]
    assert "dynamic_obstacle_avoidance_not_observed" in evaluate()["blockers"]
    rows[1]["cmd"] = [0.0, 0.0, 0.0]
    # Unrelated zero-speed rows without an obstacle stop reason must not pass.
    rows[1]["local_diagnostics"] = {
        "near_field_stop": False,
        "reason": "following",
        "final_safety": {"stopped": False, "reason": "zero_command"},
    }
    assert "dynamic_obstacle_avoidance_not_observed" in evaluate()["blockers"]
    rows[1]["local_diagnostics"] = {"final_safety": {"stopped": False, "reason": "brake_blocked"}}
    rows[1]["x"] = 0.4
    rows[1]["odom_prior_velocity"]["velocity_mps"] = [.1, .3, 0]
    assert "dynamic_obstacle_avoidance_not_observed" in evaluate()["blockers"]
    rows[1]["x"] = 0
    rows[1]["odom_prior_velocity"]["velocity_mps"] = [0, 0, 0]
    rows[1]["local_diagnostics"]["final_safety"]["stopped"] = True
    rows[-1]["y"] = 1
    assert "dynamic_obstacle_navigation_resume_missing" in evaluate()["blockers"]
    rows[-1]["y"] = 2
    for row in rows:
        row["mocap_pose"]["position_m"] = [20, 2, 0]
        row["lidar_world"] = [[20, 2, .9]]
    result = evaluate()
    assert "dynamic_obstacle_physical_motion_missing" in result["blockers"]
    assert "dynamic_obstacle_encounter_missing" in result["blockers"]
    for row in rows:
        row["lidar_world"] = []
    assert "dynamic_obstacle_lidar_observation_missing" in evaluate()["blockers"]


def test_product_goal_requires_physical_arrival_and_stop():
    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/scan_goal.json")
    motion = {"end_position_m": [56, 32, 0.5], "path_length_xy_m": 61,
              "net_displacement_xy_m": 59.9}
    live = {"complete": True, "entity_contact_steps": 0}
    stop = {"terminal_ack": True, "outcome": "zero_applied"}
    args = (manifest, motion, live, {"state": 4}, stop, 1.0)
    assert acceptance._product_goal_blockers(*args) == ([], 0.0)
    live["entity_contact_steps"] = 1
    assert "entity_collision_or_missing_evidence" in acceptance._product_goal_blockers(*args)[0]
    motion["net_displacement_xy_m"] = 2
    assert "insufficient_displacement" in acceptance._product_goal_blockers(*args)[0]


def test_round_trip_requires_each_leg_progress():
    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/stairs.json")
    manifest["goal_world"] = manifest["goals"][-1]["goal_world"]
    motion = {"end_position_m": [-1.0, 0.0, 0.465], "path_length_xy_m": 13.8,
              "net_displacement_xy_m": 0.0}
    contacts = {"complete": True, "entity_contact_steps": 0}
    stop = {"terminal_ack": True, "outcome": "zero_applied"}
    legs = [{"evidence": {"physical_goal_error_m": [6.9, 0.1]}},
            {"evidence": {"physical_goal_error_m": [6.8, 0.1]}}]
    args = (manifest, motion, contacts, {"state": 4}, stop, 1.0)
    assert not acceptance._product_goal_blockers(*args, legs)[0]
    legs[1]["evidence"]["physical_goal_error_m"] = [0.2, 0.1]
    assert "leg_1_insufficient_displacement" in acceptance._product_goal_blockers(*args, legs)[0]
    assert "leg_motion_evidence_missing" in acceptance._product_goal_blockers(*args, [])[0]


@pytest.mark.parametrize("state,expected", [
    ("NOT_REQUESTED", True), ("CONFIRMED", True), ("PENDING", False),
    ("FAILED", False), (None, False),
])
def test_leg_stop_ack_follows_request(state, expected):
    assert acceptance._stop_request_satisfied({"state": state}) is expected


def test_product_goal_reads_native_task_state():
    assert acceptance._product_goal_state({"state": 1}) == "PLANNING"
    assert acceptance._product_goal_state({"state": 2}) == "PATH_ACTIVE"
    assert acceptance._product_goal_state({"state": 3}) == "FAILED"
    assert acceptance._product_goal_state({"state": 4}) == "REACHED"
    assert acceptance._product_goal_state({}) == "NOT_SEEN"


@pytest.mark.parametrize("state", ["planning", "path_active", "reached", "failed", "cancelled", "paused"])
def test_product_goal_reads_gateway_native_state_without_using_public_enum(state):
    from gateway.navigation.tasks import project_navigation_goal_status

    status = project_navigation_goal_status({"state": state, "phase": state.upper()})
    assert acceptance._product_goal_state(status) == state.upper()


@pytest.mark.parametrize("terminal", ["reached", "failed", "cancelled"])
def test_attached_goal_polls_gateway_and_records_terminal_evidence(monkeypatch, tmp_path, terminal):
    from gateway.navigation.tasks import project_navigation_goal_status

    closed = []
    states = iter(["planning", "path_active", terminal])
    session = "test-product"
    task = "clicked-task"

    class Client:
        def __init__(self, *_):
            pass

        def send_map_goal(self, goal):
            assert goal == [1, 2, 0, 0]
            return {"task_id": task}

        def _request(self, path):
            assert path.endswith("/" + task)
            state = next(states)
            status = project_navigation_goal_status({
                "task_id": task, "state": state, "phase": state.upper(),
            })
            return {"found": True, "task_id": task, "status": status}

        def close(self):
            closed.append(True)

    common = {"native_product": {"product_session_id": session}}
    snapshots = {
        "nav.status.json": {**common, "stamp_s": 1000, "input_gate": {"ready": True},
                            "control_loop_health": {"ready": True, "healthy": True},
                            "motion_stop_evidence": {"state": "CONFIRMED", "confirmation_state": "confirmed"}},
        "slam.status.json": {**common, "snapshot_written_at_s": 1000, "stamp_s": 1000,
                             "has_odom": True, "state": "TRACKING", "odom_prior_enabled": False,
                             "map_odom_tf": {"valid": True}},
        "mujoco_feeder.live.json": {},
    }
    plan = SimpleNamespace(
        env="sim", product="nav", native_nav={"local_planner": "scan"},
        process=lambda _: SimpleNamespace(command=SimpleNamespace(argv=["ltlio"], env=[])),
    )
    monkeypatch.setattr(acceptance, "ViewerGoal", Client)
    monkeypatch.setattr(acceptance, "_load_json", lambda path: snapshots[path.name])
    monkeypatch.setattr(acceptance.time, "time", lambda: 1000.0)
    monkeypatch.setattr(acceptance.time, "sleep", lambda _: None)
    manifest = {"goal": [1, 2, 0, 0], "goal_world": [1, 2, 0, 0], "motion_duration_s": 5,
                "thresholds": {"min_input_gate_ready_fraction": 1.0}}
    out = tmp_path / "case"
    report = acceptance.run_attached_goal(plan, tmp_path / "run-plan.json", session, manifest, out)
    assert report["ok"] is (terminal == "reached")
    assert report["goal_status"]["native_state"] == terminal
    if terminal != "reached":
        assert "goal_not_reached" in report["blockers"]
    assert closed == [True]
    samples = json.loads((out / "samples.json").read_text())
    assert [sample["goal"]["native_state"] for sample in samples] == ["planning", "path_active", terminal]
    assert json.loads((out / "scenario.json").read_text())["ok"] is (terminal == "reached")


def test_attached_goal_sequence_stops_after_middle_terminal_and_keeps_leg_identity(
    monkeypatch, tmp_path
):
    from gateway.navigation.tasks import project_navigation_goal_status

    sent = []
    states = {"a": iter(["planning", "reached"]), "b": iter(["planning", "failed"])}
    task_ids = iter(["task-a", "task-b"])

    class Client:
        def __init__(self, *_):
            pass

        def send_map_goal(self, goal):
            sent.append(goal)
            return {"task_id": next(task_ids)}

        def _request(self, path):
            task_id = path.rsplit("/", 1)[-1]
            state = next(states[task_id[-1]])
            status = project_navigation_goal_status({
                "task_id": task_id, "state": state, "phase": state.upper(),
            })
            return {"found": True, "task_id": task_id, "status": status}

        def close(self):
            pass

    common = {"native_product": {"product_session_id": "session"}}
    snapshots = {
        "nav.status.json": {**common, "stamp_s": 1000, "input_gate": {"ready": True},
                            "control_loop_health": {"ready": True, "healthy": True},
                            "motion_stop_evidence": {"state": "CONFIRMED", "confirmation_state": "confirmed"}},
        "slam.status.json": {**common, "snapshot_written_at_s": 1000, "stamp_s": 1000,
                             "has_odom": True, "state": "TRACKING", "odom_prior_enabled": False,
                             "map_odom_tf": {"valid": True}},
        "mujoco_feeder.live.json": {"position_m": [61.0, 18.5, 0.0]},
    }
    plan = SimpleNamespace(
        env="sim", product="nav", native_nav={"local_planner": "scan"},
        process=lambda _: SimpleNamespace(command=SimpleNamespace(argv=["ltlio"], env=[])),
    )
    monkeypatch.setattr(acceptance, "ViewerGoal", Client)
    monkeypatch.setattr(acceptance, "_load_json", lambda path: snapshots[path.name])
    monkeypatch.setattr(acceptance.time, "time", lambda: 1000.0)
    monkeypatch.setattr(acceptance.time, "sleep", lambda _: None)
    manifest = {
        "goal": [61, 18.5, 0.45, 0], "goal_world": [61, 18.5, 0, 0], "motion_duration_s": 5,
        "goals": [
            {"id": "a", "goal": [61, 18.5, 0.45, 0], "goal_world": [61, 18.5, 0, 0]},
            {"id": "b", "goal": [61, 20.5, 0.45, 0], "goal_world": [61, 20.5, 0, 0]},
            {"id": "c", "goal": [61, 18.5, 0.45, 0], "goal_world": [61, 18.5, 0, 0]},
        ],
        "thresholds": {"min_input_gate_ready_fraction": 1.0},
    }
    report = acceptance.run_attached_goal(plan, tmp_path / "plan.json", "session", manifest, tmp_path / "out")
    assert sent == [[61, 18.5, 0.45, 0], [61, 20.5, 0.45, 0]]
    assert [leg["task_id"] for leg in report["legs"]] == ["task-a", "task-b"]
    assert report["legs"][1]["terminal"]["native_state"] == "failed"
    assert "leg_1_not_reached" in report["blockers"]


def test_attached_goal_sequence_all_reached_and_world_error_is_gated(monkeypatch, tmp_path):
    from gateway.navigation.tasks import project_navigation_goal_status

    current = [0]
    goals = [[61, 18.5, 0, 0], [61, 20.5, 0, 0], [61, 18.5, 0, 0]]

    class Client:
        def __init__(self, *_):
            pass

        def send_map_goal(self, _goal):
            task_id = f"task-{current[0]}"
            current[0] += 1
            return {"task_id": task_id}

        def _request(self, path):
            task_id = path.rsplit("/", 1)[-1]
            status = project_navigation_goal_status({
                "task_id": task_id, "state": "reached", "phase": "REACHED",
            })
            return {"found": True, "task_id": task_id, "status": status}

        def close(self):
            pass

    common = {"native_product": {"product_session_id": "session"}}
    snapshots = {
        "nav.status.json": {**common, "stamp_s": 1000, "input_gate": {"ready": True},
                            "control_loop_health": {"ready": True, "healthy": True},
                            "motion_stop_evidence": {"state": "CONFIRMED", "confirmation_state": "confirmed"}},
        "slam.status.json": {**common, "snapshot_written_at_s": 1000, "stamp_s": 1000,
                             "has_odom": True, "state": "TRACKING", "odom_prior_enabled": False,
                             "map_odom_tf": {"valid": True}},
        "mujoco_feeder.live.json": {},
    }
    def sample(*_args):
        target = goals[min(max(current[0] - 1, 0), 2)]
        return {"wall_s": 1000.0, "ready": True, "snapshot_current": True,
                "localization_ready": True, "nav": snapshots["nav.status.json"],
                "slam": snapshots["slam.status.json"], "live": {"position_m": target[:3]}}

    plan = SimpleNamespace(
        env="sim", product="nav", native_nav={"local_planner": "scan"},
        process=lambda _: SimpleNamespace(command=SimpleNamespace(argv=["ltlio"], env=[])),
    )
    monkeypatch.setattr(acceptance, "ViewerGoal", Client)
    monkeypatch.setattr(acceptance, "_product_runtime_sample", sample)
    monkeypatch.setattr(acceptance.time, "sleep", lambda _: None)
    manifest = {"goal": goals[0], "goal_world": goals[0], "motion_duration_s": 5,
                "goals": [{"id": str(i), "goal": goal, "goal_world": goal} for i, goal in enumerate(goals)],
                "thresholds": {"min_input_gate_ready_fraction": 1.0, "max_goal_error_m": 0.1}}
    report = acceptance.run_attached_goal(plan, tmp_path / "plan.json", "session", manifest, tmp_path / "ok")
    assert report["ok"] is True
    assert len(report["legs"]) == 3
    assert all(leg["terminal"]["native_state"] == "reached" for leg in report["legs"])

    bad_manifest = {**manifest, "goals": [
        *manifest["goals"][:2],
        {"id": "bad", "goal": goals[2], "goal_world": [61, 99.0, 0, 0]},
    ]}
    current[0] = 0
    bad = acceptance.run_attached_goal(plan, tmp_path / "plan.json", "session", bad_manifest, tmp_path / "bad")
    assert "leg_2_goal_error_above_threshold" in bad["blockers"]


@pytest.mark.parametrize("mode", ["dropout", "never_ready", "rejected"])
def test_attached_goal_waits_for_stable_input_once_and_preserves_failures(monkeypatch, tmp_path, mode):
    elapsed = [0.0]
    sent, closed = [], []

    def sample(*_):
        ready = mode != "never_ready" and elapsed[0] >= .2 and not .39 <= elapsed[0] <= .41
        return {"wall_s": elapsed[0], "ready": ready,
                "snapshot_current": True, "localization_ready": True,
                "nav": {"input_gate": {"ready": ready, "reason": "ready" if ready else "recovering"}},
                "slam": {"state": "TRACKING"}, "live": {}}

    class Client:
        def __init__(self, *_):
            pass

        def send_map_goal(self, _):
            sent.append(elapsed[0])
            assert elapsed[0] == pytest.approx(1.0)
            if mode == "rejected":
                raise RuntimeError("HTTP 409: recovering")
            return {"task_id": "task"}

        def _request(self, _):
            return {"found": True, "task_id": "task", "status": {
                "task_id": "task", "state": 5, "native_state": "reached",
            }}

        def close(self):
            closed.append(True)

    plan = SimpleNamespace(
        env="sim", product="nav", native_nav={"local_planner": "scan"},
        process=lambda _: SimpleNamespace(command=SimpleNamespace(argv=["ltlio"], env=[])),
    )
    monkeypatch.setattr(acceptance, "ViewerGoal", Client)
    monkeypatch.setattr(acceptance, "_product_runtime_sample", sample)
    monkeypatch.setattr(acceptance.time, "monotonic", lambda: elapsed[0])
    monkeypatch.setattr(acceptance.time, "sleep", lambda duration: elapsed.__setitem__(0, elapsed[0] + duration))
    manifest = {"goal": [1, 2, 0], "goal_world": [1, 2, 0], "motion_duration_s": 5,
                "thresholds": {"min_input_gate_ready_fraction": 1.0,
                               "startup_timeout_s": 1.4, "startup_ready_stable_s": .3}}
    out = tmp_path / "case"
    report = acceptance.run_attached_goal(plan, tmp_path / "plan.json", "session", manifest, out)
    assert closed == [True]
    assert len(sent) == (0 if mode == "never_ready" else 1)
    assert report["ok"] is (mode == "dropout")
    if mode == "never_ready":
        assert "RuntimeError:native_runtime_startup_timeout" in report["blockers"]
    elif mode == "rejected":
        assert "RuntimeError:HTTP 409: recovering" in report["blockers"]
    startup = json.loads((out / "startup_samples.json").read_text())
    assert len(startup) >= 6
    assert startup[0]["ready"] is False
    assert json.loads((out / "scenario.json").read_text())["ok"] is (mode == "dropout")


def _platform_os(name: str) -> SimpleNamespace:
    platform_os = SimpleNamespace(**vars(os))
    platform_os.name = name
    return platform_os


def test_navigation_acceptance_uses_current_thunder_mjcf() -> None:
    assert acceptance.DEFAULT_THUNDERV4_MJCF == (
        ROOT / "sim" / "packages" / "robots" / "doso" / "thunder_v4" / "mjcf" / "thunderv4.xml"
    )
    assert acceptance.DEFAULT_THUNDERV4_MJCF.is_file()


def test_native_map_identity_comes_from_selected_map_metadata(monkeypatch, tmp_path) -> None:
    map_dir = tmp_path / "building_map"
    map_dir.mkdir()
    session_root = tmp_path / "session"
    session_root.mkdir()
    metadata = map_dir / "metadata.json"
    metadata.write_text(
        json.dumps(
            {
                "map_name": "building",
                "frame_id": "map",
                "created_at": "12345",
            }
        ),
        encoding="utf-8",
    )
    for name in (
        "LINGTU_MAP_ID",
        "LINGTU_MAP_CONTENT_EPOCH",
        "LINGTU_MAP_FRAME",
        "LINGTU_PRODUCT_SESSION_ID",
    ):
        monkeypatch.delenv(name, raising=False)

    identity = acceptance._native_map_identity(
        paths={"map_dir": map_dir, "metadata": metadata},
        phase="motion",
        domain_id=228,
        session_root=session_root,
    )

    assert identity["LINGTU_MAP_ID"] == "building"
    assert identity["LINGTU_MAP_CONTENT_EPOCH"] == "12345"
    assert identity["LINGTU_MAP_FRAME"] == "map"
    assert identity["LINGTU_SESSION_ROOT"] == str(session_root.resolve())
    assert "LINGTU_EXPLORE_ROUTE" not in identity


def test_saved_map_build_does_not_activate(monkeypatch, tmp_path):
    commands = []
    monkeypatch.setattr(saved_map_plan_gate, "_mapctl_executable", lambda: Path("lingtu-mapctl"))
    monkeypatch.setattr(
        saved_map_plan_gate,
        "_run_json_process",
        lambda command, **_kwargs: commands.append(command) or {"success": True},
    )
    args = SimpleNamespace(
        build_timeout=5.0,
        free_dilation_cells=1,
        free_layers_above=1,
        resolution=0.1,
        support_dilation_cells=1,
    )

    result = saved_map_plan_gate._build_octomap_native(
        map_root=tmp_path,
        map_id="yard",
        args=args,
        scene_preset="default",
        lidar_map_source=False,
    )

    assert result["ok"] is True
    assert "--activate" not in commands[0]
    assert "--build-mode" not in commands[0]
    assert "--converter" not in commands[0]
    assert "--timeout-s" not in commands[0]


def test_asset_builder_locks_support_dilation(monkeypatch, tmp_path):
    monkeypatch.setattr(
        saved_map_plan_gate,
        "run_gate",
        lambda args: {
            "support_dilation_cells": args.support_dilation_cells,
            "build_timeout": args.build_timeout,
            "lidar_body_name": args.lidar_body_name,
            "lidar_site_name": args.lidar_site_name,
        },
    )

    result = acceptance._run_saved_map_asset_builder(
        {
            "scene_preset": "multifloor_stack_3",
            "map_source": "mujoco_lidar",
            "support_dilation_cells": 2,
            "build_timeout_s": 180.0,
        },
        tmp_path,
    )

    assert result["support_dilation_cells"] == 2
    assert result["build_timeout"] == pytest.approx(180.0)
    assert result["lidar_body_name"] == "lidar1_link"
    assert result["lidar_site_name"] == "lidar1_link_site"


def test_multifloor_global_guide_uses_stair_compatible_support_model():
    manifest = acceptance._load_manifest(
        ROOT / "config/acceptance/mujoco/multifloor.json"
    )
    constraints = manifest["planner_constraints"]

    assert manifest["start"] == [7.0, -0.8, 0.46, 3.141592653589793]
    # navd derives the global body from the SCAN collision cylinder.
    assert "robot_radius_m" not in constraints
    assert constraints["direct_support_only"] is False
    assert constraints["obstacle_clearance_radius_cells"] == 4


def test_multifloor_ground_is_visual_only():
    root = ET.fromstring(saved_map_plan_gate._stairs3d_scene_xml("multifloor_stack_3"))
    ground = root.find(".//geom[@name='ground_reference']")

    assert ground is not None
    assert ground.get("contype") == "0"
    assert ground.get("conaffinity") == "0"
    assert ground.get("group") == "5"

    grid = root.find(".//geom[@name='grid_x_l1_22']")
    assert grid is not None
    assert grid.get("contype") == "0"
    assert grid.get("conaffinity") == "0"


def test_multifloor_bridge_covers_floor_corner():
    root = ET.fromstring(saved_map_plan_gate._stairs3d_scene_xml("multifloor_stack_3"))
    floor = root.find(".//geom[@name='floor_level_1']")
    assert floor is not None
    assert float(floor.get("pos").split()[1]) + float(floor.get("size").split()[1]) >= 3.34
    bridge = root.find(".//geom[@name='floor_stair_bridge_bottom_l1']")
    assert bridge is not None
    x, y, _ = map(float, bridge.get("pos").split())
    hx, hy, _ = map(float, bridge.get("size").split())
    assert x - hx <= 1.912 <= x + hx
    assert y - hy <= 1.816 <= y + hy
    landing = root.find(".//geom[@name='floor_stair_bottom_l1']")
    assert landing is not None
    x, y, _ = map(float, landing.get("pos").split())
    hx, hy, _ = map(float, landing.get("size").split())
    assert x - hx <= 1.162 <= x + hx
    assert y - hy <= saved_map_plan_gate.MULTIFLOOR_FLOOR_Y_STEP_M + 1.75 + 0.9 <= y + hy


def test_multifloor_decks_are_continuous_except_stairwells():
    geoms = saved_map_plan_gate._stairs3d_geoms("multifloor_stack_3")
    decks = [g for g in geoms if g["name"].startswith("floor_level_")]
    for level in range(3):
        z = level * 1.8
        for x in (-0.5, 1.162, 1.912, 3.9, 7.8, 8.3):
            for y in (0.0, 1.816, 3.2, 5.202, 6.3, 8.5):
                opening = level > 0 and 1.55 < x < 7.55 and abs(
                    y - (level * saved_map_plan_gate.MULTIFLOOR_FLOOR_Y_STEP_M + 2.69)
                ) < 1.26
                supported = any(
                    abs(g["pos"][2] + g["size"][2] - z) < 1e-9
                    and abs(x - g["pos"][0]) <= g["size"][0]
                    and abs(y - g["pos"][1]) <= g["size"][1]
                    for g in decks
                )
                assert supported != opening, (level, x, y)
    for g in geoms:
        if g["name"].startswith("floor_stair_"):
            top = g["pos"][2] + g["size"][2]
            assert abs(top / 0.9 - round(top / 0.9)) < 1e-9


def test_multifloor_stair_flights_do_not_overlap():
    geoms = saved_map_plan_gate._stairs3d_geoms("multifloor_stack_3")
    first = next(g for g in geoms if g["name"] == "step_stack_l1_16")
    second = next(g for g in geoms if g["name"] == "step_stack_l2_01")
    assert second["pos"][1] - second["size"][1] > first["pos"][1] + first["size"][1]


def test_multifloor_perimeter_rails_are_not_step_over_support():
    root = ET.fromstring(saved_map_plan_gate._stairs3d_scene_xml("multifloor_stack_3"))
    for level in range(1, 4):
        for side in ("south", "north", "east", "west"):
            rail = root.find(f".//geom[@name='rail_level_{level}_{side}']")
            assert rail is not None
            assert float(rail.get("size").split()[2]) >= 0.45


def test_saved_map_lidar_collector_uses_current_engine_interface(monkeypatch, tmp_path):
    selected_mount = {}

    class Engine:
        sim_time = 0.0

        @staticmethod
        def get_lidar_backend_report():
            return {"active": "mujoco_lidar"}

        @staticmethod
        def set_robot_pose(_position, _orientation):
            return None

        @staticmethod
        def get_robot_state():
            return SimpleNamespace(position=[0.0, 0.0, 0.5])

        @staticmethod
        def get_lidar_points():
            return [[1.0, 0.0, 0.5, 1.0]]

        @staticmethod
        def step(_command):
            return SimpleNamespace(position=[0.0, 0.0, 0.5])

        @staticmethod
        def close():
            return None

    def build_engine(
        *,
        world,
        drive_mode,
        start,
        mujoco_memory,
        mid360_pattern,
        mid360_samples_per_frame,
        lidar_backend,
        lidar_body_name,
        lidar_site_name,
        mujoco_lidar_backend,
        require_product_lidar_backend,
    ):
        selected_mount.update(body=lidar_body_name, site=lidar_site_name)
        return Engine()

    monkeypatch.setattr("drivers.sim.mujoco.runtime.build_engine", build_engine)
    points, report = saved_map_plan_gate.collect_mujoco_lidar_points(
        tmp_path / "scene.xml",
        start=[0.0, 0.0, 0.5, 0.0],
        scans=1,
        duration_s=0.1,
        timeout_s=1.0,
        vx=0.0,
        wz=0.0,
        publish_hz=10.0,
        mid360_pattern=tmp_path / "pattern.csv",
        mid360_samples_per_frame=100,
        lidar_backend="mujoco_lidar",
        lidar_body_name="lidar1_link",
        lidar_site_name="lidar1_link_site",
        mujoco_lidar_backend="cpu",
        allow_legacy_lidar_fallback=False,
        mujoco_memory="64M",
        mapping_trajectory=[[0.0, 0.0, 0.5, 0.0]],
    )

    assert report["ok"] is True
    assert points == [(1.0, 0.0, 0.5)]
    assert selected_mount == {"body": "lidar1_link", "site": "lidar1_link_site"}


@pytest.mark.parametrize(
    ("missing_second", "synthetic_support", "stale_patch", "timeout_early"),
    [(False, False, False, False), (True, False, False, False),
     (False, True, False, False), (False, False, True, False),
     (False, False, False, True)],
)
def test_saved_map_lidar_rays_keep_measured_origin_and_bundle_completeness(
    monkeypatch, tmp_path, missing_second, synthetic_support, stale_patch, timeout_early
):
    from contextlib import contextmanager

    import mujoco

    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><site name="lidar_site" pos="0.2 -0.1 0.5"/>'
        '</worldbody></mujoco>'
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    class Engine:
        sim_time = 0.0
        calls = 0

        def get_lidar_backend_report(self):
            return {"active": "mujoco_lidar"}

        def set_robot_pose(self, _position, _orientation):
            pass

        def get_robot_state(self):
            return SimpleNamespace(position=[0.0, 0.0, 0.5])

        def get_lidar_points(self):
            self.calls += 1
            if missing_second and self.calls == 2:
                return np.empty((0, 4))
            return np.asarray([[1.0, 0.0, 0.5, 1.0], [9.0, 0.0, 0.5, 1.0]])

        @contextmanager
        def measurement_state(self):
            yield model, data

        def step(self, _command):
            return self.get_robot_state()

        def close(self):
            pass

    if synthetic_support or stale_patch:
        (tmp_path / "patch_bundle.manifest").write_text("LINGTU_PATCH_BUNDLE_V1\ncomplete 1\n")
    if stale_patch:
        (tmp_path / "patches").mkdir()
        (tmp_path / "patches" / "9.pcd").write_text("old scan")
    if timeout_early:
        times = iter([0.0, 0.0, 2.0])
        monkeypatch.setattr(saved_map_plan_gate, "time", SimpleNamespace(time=lambda: next(times, 2.0)))
    monkeypatch.setattr("drivers.sim.mujoco.runtime.build_engine", lambda **_kwargs: Engine())
    points, report = saved_map_plan_gate.collect_mujoco_lidar_points(
        tmp_path / "scene.xml", scans=2, duration_s=0.0, timeout_s=1.0,
        vx=0.0, wz=0.0, publish_hz=10.0, mid360_pattern=tmp_path / "pattern.npy",
        mid360_samples_per_frame=100, lidar_backend="mujoco_lidar", lidar_body_name="base_link",
        lidar_site_name="lidar_site", mujoco_lidar_backend="cpu",
        allow_legacy_lidar_fallback=False, mujoco_memory="64M",
        mapping_trajectory=[[0, 0, .5, 0], [1, 0, .5, 0]], saved_scan_dir=tmp_path,
        trajectory_support_radius_m=0.1 if synthetic_support else 0.0,
        scene_clip={"length": 3.0, "width": 1.8},
    )

    assert points
    if synthetic_support:
        assert report["trajectory_support_point_count"] > 0
        assert report["saved_ray_frame_count"] == 0
        assert report["saved_ray_complete"] is False
        assert "complete 0\n" in (tmp_path / "patch_bundle.manifest").read_text()
        return

    expected_frames = 1 if missing_second or timeout_early else 2
    assert report["saved_ray_frame_count"] == expected_frames
    assert report["saved_ray_complete"] is (not missing_second and not stale_patch and not timeout_early)
    assert report["saved_ray_endpoint_count"] == expected_frames
    pose = (tmp_path / "poses.txt").read_text().splitlines()[0].split()
    assert pose[0] == "0.pcd"
    assert [float(value) for value in pose[1:4]] == pytest.approx([.2, -.1, .5])
    point = (tmp_path / "patches" / "0.pcd").read_text().split("DATA ascii\n")[1].splitlines()
    assert len(point) == 1
    assert [float(value) for value in point[0].split()] == pytest.approx([.8, .1, 0])
    manifest = (tmp_path / "patch_bundle.manifest").read_text()
    assert f"complete {int(not missing_second and not stale_patch and not timeout_early)}\n" in manifest
    assert f"dropped_count {int(missing_second)}\n" in manifest


class _FakeOnnxSession:
    def __init__(self, input_dim: int) -> None:
        self._input = SimpleNamespace(name="obs", shape=[1, input_dim])
        self._output = SimpleNamespace(name="actions", shape=[1, 16])

    def get_modelmeta(self):
        return SimpleNamespace(custom_metadata_map={})

    def get_inputs(self):
        return [self._input]

    def get_outputs(self):
        return [self._output]


def test_motion_arm_is_acknowledged_before_navigation_commands(monkeypatch, tmp_path):
    arm_file = tmp_path / "motion_arm.json"
    status_file = tmp_path / "motion_arm_status.json"

    class Sensor:
        @staticmethod
        def poll():
            return None

    def acknowledge(_delay_s: float) -> None:
        acceptance._write_json(status_file, {"state": "armed"})

    monkeypatch.setattr(acceptance.time, "sleep", acknowledge)
    result = acceptance._arm_mujoco_motion(
        arm_file=arm_file,
        status_file=status_file,
        token="run-token",
        domain_id=227,
        scenario="scan:motion:227",
        sensor=Sensor(),
    )

    payload = json.loads(arm_file.read_text(encoding="utf-8"))
    assert result["state"] == "armed"
    assert payload == {
        "schema": "lingtu.mujoco.external_arm.v1",
        "arm": True,
        "token": "run-token",
        "domain_id": 227,
        "scenario": "scan:motion:227",
    }


def test_onnx_policy_runner_is_selected_from_input_contract_not_directory(monkeypatch, tmp_path):
    created_options = []

    class SessionOptions:
        def __init__(self):
            self.intra_op_num_threads = 0
            self.inter_op_num_threads = 0
            self.execution_mode = None

    def make_session(*_args, **kwargs):
        created_options.append(kwargs["sess_options"])
        return next(sessions)

    sessions = iter([_FakeOnnxSession(285), _FakeOnnxSession(57)])
    monkeypatch.setitem(
        sys.modules,
        "onnxruntime",
        SimpleNamespace(
            ExecutionMode=SimpleNamespace(ORT_SEQUENTIAL="sequential"),
            InferenceSession=make_session,
            SessionOptions=SessionOptions,
        ),
    )
    policy_dir = tmp_path / "thunderv4" / "policy"
    policy_dir.mkdir(parents=True)

    history_runner = policy_loader.load_policy(
        str(policy_dir / "history.onnx"), cpu_threads=2
    )
    frame_runner = policy_loader.load_policy(
        str(policy_dir / "frame.onnx"), cpu_threads=2
    )

    assert isinstance(history_runner, thunder_legacy.HistoryPolicy)
    assert history_runner.history.maxlen == 5
    assert history_runner.run_at_idle is False
    assert history_runner.zero_wheels_at_idle is True
    assert isinstance(frame_runner, thunder_legacy.OnnxPolicy)
    assert len(created_options) == 2
    assert all(options.intra_op_num_threads == 2 for options in created_options)
    assert all(options.inter_op_num_threads == 1 for options in created_options)
    assert all(options.execution_mode == "sequential" for options in created_options)


def test_cpp_driver_bridge_consumes_canonical_typed_dds_topic():
    source = (ROOT / "sim" / "adapters" / "dds" / "mujoco_driver_bridge.cpp").read_text(
        encoding="utf-8"
    )
    protocol = (
        ROOT / "sim" / "adapters" / "dds" / "mujoco_driver_bridge_protocol.cpp"
    ).read_text(encoding="utf-8")
    cmake = (ROOT / "sim" / "adapters" / "dds" / "CMakeLists.txt").read_text(encoding="utf-8")

    assert "lingtu::message::kNavCmdVel" in source
    assert "lingtu_dds_FinalVelocityCommand_desc" in source
    assert "lingtu_dds_TwistStamped_desc" not in source
    assert "static_cast<const lingtu_dds_FinalVelocityCommand *>" in source
    assert "qos_for_topic(command_contract.dds_topic)" in source
    assert "LT_DRIVER_COMMAND_V2" in protocol
    assert "src/message/idl/messages.idl" in cmake
    assert "add_executable(lingtu_mujoco_driver_bridge" in cmake


def test_cpp_driver_bridge_timestamps_command_after_dds_take():
    source = (ROOT / "sim" / "adapters" / "dds" / "mujoco_driver_bridge.cpp").read_text(
        encoding="utf-8"
    )

    take_latest = source.split("std::optional<NavCommand> takeLatest()", 1)[1].split(
        "void publishControlState", 1
    )[0]
    assert take_latest.index("dds_take(command_reader_") < take_latest.index(
        "const auto arrival_time = bridgeNow()"
    )
    assert "takeLatest(command_arrival)" not in source



def test_cpp_driver_bridge_control_state_is_derived_from_physical_bridge_status():
    source = (ROOT / "sim" / "adapters" / "dds" / "mujoco_driver_bridge.cpp").read_text(
        encoding="utf-8"
    )

    assert "lingtu::message::kDriverControlState" in source
    assert "lingtu_dds_DriverControlState_desc" in source
    assert "message.ready = status.ready" in source
    assert "message.lease_valid = status.lease_valid" in source
    assert "message.accepted_sequence = status.accepted_sequence" in source
    assert "checked(dds_write(state_writer_, &message)" in source
    assert "message.ready = true" not in source
    assert "message.zero_output = status.zero_output" in source


def test_native_navigation_phase_timeout_includes_wsl_shutdown_grace():
    assert acceptance._phase_runtime_timeout_s(20.0, 120.0) == pytest.approx(140.0)
    assert acceptance._phase_runtime_timeout_s(20.0, 10.0) == pytest.approx(80.0)
    assert acceptance._phase_runtime_timeout_s(
        20.0,
        10.0,
        realtime_factor=0.5,
    ) == pytest.approx(100.0)


def test_native_navigation_resume_waits_for_control_loop_recovery(monkeypatch):
    replies = iter(
        [
            {
                "returncode": 1,
                "stdout": "",
                "stderr": "loop_hold",
            },
            {"returncode": 0, "stdout": "accepted", "stderr": ""},
        ]
    )
    monkeypatch.setattr(acceptance, "_resume_command", lambda *_args, **_kwargs: next(replies))
    monkeypatch.setattr(acceptance.time, "sleep", lambda _seconds: None)

    result = acceptance._resume_when_ready(Path("nav_control"), 220, 3.0)

    assert result["returncode"] == 0
    assert len(result["attempts"]) == 2


@pytest.mark.parametrize(("ok", "expected_exit"), ((True, 0), (False, 1)))
def test_native_navigation_runner_accepts_dispatcher_strict_argument(
    monkeypatch: pytest.MonkeyPatch,
    capsys: pytest.CaptureFixture[str],
    ok: bool,
    expected_exit: int,
) -> None:
    def run(args) -> dict[str, object]:
        assert args.strict is True
        assert args.preflight_only is True
        return {
            "ok": ok,
            "evidence_scope": "preflight",
            "product_acceptance_passed": False,
        }

    monkeypatch.setattr(acceptance, "run", run)

    assert acceptance.main(["--strict", "--preflight-only"]) == expected_exit
    report = json.loads(capsys.readouterr().out)
    assert report["product_acceptance_passed"] is False


def test_local_planner_manifests_share_one_truth_lidar_baseline() -> None:
    scan = acceptance._load_manifest(
        ROOT
        / "config"
        / "acceptance"
        / "mujoco"
        / "local_scan.json"
    )
    assert scan["product_contract"]["product"] == "nav"
    assert scan["navigation_runtime"]["local_planner"] == "scan"
    assert scan["windows_cpu_isolation"] is True
    assert scan["windows_navigation_physical_cores"] == 3
    assert scan["start"] == [3.0, 4.0, 0.6, 0.0]
    assert scan["navigation_runtime"]["path_follower_max_speed_mps"] == 1.0
    assert scan["slam_runtime"]["provider"] == "mujoco_navigation_fixture"
    assert scan["driver_runtime"]["heartbeat_timeout_ms"] == 10000
    assert scan["driver_runtime"]["apply_timeout_ms"] == 30000
    assert scan["paths"]["slam_config"] == (
        "src/localization/ltlio/config/sim_mid360.yaml"
    )
    for field in (
        "publish_hz",
        "imu_hz",
        "publish_odom_prior",
        "scan_time_profile",
        "mid360_samples_per_frame",
        "physics_timestep_s",
        "physics_integrator",
        "publisher_write_mode",
    ):
        assert field in scan["sensor_runtime"]
    assert scan["sensor_runtime"]["publish_odom_prior"] is True
    assert scan["sensor_runtime"]["scan_time_profile"] == "instantaneous"
    assert scan["sensor_runtime"]["mid360_samples_per_frame"] == 4000
    assert scan["sensor_runtime"]["physics_timestep_s"] == 0.005
    assert scan["sensor_runtime"]["physics_integrator"] == "euler"
    assert scan["sensor_runtime"]["publisher_write_mode"] == "async_fifo"
    assert scan["thresholds"]["min_mujoco_truth_peak_xy_speed_mps"] == 0.9

    assert scan["thresholds"]["require_traversability"] is False
    assert scan["navigation_runtime"]["use_traversability_cost"] is False
    assert scan["asset_builder"] == {
        "kind": "saved_map_plan_gate",
        "scene_preset": "industrial_park",
        "length": 60.0,
        "width": 40.0,
        "spacing": 0.1,
        "hits_per_cell": 2,
        "resolution": 0.2,
        "map_source": "synthetic_hits",
    }
    assert scan["paths"]["path_library"] is None
    assert "rt/maps/local_collision" in scan["contracts"]["navigation_inputs"]
    assert "rt/nav/traversability" not in scan["contracts"]["navigation_inputs"]
    assert scan["contracts"]["terrain_output"] is None
    assert acceptance._path_library_args("scan", Path("navd"), {}) == ()

    sensor_args = acceptance._sensor_runtime_args(scan)
    assert "--publish-odom-prior" in sensor_args
    assert sensor_args[sensor_args.index("--scan-time-profile") + 1] == "instantaneous"
    assert sensor_args[sensor_args.index("--mid360-samples-per-frame") + 1] == "4000"
    assert sensor_args[sensor_args.index("--publisher-write-mode") + 1] == "async_fifo"

    follower_args = acceptance._path_follower_args(scan["navigation_runtime"])
    assert "--path-follower-goal-tolerance-m" not in follower_args
    assert follower_args[follower_args.index("--path-follower-max-speed-mps") + 1] == "1.0"
    assert follower_args[follower_args.index("--path-follower-max-accel-mps2") + 1] == "1.0"
    assert follower_args[follower_args.index("--path-follower-max-yaw-rate-rad-s") + 1] == "0.8"
    assert follower_args[follower_args.index("--path-follower-heading-align-enter-rad") + 1] == "1.0"
    assert follower_args[follower_args.index("--path-follower-heading-align-exit-rad") + 1] == "0.5"
    assert acceptance._mujoco_truth_speed_blocker(
        {"mujoco_truth_velocity": {"max_xy_speed_mps": 0.89}},
        scan["thresholds"],
    ) == "mujoco_truth_peak_xy_speed_below_threshold"
    assert acceptance._mujoco_truth_speed_blocker(
        {"mujoco_truth_velocity": {"max_xy_speed_mps": 0.91}},
        scan["thresholds"],
    ) is None


def test_scan_safety_contract_uses_map_collision_instead_of_raw_cloud() -> None:
    evidence = acceptance.NativeEvidence(
        last_nav={
            "control_mode": "autonomy",
            "check_obstacle": True,
            "local_planner": "scan",
            "input_gate": {
                "require_odom": True,
                "require_cloud": False,
                "require_localization_health": True,
            },
            "local_map": {"collision": {"complete": True, "generation": 1}},
        }
    )

    _, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={"require_navigation_safety_contracts": True},
        evidence=evidence,
        sensor_report={},
        goal=[0.0, 0.0, 0.0, 0.0],
    )

    assert "stale_fail_safe_contract_missing:require_cloud" not in blockers
    assert "stale_fail_safe_contract_missing:map_collision" not in blockers
    assert "terrain_cost_not_enabled" not in blockers
    assert "stale_fail_safe_contract_missing:require_traversability" not in blockers
    # Standalone traversability publication/cloud checks remain enforced when require_traversability=True.
    assert "registered_cloud_not_consumed_by_traversability" in blockers
    assert "traversability_not_published" in blockers


def test_non_scan_safety_contract_still_requires_nav_traversability_cost() -> None:
    evidence = acceptance.NativeEvidence(
        max_registered_clouds=4,
        max_traversability_published=4,
        last_nav={
            "control_mode": "autonomy",
            "check_obstacle": True,
            "local_planner": "cmu",
            "use_traversability_cost": False,
            "input_gate": {
                "require_odom": True,
                "require_localization_health": True,
                "require_traversability": False,
            },
            "local_map": {"collision": {"complete": True, "generation": 1}},
        },
    )

    _, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={"require_navigation_safety_contracts": True, "require_traversability": True},
        evidence=evidence,
        sensor_report={},
        goal=[0.0, 0.0, 0.0, 0.0],
    )

    assert "terrain_cost_not_enabled" in blockers
    assert "stale_fail_safe_contract_missing:require_traversability" in blockers


def test_scan_acceptance_gives_navd_three_whole_cores_and_keeps_support_disjoint() -> None:
    topology = acceptance.WindowsCpuTopology(
        cores=(
            acceptance.WindowsPhysicalCore(0, 0, 0b0000000011, 2),
            acceptance.WindowsPhysicalCore(1, 0, 0b0000001100, 2),
            acceptance.WindowsPhysicalCore(2, 0, 0b0000110000, 1),
            acceptance.WindowsPhysicalCore(3, 0, 0b0011000000, 1),
            acceptance.WindowsPhysicalCore(4, 0, 0b1100000000, 0),
        )
    )
    plan = acceptance.WindowsCpuIsolationPlan(
        processor_group=0,
        mujoco_core_id=0,
        owner_core_id=1,
        unreal_core_ids=(2, 3, 4),
        mujoco_affinity_mask=0b0000000011,
        owner_thread_affinity_mask=0b0000001100,
        unreal_affinity_mask=0b1111110000,
    )

    nav_mask, support_mask = acceptance._navigation_affinity_masks(plan, topology, 3)

    assert nav_mask == 0b0011111100
    assert support_mask == 0b1100000011
    assert nav_mask & support_mask == 0


def test_manifest_loader_reports_invalid_manifest(tmp_path: Path) -> None:
    manifest = tmp_path / "invalid.json"
    manifest.write_text("{", encoding="utf-8")

    with pytest.raises(ValueError, match="invalid acceptance manifest"):
        acceptance._load_manifest(manifest)


def test_native_navigation_cli_cannot_override_manifest_local_planner() -> None:
    with pytest.raises(SystemExit) as failure:
        acceptance.main(["--local-planner", "scan", "--preflight-only"])

    assert failure.value.code == 2


def test_binary_candidate_resolver_rejects_noncanonical_windows_exe():
    candidates = [
        "build/nav-cpp/linux-aarch64/navd",
        "build/nav-cpp/windows-x64-nav-endpoint-root-d/Release/navd.exe",
    ]

    assert acceptance._ordered_binary_candidates(candidates, platform_name="nt") == [
        "build/nav-cpp/linux-aarch64/navd",
    ]


def test_binary_candidate_resolver_windows_ignores_existing_retired_root_d_exe(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    retired = (
        tmp_path
        / "build/nav-cpp/windows-x64-nav-endpoint-root-d/Release/navd.exe"
    )
    canonical = tmp_path / "build/nav-cpp/windows-x64-nav-endpoint/Release/navd.exe"
    retired.parent.mkdir(parents=True)
    canonical.parent.mkdir(parents=True)
    retired.write_bytes(b"retired")
    canonical.write_bytes(b"canonical")
    monkeypatch.setattr(acceptance, "ROOT", tmp_path)
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))

    resolved = acceptance._resolve_binary(
        {
            "candidates": [
                retired.relative_to(tmp_path).as_posix(),
                canonical.relative_to(tmp_path).as_posix(),
            ]
        }
    )

    assert resolved == canonical.resolve()


def test_run_plan_binding_replaces_component_candidates_and_env_override(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    artifact = tmp_path / "build/root-d/navd.exe"
    artifact.parent.mkdir(parents=True)
    artifact.write_bytes(b"run-plan-navd")
    relative = artifact.relative_to(tmp_path).as_posix()
    command = SimpleNamespace(
        artifact=SimpleNamespace(
            path=relative,
        )
    )
    plan = SimpleNamespace(
        processes=(SimpleNamespace(name="nav_runtime", command=command),)
    )
    manifest = {
        "binaries": {
            "navigation": {
                "env": "LINGTU_MUJOCO_NAV_BIN",
                "candidates": ["build/old/navd.exe"],
            }
        }
    }
    monkeypatch.setattr(acceptance, "ROOT", tmp_path)

    bindings = acceptance._bind_manifest_binaries_to_run_plan(manifest, plan)

    assert manifest["binaries"]["navigation"] == {"candidates": [relative]}
    assert bindings == {
        "navigation": {
            "path": str(artifact.resolve()),
            "process": "nav_runtime",
        }
    }


def test_run_plan_scan_backend_is_the_local_planner() -> None:
    plan = SimpleNamespace(native_nav={"local_planner": "scan"}, processes=())
    manifest = {"binaries": {}}

    acceptance._bind_manifest_binaries_to_run_plan(manifest, plan)

    assert acceptance._local_planner_backend(manifest) == "scan"


def test_scan_mapd_launch_uses_run_plan_collision_profile(tmp_path: Path) -> None:
    environment = mapd_environment(
        default_map_settings(),
        {
            "LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan",
            "LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M": "0.4",
            "LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M": "0.25",
            "LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M": "0.35",
        }
    )

    command, process_environment = acceptance._native_mapd_launch(
        binary=Path("mapd.exe"),
        domain_id=227,
        status_file=tmp_path / "mapd.json",
        map_root=tmp_path,
        runtime={},
        environment=environment,
    )

    assert "--max-collision-snapshot-points" not in command
    if command[0] == "env":
        process_environment = dict(item.split("=", 1) for item in command[1:] if "=" in item)
    assert process_environment["LINGTU_MAPD_OCCUPANCY_RESOLUTION_M"] == "0.05"
    assert process_environment["LINGTU_MAPD_OCCUPANCY_SIZE_X"] == "200"
    assert process_environment["LINGTU_MAPD_OCCUPANCY_SIZE_Y"] == "200"
    assert process_environment["LINGTU_MAPD_OCCUPANCY_SIZE_Z"] == "100"
    assert process_environment["LINGTU_MAPD_OCCUPANCY_RAY_M"] == "5"
    assert process_environment["LINGTU_MAPD_INFLATION_RADIUS_M"] == "0.4"
    assert process_environment["LINGTU_MAPD_INFLATION_Z_UP_M"] == "0.25"
    assert process_environment["LINGTU_MAPD_INFLATION_Z_DOWN_M"] == "0.35"
    assert mapd_environment(default_map_settings(), {})[
        "LINGTU_MAPD_INFLATION_RADIUS_M"
    ] == "0.25"


def test_scan_mapd_profile_rejects_missing_run_plan_geometry() -> None:
    with pytest.raises(
        ValueError,
        match="SCAN requires LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M",
    ):
        mapd_environment(default_map_settings(), {"LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan"})


def test_standalone_pedestrian_fixture_supplies_shared_collision_geometry() -> None:
    manifest = acceptance._load_manifest(
        acceptance.ROOT / "config/acceptance/mujoco/local_scan_pedestrian.json"
    )
    environment = acceptance._component_native_environment(manifest)
    environment["LINGTU_NAV_LOCAL_PLANNER_BACKEND"] = "scan"
    profile = mapd_environment(default_map_settings(), environment)

    assert profile["LINGTU_MAPD_INFLATION_RADIUS_M"] == "0.4"
    assert profile["LINGTU_MAPD_INFLATION_Z_UP_M"] == "0.25"
    assert profile["LINGTU_MAPD_INFLATION_Z_DOWN_M"] == "0.35"
    assert environment["LINGTU_NAV_COLLISION_CYLINDER_RADIUS_M"] == "0.4"
    assert environment["LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M"] == "0.35"
    assert environment["LINGTU_MAPD_EXTENDED_LAYERS"] == "0"


def test_standalone_navigation_without_geometry_uses_collision_only_mapd() -> None:
    assert acceptance._component_native_environment({}) == {
        "LINGTU_MAPD_EXTENDED_LAYERS": "0"
    }


def test_standalone_navigation_preserves_compiled_obb_geometry_without_control_tuning() -> None:
    geometry = {
        "vehicle_length_m": 1.1,
        "vehicle_width_m": 0.62,
        "collision_hard_margin_m": 0.06,
        "collision_clearance_below_m": 0.25,
        "collision_clearance_above_m": 0.35,
    }
    compiled = acceptance.compile_native_nav_config(
        "nav", {**geometry, "native_control_mode": "autonomy"}
    ).environment
    environment = acceptance._component_native_environment({"collision_geometry": geometry})
    for key in (
        "LINGTU_NAV_VEHICLE_LENGTH_M",
        "LINGTU_NAV_VEHICLE_WIDTH_M",
        "LINGTU_TELEOP_OBSTACLE_MARGIN_M",
        "LINGTU_NAV_COLLISION_CLEARANCE_BELOW_M",
        "LINGTU_NAV_COLLISION_CLEARANCE_ABOVE_M",
    ):
        assert environment.get(key) == compiled[key]
    assert "LINGTU_TELEOP_MAX_SPEED_MPS" not in environment
    assert "LINGTU_NAV_PATH_FOLLOWER_MAX_SPEED_MPS" not in environment


def test_isolated_navigation_rejects_real_scene_contact_and_missing_evidence():
    assert acceptance._entity_contact_blockers({}) == ["mujoco_entity_contact_evidence_missing"]
    assert acceptance._entity_contact_blockers({"entity_contacts": {
        "observation_steps": 1000, "contact_steps": 0, "first_contact_geom": "",
    }}) == []
    assert acceptance._entity_contact_blockers({"entity_contacts": {
        "observation_steps": 1000, "contact_steps": 1, "first_contact_geom": "rack_c1",
    }}) == ["mujoco_entity_collision:rack_c1"]


def test_binary_candidate_resolver_skips_exe_on_non_windows():
    candidates = [
        "build/nav-cpp/windows-x64-nav-endpoint/Release/navd.exe",
        "build/nav-cpp/linux-aarch64/navd",
    ]

    assert acceptance._ordered_binary_candidates(candidates, platform_name="posix") == [
        "build/nav-cpp/linux-aarch64/navd",
    ]


def test_driver_bridge_must_share_navigation_native_boot_clock():
    wsl_nav = Path("build/native/navd")
    wsl_bridge = Path("build/native/lingtu_mujoco_driver_bridge")
    windows_nav = Path("build/native/navd.exe")
    windows_bridge = Path("build/native/lingtu_mujoco_driver_bridge.exe")

    assert (
        acceptance._validated_native_clock_platform(
            wsl_nav,
            wsl_bridge,
            platform_name="nt",
        )
        == "wsl"
    )
    assert (
        acceptance._validated_native_clock_platform(
            windows_nav,
            windows_bridge,
            platform_name="nt",
        )
        == "windows"
    )
    assert (
        acceptance._validated_native_clock_platform(
            wsl_nav,
            wsl_bridge,
            platform_name="posix",
        )
        == "posix"
    )
    with pytest.raises(ValueError, match="same native boot clock"):
        acceptance._validated_native_clock_platform(
            windows_nav,
            wsl_bridge,
            platform_name="nt",
        )


def test_native_driver_runtime_uses_one_host_identity_and_exact_bridge_contract(tmp_path):
    host_boot_id = "a" * 32
    navigation_binary = Path("build/native/navd")
    driver_bridge_binary = Path("build/native/lingtu_mujoco_driver_bridge")
    driver_bridge_pid = tmp_path / "driver_bridge.pid"
    manifest = {
        "driver_runtime": {
            "max_linear_mps": 1.0,
            "max_angular_rps": 1.0,
            "command_timeout_ms": 200,
            "heartbeat_timeout_ms": 500,
            "apply_timeout_ms": 500,
        }
    }

    launch = acceptance._native_driver_runtime_launch(
        manifest=manifest,
        navigation_binary=navigation_binary,
        driver_bridge_binary=driver_bridge_binary,
        navigation_command=[str(navigation_binary), "--domain-id", "220"],
        driver_bridge_pid=driver_bridge_pid,
        host_boot_id=host_boot_id,
        platform_name="posix",
        navigation_environment={"LINGTU_NAV_EXECUTION_CLOCK": "steady"},
    )

    assert launch.host_boot_id == host_boot_id
    assert launch.clock_platform == "posix"
    assert (
        launch.navigation_env.get("LINGTU_NAV_EXECUTION_CLOCK") == "simulation"
        or "LINGTU_NAV_EXECUTION_CLOCK=simulation" in launch.navigation_command
    )
    assert (
        launch.navigation_env.get("LINGTU_HOST_BOOT_ID") == host_boot_id
        or f"LINGTU_HOST_BOOT_ID={host_boot_id}" in launch.navigation_command
    )
    assert launch.driver_bridge_args == (
        "--driver-bridge-bin",
        str(driver_bridge_binary),
        "--driver-bridge-pid-file",
        str(driver_bridge_pid),
        "--driver-expected-host-boot-id",
        host_boot_id,
        "--driver-max-linear-mps",
        "1",
        "--driver-max-angular-rps",
        "1",
        "--driver-command-timeout-ms",
        "200",
        "--driver-heartbeat-timeout-ms",
        "500",
        "--driver-apply-timeout-ms",
        "500",
    )


def test_terminal_driver_stop_evidence_requires_exact_zero_identity_and_cleanup():
    sensor_report = {
        "cmd_vel": {
            "bridge_boot_id": "bridge-boot",
            "controller_boot_id": "controller-boot",
            "driver_ready": False,
            "accepted_sequence": 0,


            "stopped_evidence": {
                "bridge_boot_id": "bridge-boot",
                "controller_boot_id": "controller-boot",
                "bridge_command_seq": 42,
                "applied_step_seq": 99,
                "kind": "deactivate_zero",
            },
            "last_command": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            "process_returncode": 0,
            "process_cleanup": {"clean": True},
        },
        "native_sensor_publisher_process": {"clean": True},
    }
    process_cleanup = [
        {"name": "slam", "clean": True},
        {"name": "navigation", "clean": True},
        {"name": "sensor", "clean": True},
        {"name": "driver_bridge", "clean": True},
    ]

    report = acceptance._terminal_driver_stop_evidence(
        sensor_report=sensor_report,
        process_cleanup=process_cleanup,
    )

    assert report["ok"] is True
    assert report["stop_ack"] == {
        "accepted": True,
        "bridge_boot_id": "bridge-boot",
        "controller_boot_id": "controller-boot",
        "bridge_command_seq": 42,
        "applied_step_seq": 99,
        "kind": "deactivate_zero",
    }
    assert report["logical_final_cmd_vel"] == {
        "exact_zero": True,
        "vx": 0.0,
        "vy": 0.0,
        "wz": 0.0,
    }
    assert report["physical_stop"]["exact_zero"] is True
    assert report["authority_cleared"] is True
    assert report["owned_processes_stopped"] is True
    assert report["blockers"] == []


def test_terminal_driver_stop_does_not_invent_prior_output_in_no_motion_phase():
    sensor_report = {
        "cmd_vel": {
            "bridge_boot_id": "bridge-boot",
            "controller_boot_id": "controller-boot",
            "driver_ready": False,
            "accepted_sequence": 0,


            "stopped_evidence": {
                "bridge_boot_id": "bridge-boot",
                "controller_boot_id": "controller-boot",
                "bridge_command_seq": 1,
                "applied_step_seq": 2,
                "kind": "deactivate_zero",
            },
            "last_command": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            "process_returncode": 0,
            "process_cleanup": {"clean": True},
        },
        "native_sensor_publisher_process": {"clean": True},
    }

    report = acceptance._terminal_driver_stop_evidence(
        sensor_report=sensor_report,
        process_cleanup=[{"name": "sensor", "clean": True}],
    )

    assert report["ok"] is True


@pytest.mark.parametrize(
    ("mutate", "blocker"),
    [
        (
            lambda report: report["cmd_vel"]["stopped_evidence"].update(
                bridge_boot_id="wrong"
            ),
            "driver_terminal_stop_ack_identity_mismatch",
        ),
        (
            lambda report: report["cmd_vel"]["last_command"].update(vx=1e-12),
            "driver_terminal_logical_cmd_vel_not_exact_zero",
        ),
        (
            lambda report: report["cmd_vel"].update(accepted_sequence=1),
            "driver_terminal_authority_not_cleared",
        ),
        (
            lambda report: report["cmd_vel"]["process_cleanup"].update(clean=False),
            "driver_terminal_owned_process_cleanup_failed",
        ),
    ],
)
def test_terminal_driver_stop_evidence_fails_closed(mutate, blocker):
    sensor_report = {
        "cmd_vel": {
            "bridge_boot_id": "bridge-boot",
            "controller_boot_id": "controller-boot",
            "driver_ready": False,
            "accepted_sequence": 0,


            "stopped_evidence": {
                "bridge_boot_id": "bridge-boot",
                "controller_boot_id": "controller-boot",
                "bridge_command_seq": 11,
                "applied_step_seq": 12,
                "kind": "deactivate_zero",
            },
            "last_command": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            "process_returncode": 0,
            "process_cleanup": {"clean": True},
        },
        "native_sensor_publisher_process": {"clean": True},
    }
    mutate(sensor_report)

    report = acceptance._terminal_driver_stop_evidence(
        sensor_report=sensor_report,
        process_cleanup=[{"name": "sensor", "clean": True}],
    )

    assert report["ok"] is False
    assert blocker in report["blockers"]


def test_native_driver_identity_matches_nav_and_bridge_token_intersection(tmp_path):
    manifest = {
        "driver_runtime": {
            "max_linear_mps": 1.0,
            "max_angular_rps": 1.0,
            "command_timeout_ms": 200,
            "heartbeat_timeout_ms": 500,
            "apply_timeout_ms": 500,
        }
    }
    common = {
        "manifest": manifest,
        "navigation_binary": Path("build/native/navd"),
        "driver_bridge_binary": Path("build/native/lingtu_mujoco_driver_bridge"),
        "navigation_command": ["navd"],
        "driver_bridge_pid": tmp_path / "driver_bridge.pid",
        "platform_name": "posix",
    }

    launch = acceptance._native_driver_runtime_launch(
        **common,
        host_boot_id="host.acceptance:phase-1",
    )
    assert launch.host_boot_id == "host.acceptance:phase-1"

    for invalid in ("host@phase", "-leading-dash", "x" * 129, "non ascii 中文"):
        with pytest.raises(ValueError, match="safe ASCII token"):
            acceptance._native_driver_runtime_launch(
                **common,
                host_boot_id=invalid,
            )


def test_acceptance_run_reuses_one_host_identity_across_phases(monkeypatch, tmp_path):
    manifest_path = tmp_path / "manifest.json"
    manifest_path.write_text('{"domain_id_base": 220}\n', encoding="utf-8")
    monkeypatch.setattr(acceptance, "_probe_wsl_runtime", lambda: (True, "ready"))
    monkeypatch.setattr(
        acceptance,
        "_artifact_storage_probe",
        lambda _path: (True, "native_linux"),
    )
    monkeypatch.setattr(
        acceptance,
        "_preflight",
        lambda _manifest: ({}, {}, [], {}),
    )
    monkeypatch.setattr(
        acceptance,
        "_mirror_native_runtime_inputs",
        lambda paths, _out_dir: (paths, {"enabled": False, "reason": "native_linux"}),
    )
    host_boot_ids: list[str] = []

    def run_phase(**kwargs):
        host_boot_ids.append(kwargs["host_boot_id"])
        return {"ok": True, "blockers": []}

    monkeypatch.setattr(acceptance, "_run_phase", run_phase)
    args = SimpleNamespace(
        manifest=str(manifest_path),
        world="",
        map_dir="",
        phase_duration_s=None,
        diagnostic_imu_acc_mode="",
        diagnostic_scan_time_profile="",
        diagnostic_imu_acc_lowpass_hz=None,
        diagnostic_imu_acc_max_dynamic_mps2=None,
        diagnostic_imu_acc_max_slew_mps3=None,
        record_video=False,
        video_width=1920,
        video_height=1080,
        video_fps=24.0,
        video_lidar_points=640,
        out_dir=str(tmp_path / "out"),
        prepare_assets=False,
        build_helper=False,
        preflight_only=False,
        mode="both",
        domain_id=220,
        allow_windows_9p_artifacts=False,
    )

    report = acceptance.run(args)

    assert report["ok"] is True
    assert len(host_boot_ids) == 2
    assert len(set(host_boot_ids)) == 1
    assert len(host_boot_ids[0]) == 32


def test_binary_candidate_resolver_env_override_is_authoritative(monkeypatch, tmp_path):
    override = tmp_path / "override-navd.exe"
    fallback = tmp_path / "navd"
    override.write_bytes(b"override")
    fallback.write_bytes(b"fallback")
    monkeypatch.setenv("LINGTU_TEST_NAVD", str(override))

    resolved = acceptance._resolve_binary(
        {"env": "LINGTU_TEST_NAVD", "candidates": [str(fallback)]}
    )

    assert resolved == override.resolve()


def test_native_runtime_requirement_follows_resolved_binary_platform(monkeypatch):
    monkeypatch.setattr(
        acceptance,
        "_resolve_binary",
        lambda spec: Path(str(spec["resolved"])),
    )
    windows_manifest = {
        "slam_runtime": {"provider": "mujoco_navigation_fixture"},
        "binaries": {
            "slam": {"resolved": "ignored-slam"},
            "navigation": {"resolved": "navd.exe"},
            "driver_bridge": {"resolved": "driver_bridge.exe"},
        },
    }
    mixed_manifest = {
        "binaries": {
            "navigation": {"resolved": "navd.exe"},
            "driver_bridge": {"resolved": "driver_bridge.exe"},
            "traversability": {"resolved": "lingtu_traversability_dds"},
        },
    }

    assert acceptance._requires_wsl_runtime(
        windows_manifest, platform_name="nt"
    ) is False
    assert acceptance._requires_wsl_runtime(
        mixed_manifest, platform_name="nt"
    ) is True
    assert acceptance._requires_wsl_runtime(
        mixed_manifest, platform_name="posix"
    ) is False


def test_native_path_argument_matches_worker_platform(monkeypatch, tmp_path):
    asset = tmp_path / "map" / "map.pcd"
    monkeypatch.setattr(acceptance, "_wsl_path", lambda _path: "/mnt/d/map/map.pcd")

    assert acceptance._native_path_arg(
        Path("navd.exe"), asset, platform_name="nt"
    ) == str(asset.resolve())
    assert acceptance._native_path_arg(
        Path("navd"), asset, platform_name="nt"
    ) == "/mnt/d/map/map.pcd"


@pytest.mark.skipif(acceptance.os.name != "nt", reason="Windows candidate resolution")
def test_binary_candidate_resolver_windows_prefers_existing_exe_and_falls_back(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    exe_candidate = (
        tmp_path
        / "build/nav-cpp/windows-x64-nav-endpoint/Release/navd.exe"
    )
    linux_candidate = tmp_path / "build/mujoco_native_nav/navd"
    exe_candidate.parent.mkdir(parents=True)
    linux_candidate.parent.mkdir(parents=True)
    linux_candidate.write_bytes(b"linux")
    monkeypatch.setattr(acceptance, "ROOT", tmp_path)

    fallback = acceptance._resolve_binary(
        {
            "candidates": [
                exe_candidate.relative_to(tmp_path).as_posix(),
                linux_candidate.relative_to(tmp_path).as_posix(),
            ]
        }
    )

    exe_candidate.write_bytes(b"windows")
    preferred = acceptance._resolve_binary(
        {
            "candidates": [
                linux_candidate.relative_to(tmp_path).as_posix(),
                exe_candidate.relative_to(tmp_path).as_posix(),
            ]
        }
    )

    assert fallback == linux_candidate.resolve()
    assert preferred == exe_candidate.resolve()


def test_native_map_identity_is_injected_into_wsl_command(monkeypatch, tmp_path):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    map_dir = tmp_path / "same_source_map"
    map_dir.mkdir()
    map_path = map_dir / "map.pcd"
    map_path.write_bytes(b"mujoco-map")
    for name in (
        "LINGTU_PRODUCT_SESSION_ID",
        "LINGTU_MAP_ID",
        "LINGTU_MAP_CONTENT_EPOCH",
    ):
        monkeypatch.delenv(name, raising=False)

    values = acceptance._native_map_identity(
        paths={"map_dir": map_dir, "slam": map_path},
        phase="motion",
        domain_id=226,
        session_root=tmp_path,
    )
    command, env = acceptance._with_native_env(
        ["wsl.exe", "-e", "/tmp/lingtu_traversability_dds", "--domain-id", "226"],
        **values,
    )

    assert values["LINGTU_MAP_ID"] == "same_source_map"
    assert values["LINGTU_MAP_CONTENT_EPOCH"] == "1"
    assert values["LINGTU_PRODUCT_SESSION_ID"].startswith("mujoco-native-motion-226-")
    assert command[:3] == ["wsl.exe", "-e", "env"]
    assert env == {}
    assert "LINGTU_MAP_ID=same_source_map" in command
    assert "/tmp/lingtu_traversability_dds" in command


def test_native_map_identity_rejects_nonnumeric_epoch(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    monkeypatch.setenv("LINGTU_MAP_CONTENT_EPOCH", "not-a-number")

    with pytest.raises(ValueError, match="must be a positive integer"):
        acceptance._native_map_identity(
            paths={},
            phase="motion",
            domain_id=226,
            session_root=tmp_path,
        )


def test_native_environment_uses_popen_env_for_windows_exe(monkeypatch):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))

    command, env = acceptance._with_native_env(
        ["D:\\build\\lingtu_traversability_dds.exe", "--domain-id", "226"],
        LINGTU_EXPLORE_ROUTE="live",
    )

    assert command == ["D:\\build\\lingtu_traversability_dds.exe", "--domain-id", "226"]
    assert env == {"LINGTU_EXPLORE_ROUTE": "live"}


def test_saved_map_traversability_launch_adds_map_route_without_mutating_common_env(
    monkeypatch,
):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    common_env = {
        "LINGTU_PRODUCT_SESSION_ID": "mujoco-native-no-motion-220-1",
        "LINGTU_MAP_ID": "same_source_map",
        "LINGTU_MAP_CONTENT_EPOCH": "1792309202333",
    }

    command, env = acceptance._with_saved_map_traversability_env(
        ["D:\\build\\lingtu_traversability_dds.exe", "--domain-id", "220"],
        common_env,
    )

    assert "LINGTU_EXPLORE_ROUTE" not in common_env
    assert command == ["D:\\build\\lingtu_traversability_dds.exe", "--domain-id", "220"]
    assert env == {**common_env, "LINGTU_EXPLORE_ROUTE": "map"}


@pytest.mark.skipif(sys.platform != "win32", reason="Windows UNC path contract")
def test_wsl_ext4_unc_paths_convert_to_linux_paths_without_resolving_share(monkeypatch):
    def unavailable_share(*_args, **_kwargs):
        raise OSError("WSL share is unavailable")

    monkeypatch.setattr(Path, "resolve", unavailable_share)
    assert acceptance._wsl_path(
        Path(r"\\wsl.localhost\Ubuntu\home\thunder\acceptance\nav_status.json")
    ) == "/home/thunder/acceptance/nav_status.json"
    assert acceptance._wsl_path(
        Path(r"\\wsl$\Ubuntu\home\thunder\acceptance\nav_status.json")
    ) == "/home/thunder/acceptance/nav_status.json"


def test_wsl_runtime_probe_is_bounded_and_reports_unavailable(monkeypatch):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(acceptance.shutil, "which", lambda _name: "wsl.exe")

    def timeout_run(*_args, **kwargs):
        assert kwargs["timeout"] == acceptance.WSL_RUNTIME_PROBE_TIMEOUT_S
        raise subprocess.TimeoutExpired("wsl.exe", kwargs["timeout"])

    monkeypatch.setattr(acceptance.subprocess, "run", timeout_run)

    ok, detail = acceptance._probe_wsl_runtime()

    assert ok is False
    assert detail.startswith("TimeoutExpired:")


def test_native_probe_decodes_windows_wsl_utf16_diagnostics():
    assert acceptance._decode_native_probe_output("wsl: ready") == "wsl: ready"
    assert acceptance._decode_native_probe_output("wsl: ready".encode("utf-16")) == "wsl: ready"
    odd_utf16 = "wsl: ready\r\n".encode("utf-16-le") + b"\n"
    assert acceptance._decode_native_probe_output(odd_utf16) == "wsl: ready\r\n"
    mixed = "wsl: ready\r\n".encode("utf-16-le") + b"stdin records: clouds=0"
    assert acceptance._decode_native_probe_output(mixed) == "wsl: ready\r\nstdin records: clouds=0"


def test_native_acceptance_artifacts_require_wsl_ext4_for_windows_motion(monkeypatch):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    ok, detail = acceptance._artifact_storage_probe(Path(r"D:\tmp\lingtu-native"))
    assert ok is False
    assert detail == "windows_9p_mount"

    ok, detail = acceptance._artifact_storage_probe(
        Path(r"\\wsl.localhost\Ubuntu\tmp\lingtu-native")
    )
    assert ok is True
    assert detail == "wsl_ext4_unc"


def test_native_runtime_inputs_are_mirrored_to_ext4_artifacts(monkeypatch, tmp_path):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(
        acceptance,
        "_artifact_storage_probe",
        lambda _path: (True, "wsl_ext4_unc"),
    )
    source = tmp_path / "source"
    map_dir = source / "map"
    map_dir.mkdir(parents=True)
    (map_dir / "map.pcd").write_bytes(b"map")
    (map_dir / "metadata.json").write_text("{}\n", encoding="utf-8")
    library = source / "paths"
    library.mkdir()
    (library / "default.path").write_text("path\n", encoding="utf-8")
    slam_config = source / "slam.yaml"
    slam_config.write_text("mode: localization\n", encoding="utf-8")
    paths = {
        "map_dir": map_dir,
        "slam": map_dir / "map.pcd",
        "planner": map_dir / "map.pcd",
        "metadata": map_dir / "metadata.json",
        "path_library": library,
        "slam_config": slam_config,
    }

    mirrored, report = acceptance._mirror_native_runtime_inputs(
        paths, tmp_path / "run"
    )

    assert report["ok"] is True
    assert report["filesystem"] == "wsl_ext4_unc"
    assert mirrored["map_dir"].name == "map"
    assert mirrored["map_dir"] != map_dir
    assert mirrored["slam"].read_bytes() == b"map"
    assert mirrored["planner"].read_bytes() == b"map"
    assert mirrored["path_library"].joinpath("default.path").read_text(encoding="utf-8") == "path\n"
    assert mirrored["slam_config"].read_text(encoding="utf-8") == "mode: localization\n"


def test_native_runtime_inputs_mirror_preserves_map_directory_name(monkeypatch, tmp_path):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(
        acceptance,
        "_artifact_storage_probe",
        lambda _path: (True, "wsl_ext4_unc"),
    )
    for name in (
        "LINGTU_MAP_ID",
        "LINGTU_MAP_CONTENT_EPOCH",
        "LINGTU_MAP_FRAME",
        "LINGTU_PRODUCT_SESSION_ID",
    ):
        monkeypatch.delenv(name, raising=False)
    source = tmp_path / "prepared_assets"
    map_dir = source / "same_source_map"
    map_dir.mkdir(parents=True)
    (map_dir / "map.pcd").write_bytes(b"map")
    (map_dir / "metadata.json").write_text(
        json.dumps({"map_name": "same_source_map", "created_at": "12345"}) + "\n",
        encoding="utf-8",
    )
    library = source / "paths"
    library.mkdir()
    (library / "default.path").write_text("path\n", encoding="utf-8")
    paths = {
        "map_dir": map_dir,
        "slam": map_dir / "map.pcd",
        "planner": map_dir / "map.pcd",
        "metadata": map_dir / "metadata.json",
        "path_library": library,
    }

    mirrored, report = acceptance._mirror_native_runtime_inputs(
        paths, tmp_path / "run"
    )
    identity = acceptance._native_map_identity(
        paths=mirrored,
        phase="motion",
        domain_id=228,
        session_root=tmp_path / "run" / "motion",
    )

    assert report["ok"] is True
    assert mirrored["map_dir"].name == "same_source_map"
    assert mirrored["planner"].parent == mirrored["map_dir"]
    assert mirrored["planner"].parent.name == identity["LINGTU_MAP_ID"]
    assert mirrored["map_dir"].parent.name == "maps"
    assert mirrored["map_dir"].parent != mirrored["path_library"].parent


def test_prepare_dynamic_obstacle_stages_scene_xml_off_wsl_unc(monkeypatch, tmp_path):
    import mujoco

    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    world = tmp_path / "world.xml"
    world.write_text('''<mujoco><worldbody>
      <geom name="ground" type="plane" size="10 10 .1"/>
      <body name="base_link" pos="0 0 .9"><freejoint/>
        <geom name="robot" type="sphere" size=".2"/>
      </body></worldbody></mujoco>''', encoding="utf-8")
    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/local_scan_pedestrian.json")
    manifest["dynamic_obstacle"].update(start_xyz=[2, -1, 0], end_xyz=[2, 1, 0], start_s=0, duration_s=2)
    unc_phase_dir = Path(r"\\wsl.localhost\Ubuntu\tmp\test_unc_phase\motion")

    scene, arguments = acceptance._prepare_dynamic_obstacle(manifest, world, unc_phase_dir)

    assert not str(scene).lower().startswith("\\\\wsl.localhost\\")
    assert scene.is_file()
    assert "--mocap-motion-body" in arguments
    model = mujoco.MjModel.from_xml_path(str(scene))
    body_name = arguments[arguments.index("--mocap-motion-body") + 1]
    assert model.body(body_name).id >= 0


def test_native_acceptance_stops_before_workers_when_wsl_is_unavailable(
    monkeypatch, tmp_path
):
    manifest = tmp_path / "manifest.json"
    manifest.write_text('{"name": "test"}\n', encoding="utf-8")
    monkeypatch.setattr(
        acceptance,
        "_probe_wsl_runtime",
        lambda: (False, "TimeoutExpired:wsl.exe"),
    )
    monkeypatch.setattr(acceptance, "_requires_wsl_runtime", lambda _manifest: True)
    args = type(
        "Args",
        (),
        {
            "manifest": str(manifest),
            "world": "",
            "map_dir": "",
            "phase_duration_s": None,
            "diagnostic_imu_acc_mode": "",
            "diagnostic_scan_time_profile": "",
            "diagnostic_imu_acc_lowpass_hz": None,
            "diagnostic_imu_acc_max_dynamic_mps2": None,
            "diagnostic_imu_acc_max_slew_mps3": None,
            "record_video": False,
            "video_width": 1920,
            "video_height": 1080,
            "video_fps": 24.0,
            "video_lidar_points": 640,
            "out_dir": str(tmp_path / "report"),
        },
    )()

    report = acceptance.run(args)

    assert report["ok"] is False
    assert report["blockers"] == ["wsl_runtime_unavailable"]
    assert report["preflight"]["native_runtime_probe"]["detail"] == "TimeoutExpired:wsl.exe"
    assert (tmp_path / "report" / "report.json").is_file()


def test_native_acceptance_rejects_windows_9p_motion_artifacts(monkeypatch, tmp_path):
    manifest = tmp_path / "manifest.json"
    manifest.write_text('{"name": "test"}\n', encoding="utf-8")
    monkeypatch.setattr(acceptance, "_probe_wsl_runtime", lambda: (True, "ready"))
    monkeypatch.setattr(acceptance, "_requires_wsl_runtime", lambda _manifest: True)
    monkeypatch.setattr(
        acceptance,
        "_artifact_storage_probe",
        lambda _path: (False, "windows_9p_mount"),
    )
    args = type(
        "Args",
        (),
        {
            "manifest": str(manifest),
            "world": "",
            "map_dir": "",
            "phase_duration_s": None,
            "diagnostic_imu_acc_mode": "",
            "diagnostic_scan_time_profile": "",
            "diagnostic_imu_acc_lowpass_hz": None,
            "diagnostic_imu_acc_max_dynamic_mps2": None,
            "diagnostic_imu_acc_max_slew_mps3": None,
            "record_video": False,
            "video_width": 1920,
            "video_height": 1080,
            "video_fps": 24.0,
            "video_lidar_points": 640,
            "mode": "motion",
            "allow_windows_9p_artifacts": False,
            "out_dir": str(tmp_path / "windows-artifacts"),
        },
    )()

    report = acceptance.run(args)

    assert report["ok"] is False
    assert report["blockers"] == ["native_acceptance_artifacts_on_windows_9p"]
    assert report["preflight"]["artifact_storage"]["detail"] == "windows_9p_mount"


def test_native_windows_chain_skips_wsl_and_ext4_gates(monkeypatch, tmp_path):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    manifest = tmp_path / "manifest.json"
    manifest.write_text('{"name": "test"}\n', encoding="utf-8")
    monkeypatch.setattr(acceptance, "_requires_wsl_runtime", lambda _manifest: False)

    def unexpected_probe(*_args, **_kwargs):
        raise AssertionError("native Windows workers must not probe WSL or ext4")

    monkeypatch.setattr(acceptance, "_probe_wsl_runtime", unexpected_probe)
    monkeypatch.setattr(acceptance, "_artifact_storage_probe", unexpected_probe)
    monkeypatch.setattr(
        acceptance,
        "_preflight",
        lambda _manifest: ({}, {}, ["expected_preflight_stop"], {}),
    )
    args = SimpleNamespace(
        manifest=str(manifest),
        world="",
        map_dir="",
        phase_duration_s=None,
        diagnostic_imu_acc_mode="",
        diagnostic_scan_time_profile="",
        diagnostic_imu_acc_lowpass_hz=None,
        diagnostic_imu_acc_max_dynamic_mps2=None,
        diagnostic_imu_acc_max_slew_mps3=None,
        record_video=False,
        video_width=1920,
        video_height=1080,
        video_fps=24.0,
        video_lidar_points=640,
        out_dir=str(tmp_path / "native-windows"),
        prepare_assets=False,
        build_helper=False,
        preflight_only=True,
        mode="motion",
        domain_id=220,
        allow_windows_9p_artifacts=False,
    )

    report = acceptance.run(args)

    assert report["blockers"] == ["expected_preflight_stop"]
    provenance = report["preflight"]["map_provenance"]
    assert provenance["native_runtime_probe"] == {
        "ok": True,
        "detail": "native_windows_pe",
    }
    assert provenance["artifact_storage"] == {
        "ok": True,
        "detail": "native_windows_filesystem",
        "path": str((tmp_path / "native-windows").resolve()),
    }
    assert provenance["native_asset_mirror"] == {
        "enabled": False,
        "ok": True,
        "reason": "native_windows_pe",
    }


def test_wsl_cleanup_control_calls_use_bounded_timeout(monkeypatch):
    calls: list[float] = []
    monkeypatch.setattr(sensors, "os", _platform_os("nt"))
    monkeypatch.setattr(sensors.shutil, "which", lambda _name: "wsl.exe")

    def timeout_run(*_args, **kwargs):
        calls.append(float(kwargs["timeout"]))
        raise subprocess.TimeoutExpired("wsl.exe", kwargs["timeout"])

    monkeypatch.setattr(sensors.subprocess, "run", timeout_run)

    assert sensors._wsl_pid_alive(123) is True
    assert sensors._signal_wsl_pid(123, "TERM") is False
    assert calls == [sensors.WSL_CONTROL_TIMEOUT_S, sensors.WSL_CONTROL_TIMEOUT_S]


def test_managed_wsl_process_fails_when_linux_pid_ownership_is_missing(
    monkeypatch,
    tmp_path,
):
    class Process:
        pid = 4242
        returncode = None

        def poll(self):
            return self.returncode

    process = Process()

    class ProcessOwner:
        terminated = False

        @staticmethod
        def popen_options():
            return {}

        @staticmethod
        def attach(_process):
            return None

        def terminate(self, _process, *, timeout_s):
            assert timeout_s == pytest.approx(2.0)
            self.terminated = True

        @staticmethod
        def close():
            return None

    owner = ProcessOwner()
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(acceptance, "ProcessTreeOwner", lambda: owner)
    monkeypatch.setattr(acceptance.subprocess, "Popen", lambda *_args, **_kwargs: process)
    monkeypatch.setattr(
        acceptance,
        "_managed_wsl_command",
        lambda command, _pid_path: command,
    )
    monkeypatch.setattr(acceptance, "_read_linux_pid", lambda _path: None)
    managed = acceptance.ManagedProcess(
        "navd",
        ["wsl.exe", "-e", "/opt/lingtu/navd"],
        tmp_path / "navd.log",
    )

    with pytest.raises(RuntimeError, match="ownership handshake failed"):
        managed.start()

    assert owner.terminated is True
    assert managed.process is None
    assert managed._log is None


def test_parent_sensor_diagnostics_args_use_case_artifact_and_controlled_period(tmp_path):
    artifact = tmp_path / "parent_sensor_diagnostics.json"

    defaults = acceptance._parent_sensor_diagnostics_args(artifact, {})
    overridden = acceptance._parent_sensor_diagnostics_args(
        artifact,
        {"parent_diagnostics_period_s": 0.75},
    )

    assert defaults == [
        "--parent-diagnostics-json",
        str(artifact),
        "--parent-diagnostics-period-s",
        "0.5",
    ]
    assert overridden[-1] == "0.75"
    with pytest.raises(ValueError, match="parent_diagnostics_period_s"):
        acceptance._parent_sensor_diagnostics_args(
            artifact,
            {"parent_diagnostics_period_s": 0},
        )


def test_compiled_lidar_offset_uses_final_site_pose_not_local_site_pos(tmp_path):
    model_path = tmp_path / "nested_lidar.xml"
    model_path.write_text(
        """
<mujoco model="nested_lidar">
  <compiler angle="degree"/>
  <worldbody>
    <body name="base_link" pos="2 3 1" euler="0 0 30">
      <body name="lidar_mount" pos="1 0 0" euler="0 0 90">
        <site name="lidar_site" pos="0.25 0 0"/>
      </body>
    </body>
  </worldbody>
</mujoco>
""".strip(),
        encoding="utf-8",
    )

    offset = acceptance._compiled_mujoco_site_offset_body(model_path)

    assert offset == pytest.approx((1.0, 0.25, 0.0), abs=1e-9)
    assert offset != pytest.approx((0.25, 0.0, 0.0), abs=1e-9)


def test_thunderv4_compiled_lidar_offset_matches_body_frame_extrinsics():
    offset = acceptance._compiled_mujoco_site_offset_body(
        ROOT
        / "sim"
        / "packages"
        / "robots"
        / "doso"
        / "thunder_v4"
        / "mjcf"
        / "thunderv4.xml"
    )

    assert offset == pytest.approx((-0.30638, 0.0, 0.19417), abs=1e-6)
    assert acceptance._sensor_offset_args(offset) == [
        "--sensor-offset-x-m",
        "-0.30638",
        "--sensor-offset-y-m",
        "0",
        "--sensor-offset-z-m",
        "0.19417",
    ]


def test_driver_bridge_protocol_rejects_unknown_nan_and_identity_mismatch():
    parse = sensors.NativeDriverBridge.parse_stdout_line
    bridge_boot_id = "b" * 32
    controller_boot_id = "controller-1"

    parsed = parse(
        "LT_DRIVER_COMMAND_V2\t"
        f"{bridge_boot_id}\t{controller_boot_id}\t7\tnav\tproducer-a\t91\t0.25\t-0.5\t1",
        bridge_boot_id=bridge_boot_id,
        controller_boot_id=controller_boot_id,
    )

    assert parsed.bridge_command_seq == 7
    assert parsed.kind == "nav"
    assert parsed.producer_boot_id == "producer-a"
    assert parsed.output_sequence == 91
    assert parsed.walk_x == pytest.approx(0.25)
    assert parsed.walk_y == pytest.approx(-0.5)
    assert parsed.walk_z == pytest.approx(1.0)

    invalid_lines = [
        "LT_CMD_V1\t7\t123.25\t0.3\t-0.1\t0.4",
        "LT_DRIVER_COMMAND_V2\t"
        f"{bridge_boot_id}\t{controller_boot_id}\t8\tnav\tproducer-a\t92\tnan\t0\t0",
        "LT_DRIVER_COMMAND_V2\t"
        f"{'c' * 32}\t{controller_boot_id}\t9\tnav\tproducer-a\t93\t0\t0\t0",
        "LT_DRIVER_COMMAND_V2\t"
        f"{bridge_boot_id}\t{controller_boot_id}\t10\tnav\tproducer-a\t94\t1_0\t0\t0",
    ]
    for line in invalid_lines:
        with pytest.raises(ValueError):
            parse(line, bridge_boot_id=bridge_boot_id, controller_boot_id=controller_boot_id)


def test_sensor_tick_applies_driver_bridge_command_before_ack():
    events: list[tuple[str, object, int | None]] = []
    command = SimpleNamespace(
        velocity=VelocityCommand(linear_x=0.2, linear_y=-0.1, angular_z=0.3),
        bridge_command_seq=7,
    )

    class Engine:
        def step_sensor_tick(self, cmd, *, dt_s):
            events.append(("step", cmd, None))
            assert dt_s == pytest.approx(0.005)
            return {"state": "stepped"}

    class Bridge:
        def complete_step(self, applied, step_seq):
            events.append(("applied", applied, step_seq))

    state, next_step_seq = sensors._step_with_driver_bridge(
        Engine(),
        Bridge(),
        command,
        imu_period_s=0.005,
        step_seq=41,
    )

    assert state == {"state": "stepped"}
    assert next_step_seq == 42
    assert events == [
        ("step", command.velocity, None),
        ("applied", command, 42),
    ]


def test_snapshot_scan_keeps_pose_and_timestamp_while_physics_advances():
    import io

    started = threading.Event()
    release = threading.Event()

    class Engine:
        position = np.array([1.0, 2.0, 0.4])

        def capture_state(self):
            return self.position.copy()

        def get_lidar_points_from_snapshot(self, snapshot, *, scan_duration_s):
            started.set()
            assert release.wait(timeout=1.0)
            assert scan_duration_s == pytest.approx(0.1)
            self._lidar_data = SimpleNamespace(
                xpos=np.array([snapshot]), xmat=np.array([np.eye(3).ravel()]),
            )
            return np.array([[*(snapshot + np.array([2.0, 0.0, 0.0])), 25.0]], dtype=np.float32)

        def step_sensor_tick(self, command, *, dt_s):
            self.position = self.position + np.array([dt_s, 0.0, 0.0])
            return SimpleNamespace(position=self.position.copy(), orientation=np.array([0, 0, 0, 1]),
                                   linear_velocity=np.array([1.0, 0.0, 0.0]))

    engine = Engine()
    captured = SimpleNamespace(position=engine.position.copy(), orientation=np.array([0, 0, 0, 1]))
    scanner = sensors.SnapshotLidar(engine, period_s=0.1, max_points=100)
    try:
        assert scanner.submit(captured, 12.5)
        assert started.wait(timeout=0.5)
        assert scanner.take() is None
        state = engine.step_sensor_tick(VelocityCommand(), dt_s=0.005)
        stream = io.BytesIO()
        sensors._write_native_odom_prior(stream, state, timestamp_s=12.505, sequence=1)
        assert stream.getvalue()
        assert state.position[0] == pytest.approx(1.005)
        assert not scanner.submit(state, 12.505)
        assert scanner.busy_drops == 1
        engine.position[:] = [9.0, 8.0, 7.0]
        release.set()
        scanner.pending.result(timeout=1.0)
        frame = scanner.take()
        assert frame.timestamp_s == 12.5
        np.testing.assert_allclose(frame.sensor_origin_world, [1, 2, .4])
        np.testing.assert_allclose(frame.sensor_points, [[2, 0, 0, 25]], atol=1e-6)
        body = sensors.world_xyzi_to_body_xyzi(frame.state, frame.world_points)
        np.testing.assert_allclose(body, [[2, 0, 0, 25]], atol=1e-6)
    finally:
        release.set()
        scanner.close()


def test_snapshot_scan_close_waits_and_reports_scan_failure():
    started = threading.Event()
    release = threading.Event()
    closed = threading.Event()
    failures = []

    class Engine:
        def capture_state(self):
            return object()

        def get_lidar_points_from_snapshot(self, snapshot, *, scan_duration_s):
            started.set()
            assert release.wait(timeout=1.0)
            raise RuntimeError("raycast failed")

    scanner = sensors.SnapshotLidar(Engine(), period_s=.1, max_points=100)
    scanner.submit(None, 12.5)
    assert started.wait(timeout=.5)

    def close():
        try:
            scanner.close()
        except RuntimeError as exc:
            failures.append(str(exc))
        finally:
            closed.set()

    thread = threading.Thread(target=close)
    thread.start()
    try:
        assert not closed.wait(timeout=.02)
    finally:
        release.set()
        thread.join(timeout=1.0)
    assert closed.is_set()
    assert failures == ["raycast failed"]
    assert scanner.shutdown_drops == 1


def test_anchored_sensor_tick_acks_zero_without_running_policy_dynamics():
    events: list[tuple[str, object, int | None]] = []
    command = sensors.PreparedDriverBridgeStep(
        velocity=VelocityCommand(),
        protocol=SimpleNamespace(kind="activation_zero"),
    )

    class Engine:
        def step_static_sensor_tick(self, *, dt_s):
            events.append(("static", dt_s, None))
            return {"state": "anchored"}

        def step_sensor_tick(self, cmd, *, dt_s):
            raise AssertionError("anchored ticks must not advance policy dynamics")

    class Bridge:
        def complete_step(self, applied, *, step_seq):
            events.append(("applied", applied, step_seq))

    state, next_step_seq = sensors._step_anchored_with_driver_bridge(
        Engine(),
        Bridge(),
        command,
        imu_period_s=0.005,
        step_seq=41,
    )

    assert state == {"state": "anchored"}
    assert next_step_seq == 42
    assert events == [
        ("static", 0.005, None),
        ("applied", command.protocol, 42),
    ]


def test_anchored_sensor_tick_rejects_nonzero_motion_before_ack():
    command = sensors.PreparedDriverBridgeStep(
        velocity=VelocityCommand(linear_x=0.2),
        protocol=SimpleNamespace(kind="nav"),
    )

    class Engine:
        def step_static_sensor_tick(self, *, dt_s):
            raise AssertionError("nonzero anchored motion must be rejected before stepping")

    class Bridge:
        def complete_step(self, applied, *, step_seq):
            raise AssertionError("nonzero anchored motion must not be acknowledged")

    with pytest.raises(RuntimeError, match="exact physical stop"):
        sensors._step_anchored_with_driver_bridge(
            Engine(),
            Bridge(),
            command,
            imu_period_s=0.005,
            step_seq=41,
        )


def test_sensor_tick_does_not_ack_driver_bridge_command_when_physics_step_fails():
    command = SimpleNamespace(
        velocity=VelocityCommand(linear_x=0.2, linear_y=0.0, angular_z=0.0),
        bridge_command_seq=9,
    )

    class Engine:
        def step_sensor_tick(self, cmd, *, dt_s):
            raise RuntimeError("physics failed")

    class Bridge:
        def complete_step(self, applied, step_seq):
            raise AssertionError("failed physics steps must not be ACKed")

    with pytest.raises(RuntimeError, match="physics failed"):
        sensors._step_with_driver_bridge(
            Engine(),
            Bridge(),
            command,
            imu_period_s=0.005,
            step_seq=41,
        )


def test_driver_heartbeat_refreshes_during_sensor_work_and_stops_cleanly():
    refreshed = threading.Event()

    class Bridge:
        heartbeat_timeout_ms = 60

        def refresh_heartbeat(self):
            refreshed.set()
            return True

    heartbeat = sensors.DriverHeartbeat(Bridge())
    heartbeat.start()
    assert refreshed.wait(timeout=0.5)
    heartbeat.stop()


def test_start_anchor_releases_once_real_motion_starts():
    assert sensors._start_anchor_active("run", motion_started=True) is True
    assert sensors._start_anchor_active("warmup", motion_started=False) is True
    assert sensors._start_anchor_active("warmup", motion_started=True) is False
    assert sensors._start_anchor_active("off", motion_started=False) is False


def test_static_sensor_tick_uses_engine_freeze_api():
    class FakeEngine:
        def step_static_sensor_tick(self, *, dt_s):
            return {"dt_s": dt_s}

    assert sensors._step_static_engine_for_sensor_tick(FakeEngine(), 0.005) == {"dt_s": 0.005}


def test_dropped_static_tick_uses_fast_clock_only_api():
    class FakeEngine:
        def __init__(self):
            self.calls = []

        def advance_static_sensor_clock(self, *, dt_s):
            self.calls.append(dt_s)
            return 4.25

        def step_static_sensor_tick(self, *, dt_s):
            raise AssertionError("dropped anchored ticks must not run mj_forward")

    engine = FakeEngine()

    assert sensors._advance_static_engine_clock_for_dropped_tick(engine, 0.005) == 4.25
    assert engine.calls == [0.005]


def test_acceptance_text_capture_tolerates_missing_subprocess_streams():
    assert acceptance._text_tail(None) == ""
    assert acceptance._text_tail("abcdef", 3) == "def"


def test_mujoco_sensor_record_clock_contract_separates_navigation_fixture_from_replay():
    publisher = (
        ROOT / "src" / "drivers" / "real" / "lidar" / "sdk2_stream" / "main.cpp"
    ).read_text(encoding="utf-8")
    sensor_bridge = (
        ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py"
    ).read_text(encoding="utf-8")
    endpoint_loop = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "app" / "loop.cpp"
    ).read_text(encoding="utf-8")
    pose_input = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "input" / "pose.cpp"
    ).read_text(encoding="utf-8")
    map_input = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "input" / "map.cpp"
    ).read_text(encoding="utf-8")
    health_input = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "input" / "health.cpp"
    ).read_text(encoding="utf-8")
    nav_main = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "main.cpp"
    ).read_text(encoding="utf-8")
    traversability = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "traversability" / "main.cpp"
    ).read_text(encoding="utf-8")

    assert "--restamp-stdin-records" in publisher
    assert "replay_restamper.stamp_ns(source_timestamp_ns, target_deadline)" in publisher
    assert "if (navigation_fixture)" in publisher
    navigation_fixture_branch = publisher.split("if (navigation_fixture)", 1)[1].split("}", 1)[0]
    assert "return source_timestamp_ns;" in navigation_fixture_branch
    assert "replay_restamper.stamp_monotonic_ns(" not in publisher
    assert "source_timestamp_ns, std::chrono::steady_clock::now()" not in publisher
    assert "replay_rate > 0.0 && !navigation_fixture" in publisher
    restamper = (
        ROOT
        / "src"
        / "drivers"
        / "real"
        / "lidar"
        / "sdk2_stream"
        / "replay_deadline_restamper.hpp"
    ).read_text(encoding="utf-8")
    assert "steady_now - target_deadline" in restamper
    assert "cached_source_ns_ == source_timestamp_ns" in restamper
    assert "*cached_output_ns_ <= realtime_now_ns" in restamper
    publisher_start = sensor_bridge.split("def _start_native_publisher", 1)[1].split(
        "def ", 1
    )[0]
    restamp_policy = sensor_bridge.split("def _should_restamp_native_records", 1)[1].split(
        "def _start_native_publisher", 1
    )[0]
    assert 'if bool(getattr(args, "navigation_fixture", False)):' in restamp_policy
    assert "return False" in restamp_policy
    assert "if _should_restamp_native_records(args):" in publisher_start
    assert 'publisher_args.append("--restamp-stdin-records")' in publisher_start
    drain_sensors = endpoint_loop.split("auto drain_sensors", 1)[1].split("CommandBatch", 1)[0]
    assert "auto batch = sensor_mailbox.takeLatest();" in drain_sensors
    assert "inputs.apply(std::move(*batch), timing);" in drain_sensors
    assert drain_sensors.index("sensor_mailbox.takeLatest()") < drain_sensors.index(
        "inputs.apply(std::move(*batch), timing)"
    )
    assert "projectTf(sample, batch.receive_steady_s);" in pose_input
    assert "projectOdometry(sample, batch.receive_steady_s);" in pose_input
    assert "classifySourceOrder(state_.last_tf_s" in pose_input
    assert "classifySourceOrder(state_.last_odom_s" in pose_input
    assert 'resetEpoch(transform.stamp_s, "source_clock_rebase", false)' in pose_input
    tf_handler = pose_input.split("InputProjector::projectTf", 1)[1].split(
        "InputProjector::projectOdometry", 1
    )[0]
    assert tf_handler.index("const bool map_frame_jump") < tf_handler.index(
        "stamp_decision == SourceStampDecision::kClockRebase"
    )
    assert "classifySourceOrder(last_submitted_cloud_s_" in map_input
    assert "classifySourceOrder(state_.last_traversability_s" in map_input
    assert "state_.localization_health.stamp_s" in health_input
    assert "input.odom_receive_s = state_.last_odom_receive_s;" in health_input
    assert "input.tf_receive_s = state_.last_tf_receive_s;" in health_input
    assert "input.cloud_receive_s = state_.last_cloud_receive_s;" in health_input
    assert (
        "input.traversability_receive_s = state_.last_traversability_receive_s;"
        in health_input
    )
    assert (
        "input.localization_health_receive_s = state_.localization_health_receive_s;"
        in health_input
    )
    cloud_handler = map_input.split("InputProjector::projectCloud", 1)[1].split(
        "InputProjector::projectTerrainMap", 1
    )[0]
    traversability_handler = map_input.split(
        "InputProjector::projectTraversability", 1
    )[1].split("InputProjector::projectLocalTraversability", 1)[0]
    health_handler = health_input.split("InputProjector::projectLocalizationHealth", 1)[1]
    assert "resetEpoch" not in cloud_handler
    assert "resetEpoch" not in traversability_handler
    assert "resetEpoch" not in health_handler
    assert "executor.tick(" in nav_main
    assert nav_main.count("steadySeconds") >= 2
    assert "const double schedule_now = steadySeconds();" in traversability
    assert "last_publish = schedule_now;" in traversability
    assert "last_map_odom_receive_s = steadySeconds();" in traversability
    assert "schedule_now - last_map_odom_receive_s" in traversability
    assert "now - map_odom->stamp_s" not in traversability
    assert "const auto odom_stamp_decision" in traversability
    assert "const auto cloud_stamp_decision" in traversability
    assert traversability.count("classifySourceOrder(") >= 3
    assert traversability.count("SourceStampDecision::kClockRebase") >= 3


def test_motion_log_contract_captures_native_navigation_and_visual_state(tmp_path):
    status = tmp_path / "nav.json"
    status.write_text(
        json.dumps({"global_path": [[0.0, 0.0, 0.0]], "local_path": []}),
        encoding="utf-8",
    )
    assert sensors._read_json_object(status)["global_path"]
    assert sensors._read_json_object(tmp_path / "missing.json") == {}
    for local in ({"goal_reached": True}, {"reason": "goal_reached"}):
        assert sensors._native_nav_goal_reached({"last_local": local}) is False
        assert sensors._native_nav_goal_reached({
            "last_local": local, "motion_stop_evidence": {"state": "PENDING"},
        }) is False
        assert sensors._native_nav_goal_reached({
            "last_local": local, "motion_stop_evidence": {"state": "CONFIRMED"},
        }) is True
    assert sensors._native_nav_goal_reached({}) is False

    sensor_source = (ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py").read_text(encoding="utf-8")
    for required_field in (
        '"qpos"',
        '"global_path"',
        '"local_path"',
        '"planner_debug_id"',
        '"nav_status_stamp_s"',
        '"lidar_world"',
        '"cmd"',
    ):
        assert required_field in sensor_source
    assert "planner_debug_writer" in sensor_source
    assert "AsyncJsonlWriter" in sensor_source


def test_sensor_loop_records_the_exact_terminal_goal_snapshot_before_breaking():
    sensor_source = (ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py").read_text(
        encoding="utf-8"
    )

    goal_check = sensor_source.index("goal_reached_this_tick = False")
    motion_log = sensor_source.index("motion_log_due =")
    terminal_break = sensor_source.index("if goal_reached_this_tick:", motion_log)
    assert goal_check < motion_log < terminal_break
    assert "motion_log_due or goal_reached_this_tick" in sensor_source
    assert "nav_status_snapshot" in sensor_source


def test_motion_log_joins_exact_planner_debug_id_across_clock_domains(tmp_path):
    motion_log = tmp_path / "motion.jsonl"
    debug_log = tmp_path / "motion_planner_debug.jsonl"
    motion_log.write_text(
        json.dumps(
            {
                "qpos": [0.0],
                "driving": True,
                "t": 12.5,
                "planner_debug_id": 8,
                "nav_status_stamp_s": 12.6,
                "global_path": [[9.0, 0.0, 0.0]],
                "input_gate": {"reason": "future"},
            }
        )
        + "\n",
        encoding="utf-8",
    )
    snapshots = [
        {
            "id": 7,
            "nav_status_stamp_s": 12.4,
            "local_planner_debug": {
                "valid": True,
                "timestamp_s": 12.3,
                "candidates": [{"selected": True, "path": [[0, 0, 0], [1, 0, 0]]}],
            },
            "local_map": {"enabled": True, "obstacle_points": [[1, 0, 0, 1]]},
            "global_path": [[0, 0, 0], [4, 0, 0]],
            "local_path": [[0, 0, 0], [1, 0, 0]],
            "last_local": {"reason": "control_ready", "near_field_stop": False},
            "input_gate": {"reason": "ready"},
            "dynamic_objects": [
                {"id": 3, "centroid": [1.0, 0.2, 0.3], "velocity": [0.2, 0.0, 0.0]}
            ],
        },
        {
            "id": 8,
            "nav_status_stamp_s": 12.6,
            "local_planner_debug": {
                "valid": True,
                "timestamp_s": 12.55,
                "candidates": [{"selected": True, "path": [[0, 0, 0], [2, 0, 0]]}],
            },
            "local_map": {"enabled": True, "obstacle_points": [[2, 0, 0, 1]]},
            "global_path": [[0, 0, 0], [8, 0, 0]],
            "local_path": [[0, 0, 0], [2, 0, 0]],
            "last_local": {"reason": "control_ready", "near_field_stop": False},
            "input_gate": {"reason": "ready"},
            "dynamic_objects": [
                {"id": 8, "centroid": [2.0, 0.2, 0.3], "velocity": [0.2, 0.0, 0.0]}
            ],
        },
    ]
    debug_log.write_text(
        "".join(json.dumps(snapshot) + "\n" for snapshot in snapshots),
        encoding="utf-8",
    )

    rows = navigation_video._load_jsonl(motion_log)

    assert len(rows) == 1
    assert rows[0]["planner_debug_id"] == 8
    assert rows[0]["nav_status_stamp_s"] == 12.6
    assert rows[0]["planner_debug_join"] == "exact_id"
    assert rows[0]["nav_status_hold_age_s"] == pytest.approx(0.0)
    assert rows[0]["local_candidates"][0]["selected"] is True
    assert rows[0]["local_map"]["enabled"] is True
    assert rows[0]["local_planner_debug"]["timestamp_s"] == 12.55
    assert rows[0]["local_reason"] == "control_ready"
    assert rows[0]["global_path"][-1] == [8, 0, 0]
    assert rows[0]["input_gate"]["reason"] == "ready"
    assert rows[0]["dynamic_objects"][0]["id"] == 8
    assert navigation_video._snapshot_age_s(rows[0]) == pytest.approx(0.0)


def test_exact_planner_debug_id_expires_on_motion_clock_when_status_stops(tmp_path):
    motion_log = tmp_path / "motion.jsonl"
    debug_log = tmp_path / "motion_planner_debug.jsonl"
    motion_log.write_text(
        "".join(
            json.dumps(
                {
                    "qpos": [0.0],
                    "driving": True,
                    "t": stamp,
                    "planner_debug_id": 5,
                }
            )
            + "\n"
            for stamp in (100.0, 100.9)
        ),
        encoding="utf-8",
    )
    debug_log.write_text(
        json.dumps(
            {
                "id": 5,
                "nav_status_stamp_s": 200.0,
                "local_planner_debug": {
                    "valid": True,
                    "timestamp_s": 50.0,
                    "candidates": [
                        {"selected": True, "path": [[0, 0, 0], [1, 0, 0]]}
                    ],
                },
                "local_map": {"enabled": True},
            }
        )
        + "\n",
        encoding="utf-8",
    )

    rows = navigation_video._load_jsonl(motion_log)

    assert navigation_video._snapshot_age_s(rows[0]) == pytest.approx(0.0)
    assert navigation_video._effective_local_candidates(rows[0])
    assert navigation_video._snapshot_age_s(rows[1]) == pytest.approx(0.9)
    assert navigation_video._effective_local_candidates(rows[1]) == []


def test_missing_exact_planner_debug_id_does_not_guess_by_cross_clock_stamp(tmp_path):
    motion_log = tmp_path / "motion.jsonl"
    debug_log = tmp_path / "motion_planner_debug.jsonl"
    motion_log.write_text(
        json.dumps(
            {
                "qpos": [0.0],
                "driving": True,
                "t": 12.5,
                "planner_debug_id": 99,
            }
        )
        + "\n",
        encoding="utf-8",
    )
    debug_log.write_text(
        json.dumps(
            {
                "id": 7,
                "nav_status_stamp_s": 12.4,
                "local_planner_debug": {
                    "valid": True,
                    "candidates": [
                        {"selected": True, "path": [[0, 0, 0], [1, 0, 0]]}
                    ],
                },
                "local_map": {"enabled": True},
            }
        )
        + "\n",
        encoding="utf-8",
    )

    row = navigation_video._load_jsonl(motion_log)[0]

    assert row.get("planner_debug_join") is None
    assert navigation_video._effective_local_candidates(row) == []
    assert navigation_video._effective_local_map(row) == {}


def test_navigation_video_snapshot_age_uses_joined_status_clock_not_planner_steady_clock():
    row = {
        "t": 1_784_361_436.85,
        "nav_status_stamp_s": 1_784_361_436.75,
        "local_planner_debug": {
            "valid": True,
            "timestamp_s": 489.48,
        },
        "local_candidates": [
            {
                "selected": True,
                "path": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
            }
        ],
    }

    assert navigation_video._snapshot_age_s(row) == pytest.approx(0.1)
    assert navigation_video._planner_snapshot_is_fresh(row) is True
    assert navigation_video._effective_local_candidates(row)


@pytest.mark.parametrize("active_later", [False, True])
def test_native_navigation_video_retains_motion_before_status_is_active(monkeypatch, tmp_path, active_later):
    rows = [
        {"driving": False, "cmd": [0, 0, 0]},
        {"driving": True, "cmd": [0, 0, 0]},
        {"driving": True, "cmd": [.5, 0, 0]},
        {"driving": True, "cmd": [0, 0, 0], "local_diagnostics": {"active": active_later}},
    ]
    monkeypatch.setattr(navigation_video, "_load_jsonl", lambda path: rows)
    captured = []

    def capture(source, fps):
        captured.extend(source)
        return [], {}

    monkeypatch.setattr(navigation_video, "_resample_rows_for_cfr", capture)
    navigation_video.render_native_navigation_video(
        world=tmp_path / "world.xml", policy_path=tmp_path / "policy.onnx",
        motion_log=tmp_path / "motion.jsonl", output=tmp_path / "video.mp4", goal=[0, 0, 0],
    )
    assert captured == rows[1:]


def test_native_navigation_video_preserves_source_timeline_with_cfr_holds():
    source_rows = [
        {"t": 10.0, "qpos": [0.0], "x": 0.0},
        {"t": 10.1, "qpos": [0.0], "x": 0.1},
        {"t": 11.1, "qpos": [0.0], "x": 1.1},
    ]

    rows, timeline = navigation_video._resample_rows_for_cfr(source_rows, 10.0)

    assert len(rows) == 12
    assert rows[2]["x"] == pytest.approx(0.1)
    assert rows[2]["t"] == pytest.approx(10.2)
    assert rows[-1]["x"] == pytest.approx(1.1)
    assert timeline["source_duration_s"] == pytest.approx(1.2)
    assert timeline["encoded_duration_s"] == pytest.approx(1.2)
    assert timeline["max_source_gap_s"] == pytest.approx(1.0)
    assert timeline["timeline_preserved"] is True


def test_native_navigation_video_uses_every_on_time_sample_at_epoch_precision():
    epoch_s = 1_793_431_380.36375
    source_rows = [
        {
            "t": epoch_s + (6.1 + index * 0.1),
            "qpos": [index],
            "planner_debug_join": "exact_id",
            "planner_debug_motion_stamp_s": epoch_s + (6.1 + index * 0.1),
        }
        for index in range(81)
    ]

    rows, timeline = navigation_video._resample_rows_for_cfr(source_rows, 10.0)

    assert [row["qpos"] for row in rows] == [row["qpos"] for row in source_rows]
    assert timeline["held_frames"] == 0
    assert timeline["source_rows_used"] == 81
    assert timeline["encoded_duration_s"] == pytest.approx(8.1)
    assert all(
        (age := navigation_video._nav_status_age_s(row)) is not None
        and 0.0 <= age <= math.ulp(row["t"])
        for row in rows
    )


def test_native_navigation_video_hides_stale_and_overhead_lidar_only_from_presentation():
    fresh_row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "timeline_source_stamp_s": 10.1,
        "timeline_hold_age_s": 0.1,
        "z": 0.5,
        "lidar_world": [
            [1.0, 0.0, 0.2],
            [1.0, 0.0, 3.2],
        ],
        "local_map": {
            "enabled": True,
            "obstacle_points_fresh": True,
            "obstacle_points": [
                [1.0, 0.1, 0.3, 1.0],
                [1.0, 0.1, 3.2, 1.0],
            ],
        },
    }

    visible = navigation_video._presentation_lidar_points(fresh_row)
    planner_visible = navigation_video._presentation_planner_obstacle_points(fresh_row)

    assert [point.tolist() for point in visible] == [[1.0, 0.0, 0.2]]
    assert [point.tolist() for point in planner_visible] == [[1.0, 0.1, 0.3]]
    assert fresh_row["lidar_world"] == [
        [1.0, 0.0, 0.2],
        [1.0, 0.0, 3.2],
    ]
    assert fresh_row["local_map"]["obstacle_points"] == [
        [1.0, 0.1, 0.3, 1.0],
        [1.0, 0.1, 3.2, 1.0],
    ]

    scan_row = {
        **fresh_row,
        "local_map": {
            "enabled": True,
            "obstacle_points_fresh": True,
            "obstacle_points": [],
            "collision": {
                "live": True,
                "complete": True,
                "occupied_points": [[1.2, 0.0, 0.4], [1.2, 0.0, 3.2]],
            },
        },
    }
    scan_visible = navigation_video._presentation_planner_obstacle_points(scan_row)
    assert [point.tolist() for point in scan_visible] == [[1.2, 0.0, 0.4]]

    stale_row = dict(fresh_row, t=11.0, timeline_hold_age_s=0.9)
    assert navigation_video._presentation_lidar_points(stale_row) == []
    assert navigation_video._presentation_planner_obstacle_points(stale_row) == []


def test_motion_log_lidar_sampling_filters_overhead_before_spending_point_budget():
    points = np.asarray(
        [[float(index), 0.0, 3.0, 10.0] for index in range(20)]
        + [[0.2 * float(index), 1.0, 0.6, 20.0] for index in range(6)]
        + [[10.0 + float(index), 1.0, 0.6, 30.0] for index in range(12)],
        dtype=np.float32,
    )

    sampled = sensors._motion_log_lidar_sample(
        points,
        max_points=4,
        robot_xyz=[0.0, 0.0, 0.5],
    )

    assert sampled.shape == (4, 4)
    assert np.all(sampled[:, 2] <= 2.3)
    assert np.count_nonzero(sampled[:, 0] < 4.0) == 3
    assert np.count_nonzero(sampled[:, 0] >= 10.0) == 1


def test_local_planner_inset_draws_raw_lidar_and_planner_obstacles_as_separate_layers():
    pytest.importorskip("cv2", reason="local-planner rendering requires the optional vision extra")
    row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "timeline_hold_age_s": 0.0,
        "x": 0.0,
        "y": 0.0,
        "z": 0.5,
        "yaw": 0.0,
        "lidar_world": [[0.6, -0.4, 0.4]],
        "local_map": {
            "enabled": True,
            "obstacle_points_fresh": True,
            "obstacle_points": [[0.9, 0.4, 0.4, 1.0]],
        },
    }
    panel_size = 360
    frame = navigation_video._render_local_planner_inset(
        np.zeros((720, 1280, 3), dtype=np.uint8),
        row,
        panel_size=panel_size,
    )
    origin = (1280 - panel_size - 12, 12)
    center = (panel_size // 2, panel_size // 2 + 12)
    pixels_per_m = panel_size * 0.43 / 2.0

    def patch_has_color(world_xy, color):
        pixel = navigation_video._world_xy_to_panel(
            *world_xy,
            robot_x=0.0,
            robot_y=0.0,
            robot_yaw=0.0,
            center=center,
            pixels_per_m=pixels_per_m,
        )
        patch = frame[
            origin[1] + pixel[1] - 3 : origin[1] + pixel[1] + 4,
            origin[0] + pixel[0] - 3 : origin[0] + pixel[0] + 4,
        ]
        expected = np.asarray(color, dtype=np.float32) * 0.94
        color_error = np.linalg.norm(
            patch.astype(np.float32) - expected.reshape(1, 1, 3),
            axis=2,
        )
        return bool(np.any(color_error <= 3.0))

    assert patch_has_color((0.6, -0.4), navigation_video._RAW_LIDAR_BGR)
    assert patch_has_color((0.9, 0.4), navigation_video._PLANNER_OBSTACLE_BGR)


def test_navigation_video_reduces_all_scene_lights_before_rendering():
    headlight = SimpleNamespace(
        diffuse=np.asarray([0.6, 0.5, 0.4], dtype=np.float32),
        ambient=np.asarray([0.3, 0.2, 0.1], dtype=np.float32),
        specular=np.asarray([0.09, 0.06, 0.03], dtype=np.float32),
    )
    model = SimpleNamespace(
        light_diffuse=np.asarray([[0.8, 0.7, 0.6]], dtype=np.float32),
        light_ambient=np.asarray([[0.4, 0.3, 0.2]], dtype=np.float32),
        light_specular=np.asarray([[0.12, 0.08, 0.04]], dtype=np.float32),
        vis=SimpleNamespace(headlight=headlight),
    )
    before = {
        name: np.asarray(getattr(model, name)).copy()
        for name in ("light_diffuse", "light_ambient", "light_specular")
    }
    headlight_before = {
        name: np.asarray(getattr(headlight, name)).copy()
        for name in ("diffuse", "ambient", "specular")
    }

    navigation_video._apply_presentation_light_gain(model, 0.65)

    for name, values in before.items():
        assert np.allclose(getattr(model, name), values * 0.65)
    for name, values in headlight_before.items():
        assert np.allclose(getattr(headlight, name), values * 0.65)


def test_navigation_video_luma_metrics_detect_clipped_white_frames():
    frame = np.asarray([[[255, 255, 255], [20, 30, 40]]], dtype=np.uint8)

    metrics = navigation_video._frame_luma_metrics(frame)

    assert metrics["white_clip_fraction"] == pytest.approx(0.5)
    assert metrics["pure_white_fraction"] == pytest.approx(0.5)
    assert metrics["luma_p50"] < metrics["luma_p99"]


def test_native_navigation_video_labels_fused_cost_cells_and_unknown_provenance():
    sampled_grid = {
        "fresh": True,
        "complete": False,
        "risk_cells_total": 364,
        "risk_cells_returned": 320,
    }

    assert navigation_video._fused_cost_status_text(sampled_grid) == (
        "fused cost cells 320/364  |  occupancy+terrain/unknown  |  "
        "sampled/unknown  |  fresh"
    )
    assert navigation_video._fused_cost_provenance_label(
        {"provenance": {"source_layers": ["occupancy", "terrain"]}}
    ) == "occupancy+terrain"


def test_native_navigation_video_discloses_presentation_filter_and_separates_sensor_legends():
    assert navigation_video._presentation_filter_status_text() == (
        "presentation filter: overhead raw lidar + planner obstacles > robot+1.8m hidden"
    )

    sensor_legend = navigation_video._sensor_overlay_legend()
    candidate_legend = navigation_video._candidate_overlay_legend()
    assert [label for label, _color in sensor_legend] == [
        "raw lidar",
        "planner obstacles",
    ]
    assert navigation_video._RAW_LIDAR_BGR != navigation_video._PLANNER_OBSTACLE_BGR
    assert not {
        label for label, _color in sensor_legend
    }.intersection(label for label, _color in candidate_legend)


def test_native_navigation_video_shows_local_planner_decision_layers():
    points = navigation_video._path3([[1.0, 2.0, 3.0], [float("nan"), 0.0, 0.0], [4.0, 5.0]])
    assert len(points) == 1
    assert points[0].tolist() == [1.0, 2.0, 3.0]

    renderer_source = (ROOT / "sim" / "scripts" / "mujoco" / "native_navigation_video.py").read_text(encoding="utf-8")
    acceptance_source = (ROOT / "sim" / "scripts" / "mujoco" / "native_navigation_acceptance.py").read_text(
        encoding="utf-8"
    )
    assert '"text_overlay": True' in renderer_source
    assert '"inset_overlay": bool(show_debug_inset)' in renderer_source
    assert "active_only: bool = True" in renderer_source
    assert "show_debug_inset: bool = True" in renderer_source
    assert 'camera_preset: str = "overview"' in renderer_source
    assert "show_goal: bool = True" in renderer_source
    assert '"local_candidates"' in renderer_source
    assert '"planner_local_map"' in renderer_source
    assert '"--nav-status-json", str(nav_status)' in acceptance_source
    assert '"--local-planner-debug-candidates"' not in acceptance_source
    assert '"--local-map-debug-points"' in acceptance_source
    assert "render_native_navigation_video(" in acceptance_source


def test_scan_video_shows_executing_path_after_replan_failure(monkeypatch):
    cv2 = pytest.importorskip("cv2", reason="local-planner rendering requires the optional vision extra")
    row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "local_path": [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5]],
        "local_diagnostics": {
            "active": True,
            "path_found": True,
            "tracking": {"active": True, "trajectory_id": 7},
            "final_safety": {"stopped": False},
        },
        "local_planner_debug": {"valid": True, "timestamp_s": 10.1},
        "local_planner_metrics": {"last_scan_failure": {"reason": "collision_restart_limit"}},
        "local_candidates": [],
    }
    labels = []
    arrows = []
    monkeypatch.setattr(cv2, "putText", lambda image, text, *args: labels.append(text))
    monkeypatch.setattr(cv2, "arrowedLine", lambda image, start, end, *args, **kwargs: arrows.append((start, end)))

    navigation_video._render_local_planner_inset(np.zeros((720, 1280, 3), dtype=np.uint8), row)

    assert navigation_video._local_path_bgr(row) == navigation_video._SELECTED_BGR
    assert any(label.startswith("EXECUTING TRAJECTORY 7") for label in labels)
    assert not any("NO SELECTED CANDIDATE" in label for label in labels)
    assert "robot pose" in labels
    assert ((220, 244), (220, 220)) in arrows


@pytest.mark.parametrize("state", ["stale", "frozen", "finished", "inactive", "missing_path", "stopped"])
def test_scan_video_does_not_mark_inactive_tracking_green(state):
    row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "local_path": [[0.0, 0.0, 0.5], [1.0, 0.0, 0.5]],
        "local_diagnostics": {"active": True, "path_found": True, "tracking": {"active": True}},
    }
    if state == "stale":
        row["t"] = 11.0
    elif state == "frozen":
        row["local_diagnostics"]["tracking"]["execution_frozen"] = True
    elif state == "finished":
        row["local_diagnostics"]["tracking"]["finished"] = True
    elif state == "inactive":
        row["local_diagnostics"]["active"] = False
    elif state == "missing_path":
        row["local_path"] = []
    else:
        row["local_diagnostics"]["final_safety"] = {"stopped": True}

    assert navigation_video._local_path_bgr(row) != navigation_video._SELECTED_BGR


def test_local_planner_visualization_uses_distinct_candidate_colors_and_selected_green():
    pytest.importorskip("cv2", reason="local-planner rendering requires the optional vision extra")
    assert navigation_video._candidate_bgr("feasible", selected=False) != navigation_video._candidate_bgr(
        "collision_blocked", selected=False
    )
    assert navigation_video._candidate_bgr("terrain_blocked", selected=False) != navigation_video._candidate_bgr(
        "collision_blocked", selected=False
    )
    assert navigation_video._candidate_bgr("terrain_cost", selected=False) != navigation_video._candidate_bgr(
        "terrain_blocked", selected=False
    )
    assert navigation_video._candidate_bgr("feasible", selected=True) == (48, 245, 72)
    assert navigation_video._local_path_bgr(
        {
            "t": 10.2,
            "nav_status_stamp_s": 10.1,
            "local_reason": "recovery_path",
            "local_candidates": [],
        }
    ) == navigation_video._RECOVERY_BGR
    goal_row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "local_reason": "goal_reached",
        "local_diagnostics": {"goal_reached": True},
    }
    assert navigation_video._local_goal_reached(goal_row) is True
    stopped_row = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "local_reason": "control_ready",
        "local_diagnostics": {"final_safety": {"stopped": True}},
        "local_planner_debug": {"valid": True, "timestamp_s": 10.1},
        "local_candidates": [{"selected": True}],
    }
    assert navigation_video._local_path_bgr(stopped_row) == navigation_video._STOPPED_BGR
    stopped_row["local_diagnostics"] = {"near_field_stop": True}
    assert navigation_video._local_path_bgr(stopped_row) == navigation_video._STOPPED_BGR
    stale_row = {
        "t": 11.0,
        "local_planner_debug": {"valid": True, "timestamp_s": 10.0},
        "local_candidates": [{"selected": True}],
        "local_map": {"enabled": True},
    }
    assert navigation_video._planner_snapshot_is_fresh(stale_row) is False
    assert navigation_video._effective_local_candidates(stale_row) == []
    assert navigation_video._effective_local_map(stale_row) == {}
    fresh_local_map = {
        "t": 10.2,
        "nav_status_stamp_s": 10.1,
        "local_map": {"enabled": True, "obstacle_points": [[1.0, 0.0, 0.2]]},
    }
    assert navigation_video._effective_local_map(fresh_local_map) == fresh_local_map["local_map"]
    stale_safety_row = {
        "t": 11.0,
        "nav_status_stamp_s": 10.0,
        "local_reason": "recovery_path",
        "local_diagnostics": {
            "near_field_stop": True,
            "recovery_state": 2,
            "final_safety": {"stopped": True},
        },
    }
    assert navigation_video._local_safety_stopped(stale_safety_row) is False
    assert navigation_video._local_is_recovery(stale_safety_row) is False
    stale_map_row = {
        "t": 11.0,
        "nav_status_stamp_s": 10.0,
        "x": 0.0,
        "y": 0.0,
        "yaw": 0.0,
        "local_map": {
            "enabled": True,
            "obstacle_points": [[0.5, 0.0, 0.0, 1.0]],
            "traversability": {
                "fresh": True,
                "rows": 2,
                "cols": 2,
                "resolution_m": 0.2,
                "origin_xy": [0.0, 0.0],
                "risk_cells": [[0, 0, 100.0]],
            },
        },
    }
    no_map_row = dict(stale_map_row)
    no_map_row["local_map"] = {}
    blank = np.zeros((270, 480, 3), dtype=np.uint8)
    assert np.array_equal(
        navigation_video._render_local_planner_inset(blank, stale_map_row),
        navigation_video._render_local_planner_inset(blank, no_map_row),
    )
    assert navigation_video._traversability_is_complete({"complete": True}) is True
    assert navigation_video._traversability_is_complete(
        {"rows": 60, "cols": 60, "risk_cells": [[0, 0, 100.0]]}
    ) is False
    assert navigation_video._snapshot_age_s(
        {
            "nav_status_stamp_s": 100.0,
            "local_planner_debug": {"valid": False, "timestamp_s": 0.0},
        }
    ) is None

    non_contiguous_bgr = np.zeros((720, 1280, 3), dtype=np.uint8)[:, :, ::-1]
    assert not non_contiguous_bgr.flags.c_contiguous
    frame = navigation_video._render_local_planner_inset(
        non_contiguous_bgr,
            {
                "t": 10.2,
                "nav_status_stamp_s": 10.15,
                "x": 0.0,
                "y": 0.0,
                "yaw": 0.0,
                "local_planner_debug": {"valid": True, "timestamp_s": 10.1},
            "local_candidates": [
                {
                    "state": "feasible",
                    "selected": False,
                    "path": [[0.0, 0.0, 0.0], [2.0, 0.5, 0.0]],
                },
                {
                    "state": "collision_blocked",
                    "selected": False,
                    "path": [[0.0, 0.0, 0.0], [1.5, -0.8, 0.0]],
                },
            ],
            "local_path": [[0.0, 0.0, 0.0], [2.5, 0.0, 0.0]],
            "local_map": {
                "enabled": True,
                "obstacle_points": [[1.0, 0.0, 0.0, 0.4]],
                "traversability": {
                    "rows": 4,
                    "cols": 4,
                    "resolution_m": 0.5,
                    "origin_xy": [-1.0, -1.0],
                    "complete": False,
                    "risk_cells_total": 8,
                    "risk_cells": [[2, 2, 90.0]],
                },
            },
        },
        panel_size=360,
    )
    assert frame.shape == (720, 1280, 3)
    assert np.count_nonzero(frame) > 0
    selected_pixel = navigation_video._world_xy_to_panel(
        1.0,
        0.0,
        robot_x=0.0,
        robot_y=0.0,
        robot_yaw=0.0,
        center=(180, 192),
        pixels_per_m=360 * 0.43 / 2.0,
    )
    selected_bgr = frame[12 + selected_pixel[1], 1280 - 360 - 12 + selected_pixel[0]]
    assert int(selected_bgr[1]) > int(selected_bgr[2])


def test_native_navigation_video_hides_roof_without_hiding_robot_visuals():
    names = ["roof_deck_main", "roof_strip_east", "chassis", "FR_wheel"]
    fake_mujoco = SimpleNamespace(
        mjtObj=SimpleNamespace(mjOBJ_GEOM=1),
        mj_id2name=lambda _model, _kind, geom_id: names[geom_id],
    )
    model = SimpleNamespace(ngeom=len(names), geom_group=[0, 0, 5, 5])

    navigation_video._hide_observer_occluders(fake_mujoco, model)

    assert model.geom_group == [4, 4, 5, 5]


def test_native_acceptance_manifest_declares_exact_product_chain():
    manifest = json.loads(
        (ROOT / "config" / "acceptance" / "mujoco" / "navigation.json").read_text(
            encoding="utf-8"
        )
    )

    contracts = manifest["contracts"]
    assert contracts["sensor_inputs"] == ["rt/lidar/raw_frame", "rt/imu/raw"]
    assert contracts["terrain_output"] == "rt/nav/traversability"
    assert "rt/nav/command/request" in contracts["navigation_inputs"]
    assert "rt/nav/goal_pose" not in contracts["navigation_inputs"]
    assert contracts["navigation_command_ack"] == "rt/nav/command/ack"
    assert contracts["navigation_goal_status"] == "rt/nav/goal/status"
    assert contracts["navigation_command_transport"] == "typed_dds_request_ack"
    assert contracts["locomotion_input"] == "rt/nav/cmd_vel"
    assert contracts["local_path_role"] == "dds_telemetry_and_preview"
    assert contracts["path_follower_role"] == "embedded_before_cmd_vel_gate"
    assert "Python global planner" in contracts["forbidden_compute"]
    assert manifest["phases"]["no_motion"]["publish_cmd_vel"] is False
    assert manifest["phases"]["motion"]["publish_cmd_vel"] is True
    assert manifest["runtime_tolerances"]["sim_hardware_realtime_factor"] == 1.0
    assert manifest["runtime_tolerances"]["input_future_tolerance_s"] == 0.05
    assert manifest["frame_contract"]["traversability_geometry_frame_current"] == "map"
    assert manifest["frame_contract"]["traversability_header_frame_current"] == "map"
    slam_config = (ROOT / manifest["paths"]["slam_config"]).read_text(encoding="utf-8")
    assert "r_il: [0.7071067812, 0.0, 0.7071067812, 0.0, -1.0, 0.0, 0.7071067812, 0.0, -0.7071067812]" in slam_config
    assert "t_il: [0.402876074867229, 0.0, 0.0582019450665819]" in slam_config
    assert "navigation_body_from_imu_translation: [0.0, 0.0, 0.0]" in slam_config
    assert manifest["runtime_tolerances"]["track_against_map_period_s"] == 5.0
    assert manifest["thresholds"]["min_track_against_map_successes"] == 1
    assert manifest["asset_builder"]["kind"] == "saved_map_plan_gate"
    assert manifest["asset_builder"]["map_source"] == "mujoco_lidar"
    assert manifest["world"] == ""
    assert manifest["map_dir"] == "build/mujoco_native_navigation_acceptance/prepared_assets/same_source_map"


@pytest.mark.parametrize(
    ("manifest_name", "command_timeout_ms", "heartbeat_timeout_ms", "apply_timeout_ms"),
    [
        ("navigation.json", 200, 500, 500),
        ("multifloor.json", 200, 500, 1500),
        ("industrial_park_60m.json", 500, 10000, 30000),
    ],
)
def test_native_navigation_manifest_uses_physical_driver_bridge(
    manifest_name: str,
    command_timeout_ms: int,
    heartbeat_timeout_ms: int,
    apply_timeout_ms: int,
):
    manifest = acceptance._load_manifest(
        ROOT / "config" / "acceptance" / "mujoco" / manifest_name
    )

    assert "cmd_vel_tap" not in manifest["binaries"]
    assert manifest["binaries"]["driver_bridge"] == {
        "env": "LINGTU_MUJOCO_DRIVER_BRIDGE_BIN",
        "candidates": [
            "build/windows-native-dds-adapter/Release/lingtu_mujoco_driver_bridge.exe",
            "build/mujoco_native_dds/lingtu_mujoco_driver_bridge",
        ],
    }
    assert manifest["driver_runtime"] == {
        "max_linear_mps": 1.0,
        "max_angular_rps": 1.0,
        "command_timeout_ms": command_timeout_ms,
        "heartbeat_timeout_ms": heartbeat_timeout_ms,
        "apply_timeout_ms": apply_timeout_ms,
    }
    assert manifest["contracts"]["locomotion_input"] == "rt/nav/cmd_vel"
    assert manifest["contracts"]["locomotion_state"] == "rt/driver/control_state"
    assert manifest["contracts"]["locomotion_ack_source"] == "physical_mujoco_step"


def test_native_navigation_runner_has_no_diagnostic_tap_in_formal_path():
    source = (
        ROOT / "sim" / "scripts" / "mujoco" / "native_navigation_acceptance.py"
    ).read_text(encoding="utf-8")

    assert "cmd_vel_tap" not in source
    assert "--cmd-vel-tap-bin" not in source
    assert "--cmd-vel-timeout-s" not in source
    assert "_native_driver_runtime_launch(" in source
    assert "*driver_runtime.driver_bridge_args" in source
    assert '"ack_source": "physical_mujoco_step"' in source


@pytest.mark.parametrize("start", [[-1.0, 0.0, 0.65, 0.0], [1.0, -2.0, 0.65, math.pi]])
def test_sensor_start_args_accept_negative_coordinates(start):
    parsed = sensors._build_parser().parse_args(acceptance._sensor_start_args(start))
    assert [float(value) for value in parsed.start.split(",")] == start[:3]
    assert parsed.start_yaw_deg == pytest.approx(math.degrees(start[3]))


def test_sensor_runtime_can_use_only_observed_lidar():
    manifest = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/local_scan_lidar.json")
    args = acceptance._sensor_runtime_args(manifest)
    parsed = sensors._build_parser().parse_args(args)
    assert parsed.navigation_fixture_synthetic_ground is False


def test_multifloor_merged_manifest_locks_runtime_octoplanner3d_constraints():
    manifest = acceptance._load_manifest(
        ROOT / "config" / "acceptance" / "mujoco" / "multifloor.json"
    )

    assert manifest["asset_builder"]["scene_preset"] == "multifloor_stack_3"
    assert manifest["asset_builder"]["resolution"] == 0.09
    assert manifest["asset_builder"]["support_dilation_cells"] == 2
    assert manifest["start"][:3] == [7.0, -0.8, 0.46]
    assert math.isclose(manifest["start"][3], math.pi)
    assert manifest["goal"][:3] == [7.4, 2.8, 4.035]
    start_args = acceptance._sensor_start_args(manifest["start"])
    assert start_args[start_args.index("--start-yaw-deg") + 1] == "180.0"
    constraints = manifest["planner_constraints"]
    assert constraints["obstacle_clearance_radius_cells"] == 4
    assert constraints["obstacle_clearance_weight"] == 2.0
    assert constraints["support_height_m"] == 0.435
    assert constraints["max_step_height_m"] == 0.23
    assert constraints["max_slope"] == 0.0
    args = acceptance._planner_constraint_args(manifest)
    assert args[args.index("--octo-max-step-height-m") + 1] == "0.23"
    assert args[args.index("--octo-support-height-m") + 1] == "0.435"
    sensor_args = acceptance._sensor_runtime_args(manifest)
    assert sensor_args[sensor_args.index("--publish-hz") + 1] == "10.0"
    assert sensor_args[sensor_args.index("--mid360-samples-per-frame") + 1] == "6000"
    assert "--publish-odom-prior" in sensor_args
    assert manifest["mapd_runtime"]["stale_ms"] == 3000
    assert manifest["navigation_runtime"]["local_planner"] == "scan"
    assert manifest["thresholds"]["require_traversability"] is False
    runtime_args = acceptance._path_follower_args(manifest["navigation_runtime"])
    assert runtime_args[runtime_args.index("--path-follower-goal-tolerance-m") + 1] == "0.05"
    assert runtime_args[runtime_args.index("--path-follower-max-accel-mps2") + 1] == "0.5"
    assert runtime_args[runtime_args.index("--goal-reached-m") + 1] == "0.1"
    assert runtime_args[runtime_args.index("--waypoint-reached-m") + 1] == "0.2"
    assert acceptance._scan_follower_environment(manifest["navigation_runtime"]) == {
        "LINGTU_NAV_SCAN_TIME_FORWARD_S": "0.8",
        "LINGTU_NAV_SCAN_HEADING_ERROR_RAD": "0.8",
        "LINGTU_NAV_SCAN_POSITION_GAIN": "0.8",
        "LINGTU_NAV_SCAN_YAW_GAIN": "1.5",
        "LINGTU_NAV_SCAN_MAX_VX_MPS": "0.75",
        "LINGTU_NAV_SCAN_MAX_VY_MPS": "0.35",
        "LINGTU_NAV_SCAN_MAX_YAW_RATE_RAD_S": "1",
    }
    assert manifest["driver_runtime"]["apply_timeout_ms"] == 1500


def test_nav_3d_course_uses_surface_graph_constraints():
    manifest = acceptance._load_manifest(
        ROOT / "config" / "acceptance" / "mujoco" / "nav_3d_course.json"
    )

    constraints = manifest["planner_constraints"]
    assert constraints["ground_support"] is True
    assert constraints["support_height_m"] == 0.45
    assert constraints["support_height_tolerance_m"] == 0.11
    assert constraints["max_step_height_m"] == 0.25
    assert constraints["max_slope"] == 0.0
    assert constraints["lowest_traversable_only"] is False


def test_industrial_park_navigation_matches_global_and_local_clearance_contracts():
    manifest = acceptance._load_manifest(
        ROOT / "config" / "acceptance" / "mujoco" / "industrial_park_60m.json"
    )

    assert "robot_radius_m" not in manifest["planner_constraints"]
    assert manifest["navigation_runtime"]["corridor_lookahead_m"] == 1.2
    assert manifest["sensor_runtime"].get("publish_odom_prior") is not True
    assert "odom_prior_velocity_window_s" not in manifest["sensor_runtime"]
    assert manifest["sensor_runtime"]["stop_on_nav_goal_reached"] is True
    assert manifest["sensor_runtime"]["mid360_samples_per_frame"] == 10000
    assert manifest["sensor_runtime"]["imu_hz"] == 200.0
    assert manifest["sensor_runtime"]["scan_time_profile"] == "physical_rolling"
    assert manifest["runtime_tolerances"]["sim_hardware_realtime_factor"] == 0.5
    assert manifest["sensor_runtime"]["physics_integrator"] == "euler"
    assert manifest["sensor_runtime"]["physical_rolling_sample_mode"] == "subscan"
    assert manifest["telemetry_log"]["hz"] == 10.0
    assert manifest["telemetry_log"]["lidar_points"] == 640
    assert manifest["slam_runtime"]["provider"] == "ltlio"
    assert manifest["navigation_runtime"]["status_period_s"] == 0.5
    assert "debug_candidate_limit" not in manifest["navigation_runtime"]
    assert "debug_local_map_points" not in manifest["navigation_runtime"]
    assert manifest["phases"]["motion"]["duration_s"] == 600.0
    assert manifest["thresholds"]["startup_timeout_s"] == 120.0
    assert manifest["thresholds"]["startup_ready_stable_s"] == 3.0
    assert manifest["thresholds"]["min_input_gate_ready_fraction"] == 0.98
    assert manifest["thresholds"]["max_odom_tf_rejections"] == 5
    assert manifest["thresholds"]["max_cloud_pose_rejections"] == 5
    assert manifest["thresholds"]["max_consecutive_input_stale_s"] == 1.0
    assert manifest["thresholds"]["max_navigation_loop_overrun_p99_ms"] == 100.0
    assert manifest["thresholds"]["max_navigation_loop_overrun_peak_ms"] == 250.0
    assert "max_navigation_loop_overrun_ms" not in manifest["thresholds"]
    assert "max_sim_hardware_lag_observed_s" not in manifest["thresholds"]
    assert "max_sim_hardware_consecutive_catch_up_steps" not in manifest["thresholds"]
    assert manifest["thresholds"]["require_slam_tracking"] is True
    assert manifest["thresholds"]["require_slam_accuracy"] is True
    assert manifest["thresholds"]["require_navigation_safety_contracts"] is True
    assert manifest["thresholds"]["require_video_artifact"] is False
    assert acceptance.RUNTIME_EVIDENCE_SAMPLE_PERIOD_S == 0.20
    assert acceptance.SENSOR_PUBLISHER_PROBE_TIMEOUT_S == 60.0
    sensor_args = acceptance._sensor_runtime_args(manifest)
    assert "--stop-on-nav-goal-reached" in sensor_args
    assert "--publish-odom-prior" not in sensor_args
    assert manifest["navigation_runtime"]["local_planner"] == "scan"
    assert manifest["thresholds"]["require_goal_reached"] is True
    assert "--odom-prior-velocity-window-s" not in sensor_args
    assert sensor_args[sensor_args.index("--scan-time-profile") + 1] == "physical_rolling"
    assert "--navigation-fixture-cloud-points" not in sensor_args
    assert sensor_args[sensor_args.index("--imu-hz") + 1] == "200.0"
    assert sensor_args[sensor_args.index("--physical-rolling-sample-mode") + 1] == "subscan"
    assert sensor_args[sensor_args.index("--physics-integrator") + 1] == "euler"
    source = (ROOT / "sim" / "scripts" / "mujoco" / "native_navigation_acceptance.py").read_text(encoding="utf-8")
    assert '"--corridor-lookahead-m"' in source
    endpoint_source = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "main.cpp"
    ).read_text(encoding="utf-8")
    config_source = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "app" / "config" / "build.cpp"
    ).read_text(encoding="utf-8")
    assert "buildExecutorConfig(cfg)" in endpoint_source
    assert "buildLocalPlannerParams(cfg)" in endpoint_source
    assert "out.scan.cylinderRadius = cfg.collision_cylinder_radius_m;" in config_source
    assert "out.scan.cylinderOffset = cfg.collision_cylinder_offset_m;" in config_source
    assert "octo.robot_radius = cfg.collision_cylinder_radius_m;" in config_source
    assert "octo.body_offset_m = cfg.collision_cylinder_offset_m;" in config_source
    assert "footprintPadding" not in config_source
    assert endpoint_source.count("auto safety_config = commandSafetyConfig(cfg);") == 1


def test_video_capture_uses_live_telemetry_rate_instead_of_encoder_fps():
    settings = acceptance._motion_capture_settings(
        record_video=True,
        record_telemetry=True,
        video_cfg={"fps": 24.0, "lidar_points": 640},
        telemetry_cfg={"hz": 10.0, "lidar_points": 320},
    )

    assert settings == (10.0, 640)


def test_video_only_capture_defaults_to_ten_hz_live_sampling():
    settings = acceptance._motion_capture_settings(
        record_video=True,
        record_telemetry=False,
        video_cfg={"fps": 30.0, "lidar_points": 512},
        telemetry_cfg={},
    )

    assert settings == (10.0, 512)


def test_no_motion_truth_capture_defaults_to_telemetry_rate_without_lidar_points():
    settings = acceptance._motion_capture_settings(
        record_video=False,
        record_telemetry=False,
        record_truth=True,
        video_cfg={},
        telemetry_cfg={},
    )

    assert settings == (10.0, 0)


def test_sensor_runner_accepts_explicit_lidar_mount_and_static_truth_sampling():
    args = sensors._build_parser().parse_args(
        [
            "--lidar-body-name",
            "lidar1_link",
            "--lidar-site-name",
            "lidar1_link_site",
            "--sample-static-truth",
        ]
    )

    assert args.lidar_body_name == "lidar1_link"
    assert args.lidar_site_name == "lidar1_link_site"
    assert args.sample_static_truth is True


def test_mujoco_engine_exposes_explicit_integrator_override(monkeypatch):
    integrators = SimpleNamespace(
        mjINT_EULER=10,
        mjINT_RK4=11,
        mjINT_IMPLICIT=12,
        mjINT_IMPLICITFAST=13,
    )
    monkeypatch.setitem(sys.modules, "mujoco", SimpleNamespace(mjtIntegrator=integrators))
    engine = object.__new__(MuJoCoEngine)
    engine._model = SimpleNamespace(
        opt=SimpleNamespace(integrator=integrators.mjINT_RK4, timestep=0.001)
    )
    engine._physics_dt = 0.001
    engine._sensor_tick_residual_s = 0.0004

    assert engine.physics_integrator == "rk4"
    assert engine.set_physics_integrator("euler") == "euler"
    assert engine._model.opt.integrator == integrators.mjINT_EULER
    with pytest.raises(ValueError, match="unsupported MuJoCo integrator"):
        engine.set_physics_integrator("bogus")

    assert engine.set_physics_timestep(0.002) == pytest.approx(0.002)
    assert engine._model.opt.timestep == pytest.approx(0.002)
    assert engine._sensor_tick_residual_s == 0.0
    for invalid in (0.0, 0.00049, 0.00501, float("nan")):
        with pytest.raises(
            ValueError,
            match="physics timestep must be in",
        ):
            engine.set_physics_timestep(invalid)


def test_required_video_artifact_blocks_when_not_requested_or_rendering_fails():
    assert (
        acceptance._video_artifact_blocker(
            required=True,
            video_report={"requested": False, "ok": False, "reason": "not_requested"},
        )
        == "native_navigation_video_failed"
    )
    assert (
        acceptance._video_artifact_blocker(
            required=True,
            video_report={"requested": True, "ok": False, "reason": "render_failed"},
        )
        == "native_navigation_video_failed"
    )


def test_video_artifact_gate_accepts_success_and_optional_runs():
    assert (
        acceptance._video_artifact_blocker(
            required=True,
            video_report={
                "requested": True,
                "ok": True,
                "candidate_frames": 12,
                "selected_candidate_frames": 12,
                "local_map_frames": 12,
                "visible_local_map_frames": 8,
                "exact_planner_join_frames": 12,
                "presentation_lighting": {"brightness_ok": True},
            },
        )
        is None
    )
    assert (
        acceptance._video_artifact_blocker(
            required=False,
            video_report={"requested": False, "ok": False},
        )
        is None
    )
    assert (
        acceptance._video_artifact_blocker(
            required=True,
            require_candidates=False,
            video_report={
                "requested": True,
                "ok": True,
                "candidate_frames": 0,
                "selected_candidate_frames": 0,
                "local_map_frames": 12,
                "visible_local_map_frames": 8,
                "exact_planner_join_frames": 12,
                "presentation_lighting": {"brightness_ok": True},
            },
        )
        is None
    )


def test_required_video_artifact_blocks_missing_planner_presentation_evidence():
    base = {
        "requested": True,
        "ok": True,
        "candidate_frames": 12,
        "selected_candidate_frames": 12,
        "local_map_frames": 12,
        "visible_local_map_frames": 8,
        "exact_planner_join_frames": 12,
        "presentation_lighting": {"brightness_ok": True},
    }

    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={**base, "candidate_frames": 0},
    ) == "native_navigation_video_candidates_missing"
    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={**base, "selected_candidate_frames": 0},
    ) == "native_navigation_video_selected_path_missing"
    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={**base, "local_map_frames": 0},
    ) == "native_navigation_video_local_map_missing"
    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={**base, "visible_local_map_frames": 0},
    ) == "native_navigation_video_local_map_not_visible"
    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={**base, "exact_planner_join_frames": 0},
    ) == "native_navigation_video_exact_join_missing"
    assert acceptance._video_artifact_blocker(
        required=True,
        video_report={
            **base,
            "presentation_lighting": {"brightness_ok": False},
        },
    ) is None


def test_video_decode_validation_rejects_ffmpeg_decoder_errors(monkeypatch, tmp_path):
    video_path = tmp_path / "navigation.mp4"
    video_path.write_bytes(b"not-a-real-video")
    monkeypatch.setattr(navigation_video.shutil, "which", lambda _name: "ffmpeg")
    monkeypatch.setattr(
        navigation_video.subprocess,
        "run",
        lambda *_args, **_kwargs: SimpleNamespace(
            returncode=1,
            stderr="Invalid NAL unit size",
        ),
    )

    result = navigation_video._validate_video_decode(video_path)

    assert result["ok"] is False
    assert result["method"] == "ffmpeg_full_decode"
    assert "Invalid NAL unit size" in result["error"]


def test_navigation_fixture_readiness_uses_native_nav_odom_without_slam_status():
    readiness = acceptance._slam_navigation_readiness(
        slam={},
        nav={"has_odom": True, "counters": {"odom": 5}},
        thresholds={"navigation_state_provider": "mujoco_navigation_fixture"},
    )

    assert readiness == "mujoco_navigation_fixture"


def _complete_startup_dependencies(evidence, tmp_path: Path) -> Path:
    evidence.last_nav["control_loop_health"] = {"ready": True, "healthy": True}
    evidence.last_nav["local_map"] = {"collision": {"generation": 1}}
    status = tmp_path / "mapd-status.json"
    status.write_text(
        json.dumps(
            {
                "ready": True,
                "live": True,
                "accepted_observations": 1,
                "map_layers_published_generation": 1,
            }
        ),
        encoding="utf-8",
    )
    return status


@pytest.mark.parametrize("loop_health", [None, {"ready": False, "healthy": False},
                                       {"ready": True, "healthy": False}])
def test_navigation_fixture_startup_waits_for_complete_native_input_gate(tmp_path, loop_health):
    sensor = SimpleNamespace(poll=lambda: None)
    evidence = acceptance.NativeEvidence(
        last_nav={
            "has_odom": True,
            "counters": {"odom": 5},
            "input_gate": {"ready": False},
        },
        last_traversability={"counters": {"published": 5}},
    )
    paths = {
        "nav_status": tmp_path / "missing-nav.json",
        "slam_status": tmp_path / "missing-slam.json",
        "traversability_status": tmp_path / "missing-traversability.json",
    }
    mapd_status = _complete_startup_dependencies(evidence, tmp_path)
    if loop_health is None:
        evidence.last_nav.pop("control_loop_health")
    else:
        evidence.last_nav["control_loop_health"] = loop_health

    ok, _ = acceptance._wait_for_startup(
        sensor=sensor,
        evidence=evidence,
        nav_status=paths["nav_status"],
        slam_status=paths["slam_status"],
        traversability_status=paths["traversability_status"],
        mapd_status=mapd_status,
        timeout_s=0.01,
        thresholds={"navigation_state_provider": "mujoco_navigation_fixture"},
    )
    assert not ok

    evidence.last_nav["input_gate"]["ready"] = True
    ok, reason = acceptance._wait_for_startup(
        sensor=sensor,
        evidence=evidence,
        nav_status=paths["nav_status"],
        slam_status=paths["slam_status"],
        traversability_status=paths["traversability_status"],
        mapd_status=mapd_status,
        timeout_s=0.1,
        thresholds={"navigation_state_provider": "mujoco_navigation_fixture"},
    )
    assert ok
    assert reason == "ready_mujoco_navigation_fixture"


def test_navigation_fixture_startup_requires_configured_stable_ready_window(
    monkeypatch,
    tmp_path,
):
    now = [10.0]
    monkeypatch.setattr(acceptance.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(
        acceptance.time,
        "sleep",
        lambda duration: now.__setitem__(0, now[0] + float(duration)),
    )
    evidence = acceptance.NativeEvidence(
        last_nav={
            "has_odom": True,
            "counters": {"odom": 5},
            "input_gate": {"ready": True},
        },
        last_traversability={"counters": {"published": 5}},
    )
    mapd_status = _complete_startup_dependencies(evidence, tmp_path)

    ok, reason = acceptance._wait_for_startup(
        sensor=SimpleNamespace(poll=lambda: None),
        evidence=evidence,
        nav_status=tmp_path / "missing-nav.json",
        slam_status=tmp_path / "missing-slam.json",
        traversability_status=tmp_path / "missing-traversability.json",
        mapd_status=mapd_status,
        timeout_s=1.0,
        thresholds={
            "navigation_state_provider": "mujoco_navigation_fixture",
            "startup_ready_stable_s": 0.25,
        },
    )

    assert ok
    assert reason == "ready_mujoco_navigation_fixture"
    assert now[0] >= 10.25


def test_navigation_fixture_startup_stable_window_resets_after_ready_dropout(
    monkeypatch,
    tmp_path,
):
    now = [10.0]
    monkeypatch.setattr(acceptance.time, "monotonic", lambda: now[0])
    monkeypatch.setattr(
        acceptance.time,
        "sleep",
        lambda duration: now.__setitem__(0, now[0] + float(duration)),
    )
    ready_sequence = iter((True, True, False, True, True, True, True))
    evidence = SimpleNamespace(
        last_slam={},
        last_nav={
            "has_odom": True,
            "counters": {"odom": 5},
            "input_gate": {"ready": True},
        },
        last_traversability={"counters": {"published": 5}},
    )
    mapd_status = _complete_startup_dependencies(evidence, tmp_path)

    def sample(**_):
        evidence.last_nav["input_gate"]["ready"] = next(ready_sequence, True)

    evidence.sample = sample

    ok, reason = acceptance._wait_for_startup(
        sensor=SimpleNamespace(poll=lambda: None),
        evidence=evidence,
        nav_status=tmp_path / "missing-nav.json",
        slam_status=tmp_path / "missing-slam.json",
        traversability_status=tmp_path / "missing-traversability.json",
        mapd_status=mapd_status,
        timeout_s=1.0,
        thresholds={
            "navigation_state_provider": "mujoco_navigation_fixture",
            "startup_ready_stable_s": 0.25,
        },
    )

    assert ok
    assert reason == "ready_mujoco_navigation_fixture"
    assert now[0] == pytest.approx(10.6)


def test_manifest_inheritance_merges_nested_runtime_sections(tmp_path):
    parent = tmp_path / "parent.json"
    child = tmp_path / "child.json"
    parent.write_text(
        json.dumps({"phases": {"motion": {"duration_s": 10, "publish_cmd_vel": True}}}),
        encoding="utf-8",
    )
    child.write_text(
        json.dumps({"extends": "parent.json", "phases": {"motion": {"duration_s": 90}}}),
        encoding="utf-8",
    )

    manifest = acceptance._load_manifest(child)

    assert manifest["phases"]["motion"] == {"duration_s": 90, "publish_cmd_vel": True}


def test_native_acceptance_rejects_unknown_planner_constraint():
    try:
        acceptance._planner_constraint_args({"planner_constraints": {"invented": 1}})
    except ValueError as exc:
        assert "invented" in str(exc)
    else:
        raise AssertionError("unknown planner constraint must fail closed")


def test_native_acceptance_rejects_unknown_sensor_runtime_option():
    try:
        acceptance._sensor_runtime_args({"sensor_runtime": {"invented": 1}})
    except ValueError as exc:
        assert "invented" in str(exc)
    else:
        raise AssertionError("unknown sensor runtime option must fail closed")


def test_navigation_sensor_assessment_keeps_transport_failures_blocking_but_not_slam_accuracy():
    accuracy_only = acceptance._navigation_sensor_assessment(
        {
            "ok": False,
            "remaining_gaps": [
                "native_slam_not_tracking:DEGRADED",
                "native_slam_quality_low:0.100",
                "native_slam_motion_mismatch:sim_xy=60.0,slam_xy=6.0",
                "native_slam_yaw_mismatch:sim_yaw=1.0,slam_yaw=0.0",
            ],
        },
        {"require_slam_accuracy": False},
    )

    assert accuracy_only["navigation_critical_ok"] is True
    assert accuracy_only["blocking_gaps"] == []
    assert len(accuracy_only["non_blocking_slam_accuracy_gaps"]) == 4

    missing_transport = acceptance._navigation_sensor_assessment(
        {
            "ok": False,
            "remaining_gaps": [
                "native_slam_motion_mismatch:sim_xy=60.0,slam_xy=6.0",
                "native_slam_output_missing:/slam/odometry",
            ],
        },
        {"require_slam_accuracy": False},
    )

    assert missing_transport["navigation_critical_ok"] is False
    assert missing_transport["blocking_gaps"] == ["native_slam_output_missing:/slam/odometry"]


def test_sensor_runtime_options_are_attached_only_to_sensor_process():
    source = (ROOT / "sim/scripts/mujoco/native_navigation_acceptance.py").read_text(encoding="utf-8")
    assert source.count("_sensor_runtime_args(manifest)") == 1
    assert "sensor_args.extend(_sensor_runtime_args(manifest))" in source
    assert source.count("_parent_sensor_diagnostics_args(") == 2
    assert "parent_sensor_diagnostics_path = phase_dir / \"parent_sensor_diagnostics.json\"" in source
    assert "parent_diagnostics_json" not in source


def test_native_endpoint_keeps_lidar_extrinsic_out_of_body_pose_local_planning():
    endpoint_source = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "main.cpp"
    ).read_text(encoding="utf-8")
    input_source = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "input" / "map.cpp"
    ).read_text(encoding="utf-8")
    config_source = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "app" / "config" / "build.cpp"
    ).read_text(encoding="utf-8")

    assert "sensorOriginFromBody" in input_source
    assert "inputs_config.sensor_offset" in endpoint_source
    assert "cfg.sensor_offset_x_m" in endpoint_source
    assert "cfg.sensor_offset_y_m" in endpoint_source
    assert "sensorOffsetX" not in config_source
    assert "sensorOffsetY" not in config_source


def test_cmd_vel_direction_diagnostics_use_body_forward_sign():
    assert sensors._linear_command_direction(0.4, 0.0) == "forward"
    assert sensors._linear_command_direction(-0.4, 0.0) == "reverse"
    assert sensors._linear_command_direction(0.0, 0.4) == "lateral"
    assert sensors._linear_command_direction(0.0, 0.0) == "idle"


def test_motion_phase_rejects_reverse_dominated_control_even_when_it_moves():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=8,
        max_local_path_points=8,
        max_cmd_vel_published=20,
        max_traversability_published=20,
        max_registered_clouds=20,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {
            "nonzero_samples": 20,
            "forward_linear_samples": 1,
            "reverse_linear_samples": 19,
            "lateral_linear_samples": 0,
        },
        "motion": {
            "sim_start_xyz": [0.0, 0.0, 0.48],
            "sim_end_xyz": [1.0, 0.0, 0.48],
            "sim_path_length_xy_m": 1.0,
        },
    }

    _, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "min_forward_linear_command_fraction": 0.8,
            "max_reverse_linear_command_fraction": 0.1,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[2.0, 0.0, 0.3, 0.0],
    )

    assert metrics["command_direction"]["forward_linear_fraction"] == pytest.approx(0.05)
    assert metrics["command_direction"]["reverse_linear_fraction"] == pytest.approx(0.95)
    assert "forward_linear_command_fraction_below_threshold" in blockers
    assert "reverse_linear_command_fraction_above_threshold" in blockers


def test_goal_command_timeout_covers_multifloor_plan(monkeypatch, tmp_path):
    captured = {}

    class Result:
        returncode = 0
        stdout = "accepted"
        stderr = ""

    def fake_run(command, **kwargs):
        captured["command"] = command
        captured["timeout"] = kwargs["timeout"]
        return Result()

    monkeypatch.setattr(acceptance.subprocess, "run", fake_run)
    monkeypatch.setattr(
        acceptance,
        "_native_command",
        lambda binary, *args: [str(binary), *args],
    )

    result = acceptance._goal_command(
        tmp_path / "lingtu_nav_control",
        [7.4, 2.8, 4.15, 0.0],
        220,
        timeout_s=50.0,
    )

    assert result["returncode"] == 0
    option = captured["command"].index("--timeout-ms")
    assert captured["command"][option + 1] == "50000"
    assert captured["timeout"] == 55.0
    request = captured["command"].index("--request-id")
    assert captured["command"][request + 1] == result["request_id"] != ""


def test_deferred_wsl_goal_command_prestarts_wsl_relay_before_trigger(
    monkeypatch,
    tmp_path,
):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(
        acceptance,
        "_native_command",
        lambda binary, *args: ["wsl.exe", "-e", "/tmp/lingtu_nav_control", *args],
    )

    trigger = tmp_path / "goal_control.trigger"
    command = acceptance._deferred_goal_command(
        tmp_path / "lingtu_nav_control",
        [60.0, 0.0, 0.0, 0.0],
        229,
        timeout_s=20.0,
        trigger_path=trigger,
        request_id="test-request",
    )

    assert command[:4] == ["wsl.exe", "-e", "bash", "-lc"]
    assert 'while [ ! -f "$trigger" ]' in command[4]
    assert command[6] == acceptance._wsl_path(trigger)
    assert command[7:10] == ["/tmp/lingtu_nav_control", "goal", "60.0"]
    assert command[-6:-4] == ["--request-id", "test-request"]
    assert command[-4:] == ["--domain-id", "229", "--timeout-ms", "20000"]


def test_multifloor_manifest_locks_runtime_octoplanner3d_constraints():
    manifest = json.loads(
        (ROOT / "config" / "acceptance" / "mujoco" / "multifloor.json").read_text(
            encoding="utf-8"
        )
    )

    assert manifest["asset_builder"]["scene_preset"] == "multifloor_stack_3"
    assert manifest["asset_builder"]["resolution"] == 0.09
    assert manifest["start"][:3] == [7.0, -0.8, 0.46]
    assert manifest["goal"][:3] == [7.4, 2.8, 4.035]
    constraints = manifest["planner_constraints"]
    # The global body follows the SCAN collision cylinder, not a manifest key.
    assert "body_clearance_below_m" not in constraints
    assert constraints["support_height_m"] == 0.435
    assert constraints["max_step_height_m"] == 0.23
    assert constraints["max_slope"] == 0.0
    args = acceptance._planner_constraint_args(manifest)
    assert args[args.index("--octo-max-step-height-m") + 1] == "0.23"
    assert args[args.index("--octo-support-height-m") + 1] == "0.435"


def test_acceptance_prepares_same_source_assets_when_manifest_paths_are_empty(tmp_path, monkeypatch):
    scene_xml = tmp_path / "generated" / "scene.xml"
    map_dir = tmp_path / "generated" / "same_source_map"
    map_dir.mkdir(parents=True)
    scene_xml.write_text("<mujoco/>", encoding="utf-8")
    builder_report = {
        "scene_xml": str(scene_xml),
        "map_dir": str(map_dir),
        "build": {"ok": True},
        "artifact_gate": {"ok": True},
    }
    monkeypatch.delenv("LINGTU_MUJOCO_MAP_DIR", raising=False)
    monkeypatch.setattr(
        acceptance,
        "_run_saved_map_asset_builder",
        lambda _spec, _out_dir: builder_report,
    )
    manifest = {
        "world": "",
        "map_dir": "",
        "asset_builder": {"kind": "saved_map_plan_gate"},
    }

    result = acceptance._prepare_acceptance_assets(manifest, tmp_path / "run")

    assert result["ok"] is True
    assert result["attempted"] is True
    assert Path(manifest["world"]) == scene_xml
    assert Path(manifest["map_dir"]) == map_dir

def test_acceptance_preserves_asset_builder_failure_reason(tmp_path, monkeypatch):
    scene_xml = tmp_path / "generated" / "scene.xml"
    map_dir = tmp_path / "generated" / "same_source_map"
    map_dir.mkdir(parents=True)
    scene_xml.write_text("<mujoco/>", encoding="utf-8")
    monkeypatch.setattr(
        acceptance,
        "_run_saved_map_asset_builder",
        lambda _spec, _out_dir: {
            "scene_xml": str(scene_xml),
            "map_dir": str(map_dir),
            "build": {
                "ok": False,
                "octomap_result": {
                    "success": False,
                    "reason_code": "missing_converter",
                },
            },
            "artifact_gate": {"ok": False, "blockers": ["missing_octomap"]},
        },
    )
    manifest = {
        "world": "",
        "map_dir": "",
        "asset_builder": {"kind": "saved_map_plan_gate"},
    }

    result = acceptance._prepare_acceptance_assets(manifest, tmp_path / "run")

    assert result["ok"] is False
    assert result["reason"] == "asset_builder_incomplete"
    assert result["blockers"] == [
        "asset_octomap_build_failed:missing_converter",
        "asset_artifact_gate_failed",
    ]
    assert result["build"]["octomap_result"]["reason_code"] == "missing_converter"
    assert result["artifact_gate"]["blockers"] == ["missing_octomap"]



def test_preflight_validates_map_formats_and_metadata(tmp_path, monkeypatch):
    map_dir = tmp_path / "map"
    map_dir.mkdir()
    map_pcd = map_dir / "map.pcd"
    map_pcd.write_bytes(b"pcd")
    (map_dir / "metadata.json").write_text(
        json.dumps(
            {
                "artifacts": {
                    "map_pcd": {"path": "map.pcd", "frame_id": "map"},
                },
                "frame_id": "map",
                "schema_version": "lingtu.saved_map_artifacts.v1",
            }
        ),
        encoding="utf-8",
    )

    fake_bin = tmp_path / "native"
    fake_bin.write_bytes(b"native")
    fake_config = tmp_path / "slam.yaml"
    fake_config.write_text("backend: ltlio\n", encoding="utf-8")
    fake_paths = tmp_path / "paths"
    fake_paths.mkdir()
    fake_sensor = tmp_path / "sensor.py"
    fake_sensor.write_text("pass\n", encoding="utf-8")
    fake_policy = tmp_path / "history_285.onnx"
    fake_policy.write_bytes(b"onnx")
    world = tmp_path / "world.xml"
    world.write_text("<mujoco/>", encoding="utf-8")
    manifest = {
        "world": str(world),
        "map_dir": str(map_dir),
        "map_files": {"slam": "map.pcd", "planner": "map.pcd", "metadata": "metadata.json"},
        "source_identity": {
            "map_artifacts": {
                "metadata_schema": "lingtu.saved_map_artifacts.v1",
            }
        },
        "paths": {
            "slam_config": str(fake_config),
            "path_library": str(fake_paths),
            "sensor_runner": str(fake_sensor),
            "policy": str(fake_policy),
        },
        "binaries": {
            name: {"candidates": [str(fake_bin)]}
            for name in (
                "sensor_publisher",
                "slam",
                "traversability",
                "navigation",
                "navigation_control",
                "driver_bridge",
            )
        },
    }
    monkeypatch.delenv("LINGTU_MUJOCO_MAP_DIR", raising=False)
    monkeypatch.setattr(acceptance, "_probe_sensor_publisher", lambda _binary: (True, "dds_enabled"))

    binaries, paths, blockers, provenance = acceptance._preflight(manifest)

    assert not blockers
    assert set(binaries) == set(manifest["binaries"])
    assert paths["slam"] == map_pcd
    assert paths["planner"] == map_pcd
    assert paths["policy"] == fake_policy
    assert provenance["map_format_ok"] is True
    assert provenance["planner_format_ok"] is True
    assert provenance["driver_bridge"] == {
        "path": str(fake_bin),
    }

    metadata = json.loads((map_dir / "metadata.json").read_text(encoding="utf-8"))
    metadata["artifacts"]["map_pcd"]["frame_id"] = "odom"
    (map_dir / "metadata.json").write_text(json.dumps(metadata), encoding="utf-8")
    _, _, blockers, _ = acceptance._preflight(manifest)

    assert "map_artifact_metadata_inconsistent" in blockers


def test_validate_map_accepts_pcd_only_map_without_octomap_file_or_metadata(
    tmp_path, monkeypatch
):
    monkeypatch.delenv("LINGTU_MUJOCO_MAP_DIR", raising=False)
    map_dir = tmp_path / "pcd_only_map"
    map_dir.mkdir()
    map_pcd = map_dir / "map.pcd"
    map_pcd.write_bytes(b"VERSION 0.7\nPOINTS 1\nDATA ascii\n0 0 0\n")
    metadata_path = map_dir / "metadata.json"

    def write_metadata(payload):
        metadata_path.write_text(json.dumps(payload), encoding="utf-8")

    # 1. Explicit map_files.planner = "map.pcd" with no octomap.ot and no artifacts.octomap.
    write_metadata(
        {
            "frame_id": "map",
            "schema_version": "lingtu.saved_map_artifacts.v1",
            "artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "map"}},
        }
    )
    manifest = {
        "map_dir": str(map_dir),
        "map_files": {"slam": "map.pcd", "planner": "map.pcd", "metadata": "metadata.json"},
    }
    paths, blockers, provenance = acceptance._validate_map(manifest)
    assert not blockers
    assert paths["planner"] == map_pcd
    assert provenance["map_format_ok"] is True
    assert provenance["planner_format_ok"] is True

    # 2. Omitted map_files.planner defaults to the .pcd map without requiring octomap.ot.
    paths_default, blockers_default, _ = acceptance._validate_map({"map_dir": str(map_dir)})
    assert not blockers_default
    assert paths_default["planner"] == map_pcd

    # 3. Alternate point_cloud / slam artifact keys and top-level frame_id fallback work.
    for payload in (
        {"frame_id": "map", "artifacts": {"point_cloud": {"path": "map.pcd", "frame_id": "map"}}},
        {"frame_id": "map", "artifacts": {"slam": {"frame_id": "map"}}},
        {"frame_id": "map"},
    ):
        write_metadata(payload)
        _, variant_blockers, _ = acceptance._validate_map(manifest)
        assert not variant_blockers

    # 4. Frame mismatch on map_pcd or missing top-level frame_id is still rejected.
    write_metadata(
        {"frame_id": "map", "artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "odom"}}}
    )
    _, mismatch_blockers, _ = acceptance._validate_map(manifest)
    assert "map_artifact_metadata_inconsistent" in mismatch_blockers

    write_metadata({"artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "map"}}})
    _, no_frame_blockers, _ = acceptance._validate_map(manifest)
    assert "map_artifact_metadata_inconsistent" in no_frame_blockers

    # 5. Empty .pcd planner file reports format failure without claiming octomap_format_invalid.
    write_metadata(
        {"frame_id": "map", "artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "map"}}}
    )
    map_pcd.write_bytes(b"")
    _, empty_blockers, _ = acceptance._validate_map(manifest)
    assert "map_format_invalid" in empty_blockers
    assert "planner_map_format_invalid" in empty_blockers
    assert "octomap_format_invalid" not in empty_blockers
    map_pcd.write_bytes(b"VERSION 0.7\n")

    # 6. Retired .ot/.bt planner artifacts are rejected even if file and metadata exist.
    for retired_name in ("octomap.ot", "map.bt"):
        (map_dir / retired_name).write_bytes(b"retired-octomap")
        write_metadata(
            {
                "frame_id": "map",
                "artifacts": {
                    "map_pcd": {"path": "map.pcd", "frame_id": "map"},
                    "octomap": {"path": retired_name, "frame_id": "map"},
                },
            }
        )
        retired_manifest = {
            "map_dir": str(map_dir),
            "map_files": {"slam": "map.pcd", "planner": retired_name, "metadata": "metadata.json"},
        }
        _, retired_blockers, retired_provenance = acceptance._validate_map(retired_manifest)
        assert "planner_map_format_invalid" in retired_blockers
        assert retired_provenance["planner_format_ok"] is False


def test_native_runtime_inputs_mirror_and_wsl_arg_support_pcd_only_map(
    monkeypatch, tmp_path
):
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))
    monkeypatch.setattr(
        acceptance,
        "_artifact_storage_probe",
        lambda _path: (True, "wsl_ext4_unc"),
    )
    monkeypatch.setattr(
        acceptance,
        "_wsl_path",
        lambda path: "/tmp/mirrored/" + Path(path).as_posix().split("/")[-2] + "/" + Path(path).name,
    )
    map_dir = tmp_path / "prepared" / "same_source_map"
    map_dir.mkdir(parents=True)
    (map_dir / "map.pcd").write_bytes(b"pcd-only-map")
    (map_dir / "metadata.json").write_text(
        json.dumps(
            {
                "map_name": "same_source_map",
                "frame_id": "map",
                "created_at": "12345",
                "artifacts": {"map_pcd": {"path": "map.pcd", "frame_id": "map"}},
            }
        )
        + "\n",
        encoding="utf-8",
    )
    manifest = {
        "map_dir": str(map_dir),
        "map_files": {"slam": "map.pcd", "planner": "map.pcd", "metadata": "metadata.json"},
    }
    paths, blockers, _ = acceptance._validate_map(manifest)
    assert not blockers

    mirrored, report = acceptance._mirror_native_runtime_inputs(paths, tmp_path / "run")

    assert report["ok"] is True
    assert mirrored["planner"] == mirrored["map_dir"] / "map.pcd"
    assert mirrored["planner"].read_bytes() == b"pcd-only-map"
    assert not (mirrored["map_dir"] / "octomap.ot").exists()
    assert acceptance._native_path_arg(
        Path("build/nav_endpoint-current/navd"),
        mirrored["planner"],
        platform_name="nt",
    ).endswith("/same_source_map/map.pcd")


def test_saved_map_plan_gate_supports_stair_showcase_preset(tmp_path):
    assert "stair_showcase" in saved_map_plan_gate.SCENE_PRESETS
    parsed = saved_map_plan_gate.build_parser().parse_args(
        ["--scene-preset", "stair_showcase", "--map-source", "synthetic_hits", "--skip-plan"]
    )
    assert saved_map_plan_gate.effective_start_goal(parsed) == (
        [-1.0, 0.0, 0.465],
        [5.9, 0.0, 1.155],
    )

    scene_xml = tmp_path / "scene.xml"
    saved_map_plan_gate.generate_scene_xml(
        scene_xml, length=10.0, width=6.0, scene_preset="stair_showcase"
    )
    assert 'model="thunderv4_stair_showcase"' in scene_xml.read_text(encoding="utf-8")

    geoms = saved_map_plan_gate._stair_showcase_map_geoms()
    geom_names = {geom["name"] for geom in geoms}
    assert {"lower_landing", "mid_landing", "upper_landing", "step_01", "step_12"} <= geom_names
    assert not any(name.startswith("edge_") or name.endswith("_marker") for name in geom_names)

    points = saved_map_plan_gate.generate_stair_showcase_points(spacing=0.2, hits_per_cell=1)
    assert points
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    zs = [p[2] for p in points]
    assert min(xs) <= -2.5 + 1e-6 and max(xs) >= 7.1 - 1e-6
    assert min(ys) <= -3.0 + 1e-6 and max(ys) >= 3.0 - 1e-6
    assert min(zs) == pytest.approx(0.0)
    assert max(zs) == pytest.approx(0.72)

    stairs_pcd = acceptance._load_manifest(ROOT / "config/acceptance/mujoco/stairs_pcd.json")
    assert stairs_pcd["asset_builder"]["scene_preset"] == "stair_showcase"
    assert stairs_pcd["map_files"]["planner"] == "map.pcd"

def test_phase_evaluator_proves_local_path_is_telemetry_and_follower_is_embedded():
    evidence = acceptance.NativeEvidence(
        samples=5,
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=8,
        max_local_path_points=40,
        max_cmd_vel_published=12,
        max_traversability_published=20,
        max_registered_clouds=20,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 1}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 12},
        "motion": {
            "sim_start_xyz": [0.0, 0.0, 0.48],
            "sim_end_xyz": [0.5, 0.0, 0.48],
            "sim_path_length_xy_m": 0.5,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "min_global_path_points": 2,
            "min_local_path_points": 2,
            "min_cmd_vel_samples": 3,
            "min_motion_m": 0.15,
            "min_goal_distance_reduction_m": 0.1,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert ok
    assert not blockers
    assert metrics["distance_reduction_m"] == 0.5


def test_scan_baseline_does_not_require_traversability_process():
    evidence = acceptance.NativeEvidence(
        samples=5,
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=8,
        max_local_path_points=40,
        max_cmd_vel_published=12,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 1}},
        last_nav={"has_odom": True, "counters": {"odom": 5}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 12},
        "motion": {
            "sim_start_xyz": [0.0, 0.0, 0.48],
            "sim_end_xyz": [-0.5, 0.0, 0.48],
            "sim_path_length_xy_m": 0.5,
        },
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_traversability": False,
            "navigation_state_provider": "mujoco_navigation_fixture",
            "max_motion_slam_map_xy_error_m": 0.2,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.48, 0.0],
    )

    assert ok, blockers
    assert "motion_slam_map_pose_error_too_large" not in blockers
    assert "goal_distance_did_not_decrease" not in blockers
    assert "registered_cloud_not_consumed_by_traversability" not in blockers
    assert "traversability_not_published" not in blockers


def test_multifloor_goal_metrics_report_xy_z_and_3d_error():
    metrics = acceptance._goal_metrics(
        {
            "motion": {
                "sim_start_xyz": [0.0, 0.0, 0.5],
                "sim_end_xyz": [3.0, 4.0, 2.5],
                "sim_path_length_xy_m": 6.0,
            }
        },
        [3.0, 4.0, 3.0, 0.0],
    )

    assert metrics["end_error_xy_m"] == pytest.approx(0.0)
    assert metrics["end_error_z_m"] == pytest.approx(0.5)
    assert metrics["end_error_3d_m"] == pytest.approx(0.5)


def test_truth_tracking_metrics_project_each_pose_to_current_local_path(tmp_path):
    motion_log = tmp_path / "motion.jsonl"
    rows = [
        {
            "sim_time_s": 10.0,
            "driving": True,
            "x": 0.5,
            "y": 0.2,
            "z": 0.0,
            "local_path": [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
        },
        {
            "sim_time_s": 11.0,
            "driving": True,
            "x": 1.5,
            "y": 0.4,
            "z": 0.3,
            "local_path": [[1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
        },
    ]
    motion_log.write_text(
        "".join(json.dumps(row) + "\n" for row in rows),
        encoding="utf-8",
    )

    metrics = acceptance._trajectory_tracking_metrics(motion_log)

    assert metrics["available"] is True
    assert metrics["samples"] == 2
    assert metrics["elapsed_s"] == pytest.approx(1.0)
    assert metrics["max_xy_error_m"] == pytest.approx(0.4)
    assert metrics["max_3d_error_m"] == pytest.approx(0.5)


def test_motion_strict_arrival_rejects_progress_without_final_goal_arrival():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=120,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_nav={"last_local": {"goal_reached": False}},
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [50.0, 28.0, 0.48],
            "sim_path_length_xy_m": 53.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_goal_reached": True,
            "max_goal_error_m": 0.5,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert not ok
    assert "native_goal_not_reached" in blockers
    assert "final_goal_error_above_threshold" in blockers
    assert metrics["end_distance_m"] > 0.5


def test_motion_rejects_long_path_without_long_net_displacement():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=300,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        goal_reached_observed=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [8.0, 4.0, 0.48],
            "sim_path_length_xy_m": 55.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "min_motion_m": 50.0,
            "min_net_displacement_m": 50.0,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert not ok
    assert metrics["sim_path_length_xy_m"] == 55.0
    assert metrics["net_displacement_xy_m"] == 5.0
    assert "net_displacement_below_threshold" in blockers


def test_motion_rejects_host_realtime_instability_even_if_navigation_arrives():
    evidence = acceptance.NativeEvidence(
        samples=100,
        input_gate_ready_samples=50,
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=120,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        goal_reached_observed=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "sim_hardware_pacing": {
            "max_lag_observed_s": 9.6,
            "max_consecutive_steps": 4020,
        },
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [56.0, 32.0, 0.48],
            "sim_path_length_xy_m": 70.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_goal_reached": True,
            "max_goal_error_m": 0.5,
            "min_input_gate_ready_fraction": 0.65,
            "max_sim_hardware_lag_observed_s": 2.0,
            "max_sim_hardware_consecutive_catch_up_steps": 1000,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert not ok
    assert metrics["input_gate_ready_fraction"] == 0.5
    assert "input_gate_ready_fraction_below_threshold" in blockers
    assert "sim_hardware_lag_above_threshold" in blockers
    assert "sim_hardware_catch_up_streak_above_threshold" in blockers


def test_native_evidence_tracks_input_sync_rejections_stale_streak_and_loop_overrun(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()

    def sample(*, ready, odom_rejected, cloud_pose_rejected, overrun_ms):
        nav_status.write_text(
            json.dumps(
                    {
                        "input_gate": {"ready": ready},
                        "command_boundary": {"last_accepted": True},
                        "frame_gate": {"odom_rejected": odom_rejected},
                    "cloud_sync": {"pose_rejected": cloud_pose_rejected},
                    "timing_ms": {"overrun": overrun_ms},
                }
            ),
            encoding="utf-8",
        )
        evidence.sample(
            nav_path=nav_status,
            slam_path=missing_slam,
            traversability_path=missing_traversability,
        )

    sample(ready=False, odom_rejected=1, cloud_pose_rejected=1, overrun_ms=2.0)
    sample(ready=True, odom_rejected=2, cloud_pose_rejected=1, overrun_ms=5.0)
    sample(ready=False, odom_rejected=7, cloud_pose_rejected=3, overrun_ms=40.0)
    sample(ready=False, odom_rejected=9, cloud_pose_rejected=6, overrun_ms=110.0)
    sample(ready=True, odom_rejected=9, cloud_pose_rejected=6, overrun_ms=0.0)

    assert evidence.max_odom_tf_rejections == 9
    assert evidence.max_cloud_pose_rejections == 6
    assert evidence.max_consecutive_input_stale_s == pytest.approx(0.4)
    assert evidence.max_navigation_loop_overrun_ms == pytest.approx(110.0)
    assert evidence.to_dict()["max_consecutive_input_stale_s"] == pytest.approx(0.4)


def test_native_evidence_excludes_startup_samples_without_explicit_input_gate(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()

    nav_status.write_text(
        json.dumps(
            {
                "frame_gate": {"odom_rejected": 90},
                "cloud_sync": {"pose_rejected": 80},
                "timing_ms": {"overrun": 700.0},
            }
        ),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
    )

    nav_status.write_text(
        json.dumps(
                {
                    "input_gate": {"ready": True, "reason": "ready"},
                    "command_boundary": {"last_accepted": True},
                    "frame_gate": {"odom_rejected": 1},
                "cloud_sync": {"pose_rejected": 2},
                "timing_ms": {"overrun": 4.0},
            }
        ),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
    )

    assert evidence.samples == 2
    assert evidence.motion_health_samples == 1
    assert evidence.input_gate_ready_samples == 1
    assert evidence.max_odom_tf_rejections == 1
    assert evidence.max_cloud_pose_rejections == 2
    assert evidence.max_navigation_loop_overrun_ms == pytest.approx(4.0)


def test_native_evidence_starts_motion_health_only_after_command_is_accepted(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()

    nav_status.write_text(
        json.dumps({"input_gate": {"ready": True, "reason": "ready"}}),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
    )
    assert evidence.motion_health_samples == 0

    nav_status.write_text(
        json.dumps(
            {
                "input_gate": {"ready": True, "reason": "ready"},
                "command_boundary": {"last_accepted": True},
            }
        ),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
    )
    assert evidence.motion_health_samples == 1
    assert evidence.input_gate_ready_samples == 1


def test_native_evidence_can_read_final_status_without_polluting_motion_health(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()

    nav_status.write_text(
        json.dumps(
            {
                "input_gate": {"ready": True, "reason": "ready"},
                "command_boundary": {"last_accepted": True},
                "frame_gate": {"odom_rejected": 1},
            }
        ),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
    )

    nav_status.write_text(
        json.dumps(
            {
                "input_gate": {"ready": False, "reason": "collision_stale"},
                "frame_gate": {"odom_rejected": 99},
            }
        ),
        encoding="utf-8",
    )
    evidence.sample(
        nav_path=nav_status,
        slam_path=missing_slam,
        traversability_path=missing_traversability,
        collect_motion_health=False,
    )

    assert evidence.motion_health_samples == 1
    assert evidence.input_gate_ready_samples == 1
    assert evidence.max_odom_tf_rejections == 1
    assert evidence.last_nav["input_gate"]["reason"] == "collision_stale"


def test_motion_health_collection_stops_at_sensor_motion_complete_marker(tmp_path):
    marker = tmp_path / "motion_complete.json"

    assert acceptance._motion_health_collection_active(marker) is True
    marker.write_text('{"complete":true}\n', encoding="utf-8")
    assert acceptance._motion_health_collection_active(marker) is False


def test_native_evidence_freezes_motion_health_after_goal_reached_during_sensor_teardown(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()

    def sample(
        *,
        ready: bool,
        odom_rejected: int,
        cloud_pose_rejected: int,
        overrun_ms: float,
        goal_reached: bool = False,
    ) -> None:
        nav_status.write_text(
            json.dumps(
                    {
                        "input_gate": {"ready": ready, "reason": "ready" if ready else "odom_stale"},
                        "command_boundary": {"last_accepted": True},
                        "frame_gate": {"odom_rejected": odom_rejected},
                    "cloud_sync": {"pose_rejected": cloud_pose_rejected},
                    "timing_ms": {"overrun": overrun_ms},
                    "last_local": {"goal_reached": goal_reached},
                    "motion_stop_evidence": {"state": "CONFIRMED" if goal_reached else "NOT_REQUESTED"},
                }
            ),
            encoding="utf-8",
        )
        evidence.sample(
            nav_path=nav_status,
            slam_path=missing_slam,
            traversability_path=missing_traversability,
        )

    sample(ready=True, odom_rejected=1, cloud_pose_rejected=2, overrun_ms=4.0)
    sample(ready=True, odom_rejected=1, cloud_pose_rejected=2, overrun_ms=6.0, goal_reached=True)
    # The sensor runner still owns shutdown. Its post-goal stream loss must not
    # pollute the completed motion interval's navigation health evidence.
    sample(ready=False, odom_rejected=80, cloud_pose_rejected=90, overrun_ms=570.0)
    sample(ready=False, odom_rejected=100, cloud_pose_rejected=110, overrun_ms=800.0)

    assert evidence.samples == 4
    assert evidence.motion_health_samples == 2
    assert evidence.input_gate_ready_samples == 2
    assert evidence.max_odom_tf_rejections == 1
    assert evidence.max_cloud_pose_rejections == 2
    assert evidence.max_consecutive_input_stale_s == 0.0
    assert evidence.max_navigation_loop_overrun_ms == pytest.approx(6.0)
    assert evidence.goal_reached_observed is True
    assert evidence.last_nav["input_gate"]["reason"] == "odom_stale"
    _, _, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={"min_input_gate_ready_fraction": 0.98, "require_continuous_map_tracking": False},
        evidence=evidence,
        sensor_report={
            "motion": {
                "sim_start_xyz": [0.0, 0.0, 0.0],
                "sim_end_xyz": [0.0, 0.0, 0.0],
                "sim_path_length_xy_m": 0.0,
            }
        },
        goal=[0.0, 0.0, 0.0, 0.0],
    )
    assert metrics["motion_health_samples"] == 2
    assert metrics["input_gate_ready_fraction"] == pytest.approx(1.0)


def test_native_evidence_reports_loop_overrun_distribution_and_peak_context(tmp_path):
    nav_status = tmp_path / "nav.json"
    missing_slam = tmp_path / "missing-slam.json"
    missing_traversability = tmp_path / "missing-traversability.json"
    evidence = acceptance.NativeEvidence()
    overruns_ms = [2.0] * 98 + [80.0, 110.96]

    for sample_index, overrun_ms in enumerate(overruns_ms, start=1):
        nav_status.write_text(
            json.dumps(
                    {
                        "input_gate": {"ready": True, "reason": "ready"},
                        "command_boundary": {"last_accepted": True},
                        "frame_gate": {"odom_rejected": 0},
                    "cloud_sync": {"pose_rejected": 0},
                    "timing_ms": {"loop": round(50.0 + overrun_ms, 2), "overrun": overrun_ms},
                    "last_local": {"reason": "path_found", "goal_reached": False},
                    "stamp_s": float(sample_index),
                    "status_sequence": sample_index,
                }
            ),
            encoding="utf-8",
        )
        evidence.sample(
            nav_path=nav_status,
            slam_path=missing_slam,
            traversability_path=missing_traversability,
        )
        evidence.sample(
            nav_path=nav_status,
            slam_path=missing_slam,
            traversability_path=missing_traversability,
        )

    report = evidence.to_dict()
    assert report["samples"] == 200
    assert report["motion_health_samples"] == 200
    assert report["navigation_loop_overrun_samples_ms"] == overruns_ms
    assert report["navigation_loop_overrun_p95_ms"] == pytest.approx(2.0)
    assert report["navigation_loop_overrun_p99_ms"] == pytest.approx(80.0)
    assert report["max_navigation_loop_overrun_ms"] == pytest.approx(110.96)
    assert report["max_navigation_loop_overrun_context"] == {
        "evidence_sample": 199,
        "status_stamp_s": 100.0,
        "status_sequence": 100,
        "overrun_ms": 110.96,
        "timing_ms": {"loop": 160.96, "overrun": 110.96},
        "input_gate_ready": True,
        "input_gate_reason": "ready",
        "local_reason": "path_found",
        "goal_reached": False,
    }


def test_loop_history_recovers_spike_between_polls_and_deduplicates():
    evidence = acceptance.NativeEvidence()
    def nav(first, values, events=()):
        return {"timing_ms": {"overrun": 0}, "control_loop_health": {
            "total_samples": first + len(values) - 1,
            "history": {"first_sequence": first, "overruns_ms": values, "overruns": events},
        }}
    evidence._collect_loop_history(nav(1, [800, 0]), False)
    batch = nav(1, [800, 0, 0, 189, 0], [
        {"sequence": 4, "work_ms": 199, "runtime_ms": 194,
         "nav_tick_ms": 123, "final_control_ms": 67,
         "sensor_take_ms": .75, "sensor_apply_ms": 1.25, "thread_cpu_ms": 84},
    ])
    evidence._collect_loop_history(batch, True)
    evidence._collect_loop_history(batch, True)
    evidence._collect_loop_history(nav(3, [0, 189, 0, 0, 0]), True)
    assert evidence.navigation_loop_overrun_samples_ms == [0, 189, 0, 0, 0]
    assert evidence.max_navigation_loop_overrun_ms == 189
    assert evidence.navigation_loop_overrun_percentile_ms(99) == 189
    assert evidence.navigation_loop_missing_samples == 0
    assert evidence.max_navigation_loop_overrun_context == {
        "cycle_sequence": 4, "overrun_ms": 189,
        "cycle_timing": {"sequence": 4, "work_ms": 199, "runtime_ms": 194,
                         "nav_tick_ms": 123, "final_control_ms": 67,
                         "sensor_take_ms": .75, "sensor_apply_ms": 1.25, "thread_cpu_ms": 84},
    }
    evidence._collect_loop_history(nav(10, [0, 0]), True)
    assert evidence.navigation_loop_missing_samples == 2


def test_loop_history_rejects_reset_or_invalid_batch_without_faking_zero_latency():
    evidence = acceptance.NativeEvidence()
    for health in (
        {"total_samples": 2, "history": {"first_sequence": 1, "overruns_ms": [0]}},
        {"total_samples": 1, "history": {"first_sequence": 1, "overruns_ms": [float("nan")]}},
        {},
    ):
        evidence._collect_loop_history({"control_loop_health": health}, True)
    assert evidence.navigation_loop_missing_samples == 3
    assert not evidence.navigation_loop_history_seen
    assert not evidence.navigation_loop_overrun_samples_ms


def test_motion_rejects_native_input_sync_and_control_loop_health_regressions():
    evidence = acceptance.NativeEvidence(
        samples=100,
        motion_health_samples=100,
        input_gate_ready_samples=97,
        max_odom_tf_rejections=6,
        max_cloud_pose_rejections=8,
        max_consecutive_input_stale_s=1.2,
        navigation_loop_overrun_samples_ms=[570.0] * 100,
        max_navigation_loop_overrun_ms=570.0,
        max_navigation_loop_overrun_context={"evidence_sample": 100, "overrun_ms": 570.0},
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=120,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        goal_reached_observed=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [56.0, 32.0, 0.48],
            "sim_path_length_xy_m": 70.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_goal_reached": True,
            "max_goal_error_m": 0.5,
            "min_input_gate_ready_fraction": 0.98,
            "max_odom_tf_rejections": 5,
            "max_cloud_pose_rejections": 5,
            "max_consecutive_input_stale_s": 1.0,
            "max_navigation_loop_overrun_p99_ms": 100.0,
            "max_navigation_loop_overrun_peak_ms": 250.0,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert not ok
    assert metrics["input_gate_ready_fraction"] == pytest.approx(0.97)
    assert metrics["odom_tf_rejections"] == 6
    assert metrics["cloud_pose_rejections"] == 8
    assert metrics["max_consecutive_input_stale_s"] == pytest.approx(1.2)
    assert metrics["navigation_loop_overrun_p95_ms"] == pytest.approx(570.0)
    assert metrics["navigation_loop_overrun_p99_ms"] == pytest.approx(570.0)
    assert metrics["max_navigation_loop_overrun_ms"] == pytest.approx(570.0)
    assert metrics["max_navigation_loop_overrun_context"]["overrun_ms"] == pytest.approx(570.0)
    assert "input_gate_ready_fraction_below_threshold" in blockers
    assert "odom_tf_rejections_above_threshold" in blockers
    assert "cloud_pose_rejections_above_threshold" in blockers
    assert "consecutive_input_stale_above_threshold" in blockers
    assert "navigation_loop_overrun_p99_above_threshold" in blockers
    assert "navigation_loop_overrun_peak_above_threshold" in blockers


def test_motion_loop_health_allows_one_bounded_spike_when_p99_is_healthy():
    overruns_ms = [4.0] * 199 + [110.96]
    evidence = acceptance.NativeEvidence(
        samples=200,
        motion_health_samples=200,
        input_gate_ready_samples=200,
        navigation_loop_overrun_samples_ms=overruns_ms,
        navigation_loop_history_seen=True,
        max_navigation_loop_overrun_ms=110.96,
        max_navigation_loop_overrun_context={"evidence_sample": 200, "overrun_ms": 110.96},
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=311,
        max_local_path_points=101,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        goal_reached_observed=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [56.0, 32.0, 0.48],
            "sim_path_length_xy_m": 70.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_goal_reached": True,
            "max_goal_error_m": 0.5,
            "min_input_gate_ready_fraction": 0.98,
            "max_navigation_loop_overrun_p99_ms": 100.0,
            "max_navigation_loop_overrun_peak_ms": 250.0,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert ok, blockers
    assert metrics["navigation_loop_overrun_p95_ms"] == pytest.approx(4.0)
    assert metrics["navigation_loop_overrun_p99_ms"] == pytest.approx(4.0)
    assert metrics["max_navigation_loop_overrun_ms"] == pytest.approx(110.96)
    assert metrics["max_navigation_loop_overrun_context"]["overrun_ms"] == pytest.approx(110.96)
    assert "navigation_loop_overrun_p99_above_threshold" not in blockers
    assert "navigation_loop_overrun_peak_above_threshold" not in blockers
    evidence.navigation_loop_history_seen = False
    _, missing_blockers, _ = acceptance._evaluate_phase(
        phase="motion", phase_cfg={"publish_cmd_vel": True},
        thresholds={"max_navigation_loop_overrun_p99_ms": 100.0},
        evidence=evidence, sensor_report=sensor_report, goal=[56.0, 32.0, 0.3, 0.0],
    )
    assert "navigation_loop_complete_history_missing" in missing_blockers


def test_navigation_isolation_can_disable_continuous_map_tracking_gate():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=8,
        max_local_path_points=8,
        max_cmd_vel_published=8,
        max_traversability_published=8,
        max_registered_clouds=8,
        max_path_follower_cmd_norm=0.2,
        max_computed_cmd_norm=0.2,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={
            "state": "TRACKING",
            "track_against_map": {"successes": 0, "consecutive_failures": 99},
        },
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 8},
        "motion": {
            "sim_start_xyz": [0.0, 0.0, 0.48],
            "sim_end_xyz": [0.5, 0.0, 0.48],
            "sim_path_length_xy_m": 0.5,
        },
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={"require_continuous_map_tracking": False},
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert ok
    assert not blockers


def _navigation_isolation_degraded_slam_status():
    return {
        "state": "DEGRADED",
        "has_odom": True,
        "stamp_s": 123.0,
        "odom_prior_enabled": True,
        "odom_prior_active": True,
        "odometry": {
            "frame_id": "odom",
            "child_frame_id": "body",
            "pose": {
                "x": 3.0,
                "y": 4.0,
                "z": 0.48,
                "qx": 0.0,
                "qy": 0.0,
                "qz": 0.0,
                "qw": 1.0,
            },
        },
        "track_against_map": {"successes": 0, "consecutive_failures": 99},
    }


def _navigation_isolation_ready_evidence():
    return acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=8,
        max_local_path_points=8,
        max_cmd_vel_published=8,
        max_traversability_published=8,
        max_registered_clouds=8,
        max_path_follower_cmd_norm=0.2,
        max_computed_cmd_norm=0.2,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_nav={"has_odom": True, "counters": {"odom": 5}},
        last_slam=_navigation_isolation_degraded_slam_status(),
        last_traversability={"counters": {"published": 5}},
    )


def test_startup_allows_degraded_slam_only_for_explicit_valid_odom_prior_isolation(tmp_path):
    evidence = _navigation_isolation_ready_evidence()
    sensor = SimpleNamespace(poll=lambda: None)
    mapd_status = _complete_startup_dependencies(evidence, tmp_path)

    ok, reason = acceptance._wait_for_startup(
        sensor=sensor,
        evidence=evidence,
        nav_status=tmp_path / "missing-nav.json",
        slam_status=tmp_path / "missing-slam.json",
        traversability_status=tmp_path / "missing-traversability.json",
        mapd_status=mapd_status,
        timeout_s=0.1,
        thresholds={"allow_degraded_slam_for_navigation_isolation": True},
    )

    assert ok
    assert reason == "ready_navigation_isolation_odom_prior"


def test_startup_keeps_product_default_closed_for_degraded_slam(tmp_path):
    evidence = _navigation_isolation_ready_evidence()
    sensor = SimpleNamespace(poll=lambda: None)
    mapd_status = _complete_startup_dependencies(evidence, tmp_path)

    ok, reason = acceptance._wait_for_startup(
        sensor=sensor,
        evidence=evidence,
        nav_status=tmp_path / "missing-nav.json",
        slam_status=tmp_path / "missing-slam.json",
        traversability_status=tmp_path / "missing-traversability.json",
        mapd_status=mapd_status,
        timeout_s=0.1,
        thresholds={},
    )

    assert not ok
    assert reason == "native_runtime_startup_timeout"


def test_phase_allows_degraded_slam_only_with_complete_navigation_isolation_evidence():
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 8},
        "motion": {
            "sim_start_xyz": [0.0, 0.0, 0.48],
            "sim_end_xyz": [0.5, 0.0, 0.48],
            "sim_path_length_xy_m": 0.5,
        },
    }
    thresholds = {
        "allow_degraded_slam_for_navigation_isolation": True,
        "require_continuous_map_tracking": False,
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds=thresholds,
        evidence=_navigation_isolation_ready_evidence(),
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert ok
    assert not blockers

    invalid_cases = (
        ("default_closed", lambda evidence: None, {}),
        (
            "prior_inactive",
            lambda evidence: evidence.last_slam.__setitem__("odom_prior_active", False),
            thresholds,
        ),
        (
            "slam_odometry_invalid",
            lambda evidence: evidence.last_slam["odometry"]["pose"].__setitem__("x", float("nan")),
            thresholds,
        ),
        (
            "nav_has_no_odom",
            lambda evidence: evidence.last_nav.__setitem__("has_odom", False),
            thresholds,
        ),
        (
            "nav_received_no_odom",
            lambda evidence: evidence.last_nav["counters"].__setitem__("odom", 0),
            thresholds,
        ),
    )
    for case_name, mutate, case_thresholds in invalid_cases:
        evidence = _navigation_isolation_ready_evidence()
        mutate(evidence)
        ok, blockers, _ = acceptance._evaluate_phase(
            phase="motion",
            phase_cfg={"publish_cmd_vel": True},
            thresholds=case_thresholds,
            evidence=evidence,
            sensor_report=sensor_report,
            goal=[1.0, 0.0, 0.3, 0.0],
        )
        assert not ok, case_name
        assert "slam_not_tracking" in blockers, case_name


@pytest.mark.parametrize(
    "stop_state, committed_reason, acknowledged_request, accepted",
    [
        ("CONFIRMED", "", "", True),
        ("NOT_REQUESTED", "goal_reached", "requested-goal", True),
        ("NOT_REQUESTED", "", "requested-goal", False),
        ("NOT_REQUESTED", "goal_reached", "different-goal", False),
        ("PENDING", "goal_reached", "requested-goal", False),
    ],
)
def test_motion_strict_arrival_accepts_native_goal_and_pose_within_tolerance(
    stop_state, committed_reason, acknowledged_request, accepted,
):
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=120,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_nav={
            "last_local": {"goal_reached": True},
            "last_plan": {"reason": committed_reason},
            "motion_stop_evidence": {"state": stop_state},
            "command_boundary": {
                "last_kind": "goal",
                "last_accepted": True,
                "last_request_id": acknowledged_request,
            },
        },
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 10}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [55.8, 31.9, 0.48],
            "sim_path_length_xy_m": 61.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={
            "require_goal_reached": True,
            "max_goal_error_m": 0.5,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
        goal_request_id="requested-goal",
    )

    assert ok is accepted
    assert blockers == ([] if accepted else ["native_goal_not_reached"])
    assert metrics["end_distance_m"] < 0.5


def test_motion_goal_latch_accepts_native_sensor_runner_terminal_observation():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=120,
        max_local_path_points=40,
        max_cmd_vel_published=500,
        max_traversability_published=500,
        max_registered_clouds=500,
        max_path_follower_cmd_norm=0.4,
        max_computed_cmd_norm=0.4,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_nav={"last_local": {"goal_reached": False}},
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 1}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "goal_reached_early": True,
        "cmd_vel": {"nonzero_samples": 500},
        "motion": {
            "sim_start_xyz": [3.0, 4.0, 0.48],
            "sim_end_xyz": [55.8, 31.9, 0.48],
            "sim_path_length_xy_m": 61.0,
        },
    }

    ok, blockers, metrics = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": True},
        thresholds={"require_goal_reached": True, "max_goal_error_m": 0.5},
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[56.0, 32.0, 0.3, 0.0],
    )

    assert ok
    assert "native_goal_not_reached" not in blockers
    assert metrics["native_goal_reached"] is True


def test_no_motion_accepts_embedded_command_stopped_by_final_safety():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=6,
        max_local_path_points=101,
        max_traversability_published=10,
        max_registered_clouds=10,
        pre_safety_command_samples=2,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 1}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "motion": {"available": True},
        "cmd_vel": {"nonzero_samples": 0},
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={"min_global_path_points": 2, "min_local_path_points": 2},
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert ok
    assert not blockers


def test_no_motion_rejects_stale_map_tracking_and_static_pose_drift():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=60,
        max_local_path_points=101,
        max_traversability_published=10,
        max_registered_clouds=10,
        pre_safety_command_samples=2,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={
            "state": "TRACKING",
            "has_odom": True,
            "track_against_map": {
                "successes": 2,
                "last_success_age_s": 12.0,
                "consecutive_failures": 8,
            },
        },
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 0},
        "motion": {
            "available": True,
            "slam_map_xy_error_m": 4.5,
            "slam_odom_xy_m": 4.2,
        },
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={
            "min_global_path_points": 2,
            "min_local_path_points": 2,
            "max_track_against_map_success_age_s": 3.0,
            "max_consecutive_track_against_map_failures": 3,
            "max_no_motion_slam_map_xy_error_m": 0.35,
            "max_no_motion_slam_odom_xy_m": 0.35,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[7.4, 2.8, 4.15, 0.0],
    )

    assert not ok
    assert "continuous_map_tracking_stale" in blockers
    assert "continuous_map_tracking_degraded" in blockers
    assert "no_motion_slam_map_pose_drift" in blockers
    assert "no_motion_slam_odom_drift" in blockers


def test_no_motion_reports_missing_slam_measurements_without_claiming_drift():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=2,
        max_local_path_points=2,
        pre_safety_command_samples=1,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={
            "state": "LOCALIZING",
            "has_odom": False,
            "track_against_map": {"successes": 0},
        },
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 0},
        "motion": {
            "available": True,
            "slam_map_pose": None,
            "slam_map_xy_error_m": None,
            "slam_odom_xy_m": 0.0,
        },
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={
            "require_traversability": False,
            "max_no_motion_slam_map_xy_error_m": 0.35,
            "max_no_motion_slam_odom_xy_m": 0.35,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert not ok
    assert "no_motion_slam_map_pose_unavailable" in blockers
    assert "no_motion_slam_odom_unavailable" in blockers
    assert "no_motion_slam_map_pose_drift" not in blockers
    assert "no_motion_slam_odom_drift" not in blockers


def test_no_motion_reports_missing_mujoco_truth_without_claiming_pose_drift():
    evidence = acceptance.NativeEvidence(
        plan_accepted=True,
        local_path_found=True,
        max_global_path_points=2,
        max_local_path_points=2,
        pre_safety_command_samples=1,
        local_path_role="dds_telemetry_and_preview",
        path_follower_role="embedded_before_cmd_vel_gate",
        command_transport="typed_dds_request_ack",
        max_command_requests=1,
        max_command_acks=1,
        command_last_accepted=True,
        last_slam={"state": "TRACKING", "track_against_map": {"successes": 1}},
    )
    sensor_report = {
        "command_source": "dds",
        "policy_loaded": True,
        "cmd_vel": {"nonzero_samples": 0},
        "motion": {"available": False, "reason": "mujoco_state_not_sampled"},
    }

    ok, blockers, _ = acceptance._evaluate_phase(
        phase="no_motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds={
            "require_traversability": False,
            "max_no_motion_slam_map_xy_error_m": 0.35,
            "max_no_motion_slam_odom_xy_m": 0.35,
        },
        evidence=evidence,
        sensor_report=sensor_report,
        goal=[1.0, 0.0, 0.3, 0.0],
    )

    assert not ok
    assert "no_motion_mujoco_truth_unavailable" in blockers
    assert "no_motion_slam_map_pose_drift" not in blockers
    assert "no_motion_slam_odom_drift" not in blockers


def test_motion_rejects_non_identity_map_odom_with_mislabeled_traversability():
    evidence = acceptance.NativeEvidence(
        last_slam={
            "map_odom_tf": {
                "tx": 0.308,
                "ty": 0.0,
                "tz": 0.0,
                "qw": 1.0,
            }
        }
    )
    contract = {
        "traversability_geometry_frame_current": "odom",
        "traversability_header_frame_current": "map",
        "navigation_query_frame": "map",
        "map_odom_identity_translation_tolerance_m": 0.05,
        "map_odom_identity_rotation_tolerance_rad": 0.05,
    }

    result = acceptance._traversability_frame_contract(evidence, contract)

    assert result["status"] == "mismatch"
    assert result["map_odom_non_identity"] is True
    assert result["mislabeled"] is True


def test_motion_accepts_non_identity_map_odom_after_traversability_transform():
    evidence = acceptance.NativeEvidence(
        last_slam={"map_odom_tf": {"tx": 0.308, "ty": 0.0, "tz": 0.0, "qw": 1.0}},
        last_traversability={
            "has_map_odom_tf": True,
            "frame_contract": {
                "odom_input_frame": "odom",
                "cloud_input_frame": "body",
                "geometry_frame": "map",
                "header_frame": "map",
                "map_odom_tf_age_s": 0.05,
            },
        },
    )
    contract = {
        "traversability_geometry_frame_current": "map",
        "traversability_header_frame_current": "map",
        "navigation_query_frame": "map",
        "max_map_odom_tf_age_s": 0.6,
        "map_odom_identity_translation_tolerance_m": 0.05,
        "map_odom_identity_rotation_tolerance_rad": 0.05,
    }

    result = acceptance._traversability_frame_contract(evidence, contract)

    assert result["status"] == "aligned"
    assert result["map_odom_non_identity"] is True
    assert result["mislabeled"] is False
    assert result["transform_ready"] is True


def test_evidence_treats_small_future_tf_age_as_fresh(tmp_path):
    traversability = tmp_path / "traversability.json"
    traversability.write_text(
        json.dumps(
            {
                "frame_contract": {"map_odom_tf_age_s": -0.007},
                "counters": {"published": 1},
            }
        ),
        encoding="utf-8",
    )
    evidence = acceptance.NativeEvidence()

    evidence.sample(
        nav_path=tmp_path / "missing-nav.json",
        slam_path=tmp_path / "missing-slam.json",
        traversability_path=traversability,
    )

    assert evidence.min_map_odom_tf_age_s == 0.007


def test_native_control_waits_for_business_ack_and_local_path_is_telemetry_only():
    client = (ROOT / "src" / "nav" / "cpp" / "client" / "client.cpp").read_text(encoding="utf-8")
    endpoint_loop = (
        ROOT / "src" / "nav" / "cpp" / "endpoint" / "nav" / "app" / "loop.cpp"
    ).read_text(encoding="utf-8")
    executor = (ROOT / "src" / "nav" / "cpp" / "navigation" / "executor.cpp").read_text(encoding="utf-8")

    write_start = client.index("NavigationCommandReceipt writeCommandReceipt(")
    write_end = client.index("std::string writeCommand(", write_start)
    write_body = client[write_start:write_end]
    assert "kNavCommandRequest" in client
    assert "kNavCommandAck" in client
    register_index = write_body.index("registerNavigationAck(")
    publish_index = write_body.index("dds_write(command_writer", register_index)
    ack_index = write_body.index("waitForAckUntil(", publish_index)
    assert register_index < publish_index < ack_index
    ack_retry_start = write_body.index(
        "for (int ack_attempt = 0; ack_attempt < kNavigationCommandAckWriteAttempts"
    )
    ack_retry_end = write_body.index("if (!observation.has_value())", ack_retry_start)
    ack_retry_body = write_body[ack_retry_start:ack_retry_end]
    assert "command_ack_timeout_retry" in ack_retry_body
    assert "waitForAckUntil(" in ack_retry_body
    assert "active_request_id =" not in ack_retry_body
    assert "active_request_id," in ack_retry_body
    assert "final_ack_attempt" in ack_retry_body

    tick_index = endpoint_loop.index("autonomy_tick.tick(")
    telemetry_index = endpoint_loop.index(
        "publish_local_path(out.local_path_map, timing);",
        tick_index,
    )
    assert tick_index < telemetry_index
    telemetry_helper_start = endpoint_loop.index("auto publish_local_path =")
    telemetry_helper_end = endpoint_loop.index("\n  };", telemetry_helper_start)
    telemetry_helper = endpoint_loop[telemetry_helper_start:telemetry_helper_end]
    assert "dds.publish(OutputEvent{LocalPathOutput{path}})" in telemetry_helper
    assert "drainLocalPath" not in endpoint_loop

    route_tick_start = executor.index("ExecutionOutput Executor::tickRoute(")
    route_tick_end = executor.index("ExecutionOutput Executor::tickRecovery(", route_tick_start)
    route_tick = executor[route_tick_start:route_tick_end]
    planner_index = route_tick.index("local_planner_.plan(")
    follower_index = route_tick.index("follower_.follow(plan,", planner_index)
    assert planner_index < follower_index

def test_policy_cpu_threads_are_bounded_and_reported(monkeypatch):
    state = {"cpu": 8, "interop": 8}

    def set_num_threads(value):
        state["cpu"] = int(value)

    def set_num_interop_threads(value):
        state["interop"] = int(value)

    fake_torch = SimpleNamespace(
        set_num_threads=set_num_threads,
        get_num_threads=lambda: state["cpu"],
        set_num_interop_threads=set_num_interop_threads,
        get_num_interop_threads=lambda: state["interop"],
    )
    monkeypatch.setitem(sys.modules, "torch", fake_torch)

    report = sensors._configure_policy_cpu_threads(Path("policy.pt"), 1)

    assert report == {
        "backend": "torchscript",
        "requested_cpu_threads": 1,
        "active_cpu_threads": 1,
        "active_interop_threads": 1,
    }
    with pytest.raises(ValueError, match="policy-cpu-threads"):
        sensors._configure_policy_cpu_threads(Path("policy.pt"), 0)


def test_sensor_runtime_performance_controls_are_explicit_and_validated():
    arguments = acceptance._sensor_runtime_args(
        {
            "sensor_runtime": {
                "physics_timestep_s": 0.002,
                "policy_cpu_threads": 1,
            }
        }
    )

    assert arguments[arguments.index("--physics-timestep-s") + 1] == "0.002"
    assert arguments[arguments.index("--policy-cpu-threads") + 1] == "1"

    with pytest.raises(ValueError, match="physics timestep"):
        acceptance._sensor_runtime_args(
            {"sensor_runtime": {"physics_timestep_s": 0.01}}
        )
    with pytest.raises(ValueError, match="policy_cpu_threads"):
        acceptance._sensor_runtime_args(
            {"sensor_runtime": {"policy_cpu_threads": 0}}
        )


def test_60m_acceptance_allows_visibility_simplified_global_route():
    manifest = acceptance._load_manifest(
        ROOT
        / "config"
        / "acceptance"
        / "mujoco"
        / "industrial_park_60m.json"
    )
    thresholds = dict(manifest["thresholds"])

    evidence = acceptance.NativeEvidence(max_global_path_points=9)
    _, blockers, _ = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds=thresholds,
        evidence=evidence,
        sensor_report={},
        goal=[56.0, 32.0, 0.3, 0.0],
    )
    assert "global_path_too_short" not in blockers

    evidence.max_global_path_points = 1
    _, blockers, _ = acceptance._evaluate_phase(
        phase="motion",
        phase_cfg={"publish_cmd_vel": False},
        thresholds=thresholds,
        evidence=evidence,
        sensor_report={},
        goal=[56.0, 32.0, 0.3, 0.0],
    )
    assert "global_path_too_short" in blockers
