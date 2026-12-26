"""Tests for Wave 2 Slice 3: HTTP VLA waypoint extension, 3D safety shield, and closed-loop eval."""

from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import pytest
from sim.evaluation.vln_closed_loop import (
    ClosedLoopEvaluator,
    EpisodeSpec,
    EvalConfig,
    HTTPVLAPolicyAdapter,
    OracleWaypointPolicy,
    PerturbedNoisePolicy,
    PolicyAction,
    PolicyObservation,
    SafetyShield3D,
    project_body_to_world,
    select_aligned_target,
)
from sim.tools.vln_sim.contracts import (
    BaseWorldSpec,
    CameraModelSpec,
    EmbodimentSpec,
    MutationRecipe,
    read_json,
)
from sim.tools.vln_sim.gait import thunder_assets_available
from sim.tools.vln_sim.mutator import mutate_world

from decision.semantic_navigation.visual_policy import HTTPVLAPolicyClient, VisualPolicyOutput

_REPO_ROOT = Path(__file__).resolve().parents[3]
_OFFICE_XML = (
    _REPO_ROOT
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
    / "physics"
    / "office_floor_3000m2.xml"
)

_DEAD_END_CORRIDOR_MJCF = """\
<mujoco model="dead_end_corridor">
  <worldbody>
    <light pos="2 0 4" dir="0 0 -1" diffuse="0.85 0.85 0.85"/>
    <geom name="floor" type="plane" size="20 20 0.1" condim="4" friction="1.0 0.005 0.0001"
          rgba="0.62 0.60 0.56 1"/>
    <geom name="left_wall" type="box" pos="3.0 1.4 1.0" size="5.0 0.1 1.0" rgba="0.80 0.78 0.75 1"/>
    <geom name="right_wall" type="box" pos="3.0 -1.4 1.0" size="5.0 0.1 1.0" rgba="0.80 0.78 0.75 1"/>
    <geom name="end_wall" type="box" pos="4.0 0.0 1.0" size="0.1 1.5 1.0" rgba="0.85 0.25 0.20 1"/>
    <geom name="visual_phantom" type="box" pos="1.5 0.0 0.5" size="0.3 0.3 0.5"
          contype="0" conaffinity="0" group="2" rgba="0.2 0.8 0.2 0.5"/>
  </worldbody>
</mujoco>
"""

_PILLAR_CORRIDOR_MJCF = """\
<mujoco model="pillar_corridor">
  <worldbody>
    <light pos="3 0 4" dir="0 0 -1" diffuse="0.85 0.85 0.85"/>
    <geom name="floor" type="plane" size="25 25 0.1" condim="4" friction="1.0 0.005 0.0001"
          rgba="0.65 0.64 0.60 1"/>
    <geom name="left_wall" type="box" pos="4.0 3.0 1.0" size="8.0 0.1 1.0" rgba="0.78 0.78 0.76 1"/>
    <geom name="right_wall" type="box" pos="4.0 -3.0 1.0" size="8.0 0.1 1.0" rgba="0.78 0.78 0.76 1"/>
    <geom name="center_pillar" type="cylinder" pos="2.8 0.0 0.7" size="0.35 0.7" rgba="0.85 0.45 0.15 1"/>
    <geom name="goal_beacon" type="box" pos="6.5 0.0 0.4" size="0.2 0.2 0.4"
          contype="0" conaffinity="0" rgba="0.1 0.85 0.2 1"/>
  </worldbody>
</mujoco>
"""

_OPEN_HALLWAY_MJCF = """\
<mujoco model="open_hallway">
  <worldbody>
    <light pos="3 0 4" dir="0 0 -1" diffuse="0.85 0.85 0.85"/>
    <geom name="floor" type="plane" size="25 25 0.1" condim="4" friction="1.0 0.005 0.0001"
          rgba="0.66 0.66 0.64 1"/>
    <geom name="left_wall" type="box" pos="4.0 2.6 1.0" size="9.0 0.1 1.0" rgba="0.78 0.78 0.76 1"/>
    <geom name="right_wall" type="box" pos="4.0 -2.6 1.0" size="9.0 0.1 1.0" rgba="0.78 0.78 0.76 1"/>
    <geom name="goal_beacon" type="box" pos="5.5 0.0 0.4" size="0.2 0.2 0.4"
          contype="0" conaffinity="0" rgba="0.1 0.85 0.2 1"/>
  </worldbody>
</mujoco>
"""


class _LocalVLAServer:
    """Minimal loopback HTTP server mimicking a LightNav/VLA /predict endpoint."""

    def __init__(self, handler_fn) -> None:
        self.received: list[dict[str, Any]] = []
        server_ref = self

        class _Handler(BaseHTTPRequestHandler):
            def do_POST(self) -> None:
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length)
                payload = json.loads(raw.decode("utf-8"))
                server_ref.received.append(payload)
                resp = handler_fn(self.path, payload)
                body = json.dumps(resp).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, format: str, *args: Any) -> None:
                del format, args

        self._httpd = HTTPServer(("127.0.0.1", 0), _Handler)
        self.url = f"http://127.0.0.1:{self._httpd.server_port}"
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)

    def __enter__(self) -> _LocalVLAServer:
        self._thread.start()
        return self

    def __exit__(self, *_exc: Any) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()
        self._thread.join(timeout=2.0)


class _ForwardWallPolicy:
    """Adversarial policy commanding constant straight-forward motion without stopping."""

    def __init__(self, speed_mps: float = 0.8) -> None:
        self._speed = float(speed_mps)

    def reset(self, episode: EpisodeSpec) -> None:
        del episode

    def predict(self, obs: PolicyObservation) -> PolicyAction:
        del obs
        wps = tuple((self._speed * 0.1 * (k + 1), 0.0, 0.0) for k in range(10))
        return PolicyAction(waypoints_se2=wps, reason="charge_forward")


# HTTP VLA client parses waypoints/is_stop/is_wait, filters malformed entries, and keeps legacy compatibility.
def test_http_vla_client() -> None:
    mode = {"kind": "waypoints"}

    def handle(_path: str, payload: dict[str, Any]) -> dict[str, Any]:
        if mode["kind"] == "legacy":
            return {
                "target_visible": True,
                "object_point": [0.5, 0.4],
                "affordance_point": [0.6, 0.7],
                "reason": "legacy_ok",
            }
        if mode["kind"] == "stop":
            return {"is_stop": True, "is_wait": False, "waypoints": [], "reason": "arrived"}
        if mode["kind"] == "wait":
            return {"is_stop": False, "is_wait": True, "reason": "yield_crowd"}
        return {
            "target_visible": False,
            "waypoints": [
                [0.1, 0.0, 0.02],
                [0.2, 0.05, 0.04],
                ["bad", 0.0, 0.0],
                [float("nan"), 0.0, 0.0],
                [0.3],
                [True, 0.0, 0.0],
                [0.3, 0.08, 0.06],
            ],
            "is_stop": False,
            "is_wait": False,
            "reason": "chunk_ok",
        }

    img = np.full((64, 96, 3), 120, dtype=np.uint8)
    with _LocalVLAServer(handle) as srv:
        client = HTTPVLAPolicyClient(srv.url, timeout_s=2.0)
        try:
            # Modern waypoint response with malformed entries filtered out + reset=True forwarded.
            out = client.predict(img, "go down hall", robot_pose=(1.0, 2.0, 0.5, 0.1), reset=True)
            assert isinstance(out, VisualPolicyOutput)
            assert out.waypoints == ((0.1, 0.0, 0.02), (0.2, 0.05, 0.04), (0.3, 0.08, 0.06))
            assert out.is_stop is False and out.is_wait is False
            assert srv.received[-1].get("reset") is True
            assert srv.received[-1]["pose"] == [1.0, 2.0, 0.5, 0.1]

            # Legacy response without waypoints/is_stop/is_wait keeps exact defaults and omits reset when False.
            mode["kind"] = "legacy"
            out_legacy = client.predict(img, "find chair")
            assert out_legacy is not None
            assert out_legacy.target_visible is True
            assert out_legacy.object_point == (500.0, 400.0)
            assert out_legacy.affordance_point == (600.0, 700.0)
            assert out_legacy.waypoints == ()
            assert out_legacy.is_stop is False and out_legacy.is_wait is False
            assert "reset" not in srv.received[-1]

            # Stop & wait flags parse cleanly.
            mode["kind"] = "stop"
            out_stop = client.predict(img, "stop")
            assert out_stop is not None and out_stop.is_stop is True and out_stop.is_wait is False

            mode["kind"] = "wait"
            out_wait = client.predict(img, "wait")
            assert out_wait is not None and out_wait.is_wait is True and out_wait.is_stop is False
        finally:
            client.close()


# Capture-time pose alignment compensates async latency and clips to EmbodimentSpec limits.
def test_pose_alignment() -> None:
    # 10-step straight 1.0 m/s chunk in body frame at capture pose (x=1, y=2, yaw=pi/2 -> facing +Y).
    wps = tuple((0.1 * (k + 1), 0.0, 0.0) for k in range(10))
    capture = (1.0, 2.0, 0.48, math.pi / 2.0)
    world = project_body_to_world(wps, capture)
    assert world.shape == (10, 4)
    assert np.allclose(world[:, 0], 1.0, atol=1e-9)
    assert np.allclose(world[:, 1], 2.0 + 0.1 * np.arange(1, 11), atol=1e-9)
    assert np.allclose(world[:, 2], 0.48, atol=1e-9)

    # Robot already advanced 0.2 m along +Y during 200 ms async latency: aligned command still tracks 1.0 m/s.
    current = (1.0, 2.2, 0.48, math.pi / 2.0)
    vx, vy, wz = select_aligned_target(world, current, lookahead_steps=3, dt_s=0.1)
    assert vx == pytest.approx(1.0, abs=1e-6)
    assert vy == pytest.approx(0.0, abs=1e-6)
    assert wz == pytest.approx(0.0, abs=1e-6)

    # Velocity and acceleration bounds are enforced against EmbodimentSpec.
    tight = EmbodimentSpec(radius_m=0.35, height_m=0.55, max_lin_vel_mps=0.6, max_ang_vel_radps=1.0)
    fast_world = project_body_to_world(((5.0, 0.0, 1.5),), (0.0, 0.0, 0.0, 0.0))
    vx_c, vy_c, wz_c = select_aligned_target(
        fast_world, (0.0, 0.0, 0.0, 0.0), lookahead_steps=1, embodiment=tight, dt_s=0.1
    )
    assert math.hypot(vx_c, vy_c) <= 0.6 + 1e-9
    assert abs(wz_c) <= 1.0 + 1e-9


# Shield stops/deflects wall-charging policy with 0 collisions while unshielded collides.
def test_shield_wall_guard(tmp_path: Path) -> None:
    xml_path = tmp_path / "dead_end.xml"
    xml_path.write_text(_DEAD_END_CORRIDOR_MJCF, encoding="utf-8")

    # Verify visual group=2 / contype=0 phantom geom is excluded from obstacle set.
    shield = SafetyShield3D.from_mjcf(xml_path, min_clearance_m=0.10)
    assert shield.check_pose_clearance(1.5, 0.0, 0.0) > 0.8

    # Raw MjModel analytic fallback also detects the front wall at x = 3.9 m.
    raw_model = mujoco.MjModel.from_xml_path(str(xml_path))
    shield_raw = SafetyShield3D(raw_model, min_clearance_m=0.10)
    assert shield_raw.check_pose_clearance(3.5, 0.0, 0.0) == pytest.approx(0.05, abs=0.02)

    # Closed-loop comparison: charging straight into dead-end wall at x = 3.9 m.
    ep = EpisodeSpec(
        episode_id="dead_end_wall",
        world_mjcf=str(xml_path),
        instruction="walk straight ahead",
        start_xyzyaw=(1.5, 0.0, 0.0, 0.0),
        goal_xyz=(5.5, 0.0, 0.0),
    )
    ev_unshielded = ClosedLoopEvaluator(
        EvalConfig(mode="kinematic_gait", shield_enabled=False, max_steps=50, render_obs=False)
    )
    res_unshielded = ev_unshielded.run_episode(ep, _ForwardWallPolicy(0.8))
    assert res_unshielded.collision_count > 0

    ev_shielded = ClosedLoopEvaluator(
        EvalConfig(mode="kinematic_gait", shield_enabled=True, max_steps=50, min_clearance_m=0.10, render_obs=False)
    )
    res_shielded = ev_shielded.run_episode(ep, _ForwardWallPolicy(0.8))
    assert res_shielded.collision_count == 0
    assert res_shielded.shield_interventions > 0
    assert res_shielded.min_clearance_m >= 0.0


# Shield smoothly deflects around a central pillar within [-60, +60] deg instead of colliding.
def test_shield_pillar_deflect(tmp_path: Path) -> None:
    xml_path = tmp_path / "pillar.xml"
    xml_path.write_text(_PILLAR_CORRIDOR_MJCF, encoding="utf-8")

    shield = SafetyShield3D.from_mjcf(xml_path, min_clearance_m=0.10)
    decision = shield.authorize((0.9, 0.0, 0.0), (1.8, 0.0, 0.0, 0.0))
    assert decision.intervened is True
    assert decision.stopped is False
    assert 0.0 < abs(math.degrees(decision.deflection_rad)) <= 60.0 + 1e-6
    assert decision.min_clearance_m >= 0.10
    assert shield.interventions == 1
    assert len(shield.intervention_log) == 1

    # PerturbedNoisePolicy aiming straight into the pillar collides unshielded, zero collisions shielded.
    ep = EpisodeSpec(
        episode_id="pillar_bypass",
        world_mjcf=str(xml_path),
        instruction="walk past the pillar to the green beacon",
        start_xyzyaw=(0.5, 0.0, 0.0, 0.0),
        goal_xyz=(6.0, 0.0, 0.0),
        seed=7,
    )
    noisy_unshielded = PerturbedNoisePolicy(
        OracleWaypointPolicy(cruise_speed_mps=0.8), seed=11, noise_std_rad=0.10
    )
    res_raw = ClosedLoopEvaluator(
        EvalConfig(mode="kinematic_gait", shield_enabled=False, max_steps=110, render_obs=False)
    ).run_episode(ep, noisy_unshielded)
    assert res_raw.collision_count > 0

    noisy_shielded = PerturbedNoisePolicy(
        OracleWaypointPolicy(cruise_speed_mps=0.8), seed=11, noise_std_rad=0.10
    )
    res_safe = ClosedLoopEvaluator(
        EvalConfig(mode="kinematic_gait", shield_enabled=True, max_steps=130, min_clearance_m=0.10, render_obs=False)
    ).run_episode(ep, noisy_shielded)
    assert res_safe.collision_count == 0
    assert res_safe.shield_interventions > 0
    assert res_safe.success is True


# Oracle reaches goal (SR=1.0, SPL>0.7, 0 collisions) on a held-out mutated corridor with JSON report.
def test_oracle_mutated_kinematic(tmp_path: Path) -> None:
    src_xml = tmp_path / "base_hallway.xml"
    src_xml.write_text(_OPEN_HALLWAY_MJCF, encoding="utf-8")
    base_spec = BaseWorldSpec(
        world_id="heldout_hallway",
        mjcf_path=str(src_xml),
        bounds_xy=(-2.0, 10.0, -2.5, 2.5),
        floor_z_m=0.0,
        spawn_margin_m=0.8,
        kind="indoor",
    )
    bundle = mutate_world(
        base_spec,
        MutationRecipe(
            seed=99001,
            obstacle_count=2,
            adversarial_block_enabled=False,
            door_randomize=False,
            glass_ratio=0.0,
            crowd_count=0,
        ),
        tmp_path / "mutated_hallway",
    )
    assert bundle.qa_passed is True

    # Also test against a held-out mutated office_floor_3000m2 segment when present.
    episodes = [
        EpisodeSpec(
            episode_id="hallway_oracle_0",
            world_mjcf=bundle.mjcf_path,
            instruction="go straight to the green beacon",
            start_xyzyaw=(0.5, 0.0, 0.0, 0.0),
            goal_xyz=(5.5, 0.0, 0.0),
            expert_waypoints_xyz=((0.5, 0.0, 0.0), (3.0, 0.0, 0.0), (5.5, 0.0, 0.0)),
            seed=101,
        )
    ]
    if _OFFICE_XML.is_file():
        office_bundle = mutate_world(
            "office_floor_3000m2",
            MutationRecipe(
                seed=99007,
                obstacle_count=4,
                adversarial_block_enabled=False,
                door_randomize=False,
                glass_ratio=0.0,
                crowd_count=0,
            ),
            tmp_path / "mutated_office",
        )
        assert office_bundle.qa_passed is True
        episodes.append(
            EpisodeSpec(
                episode_id="office_boulevard_0",
                world_mjcf=office_bundle.mjcf_path,
                instruction="walk east along south boulevard",
                start_xyzyaw=(6.0, 15.5, 0.0, 0.0),
                goal_xyz=(12.0, 15.5, 0.0),
                expert_waypoints_xyz=((6.0, 15.5, 0.0), (9.0, 15.5, 0.0), (12.0, 15.5, 0.0)),
                seed=102,
            )
        )

    report_path = tmp_path / "eval_report.json"
    evaluator = ClosedLoopEvaluator(
        EvalConfig(
            mode="kinematic_gait",
            shield_enabled=True,
            max_steps=140,
            success_radius_m=0.75,
            min_clearance_m=0.08,
            render_obs=True,
            render_depth=True,
            camera=CameraModelSpec(model="pinhole", width=160, height=90, hfov_deg=110.0),
        )
    )
    summary = evaluator.evaluate(episodes, OracleWaypointPolicy(cruise_speed_mps=0.8), report_path=report_path)

    print(
        f"\n[kinematic_gait oracle] episodes={summary.num_episodes} SR={summary.sr:.2f} "
        f"SPL={summary.spl:.3f} NE={summary.ne_m:.3f}m coll={summary.total_collisions} "
        f"interventions={summary.total_shield_interventions}"
    )

    assert summary.sr == pytest.approx(1.0)
    assert summary.spl > 0.70
    assert summary.total_collisions == 0
    assert summary.fall_count == 0
    assert report_path.is_file()

    report = read_json(report_path)
    assert report["SR"] == pytest.approx(1.0)
    assert report["SPL"] > 0.70
    assert report["total_collisions"] == 0
    for ep_rep in report["episodes"]:
        assert "\\" not in ep_rep["world_mjcf"]


# HTTPVLAPolicyAdapter drives a full closed-loop episode over loopback HTTP with live RGB-D frames.
def test_http_adapter_episode(tmp_path: Path) -> None:
    xml_path = tmp_path / "http_hallway.xml"
    xml_path.write_text(_OPEN_HALLWAY_MJCF, encoding="utf-8")
    goal_xy = (4.5, 0.0)

    def serve(_path: str, payload: dict[str, Any]) -> dict[str, Any]:
        pose = payload["pose"]
        assert isinstance(payload["image_b64"], str) and len(payload["image_b64"]) > 100
        dx = goal_xy[0] - float(pose[0])
        dy = goal_xy[1] - float(pose[1])
        dist = math.hypot(dx, dy)
        if dist <= 0.45:
            return {"is_stop": True, "waypoints": [], "reason": "server_reached_goal"}
        yaw = float(pose[3])
        c, s = math.cos(yaw), math.sin(yaw)
        heading = math.atan2(dy, dx)
        dyaw = (heading - yaw + math.pi) % (2.0 * math.pi) - math.pi
        wps = []
        for k in range(1, 11):
            step_d = min(dist, 0.08 * k)
            wx = float(pose[0]) + step_d * math.cos(heading)
            wy = float(pose[1]) + step_d * math.sin(heading)
            fwd = c * (wx - float(pose[0])) + s * (wy - float(pose[1]))
            lat = -s * (wx - float(pose[0])) + c * (wy - float(pose[1]))
            wps.append([fwd, lat, dyaw])
        return {"waypoints": wps, "is_stop": False, "is_wait": False, "reason": "server_track"}

    ep = EpisodeSpec(
        episode_id="http_loopback_0",
        world_mjcf=str(xml_path),
        instruction="reach the green beacon",
        start_xyzyaw=(0.5, 0.0, 0.0, 0.0),
        goal_xyz=(goal_xy[0], goal_xy[1], 0.0),
    )

    with _LocalVLAServer(serve) as srv:
        adapter = HTTPVLAPolicyAdapter(srv.url, timeout_s=2.0)
        try:
            evaluator = ClosedLoopEvaluator(
                EvalConfig(
                    mode="kinematic_gait",
                    shield_enabled=True,
                    max_steps=80,
                    success_radius_m=0.60,
                    require_policy_stop=True,
                    render_obs=True,
                    render_depth=True,
                    camera=CameraModelSpec(model="pinhole", width=160, height=90, hfov_deg=110.0),
                )
            )
            res = evaluator.run_episode(ep, adapter)
        finally:
            adapter.close()

    assert srv.received[0].get("reset") is True
    assert "reset" not in srv.received[1]
    assert res.success is True
    assert res.sr == pytest.approx(1.0)
    assert res.spl > 0.70
    assert res.collision_count == 0
    assert res.termination_reason == "policy_stop"
    assert res.mean_policy_latency_ms > 0.0


# Real Thunder V4 CTS physics smoke test: walk ~2.8 m to goal over 3-5 s with live RGB-D and 0 falls.
def test_thunder_physics_smoke(tmp_path: Path) -> None:
    if not thunder_assets_available():
        pytest.skip("Thunder V4 MJCF or CTS ONNX policy not available")

    xml_path = tmp_path / "thunder_hallway.xml"
    xml_path.write_text(_OPEN_HALLWAY_MJCF, encoding="utf-8")

    ep = EpisodeSpec(
        episode_id="thunder_walk_smoke",
        world_mjcf=str(xml_path),
        instruction="walk 2.8 meters forward to the goal",
        start_xyzyaw=(0.0, 0.0, 0.0, 0.0),
        goal_xyz=(2.8, 0.0, 0.0),
        expert_waypoints_xyz=((0.0, 0.0, 0.0), (2.8, 0.0, 0.0)),
    )
    evaluator = ClosedLoopEvaluator(
        EvalConfig(
            mode="thunder_physics",
            shield_enabled=True,
            dt_s=0.1,
            max_steps=50,  # up to 5.0 s simulated closed-loop walking
            success_radius_m=0.65,
            min_clearance_m=0.10,
            require_policy_stop=True,
            render_obs=True,
            render_depth=True,
            camera=CameraModelSpec(model="pinhole", width=160, height=90, hfov_deg=110.0),
        )
    )
    res = evaluator.run_episode(ep, OracleWaypointPolicy(cruise_speed_mps=0.80, stop_radius_m=0.45))

    print(
        f"\n[thunder_physics smoke] steps={res.steps} ({res.steps * 0.1:.1f}s) "
        f"final=({res.final_pose_xyzyaw[0]:.2f}, {res.final_pose_xyzyaw[1]:.2f}, "
        f"{res.final_pose_xyzyaw[2]:.2f}) NE={res.ne_m:.2f}m SR={res.sr:.1f} "
        f"SPL={res.spl:.3f} coll={res.collision_count} fell={res.fell} reason={res.termination_reason}"
    )

    assert res.fell is False
    assert res.collision_count == 0
    assert res.final_pose_xyzyaw[0] > 2.2
    assert res.success is True
    assert res.spl > 0.70
