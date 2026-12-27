"""Closed-loop MuJoCo 4.1.0 V2 stress matrix for ThunderV4 + 6-DoF arm whole-body door control."""

from __future__ import annotations

import contextlib
import io
import math
import os
import tempfile
from pathlib import Path

import mujoco

from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
)
from decision.semantic_navigation.visual_door_handle import detect_door_handle_rgbd
from decision.semantic_navigation.whole_body_arm_wbc import (
    Q_STOW,
    WholeBodyDoorController,
    step_wbc_tick,
)
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.evaluation.legged_arm_world import (
    LEVER_HEIGHT_Z,
    build_legged_arm_office_xml,
    step_door_latch_physics,
)
from sim.evaluation.office_nav_full_eval import _rpy_from_quat
from sim.evaluation.office_world_v3 import (
    SHELL_ORIGIN,
    SHELL_RES,
    build_empty_shell_grid,
)

REPO_ROOT = Path(__file__).resolve().parents[2]


def _boot_arm_env(
    tmp: Path,
    *,
    swing_mode: str,
    hinge_side: str = "west",
    deadbolted: bool = False,
    door_mass: float = 2.6,
    door_damping: float = 1.4,
    door_stiffness: float = 0.0,
    handle_z: float = LEVER_HEIGHT_Z,
    spawn_dx: float = 0.0,
    spawn_yaw_err_deg: float = 0.0,
    cutaway: bool = False,
    render_rgbd: bool = False,
) -> tuple[MuJoCoEngine, dict[str, object], OnlineInteractiveMap, SpatialAffordanceIndex]:
    os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0" if (cutaway or render_rgbd) else "1"
    xml_path, door_info = build_legged_arm_office_xml(
        tmp / f"arm_{hinge_side}_{swing_mode}_{int(deadbolted)}_{int(door_stiffness * 10)}.xml",
        portal_key="horizon_n",
        swing_mode=swing_mode,
        hinge_side=hinge_side,
        deadbolted=deadbolted,
        cutaway_visual=cutaway,
        door_mass=door_mass,
        door_damping=door_damping,
        door_stiffness=door_stiffness,
        handle_z=handle_z,
    )
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    cfg = RobotConfig.default_thunder_v4()
    cfg.policy_onnx = policy_path
    cfg.init_position = [
        float(door_info["handle_xy"][0]) + spawn_dx,
        float(door_info["handle_xy"][1]) - 1.55,
        0.56,
    ]
    yaw0 = math.pi * 0.5 + math.radians(spawn_yaw_err_deg)
    cfg.init_orientation_wxyz = [math.cos(yaw0 * 0.5), 0.0, 0.0, math.sin(yaw0 * 0.5)]
    with contextlib.redirect_stdout(io.StringIO()):
        eng = MuJoCoEngine(robot_config=cfg, headless=True, initial_keyframe=None)
        eng.load(str(xml_path))
        eng.reset()
    shell = build_empty_shell_grid(portal_keys=("horizon_n",))
    omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES, inflate_m=0.50)
    aff = SpatialAffordanceIndex()
    return eng, door_info, omap, aff


def _run_door_episode(
    swing_mode: str,
    deadbolted: bool,
    max_s: float = 34.0,
    *,
    hinge_side: str = "west",
    cmd_swing_mode: str | None = None,
    door_mass: float = 2.6,
    door_damping: float = 1.4,
    door_stiffness: float = 0.0,
    handle_z: float = LEVER_HEIGHT_Z,
    spawn_dx: float = 0.0,
    spawn_yaw_err_deg: float = 0.0,
    use_rgbd: bool = False,
) -> dict[str, object]:
    with tempfile.TemporaryDirectory(prefix="wbc_test_") as td:
        eng, info, omap, aff = _boot_arm_env(
            Path(td),
            swing_mode=swing_mode,
            hinge_side=hinge_side,
            deadbolted=deadbolted,
            door_mass=door_mass,
            door_damping=door_damping,
            door_stiffness=door_stiffness,
            handle_z=handle_z,
            spawn_dx=spawn_dx,
            spawn_yaw_err_deg=spawn_yaw_err_deg,
            render_rgbd=use_rgbd,
        )
        try:
            model, data = eng._model, eng._data
            door_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
            handle_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_handle_joint")
            goal_xy = (25.50, 17.20)
            det_err_m: float | None = None
            if use_rgbd:
                # Settle standing posture briefly before capturing onboard RGB-D frame.
                for _ in range(15):
                    eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
                mujoco.mj_forward(model, data)
                perceived = detect_door_handle_rgbd(
                    model, data, camera_name="front_camera", doorway_hint_xy=(25.50, 13.50)
                )
                assert perceived is not None, "RGB-D handle detector returned None"
                gt_h = (float(info["handle_xy"][0]), float(info["handle_xy"][1]), float(info["handle_z"]))
                det_err_m = math.sqrt(sum((a - b) ** 2 for a, b in zip(perceived.handle_xyz, gt_h)))
                wbc = WholeBodyDoorController(
                    model,
                    omap,
                    aff,
                    perceived_door=perceived,
                    swing_mode=cmd_swing_mode or "unknown",
                    goal_xy=goal_xy,
                )
            else:
                wbc = WholeBodyDoorController(
                    model,
                    omap,
                    aff,
                    door_meta=info,
                    swing_mode=cmd_swing_mode if cmd_swing_mode is not None else swing_mode,
                    goal_xy=goal_xy,
                )
            latch_state: dict[str, object] = {"unlatched": False}

            def _latch(m: mujoco.MjModel, d: mujoco.MjData) -> None:
                step_door_latch_physics(
                    m, d, deadbolted=deadbolted, latch_state=latch_state, door_jid=door_jid, handle_jid=handle_jid
                )

            dt = float(eng._control_dt)
            max_handle = 0.0
            max_door = 0.0
            st = eng.get_robot_state()
            reached = False
            fallen = False
            for t in range(int(max_s / dt)):
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                if rz < 0.25:
                    fallen = True
                    break
                cmd = wbc.update_50hz(data, rx=rx, ry=ry, rz=rz, yaw=yaw, now_ts=t * dt)
                st = step_wbc_tick(eng, wbc, cmd, latch_cb=_latch)
                h_deg = math.degrees(float(data.qpos[int(model.jnt_qposadr[handle_jid])]))
                d_deg = abs(math.degrees(float(data.qpos[int(model.jnt_qposadr[door_jid])])))
                max_handle = max(max_handle, h_deg)
                max_door = max(max_door, d_deg)
                if math.hypot(goal_xy[0] - float(st.position[0]), goal_xy[1] - float(st.position[1])) <= 0.70:
                    reached = True
                    break
            return {
                "nu": int(model.nu),
                "reached": reached,
                "fallen": fallen,
                "max_handle_deg": round(max_handle, 2),
                "max_door_deg": round(max_door, 2),
                "aborted": wbc.tel.aborted,
                "abort_latency_s": wbc.tel.abort_latency_s,
                "discovered_swing_mode": wbc.tel.discovered_swing_mode,
                "inferred_hinge_side": wbc.tel.inferred_hinge_side,
                "spring_detected": wbc.tel.spring_detected,
                "is_immovable": wbc.entry.belief.is_immovable,
                "det_err_m": None if det_err_m is None else round(det_err_m, 4),
                "phase": wbc.phase,
                "events": wbc.tel.events,
            }
        finally:
            with contextlib.redirect_stdout(io.StringIO()):
                eng.close()


def test_arm_mount_and_standing_balance() -> None:
    with tempfile.TemporaryDirectory(prefix="wbc_stand_") as td:
        eng, info, omap, aff = _boot_arm_env(Path(td), swing_mode="pull", deadbolted=False)
        try:
            assert int(eng._model.nu) == 24
            wbc = WholeBodyDoorController(eng._model, omap, aff, door_meta=info, goal_xy=(25.5, 17.2))
            wbc._q_des = Q_STOW
            max_tilt = 0.0
            st = eng.get_robot_state()
            for _ in range(100):
                st = step_wbc_tick(eng, wbc, (0.0, 0.0, 0.0))
                roll, pitch, _ = _rpy_from_quat(*[float(v) for v in st.orientation])
                max_tilt = max(max_tilt, abs(math.degrees(roll)), abs(math.degrees(pitch)))
            assert float(st.position[2]) > 0.40
            assert max_tilt < 6.0
        finally:
            with contextlib.redirect_stdout(io.StringIO()):
                eng.close()


def test_wbc_latched_pull_door() -> None:
    res = _run_door_episode("pull", deadbolted=False, max_s=34.0)
    print("PULL:", res)
    assert res["nu"] == 24
    assert not res["fallen"]
    assert res["max_handle_deg"] >= 22.0
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_deadbolted_door_abort_and_detour() -> None:
    res = _run_door_episode("pull", deadbolted=True, max_s=70.0)
    print("DEADBOLT:", res)
    assert not res["fallen"]
    assert res["aborted"]
    assert res["abort_latency_s"] is not None and float(res["abort_latency_s"]) < 1.2
    assert res["is_immovable"]
    assert res["reached"]


def test_wbc_latched_push_door() -> None:
    res = _run_door_episode("push", deadbolted=False, max_s=28.0)
    print("PUSH:", res)
    assert not res["fallen"]
    assert res["max_handle_deg"] >= 22.0
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_east_hinge_pull_door() -> None:
    res = _run_door_episode("pull", deadbolted=False, max_s=36.0, hinge_side="east", cmd_swing_mode="unknown")
    print("EAST_PULL_UNKNOWN:", res)
    assert not res["fallen"]
    assert res["discovered_swing_mode"] == "pull"
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_unknown_swing_push_discovery() -> None:
    res = _run_door_episode("push", deadbolted=False, max_s=30.0, cmd_swing_mode="unknown")
    print("PUSH_UNKNOWN:", res)
    assert not res["fallen"]
    assert res["discovered_swing_mode"] == "push"
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_zero_gt_rgbd_handle_and_open() -> None:
    res = _run_door_episode(
        "pull",
        deadbolted=False,
        max_s=38.0,
        cmd_swing_mode="unknown",
        spawn_dx=0.22,
        spawn_yaw_err_deg=-10.0,
        use_rgbd=True,
    )
    print("ZERO_GT_RGBD:", res)
    assert res["det_err_m"] is not None and float(res["det_err_m"]) <= 0.05
    assert not res["fallen"]
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_spring_self_closing_push_door() -> None:
    res = _run_door_episode("push", deadbolted=False, max_s=34.0, door_stiffness=2.5)
    print("SPRING_PUSH:", res)
    assert not res["fallen"]
    assert res["spring_detected"]
    assert res["reached"]


def test_wbc_heavy_damped_pull_door() -> None:
    res = _run_door_episode("pull", deadbolted=False, max_s=38.0, door_mass=8.0, door_damping=3.5)
    print("HEAVY_PULL:", res)
    assert not res["fallen"]
    assert not res["aborted"]
    assert res["max_door_deg"] >= 55.0
    assert res["reached"]


def test_wbc_unknown_mode_deadbolt_double_probe_detour() -> None:
    res = _run_door_episode("pull", deadbolted=True, max_s=72.0, cmd_swing_mode="unknown")
    print("DEADBOLT_UNKNOWN:", res)
    assert not res["fallen"]
    assert res["aborted"]
    assert res["abort_latency_s"] is not None and float(res["abort_latency_s"]) < 1.5
    assert res["is_immovable"]
    assert res["reached"]
