"""Closed-loop MuJoCo 4.1.0 memory A/B benchmark for ThunderV4 + AgileX PiPER.

Verifies real persistent memory over on-disk `TemporalStore` / `TemporalMemoryModule` SQLite:
1. Deadbolted door revisit (Visit 2B uses live RGB-D handle detection with zero `door_meta` GT).
2. Unknown pull door revisit (`kinematics_reuse` with bounded wrist force `< 95 N`).
3. Cost-gated bypass (`expected_push_cost()` triggers `cost_detour_skip` when bypass is shorter).
4. Environment reversal resilience (unlocked->deadbolted abort & deadbolted->48h TTL retry
   preserving decayed `p_movable_end >= 0.45`).
5. Multi-room 3D object search in `office_floor_3000m2` WITH real latched `door_1`,
   zero teleportation, shared SQLite cold restart, real `DepthView` `"clear"` refutation,
   and `rank_frontiers_with_memory` fallback recovery.
"""

from __future__ import annotations

import contextlib
import io
import math
import os
import tempfile
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
)
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import FrameObject, OnlineSceneMemory
from decision.semantic_navigation.visual_door_handle import _vis_opt, detect_door_handle_rgbd
from decision.semantic_navigation.whole_body_arm_wbc import (
    Q_STOW,
    WholeBodyDoorController,
    _steer_base,
    step_wbc_tick,
)
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.visibility import DepthView
from memory.storage.temporal_store import TemporalStore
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
from tests.decision.test_whole_body_arm_wbc import _boot_arm_env

REPO_ROOT = Path(__file__).resolve().parents[2]
MAP_ID = "office_floor_3000m2"
MAP_EPOCH = 1
GOAL_NORTH = (25.50, 17.20)
SEARCH_START = (25.50, 11.20)

ROOMS: dict[str, dict[str, Any]] = {
    "room_a": {
        "view_xy": (29.50, 11.20),
        "look_yaw": math.pi * 0.5,
        "mug_xy": (29.50, 12.60),
    },
    "room_c": {
        "view_xy": (20.00, 7.00),
        "look_yaw": math.pi,
        "mug_xy": (18.60, 7.00),
    },
    "room_b": {
        "view_xy": (25.50, 17.20),
        "look_yaw": math.pi * 0.5,
        "mug_xy": (25.50, 18.60),
    },
}
MUG_Z = 0.56
BLIND_ORDER = ("room_a", "room_c", "room_b")


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _open_bound_affordances(db_path: Path) -> tuple[TemporalStore, SpatialAffordanceIndex]:
    store = TemporalStore(str(db_path))
    aff = SpatialAffordanceIndex()
    aff.bind_store(store, MAP_ID, MAP_EPOCH)
    aff.load_from_store()
    return store, aff


def _camera_intrinsics_and_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera_name: str = "front_camera",
    width: int = 320,
    height: int = 240,
) -> tuple[int, np.ndarray, np.ndarray]:
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
    assert cam_id >= 0, f"Missing camera {camera_name}"
    fovy = float(model.cam_fovy[cam_id])
    fy = 0.5 * height / math.tan(math.radians(fovy) * 0.5)
    fx = fy
    cx = 0.5 * (width - 1)
    cy = 0.5 * (height - 1)
    k_mat = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    cam_to_world = np.eye(4, dtype=np.float64)
    cam_to_world[:3, :3] = data.cam_xmat[cam_id].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    cam_to_world[:3, 3] = data.cam_xpos[cam_id]
    return cam_id, k_mat, cam_to_world


def _run_memory_door_episode(
    *,
    affordances: SpatialAffordanceIndex,
    use_memory: bool,
    start_ts: float,
    swing_mode: str,
    deadbolted: bool,
    cmd_swing_mode: str | None = None,
    door_stiffness: float = 0.0,
    max_s: float = 72.0,
    use_rgbd: bool = False,
) -> dict[str, Any]:
    with tempfile.TemporaryDirectory(prefix="piper_mem_door_") as td:
        eng, info, omap, _ = _boot_arm_env(
            Path(td),
            swing_mode=swing_mode,
            deadbolted=deadbolted,
            door_stiffness=door_stiffness,
            handle_z=LEVER_HEIGHT_Z,
            render_rgbd=use_rgbd,
        )
        try:
            model, data = eng._model, eng._data
            door_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
            handle_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_handle_joint")
            det_err_m: float | None = None
            if use_rgbd:
                for _ in range(15):
                    eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
                mujoco.mj_forward(model, data)
                perceived = detect_door_handle_rgbd(
                    model, data, camera_name="front_camera", doorway_hint_xy=(25.50, 13.50)
                )
                assert perceived is not None, "RGB-D handle detector returned None"
                gt_h = (float(info["handle_xy"][0]), float(info["handle_xy"][1]), float(info["handle_z"]))
                det_err_m = math.dist(perceived.handle_xyz, gt_h)
                wbc = WholeBodyDoorController(
                    model,
                    omap,
                    affordances,
                    perceived_door=perceived,
                    swing_mode=cmd_swing_mode or "unknown",
                    goal_xy=GOAL_NORTH,
                    use_memory=use_memory,
                    start_ts=start_ts,
                )
            else:
                wbc = WholeBodyDoorController(
                    model,
                    omap,
                    affordances,
                    door_meta=info,
                    swing_mode=cmd_swing_mode if cmd_swing_mode is not None else swing_mode,
                    goal_xy=GOAL_NORTH,
                    use_memory=use_memory,
                    start_ts=start_ts,
                )
            latch_state: dict[str, Any] = {"unlatched": False}

            def _latch(m: mujoco.MjModel, d: mujoco.MjData) -> None:
                step_door_latch_physics(
                    m, d, deadbolted=deadbolted, latch_state=latch_state, door_jid=door_jid, handle_jid=handle_jid
                )

            dt = float(eng._control_dt)
            max_door = 0.0
            reached = False
            fallen = False
            st = eng.get_robot_state()
            ticks = 0
            for t in range(int(max_s / dt)):
                ticks = t + 1
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                if rz < 0.25:
                    fallen = True
                    break
                cmd = wbc.update_50hz(data, rx=rx, ry=ry, rz=rz, yaw=yaw, now_ts=t * dt)
                st = step_wbc_tick(eng, wbc, cmd, latch_cb=_latch)
                d_deg = abs(math.degrees(float(data.qpos[int(model.jnt_qposadr[door_jid])])))
                max_door = max(max_door, d_deg)
                if math.hypot(GOAL_NORTH[0] - float(st.position[0]), GOAL_NORTH[1] - float(st.position[1])) <= 0.70:
                    reached = True
                    break
            sim_time_s = round(ticks * dt, 2)
            return {
                "sim_time_s": sim_time_s,
                "reached": reached,
                "fallen": fallen,
                "max_door_deg": round(max_door, 2),
                "aborted": wbc.tel.aborted,
                "abort_latency_s": wbc.tel.abort_latency_s,
                "arm_probes": wbc.tel.arm_probes,
                "probe_swing_runs": wbc.tel.probe_swing_runs,
                "hold_check_runs": wbc.tel.hold_check_runs,
                "peak_ee_force_n": round(wbc.tel.peak_ee_force_n, 2),
                "memory_hit": wbc.tel.memory_hit,
                "discovered_swing_mode": wbc.tel.discovered_swing_mode,
                "spring_detected": wbc.tel.spring_detected,
                "is_immovable": wbc.entry.belief.is_immovable,
                "p_movable_end": round(wbc.entry.belief.p_movable(start_ts + sim_time_s), 4),
                "det_err_m": None if det_err_m is None else round(det_err_m, 4),
                "phase": wbc.phase,
                "events": wbc.tel.events,
            }
        finally:
            with contextlib.redirect_stdout(io.StringIO()):
                eng.close()


def _build_search_env(
    tmp: Path,
    xml_name: str,
    mug_xy: tuple[float, float],
    spawn_xy: tuple[float, float] = SEARCH_START,
    spawn_yaw: float = 0.0,
) -> tuple[MuJoCoEngine, OnlineInteractiveMap, dict[str, Any], WholeBodyDoorController]:
    os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0"
    xml_path, door_info = build_legged_arm_office_xml(
        tmp / xml_name,
        portal_key="horizon_n",
        swing_mode="pull",
        deadbolted=False,
    )
    tree = ET.parse(xml_path)
    root = tree.getroot()
    wb = root.find("worldbody")
    assert wb is not None
    # Keep real articulated door_1 in place; add only the physical target mug and pedestal.
    mx, my = mug_xy
    ped = ET.SubElement(wb, "body", name="mug_pedestal", pos=f"{mx:.3f} {my:.3f} 0.235")
    ET.SubElement(
        ped, "geom", name="mug_pedestal_geom", type="cylinder", size="0.16 0.235",
        rgba="0.55 0.57 0.60 1", contype="1", conaffinity="1",
    )
    mug = ET.SubElement(wb, "body", name="target_mug", pos=f"{mx:.3f} {my:.3f} {MUG_Z:.3f}")
    ET.SubElement(
        mug, "geom", name="target_mug_geom", type="cylinder", size="0.065 0.09",
        rgba="0.88 0.08 0.08 1", contype="1", conaffinity="1",
    )
    xml_path.write_text(ET.tostring(root, encoding="unicode"), encoding="utf-8")

    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    cfg = RobotConfig.default_thunder_v4()
    cfg.policy_onnx = policy_path
    cfg.init_position = [float(spawn_xy[0]), float(spawn_xy[1]), 0.56]
    cfg.init_orientation_wxyz = [math.cos(spawn_yaw * 0.5), 0.0, 0.0, math.sin(spawn_yaw * 0.5)]
    with contextlib.redirect_stdout(io.StringIO()):
        eng = MuJoCoEngine(robot_config=cfg, headless=True, initial_keyframe=None)
        eng.load(str(xml_path))
        eng.reset()
    shell = build_empty_shell_grid(portal_keys=("horizon_n",))
    omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES, inflate_m=0.50)
    arm_hold = WholeBodyDoorController(
        eng._model, omap, SpatialAffordanceIndex(), door_meta=door_info, goal_xy=GOAL_NORTH
    )
    arm_hold._arm_mode = "posture"
    arm_hold._q_des = Q_STOW.copy()
    arm_hold._grip_open = True
    arm_hold._grip_force = 0.0
    return eng, omap, door_info, arm_hold


def _capture_rgbd_and_mug(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site: str,
    *,
    camera_name: str = "front_camera",
    width: int = 320,
    height: int = 240,
) -> tuple[np.ndarray, DepthView, FrameObject | None]:
    _, k_mat, cam_to_world = _camera_intrinsics_and_pose(model, data, camera_name, width, height)
    ren = mujoco.Renderer(model, width=width, height=height)
    try:
        opt_v = _vis_opt()
        ren.disable_depth_rendering()
        ren.update_scene(data, camera=camera_name, scene_option=opt_v)
        rgb = ren.render().copy()
        ren.enable_depth_rendering()
        ren.update_scene(data, camera=camera_name, scene_option=opt_v)
        depth = ren.render().astype(np.float64)
        ren.disable_depth_rendering()
    finally:
        ren.close()

    bgr = rgb[:, :, ::-1].copy()
    # Keep upper bound at 40 m so distant open walls (e.g. 31.8 m behind Room B mug) register as "through".
    dv = DepthView(depth.astype(np.float32), 1.0, k_mat, cam_to_world, (0.2, 40.0))

    r = rgb[:, :, 0].astype(np.float32)
    g = rgb[:, :, 1].astype(np.float32)
    b = rgb[:, :, 2].astype(np.float32)
    mask = (
        (r > 45.0)
        & (r > 1.8 * g)
        & (r > 1.8 * b)
        & ((r - np.maximum(g, b)) > 30.0)
        & np.isfinite(depth)
        & (depth >= 0.3)
        & (depth <= 3.5)
    )
    vs, us = np.nonzero(mask)
    if us.size < 18:
        return bgr, dv, None

    fx, fy = float(k_mat[0, 0]), float(k_mat[1, 1])
    cx, cy = float(k_mat[0, 2]), float(k_mat[1, 2])
    ds = depth[vs, us]
    x_cv = (us.astype(np.float64) - cx) * ds / fx
    y_cv = (vs.astype(np.float64) - cy) * ds / fy
    pts_w = cam_to_world[:3, 3][None, :] + (np.stack([x_cv, y_cv, ds], axis=1) @ cam_to_world[:3, :3].T)
    # Keep only pedestal-height red pixels so floor fire extinguishers / wall signs do not false-trigger.
    z_ok = (pts_w[:, 2] >= MUG_Z - 0.07) & (pts_w[:, 2] <= MUG_Z + 0.14)
    if int(np.count_nonzero(z_ok)) < 18:
        return bgr, dv, None
    us, vs, pts_w = us[z_ok], vs[z_ok], pts_w[z_ok]
    med = np.median(pts_w, axis=0)
    if abs(float(med[2]) - MUG_Z) > 0.08:
        return bgr, dv, None
    xyz = (float(med[0]), float(med[1]), float(med[2]))
    bbox = (int(us.min()), int(vs.min()), int(us.max()), int(vs.max()))
    obj = FrameObject(
        ObjectTarget("mug", "cup", xyz),
        0.94,
        bbox,
        colour="red",
        site=site,
    )
    obj.measure(bgr, dv)
    return bgr, dv, obj


def _lookahead_xy(wps: list[tuple[float, float]], rx: float, ry: float, look_m: float = 0.75) -> tuple[float, float]:
    if len(wps) <= 1:
        return wps[0] if wps else (rx, ry)
    best_i = min(range(len(wps)), key=lambda i: math.hypot(wps[i][0] - rx, wps[i][1] - ry))
    acc = 0.0
    px, py = wps[best_i]
    for nx, ny in wps[best_i + 1 :]:
        seg = math.hypot(nx - px, ny - py)
        if acc + seg >= look_m:
            frac = (look_m - acc) / max(1e-6, seg)
            return (px + frac * (nx - px), py + frac * (ny - py))
        acc += seg
        px, py = nx, ny
    return wps[-1]


def _walk_to_viewpoint(
    eng: MuJoCoEngine,
    omap: OnlineInteractiveMap,
    arm_hold: WholeBodyDoorController,
    target_xy: tuple[float, float],
    look_yaw: float,
    *,
    max_s: float = 48.0,
) -> tuple[float, float, bool]:
    st = eng.get_robot_state()
    rx0, ry0 = float(st.position[0]), float(st.position[1])
    res = omap.plan_path((rx0, ry0), target_xy, use_dynamic=False)
    assert res is not None, f"A* failed from {(rx0, ry0)} to {target_xy}"
    wps = res[0]
    dt = float(eng._control_dt)
    walked_m = 0.0
    prev_x, prev_y = rx0, ry0
    fallen = False
    ticks = 0
    for t in range(int(max_s / dt)):
        ticks = t + 1
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.25:
            fallen = True
            break
        walked_m += math.hypot(rx - prev_x, ry - prev_y)
        prev_x, prev_y = rx, ry
        dist_goal = math.hypot(target_xy[0] - rx, target_xy[1] - ry)
        if dist_goal <= 0.35:
            yaw_err = _wrap_angle(look_yaw - yaw)
            if abs(yaw_err) <= 0.15:
                break
            cmd = (0.0, 0.0, max(-0.85, min(0.85, 1.5 * yaw_err)))
        else:
            tx, ty = _lookahead_xy(wps, rx, ry, look_m=0.75)
            cmd = _steer_base(tx, ty, rx, ry, yaw, max_vx=0.58)
        st = step_wbc_tick(eng, arm_hold, cmd)
    for _ in range(10):
        st = step_wbc_tick(eng, arm_hold, (0.0, 0.0, 0.0))
    return walked_m, ticks * dt, fallen


def _open_door_to_room_b(
    eng: MuJoCoEngine,
    omap: OnlineInteractiveMap,
    door_info: dict[str, Any],
    aff: SpatialAffordanceIndex,
    *,
    use_memory: bool,
    start_ts: float,
    max_s: float = 42.0,
) -> dict[str, Any]:
    model, data = eng._model, eng._data
    door_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
    handle_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_handle_joint")
    wbc = WholeBodyDoorController(
        model,
        omap,
        aff,
        door_meta=door_info,
        swing_mode="unknown",
        goal_xy=ROOMS["room_b"]["view_xy"],
        use_memory=use_memory,
        start_ts=start_ts,
    )
    latch_state: dict[str, Any] = {"unlatched": False}

    def _latch(m: mujoco.MjModel, d: mujoco.MjData) -> None:
        step_door_latch_physics(
            m, d, deadbolted=False, latch_state=latch_state, door_jid=door_jid, handle_jid=handle_jid
        )

    st = eng.get_robot_state()
    prev_x, prev_y = float(st.position[0]), float(st.position[1])
    walked_m = 0.0
    max_door = 0.0
    dt = float(eng._control_dt)
    reached = False
    fallen = False
    ticks = 0
    for t in range(int(max_s / dt)):
        ticks = t + 1
        rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
        _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
        if rz < 0.25:
            fallen = True
            break
        walked_m += math.hypot(rx - prev_x, ry - prev_y)
        prev_x, prev_y = rx, ry
        cmd = wbc.update_50hz(data, rx=rx, ry=ry, rz=rz, yaw=yaw, now_ts=t * dt)
        st = step_wbc_tick(eng, wbc, cmd, latch_cb=_latch)
        d_deg = abs(math.degrees(float(data.qpos[int(model.jnt_qposadr[door_jid])])))
        max_door = max(max_door, d_deg)
        if math.hypot(ROOMS["room_b"]["view_xy"][0] - float(st.position[0]), ROOMS["room_b"]["view_xy"][1] - float(st.position[1])) <= 0.70:
            reached = True
            break
    return {
        "reached": reached,
        "fallen": fallen,
        "walked_m": walked_m,
        "sim_time_s": ticks * dt,
        "max_door_deg": round(max_door, 2),
        "memory_hit": wbc.tel.memory_hit,
        "probe_swing_runs": wbc.tel.probe_swing_runs,
        "hold_check_runs": wbc.tel.hold_check_runs,
        "peak_ee_force_n": round(wbc.tel.peak_ee_force_n, 2),
        "phase": wbc.phase,
        "end_xy": (round(float(st.position[0]), 3), round(float(st.position[1]), 3)),
    }


def _nearest_room(pos_xyz: list[float] | tuple[float, float, float]) -> str:
    return min(
        ROOMS.keys(),
        key=lambda k: math.hypot(float(pos_xyz[0]) - ROOMS[k]["mug_xy"][0], float(pos_xyz[1]) - ROOMS[k]["mug_xy"][1]),
    )


def _walk_and_inspect_room_b(
    eng: MuJoCoEngine,
    omap: OnlineInteractiveMap,
    door_info: dict[str, Any],
    arm_hold: WholeBodyDoorController,
    aff: SpatialAffordanceIndex,
    *,
    use_memory: bool,
    start_ts: float,
) -> tuple[dict[str, Any], np.ndarray, DepthView, FrameObject | None]:
    door_res = _open_door_to_room_b(
        eng, omap, door_info, aff, use_memory=use_memory, start_ts=start_ts
    )
    assert not door_res["fallen"] and door_res["reached"] and door_res["max_door_deg"] >= 55.0, door_res
    w_align, t_align, fell = _walk_to_viewpoint(
        eng, omap, arm_hold, ROOMS["room_b"]["view_xy"], ROOMS["room_b"]["look_yaw"]
    )
    assert not fell
    door_res["walked_m"] += w_align
    door_res["sim_time_s"] += t_align
    mujoco.mj_forward(eng._model, eng._data)
    bgr, dv, obj = _capture_rgbd_and_mug(eng._model, eng._data, site="mug_room_b")
    return door_res, bgr, dv, obj


def test_memory_ab_deadbolt_revisit(tmp_path: Path) -> None:
    db_path = tmp_path / "deadbolt.db"
    store1, aff1 = _open_bound_affordances(db_path)
    try:
        v1 = _run_memory_door_episode(
            affordances=aff1, use_memory=True, start_ts=0.0,
            swing_mode="pull", deadbolted=True, cmd_swing_mode="unknown", max_s=72.0,
        )
        assert not v1["fallen"] and v1["aborted"] and v1["is_immovable"] and v1["reached"]
    finally:
        store1.close()

    nomem = _run_memory_door_episode(
        affordances=SpatialAffordanceIndex(), use_memory=False, start_ts=60.0,
        swing_mode="pull", deadbolted=True, cmd_swing_mode="unknown", max_s=72.0,
    )
    store2, aff_restored = _open_bound_affordances(db_path)
    try:
        assert len(aff_restored.entries) == 1
        restored_entry = next(iter(aff_restored.entries.values()))
        assert aff_restored.graph.get_node(restored_entry.node_id) is not None
        withmem = _run_memory_door_episode(
            affordances=aff_restored, use_memory=True, start_ts=60.0,
            swing_mode="pull", deadbolted=True, cmd_swing_mode="unknown", max_s=72.0,
            use_rgbd=True,
        )
    finally:
        store2.close()
    print("DEADBOLT_REVISIT_AB:", {"visit1": v1, "nomem": nomem, "withmem": withmem})
    assert not nomem["fallen"] and nomem["reached"] and nomem["aborted"]
    assert nomem["arm_probes"] == 1 and nomem["probe_swing_runs"] == 1
    assert not withmem["fallen"] and withmem["reached"] and not withmem["aborted"]
    assert withmem["det_err_m"] is not None and withmem["det_err_m"] <= 0.06
    assert withmem["memory_hit"] == "immovable_skip"
    assert withmem["arm_probes"] == 0 and withmem["probe_swing_runs"] == 0
    assert withmem["sim_time_s"] < nomem["sim_time_s"] - 4.0
    assert withmem["peak_ee_force_n"] < nomem["peak_ee_force_n"]


def test_memory_ab_door_kinematics_reuse(tmp_path: Path) -> None:
    db_path = tmp_path / "kinematics.db"
    store1, aff1 = _open_bound_affordances(db_path)
    try:
        v1 = _run_memory_door_episode(
            affordances=aff1, use_memory=True, start_ts=0.0,
            swing_mode="pull", deadbolted=False, cmd_swing_mode="unknown", door_stiffness=0.0, max_s=38.0,
        )
        assert not v1["fallen"] and v1["reached"] and v1["max_door_deg"] >= 55.0
        assert v1["probe_swing_runs"] == 1 and v1["hold_check_runs"] == 1
        assert v1["discovered_swing_mode"] == "pull" and not v1["spring_detected"]
    finally:
        store1.close()

    nomem = _run_memory_door_episode(
        affordances=SpatialAffordanceIndex(), use_memory=False, start_ts=60.0,
        swing_mode="pull", deadbolted=False, cmd_swing_mode="unknown", door_stiffness=0.0, max_s=38.0,
    )
    store2, aff_restored = _open_bound_affordances(db_path)
    try:
        restored_entry = next(iter(aff_restored.entries.values()))
        assert aff_restored.graph.get_node(restored_entry.node_id) is not None
        withmem = _run_memory_door_episode(
            affordances=aff_restored, use_memory=True, start_ts=60.0,
            swing_mode="pull", deadbolted=False, cmd_swing_mode="unknown", door_stiffness=0.0, max_s=38.0,
        )
    finally:
        store2.close()
    print("KINEMATICS_REUSE_AB:", {"visit1": v1, "nomem": nomem, "withmem": withmem})
    assert not nomem["fallen"] and nomem["reached"] and nomem["max_door_deg"] >= 55.0
    assert nomem["probe_swing_runs"] == 1 and nomem["hold_check_runs"] == 1
    assert not withmem["fallen"] and withmem["reached"] and withmem["max_door_deg"] >= 55.0
    assert withmem["memory_hit"] == "kinematics_reuse"
    assert withmem["probe_swing_runs"] == 0 and withmem["hold_check_runs"] == 0
    assert withmem["peak_ee_force_n"] < 95.0
    assert withmem["sim_time_s"] < nomem["sim_time_s"] - 1.0


def test_memory_cost_gated_detour_skip() -> None:
    # Synthetic wall with main doorway at x=6.0 and nearby short bypass gap at x=8.2.
    shell = np.zeros((80, 80), dtype=bool)
    shell[40, 10:36] = True
    shell[40, 44:48] = True
    shell[40, 56:70] = True
    omap = OnlineInteractiveMap(shell, origin=-2.0, res=0.20, inflate_m=0.30)
    aff = SpatialAffordanceIndex()
    entry = aff.lookup_or_create((6.0, 6.0), is_door=True, now_ts=0.0)
    entry.belief.alpha = 2.6
    entry.belief.beta = 3.2
    entry.belief.resistance_mean = 55.0
    entry.belief.is_immovable = False
    entry.belief.observations = 2
    entry.belief.updated_ts = 10.0

    with tempfile.TemporaryDirectory(prefix="piper_cost_") as td:
        eng, _, _, _ = _boot_arm_env(Path(td), swing_mode="pull", deadbolted=False)
        try:
            wbc = WholeBodyDoorController(
                eng._model,
                omap,
                aff,
                door_meta={"handle_xy": (6.0, 6.0), "handle_z": LEVER_HEIGHT_Z, "swing_mode": "pull"},
                goal_xy=(6.0, 7.6),
                use_memory=True,
                start_ts=12.0,
            )
            wbc.update_50hz(eng._data, rx=6.0, ry=4.8, rz=0.47, yaw=math.pi * 0.5, now_ts=0.0)
            assert wbc.tel.memory_hit == "cost_detour_skip"
            assert wbc.phase == "DETOUR_NAV"
            assert wbc.tel.arm_probes == 0
        finally:
            with contextlib.redirect_stdout(io.StringIO()):
                eng.close()


def test_memory_environment_reversal_resilience(tmp_path: Path) -> None:
    # 3A: Unlocked door remembered as pull/non-spring gets newly deadbolted.
    db_3a = tmp_path / "rev_3a.db"
    s3a_1, aff_3a_src = _open_bound_affordances(db_3a)
    try:
        v1_open = _run_memory_door_episode(
            affordances=aff_3a_src, use_memory=True, start_ts=0.0,
            swing_mode="pull", deadbolted=False, cmd_swing_mode="unknown", max_s=38.0,
        )
        assert v1_open["reached"] and not v1_open["fallen"] and v1_open["max_door_deg"] >= 55.0
    finally:
        s3a_1.close()

    s3a_2, aff_3a = _open_bound_affordances(db_3a)
    try:
        v2_locked = _run_memory_door_episode(
            affordances=aff_3a, use_memory=True, start_ts=120.0,
            swing_mode="pull", deadbolted=True, cmd_swing_mode="unknown", max_s=72.0,
        )
        entry_3a = next(iter(aff_3a.entries.values()))
        p_mov_180 = entry_3a.belief.p_movable(180.0)
        print("REVERSAL_3A:", {"v1_open": v1_open, "v2_locked": v2_locked, "p_mov_180": p_mov_180})
        assert not v2_locked["fallen"] and v2_locked["reached"]
        assert v2_locked["memory_hit"] == "kinematics_reuse"
        assert v2_locked["aborted"]
        assert v2_locked["abort_latency_s"] is not None and float(v2_locked["abort_latency_s"]) < 1.2
        assert v2_locked["is_immovable"]
        assert entry_3a.belief.is_immovable and p_mov_180 < 0.30
        assert entry_3a.known_spring is None
    finally:
        s3a_2.close()

    # 3B: Deadbolted door expires after 48h TTL, re-opens, and retains decayed p_movable >= 0.45.
    db_3b = tmp_path / "rev_3b.db"
    s3b_1, aff_3b_src = _open_bound_affordances(db_3b)
    try:
        v1_locked = _run_memory_door_episode(
            affordances=aff_3b_src, use_memory=True, start_ts=0.0,
            swing_mode="pull", deadbolted=True, cmd_swing_mode="unknown", max_s=72.0,
        )
        assert v1_locked["aborted"] and v1_locked["is_immovable"] and v1_locked["reached"]
    finally:
        s3b_1.close()

    s3b_2, aff_3b = _open_bound_affordances(db_3b)
    try:
        v2_unlocked = _run_memory_door_episode(
            affordances=aff_3b, use_memory=True, start_ts=48.0 * 3600.0,
            swing_mode="pull", deadbolted=False, cmd_swing_mode="unknown", max_s=38.0,
        )
        print("REVERSAL_3B:", {"v1_locked": v1_locked, "v2_unlocked": v2_unlocked})
        assert not v2_unlocked["fallen"] and v2_unlocked["reached"]
        assert v2_unlocked["memory_hit"] != "immovable_skip"
        assert not v2_unlocked["aborted"]
        assert v2_unlocked["max_door_deg"] >= 55.0
        assert not v2_unlocked["is_immovable"]
        assert v2_unlocked["p_movable_end"] >= 0.45
    finally:
        s3b_2.close()


def test_memory_ab_scene_object_search(tmp_path: Path) -> None:
    db_dir = tmp_path / "temporal_db"
    # Phase 1: Full walking patrol (zero teleportation) WITH real latched door_1.
    temporal1 = TemporalMemoryModule(save_dir=str(db_dir))
    temporal1.setup()
    temporal1.start()
    mem1 = OnlineSceneMemory()
    mem1.use_history(temporal1, "patrol-1")
    mem1.bind_context(("boot-1", MAP_ID, MAP_EPOCH))
    aff1 = SpatialAffordanceIndex()
    aff1.bind_store(temporal1, MAP_ID, MAP_EPOCH)
    try:
        with tempfile.TemporaryDirectory(prefix="piper_patrol_") as td:
            eng, omap, door_info, arm_hold = _build_search_env(
                Path(td), "patrol_b.xml", mug_xy=ROOMS["room_b"]["mug_xy"]
            )
            try:
                patrol_det: dict[str, dict[str, Any]] = {}
                for room_key in ("room_a", "room_c"):
                    spec = ROOMS[room_key]
                    _, _, fell = _walk_to_viewpoint(eng, omap, arm_hold, spec["view_xy"], spec["look_yaw"])
                    assert not fell
                    mujoco.mj_forward(eng._model, eng._data)
                    _, _, obj = _capture_rgbd_and_mug(eng._model, eng._data, site=f"mug_{room_key}")
                    assert obj is None, f"False positive red mug in {room_key}"
                    patrol_det[room_key] = {"detected": False}

                w_s, t_s, fell = _walk_to_viewpoint(eng, omap, arm_hold, SEARCH_START, math.pi * 0.5)
                assert not fell
                door_p, bgr_b, dv_b, obj_b = _walk_and_inspect_room_b(
                    eng, omap, door_info, arm_hold, aff1, use_memory=True, start_ts=0.0
                )
                assert obj_b is not None, "Failed to detect crimson mug in room_b"
                assert obj_b.surface is not None and len(obj_b.surface.nearby) > 0
                err_b = math.dist(obj_b.target.position, (*ROOMS["room_b"]["mug_xy"], MUG_Z))
                assert err_b < 0.25, f"Room B mug localization error too large: {err_b:.3f} m"
                patrol_det["room_b"] = {
                    "detected": True,
                    "err_m": round(err_b, 4),
                    "max_door_deg": door_p["max_door_deg"],
                }
                vx, vy = ROOMS["room_b"]["view_xy"]
                yaw = ROOMS["room_b"]["look_yaw"]
                for k in range(2):
                    seq = k + 1
                    obs_obj = FrameObject(
                        ObjectTarget("mug", "cup", obj_b.target.position),
                        obj_b.conf, obj_b.box, surface=obj_b.surface, colour="red", site="mug_room_b",
                    )
                    mem1.observe_frame([obs_obj], dv_b, ts=10.0 + k, sequence=seq)
                    mem1.record_snapshot(
                        bgr_b, vx, vy, 0.56, yaw,
                        ts=10.0 + k, sequence=seq,
                        labels=("cup",), objects=(obs_obj.target,),
                        regions=(obs_obj,), changed=True,
                    )
            finally:
                with contextlib.redirect_stdout(io.StringIO()):
                    eng.close()
        mem1.finish_visit()
    finally:
        temporal1.stop()

    # Cold restart: reload BOTH OnlineSceneMemory and SpatialAffordanceIndex from the same SQLite DB.
    temporal2 = TemporalMemoryModule(save_dir=str(db_dir))
    temporal2.setup()
    temporal2.start()
    mem2 = OnlineSceneMemory()
    mem2.use_history(temporal2, "search-2")
    mem2.bind_context(("boot-2", MAP_ID, MAP_EPOCH))
    aff2 = SpatialAffordanceIndex()
    aff2.bind_store(temporal2, MAP_ID, MAP_EPOCH)
    aff2.load_from_store()
    try:
        resolved = mem2.resolve_target("red cup")
        assert resolved["status"] == "resolved_exact", resolved
        assert resolved["best"]["site"] == "mug_room_b", resolved
        reloaded_pos = resolved["best"]["object_position"]
        assert math.hypot(reloaded_pos[0] - ROOMS["room_b"]["mug_xy"][0], reloaded_pos[1] - ROOMS["room_b"]["mug_xy"][1]) < 0.25
        assert len(aff2.entries) == 1
        d_entry = next(iter(aff2.entries.values()))
        assert d_entry.known_swing_mode == "pull" and d_entry.known_spring is False

        # Phase 2A (NoMem): blind A -> C -> open door_1 (no memory) -> B.
        with tempfile.TemporaryDirectory(prefix="piper_nomem_") as td:
            eng, omap, door_info, arm_hold = _build_search_env(
                Path(td), "search_nomem.xml", mug_xy=ROOMS["room_b"]["mug_xy"]
            )
            try:
                w_tot = 0.0
                t_tot = 0.0
                checked = 0
                found_n: FrameObject | None = None
                for rk in ("room_a", "room_c"):
                    spec = ROOMS[rk]
                    w, ts, fell = _walk_to_viewpoint(eng, omap, arm_hold, spec["view_xy"], spec["look_yaw"])
                    w_tot += w
                    t_tot += ts
                    checked += 1
                    assert not fell
                    mujoco.mj_forward(eng._model, eng._data)
                    _, _, obj = _capture_rgbd_and_mug(eng._model, eng._data, site=f"mug_{rk}")
                    assert obj is None
                w_s, t_s, fell = _walk_to_viewpoint(eng, omap, arm_hold, SEARCH_START, math.pi * 0.5)
                w_tot += w_s
                t_tot += t_s
                assert not fell
                door_n, _, _, found_n = _walk_and_inspect_room_b(
                    eng, omap, door_info, arm_hold, SpatialAffordanceIndex(), use_memory=False, start_ts=60.0
                )
                w_tot += door_n["walked_m"]
                t_tot += door_n["sim_time_s"]
                checked += 1
                assert found_n is not None
                nomem = {
                    "found": True,
                    "rooms_checked": checked,
                    "walked_m": round(w_tot, 3),
                    "sim_time_s": round(t_tot, 2),
                    "door_memory_hit": door_n["memory_hit"],
                }
            finally:
                with contextlib.redirect_stdout(io.StringIO()):
                    eng.close()

        # Phase 2B (WithMem): direct door_1 (kinematics_reuse) -> B.
        target_room = _nearest_room(reloaded_pos)
        assert target_room == "room_b"
        with tempfile.TemporaryDirectory(prefix="piper_withmem_") as td:
            eng, omap, door_info, arm_hold = _build_search_env(
                Path(td), "search_withmem.xml", mug_xy=ROOMS["room_b"]["mug_xy"], spawn_yaw=math.pi * 0.5
            )
            try:
                door_m, _, _, found_m = _walk_and_inspect_room_b(
                    eng, omap, door_info, arm_hold, aff2, use_memory=True, start_ts=60.0
                )
                assert found_m is not None
                withmem = {
                    "found": True,
                    "rooms_checked": 1,
                    "walked_m": round(door_m["walked_m"], 3),
                    "sim_time_s": round(door_m["sim_time_s"], 2),
                    "door_memory_hit": door_m["memory_hit"],
                    "door_peak_ee_force_n": door_m["peak_ee_force_n"],
                }
            finally:
                with contextlib.redirect_stdout(io.StringIO()):
                    eng.close()

        assert withmem["door_memory_hit"] == "kinematics_reuse"
        assert withmem["door_peak_ee_force_n"] < 95.0
        assert withmem["walked_m"] < nomem["walked_m"] * 0.50
        assert withmem["sim_time_s"] < nomem["sim_time_s"] * 0.65

        # Phase 2C: Mug relocated to Room C -> REAL DepthView "clear" review + frontier ranking fallback.
        with tempfile.TemporaryDirectory(prefix="piper_reloc_") as td:
            eng, omap, door_info, arm_hold = _build_search_env(
                Path(td), "search_reloc_c.xml", mug_xy=ROOMS["room_c"]["mug_xy"], spawn_yaw=math.pi * 0.5
            )
            try:
                door_r, bgr_rb, dv_rb, obj_rb = _walk_and_inspect_room_b(
                    eng, omap, door_info, arm_hold, aff2, use_memory=True, start_ts=120.0
                )
                assert obj_rb is None, "Expected mug to be absent from Room B"
                changed, reviews = mem2.observe_frame([], dv_rb, ts=100.0, sequence=10)
                assert any(r["site"] == "mug_room_b" and r["state"] == "clear" for r in reviews), reviews
                mem2.record_snapshot(
                    bgr_rb,
                    ROOMS["room_b"]["view_xy"][0],
                    ROOMS["room_b"]["view_xy"][1],
                    0.56,
                    ROOMS["room_b"]["look_yaw"],
                    ts=100.0,
                    sequence=10,
                    reviews=reviews,
                    changed=changed,
                )
                after_clear = mem2.resolve_target("red cup")
                assert after_clear["status"] != "resolved_exact" and after_clear["cleared_count"] >= 1, after_clear

                ranked = mem2.rank_frontiers_with_memory(
                    [
                        {"x": ROOMS[k]["mug_xy"][0], "y": ROOMS[k]["mug_xy"][1], "score": 0.5, "room": k}
                        for k in ("room_b", "room_a", "room_c")
                    ],
                    "red cup",
                )
                assert ranked[-1]["room"] == "room_b", ranked
                assert "refuted_clear_site" in ranked[-1].get("memory_reason", ""), ranked

                # Exit Room B along east side of open doorway to clear the swung west-hinged door leaf.
                w_tot = door_r["walked_m"]
                t_tot = door_r["sim_time_s"]
                for wp_xy, wp_yaw in (((25.85, 14.20), -math.pi * 0.5), ((25.85, 11.80), -math.pi * 0.5)):
                    w_e, t_e, fell = _walk_to_viewpoint(eng, omap, arm_hold, wp_xy, wp_yaw)
                    w_tot += w_e
                    t_tot += t_e
                    assert not fell

                checked_reloc = ["room_b"]
                found_c: FrameObject | None = None
                seq_r = 10
                for f_item in ranked:
                    rk = f_item["room"]
                    if rk == "room_b":
                        continue
                    spec = ROOMS[rk]
                    w_r, t_r, fell = _walk_to_viewpoint(eng, omap, arm_hold, spec["view_xy"], spec["look_yaw"])
                    w_tot += w_r
                    t_tot += t_r
                    checked_reloc.append(rk)
                    assert not fell
                    mujoco.mj_forward(eng._model, eng._data)
                    bgr_r, dv_r, obj_r = _capture_rgbd_and_mug(eng._model, eng._data, site=f"mug_{rk}")
                    if obj_r is not None:
                        found_c = obj_r
                        err_c = math.dist(obj_r.target.position, (*ROOMS["room_c"]["mug_xy"], MUG_Z))
                        assert err_c < 0.25, f"Relocated mug error too large: {err_c:.3f} m"
                        for k in range(2):
                            seq_r += 1
                            obs_c = FrameObject(
                                ObjectTarget("mug", "cup", obj_r.target.position),
                                obj_r.conf, obj_r.box, surface=obj_r.surface, colour="red", site="mug_room_c",
                            )
                            mem2.observe_frame([obs_c], dv_r, ts=120.0 + k, sequence=seq_r)
                            mem2.record_snapshot(
                                bgr_r, spec["view_xy"][0], spec["view_xy"][1], 0.56, spec["look_yaw"],
                                ts=120.0 + k, sequence=seq_r,
                                labels=("cup",), objects=(obs_c.target,),
                                regions=(obs_c,), changed=True,
                            )
                        break
                assert found_c is not None and checked_reloc[-1] == "room_c"
                final_resolved = mem2.resolve_target("red cup")
                assert final_resolved["best"]["site"] == "mug_room_c", final_resolved
                reloc = {
                    "checked_order": checked_reloc,
                    "walked_m": round(w_tot, 3),
                    "sim_time_s": round(t_tot, 2),
                    "after_clear_status": after_clear["status"],
                    "cleared_count": after_clear["cleared_count"],
                    "final_site": final_resolved["best"]["site"],
                }
            finally:
                with contextlib.redirect_stdout(io.StringIO()):
                    eng.close()

        print(
            "SCENE_OBJECT_SEARCH_AB:",
            {"patrol": patrol_det, "nomem": nomem, "withmem": withmem, "reloc": reloc},
        )
    finally:
        temporal2.stop()
