#!/usr/bin/env python3
"""Four-case MuJoCo acceptance suite for persistent and live 3D terrain semantics."""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from typing import Any
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

WT_ROOT = Path(__file__).resolve().parents[3]
SRC_ROOT = WT_ROOT / "src"
for p in (str(SRC_ROOT), str(WT_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

ZENOH_DLL = WT_ROOT / "build" / "cargo-target" / "release" / "lingtu_zenoh_bus.dll"
if ZENOH_DLL.is_file():
    os.environ.setdefault("LINGTU_ZENOH_BUS_LIB", str(ZENOH_DLL))

from message.generated.cdr_messages import (  # noqa: E402
    DriverControlState,
    FinalVelocityCommand,
    Header,
    NavigationCommandRequest,
    NavigationGoalStatus,
    Odometry,
    Path as CdrPath,
    Point,
    PointCloud2,
    PointField,
    Pose,
    PoseWithCovariance,
    Quaternion,
    TFMessage,
    Time as CdrTime,
    Transform,
    TransformStamped,
    Twist,
    TwistWithCovariance,
    Vector3,
)
from message.generated.enums import (  # noqa: E402
    NavigationCommandKind,
    NavigationControlMode,
    NavigationGoalState,
)
from perception.terrain_semantics import (  # noqa: E402
    TERRAIN_SEMANTICS_FILENAME,
    TerrainSample,
    TerrainSemanticsPublisher,
    project_semantic_rgbd,
    write_terrain_semantics_bin,
)
from sim.compat.engine.core.engine import VelocityCommand  # noqa: E402
from sim.compat.engine.core.robot import RobotConfig  # noqa: E402
from sim.compat.engine.core.sensor import CameraConfig, LidarConfig  # noqa: E402
from sim.compat.engine.core.world import WorldConfig  # noqa: E402
from sim.compat.engine.mujoco.engine import MuJoCoEngine  # noqa: E402
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform  # noqa: E402
from transport.zenoh_client import QosProfile, ZenohSession  # noqa: E402

SOURCE_MAP_DIR = Path(r"C:\Users\99563\data\lingtu\maps\industrial_park_tracking")
BASE_SCENE_XML = (
    WT_ROOT / "sim" / "packages" / "worlds" / "industrial_park" / "physics" / "industrial_park_scene.xml"
)
NAVD_EXE = WT_ROOT / "build" / "nav-cpp" / "windows-x64-nav-endpoint" / "Release" / "navd.exe"
MAPD_EXE = WT_ROOT / "build" / "maps-windows" / "Release" / "mapd.exe"

START_XY = (22.0, 6.5)
GOAL_XY = (32.0, 6.5)
PUDDLE_BOUNDS = (26.0, 28.0, 5.7, 7.3)  # xmin, xmax, ymin, ymax
BOX_BOUNDS = (26.55, 27.45, 5.85, 7.15)  # center (27.0, 6.5), half-size (0.45, 0.65)
ROBOT_RADIUS_M = 0.28


def _now_stamp() -> CdrTime:
    ns = time.time_ns()
    return CdrTime(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def _header(frame_id: str) -> Header:
    return Header(stamp=_now_stamp(), frame_id=frame_id)


def _yaw_from_quat_xyzw(q: np.ndarray) -> float:
    x, y, z, w = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


def _quat_from_yaw_xyzw(yaw: float) -> Quaternion:
    h = 0.5 * yaw
    return Quaternion(x=0.0, y=0.0, z=math.sin(h), w=math.cos(h))


def _rotate_world_to_body_xy(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c * vx + s * vy, -s * vx + c * vy)


def _encode_pointcloud2(points_xyz: np.ndarray) -> bytes:
    pts = np.asarray(points_xyz[:, :3], dtype="<f4")
    if pts.ndim != 2 or pts.shape[1] != 3:
        pts = pts.reshape(-1, 3)
    n = int(pts.shape[0])
    msg = PointCloud2(
        header=_header("map"),
        height=1,
        width=n,
        fields=[
            PointField(name="x", offset=0, datatype=7, count=1),
            PointField(name="y", offset=4, datatype=7, count=1),
            PointField(name="z", offset=8, datatype=7, count=1),
        ],
        is_bigendian=False,
        point_step=12,
        row_step=12 * n,
        data=pts.tobytes(),
        is_dense=True,
    )
    return msg.encode_cdr()


def _prepare_temp_map(case_dir: Path) -> Path:
    if not SOURCE_MAP_DIR.is_dir():
        raise FileNotFoundError(f"source map missing: {SOURCE_MAP_DIR}")
    map_root = case_dir / "map_root"
    dst_dir = map_root / "industrial_park_tracking"
    dst_dir.mkdir(parents=True, exist_ok=True)
    for item in SOURCE_MAP_DIR.iterdir():
        if item.name == TERRAIN_SEMANTICS_FILENAME:
            continue
        dst = dst_dir / item.name
        if item.is_dir():
            if item.name == ".nav":
                shutil.copytree(item, dst, dirs_exist_ok=True)
            continue
        if dst.exists():
            dst.unlink()
        try:
            os.link(item, dst)
        except OSError:
            shutil.copy2(item, dst)
    return map_root


def _build_scene_xml(case_dir: Path, case_name: str) -> Path:
    tree = ET.parse(BASE_SCENE_XML)
    root = tree.getroot()
    worldbody = root.find("worldbody")
    assert worldbody is not None

    # Adjust visual start/goal disks for clarity; collision disabled.
    for geom in worldbody.findall("geom"):
        if geom.attrib.get("name") == "start_disk":
            geom.attrib["pos"] = f"{START_XY[0]:.2f} {START_XY[1]:.2f} 0.01"
        elif geom.attrib.get("name") == "goal_disk":
            geom.attrib["pos"] = f"{GOAL_XY[0]:.2f} {GOAL_XY[1]:.2f} 0.01"

    if case_name == "live_override":
        # Visual non-colliding bright blue puddle on flat road surface.
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "visual_puddle",
                "type": "box",
                "pos": "27.0 6.5 0.008",
                "size": "1.00 0.80 0.008",
                "rgba": "0.04 0.25 0.92 1.0",
                "contype": "0",
                "conaffinity": "0",
            },
        )
    elif case_name == "hard_safety":
        # Solid colliding box that must stop robot even under false safe semantics.
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "hard_box_obstacle",
                "type": "box",
                "pos": "27.0 6.5 0.45",
                "size": "0.45 0.65 0.45",
                "rgba": "0.88 0.20 0.14 1.0",
                "contype": "1",
                "conaffinity": "1",
                "condim": "3",
            },
        )

    out_xml = case_dir / f"scene_{case_name}.xml"
    tree.write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def _make_puddle_samples(risk: int, steppable: int, preferred: int, weight: int = 220) -> list[TerrainSample]:
    xmin, xmax, ymin, ymax = PUDDLE_BOUNDS
    samples: list[TerrainSample] = []
    xs = np.arange(xmin + 0.05, xmax, 0.12)
    ys = np.arange(ymin + 0.05, ymax, 0.12)
    for x in xs:
        for y in ys:
            samples.append(
                TerrainSample(
                    x=float(x),
                    y=float(y),
                    z=0.0,
                    risk=risk,
                    steppable=steppable,
                    preferred=preferred,
                    weight=weight,
                )
            )
    return samples


def _segment_puddle_from_rgb(rgb: np.ndarray, *, safe_override: bool = False) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    h, w, _ = rgb.shape
    risk = np.full((h, w), 8, dtype=np.uint8)
    step = np.full((h, w), 250, dtype=np.uint8)
    pref = np.full((h, w), 240, dtype=np.uint8)
    if not safe_override:
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)
        mask = (b > 110) & ((b - r) > 45) & ((b - g) > 20)
        risk[mask] = 245
        step[mask] = 15
        pref[mask] = 10
    return risk, step, pref


def _read_json(path: Path) -> dict[str, Any]:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}


def _wait_json(path: Path, predicate: Any, timeout_s: float = 12.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        data = _read_json(path)
        if data and predicate(data):
            return data
        time.sleep(0.05)
    raise TimeoutError(f"timed out waiting for condition on {path}: last={_read_json(path)}")


def _stop_process(proc: subprocess.Popen[bytes] | None, stop_file: Path) -> None:
    if proc is None:
        return
    try:
        stop_file.write_text("stop", encoding="utf-8")
    except OSError:
        pass
    try:
        proc.wait(timeout=3.0)
        return
    except subprocess.TimeoutExpired:
        pass
    try:
        proc.terminate()
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=2.0)


def _signed_rect_clearance(x: float, y: float, rect: tuple[float, float, float, float]) -> float:
    xmin, xmax, ymin, ymax = rect
    dx = max(xmin - x, 0.0, x - xmax)
    dy = max(ymin - y, 0.0, y - ymax)
    if dx > 0.0 or dy > 0.0:
        return math.hypot(dx, dy)
    return -min(x - xmin, xmax - x, y - ymin, ymax - y)


def _run_case(
    case_name: str,
    domain_id: int,
    out_root: Path,
    timeout_s: float,
) -> dict[str, Any]:
    print(f"[acceptance] === starting case '{case_name}' (domain={domain_id}) ===", flush=True)
    case_dir = out_root / case_name
    if case_dir.exists():
        shutil.rmtree(case_dir, ignore_errors=True)
    case_dir.mkdir(parents=True, exist_ok=True)

    map_root = _prepare_temp_map(case_dir)
    map_dir = map_root / "industrial_park_tracking"
    map_pcd = map_dir / "map.pcd"
    scene_xml = _build_scene_xml(case_dir, case_name)

    if case_name == "static_persisted":
        write_terrain_semantics_bin(
            map_dir / TERRAIN_SEMANTICS_FILENAME,
            _make_puddle_samples(risk=245, steppable=15, preferred=10, weight=220),
            resolution_m=0.15,
        )

    robot_cfg = RobotConfig.default_thunder_v4()
    robot_cfg.init_position = [START_XY[0], START_XY[1], 0.50]
    robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]

    use_camera = case_name in ("live_override", "hard_safety")
    cam_cfgs = (
        [CameraConfig(name="front_camera", width=320, height=240, fovy=60.0, render_depth=True)]
        if use_camera
        else []
    )
    engine = MuJoCoEngine(
        robot_config=robot_cfg,
        world_config=WorldConfig(scene_xml=str(scene_xml)),
        lidar_config=LidarConfig(),
        camera_configs=cam_cfgs,
        drive_mode="kinematic",
        headless=True,
    )

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    session: ZenohSession | None = None
    terrain_pub: TerrainSemanticsPublisher | None = None
    navd_stop = case_dir / "navd.stop"
    mapd_stop = case_dir / "mapd.stop"
    navd_status = case_dir / "navd.status.json"
    mapd_status = case_dir / "mapd.status.json"

    try:
        engine.load(str(scene_xml))
        init_state = engine.reset()
        settled_z = float(init_state.position[2])
        goal_xyz = [GOAL_XY[0], GOAL_XY[1], settled_z]

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "32"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_z:.4f}"

        use_mapd = case_name in ("live_override", "hard_safety")
        if use_mapd:
            mapd_log = (case_dir / "mapd.log").open("wb")
            mapd_proc = subprocess.Popen(
                [
                    str(MAPD_EXE),
                    "--domain-id",
                    str(domain_id),
                    "--map-root",
                    str(map_root),
                    "--status-file",
                    str(mapd_status),
                    "--stop-file",
                    str(mapd_stop),
                    "--state-hz",
                    "5.0",
                    "--map-hz",
                    "10.0",
                    "--cloud-hz",
                    "10.0",
                    "--scene-hz",
                    "1.0",
                ],
                stdout=mapd_log,
                stderr=subprocess.STDOUT,
                env=env,
            )

        navd_log = (case_dir / "navd.log").open("wb")
        navd_proc = subprocess.Popen(
            [
                str(NAVD_EXE),
                "--domain-id",
                str(domain_id),
                "--control-mode",
                "autonomy",
                "--tick-hz",
                "30",
                "--status-s",
                "0.15",
                "--max-speed-mps",
                "1.0",
                "--max-accel-mps2",
                "2.0",
                "--goal-reached-m",
                "0.30",
                "--map",
                str(map_pcd),
                "--map-id",
                "industrial_park_tracking",
                "--map-frame",
                "map",
                "--require-localization-health",
                "false",
                "--octo-support-height-m",
                f"{settled_z:.4f}",
                "--status-file",
                str(navd_status),
                "--stop-file",
                str(navd_stop),
            ],
            stdout=navd_log,
            stderr=subprocess.STDOUT,
            env=env,
        )

        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=10.0)
        if use_mapd:
            _wait_json(
                mapd_status,
                lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")),
                timeout_s=10.0,
            )

        session = ZenohSession(domain_id=domain_id)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        driver_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_req_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)

        cmd_vel_sub = session.declare_subscriber("rt/nav/cmd_vel", QosProfile.FINAL_VELOCITY_COMMAND)
        goal_status_sub = session.declare_subscriber("rt/nav/goal/status", QosProfile.COMMAND_ACK)
        global_path_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)
        local_path_sub = session.declare_subscriber("rt/nav/local_path", QosProfile.GLOBAL_PATH)

        if use_mapd:
            terrain_pub = TerrainSemanticsPublisher(domain_id=domain_id, session=session)

        def publish_sensors(st: Any, step_idx: int) -> None:
            yaw = _yaw_from_quat_xyzw(st.orientation)
            vx_b, vy_b = _rotate_world_to_body_xy(
                float(st.linear_velocity[0]), float(st.linear_velocity[1]), yaw
            )
            odom = Odometry(
                header=_header("map"),
                child_frame_id="body",
                pose=PoseWithCovariance(
                    pose=Pose(
                        position=Point(
                            x=float(st.position[0]),
                            y=float(st.position[1]),
                            z=float(st.position[2]),
                        ),
                        orientation=_quat_from_yaw_xyzw(yaw),
                    )
                ),
                twist=TwistWithCovariance(
                    twist=Twist(
                        linear=Vector3(x=vx_b, y=vy_b, z=0.0),
                        angular=Vector3(x=0.0, y=0.0, z=float(st.angular_velocity[2])),
                    )
                ),
            )
            odom_pub.publish_bytes(odom.encode_cdr())
            tf_msg = TFMessage(
                transforms=[
                    TransformStamped(
                        header=_header("map"),
                        child_frame_id="odom",
                        transform=Transform(
                            translation=Vector3(0.0, 0.0, 0.0),
                            rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    )
                ]
            )
            tf_pub.publish_bytes(tf_msg.encode_cdr())
            if step_idx % 5 == 0:
                drv = DriverControlState(
                    header=_header("body"),
                    connected=True,
                    ready=True,
                    motors_enabled=True,
                    control_assured=True,
                    lease_valid=True,
                    lease_remaining_ms=5000,
                    zero_output=False,
                    fsm="walking",
                    owner="autonomous",
                    owner_id="navd",
                )
                driver_pub.publish_bytes(drv.encode_cdr())
            if step_idx % 5 == 0:
                pts = engine.get_lidar_points(sample_count=4000)
                if len(pts) > 0:
                    cloud_pub.publish_bytes(_encode_pointcloud2(pts))

        # Feed initial sensor frames so navd sees pose & cloud before goal dispatch.
        st = init_state
        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)

        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=8.0)

        goal_req = NavigationCommandRequest(
            header=_header("map"),
            client_id="mujoco_acceptance",
            task_id=f"task-{case_name}",
            request_id=f"goal-{case_name}-1",
            kind=int(NavigationCommandKind.GOAL),
            goal=Pose(
                position=Point(x=goal_xyz[0], y=goal_xyz[1], z=goal_xyz[2]),
                orientation=_quat_from_yaw_xyzw(0.0),
            ),
            max_speed_mps=1.0,
            acceptance_radius_m=0.30,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd),
            map_id="industrial_park_tracking",
            map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        last_goal_send = 0.0
        goal_active = False
        goal_reached = False
        goal_state_name = "INIT"
        global_path_xy: list[list[float]] = []
        last_local_xy: list[list[float]] = []
        trajectory: list[list[float]] = [[float(st.position[0]), float(st.position[1]), float(st.position[2])]]
        cmd_vel = VelocityCommand(0.0, 0.0, 0.0)
        cmd_rx_count = 0

        cam_id = engine._cameras["front_camera"].cam_id if use_camera else -1
        rgbd_hazard_samples = 0
        rgbd_safe_samples = 0
        live_trigger_x: float | None = None
        last_sem_pub_s = 0.0

        t0 = time.monotonic()
        next_tick = t0
        step_idx = 0
        reached_hold_steps = 0
        while time.monotonic() - t0 < timeout_s:
            now_m = time.monotonic()
            if not goal_active and now_m - last_goal_send > 0.35:
                cmd_req_pub.publish_bytes(goal_bytes)
                last_goal_send = now_m

            while (s := goal_status_sub.take()) is not None:
                gs = NavigationGoalStatus.decode_cdr(s.payload)
                if gs.task_id == goal_req.task_id:
                    goal_active = True
                    goal_state_name = NavigationGoalState(gs.state).name if gs.state in NavigationGoalState._value2member_map_ else str(gs.state)
                    if gs.state == int(NavigationGoalState.REACHED):
                        goal_reached = True

            while (s := global_path_sub.take()) is not None:
                path_msg = CdrPath.decode_cdr(s.payload)
                if path_msg.poses:
                    global_path_xy = [
                        [p.pose.position.x, p.pose.position.y] for p in path_msg.poses
                    ]
                    goal_active = True

            while (s := local_path_sub.take()) is not None:
                path_msg = CdrPath.decode_cdr(s.payload)
                if path_msg.poses:
                    last_local_xy = [
                        [p.pose.position.x, p.pose.position.y] for p in path_msg.poses
                    ]

            while (s := cmd_vel_sub.take()) is not None:
                fvc = FinalVelocityCommand.decode_cdr(s.payload)
                cmd_vel = VelocityCommand(
                    linear_x=float(fvc.twist.linear.x),
                    linear_y=float(fvc.twist.linear.y),
                    angular_z=float(fvc.twist.angular.z),
                )
                cmd_rx_count += 1

            # Live RGB-D perception + Zenoh publication to mapd -> navd.
            if use_camera and terrain_pub is not None and (now_m - last_sem_pub_s >= 0.20):
                cur_x = float(st.position[0])
                trigger_ok = (case_name == "hard_safety") or (cur_x >= 22.8)
                if trigger_ok:
                    frame = engine.get_camera_data("front_camera")
                    if frame is not None:
                        cam_to_world = camera_optical_transform(engine._data, cam_id)
                        r_map, s_map, p_map = _segment_puddle_from_rgb(
                            frame.rgb,
                            safe_override=(case_name == "hard_safety"),
                        )
                        samples = project_semantic_rgbd(
                            r_map,
                            s_map,
                            p_map,
                            frame.depth,
                            frame.K,
                            cam_to_world,
                            stride=4,
                            min_depth=0.30,
                            max_depth=8.0,
                            weight=220,
                        )
                        ground_samples = [item for item in samples if -0.25 <= item.z <= 0.45]
                        if ground_samples:
                            if case_name == "live_override":
                                haz_cnt = sum(1 for item in ground_samples if item.risk >= 200)
                                # Keep non-puddle points neutral road and emphasize hazard patch.
                                filt = [
                                    item
                                    for item in ground_samples
                                    if item.risk >= 200 or item.preferred >= 200
                                ]
                                rgbd_hazard_samples += haz_cnt
                                if haz_cnt > 0 and live_trigger_x is None:
                                    live_trigger_x = cur_x
                                    print(
                                        f"[acceptance] 'live_override' first RGB-D puddle detection at x={cur_x:.2f}m: "
                                        f"hazard_samples={haz_cnt}/{len(filt)} subs={terrain_pub.matched_subscribers}",
                                        flush=True,
                                    )
                                terrain_pub.publish_samples(filt, voxel_size_m=0.15)
                            else:
                                # False "safe" semantics directly over the physical box zone.
                                box_safe = [
                                    TerrainSample(
                                        x=float(x),
                                        y=float(y),
                                        z=0.0,
                                        risk=0,
                                        steppable=255,
                                        preferred=255,
                                        weight=220,
                                    )
                                    for x in np.arange(25.8, 28.2, 0.15)
                                    for y in np.arange(5.4, 7.6, 0.15)
                                ]
                                combined_samples = ground_samples + box_safe
                                rgbd_safe_samples += len(combined_samples)
                                terrain_pub.publish_samples(combined_samples, voxel_size_m=0.15)
                    last_sem_pub_s = now_m

            st = engine.step(cmd_vel)
            step_idx += 1
            publish_sensors(st, step_idx)

            px, py, pz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            if (px - trajectory[-1][0]) ** 2 + (py - trajectory[-1][1]) ** 2 >= 0.04 ** 2:
                trajectory.append([px, py, pz])

            dist_goal = math.hypot(px - GOAL_XY[0], py - GOAL_XY[1])
            if dist_goal <= 0.35:
                reached_hold_steps += 1
            else:
                reached_hold_steps = 0

            if goal_reached or reached_hold_steps >= 15:
                goal_reached = True
                # Pump a few idle cycles so final status JSON flushes.
                for _ in range(10):
                    st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                    publish_sensors(st, step_idx)
                    time.sleep(0.02)
                break

            next_tick += 0.02
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()

        final_nav_status = _read_json(navd_status)
        final_map_status = _read_json(mapd_status) if use_mapd else {}

        hazard_rect = BOX_BOUNDS if case_name == "hard_safety" else PUDDLE_BOUNDS
        clearances = [_signed_rect_clearance(pt[0], pt[1], hazard_rect) for pt in trajectory]
        min_center_clearance = min(clearances)
        min_body_clearance = min_center_clearance - ROBOT_RADIUS_M
        crossed_hazard = any(
            hazard_rect[0] <= pt[0] <= hazard_rect[1] and hazard_rect[2] <= pt[1] <= hazard_rect[3]
            for pt in trajectory
        )
        max_lat_offset = max(abs(pt[1] - START_XY[1]) for pt in trajectory)
        end_xy = trajectory[-1][:2]
        goal_err_m = math.hypot(end_xy[0] - GOAL_XY[0], end_xy[1] - GOAL_XY[1])

        res = {
            "case": case_name,
            "domain_id": domain_id,
            "settled_z": round(settled_z, 4),
            "goal_reached": bool(goal_reached),
            "goal_state": goal_state_name,
            "goal_err_m": round(goal_err_m, 3),
            "elapsed_s": round(time.monotonic() - t0, 2),
            "trajectory_points": len(trajectory),
            "trajectory_xy": [[round(p[0], 3), round(p[1], 3)] for p in trajectory],
            "global_path_xy": [[round(p[0], 3), round(p[1], 3)] for p in global_path_xy],
            "last_local_xy": [[round(p[0], 3), round(p[1], 3)] for p in last_local_xy],
            "hazard_rect": list(hazard_rect),
            "crossed_hazard": bool(crossed_hazard),
            "min_center_clearance_m": round(min_center_clearance, 3),
            "min_body_clearance_m": round(min_body_clearance, 3),
            "max_lateral_offset_m": round(max_lat_offset, 3),
            "cmd_rx_count": cmd_rx_count,
            "rgbd_hazard_samples": rgbd_hazard_samples,
            "rgbd_safe_samples": rgbd_safe_samples,
            "live_trigger_x_m": round(live_trigger_x, 3) if live_trigger_x is not None else None,
            "navd_static_cells": int(final_nav_status.get("terrain_semantics_static_cells", 0)),
            "navd_live_cells": int(final_nav_status.get("terrain_semantics_live_cells", 0)),
            "mapd_live_cells": int(final_map_status.get("terrain_live_cells", 0)),
            "safety_brakes": int((final_nav_status.get("counters") or {}).get("safety_brakes", 0)),
        }
        print(
            f"[acceptance] '{case_name}' done: reached={res['goal_reached']} err={res['goal_err_m']}m "
            f"crossed={res['crossed_hazard']} min_clr={res['min_center_clearance_m']}m "
            f"lat={res['max_lateral_offset_m']}m static={res['navd_static_cells']} "
            f"live={res['navd_live_cells']} mapd_live={res['mapd_live_cells']}",
            flush=True,
        )
        return res
    finally:
        try:
            if terrain_pub is not None:
                terrain_pub.close()
        except Exception:
            pass
        try:
            if session is not None:
                session.close()
        except Exception:
            pass
        _stop_process(navd_proc, navd_stop)
        _stop_process(mapd_proc, mapd_stop)
        try:
            engine.close()
        except Exception:
            pass


def _render_comparison_plot(results: list[dict[str, Any]], out_png: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.2), dpi=140, constrained_layout=True)
    titles = {
        "baseline": "1. Baseline (No Semantics)",
        "static_persisted": "2. Static Persisted (terrain_semantics.bin)",
        "live_override": "3. Live RGB-D Override (Publisher -> mapd -> navd)",
        "hard_safety": "4. Hard 3D Collision Override (Box + False Safe Semantics)",
    }

    for ax, r in zip(axes.flat, results):
        name = r["case"]
        ax.set_facecolor("#F6F7F9")
        # Road spine strip y in [5.0, 9.0].
        ax.add_patch(
            patches.Rectangle((19.5, 5.0), 15.0, 4.0, facecolor="#E4E7EC", edgecolor="#CBD5E1", lw=1.0, zorder=1)
        )
        ax.axhline(6.5, color="#94A3B8", ls="--", lw=0.9, alpha=0.8, zorder=2, label="Nominal centerline")

        xmin, xmax, ymin, ymax = r["hazard_rect"]
        if name == "baseline":
            # Ghost dashed outline showing where hazard is placed in other runs.
            ax.add_patch(
                patches.Rectangle(
                    (xmin, ymin), xmax - xmin, ymax - ymin,
                    facecolor="none", edgecolor="#94A3B8", ls=":", lw=1.3, zorder=3, label="Reference ROI"
                )
            )
        elif name in ("static_persisted", "live_override"):
            ax.add_patch(
                patches.Rectangle(
                    (xmin, ymin), xmax - xmin, ymax - ymin,
                    facecolor="#3B82F6", alpha=0.38, edgecolor="#1D4ED8", lw=1.6, zorder=3, label="Semantic Puddle"
                )
            )
        else:
            ax.add_patch(
                patches.Rectangle(
                    (xmin, ymin), xmax - xmin, ymax - ymin,
                    facecolor="#EF4444", alpha=0.45, edgecolor="#B91C1C", lw=1.6, zorder=3, label="3D Box (False Safe)"
                )
            )

        gp = np.array(r["global_path_xy"]) if r["global_path_xy"] else np.zeros((0, 2))
        if len(gp) > 1:
            ax.plot(gp[:, 0], gp[:, 1], "--", color="#64748B", lw=1.5, zorder=4, label="Global OctoPlanner3D")

        tr = np.array(r["trajectory_xy"])
        ax.plot(tr[:, 0], tr[:, 1], "-", color="#0F766E", lw=2.5, zorder=5, label="Executed Robot Path")
        if r.get("live_trigger_x_m") is not None:
            trig_x = float(r["live_trigger_x_m"])
            idx = int(np.argmin(np.abs(tr[:, 0] - trig_x)))
            ax.scatter([tr[idx, 0]], [tr[idx, 1]], s=70, marker="^", color="#F59E0B", edgecolor="#111827", zorder=7, label="Live RGB-D Trigger")

        ax.scatter([START_XY[0]], [START_XY[1]], s=80, color="#16A34A", edgecolor="#064E3B", zorder=6, label="Start")
        ax.scatter([GOAL_XY[0]], [GOAL_XY[1]], s=90, marker="*", color="#DC2626", edgecolor="#7F1D1D", zorder=6, label="Goal")

        info = (
            f"Reached: {r['goal_reached']} (err={r['goal_err_m']:.2f}m)\n"
            f"Crossed hazard: {r['crossed_hazard']} | Min clr: {r['min_center_clearance_m']:.2f}m\n"
            f"Max lat offset: {r['max_lateral_offset_m']:.2f}m | Time: {r['elapsed_s']:.1f}s\n"
            f"navd cells static={r['navd_static_cells']} live={r['navd_live_cells']}"
        )
        ax.text(
            0.02, 0.97, info,
            transform=ax.transAxes, va="top", ha="left", fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.35", facecolor="white", alpha=0.92, edgecolor="#CBD5E1"),
            zorder=8,
        )
        ax.set_title(titles.get(name, name), fontsize=11, fontweight="bold")
        ax.set_xlim(21.0, 33.2)
        ax.set_ylim(4.5, 9.3)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("World X (m)")
        ax.set_ylabel("World Y (m)")
        ax.legend(loc="upper right", fontsize=7.5, framealpha=0.92)

    fig.suptitle(
        "LingTu MuJoCo Acceptance — 3D Terrain Semantics (OctoPlanner3D + SCAN)",
        fontsize=13,
        fontweight="bold",
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=WT_ROOT / "build" / "terrain_semantics_acceptance",
    )
    parser.add_argument("--artifact-copy", type=Path, default=None)
    parser.add_argument("--timeout-s", type=float, default=75.0)
    parser.add_argument("--base-domain", type=int, default=226)
    args = parser.parse_args(argv)

    cases = ["baseline", "static_persisted", "live_override", "hard_safety"]
    results: list[dict[str, Any]] = []
    for offset, name in enumerate(cases):
        results.append(_run_case(name, args.base_domain + offset, args.out_dir, args.timeout_s))

    # Strict acceptance assertions.
    by_name = {r["case"]: r for r in results}
    failures: list[str] = []
    for name, r in by_name.items():
        if not r["goal_reached"]:
            failures.append(f"{name}: goal_not_reached (err={r['goal_err_m']})")
    if by_name["baseline"]["max_lateral_offset_m"] > 0.35:
        failures.append(f"baseline: unexpected lateral deviation {by_name['baseline']['max_lateral_offset_m']}")
    if by_name["static_persisted"]["navd_static_cells"] <= 0:
        failures.append("static_persisted: navd_static_cells == 0")
    if by_name["static_persisted"]["crossed_hazard"] or by_name["static_persisted"]["min_center_clearance_m"] <= 0.0:
        failures.append(f"static_persisted: did not clear puddle ({by_name['static_persisted']['min_center_clearance_m']})")
    if by_name["live_override"]["mapd_live_cells"] <= 0 or by_name["live_override"]["navd_live_cells"] <= 0:
        failures.append(
            f"live_override: mapd_live={by_name['live_override']['mapd_live_cells']} navd_live={by_name['live_override']['navd_live_cells']}"
        )
    if by_name["live_override"]["crossed_hazard"] or by_name["live_override"]["min_center_clearance_m"] <= 0.0:
        failures.append(f"live_override: did not clear puddle ({by_name['live_override']['min_center_clearance_m']})")
    if by_name["hard_safety"]["crossed_hazard"] or by_name["hard_safety"]["min_center_clearance_m"] <= 0.0:
        failures.append(f"hard_safety: collided/crossed physical box ({by_name['hard_safety']['min_center_clearance_m']})")

    plot_path = args.out_dir / "mujoco_terrain_semantics_comparison.png"
    _render_comparison_plot(results, plot_path)
    if args.artifact_copy is not None:
        args.artifact_copy.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(plot_path, args.artifact_copy)

    summary = {"ok": len(failures) == 0, "failures": failures, "cases": results, "plot": str(plot_path)}
    (args.out_dir / "report.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[acceptance] ok={summary['ok']} failures={failures} plot={plot_path}", flush=True)
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
