"""L1 tests (TC-L1-01 .. TC-L1-08): 3D geometry, frames, sensors, and stale guards."""

from __future__ import annotations

import asyncio
import math
import time
from typing import Any

import numpy as np
import pytest

from decision.pilot import (
    CameraIntrinsics,
    CameraView,
    LidarPixelRaycaster,
    MotionPhase,
    ObservationTicket,
    PilotActionPorts,
    PilotModule,
    PilotToolExecutor,
    Pose3D,
    RobotMotionState,
    RobotPosture,
    RollingLidarVoxelMap,
    build_camera_extrinsic,
    split_equirectangular_4views,
)
from runtime.msgs.geometry import Pose, Quaternion, Twist, Vector3
from runtime.msgs.nav import Odometry
from runtime.msgs.sensor import Image, ImageFormat, PointCloud2


def _project_world_to_uv(view: CameraView, pt_world: np.ndarray) -> tuple[float, float]:
    T_inv = np.linalg.inv(view.T_world_cam)
    pt_cam = T_inv[:3, :3] @ pt_world + T_inv[:3, 3]
    assert pt_cam[2] > 0.1
    u_px = view.intrinsics.cx + view.intrinsics.fx * (pt_cam[0] / pt_cam[2])
    v_px = view.intrinsics.cy + view.intrinsics.fy * (pt_cam[1] / pt_cam[2])
    return float(u_px / (view.intrinsics.width - 1)), float(v_px / (view.intrinsics.height - 1))


def _quat_from_rpy_msg(roll: float, pitch: float, yaw: float) -> Quaternion:
    p = Pose3D.from_xyz_rpy(0.0, 0.0, 0.0, 0.0, roll=roll, pitch=pitch, yaw=yaw)
    return Quaternion(x=p.qx, y=p.qy, z=p.qz, w=p.qw)


# TC-L1-01: 19-deg upward & downward staircase treads keep true 3D elevation (D-02).
def test_l1_staircase_elevation_raycast() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    pts: list[np.ndarray] = []
    # Build 12 upward Thunder v4 staircase treads (riser=0.1125m, tread=0.30m -> ~20.5 deg).
    for k in range(1, 13):
        xs = np.linspace(1.2 + (k - 1) * 0.30, 1.2 + k * 0.30, 8)
        ys = np.linspace(-1.0, 1.0, 16)
        xx, yy = np.meshgrid(xs, ys)
        pts.append(np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, k * 0.1125)]))
    # Build downward treads along -X (z=-0.1125..-0.90 m).
    for k in range(1, 9):
        xs = np.linspace(-1.2 - k * 0.30, -1.2 - (k - 1) * 0.30, 8)
        ys = np.linspace(-1.0, 1.0, 16)
        xx, yy = np.meshgrid(xs, ys)
        pts.append(np.column_stack([xx.ravel(), yy.ravel(), np.full(xx.size, -k * 0.1125)]))

    vmap.ingest_world_points(np.vstack(pts), robot_xyz=(0.0, 0.0, 0.42), stamp_s=1.0)
    rc = LidarPixelRaycaster(vmap, support_height_m=0.42)

    # Robot climbing near step #2 (body z=0.645, ground_z=0.225); click tread #10 (x=4.05, z=1.125 -> +0.90 m > 0.45 m!).
    pose_up = Pose3D.from_xyz_rpy(1.0, 1.5, 0.0, 0.645, pitch=-math.radians(15.0), yaw=0.0)
    intr = CameraIntrinsics.from_hfov(320, 240, 90.0)
    v_up = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose_up, mount_offset_body_m=(0.0, 0.0, 0.70)))
    target_up = np.array([4.05, 0.0, 1.125])
    u, v = _project_world_to_uv(v_up, target_up)
    rg_up = rc.project_pixel_to_3d(ObservationTicket("obs_up", 1.0, pose_up, (v_up,)), 0, u, v)
    assert rg_up.ok and rg_up.source == "lidar_voxel"
    assert abs(rg_up.goal_xyz[0] - target_up[0]) < 0.25
    assert abs(rg_up.goal_xyz[2] - (target_up[2] + 0.42)) < 0.22

    # Robot pitched nose-down (+15 deg) at top of descending stairs; click lower tread #7 (z=-0.7875 -> -0.79 m).
    pose_dn = Pose3D.from_xyz_rpy(1.0, -1.1, 0.0, 0.42, pitch=math.radians(15.0), yaw=math.pi)
    v_dn = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose_dn, mount_offset_body_m=(0.0, 0.0, 0.45)))
    target_dn = np.array([-3.15, 0.0, -0.7875])
    u2, v2 = _project_world_to_uv(v_dn, target_dn)
    rg_dn = rc.project_pixel_to_3d(ObservationTicket("obs_dn", 1.0, pose_dn, (v_dn,)), 0, u2, v2)
    assert rg_dn.ok and rg_dn.source == "lidar_voxel"
    assert abs(rg_dn.goal_xyz[0] - target_dn[0]) < 0.25
    assert abs(rg_dn.goal_xyz[2] - (target_dn[2] + 0.42)) < 0.22


# TC-L1-02: Full 3D SO(3) LiDAR ingest with 19-deg pitch, 10-deg roll, and map_odom_tf jump (D-01).
def test_l1_so3_lidar_frames_and_tf_jump() -> None:
    pilot = PilotModule(support_height_m=0.42, voxel_size_m=0.14)
    # Apply a map<-odom transform translating +10 m in X, +2 m in Z.
    pilot._on_map_odom_tf(
        {"translation": {"x": 10.0, "y": 0.0, "z": 2.0}, "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}
    )
    pitch_rad = math.radians(-19.0)  # nose-up in right-handed +X fwd, +Z up
    roll_rad = math.radians(10.0)
    pilot._on_odometry(
        Odometry(
            pose=Pose(
                position=Vector3(0.0, 0.0, 0.42),
                orientation=_quat_from_rpy_msg(roll_rad, pitch_rad, 0.0),
            ),
            twist=Twist(),
            ts=5.0,
            frame_id="odom",
        )
    )
    pose_map = pilot._pose_buffer.latest()
    assert pose_map is not None
    assert pose_map.x == pytest.approx(10.0, abs=1e-3)
    assert pose_map.z == pytest.approx(2.42, abs=1e-3)

    # Create a vertical marker board in world/map frame at x=15.0, y in [-0.6, 0.6], z in [3.75, 4.35].
    ys = np.linspace(-0.6, 0.6, 15)
    zs = np.linspace(3.75, 4.35, 9)
    yy, zz = np.meshgrid(ys, zs)
    world_patch = np.column_stack([np.full(yy.size, 15.0), yy.ravel(), zz.ravel()])

    # Convert to body frame via true SO(3) inverse and ingest as body-frame PointCloud2.
    R_wb = pose_map.rotation_matrix()
    t_wb = np.array([pose_map.x, pose_map.y, pose_map.z])
    body_pts = (world_patch - t_wb) @ R_wb
    pilot._on_lidar_scan(PointCloud2(points=body_pts.astype(np.float32), ts=5.0, frame_id="base_link"))

    # Raycast from camera at pose_map straight to world_patch center (15.0, 0.0, 4.05).
    intr = CameraIntrinsics.from_hfov(320, 240, 90.0)
    view = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose_map, mount_offset_body_m=(0.0, 0.0, 0.25)))
    u, v = _project_world_to_uv(view, np.array([15.0, 0.0, 4.05]))
    rg = pilot._raycaster.project_pixel_to_3d(ObservationTicket("obs_so3", 5.0, pose_map, (view,)), 0, u, v, standoff_m=0.0)
    assert rg.ok and rg.source == "lidar_voxel"
    err_3d = math.dist(rg.hit_xyz, (15.0, 0.0, 4.05))
    assert err_3d < 0.20, f"expected 3D SO(3) error < 0.20 m, got {err_3d:.3f} m"


    # TC-L1-02b: map_odom_tf invalidation clears TF; odom cloud must NOT be double-transformed (VG-1).
    pilot._on_map_odom_tf({"valid": False})
    assert pilot._t_map_odom is None
    pilot._voxel_map.clear()
    pilot._pose_buffer.clear()
    pilot._on_odometry(
        Odometry(
            pose=Pose(position=Vector3(4.0, 2.0, 0.42), orientation=_quat_from_rpy_msg(0.0, 0.0, math.pi / 2.0)),
            twist=Twist(),
            ts=6.0,
            frame_id="/odom",
        )
    )
    odom_wall = np.column_stack([np.full(9, 4.0), np.full(9, 6.0), np.linspace(0.2, 1.0, 9)]).astype(np.float32)
    pilot._on_lidar_scan(PointCloud2(points=odom_wall, ts=6.0, frame_id="/odom"))
    pose_o = pilot._pose_buffer.latest()
    assert pose_o is not None
    v_o = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose_o, mount_offset_body_m=(0.0, 0.0, 0.25)))
    uo, vo = _project_world_to_uv(v_o, np.array([4.0, 6.0, 0.6]))
    rg_o = pilot._raycaster.project_pixel_to_3d(ObservationTicket("obs_odom", 6.0, pose_o, (v_o,)), 0, uo, vo, standoff_m=0.0)
    assert rg_o.ok and rg_o.source == "lidar_voxel"
    assert math.dist(rg_o.hit_xyz, (4.0, 6.0, 0.6)) < 0.25


# TC-L1-03: Vertical wall standoff, narrow doorway passage, tabletop & tall pylon rejection (VG-2).
def test_l1_wall_doorway_and_tabletop() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    # Flat floor across doorway and room so ray through open portal hits floor cleanly.
    fx, fy = np.meshgrid(np.linspace(0.5, 9.0, 65), np.linspace(-3.0, 4.0, 52))
    floor = np.column_stack([fx.ravel(), fy.ravel(), np.zeros(fx.size)])
    # Overhanging tabletop at x in [2.5, 3.3], y in [-0.7, 0.7], z=0.82 m (hollow underneath).
    tx, ty = np.meshgrid(np.linspace(2.5, 3.3, 10), np.linspace(-0.7, 0.7, 14))
    table = np.column_stack([tx.ravel(), ty.ravel(), np.full(tx.size, 0.82)])
    # Narrow doorway wall at x=4.0 with 1.1 m open portal at y in (1.55, 2.65).
    wy_l, wz_l = np.meshgrid(np.linspace(1.1, 1.55, 6), np.linspace(0.1, 1.4, 14))
    wy_r, wz_r = np.meshgrid(np.linspace(2.65, 3.2, 6), np.linspace(0.1, 1.4, 14))
    jamb_l = np.column_stack([np.full(wy_l.size, 4.0), wy_l.ravel(), wz_l.ravel()])
    jamb_r = np.column_stack([np.full(wy_r.size, 4.0), wy_r.ravel(), wz_r.ravel()])
    # Distant tall pylon at x=6.8, y=-1.6, z=1.75 m (sparse vertical rings, exercises nbr_xy=1 + headroom).
    pylon = np.vstack([
        np.column_stack([np.full(5, 6.8), np.linspace(-1.8, -1.4, 5), np.full(5, z)])
        for z in (0.4, 0.9, 1.4, 1.75)
    ])
    vmap.ingest_world_points(np.vstack([floor, table, jamb_l, jamb_r, pylon]), robot_xyz=(0.0, 0.0, 0.42), stamp_s=1.0)
    rc = LidarPixelRaycaster(vmap, support_height_m=0.42, wall_standoff_m=0.65)

    pose = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42, yaw=0.0)
    intr = CameraIntrinsics.from_hfov(320, 240, 90.0)
    view = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose, mount_offset_body_m=(0.0, 0.0, 0.45)))
    ticket = ObservationTicket("obs_obs", 1.0, pose, (view,))

    # Aim at overhanging tabletop: must apply standoff and keep body.z (NOT treat tabletop as stair tread!).
    u_t, v_t = _project_world_to_uv(view, np.array([2.9, 0.0, 0.82]))
    rg_t = rc.project_pixel_to_3d(ticket, 0, u_t, v_t)
    assert rg_t.ok and rg_t.hit_xyz[0] < 3.6
    assert math.hypot(rg_t.hit_xyz[0], rg_t.hit_xyz[1]) - rg_t.distance_m >= 0.45
    assert rg_t.goal_xyz[2] == pytest.approx(pose.z, abs=0.05)

    # Aim at vertical doorway jamb: must keep wall_standoff_m (~0.65 m) and body.z.
    u_w, v_w = _project_world_to_uv(view, np.array([4.0, 1.35, 0.65]))
    rg_w = rc.project_pixel_to_3d(ticket, 0, u_w, v_w)
    assert rg_w.ok
    assert math.hypot(rg_w.hit_xyz[0], rg_w.hit_xyz[1]) - rg_w.distance_m >= 0.50
    assert rg_w.goal_xyz[2] == pytest.approx(pose.z, abs=0.05)

    # Aim through center of 1.1 m doorway portal (x=4.0, y=2.1) onto floor at (5.8, 3.04, 0.0): passes past x=4.0!
    u_d, v_d = _project_world_to_uv(view, np.array([5.8, 3.04, 0.0]))
    rg_d = rc.project_pixel_to_3d(ticket, 0, u_d, v_d)
    assert rg_d.ok and rg_d.hit_xyz[0] > 5.0
    assert rg_d.goal_xyz[2] == pytest.approx(pose.z, abs=0.10)

    # Aim at tall sparse pylon top (x=6.8, y=-1.6, z=1.75): must NOT elevate goal_z or drop standoff!
    u_p, v_p = _project_world_to_uv(view, np.array([6.8, -1.6, 1.75]))
    rg_p = rc.project_pixel_to_3d(ticket, 0, u_p, v_p)
    assert rg_p.ok
    assert math.hypot(rg_p.hit_xyz[0], rg_p.hit_xyz[1]) - rg_p.distance_m >= 0.50
    assert rg_p.goal_xyz[2] == pytest.approx(pose.z, abs=0.05)

    # Close rear wall (0.20 m behind body, 0.48 m from front-mounted cam) returns wall_too_close.
    close_vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    cy, cz = np.meshgrid(np.linspace(-0.5, 0.5, 9), np.linspace(0.0, 1.5, 12))
    close_vmap.ingest_world_points(
        np.column_stack([np.full(cy.size, 0.20), cy.ravel(), cz.ravel()]),
        robot_xyz=(0.0, 0.0, 0.42),
        stamp_s=1.0,
        min_range_m=0.05,
    )
    close_rc = LidarPixelRaycaster(close_vmap, support_height_m=0.42, min_goal_range_m=0.10, wall_standoff_m=0.65)
    close_view = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose, mount_offset_body_m=(0.0, 0.0, 0.20)))
    rg_close = close_rc.project_pixel_to_3d(ObservationTicket("obs_close", 1.0, pose, (close_view,)), 0, 0.5, 0.5)
    assert rg_close.ok is False and rg_close.reason == "wall_too_close"


# TC-L1-04: Distant LiDAR scan-ring gap bridging at 9.5 m.
def test_l1_distant_ring_gap_bridge() -> None:
    vmap = RollingLidarVoxelMap(voxel_size_m=0.14)
    rings = np.vstack([
        np.column_stack([np.full(15, 9.5), np.linspace(-0.6, 0.6, 15), np.full(15, 0.74)]),
        np.column_stack([np.full(15, 9.5), np.linspace(-0.6, 0.6, 15), np.full(15, 1.02)]),
    ])
    vmap.ingest_world_points(rings, robot_xyz=(0.0, 0.0, 0.43), stamp_s=1.0)
    pose = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.43, yaw=0.0)
    intr = CameraIntrinsics.from_hfov(320, 240, 90.0)
    view = CameraView(0, "front", np.zeros((240, 320, 3), np.uint8), intr, build_camera_extrinsic(pose, mount_offset_body_m=(0.0, 0.0, 0.45)))
    rg = LidarPixelRaycaster(vmap, support_height_m=0.43).project_pixel_to_3d(
        ObservationTicket("obs_ring", 1.0, pose, (view,)), 0, 0.5, 0.5, standoff_m=0.0
    )
    assert rg.ok and rg.source == "lidar_voxel"
    assert abs(rg.hit_xyz[0] - 9.5) < 0.30


# TC-L1-05: Monocular tilted camera vs 360-deg equirectangular 4-view split & invalid view rejection.
def test_l1_mono_tilted_vs_pano_4views() -> None:
    # Monocular camera pitched down -12 deg: center pixel (0.5, 0.5) hits floor ahead via ground_plane.
    pilot = PilotModule(support_height_m=0.42, camera_pitch_rad=-math.radians(12.0))
    pilot._on_odometry(
        Odometry(
            pose=Pose(position=Vector3(0.0, 0.0, 0.42), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
            twist=Twist(),
            ts=1.0,
            frame_id="map",
        )
    )
    pilot._on_color_image(Image(data=np.zeros((240, 320, 3), np.uint8), format=ImageFormat.BGR, ts=1.0))
    ticket = pilot._capture_ticket()
    assert ticket is not None and len(ticket.views) == 1

    # Center ray pitched down 12 deg from z=0.54 m hits ground z=0 at x ~ 0.28 + 0.54 / tan(12 deg) = 2.82 m.
    rg_center = pilot._raycaster.project_pixel_to_3d(ticket, 0, 0.5, 0.5)
    assert rg_center.ok and rg_center.source == "ground_plane"
    assert 2.4 < rg_center.goal_xyz[0] < 3.3

    # Requesting view_idx=1/2/3 on a monocular ticket returns unknown_view_idx cleanly.
    for bad_idx in (1, 2, 3):
        rg_bad = pilot._raycaster.project_pixel_to_3d(ticket, bad_idx, 0.5, 0.7)
        assert rg_bad.ok is False and rg_bad.reason == "unknown_view_idx"

    # 360-deg equirectangular image auto-splits into 4 orthogonal views.
    pano = np.zeros((256, 512, 3), dtype=np.uint8)
    body = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42, yaw=0.0)
    pticket = split_equirectangular_4views(pano, body_pose=body, obs_id="pano", capture_ts=1.0, out_size=(64, 64))
    assert len(pticket.views) == 4
    expected_fwd = [(1, 0, 0), (0, -1, 0), (-1, 0, 0), (0, 1, 0)]
    for vw, fwd in zip(pticket.views, expected_fwd):
        assert np.allclose(vw.T_world_cam[:3, 2], fwd, atol=1e-4)


# TC-L1-06: Stale camera freeze rejected, no-odom rejected, GNSS fix_type=0 preserved (D-03b).
def test_l1_stale_camera_and_clock_skew() -> None:
    pilot = PilotModule(max_image_age_s=0.15, support_height_m=0.42)
    # Without odometry, _capture_ticket must refuse to fabricate a fake (0, 0) pose.
    pilot._on_color_image(Image(data=np.zeros((120, 160, 3), np.uint8), format=ImageFormat.BGR, ts=100.0))
    assert pilot._capture_ticket() is None
    assert pilot._resolve_amap_client() is None

    pilot._on_odometry(
        Odometry(
            pose=Pose(position=Vector3(1.0, 0.0, 0.42), orientation=Quaternion(0.0, 0.0, 0.0, 1.0)),
            twist=Twist(),
            ts=100.0,
            frame_id="map",
        )
    )
    # Outdoor RTK-4 then indoor fix_type=0 (with and without coordinates) must NOT coerce 0 -> 1!
    pilot._on_gnss_fusion_health({"latitude": 31.23, "longitude": 121.47, "fix_type": 4, "accuracy_m": 0.1})
    assert pilot._latest_gnss is not None and pilot._latest_gnss.fix_type == 4
    pilot._on_gnss_fusion_health({"latitude": 31.23, "longitude": 121.47, "fix_type": 0, "accuracy_m": 50.0})
    assert pilot._latest_gnss.fix_type == 0
    assert pilot._resolve_amap_client() is None
    pilot._on_gnss_fusion_health({"latitude": 31.23, "longitude": 121.47, "fix_type": 4, "accuracy_m": 0.1})
    pilot._on_gnss_fusion_health({"fix_type": 0, "accuracy_m": 99.0})
    assert pilot._latest_gnss.fix_type == 0

    # Publish image with 10 s clock skew relative to odom.
    pilot._on_color_image(Image(data=np.zeros((120, 160, 3), np.uint8), format=ImageFormat.BGR, ts=110.0))
    t_fresh = pilot._capture_ticket()
    assert t_fresh is not None
    assert pilot.run_status()["sensors"]["clock_skew_s"] >= 9.9
    assert pilot.run_status()["sensors"]["stale_camera"] is False

    # No LiDAR ingested -> downward ray still falls back cleanly to ground_plane.
    rg = pilot._raycaster.project_pixel_to_3d(t_fresh, 0, 0.5, 0.72)
    assert rg.ok and rg.source == "ground_plane"

    # Simulate frozen camera beyond max_image_age_s -> _capture_ticket returns None.
    pilot._latest_image_rx_mono = time.monotonic() - 1.0
    assert pilot.run_status()["sensors"]["stale_camera"] is True
    assert pilot._capture_ticket() is None


# TC-L1-07: NaN/Inf clouds and invalid pixels never crash and preserve BRAKE_HOLD.
def test_l1_dirty_cloud_keeps_brake() -> None:
    pilot = PilotModule(support_height_m=0.42)
    bad_pts = np.array([[np.nan, 1.0, 0.0], [2.0, np.inf, 0.0], [3.0, 0.0, 0.0]], dtype=np.float32)
    pilot._on_lidar_scan(PointCloud2(points=bad_pts, ts=1.0, frame_id="map"))
    assert len(pilot._voxel_map) == 1

    holds: list[bool] = []
    ex = PilotToolExecutor(
        session_task_id="dirty-1",
        raycaster=pilot._raycaster,
        ports=PilotActionPorts(
            dispatch_goal=lambda **kw: {"ok": True},
            stop_motion=lambda r: {"ok": True},
            hold_motion=lambda r, lock: (holds.append(lock), {"ok": True})[1],
        ),
    )
    pose = Pose3D.from_xyz_rpy(1.0, 0.0, 0.0, 0.42, yaw=0.0)
    intr = CameraIntrinsics.from_hfov(160, 120, 90.0)
    view = CameraView(0, "front", np.zeros((120, 160, 3), np.uint8), intr, build_camera_extrinsic(pose))
    ex.register_ticket(
        ObservationTicket(
            "obs_b",
            1.0,
            pose,
            (view,),
            motion_state=RobotMotionState(posture=RobotPosture.BRAKE_HOLD, motion_phase=MotionPhase.WAITING, brake_locked=True),
        )
    )
    for bad_args in (
        {"obs_id": "obs_b", "view_idx": 0, "u": float("nan"), "v": 0.7},
        {"obs_id": "obs_b", "view_idx": 0, "u": -0.2, "v": 0.7},
        {"obs_id": "obs_b", "view_idx": 0, "u": 1.5, "v": 0.7},
        {"obs_id": "obs_b", "view_idx": 0, "u": 0.5, "v": 0.05},  # sky
    ):
        res = asyncio.run(ex.execute("move_pixel", bad_args))
        assert res.ok is False
        assert ex.motion_state.brake_locked is True
    assert holds == []


# TC-L1-08: reset_for_map_clear wipes pose buffer, voxels, and map_odom_tf cleanly.
def test_l1_reset_for_map_clear_zero_residue() -> None:
    pilot = PilotModule(support_height_m=0.42)
    pilot._on_map_odom_tf({"tx": 1.0, "ty": 2.0, "tz": 0.0, "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0})
    pilot._on_odometry(Odometry(pose=Pose(position=Vector3(1.0, 0.0, 0.42)), twist=Twist(), ts=1.0, frame_id="map"))
    pilot._on_lidar_scan(PointCloud2(points=np.array([[2.0, 0.0, 0.0]], dtype=np.float32), ts=1.0, frame_id="map"))
    assert len(pilot._pose_buffer) == 1
    assert len(pilot._voxel_map) == 1
    assert pilot._t_map_odom is not None

    pilot.reset_for_map_clear("map_clear")
    assert len(pilot._pose_buffer) == 0
    assert len(pilot._voxel_map) == 0
    assert pilot._t_map_odom is None
