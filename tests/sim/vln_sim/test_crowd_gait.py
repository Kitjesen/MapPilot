"""Tests for Wave 1 Slice 3: ORCA crowd generator and Thunder V4 gait jitter bank."""

from __future__ import annotations

import math

import numpy as np
import pytest
from sim.tools.vln_sim.contracts import GaitBin, GaitJitterBank
from sim.tools.vln_sim.crowd import (
    DEFAULT_ACTOR_RADIUS,
    generate_crowd_schedule,
    load_crowd_schedule,
    save_crowd_schedule,
)
from sim.tools.vln_sim.gait import (
    ANALYTIC_ROBOT_ID,
    THUNDER_ROBOT_ID,
    apply_gait_jitter,
    build_synthetic_quadruped_bank,
    extract_thunder_gait_bank,
    load_gait_bank_npz,
    save_gait_bank_npz,
    thunder_assets_available,
)


def _aabb_point_dist(x: float, y: float, obs: tuple[float, float, float, float]) -> float:
    cx = min(max(x, obs[0]), obs[2])
    cy = min(max(y, obs[1]), obs[3])
    return math.hypot(x - cx, y - cy)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# 10 actors over 30 s around static AABB obstacles: separation, clearance, smooth yaw.
def test_crowd_separation_and_obstacles():
    bounds = (-8.0, 8.0, -6.0, 6.0)
    obstacles = (
        (-2.5, -1.0, -0.5, 1.0),
        (1.5, -2.5, 3.5, -0.5),
        (0.0, 2.0, 2.5, 3.5),
    )
    r = DEFAULT_ACTOR_RADIUS
    sched = generate_crowd_schedule(
        seed=42,
        num_actors=10,
        duration_s=30.0,
        dt_s=0.1,
        bounds_xy=bounds,
        obstacles_xy=obstacles,
        floor_z_m=0.15,
    )

    assert len(sched.actors) == 10
    assert sched.num_steps == 300
    arr = np.array([a.poses_xyzyaw for a in sched.actors], dtype=np.float64)
    assert arr.shape == (10, 300, 4)
    assert np.isfinite(arr).all()
    assert np.allclose(arr[:, :, 2], 0.15)

    # Stay inside arena walls with actor_radius margin.
    assert arr[:, :, 0].min() >= bounds[0] + r - 1e-3
    assert arr[:, :, 0].max() <= bounds[1] - r + 1e-3
    assert arr[:, :, 1].min() >= bounds[2] + r - 1e-3
    assert arr[:, :, 1].max() <= bounds[3] - r + 1e-3

    # Strict actor-actor separation across all steps and pairs.
    min_pair = float("inf")
    for step in range(sched.num_steps):
        xy = arr[:, step, :2]
        diff = xy[:, None, :] - xy[None, :, :]
        dists = np.hypot(diff[:, :, 0], diff[:, :, 1])
        np.fill_diagonal(dists, np.inf)
        min_pair = min(min_pair, float(dists.min()))
    assert min_pair >= 2.0 * r - 1e-2

    # Strict static obstacle clearance across all steps and actors.
    min_obs = float("inf")
    for a_idx in range(10):
        for step in range(sched.num_steps):
            x, y = float(arr[a_idx, step, 0]), float(arr[a_idx, step, 1])
            for obs in obstacles:
                min_obs = min(min_obs, _aabb_point_dist(x, y, obs))
    assert min_obs >= r - 1e-3

    # Smooth velocity-aligned yaw (no instant 180-deg flip).
    max_dyaw = 0.0
    for a_idx in range(10):
        yaws = arr[a_idx, :, 3]
        for step in range(sched.num_steps - 1):
            max_dyaw = max(max_dyaw, abs(_wrap_angle(float(yaws[step + 1] - yaws[step]))))
    assert max_dyaw <= 0.35

    # Actors actively patrol rather than staying frozen.
    path_lengths = np.sum(np.hypot(np.diff(arr[:, :, 0], axis=1), np.diff(arr[:, :, 1], axis=1)), axis=1)
    assert float(np.mean(path_lengths)) > 10.0


# Deterministic reproducibility, JSON round-trip, and input validation.
def test_crowd_determinism_and_io(tmp_path):
    bounds = (-6.0, 6.0, -5.0, 5.0)
    obstacles = ((-1.0, -1.0, 1.0, 1.0),)
    s1 = generate_crowd_schedule(seed=7, num_actors=5, duration_s=5.0, bounds_xy=bounds, obstacles_xy=obstacles)
    s2 = generate_crowd_schedule(seed=7, num_actors=5, duration_s=5.0, bounds_xy=bounds, obstacles_xy=obstacles)
    s3 = generate_crowd_schedule(seed=8, num_actors=5, duration_s=5.0, bounds_xy=bounds, obstacles_xy=obstacles)
    assert s1 == s2
    assert s1 != s3

    saved = save_crowd_schedule(s1, tmp_path / "crowd.json")
    assert load_crowd_schedule(saved) == s1

    empty = generate_crowd_schedule(seed=1, num_actors=0, duration_s=2.0, bounds_xy=bounds)
    assert empty.actors == ()
    assert empty.num_steps == 20

    with pytest.raises(ValueError):
        generate_crowd_schedule(seed=1, num_actors=2, bounds_xy=(2.0, 1.0, 0.0, 5.0))
    with pytest.raises(ValueError):
        generate_crowd_schedule(seed=1, num_actors=2, bounds_xy=bounds, obstacles_xy=((2.0, 0.0, 1.0, 1.0),))


# Analytical fallback bank labeling, calibration ranges, and strict missing-asset gate.
def test_synthetic_gait_bank(tmp_path):
    bank = build_synthetic_quadruped_bank(duration_per_bin_s=4.0)
    assert bank.robot_id == ANALYTIC_ROBOT_ID
    assert bank.dt_s == pytest.approx(0.02)
    assert len(bank.bins) == 5

    by_name = {b.name: np.asarray(b.residuals_6dof, dtype=np.float64) for b in bank.bins}
    for arr in by_name.values():
        assert arr.shape == (200, 6)
        assert np.isfinite(arr).all()
        assert np.max(np.abs(np.mean(arr, axis=0))) < 1e-12

    # Calibrated quadruped trot bounce (~1.5-3 cm) and roll/pitch (~1.5-4 deg).
    walk_dz = float(np.max(np.abs(by_name["fast_walk"][:, 2])))
    walk_roll_deg = float(np.rad2deg(np.max(np.abs(by_name["fast_walk"][:, 3]))))
    walk_pitch_deg = float(np.rad2deg(np.max(np.abs(by_name["fast_walk"][:, 4]))))
    idle_dz = float(np.max(np.abs(by_name["idle"][:, 2])))
    assert 0.014 <= walk_dz <= 0.032
    assert 1.5 <= walk_roll_deg <= 4.5
    assert 1.5 <= walk_pitch_deg <= 4.5
    assert idle_dz < walk_dz * 0.25

    missing_xml = tmp_path / "does_not_exist.xml"
    with pytest.raises(FileNotFoundError):
        extract_thunder_gait_bank(robot_xml=missing_xml, allow_fallback=False)
    with pytest.warns(RuntimeWarning):
        fb = extract_thunder_gait_bank(robot_xml=missing_xml, duration_per_bin_s=1.0, allow_fallback=True)
    assert fb.robot_id == ANALYTIC_ROBOT_ID


# Real headless Thunder V4 policy extraction across all 5 bins + .npz export.
def test_real_thunder_gait_extract(tmp_path):
    if not thunder_assets_available():
        pytest.skip("Thunder V4 MJCF or ONNX CTS policy not available in workspace")

    out_npz = tmp_path / "thunder_gait_bank.npz"
    bank = extract_thunder_gait_bank(out_path=out_npz, duration_per_bin_s=2.0)

    assert bank.robot_id == THUNDER_ROBOT_ID
    assert bank.dt_s == pytest.approx(0.02)
    assert [b.name for b in bank.bins] == ["idle", "slow_walk", "fast_walk", "turn_left", "turn_right"]

    rms_by_bin: dict[str, float] = {}
    for gbin in bank.bins:
        arr = np.asarray(gbin.residuals_6dof, dtype=np.float64)
        assert arr.shape == (100, 6)
        assert np.isfinite(arr).all()
        assert np.max(np.abs(np.mean(arr, axis=0))) < 1e-6
        assert float(np.max(np.abs(arr[:, 2]))) < 0.08
        assert float(np.max(np.abs(arr[:, 3:5]))) < 0.25
        rms_by_bin[gbin.name] = float(np.sqrt(np.mean(arr ** 2)))

    assert max(rms_by_bin["slow_walk"], rms_by_bin["turn_left"], rms_by_bin["turn_right"]) > rms_by_bin["idle"]
    assert out_npz.is_file()
    assert load_gait_bank_npz(out_npz) == bank


# Compact .npz + JSON metadata exact round-trip.
def test_gait_npz_roundtrip(tmp_path):
    bank = build_synthetic_quadruped_bank(duration_per_bin_s=2.0)
    path = save_gait_bank_npz(bank, tmp_path / "bank.npz")
    assert path.is_file() and path.stat().st_size > 0
    loaded = load_gait_bank_npz(path)
    assert loaded == bank


# Exact SE(3) composition, lever-arm coupling, and amplitude bounds in apply_gait_jitter.
def test_apply_gait_jitter_se3():
    zero_bin = GaitBin("zero", 0.0, 0.0, 0.02, ((0.0, 0.0, 0.0, 0.0, 0.0, 0.0),))
    zero_bank = GaitJitterBank("test_zero", 0.02, (zero_bin,))
    nominal = np.array(
        [
            [1.0, 2.0, 0.1, 0.0],
            [1.0, 2.0, 0.1, math.pi / 2.0],
            [1.0, 2.0, 0.1, math.pi],
        ],
        dtype=np.float64,
    )
    mount = (0.32, 0.0, 0.48)
    cam, _ = apply_gait_jitter(
        nominal,
        bank=zero_bank,
        dt_s=0.1,
        mount_xyz=mount,
        mount_pitch_deg=-6.0,
        mount_pitch_perturb_deg=0.0,
        seed=0,
    )
    assert cam.shape == (3, 6)
    expected_xy = np.array([[1.32, 2.0], [1.0, 2.32], [0.68, 2.0]])
    assert np.allclose(cam[:, :2], expected_xy, atol=1e-12)
    assert np.allclose(cam[:, 2], 0.58, atol=1e-12)
    assert np.allclose(cam[:, 3], 0.0, atol=1e-12)
    assert np.allclose(cam[:, 4], math.radians(-6.0), atol=1e-12)
    for idx, exp_yaw in enumerate((0.0, math.pi / 2.0, math.pi)):
        assert abs(_wrap_angle(float(cam[idx, 5]) - exp_yaw)) < 1e-12

    # Non-zero body pitch must rotate mount_xyz via SE(3) lever arm.
    pitch_rad = 0.1
    pitch_bin = GaitBin("pitch", 0.0, 0.0, 0.02, ((0.0, 0.0, 0.0, 0.0, pitch_rad, 0.0),))
    pitch_bank = GaitJitterBank("test_pitch", 0.02, (pitch_bin,))
    cam_p, _ = apply_gait_jitter(
        np.array([[0.0, 0.0, 0.0, 0.0]]),
        bank=pitch_bank,
        mount_xyz=mount,
        mount_pitch_deg=-6.0,
        mount_pitch_perturb_deg=0.0,
        seed=0,
    )
    exp_x = mount[0] * math.cos(pitch_rad) + mount[2] * math.sin(pitch_rad)
    exp_z = -mount[0] * math.sin(pitch_rad) + mount[2] * math.cos(pitch_rad)
    assert cam_p[0, 0] == pytest.approx(exp_x, abs=1e-12)
    assert cam_p[0, 2] == pytest.approx(exp_z, abs=1e-12)
    assert cam_p[0, 4] == pytest.approx(pitch_rad + math.radians(-6.0), abs=1e-12)

    # Full curved trajectory overlay with 5-bin bank.
    bank = build_synthetic_quadruped_bank(duration_per_bin_s=4.0)
    t = np.arange(60, dtype=np.float64) * 0.1
    yaw_traj = 0.4 * np.sin(0.5 * t)
    x_traj = np.cumsum(0.6 * np.cos(yaw_traj) * 0.1)
    y_traj = np.cumsum(0.6 * np.sin(yaw_traj) * 0.1)
    traj = np.column_stack((x_traj, y_traj, np.zeros_like(t), yaw_traj))

    cam1, wz1 = apply_gait_jitter(traj, bank=bank, dt_s=0.1, seed=11)
    cam2, wz2 = apply_gait_jitter(traj, bank=bank, dt_s=0.1, seed=11)
    cam3, _ = apply_gait_jitter(traj, bank=bank, dt_s=0.1, seed=12)
    assert cam1.shape == (60, 6) and wz1.shape == (60,)
    assert np.isfinite(cam1).all() and np.isfinite(wz1).all()
    assert np.array_equal(cam1, cam2) and np.array_equal(wz1, wz2)
    assert not np.allclose(cam1, cam3)

    # Pitch stays within mount (-6 +- 3 deg) plus bounded gait jitter (< 6 deg).
    pitch_deg = np.rad2deg(cam1[:, 4])
    assert float(np.min(pitch_deg)) > -15.0 and float(np.max(pitch_deg)) < 3.0
    assert float(np.max(np.abs(cam1[:, 2] - 0.48))) < 0.08
    assert float(np.max(np.abs(wz1 - np.gradient(yaw_traj, 0.1)))) < 1e-12
