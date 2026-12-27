"""Unit tests for the unified zero-prior interactive navigation stack."""

from __future__ import annotations

import math

import numpy as np

from decision.semantic_navigation.active_viewpoints import MemorySiteHint, propose_inspection_views
from decision.semantic_navigation.interactive_perception import (
    CELL_FREE,
    CELL_OCCUPIED,
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
    detect_corridor_blockers,
    detect_shell_doorways,
    synthesize_push_plan,
)
from decision.semantic_navigation.proprio_impedance import (
    BetaResistanceBelief,
    ProprioImpedanceEstimator,
    expected_push_cost,
)


def _open_shell_with_doorway() -> np.ndarray:
    grid = np.zeros((80, 80), dtype=bool)
    # Horizontal wall at y=40 (world y=6.0 m with origin=-2.0, res=0.20) with 1.4 m gap at x=36..43.
    grid[40, 10:36] = True
    grid[40, 43:70] = True
    return grid


def test_doorway_and_pca_hinge_synthesis() -> None:
    shell = _open_shell_with_doorway()
    dws = detect_shell_doorways(shell, origin=-2.0, res=0.20)
    assert len(dws) == 1
    assert 1.1 <= dws[0].width_m <= 1.7

    omap = OnlineInteractiveMap(shell, origin=-2.0, res=0.20)
    # Render synthetic depth of an ajar door leaf hinged near left jamb (x=5.2, y=6.1).
    h, w = 180, 320
    depth = np.full((h, w), 8.0, dtype=np.float32)
    fx = fy = 160.0
    cx, cy = w * 0.5, h * 0.5
    k_mat = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]])
    # Camera at (5.9, 4.0, 0.55) looking +Y.
    cam_t = np.array(
        [
            [1.0, 0.0, 0.0, 5.9],
            [0.0, 0.0, 1.0, 4.0],
            [0.0, -1.0, 0.0, 0.55],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )
    depth[30:130, 105:210] = 2.15
    blockers = detect_corridor_blockers(depth, k_mat, cam_t, omap, stride=4)
    assert len(blockers) >= 1
    door_b = max(blockers, key=lambda b: b.point_count)
    assert door_b.doorway_id == 0
    plan = synthesize_push_plan(door_b, (5.9, 4.0), (5.9, 9.0), omap)
    assert plan.is_door and plan.hinge_xy is not None
    # Contact point must lie closer to the free edge than to the estimated hinge.
    d_hinge = math.hypot(plan.contact_xy[0] - plan.hinge_xy[0], plan.contact_xy[1] - plan.hinge_xy[1])
    assert d_hinge > 0.25


def test_proprio_impedance_separates_light_vs_locked() -> None:
    est = ProprioImpedanceEstimator()
    for _ in range(20):
        est.observe_free_walk([5.0] * 4, [23.0] * 12, 0.45, 1.0)
    assert est._calibrated

    # Light box: smooth forward speed, low excess torque -> no abort.
    est.reset_probe((0.0, 0.0))
    for i in range(15):
        snap = est.step(
            xy=(0.01 * i, 0.0), z=0.47, v_fwd=0.42, v_cmd=0.45, tilt_deg=2.0,
            wheel_vel=[4.8] * 4, tau_wheel=[6.5] * 4, tau_leg=[26.0] * 12, active_probe=True,
        )
        assert not snap.abort

    # Locked door / heavy crate: high torque + low speed -> rapid impedance_high abort (< 0.25 s!).
    est.reset_probe((0.0, 0.0))
    aborted_at = None
    for i in range(15):
        snap = est.step(
            xy=(0.0, 0.0), z=0.47, v_fwd=0.02, v_cmd=0.45, tilt_deg=4.0,
            wheel_vel=[6.0] * 4, tau_wheel=[25.0] * 4, tau_leg=[72.0] * 12, active_probe=True,
        )
        if snap.abort:
            aborted_at = i
            assert snap.reason == "impedance_high"
            break
    assert aborted_at is not None and aborted_at <= 10


def test_beta_belief_decay_and_resistance_cost() -> None:
    b = BetaResistanceBelief()
    p0 = b.p_movable(0.0)
    b.update(succeeded=False, peak_resistance=68.0, now_ts=10.0)
    assert b.is_immovable and b.p_movable(10.0) < p0
    go_push, jp, jd = expected_push_cost(b, 10.0, 18.0, 12.0)
    assert not go_push and jp > jd
    # Freshness persists across short time (24 h half-life for immovable).
    assert b.p_movable(300.0) < 0.35

    idx = SpatialAffordanceIndex()
    e1 = idx.lookup_or_create((5.0, 6.0), is_door=True, now_ts=0.0)
    idx.record_outcome(e1, succeeded=False, peak_resistance=70.0, now_ts=5.0)
    e2 = idx.lookup_or_create((5.25, 6.10), is_door=True, now_ts=20.0)
    assert e2.node_id == e1.node_id and e2.belief.is_immovable


def test_active_nbv_escapes_occluded_angle() -> None:
    grid = np.full((60, 60), CELL_FREE, dtype=np.uint8)
    grid[0, :] = CELL_OCCUPIED
    hint = MemorySiteHint(
        site="shadow", label="chair_shadow", position=(6.0, 6.0, 0.0),
        state="partial", age_s=0.0, blocked_observer_poses=((6.0, 3.8),),
    )
    views = propose_inspection_views(grid, origin=0.0, res=0.20, site_hint=hint, robot_xy=(6.0, 3.8), radii=(1.0, 1.5), n_angles=16)
    assert views and views[0].occlusion_escape > 0.5


def test_stale_immovable_revoked_by_depth() -> None:
    from decision.semantic_navigation.unified_controller import UnifiedConfig, UnifiedInteractiveController

    shell = _open_shell_with_doorway()
    omap = OnlineInteractiveMap(shell, origin=-2.0, res=0.20)
    aff = SpatialAffordanceIndex()
    e = aff.lookup_or_create((5.9, 6.0), is_door=True, now_ts=0.0)
    aff.record_outcome(e, succeeded=False, peak_resistance=72.0, now_ts=1.0)
    assert e.belief.is_immovable

    ctrl = UnifiedInteractiveController(omap, aff, UnifiedConfig(use_persist_mem=True))
    ctrl.reset_episode(clear_persistent=False)
    # Must NOT blindly stamp taboo before observing live depth.
    assert not omap.taboo_masks

    # Present open corridor depth (10.0 m everywhere) looking north at (5.9, 6.0).
    k_mat = np.array([[160.0, 0.0, 160.0], [0.0, 160.0, 90.0], [0.0, 0.0, 1.0]])
    cam_t = np.array([[1.0, 0.0, 0.0, 5.9], [0.0, 0.0, 1.0, 4.0], [0.0, -1.0, 0.0, 0.55], [0.0, 0.0, 0.0, 1.0]])
    open_d = np.full((180, 320), 10.0, dtype=np.float32)
    ctrl.step(
        rx=5.9, ry=4.0, rz=0.47, yaw=math.pi * 0.5, v_fwd=0.0, tilt_deg=0.0,
        wheel_vel=[0.0] * 4, tau_wheel=[0.0] * 4, tau_leg=[0.0] * 12,
        goal_xy=(5.9, 9.0), depth=open_d, rgb=None, k_mat=k_mat, cam_t=cam_t, now_ts=5.0,
    )
    assert not e.belief.is_immovable
    assert ctrl.tel.portal_cleared >= 1

