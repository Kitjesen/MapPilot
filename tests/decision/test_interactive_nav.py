"""Unit tests for Phase 1+2 InteractionGraph, SQLite v5 persistence, S-curves, 3-way depth, and cues."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from decision.semantic_navigation.agentic_harness import (
    camera_pose_from_robot,
    extract_navigable_trajectories,
)
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from memory.spatial.interaction_graph import InteractionGraph
from memory.storage.temporal_store import TemporalStore


def _pinhole_k(w: int = 320, h: int = 240, fov_deg: float = 60.0) -> np.ndarray:
    f = (0.5 * w) / math.tan(math.radians(fov_deg * 0.5))
    return np.array(
        [[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


# Free detour wins when cheaper than expected push cost; pushing wins when detour exceeds it.
def test_selective_detour_vs_push() -> None:
    graph = InteractionGraph()
    graph.upsert_node("box_1", "box", "movable_clutter", (2.0, 0.0), state="blocked", interaction_cost_m=4.5)
    assert graph.is_interactable(2.0, 0.0) is True
    assert math.isclose(graph.edge_cost_penalty((0.0, 0.0), (4.0, 0.0)), 4.5)

    detour = graph.select_action((0.0, 0.0), (4.0, 0.0), free_path_m=5.6, interact_path_m=4.0)
    assert detour is not None and detour.kind == "DETOUR_FREE"

    push = graph.select_action((0.0, 0.0), (4.0, 0.0), free_path_m=15.0, interact_path_m=4.0)
    assert push is not None and push.kind == "PUSH_CLUTTER" and push.node_id == "box_1"

    # Fixed-cost baseline mode still obeys interaction_cost_m threshold directly.
    fixed_push = graph.select_action(
        (0.0, 0.0), (4.0, 0.0), free_path_m=9.0, interact_path_m=4.0, use_expected_cost=False
    )
    assert fixed_push is not None and fixed_push.kind == "PUSH_CLUTTER"

    graph.upsert_node("door_1", "door", "channel", (2.0, 3.0), state="ajar")
    unlock = graph.select_action((0.0, 3.0), (4.0, 3.0), free_path_m=None)
    assert unlock is not None and unlock.kind == "UNLOCK_ROUTE" and unlock.node_id == "door_1"


# Real contact stall marks node immovable + taboo; missing contact stays uncertain.
def test_push_stall_marks_immovable() -> None:
    mem = OnlineSceneMemory()
    mem.interactions.upsert_node("bar_1", "box", "movable_clutter", (1.5, 0.0), state="uncertain")

    # Timeout without physical contact must NOT mark immovable.
    no_hit = mem.record_interaction_outcome("bar_1", displaced_m=0.0, stalled=True, contact_confirmed=False, ts=5.0)
    assert no_hit is not None and no_hit.state == "uncertain"
    assert len(mem.metacognition.active_taboo_zones(now_ts=5.0)) == 0

    node = mem.record_interaction_outcome("bar_1", displaced_m=0.01, stalled=True, contact_confirmed=True, body_disp_m=0.01, ts=10.0)
    assert node is not None and node.state == "immovable" and math.isclose(node.p_success, 0.05)
    assert mem.interactions.is_interactable(1.5, 0.0) is False
    assert math.isinf(mem.interactions.edge_cost_penalty((0.0, 0.0), (3.0, 0.0)))
    assert len(mem.metacognition.active_taboo_zones(now_ts=10.0)) == 1


# Plain visual upserts do not overwrite fresh contact evidence; success resets consecutive failures.
def test_contact_protect_and_decay() -> None:
    graph = InteractionGraph()
    graph.upsert_node("bar_1", "box", "movable_clutter", (1.5, 0.0), state="uncertain", ts=10.0)
    graph.record_push_outcome("bar_1", displaced_m=0.0, stalled=True, contact_confirmed=True, body_disp_m=0.0, ts=10.0)
    node = graph.upsert_node("bar_1", "box", "movable_clutter", (1.55, 0.0), state="blocked", ts=20.0, source="visual")
    assert node.state == "immovable" and node.updated_ts == 10.0 and node.position_xy == (1.5, 0.0)
    assert node.consecutive_failures == 1

    # Unconfirmed contact must not bump attempts and must clear portal verification.
    node.portal_verified = True
    graph.record_push_outcome("bar_1", contact_confirmed=False, ts=25.0)
    assert node.attempts == 1 and node.portal_verified is False

    # Freshness decay lowers confidence after >2 half-lives (immovable half-life = 86400 s).
    assert graph.effective_state(node, now_ts=10.0 + 200000.0) == "uncertain"
    after_push = graph.record_push_outcome("bar_1", displaced_m=0.25, contact_confirmed=True, ts=200010.0)
    assert after_push is not None and after_push.consecutive_failures == 0 and after_push.portal_verified is False


# Depth probes behind an opened doorway verify clear passage and revoke if re-closed.
def test_portal_depth_verify_opens() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=0.0)
    graph = InteractionGraph()
    graph.upsert_node("door_1", "door", "channel", (2.0, 0.0), state="ajar")
    graph.record_push_outcome("door_1", opened_deg=60.0, contact_confirmed=True, ts=0.5)
    # Motion alone keeps small verification residual (0.8 m) until depth confirms opening.
    assert math.isclose(graph.edge_cost_penalty((0.0, 0.0), (4.0, 0.0)), 0.8)

    blocked_depth = np.full((h, w), 1.65, dtype=np.float32)
    res_closed = graph.verify_portal_clear("door_1", blocked_depth, k, cam_t, robot_z=0.35, ts=1.0)
    assert res_closed["verified"] is False and res_closed["reason"] == "obstructed"
    assert graph.get_node("door_1").portal_verified is False

    open_depth = np.full((h, w), 4.0, dtype=np.float32)
    res_open = graph.verify_portal_clear("door_1", open_depth, k, cam_t, robot_z=0.35, ts=2.0)
    assert res_open["verified"] is True and res_open["state"] == "open"
    assert graph.edge_cost_penalty((0.0, 0.0), (4.0, 0.0)) == 0.0

    # Re-closing the door must revoke portal_verified and restore obstruction state.
    res_reclose = graph.verify_portal_clear("door_1", blocked_depth, k, cam_t, robot_z=0.35, ts=3.0)
    assert res_reclose["verified"] is False and res_reclose["revoked"] is True
    assert graph.get_node("door_1").portal_verified is False and graph.get_node("door_1").state == "closed"


# SQLite v5 persists affordance nodes across restart and isolates (map_id, epoch) cleanly.
def test_sqlite_v5_persist_isolation(tmp_path: Path) -> None:
    db_file = tmp_path / "aff_v5.db"
    store = TemporalStore(str(db_file))
    with store._get_conn() as conn:
        ver = int(conn.execute("PRAGMA user_version").fetchone()[0])
    assert ver >= 5

    class _FakeHistory:
        def __init__(self, st: TemporalStore) -> None:
            self.store = st

        def save_affordance_node(self, map_id: str, epoch: int, node: dict) -> None:
            self.store.save_affordance_node(map_id, epoch, node)

    hist = _FakeHistory(store)
    mem1 = OnlineSceneMemory()
    mem1.use_history(hist, "s1")
    mem1.bind_context(("boot1", "office_a", 1))
    mem1.upsert_affordance("bar_1", "box", "movable_clutter", (2.0, 0.0), state="uncertain", ts=100.0)
    mem1.record_interaction_outcome("bar_1", displaced_m=0.0, stalled=True, contact_confirmed=True, body_disp_m=0.0, ts=105.0)
    store.close()

    # Restart on same (map_id, epoch) restores immovable state, original ts, and taboo zone.
    store2 = TemporalStore(str(db_file))
    mem2 = OnlineSceneMemory()
    mem2.use_history(_FakeHistory(store2), "s2")
    mem2.bind_context(("boot2", "office_a", 1))
    restored = mem2.interactions.get_node("bar_1")
    assert restored is not None and restored.state == "immovable" and restored.updated_ts == 105.0
    assert len(mem2.metacognition.active_taboo_zones(now_ts=106.0)) == 1
    assert "bar_1(movable_clutter:immovable)" in mem2.interactions.summary_text(now_ts=106.0)

    # Different epoch does NOT inherit old immovable node.
    mem3 = OnlineSceneMemory()
    mem3.use_history(_FakeHistory(store2), "s3")
    mem3.bind_context(("boot3", "office_a", 2))
    assert mem3.interactions.get_node("bar_1") is None

    # Same epoch but different map_id does NOT inherit old immovable node.
    mem_diff_map = OnlineSceneMemory()
    mem_diff_map.use_history(_FakeHistory(store2), "s3b")
    mem_diff_map.bind_context(("boot3b", "office_b", 1))
    assert mem_diff_map.interactions.get_node("bar_1") is None

    # Calling bind_context BEFORE use_history still restores persisted affordance nodes.
    mem_rev = OnlineSceneMemory()
    mem_rev.bind_context(("boot4", "office_a", 1))
    mem_rev.use_history(_FakeHistory(store2), "s4")
    assert mem_rev.interactions.get_node("bar_1") is not None
    # Taboo stays active beyond old 180 s default TTL (aligned with 86400 s half-life).
    assert len(mem_rev.metacognition.active_taboo_zones(now_ts=105.0 + 3600.0)) == 1
    assert len(mem_rev.metacognition.active_taboo_zones(now_ts=105.0 + 90000.0)) == 0
    store2.close()


# High unknown/occluded ratio gates executable=False and separates out_of_fov from occluded.
def test_unknown_gates_executable() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=-0.12)
    blind_depth = np.full((h, w), np.nan, dtype=np.float32)
    cands = extract_navigable_trajectories(
        blind_depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        curvatures=(0.0,),
    )
    assert len(cands) == 1
    assert cands[0]["occluded_ratio"] >= 0.65
    assert cands[0]["executable"] is False
    assert cands[0]["clearance_m"] is None


# Exhausted exposed surfaces select highest-affinity closed container and emit human-assisted Chinese cue.
def test_container_reveal_and_cue() -> None:
    graph = InteractionGraph()
    graph.upsert_node("drawer_1", "drawer", "container", (2.0, 0.0), state="checked_empty")
    graph.upsert_node("cabinet_1", "cabinet", "container", (2.5, 0.5), state="closed")
    act = graph.select_action((0.0, 0.0), (2.5, 0.5), target_label="red mug", exposed_exhausted=True)
    assert act is not None and act.kind == "REVEAL_CONTAINER"
    assert act.node_id == "cabinet_1" and act.requires_human is True

    router = NarrationRouter()
    cue = router.on_trajectory_cue(act.to_dict(), (0.0, 0.0), 1.0)
    assert cue is not None and "储物柜" in cue.text
    abort_cue = router.on_trajectory_cue({"state": "immovable", "node_id": "bar_1"}, (2.0, 0.0), 25.0)
    assert abort_cue is not None and "无法推动" in abort_cue.text
    plain_cue = router.on_trajectory_cue({"shape": "arc", "mode": "free"}, (4.0, 0.0), 50.0)
    assert plain_cue is None


# S-curves, 3D external paths, separate push goal, and 3-way occluded depth evidence work together.
def test_scurve_and_external_paths() -> None:
    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=-0.12)
    depth = np.full((h, w), 6.0, dtype=np.float32)
    # Place foreground chair pillar at ~1.0 m ahead of camera center (self-shadows rear diagonal).
    depth[85:220, 145:175] = 0.85
    occ = np.zeros((30, 30), dtype=np.int8)
    occ[13:17, 13:15] = 100

    ext_path = [(0.0, 0.0, 0.05), (1.0, 0.85, 0.12), (2.2, 0.80, 0.18), (3.0, 0.15, 0.22)]
    cands = extract_navigable_trajectories(
        depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        curvatures=(0.0,),
        s_curves=((0.55, -0.55),),
        external_paths=[ext_path],
        occ_grid=occ,
        occ_origin_xy=(-1.0, -3.0),
        occ_res_m=0.20,
        interactable_fn=lambda x, y: 1.0 <= x <= 2.0 and abs(y) <= 0.5,
    )
    straight = next(c for c in cands if c["shape"] == "arc")
    scurve = next(c for c in cands if c["shape"] == "s_curve")
    ext = next(c for c in cands if c["shape"] == "external")
    assert straight["blocked_by_obstacle"] is True and straight["interactable"] is True
    # Safe goal_xy stays in front of the obstacle; interact_goal_xy holds the push target separately.
    assert straight["goal_xy"][0] < 1.2
    assert straight["interact_goal_xy"] is not None and straight["interact_goal_xy"][0] > straight["goal_xy"][0]
    assert scurve["blocked_by_obstacle"] is False and scurve["turn_cost"] > 0.0
    assert ext["blocked_by_obstacle"] is False
    # External 3D z heights are preserved.
    assert max(pt[2] for pt in ext["polyline_xyz"]) > 0.10


# Persisted immovable rows always restore p_success=0.05; out_of_fov closes contiguous free prefix.
def test_immov_restore_and_oof_prefix() -> None:
    from memory.spatial.interaction_graph import AffordanceNode

    node = AffordanceNode.from_dict(
        {"node_id": "x1", "kind": "movable_clutter", "state": "immovable", "p_success": 0.92}
    )
    assert math.isclose(node.p_success, 0.05)

    h, w = 240, 320
    k = _pinhole_k(w, h)
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0), cam_offset=(0.30, 0.0, 0.45), pitch_rad=-0.10)
    depth = np.full((h, w), 6.0, dtype=np.float32)
    # Path sweeps far left out of FOV then returns to center at distance > 2 m.
    oof_path = [(0.0, 0.0), (0.6, 0.0), (1.0, 1.4), (1.8, 1.4), (2.4, 0.0)]
    cands = extract_navigable_trajectories(
        depth, k, cam_t, robot_xy=(0.0, 0.0), robot_yaw=0.0, curvatures=(), external_paths=[oof_path]
    )
    assert len(cands) == 1
    assert cands[0]["out_of_fov_ratio"] > 0.0
    assert cands[0]["verified_free_m"] < 1.2

    # Distant occluded interactable obstacle fails executable approach gate.
    occ_depth = np.full((h, w), np.nan, dtype=np.float32)
    occ = np.zeros((30, 30), dtype=np.int8)
    occ[14:16, 11:13] = 100
    c_occ = extract_navigable_trajectories(
        occ_depth,
        k,
        cam_t,
        robot_xy=(0.0, 0.0),
        robot_yaw=0.0,
        curvatures=(0.0,),
        occ_grid=occ,
        occ_origin_xy=(0.0, -3.0),
        occ_res_m=0.20,
        interactable_fn=lambda x, y: 1.8 <= x <= 2.6 and abs(y) <= 0.6,
    )
    assert len(c_occ) == 1
    assert c_occ[0]["interactable"] is True
    assert c_occ[0]["executable"] is False
