"""Unit and contract tests for GuideController + SceneMemory + go_waypoints + office_floor_3000m2."""

from __future__ import annotations

import asyncio
import json
import math
import sqlite3
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np

from decision.modules.agent_planner import AgentPlannerModule
from decision.semantic_navigation.evidence_store import FrameObject
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.place_forest import SemanticPlaceForest
from memory.storage.temporal_store import TemporalStore
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3

OFFICE_META = (
    Path(__file__).resolve().parents[2]
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
    / "layout_metadata.json"
)


class _FakeWaypointsClient:
    """Duck-typed double matching LingTuClient.navigation multi-point methods."""

    def __init__(self, *, states: list[dict[str, Any]] | None = None) -> None:
        self.calls: list[tuple[str, dict[str, Any]]] = []
        self._states = list(states or [])
        self._poll_idx = 0

    def preview_route(self, waypoints: Any, **kw: Any) -> dict[str, Any]:
        self.calls.append(("preview_route", {"waypoints": list(waypoints), **kw}))
        return {"feasible": True, "total_distance_m": 18.4, "legs": []}

    def go_waypoints(self, waypoints: Any, **kw: Any) -> Any:
        self.calls.append(("go_waypoints", {"waypoints": list(waypoints), **kw}))
        return SimpleNamespace(
            accepted=True,
            task_id="wp-task-1",
            request_id="req-1",
            reason="accepted",
            raw={"accepted": True, "task_id": "wp-task-1"},
        )

    def append_waypoints(self, waypoints: Any, **kw: Any) -> Any:
        self.calls.append(("append_waypoints", {"waypoints": list(waypoints), **kw}))
        return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="req-app", reason="appended", raw={})

    def skip_waypoint(self, reason: str = "client_skip", **kw: Any) -> Any:
        self.calls.append(("skip_waypoint", {"reason": reason, **kw}))
        return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="req-skip", reason=reason, raw={})

    def pause_waypoints(self, reason: str = "client_pause", **kw: Any) -> Any:
        self.calls.append(("pause_waypoints", {"reason": reason, **kw}))
        return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="req-pause", reason=reason, raw={})

    def resume_waypoints(self, reason: str = "client_resume", **kw: Any) -> Any:
        self.calls.append(("resume_waypoints", {"reason": reason, **kw}))
        return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="req-resume", reason=reason, raw={})

    def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any) -> Any:
        self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
        return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="req-cancel", reason=reason, raw={})

    def waypoints_status(self) -> dict[str, Any]:
        if not self._states:
            return {"mission": {"state": "RUNNING", "completed_waypoints": 0, "skipped_waypoints": 0}}
        idx = min(self._poll_idx, len(self._states) - 1)
        self._poll_idx += 1
        return {"mission": self._states[idx]}


# Verify center_z survives SQLite persistence and v2->v3 schema migration adds center_z cleanly.
def test_place_center_z_migration(tmp_path):
    legacy_db = tmp_path / "legacy_v2.db"
    conn = sqlite3.connect(str(legacy_db))
    conn.execute(
        """CREATE TABLE semantic_places (
            map_id TEXT NOT NULL,
            epoch INTEGER NOT NULL,
            place_id TEXT NOT NULL,
            parent_place_id TEXT NOT NULL DEFAULT '',
            level INTEGER NOT NULL DEFAULT 1,
            room_label TEXT NOT NULL DEFAULT 'unknown',
            name TEXT NOT NULL DEFAULT '',
            center_x REAL NOT NULL,
            center_y REAL NOT NULL,
            radius_m REAL NOT NULL DEFAULT 2.5,
            summary_text TEXT NOT NULL DEFAULT '',
            labels_json TEXT NOT NULL DEFAULT '[]',
            neighbors_json TEXT NOT NULL DEFAULT '[]',
            source TEXT NOT NULL DEFAULT 'camera',
            visits INTEGER NOT NULL DEFAULT 1,
            updated_ts REAL NOT NULL,
            snapshot_id TEXT NOT NULL DEFAULT '',
            PRIMARY KEY(map_id, epoch, place_id)
        )"""
    )
    conn.execute(
        "INSERT INTO semantic_places VALUES ('m1',1,'spot:old','',2,'office','旧工位',1.0,2.0,1.2,'old','[]','[]','user_note',1,5.0,'')"
    )
    conn.execute("PRAGMA user_version = 2")
    conn.commit()
    conn.close()

    store = TemporalStore(str(legacy_db))
    try:
        loaded = store.load_places("m1", 1)
        assert loaded and loaded[0]["center_z"] == 0.0
        forest = SemanticPlaceForest()
        spot = forest.remember_spot("机房巡检道", (26.0, 44.2), room_label="server_room", center_z=0.12, source="map_poi", ts=10.0)
        assert spot.source == "map_poi"
        store.save_places("m1", 1, forest.to_rows())
    finally:
        store.close()

    reopened = TemporalStore(str(legacy_db))
    try:
        reloaded = SemanticPlaceForest()
        reloaded.load_rows(reopened.load_places("m1", 1))
        hits = reloaded.query("机房巡检道")
        assert hits and math.isclose(hits[0]["z"], 0.12, abs_tol=1e-4)
        assert hits[0]["source"] == "map_poi"
        assert reloaded.query("旧工位")[0]["z"] == 0.0
    finally:
        reopened.close()


# Verify real office_floor_3000m2 layout_metadata seeding, BFS links, and 3D elevation recall.
def test_office_metadata_seeding(tmp_path):
    meta = json.loads(OFFICE_META.read_text(encoding="utf-8"))
    temporal = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal.start()
    mem = OnlineSceneMemory()
    mem.use_history(temporal, "seed-test")
    mem.bind_context(("boot-1", "office_map", 2))
    stats = mem.seed_layout_metadata(OFFICE_META, ts=100.0)
    assert stats["world_id"] == "office_floor_3000m2"
    assert stats["pois"] == len(meta["pois"])
    assert stats["edges"] >= 6

    for key, info in meta["pois"].items():
        zh_hits = mem.query_places(info["label"], limit=2)
        assert zh_hits and zh_hits[0]["source"] == "map_poi", f"missing ZH POI {key}: {info['label']}"
        en_hits = mem.query_places(key, limit=2)
        assert en_hits, f"missing EN POI {key}"

    guide = GuideController(narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0))
    anchor = guide.anchor_destination("带我去机房巡检道", mem, (4.0, 4.5, 0.48, 0.0))
    assert anchor.kind == "place"
    assert anchor.target_xyz is not None
    assert math.isclose(anchor.target_xyz[2], 0.12, abs_tol=1e-4)

    wps = guide.plan_waypoints((4.0, 4.5), anchor, mem, z=0.48)
    assert len(wps) >= 3
    assert all(wp.pass_through for wp in wps[:-1])
    assert wps[-1].pass_through is False

    qa = guide.handle_reactive_qa("机房巡检道在哪里？", memory=mem)
    assert "+0.12 m" in qa["answer"] and "地图标注" in qa["answer"]
    temporal.stop()

    temporal2 = TemporalMemoryModule(save_dir=str(tmp_path))
    temporal2.start()
    try:
        mem2 = OnlineSceneMemory()
        mem2.use_history(temporal2, "seed-reload")
        mem2.bind_context(("boot-2", "office_map", 2))
        srv = mem2.query_places("机房巡检道", limit=1)
        assert srv and math.isclose(srv[0]["z"], 0.12, abs_tol=1e-4)
    finally:
        temporal2.stop()


# Verify GuideController multi-stop payload contract, escort pacing, append, skip narration, and disambiguation.
def test_guide_waypoints_contract():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    client = _FakeWaypointsClient()
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=client,
    )

    state = guide.start_tour(
        [
            {"destination": "前台广场", "pass_through": True},
            {"destination": "咖啡茶水间", "dwell_s": 1.5},
            {"destination": "机房巡检道"},
        ],
        mem,
        (4.0, 4.5, 0.48, 0.0),
        ts=20.0,
    )
    payloads = guide.build_waypoint_payloads(body_z_offset=0.45, acceptance_radius_m=0.5)
    assert len(payloads) == 3
    assert payloads[0]["pass_through"] is True and "yaw" not in payloads[0]
    assert payloads[1]["pass_through"] is False and "yaw" in payloads[1] and payloads[1]["dwell_s"] == 1.5
    assert payloads[2]["pass_through"] is False and math.isclose(payloads[2]["z"], 0.57, abs_tol=1e-4)

    receipt = guide.dispatch_waypoints(body_z_offset=0.45, preview=True)
    assert receipt["accepted"] is True and state.task_id == "wp-task-1"
    assert [c[0] for c in client.calls[:2]] == ["preview_route", "go_waypoints"]

    # Escort pause -> reactive QA keeps task -> resume.
    r_pause = guide.step_escort((10.0, 8.0, 0.48, 0.0), ts=25.0, memory=mem, companion_distance_m=4.0)
    assert r_pause["pacing_action"] == "pause_navigation"
    assert client.calls[-1][0] == "pause_waypoints"
    qa = guide.handle_reactive_qa("咖啡茶水间在哪里", memory=mem)
    assert qa["active_task_preserved"] is True and qa["active_task_id"] == "wp-task-1"
    r_resume = guide.step_escort((10.2, 8.0, 0.48, 0.0), ts=28.0, memory=mem, companion_distance_m=1.2)
    assert r_resume["pacing_action"] == "resume_navigation"
    assert client.calls[-1][0] == "resume_waypoints"

    # Dynamic stop append updates both local state and client call.
    app = guide.append_stop("研发办公区", mem, (10.2, 8.0, 0.48, 0.0), body_z_offset=0.45)
    assert app["accepted"] is True and len(state.waypoints) == 4
    assert client.calls[-1][0] == "append_waypoints"

    # Skip event emits cue and SUCCEEDED transitions to arrived.
    s_skip = guide.sync_waypoint_status(
        {"state": "RUNNING", "completed_waypoints": 1, "skipped_waypoints": 1, "current_index": 2},
        robot_pose=(12.0, 10.0, 0.48, 0.0),
        ts=35.0,
    )
    assert any("跳过" in c["text"] for c in s_skip["cues"])
    s_done = guide.sync_waypoint_status(
        {"state": "SUCCEEDED", "completed_waypoints": 3, "skipped_waypoints": 1, "current_index": 3},
        robot_pose=(30.0, 25.0, 0.48, 0.0),
        ts=60.0,
    )
    assert s_done["stage"] == "arrived" and state.waypoint_mission_active is False

    # Disambiguation views dispatch as skip-tolerant continuous tour.
    bgr = np.full((240, 320, 3), 90, dtype=np.uint8)
    cup = FrameObject(ObjectTarget("c1", "cup", (0.0, 0.0, 0.8)), 0.9, (120, 80, 180, 160), colour="red", site="cup_a")
    mem.record_snapshot(bgr, -1.5, 0.0, 0.0, 0.0, ts=70.0, sequence=1, labels=("cup",), objects=(cup.target,), regions=(cup,), changed=True)
    grid = np.ones((40, 40), dtype=np.uint8)
    client.calls.clear()
    dis = guide.dispatch_disambiguation_tour("cup_a", mem, grid, -4.0, 0.2, (-1.5, 0.0, 0.0, 0.0), max_views=3)
    assert dis["accepted"] is True
    assert client.calls[0][0] == "go_waypoints"
    assert client.calls[0][1]["failure_policy"] == "skip"


# Verify AgentPlannerModule._tool_guide_to uses a single go_waypoints dispatch and forwards cancellation.
def test_agent_guide_uses_waypoints():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    wp_client = _FakeWaypointsClient(
        states=[
            {"state": "RUNNING", "completed_waypoints": 1, "skipped_waypoints": 0, "current_index": 1},
            {"state": "SUCCEEDED", "completed_waypoints": 2, "skipped_waypoints": 0, "current_index": 1},
        ]
    )
    serial_pose_calls: list[Any] = []

    class _FakePlanner:
        def instruction_revision(self):
            return 1

        def submit_owned_pose(self, *args, **kwargs):
            serial_pose_calls.append(args)
            return {"owned": True, "terminal": True, "success": True, "state": "SUCCEEDED"}

    agent = AgentPlannerModule(llm_backend="mock", waypoints_client=wp_client)
    agent.on_system_modules({"SemanticPlannerModule": _FakePlanner()})
    agent._world_tools.get_memory = lambda: mem
    agent._current_robot_pose = PoseStamped(
        pose=Pose(Vector3(4.0, 4.5, 0.48), Quaternion(0.0, 0.0, 0.0, 1.0)),
        frame_id="map",
        ts=100.0,
    )
    agent._pose_rx_mono = 1e9
    run = agent._new_run("带我去前台广场和咖啡茶水间")
    raw = asyncio.run(agent._tool_guide_to(destinations=["前台广场", "咖啡茶水间"], run=run))
    payload = json.loads(raw)
    assert payload["execution"]["success"] is True
    assert payload["guide"]["stage"] == "arrived"
    assert serial_pose_calls == []
    assert [c[0] for c in wp_client.calls] == ["go_waypoints"]

    # Verify active waypoint cancellation forwards to cancel_waypoints.
    agent._guide.state.waypoint_mission_active = True
    agent._guide_control("cancel", "wp-task-1", "operator_stop")
    assert wp_client.calls[-1][0] == "cancel_waypoints"


# Blocked stop/skip recovery: unconfirmed cancel holds cancelling state, retarget requires explicit dispatch, native holds suspend stall, home leg excluded, and taboo rules persist.
def test_guide_blocked_stop_fail():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    wp_all_skip = _FakeWaypointsClient(
        states=[
            {"state": "SUCCEEDED", "completed_waypoints": 0, "skipped_waypoints": 2, "current_index": 1},
            {"state": "SUCCEEDED", "completed_waypoints": 1, "skipped_waypoints": 2, "returning_home": True, "home_completed": True, "current_waypoint_id": "home"},
        ]
    )
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=wp_all_skip,
    )
    st = guide.start_tour(["前台广场", "咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=15.0, failure_policy="skip")
    guide.dispatch_waypoints()
    synced = guide.sync_waypoint_status(robot_pose=(4.0, 4.5, 0.48, 0.0), ts=25.0)
    assert synced["stage"] == "failed" and synced["state"] == "FAILED" and synced["reason"] == "all_stops_blocked"
    assert st.stage == "failed" and any(c.get("kind") == "all_stops_blocked" for c in synced["cues"])

    # Return-home completion counts 1 home leg in completed_waypoints; subtracting it must still detect all stops skipped.
    st_home = guide.start_tour(["前台广场", "咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=26.0, loop_mode="return_home", failure_policy="skip")
    guide.dispatch_waypoints()
    synced_home = guide.sync_waypoint_status(robot_pose=(4.0, 4.5, 0.48, 0.0), ts=29.0)
    assert synced_home["stage"] == "failed" and synced_home["state"] == "FAILED" and synced_home["reason"] == "all_stops_blocked"
    assert st_home.stage == "failed"

    # Without retarget_fn, lateral markers stay advisory (no executed retarget_local log) and stop still triggers on hit 2;
    # with explicit retarget_fn, hit 1 dispatches retarget_local and hit 2 still escalates to stop.
    wp_stop = _FakeWaypointsClient()
    guide2 = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=wp_stop,
    )
    guide2.metacognition._stall_window_s = 2.0
    st2 = guide2.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=30.0, failure_policy="stop")
    guide2.dispatch_waypoints()
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    partial_wall = np.full((240, 320), 0.35, dtype=np.float32)
    partial_wall[:, 250:] = 2.2
    cam_t = camera_pose_from_robot((4.0, 4.5, 0.48, 0.0))
    guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=30.0, memory=mem, depth=partial_wall, K=k, cam_to_world=cam_t)
    r_adv = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=31.0, memory=mem, depth=partial_wall, K=k, cam_to_world=cam_t)
    assert r_adv["metacognition"]["action"] == "retarget_local" and r_adv["pacing_action"] == ""
    assert not any(e["action"] == "retarget_local" for e in st2.control_log)
    retargets: list[tuple[tuple[float, float], str]] = []
    guide2.set_task_callbacks(retarget_fn=lambda xy, rsn: retargets.append((xy, rsn)) or {"accepted": True})
    r1 = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=33.5, memory=mem, depth=partial_wall, K=k, cam_to_world=cam_t)
    assert r1["pacing_action"] == "retarget_local" and len(retargets) == 1
    r2 = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=36.0, memory=mem, depth=partial_wall, K=k, cam_to_world=cam_t)
    assert any(c[0] == "cancel_waypoints" for c in wp_stop.calls)
    assert r2["stage"] == "cancelling" and st2.waypoint_mission_active is True
    done_sync = guide2.sync_waypoint_status({"state": "CANCELLED"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=36.5)
    assert done_sync["stage"] == "failed" and done_sync["state"] == "FAILED" and st2.waypoint_mission_active is False

    # Taboo rules survive start_guide() / start_tour() via reset_trip(), and native mission holds suspend stall monitoring.
    assert guide2.metacognition.active_taboo_zones(now_ts=37.0)
    st_hold = guide2.start_tour(["前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=37.5, failure_policy="stop")
    guide2.dispatch_waypoints()
    guide2.sync_waypoint_status({"state": "DWELLING"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=37.6)
    assert st_hold.native_hold is True
    r_hold = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=47.6, memory=mem, depth=partial_wall, K=k, cam_to_world=cam_t)
    assert r_hold["metacognition"]["reason"] == "mission_hold" and st_hold.stage == "escorting"
    guide2.sync_waypoint_status({"state": "EXECUTING"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=48.0)
    assert st_hold.native_hold is False

    st3 = guide2.start_guide("前台广场", mem, (4.0, 4.5, 0.48, 0.0), ts=49.0)
    assert guide2.metacognition.active_taboo_zones(now_ts=49.0)

    # Companion pause suspends stall monitoring, and semantic bare-True cancel_fn waits for confirm_blocked_stop().
    cancel_calls: list[tuple[str, str]] = []
    cancel_resp: Any = True
    guide2.set_task_callbacks(cancel_fn=lambda tid, rsn: cancel_calls.append((tid, rsn)) or cancel_resp)
    st3.task_id = "sem-guide-1"
    st3.failure_policy = "stop"
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=50.0, companion_distance_m=5.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert st3.paused_for_companion is True and st3.stage == "paused_waiting_companion"
    res_paused = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=60.0, companion_distance_m=5.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert res_paused["metacognition"]["reason"] == "paused_for_companion" and cancel_calls == []
    res_resumed = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=61.0, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert res_resumed["pacing_action"] == "resume_navigation" and res_resumed["stage"] == "escorting"
    guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=63.5, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    res_sem1 = guide2.step_escort((4.0, 4.5, 0.48, 0.0), ts=66.0, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert res_sem1["stage"] == "cancelling" and len(cancel_calls) == 1
    assert guide2.confirm_blocked_stop({"accepted": True, "stop_confirmed": False, "state": "RUNNING"})["confirmed"] is False
    assert st3.stage == "cancelling"
    done_sem = guide2.confirm_blocked_stop({"accepted": True, "stop_confirmed": True, "state": "CANCELLED"}, ts=66.5)
    assert done_sem["confirmed"] is True and done_sem["stage"] == "failed" and st3.stage == "failed"


# Scoped task_id sync/cancel isolation, explicit set_native_hold, WAITING_NEXT_LOOP, blocked-stop latch, and real 'home' waypoint.
def test_guide_scope_hold_and_latch():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    cam_t = camera_pose_from_robot((4.0, 4.5, 0.48, 0.0))

    # 1. Superseded mission task_id retires locally without calling cancel_waypoints on the newer task.
    class _SupersededClient(_FakeWaypointsClient):
        def waypoints_status(self):
            return {"mission": {"task_id": "wp-task-NEW", "state": "RUNNING", "completed_waypoints": 1, "skipped_waypoints": 0}}

    sup_client = _SupersededClient()
    g1 = GuideController(narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0), waypoints_client=sup_client)
    g1.metacognition._stall_window_s = 2.0
    s1 = g1.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0, failure_policy="stop")
    g1.dispatch_waypoints()
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=10.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=12.5, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=15.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert s1.stage == "failed" and not any(c[0] == "cancel_waypoints" for c in sup_client.calls)

    # sync_waypoint_status also retires without adopting mismatched task_id progress.
    g2 = GuideController(waypoints_client=sup_client)
    s2 = g2.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=16.0, failure_policy="stop")
    g2.dispatch_waypoints()
    sync_sup = g2.sync_waypoint_status(robot_pose=(4.0, 4.5, 0.48, 0.0), ts=17.0)
    assert sync_sup["reason"] == "superseded_task_id" and s2.completed_waypoints == 0 and s2.stage == "cancelled"

    # 2 & 5. Explicit set_native_hold() and WAITING_NEXT_LOOP hold state suspend monitoring cleanly.
    g3 = GuideController(waypoints_client=_FakeWaypointsClient())
    g3.metacognition._stall_window_s = 2.0
    s3 = g3.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=20.0, failure_policy="stop")
    g3.dispatch_waypoints()
    g3.sync_waypoint_status({"task_id": "wp-task-1", "state": "WAITING_NEXT_LOOP"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=20.5)
    assert s3.native_hold is True
    r_wait = g3.step_escort((4.0, 4.5, 0.48, 0.0), ts=30.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_wait["metacognition"]["reason"] == "mission_hold"
    g3.sync_waypoint_status({"task_id": "wp-task-1", "state": "EXECUTING"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=30.5)
    assert s3.native_hold is False
    g3.set_native_hold(True)
    r_sem_hold = g3.step_escort((4.0, 4.5, 0.48, 0.0), ts=40.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_sem_hold["metacognition"]["reason"] == "mission_hold"
    g3.set_native_hold(False)
    assert s3.native_hold is False

    # 4. Immediate CANCELLED ack in cancel_waypoints preserves failed stage across subsequent sync_waypoint_status().
    class _ImmCancelClient(_FakeWaypointsClient):
        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="r", reason=reason, raw={"state": "CANCELLED", "stop_confirmed": True})

    g4 = GuideController(waypoints_client=_ImmCancelClient())
    g4.metacognition._stall_window_s = 2.0
    s4 = g4.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=50.0, failure_policy="stop")
    g4.dispatch_waypoints()
    g4.step_escort((4.0, 4.5, 0.48, 0.0), ts=50.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g4.step_escort((4.0, 4.5, 0.48, 0.0), ts=52.5, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    r_imm = g4.step_escort((4.0, 4.5, 0.48, 0.0), ts=55.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_imm["stage"] == "failed"
    late_sync = g4.sync_waypoint_status({"task_id": "wp-task-1", "state": "CANCELLED"}, robot_pose=(4.0, 4.5, 0.48, 0.0), ts=55.2)
    assert late_sync["stage"] == "failed" and late_sync["state"] == "FAILED" and s4.stage == "failed"

    # 8. A destination waypoint genuinely named "home" does not subtract completed_waypoints.
    g5 = GuideController(waypoints_client=_FakeWaypointsClient())
    s5 = g5.start_tour([{"destination": "咖啡茶水间", "id": "home"}], mem, (4.0, 4.5, 0.48, 0.0), ts=60.0, failure_policy="skip")
    g5.dispatch_waypoints()
    res_h = g5.sync_waypoint_status(
        {"task_id": "wp-task-1", "state": "SUCCEEDED", "completed_waypoints": 1, "skipped_waypoints": 1, "current_waypoint_id": "home"},
        robot_pose=(4.0, 4.5, 0.48, 0.0),
        ts=61.0,
    )
    assert res_h["stage"] == "arrived" and s5.stage == "arrived"


# Shared ownership check blocks cancel_guide on empty/error status, searching stays unarmed, and pause checks receipt + reconciles.
def test_guide_cancel_pause_guard():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    # 1. Empty or erroring waypoints_status keeps cancelling pending without calling cancel_waypoints(); foreign task retires locally.
    class _EmptyStatusClient(_FakeWaypointsClient):
        def waypoints_status(self):
            return {}

    empty_c = _EmptyStatusClient()
    g_empty = GuideController(waypoints_client=empty_c)
    s_empty = g_empty.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    g_empty.dispatch_waypoints()
    rec_empty = g_empty.cancel_guide("stale_cancel")
    assert rec_empty["accepted"] is False and rec_empty["stop_confirmed"] is False and rec_empty["cancel_pending"] is True
    assert s_empty.stage == "cancelling" and s_empty.waypoint_mission_active is True
    assert not any(c[0] == "cancel_waypoints" for c in empty_c.calls)

    class _ForeignStatusClient(_FakeWaypointsClient):
        def waypoints_status(self):
            return {"mission": {"task_id": "wp-foreign-99", "state": "RUNNING"}}

    for_c = _ForeignStatusClient()
    g_for = GuideController(waypoints_client=for_c)
    s_for = g_for.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=11.0)
    g_for.dispatch_waypoints()
    rec_for = g_for.cancel_guide("superseded_cancel")
    assert rec_for["accepted"] is False and rec_for["cancel_pending"] is False
    assert s_for.stage == "cancelled" and s_for.waypoint_mission_active is False
    assert not any(c[0] == "cancel_waypoints" for c in for_c.calls)

    # 2. Unanchored searching / search_fallback without motion does not trigger blockage escalation.
    g_search = GuideController(waypoints_client=_FakeWaypointsClient())
    g_search.metacognition._stall_window_s = 1.0
    s_search = g_search.start_guide("未见过的新房间", mem, (4.0, 4.5, 0.48, 0.0), ts=15.0)
    assert s_search.stage == "searching"
    r_s = g_search.step_escort((4.0, 4.5, 0.48, 0.0), ts=20.0, memory=mem, depth=wall, K=k)
    assert r_s["metacognition"]["reason"] == "searching_unanchored" and r_s["stage"] == "searching"

    # 3. Rejected pause keeps paused_for_companion=False; accepted pause reconciles on EXECUTING after PAUSED hold.
    class _PauseClient(_FakeWaypointsClient):
        def __init__(self, accept_pause: bool) -> None:
            super().__init__()
            self.accept_pause = accept_pause

        def pause_waypoints(self, reason: str = "client_pause", **kw: Any):
            self.calls.append(("pause_waypoints", {"reason": reason, **kw}))
            return SimpleNamespace(accepted=self.accept_pause, task_id="wp-task-1", reason=reason, raw={})

    rej_c = _PauseClient(accept_pause=False)
    g_p = GuideController(waypoints_client=rej_c)
    s_p = g_p.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=25.0)
    g_p.dispatch_waypoints()
    g_p.step_escort((4.0, 4.5, 0.48, 0.0), ts=26.0, companion_distance_m=5.0, memory=mem)
    assert s_p.paused_for_companion is False and s_p.stage == "escorting"

    rej_c.accept_pause = True
    g_p.step_escort((4.0, 4.5, 0.48, 0.0), ts=27.0, companion_distance_m=5.0, memory=mem)
    assert s_p.paused_for_companion is True and s_p.stage == "paused_waiting_companion"
    g_p.sync_waypoint_status({"task_id": "wp-task-1", "state": "PAUSED"}, ts=28.0)
    g_p.sync_waypoint_status({"task_id": "wp-task-1", "state": "EXECUTING"}, ts=29.0)
    assert s_p.paused_for_companion is False and s_p.stage == "escorting"

    # 4. Empty state.task_id cannot cancel active task owned by another task_id; sync reports returning_home.
    class _OtherTidClient(_FakeWaypointsClient):
        def go_waypoints(self, waypoints: Any, **kw: Any) -> Any:
            self.calls.append(("go_waypoints", {"waypoints": list(waypoints), **kw}))
            return SimpleNamespace(accepted=True, task_id="", request_id="r", reason="ok", raw={"accepted": True})

        def waypoints_status(self):
            return {"mission": {"state": "RUNNING", "task_id": "wp-other-99", "returning_home": True}}

    other_c = _OtherTidClient()
    g_o = GuideController(waypoints_client=other_c)
    s_o = g_o.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=30.0)
    g_o.dispatch_waypoints()
    assert s_o.task_id.startswith("wp-")
    s_o.task_id = ""
    sync_o = g_o.sync_waypoint_status(ts=30.5)
    assert sync_o["returning_home"] is True
    rec_o = g_o.cancel_guide("stale_empty_tid")
    assert rec_o["accepted"] is False and "unowned_active_task_id:wp-other-99" == rec_o["reason"]
    assert not any(c[0] == "cancel_waypoints" for c in other_c.calls)


# Unavailable status retries cancel_pending, cancelling beats escort pacing, home completion tracks entry comp, and start_guide preserves failure_policy.
def test_guide_cancel_home_policy():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    cam_t = camera_pose_from_robot((4.0, 4.5, 0.48, 0.0))

    # 1 & 2. Transient status outage keeps mission armed in cancelling, and pending cancel beats companion pause/resume/retarget.
    class _FlakyStatusClient(_FakeWaypointsClient):
        def __init__(self) -> None:
            super().__init__()
            self.mode = "error"

        def waypoints_status(self):
            if self.mode == "error":
                raise RuntimeError("status timeout")
            if self.mode == "empty":
                return {}
            return {"mission": {"task_id": "wp-task-1", "state": "RUNNING"}}

        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="r", reason=reason, raw={"state": "CANCELLED", "stop_confirmed": True})

    flaky = _FlakyStatusClient()
    g1 = GuideController(waypoints_client=flaky)
    g1.metacognition._stall_window_s = 2.0
    g1.set_task_callbacks(retarget_fn=lambda xy, rsn: {"accepted": True})
    s1 = g1.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=10.0, failure_policy="retry")
    assert s1.failure_policy == "retry"
    s1.failure_policy = "stop"
    g1.dispatch_waypoints()
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=10.0, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=12.5, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=15.0, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    r_err = g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=17.5, companion_distance_m=1.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_err["stage"] == "cancelling" and r_err["pacing_action"] == "cancel_pending"
    assert s1.waypoint_mission_active is True and not any(c[0] == "cancel_waypoints" for c in flaky.calls)

    # Empty status + companion lag/catch-up cannot hijack cancelling or invoke pause/resume/retarget.
    flaky.mode = "empty"
    r_lag = g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=18.6, companion_distance_m=6.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_lag["stage"] == "cancelling" and r_lag["pacing_action"] == "cancel_pending"
    assert r_lag["metacognition"]["reason"] == "cancel_pending" and s1.paused_for_companion is False
    assert not any(c[0] in {"pause_waypoints", "resume_waypoints", "cancel_waypoints"} for c in flaky.calls)

    # Status recovers with matching task_id -> >=1.0s retry cancels cleanly even during companion lag.
    flaky.mode = "ok"
    r_ok = g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=19.8, companion_distance_m=6.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_ok["stage"] == "failed" and r_ok["pacing_action"] == "fail_blocked_mission"
    assert any(c[0] == "cancel_waypoints" for c in flaky.calls)

    # 3a. Skipped home leg after succeeded destination must not falsely trigger all_stops_blocked.
    g_hs = GuideController(waypoints_client=_FakeWaypointsClient())
    s_hs = g_hs.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=30.0, loop_mode="return_home", failure_policy="skip")
    g_hs.dispatch_waypoints()
    g_hs.sync_waypoint_status({"task_id": "wp-task-1", "state": "RUNNING", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 0}, ts=31.0)
    res_hs = g_hs.sync_waypoint_status({"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 1}, ts=32.0)
    assert res_hs["stage"] == "arrived" and s_hs.stage == "arrived"

    # 3b. All destinations skipped + home leg succeeded -> all_stops_blocked.
    g_hb = GuideController(waypoints_client=_FakeWaypointsClient())
    s_hb = g_hb.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=40.0, loop_mode="return_home", failure_policy="skip")
    g_hb.dispatch_waypoints()
    g_hb.sync_waypoint_status({"task_id": "wp-task-1", "state": "RUNNING", "returning_home": True, "completed_waypoints": 0, "skipped_waypoints": 1}, ts=41.0)
    res_hb = g_hb.sync_waypoint_status({"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 1}, ts=42.0)
    assert res_hb["stage"] == "failed" and res_hb["reason"] == "all_stops_blocked" and s_hb.stage == "failed"

    # 3c. Native single-shot SUCCEEDED omits home_completed; infer skipped vs reached stops from waypoint_count.
    g_u_nat = GuideController(waypoints_client=_FakeWaypointsClient())
    s_u_nat = g_u_nat.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=49.0, loop_mode="return_home", failure_policy="skip")
    g_u_nat.dispatch_waypoints()
    res_u_nat = g_u_nat.sync_waypoint_status({"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 2, "waypoint_count": 2}, ts=49.5)
    assert res_u_nat["stage"] == "failed" and res_u_nat["reason"] == "all_stops_blocked" and s_u_nat.stage == "failed"

    g_u = GuideController(waypoints_client=_FakeWaypointsClient())
    s_u = g_u.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=50.0, loop_mode="return_home", failure_policy="skip")
    g_u.dispatch_waypoints()
    res_u = g_u.sync_waypoint_status({"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "home_completed": True, "completed_waypoints": 1, "skipped_waypoints": 2}, ts=51.0)
    assert res_u["stage"] == "failed" and res_u["reason"] == "all_stops_blocked" and s_u.stage == "failed"

    # 4. start_guide normalizes failure_policy and preserves default "stop" and explicit "skip".
    g_fp = GuideController()
    assert g_fp.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=60.0).failure_policy == "stop"
    assert g_fp.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), failure_policy=" SKIP ", ts=61.0).failure_policy == "skip"


# Return-home monitoring tracks home_pose goal/site and never calls skip_waypoint on the home leg.
def test_guide_return_home_monitor():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    wall = np.full((240, 320), 0.35, dtype=np.float32)

    wp_c = _FakeWaypointsClient()
    g = GuideController(waypoints_client=wp_c)
    g.metacognition._stall_window_s = 2.0
    home_pose = (4.0, 4.5, 0.48, 0.0)
    g.start_tour(["咖啡茶水间"], mem, home_pose, ts=10.0, loop_mode="return_home", failure_policy="skip")
    g.dispatch_waypoints()
    g.sync_waypoint_status(
        {"task_id": "wp-task-1", "state": "RUNNING", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 0},
        ts=12.0,
    )
    stalled_pose = (22.0, 6.0, 0.48, 0.0)
    cam_t = camera_pose_from_robot(stalled_pose)
    g.step_escort(stalled_pose, ts=13.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    r_block = g.step_escort(stalled_pose, ts=16.5, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert g.metacognition._goal_xy == (4.0, 4.5)
    assert r_block["metacognition"]["rule"] is not None
    assert r_block["metacognition"]["rule"]["site"] == "home"
    assert not any(c[0] == "skip_waypoint" for c in wp_c.calls)


# Shared stop confirmation on cancel_guide, ownership gating on skip/pause/resume, and awaiting_clarification suspend.
def test_guide_confirm_and_gate():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    cam_t = camera_pose_from_robot((4.0, 4.5, 0.48, 0.0))

    # 1. cancel_guide requires stop_confirmed / terminal receipt before clearing active state; retry completes cleanly.
    class _CancelConfirmClient(_FakeWaypointsClient):
        def __init__(self) -> None:
            super().__init__()
            self.confirm = False
            self.status_mode = "ok"

        def waypoints_status(self):
            if self.status_mode == "empty":
                return {}
            if self.status_mode == "foreign":
                return {"mission": {"task_id": "wp-foreign-7", "state": "RUNNING"}}
            return {"mission": {"task_id": "wp-task-1", "state": "RUNNING"}}

        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            if not self.confirm:
                return SimpleNamespace(accepted=True, task_id="wp-task-1", reason=reason, raw={"state": "CANCELLING", "stop_confirmed": False})
            return SimpleNamespace(accepted=True, task_id="wp-task-1", reason=reason, raw={"state": "CANCELLED", "stop_confirmed": True})

    cc = _CancelConfirmClient()
    g1 = GuideController(waypoints_client=cc)
    s1 = g1.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    g1.dispatch_waypoints()
    r_unconf = g1.cancel_guide("user_stop")
    assert r_unconf["accepted"] is True and r_unconf["stop_confirmed"] is False and r_unconf["cancel_pending"] is True
    assert s1.waypoint_mission_active is True and s1.stage == "cancelling"

    cc.confirm = True
    r_retry = g1.step_escort((4.0, 4.5, 0.48, 0.0), ts=11.5, companion_distance_m=6.0, memory=mem)
    assert r_retry["stage"] == "cancelled" and r_retry["pacing_action"] == "cancel_waypoints"
    assert s1.waypoint_mission_active is False and s1.paused_for_companion is False

    # 2. skip_current_stop, pause_waypoints, and resume_waypoints do not mutate during empty status and retire on foreign task.
    gc = _CancelConfirmClient()
    gc.status_mode = "empty"
    g2 = GuideController(waypoints_client=gc)
    s2 = g2.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=20.0)
    g2.dispatch_waypoints()
    assert g2.skip_current_stop("blocked")["accepted"] is False
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=21.0, companion_distance_m=6.0, memory=mem)
    assert s2.paused_for_companion is False and s2.waypoint_mission_active is True
    s2.paused_for_companion = True
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=22.0, companion_distance_m=1.0, memory=mem)
    assert s2.paused_for_companion is True
    assert not any(c[0] in {"skip_waypoint", "pause_waypoints", "resume_waypoints"} for c in gc.calls)

    gc.status_mode = "foreign"
    assert g2.skip_current_stop("blocked")["accepted"] is False
    assert s2.stage == "cancelled" and s2.waypoint_mission_active is False
    assert not any(c[0] in {"skip_waypoint", "pause_waypoints", "resume_waypoints"} for c in gc.calls)

    # 4. awaiting_clarification suspends step_escort monitoring, pacing, and escalation.
    gc_c = _CancelConfirmClient()
    g3 = GuideController(waypoints_client=gc_c)
    g3.metacognition._stall_window_s = 1.0
    s3 = g3.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=30.0)
    s3.stage = "awaiting_clarification"
    r_clar = g3.step_escort((4.0, 4.5, 0.48, 0.0), ts=40.0, companion_distance_m=6.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert r_clar["stage"] == "awaiting_clarification" and r_clar["metacognition"]["reason"] == "awaiting_clarification"
    assert r_clar["pacing_action"] == "" and g3.metacognition.active_taboo_zones(now_ts=40.0) == []

    # 5. Non-waypoint cancel_guide invokes _cancel_fn and requires stop confirmation before cancelling.
    hook_calls: list[tuple[str, str]] = []
    hook_confirm = {"done": False}

    def _hook(tid: str, rsn: str):
        hook_calls.append((tid, rsn))
        if not tid:
            return None
        if not hook_confirm["done"]:
            return {"accepted": True, "stop_confirmed": False, "state": "CANCELLING"}
        return {"accepted": True, "stop_confirmed": True, "state": "CANCELLED"}

    g4 = GuideController(cancel_fn=_hook)
    s4 = g4.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=50.0)
    s4.task_id = "sem-guide-2"
    r_h1 = g4.cancel_guide("user_stop")
    assert r_h1["cancel_pending"] is True and r_h1["stop_confirmed"] is False and s4.stage == "cancelling"
    assert hook_calls == [("sem-guide-2", "user_stop")]

    hook_confirm["done"] = True
    r_h2 = g4.cancel_guide("user_stop")
    assert r_h2["cancel_pending"] is False and r_h2["stop_confirmed"] is True and s4.stage == "cancelled"

    s5 = g4.start_guide("未见过的新房间", mem, (4.0, 4.5, 0.48, 0.0), ts=55.0)
    assert s5.task_id == ""
    r_local = g4.cancel_guide("local_abort")
    assert r_local["cancel_pending"] is False and r_local["stop_confirmed"] is True and s5.stage == "cancelled"


# Transport/timeout go_waypoints keeps task_id + active state for cancel, and superseded sync sets superseded=True/stop_confirmed=False.
def test_wp_timeout_and_supersede():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)

    class _ConnErrClient(_FakeWaypointsClient):
        def __init__(self, mode: str) -> None:
            super().__init__()
            self.mode = mode
            self.sent_tid = ""

        def go_waypoints(self, waypoints: Any, **kw: Any) -> Any:
            self.calls.append(("go_waypoints", {"waypoints": list(waypoints), **kw}))
            self.sent_tid = str(kw.get("task_id") or "")
            if self.mode == "conn":
                return {"ok": False, "success": False, "error": "robot not reachable", "detail": "timed out"}
            if self.mode == "exc":
                raise TimeoutError("gateway timed out")
            return {"accepted": False, "reason": "static_map_missing"}

        def waypoints_status(self):
            return {"mission": {"state": "RUNNING", "task_id": self.sent_tid}}

        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            return SimpleNamespace(accepted=True, task_id=self.sent_tid, reason=reason, raw={"state": "CANCELLED", "stop_confirmed": True})

    # 1. Connection-error timeout receipt preserves task_id + waypoint_mission_active so cancel_guide can stop it.
    c_err = _ConnErrClient("conn")
    g1 = GuideController(waypoints_client=c_err)
    s1 = g1.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    r1 = g1.dispatch_waypoints()
    assert r1["accepted"] is False and r1.get("dispatch_unknown") is True
    assert s1.task_id and s1.task_id == c_err.sent_tid and s1.waypoint_mission_active is True
    rc1 = g1.cancel_guide("abort_unknown")
    assert rc1["accepted"] is True and rc1["stop_confirmed"] is True and rc1["cancel_pending"] is False
    assert any(c[0] == "cancel_waypoints" for c in c_err.calls)

    # 2. Raised TimeoutError also marks dispatch_unknown=True and retains ownership.
    c_exc = _ConnErrClient("exc")
    g2 = GuideController(waypoints_client=c_exc)
    s2 = g2.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=15.0)
    r2 = g2.dispatch_waypoints()
    assert r2["accepted"] is False and r2.get("dispatch_unknown") is True and s2.waypoint_mission_active is True

    # 3. Definite server rejection stays non-unknown and inactive.
    c_rej = _ConnErrClient("rej")
    g3 = GuideController(waypoints_client=c_rej)
    s3 = g3.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=20.0)
    r3 = g3.dispatch_waypoints()
    assert r3["accepted"] is False and not r3.get("dispatch_unknown") and s3.waypoint_mission_active is False

    # 4. Replacement while cancelling preserves superseded=True, stop_confirmed=False, and blocked_reason separately.
    g4 = GuideController(waypoints_client=_FakeWaypointsClient())
    s4 = g4.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=25.0, failure_policy="stop")
    g4.dispatch_waypoints()
    s4.stage = "cancelling"
    g4._blocked_stop_reason = "route_blocked"
    sup = g4.sync_waypoint_status({"task_id": "wp-newer-2", "state": "RUNNING"}, ts=26.0)
    assert sup["superseded"] is True and sup["stop_confirmed"] is False
    assert sup["reason"] == "superseded_task_id" and sup["blocked_reason"] == "route_blocked" and sup["stage"] == "failed"


# Gateway unconfirmed CANCELLED stays cancel_pending, sync propagates stop_confirmed, and cursor recheck blocks stale skip.
def test_stop_flag_and_cursor_skip():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)

    class _GatewayCancelClient(_FakeWaypointsClient):
        def __init__(self) -> None:
            super().__init__()
            self.live_mission: dict[str, Any] = {"task_id": "wp-task-1", "state": "RUNNING", "current_index": 0}
            self.gw_confirm: bool | None = None

        def waypoints_status(self):
            return {"mission": dict(self.live_mission)}

        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            raw: dict[str, Any] = {"state": "CANCELLED"}
            if self.gw_confirm is not None:
                raw["stop_confirmed"] = self.gw_confirm
            return SimpleNamespace(accepted=True, task_id="wp-task-1", reason=reason, raw=raw)

    # 1. Gateway immediate CANCELLED ack without stop_confirmed=True keeps cancel_pending=True.
    gw = _GatewayCancelClient()
    g1 = GuideController(waypoints_client=gw)
    s1 = g1.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    g1.dispatch_waypoints()
    r_gw = g1.cancel_guide("user_stop")
    assert r_gw["accepted"] is True and r_gw["stop_confirmed"] is False and r_gw["cancel_pending"] is True
    assert s1.stage == "cancelling" and s1.waypoint_mission_active is True

    # 2. sync_waypoint_status propagates stop_confirmed explicitly (None when absent, False/True when set).
    assert g1.sync_waypoint_status({"task_id": "wp-task-1", "state": "CANCELLED"}, ts=11.0)["stop_confirmed"] is None
    assert g1.sync_waypoint_status({"task_id": "wp-task-1", "state": "CANCELLED", "stop_confirmed": False}, ts=11.5)["stop_confirmed"] is False
    assert g1.sync_waypoint_status({"task_id": "wp-task-1", "state": "CANCELLED", "stop_confirmed": True}, ts=12.0)["stop_confirmed"] is True

    # 3. Cursor recheck before skip_current_stop discards stale skip when live waypoint or hold state changed.
    gw2 = _GatewayCancelClient()
    g2 = GuideController(waypoints_client=gw2)
    g2.metacognition._stall_window_s = 2.0
    s2 = g2.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=20.0, failure_policy="skip")
    g2.dispatch_waypoints()
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=20.0, memory=mem)
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=23.0, memory=mem)
    gw2.live_mission = {"task_id": "wp-task-1", "state": "EXECUTING", "current_index": 1}
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=26.0, memory=mem)
    assert s2.waypoint_idx == 1 and not any(c[0] == "skip_waypoint" for c in gw2.calls)
    assert any(e.get("action") == "discard_stale_skip" for e in s2.control_log)

    # Hold state on fresh status also discards stale skip without calling skip_waypoint.
    s2.control_log.clear()
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=28.5, memory=mem)
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=31.0, memory=mem)
    gw2.live_mission = {"task_id": "wp-task-1", "state": "PAUSED", "current_index": 1}
    g2.step_escort((4.0, 4.5, 0.48, 0.0), ts=33.5, memory=mem)
    assert s2.native_hold is True and not any(c[0] == "skip_waypoint" for c in gw2.calls)
    assert any(e.get("action") == "discard_stale_skip" for e in s2.control_log)


# Single-poll native return-home counters without home_completed classify all-skipped vs partial tours accurately.
def test_guide_native_home_counters():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)

    g_skip = GuideController(waypoints_client=_FakeWaypointsClient())
    s_skip = g_skip.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=15.0, loop_mode="return_home", failure_policy="skip")
    g_skip.dispatch_waypoints()
    res_skip = g_skip.sync_waypoint_status(
        {"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "completed_waypoints": 1, "skipped_waypoints": 2, "waypoint_count": 2},
        ts=25.0,
    )
    assert res_skip["stage"] == "failed" and res_skip["state"] == "FAILED"
    assert res_skip["reason"] == "all_stops_blocked" and s_skip.stage == "failed"

    g_ok = GuideController(waypoints_client=_FakeWaypointsClient())
    s_ok = g_ok.start_tour(["咖啡茶水间", "前台广场"], mem, (4.0, 4.5, 0.48, 0.0), ts=30.0, loop_mode="return_home", failure_policy="skip")
    g_ok.dispatch_waypoints()
    res_ok = g_ok.sync_waypoint_status(
        {"task_id": "wp-task-1", "state": "SUCCEEDED", "returning_home": True, "completed_waypoints": 2, "skipped_waypoints": 1, "waypoint_count": 2},
        ts=40.0,
    )
    assert res_ok["stage"] == "arrived" and res_ok["state"] == "SUCCEEDED" and s_ok.stage == "arrived"


# Gateway active=false with ok=true maps to IDLE/no_active_mission while failed/empty responses stay UNKNOWN.
def test_guide_status_idle_vs_unknown():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)

    class _StatusClient(_FakeWaypointsClient):
        def __init__(self, payload: dict[str, Any]) -> None:
            super().__init__()
            self.payload = payload

        def waypoints_status(self):
            return dict(self.payload)

    g_idle = GuideController(waypoints_client=_StatusClient({"ok": True, "active": False, "mission": None}))
    g_idle.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    res_idle = g_idle.sync_waypoint_status(ts=12.0)
    assert res_idle["state"] == "IDLE" and res_idle.get("no_active_mission") is True

    g_bad = GuideController(waypoints_client=_StatusClient({"ok": False, "active": False, "mission": None}))
    g_bad.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    res_bad = g_bad.sync_waypoint_status(ts=12.0)
    assert res_bad["state"] == "UNKNOWN" and "no_active_mission" not in res_bad

    g_empty = GuideController(waypoints_client=_StatusClient({}))
    g_empty.start_tour(["咖啡茶水间"], mem, (4.0, 4.5, 0.48, 0.0), ts=10.0)
    res_empty = g_empty.sync_waypoint_status(ts=12.0)
    assert res_empty["state"] == "UNKNOWN" and "no_active_mission" not in res_empty


# Blocked auto-cancel invokes on_cancel_requested once right before cancel_waypoints, not on retries.
def test_guide_auto_cancel_hook():
    from decision.semantic_navigation.agentic_harness import camera_pose_from_robot

    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    k = np.array([[260.0, 0.0, 160.0], [0.0, 260.0, 120.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    wall = np.full((240, 320), 0.35, dtype=np.float32)
    cam_t = camera_pose_from_robot((4.0, 4.5, 0.48, 0.0))
    events: list[str] = []

    class _CancelTraceClient(_FakeWaypointsClient):
        def waypoints_status(self):
            return {"mission": {"task_id": "wp-task-1", "state": "RUNNING"}}

        def cancel_waypoints(self, reason: str = "client_cancel", **kw: Any):
            events.append(f"cancel:{reason}")
            self.calls.append(("cancel_waypoints", {"reason": reason, **kw}))
            return SimpleNamespace(accepted=True, task_id="wp-task-1", request_id="r", reason=reason, raw={"state": "CANCELLED", "stop_confirmed": False})

    g = GuideController(
        waypoints_client=_CancelTraceClient(),
        on_cancel_requested=lambda reason: events.append(f"hook:{reason}"),
    )
    g.metacognition._stall_window_s = 2.0
    s = g.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=10.0, failure_policy="stop")
    g.dispatch_waypoints()
    g.step_escort((4.0, 4.5, 0.48, 0.0), ts=10.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    g.step_escort((4.0, 4.5, 0.48, 0.0), ts=12.5, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    r1 = g.step_escort((4.0, 4.5, 0.48, 0.0), ts=15.0, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert s.stage == "cancelling" and r1["pacing_action"] == "cancel_pending"
    assert len(events) == 2 and events[0].startswith("hook:") and events[1].startswith("cancel:")

    # Retry while already cancelling retries cancel_waypoints without re-firing on_cancel_requested.
    g.step_escort((4.0, 4.5, 0.48, 0.0), ts=17.5, memory=mem, depth=wall, K=k, cam_to_world=cam_t)
    assert sum(1 for e in events if e.startswith("hook:")) == 1
    assert sum(1 for e in events if e.startswith("cancel:")) == 2


# failure_policy=="retry" forwards max_retries=2 to go_waypoints while stop/skip forward 0, keeping strict stubs compatible.
def test_guide_retry_forwards_retries():
    mem = OnlineSceneMemory()
    mem.seed_layout_metadata(OFFICE_META, ts=10.0)
    wp_c = _FakeWaypointsClient()
    g = GuideController(waypoints_client=wp_c)

    for policy, expected in (("retry", 2), ("stop", 0), ("skip", 0)):
        g.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=10.0, failure_policy=policy)
        rec = g.dispatch_waypoints()
        assert rec["accepted"] is True and rec["max_retries"] == expected
        assert wp_c.calls[-1][0] == "go_waypoints" and wp_c.calls[-1][1]["max_retries"] == expected

    # Strict duck-typed client without **kwargs or max_retries still dispatches without TypeError.
    class _StrictGoClient:
        def go_waypoints(
            self,
            waypoints,
            *,
            loop_mode,
            loop_count,
            failure_policy,
            pass_through,
            optimize_order,
            acceptance_radius_m,
            max_speed_mps,
            task_id,
            client_id,
        ):
            del waypoints, loop_mode, loop_count, failure_policy, pass_through
            del optimize_order, acceptance_radius_m, max_speed_mps, client_id
            return {"accepted": True, "task_id": task_id}

    g_strict = GuideController(waypoints_client=_StrictGoClient())
    g_strict.start_guide("咖啡茶水间", mem, (4.0, 4.5, 0.48, 0.0), ts=12.0, failure_policy="retry")
    rec_s = g_strict.dispatch_waypoints()
    assert rec_s["accepted"] is True and rec_s["max_retries"] == 2





