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
