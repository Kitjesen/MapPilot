"""Regression tests for GuideController waypoint order sync and terminal arrival."""

from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace
from typing import Any

from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.scene_memory import OnlineSceneMemory

OFFICE_META = (
    Path(__file__).resolve().parents[2]
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
    / "layout_metadata.json"
)


class _OrderSyncClient:
    """Minimal duck-typed waypoint client mimicking gateway preview and status."""

    def __init__(
        self,
        *,
        preview_order: list[int] | None = None,
        echo_input_on_ack: bool = True,
    ) -> None:
        self._preview_order = preview_order
        self._echo_input_on_ack = echo_input_on_ack
        self.sent_payloads: list[dict[str, Any]] = []
        self.status_payload: dict[str, Any] = {"mission": None}
        self.skips: list[str] = []

    def preview_route(self, waypoints: Any, **_: Any) -> dict[str, Any]:
        items = list(waypoints)
        out: dict[str, Any] = {"ok": True, "feasible": True, "total_distance_m": 42.0, "legs": []}
        if self._preview_order is not None:
            out["ordered_indices"] = list(self._preview_order)
        else:
            out["ordered_indices"] = list(range(len(items)))
        return out

    def go_waypoints(self, waypoints: Any, **_: Any) -> Any:
        self.sent_payloads = [dict(w) for w in waypoints]
        mission: dict[str, Any] = {}
        if self._echo_input_on_ack and self.sent_payloads:
            mission = {
                "state": "PLANNING",
                "current_index": 0,
                "current_waypoint_id": self.sent_payloads[0]["id"],
                "current_waypoint_label": self.sent_payloads[0]["label"],
                "waypoints": list(self.sent_payloads),
            }
        self.status_payload = {
            "mission": {
                "task_id": "wp-sync-1",
                "state": "EXECUTING",
            }
        }
        return SimpleNamespace(
            accepted=True,
            task_id="wp-sync-1",
            request_id="req-sync-1",
            reason="mission_started",
            raw={"accepted": True, "task_id": "wp-sync-1", "mission": mission},
        )

    def waypoints_status(self) -> dict[str, Any]:
        return self.status_payload

    def skip_waypoint(self, reason: str = "client_skip") -> Any:
        self.skips.append(reason)
        return SimpleNamespace(accepted=True, task_id="wp-sync-1", request_id="req-skip", reason=reason, raw={})


def _seed_office_memory() -> OnlineSceneMemory:
    mem = OnlineSceneMemory()
    if OFFICE_META.is_file():
        mem.seed_layout_metadata(OFFICE_META, ts=10.0)
        return mem
    mem.remember_place("静思阅览室", (12.3, 41.6, 0.0), room="library", ts=10.0)
    mem.remember_place("新星会议室", (36.0, 11.8, 0.0), room="meeting_room", ts=10.0)
    mem.remember_place("天际会议室", (25.5, 10.4, 0.0), room="meeting_room", ts=10.0)
    mem.remember_place("咖啡茶水间", (9.4, 24.8, 0.0), room="kitchen", ts=10.0)
    return mem


# Reproduce live blocked_skip_guide: optimize_order=True + skipped stop + SUCCEEDED.
def test_order_sync_skip_and_arrival() -> None:
    mem = _seed_office_memory()
    # Input order: 0=静思阅览室, 1=新星会议室, 2=天际会议室, 3=咖啡茶水间
    # Reordered by navd: 2=天际会议室 -> 1=新星会议室(skipped) -> 3=咖啡茶水间 -> 0=静思阅览室
    client = _OrderSyncClient(preview_order=[2, 1, 3, 0], echo_input_on_ack=True)
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        critic=ExecutionCritic(target_recede_m=0.35),
        waypoints_client=client,
    )
    start_pose = (12.2, 8.8, 0.48, 0.0)
    state = guide.start_tour(
        [
            {"destination": "静思阅览室", "pass_through": False},
            {"destination": "新星会议室", "pass_through": False},
            {"destination": "天际会议室", "pass_through": True},
            {"destination": "咖啡茶水间", "pass_through": True},
        ],
        mem,
        start_pose,
        failure_policy="skip",
        optimize_order=True,
        ts=100.0,
    )
    receipt = guide.dispatch_waypoints(body_z_offset=0.45, preview=True)
    assert receipt["accepted"] is True
    assert [wp.label for wp in state.waypoints] == [
        "天际会议室",
        "新星会议室",
        "咖啡茶水间",
        "静思阅览室",
    ]
    assert state.anchor.label == "静思阅览室"

    wp_by_label = {w["label"]: w for w in client.sent_payloads}
    navd_wps = [
        wp_by_label["天际会议室"],
        wp_by_label["新星会议室"],
        wp_by_label["咖啡茶水间"],
        wp_by_label["静思阅览室"],
    ]

    # Gateway initial PLANNING echo still holds input order; preview order must stick.
    guide.sync_waypoint_status(
        {
            "state": "PLANNING",
            "current_index": 0,
            "current_waypoint_id": client.sent_payloads[0]["id"],
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
            "waypoints": list(client.sent_payloads),
        },
        robot_pose=start_pose,
        ts=101.0,
    )
    assert state.waypoint_idx == 0
    assert state.waypoints[0].label == "天际会议室"

    # Leg 0: walk toward 天际会议室 (25.5, 10.4).
    for step_t, pose in ((102.0, (18.0, 9.5, 0.48, 0.1)), (104.0, (25.4, 10.4, 0.48, 0.05))):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "current_index": 0,
                "current_waypoint_id": navd_wps[0]["id"],
                "completed_waypoints": 0,
                "skipped_waypoints": 0,
                "waypoints": navd_wps,
            },
            robot_pose=pose,
            ts=step_t,
        )
        guide.step_escort(pose, ts=step_t, memory=mem)

    # Leg 1 skipped (新星会议室 blocked); navd advances to 咖啡茶水间 (idx 2).
    for step_t, pose in (
        (106.0, (24.0, 12.5, 0.48, 2.2)),
        (108.0, (16.5, 18.0, 0.48, 2.3)),
        (110.0, (9.5, 24.7, 0.48, 2.3)),
    ):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "current_index": 2,
                "current_waypoint_id": navd_wps[2]["id"],
                "completed_waypoints": 1,
                "skipped_waypoints": 1,
                "waypoints": navd_wps,
            },
            robot_pose=pose,
            ts=step_t,
        )
        guide.step_escort(pose, ts=step_t, memory=mem)

    # Leg 3: navd advances to 静思阅览室 (idx 3) and completes with SUCCEEDED.
    for step_t, pose in ((112.0, (10.8, 33.2, 0.48, 1.4)), (114.0, (12.3, 41.5, 0.48, 1.4))):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "current_index": 3,
                "current_waypoint_id": navd_wps[3]["id"],
                "completed_waypoints": 2,
                "skipped_waypoints": 1,
                "waypoints": navd_wps,
            },
            robot_pose=pose,
            ts=step_t,
        )
        guide.step_escort(pose, ts=step_t, memory=mem)

    done = guide.sync_waypoint_status(
        {
            "state": "SUCCEEDED",
            "current_index": 3,
            "current_waypoint_id": navd_wps[3]["id"],
            "completed_waypoints": 3,
            "skipped_waypoints": 1,
            "waypoints": navd_wps,
        },
        robot_pose=(12.3, 41.6, 0.48, 1.5),
        ts=116.0,
    )

    receding = [a for a in state.critic_alerts if a.kind == "target_receding"]
    assert receding == []
    assert done["stage"] == "arrived"
    assert state.anchor.label == "静思阅览室"
    arrival_cues = [c for c in state.cues if c.kind == "arrival"]
    assert arrival_cues and arrival_cues[-1].text == "已到达静思阅览室。"


# Match by current_waypoint_id even when mission omits the waypoints list and preview=False.
def test_sync_by_id_without_list() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient(preview_order=None, echo_input_on_ack=False)
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        critic=ExecutionCritic(target_recede_m=0.35),
        waypoints_client=client,
    )
    state = guide.start_tour(
        ["静思阅览室", "新星会议室", "天际会议室", "咖啡茶水间"],
        mem,
        (12.2, 8.8, 0.48, 0.0),
        failure_policy="skip",
        optimize_order=True,
        ts=200.0,
    )
    guide.dispatch_waypoints(preview=False)
    by_lbl = {w["label"]: w["id"] for w in client.sent_payloads}

    # navd reports current_index=0 for 天际会议室 (which is input idx 2).
    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 0,
            "current_waypoint_id": by_lbl["天际会议室"],
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
        },
        robot_pose=(18.5, 9.6, 0.48, 0.1),
        ts=202.0,
    )
    assert state.waypoint_idx == 2
    guide.step_escort((25.5, 10.4, 0.48, 0.0), ts=204.0, memory=mem)

    # Skip 新星会议室 -> 咖啡茶水间 (input idx 3, mission current_index=2).
    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 2,
            "current_waypoint_id": by_lbl["咖啡茶水间"],
            "completed_waypoints": 1,
            "skipped_waypoints": 1,
        },
        robot_pose=(16.0, 18.0, 0.48, 2.3),
        ts=206.0,
    )
    assert state.waypoint_idx == 3
    guide.step_escort((9.4, 24.8, 0.48, 2.2), ts=208.0, memory=mem)

    # Final stop 静思阅览室 (input idx 0, mission current_index=3).
    guide.sync_waypoint_status(
        {
            "state": "SUCCEEDED",
            "current_index": 3,
            "current_waypoint_id": by_lbl["静思阅览室"],
            "completed_waypoints": 3,
            "skipped_waypoints": 1,
        },
        robot_pose=(12.3, 41.6, 0.48, 1.5),
        ts=212.0,
    )
    assert [a for a in state.critic_alerts if a.kind == "target_receding"] == []
    assert state.anchor.label == "静思阅览室"
    assert state.cues[-1].text == "已到达静思阅览室。"


# Do not advance state.waypoint_idx in step_escort ahead of navd when mission is active.
def test_step_escort_defers_to_navd() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient()
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=client,
        arrival_radius_m=1.2,
    )
    state = guide.start_tour(["天际会议室", "咖啡茶水间"], mem, (24.5, 10.4, 0.48, 0.0), ts=300.0)
    guide.dispatch_waypoints(preview=False)
    assert state.waypoint_mission_active is True

    # Robot enters arrival_radius_m of stop 0, but navd has not yet reported transition.
    guide.step_escort((25.5, 10.4, 0.48, 0.0), ts=301.0, memory=mem)
    assert state.waypoint_idx == 0

    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 1,
            "current_waypoint_id": client.sent_payloads[1]["id"],
            "completed_waypoints": 1,
            "skipped_waypoints": 0,
        },
        robot_pose=(25.5, 10.4, 0.48, 2.0),
        ts=302.0,
    )
    assert state.waypoint_idx == 1


# Verify mark_arrived aligns state.anchor to the active executed waypoint even if called directly.
def test_mark_arrived_uses_final_stop() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient()
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=client,
    )
    state = guide.start_tour(["天际会议室", "咖啡茶水间"], mem, (12.2, 8.8, 0.48, 0.0), ts=400.0)
    guide.dispatch_waypoints(preview=False)
    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 0,
            "current_waypoint_id": client.sent_payloads[0]["id"],
            "completed_waypoints": 0,
            "skipped_waypoints": 0,
        },
        robot_pose=(25.5, 10.4, 0.48, 0.0),
        ts=402.0,
    )
    cue = guide.mark_arrived((25.5, 10.4, 0.48, 0.0), confirmed=True, ts=403.0)
    assert state.anchor.label == "天际会议室"
    assert cue is not None and cue.text == "已到达天际会议室。"


# Repeated ordered_indices sync stays idempotent and return_home narrates home arrival.
def test_repeated_sync_is_idempotent() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient()
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        waypoints_client=client,
    )
    state = guide.start_tour(
        ["静思阅览室", "天际会议室", "咖啡茶水间"],
        mem,
        (12.2, 8.8, 0.48, 0.0),
        loop_mode="return_home",
        optimize_order=True,
        ts=500.0,
    )
    guide.dispatch_waypoints(preview=False)
    by_lbl = {w["label"]: w["id"] for w in client.sent_payloads}

    for ts_val in (501.0, 502.0):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "ordered_indices": [1, 2, 0],
                "current_index": 0,
                "current_waypoint_id": by_lbl["天际会议室"],
                "completed_waypoints": 0,
                "skipped_waypoints": 0,
            },
            robot_pose=(18.0, 9.5, 0.48, 0.0),
            ts=ts_val,
        )
    assert [wp.label for wp in state.waypoints] == ["天际会议室", "咖啡茶水间", "静思阅览室"]

    done = guide.sync_waypoint_status(
        {
            "state": "SUCCEEDED",
            "returning_home": True,
            "current_waypoint_id": "home",
            "current_waypoint_label": "起点返航",
            "completed_waypoints": 4,
            "skipped_waypoints": 0,
        },
        robot_pose=(12.2, 8.8, 0.48, 0.0),
        ts=520.0,
    )
    assert done["stage"] == "arrived"
    assert state.cues[-1].text == "已到达起点返航。"
    assert json.loads(json.dumps(state.to_dict()))["anchor"]["label"] == "起点返航"


# Defer critic binding across >4m doorways/walls, then keep bound target active if receding past 4m.
def test_critic_horizon_defer() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient(preview_order=[2, 1, 3, 0], echo_input_on_ack=True)
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        critic=ExecutionCritic(target_recede_m=0.35),
        waypoints_client=client,
    )
    state = guide.start_tour(
        ["静思阅览室", "新星会议室", "天际会议室", "咖啡茶水间"],
        mem,
        (12.2, 8.8, 0.48, 0.0),
        failure_policy="skip",
        optimize_order=True,
        ts=600.0,
    )
    guide.dispatch_waypoints(preview=True)
    wp_by_label = {w["label"]: w for w in client.sent_payloads}
    navd_wps = [
        wp_by_label["天际会议室"],
        wp_by_label["新星会议室"],
        wp_by_label["咖啡茶水间"],
        wp_by_label["静思阅览室"],
    ]

    # Switching to 新星会议室 (36.0, 11.8) while exiting 天际会议室 doorway >4m away must clear target.
    for step_t, pose in (
        (610.0, (26.91, 12.09, 0.48, 1.5)),
        (611.0, (26.52, 12.90, 0.48, 2.0)),
        (612.0, (26.25, 13.54, 0.48, 2.1)),
    ):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "current_index": 1,
                "current_waypoint_id": navd_wps[1]["id"],
                "completed_waypoints": 1,
                "skipped_waypoints": 0,
                "waypoints": navd_wps,
            },
            robot_pose=pose,
            ts=step_t,
        )
        guide.step_escort(pose, ts=step_t, memory=mem)
    assert [a for a in state.critic_alerts if a.kind == "target_receding"] == []

    # Entering <=4m binds target; receding back >4m still triggers target_receding.
    guide.step_escort((33.0, 11.8, 0.48, 0.0), ts=613.0, memory=mem)
    res_recede = guide.step_escort((31.2, 11.8, 0.48, 0.0), ts=614.0, memory=mem)
    assert any(a["kind"] == "target_receding" for a in res_recede["alerts"])


# Guard auto-skip: far doorway stalls require 2 hits; cascading skips at same spot are blocked.
def test_skip_guard_far_and_cascade() -> None:
    mem = _seed_office_memory()
    client = _OrderSyncClient(preview_order=[2, 1, 3, 0], echo_input_on_ack=True)
    guide = GuideController(
        narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
        critic=ExecutionCritic(target_recede_m=0.35),
        metacognition=MetacognitiveMonitor(stall_window_s=8.0, min_progress_m=0.30),
        waypoints_client=client,
    )
    guide.start_tour(
        ["静思阅览室", "新星会议室", "天际会议室", "咖啡茶水间"],
        mem,
        (12.2, 8.8, 0.48, 0.0),
        failure_policy="skip",
        optimize_order=True,
        ts=700.0,
    )
    guide.dispatch_waypoints(preview=True)
    wp_by_label = {w["label"]: w for w in client.sent_payloads}
    navd_wps = [
        wp_by_label["天际会议室"],
        wp_by_label["新星会议室"],
        wp_by_label["咖啡茶水间"],
        wp_by_label["静思阅览室"],
    ]

    # 1) Rotating 9.1m away inside 天际会议室 doorway: single 8s stall must NOT skip 新星会议室.
    doorway_pose = (26.92, 12.87, 0.48, 1.5)
    for t_val in (710.0, 719.0):
        guide.sync_waypoint_status(
            {
                "state": "EXECUTING",
                "current_index": 1,
                "current_waypoint_id": navd_wps[1]["id"],
                "completed_waypoints": 1,
                "skipped_waypoints": 0,
                "waypoints": navd_wps,
            },
            robot_pose=doorway_pose,
            ts=t_val,
        )
        guide.step_escort(doorway_pose, ts=t_val, memory=mem)
    assert client.skips == []

    # Repeated stall on the same far target (2nd hit) allows fallback skip.
    guide.step_escort(doorway_pose, ts=728.0, memory=mem)
    assert len(client.skips) == 1

    # 2) Immediate next-waypoint stall at same spot (<1.5m moved, <15s) must NOT cascade-skip 咖啡茶水间.
    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 2,
            "current_waypoint_id": navd_wps[2]["id"],
            "completed_waypoints": 1,
            "skipped_waypoints": 1,
            "waypoints": navd_wps,
        },
        robot_pose=(26.90, 12.89, 0.48, 2.0),
        ts=736.5,
    )
    guide.step_escort((26.90, 12.89, 0.48, 2.0), ts=736.5, memory=mem)
    assert len(client.skips) == 1

    # 3) Near-target stall (<=5m, e.g. 2.67m from 新星会议室 barricade) after moving >=1.5m skips immediately.
    guide.sync_waypoint_status(
        {
            "state": "EXECUTING",
            "current_index": 1,
            "current_waypoint_id": navd_wps[1]["id"],
            "completed_waypoints": 1,
            "skipped_waypoints": 0,
            "waypoints": navd_wps,
        },
        robot_pose=(33.5, 12.8, 0.48, 0.0),
        ts=750.0,
    )
    guide.step_escort((33.5, 12.8, 0.48, 0.0), ts=750.0, memory=mem)
    guide.step_escort((33.5, 12.8, 0.48, 0.0), ts=759.0, memory=mem)
    assert len(client.skips) == 2

