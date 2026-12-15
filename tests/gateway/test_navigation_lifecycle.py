from __future__ import annotations

import time
from threading import RLock

import pytest

from gateway.navigation.status import handle_navigation_goal_status
from gateway.navigation.tasks import (
    query_navigation_goal_status,
    query_navigation_task_status,
)
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus


class _Gateway:
    def __init__(self) -> None:
        self._state_lock = RLock()
        self._navigation_goal_status_sequences: dict[str, int] = {}
        self._navigation_goal_status_by_task: dict[str, dict] = {}
        self._navigation_goal_status_by_request: dict[str, dict] = {}
        self._latest_navigation_goal_status: dict | None = None
        self._agent_task_bindings = {}
        self._agent_request_bindings = {}
        self.events: list[dict] = []

    def push_event(self, event: dict) -> None:
        self.events.append(event)


class _DurableGoals:
    def __init__(self, record: dict | None) -> None:
        self.record = record
        self.queries: list[str] = []

    def get_task(self, task_id: str) -> dict | None:
        self.queries.append(task_id)
        return self.record


def _status(
    *,
    sequence: int,
    task_id: str = "navigation-task-1",
    request_id: str = "goal-1",
    state: NavigationGoalState = NavigationGoalState.PATH_ACTIVE,
) -> NavigationGoalStatus:
    return NavigationGoalStatus(
        ts=42.0 + sequence,
        frame_id="map",
        boot_id="navd-boot",
        sequence=sequence,
        task_id=task_id,
        request_id=request_id,
        state=int(state),
        goal_epoch=3,
    )


def test_gateway_retains_terminal_status_by_request() -> None:
    gateway = _Gateway()

    handle_navigation_goal_status(gateway, _status(sequence=1))
    handle_navigation_goal_status(
        gateway,
        _status(sequence=2, state=NavigationGoalState.REACHED),
    )

    result = query_navigation_goal_status(gateway, "goal-1")

    assert result["found"] is True
    assert result["status"]["state_name"] == "SUCCESS"
    assert result["status"]["lifecycle_state_name"] == "SUCCESS"
    assert result["status"]["phase"] == "REACHED"
    assert result["status"]["terminal"] is True


def test_bound_agent_run_receives_navigation_status_and_terminal_activity() -> None:
    gateway = _Gateway()
    gateway._agent_task_bindings["navigation-task-1"] = {
        "run_id": "agent-run-1",
        "conversation_id": "conversation-1",
        "turn_id": "turn-1",
        "kind": "navigation",
    }

    handle_navigation_goal_status(gateway, _status(sequence=1))
    handle_navigation_goal_status(
        gateway,
        _status(sequence=2, state=NavigationGoalState.REACHED),
    )

    activities = [event for event in gateway.events if event.get("type") == "agent_message"]
    assert [event["metadata"]["activity_state"] for event in activities] == ["running", "completed"]
    assert all(event["run_id"] == "agent-run-1" for event in activities)
    assert all(event["conversation_id"] == "conversation-1" and event["turn_id"] == "turn-1" for event in activities)
    assert activities[-1]["metadata"]["native"]["lifecycle_state_name"] == "SUCCESS"


def test_bound_activity_uses_conversation_store_sequence_and_revision() -> None:
    gateway = _Gateway()
    stored: list[dict] = []

    class _Store:
        def append(self, *args, **kwargs):
            stored.append({"args": args, "kwargs": kwargs})
            return {
                "conversation_id": args[0], "id": kwargs["message_id"], "seq": 17,
                "revision": 1, "role": args[2], "text": args[3], "turn_id": args[1],
                "run_id": kwargs["run_id"], "kind": kwargs["kind"], "created_at": 42.0,
                "metadata": kwargs["metadata"],
            }

    class _Agent:
        def _conversation_store(self):
            return _Store()

    gateway._all_modules = {"AgentPlannerModule": _Agent()}
    gateway._agent_task_bindings["navigation-task-1"] = {
        "run_id": "agent-run-1", "conversation_id": "conversation-1", "turn_id": "turn-1",
        "kind": "navigation",
    }

    handle_navigation_goal_status(gateway, _status(sequence=1))

    event = next(item for item in gateway.events if item["type"] == "agent_message")
    assert stored and event["seq"] == 17 and event["revision"] == 1
    assert event["conversation_id"] == "conversation-1" and event["turn_id"] == "turn-1"


def test_gateway_retains_terminal_status_by_stable_task_identity() -> None:
    gateway = _Gateway()

    handle_navigation_goal_status(gateway, _status(sequence=1))
    handle_navigation_goal_status(
        gateway,
        _status(sequence=2, state=NavigationGoalState.REACHED),
    )

    result = query_navigation_task_status(gateway, "navigation-task-1")

    assert result["found"] is True
    assert result["task_id"] == "navigation-task-1"
    assert result["status"]["task_id"] == "navigation-task-1"
    assert result["status"]["request_id"] == "goal-1"
    assert result["status"]["state_name"] == "SUCCESS"
    assert result["status"]["phase"] == "REACHED"
    assert result["status"]["terminal"] is True


def test_gateway_deduplicates_replayed_goal_status_sequence() -> None:
    gateway = _Gateway()

    handle_navigation_goal_status(gateway, _status(sequence=2))
    handle_navigation_goal_status(
        gateway,
        _status(sequence=1, state=NavigationGoalState.REACHED),
    )

    result = query_navigation_goal_status(gateway, "goal-1")

    assert result["status"]["state_name"] == "EXECUTING"
    assert result["status"]["phase"] == "PATH_ACTIVE"
    assert gateway._navigation_goal_status_sequences == {"navd-boot": 2}


def test_goal_status_update_publishes_only_unified_navigation_event() -> None:
    from gateway.gateway_module import GatewayModule

    gateway = GatewayModule()
    gateway._session_mode = "navigating"
    events: list[dict] = []
    gateway.push_event = events.append
    with gateway._state_lock:
        gateway._odom = {"x": 0.0, "y": 0.0, "vx": 0.0, "wz": 0.0}
        gateway._localization_status = {"state": "TRACKING", "pose_fresh": True}
        gateway._navigation_state = {
            "ts": time.time(),
            "boot_id": "navd-boot",
            "lifecycle_state_name": "EXECUTING",
            "active_task_id": "navigation-task-1",
            "active_request_id": "goal-1",
            "authority": "autonomy",
        }

    handle_navigation_goal_status(gateway, _status(sequence=1))

    assert [event["type"] for event in events] == ["navigation_status"]
    assert events[0]["data"]["schema_version"] == 3
    assert events[0]["data"]["task"] == {
        "state": "EXECUTING",
        "task_id": "navigation-task-1",
        "reason": "",
    }


def test_gateway_goal_status_query_is_read_only_and_explicit_when_unknown() -> None:
    gateway = _Gateway()

    missing = query_navigation_goal_status(gateway, "goal-missing")
    invalid = query_navigation_goal_status(gateway, " ")

    assert missing["found"] is False
    assert missing["reason"] == "request_status_unknown"
    assert invalid["found"] is False
    assert invalid["reason"] == "request_id_required"


@pytest.mark.parametrize(
    ("native_state", "public_state", "terminal"),
    [
        (NavigationGoalState.PLANNING, "PLANNING", False),
        (NavigationGoalState.PATH_ACTIVE, "EXECUTING", False),
        (NavigationGoalState.PAUSED, "PAUSED", False),
        (NavigationGoalState.REACHED, "SUCCESS", True),
        (NavigationGoalState.FAILED, "FAILED", True),
        (NavigationGoalState.CANCELLED, "CANCELLED", True),
    ],
)
def test_gateway_exposes_only_canonical_task_lifecycle_states(
    native_state: NavigationGoalState,
    public_state: str,
    terminal: bool,
) -> None:
    gateway = _Gateway()

    handle_navigation_goal_status(
        gateway,
        _status(sequence=1, state=native_state),
    )

    result = query_navigation_task_status(gateway, "navigation-task-1")
    status = result["status"]
    assert status["state_name"] == public_state
    assert status["lifecycle_state_name"] == public_state
    assert status["phase"] == native_state.name
    assert status["native_state"] == int(native_state)
    assert status["terminal"] is terminal
    assert status["task_id"] == "navigation-task-1"
    assert status["request_id"] == "goal-1"


def test_gateway_rejects_unknown_task_phase_instead_of_publishing_an_eighth_state() -> None:
    gateway = _Gateway()
    payload = _status(sequence=1).to_dict()
    payload["state_name"] = "WAITING_FOR_SOMETHING"

    handle_navigation_goal_status(gateway, payload)

    assert query_navigation_task_status(gateway, "navigation-task-1")["found"] is False
    assert gateway.events == []


def test_task_query_falls_back_to_retained_native_status_without_mutating_live_state() -> None:
    gateway = _Gateway()
    goals = _DurableGoals(
        {
            "task_id": "navigation-task-1",
            "evidence_status": "retained",
            "last_goal_status": _status(
                sequence=9,
                state=NavigationGoalState.REACHED,
            ).to_dict(),
        }
    )
    gateway._goals = goals

    result = query_navigation_task_status(gateway, "navigation-task-1")

    assert result["found"] is True
    assert result["source"] == "durable_native_goal_status"
    assert result["evidence_status"] == "retained"
    assert result["status"]["state_name"] == "SUCCESS"
    assert result["status"]["phase"] == "REACHED"
    assert goals.queries == ["navigation-task-1"]
    assert gateway._navigation_goal_status_by_task == {}
    assert gateway.events == []


def test_task_query_never_infers_terminal_state_from_ledger_summary() -> None:
    gateway = _Gateway()
    goals = _DurableGoals(
        {
            "task_id": "navigation-task-1",
            "state": "reached",
            "terminal": True,
            "evidence_status": "retained",
            "last_goal_status": None,
        }
    )
    gateway._goals = goals

    result = query_navigation_task_status(gateway, "navigation-task-1")

    assert result["found"] is False
    assert result["source"] == "durable_task_ledger"
    assert result["reason"] == "native_task_status_not_observed"
    assert result["status"] is None
    assert gateway.events == []


# Omitted z resolves to live odom.z, while explicit z=0.0 is preserved.
def test_omitted_z_uses_live_odom() -> None:
    from types import SimpleNamespace

    from gateway.navigation.goals import construct_goal_from_request, resolve_goal_z
    from gateway.schemas import ClickNavRequest, GoalRequest, PlanPreviewRequest

    gw = SimpleNamespace(_odom={"z": 1.42})
    assert resolve_goal_z(gw, None) == pytest.approx(1.42)
    assert resolve_goal_z(gw, 0.0) == 0.0
    assert resolve_goal_z(SimpleNamespace(_odom=None), None) == 0.0

    for cls in (GoalRequest, ClickNavRequest):
        omitted = cls(x=1.0, y=2.0)
        assert omitted.z is None
        assert construct_goal_from_request(omitted, gw=gw).z == pytest.approx(1.42)
        explicit = cls(x=1.0, y=2.0, z=0.0)
        assert construct_goal_from_request(explicit, gw=gw).z == 0.0

    preview = PlanPreviewRequest(x=1.0, y=2.0)
    assert preview.z is None
