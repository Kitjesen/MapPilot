"""Four-stage companion guide controller with escort pacing and critic feedback."""

from __future__ import annotations

import inspect
import math
import re
import time
import uuid
from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any

from decision.semantic_navigation.agentic_harness import LocalNavigationScout
from decision.semantic_navigation.execution_critic import CriticAlert, ExecutionCritic
from decision.semantic_navigation.metacognition import MetacognitiveDiagnosis, MetacognitiveMonitor
from decision.semantic_navigation.narration import NarrationCue, NarrationRouter
from decision.semantic_navigation.query import parse_object_query, parse_relation_filter

_FIND_SPLIT_RE = re.compile(r"(?:去找|去拿|去看看|帮我找|找一下|find\s+)", re.IGNORECASE)
_ROOM_PREFIX_RE = re.compile(r"^(?:请|麻烦|带我去|带我到|领我去|去|到|前往|go\s+to\s+|take\s+me\s+to\s+)", re.IGNORECASE)
_CRITIC_BIND_RADIUS_M = 4.0
_AUTO_SKIP_NEAR_M = 5.0
_AUTO_SKIP_CASCADE_MOVE_M = 1.5
_AUTO_SKIP_CASCADE_S = 15.0


def _facing_yaw(from_xy: tuple[float, float], to_xy: tuple[float, float]) -> float:
    dx = float(to_xy[0]) - float(from_xy[0])
    dy = float(to_xy[1]) - float(from_xy[1])
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return 0.0
    return math.atan2(dy, dx)


def _extract_target_text(destination: str) -> tuple[str, str]:
    """Split a guide phrase into optional `(place_hint, object_hint)`."""
    raw = str(destination or "").strip(" \t，。！？,.!?")
    if not raw:
        return "", ""
    parts = _FIND_SPLIT_RE.split(raw, maxsplit=1)
    if len(parts) == 2:
        place = _ROOM_PREFIX_RE.sub("", parts[0]).strip()
        obj = parts[1].strip()
        return place, obj
    stripped = _ROOM_PREFIX_RE.sub("", raw).strip()
    return stripped, ""


@dataclass(frozen=True, slots=True)
class GuideAnchor:
    """Resolved guide destination from PlaceForest, ObjectMemory, or fallback search."""

    kind: str
    label: str
    target_xyz: tuple[float, float, float] | None
    arrival_yaw: float
    room: str = ""
    site: str = ""
    snapshot_id: str = ""
    needs_verification: bool = False
    source: str = ""
    place_id: str = ""
    clarity_score: float = 1.0
    status: str = "resolved_exact"
    matched_constraints: tuple[str, ...] = ()
    missing_constraints: tuple[str, ...] = ()
    needs_clarification: bool = False
    clarification: dict[str, Any] | None = None
    alternatives: tuple[dict[str, Any], ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "label": self.label,
            "target_xyz": [round(float(v), 3) for v in self.target_xyz] if self.target_xyz else None,
            "arrival_yaw": round(float(self.arrival_yaw), 4),
            "room": self.room,
            "site": self.site,
            "snapshot_id": self.snapshot_id,
            "needs_verification": self.needs_verification,
            "source": self.source,
            "place_id": self.place_id,
            "clarity_score": round(float(self.clarity_score), 3),
            "status": self.status,
            "matched_constraints": list(self.matched_constraints),
            "missing_constraints": list(self.missing_constraints),
            "needs_clarification": self.needs_clarification,
            "clarification": self.clarification,
            "alternatives": list(self.alternatives),
        }


@dataclass(frozen=True, slots=True)
class GuideWaypoint:
    """One segmented topological waypoint along a guide route."""

    x: float
    y: float
    z: float
    yaw: float
    label: str
    place_id: str = ""
    waypoint_id: str = ""
    pass_through: bool = True
    dwell_s: float = 0.0
    acceptance_radius_m: float | None = None
    max_speed_mps: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "x": round(float(self.x), 3),
            "y": round(float(self.y), 3),
            "z": round(float(self.z), 3),
            "yaw": round(float(self.yaw), 4),
            "label": self.label,
            "place_id": self.place_id,
            "waypoint_id": self.waypoint_id,
            "pass_through": bool(self.pass_through),
            "dwell_s": round(float(self.dwell_s), 2),
            "acceptance_radius_m": self.acceptance_radius_m,
            "max_speed_mps": self.max_speed_mps,
        }

    def to_nav_payload(
        self,
        *,
        body_z_offset: float = 0.0,
        default_radius_m: float | None = None,
        default_speed_mps: float | None = None,
    ) -> dict[str, Any]:
        """Convert to a gateway/SDK waypoint dict; omit yaw on pass-through points."""
        payload: dict[str, Any] = {
            "id": self.waypoint_id or self.place_id or self.label or "wp",
            "label": self.label,
            "x": float(self.x),
            "y": float(self.y),
            "z": float(self.z) + float(body_z_offset),
            "pass_through": bool(self.pass_through),
            "dwell_s": max(0.0, float(self.dwell_s)),
        }
        if not self.pass_through:
            payload["yaw"] = float(self.yaw)
        eff_radius = self.acceptance_radius_m if self.acceptance_radius_m is not None else default_radius_m
        if eff_radius is not None:
            payload["acceptance_radius_m"] = float(eff_radius)
        eff_speed = self.max_speed_mps if self.max_speed_mps is not None else default_speed_mps
        if eff_speed is not None:
            payload["max_speed_mps"] = float(eff_speed)
        return payload


def _wp_id(wp: GuideWaypoint) -> str:
    """Return the canonical waypoint identifier sent to gateway/navd."""
    return str(wp.waypoint_id or wp.place_id or wp.label or "wp")


def _extract_cmd_receipt(res: Any) -> dict[str, Any]:
    """Normalize either a CommandResult object or plain dict into a uniform receipt dict."""
    if isinstance(res, dict):
        raw = res.get("raw") if isinstance(res.get("raw"), dict) else res
        return {
            "accepted": bool(res.get("accepted", res.get("success", False))),
            "task_id": str(res.get("task_id") or raw.get("task_id") or "").strip(),
            "request_id": str(res.get("request_id") or raw.get("request_id") or "").strip(),
            "reason": str(res.get("reason") or raw.get("reason") or res.get("error") or raw.get("error") or "").strip(),
            "raw": raw,
        }
    raw = getattr(res, "raw", None)
    raw_dict = dict(raw) if isinstance(raw, dict) else {}
    for k in ("stop_confirmed", "stopped", "state", "error", "detail"):
        if k not in raw_dict and hasattr(res, k):
            raw_dict[k] = getattr(res, k)
    return {
        "accepted": bool(getattr(res, "accepted", False)),
        "task_id": str(getattr(res, "task_id", "") or raw_dict.get("task_id") or "").strip(),
        "request_id": str(getattr(res, "request_id", "") or raw_dict.get("request_id") or "").strip(),
        "reason": str(getattr(res, "reason", "") or raw_dict.get("reason") or raw_dict.get("error") or "").strip(),
        "raw": raw_dict,
    }


_UNKNOWN_DISPATCH_MARKERS = (
    "robot not reachable",
    "timed out",
    "timeout",
    "connectionerror",
    "connection error",
    "connection aborted",
    "connection reset",
    "broken pipe",
    "remote end closed",
    "remotedisconnected",
    "transport",
    "incomplete read",
    "read error",
)


def _is_unknown_dispatch_receipt(receipt: dict[str, Any]) -> bool:
    """Return True when go_waypoints failed with an ambiguous transport or timeout error."""
    if receipt.get("accepted"):
        return False
    raw = receipt.get("raw") if isinstance(receipt.get("raw"), dict) else {}
    blob = " ".join(
        str(val or "").strip().lower()
        for val in (receipt.get("reason"), raw.get("reason"), raw.get("error"), raw.get("detail"))
        if val
    )
    return any(marker in blob for marker in _UNKNOWN_DISPATCH_MARKERS)


def _extract_stop_confirmed(primary: dict[str, Any], secondary: dict[str, Any] | None = None) -> bool | None:
    """Extract affirmative or negative stop_confirmed/stopped flag; return None if absent."""
    sec = secondary if isinstance(secondary, dict) else {}
    for container in (primary, sec):
        for key in ("stop_confirmed", "stopped"):
            if key in container:
                val = container.get(key)
                if val is True:
                    return True
                if val is False:
                    return False
    return None


def _stopped_in_receipt(receipt: dict[str, Any]) -> bool:
    if not receipt.get("accepted"):
        return False
    raw = receipt.get("raw") if isinstance(receipt.get("raw"), dict) else {}
    mission = raw.get("mission") if isinstance(raw.get("mission"), dict) else raw
    raw_state = str(mission.get("state") or raw.get("state") or "").strip().upper()
    sc = _extract_stop_confirmed(raw, mission)
    if sc is False or raw_state in {"RUNNING", "PAUSED", "CANCELLING", "CANCELING", "PENDING"}:
        return False
    return sc is True


@dataclass
class GuideState:
    """Mutable lifecycle state for one active or completed companion guide trip."""

    trip_id: str
    destination: str
    mode: str
    narration: bool
    stage: str
    anchor: GuideAnchor
    waypoints: list[GuideWaypoint] = field(default_factory=list)
    waypoint_idx: int = 0
    task_id: str = ""
    companion_distance_m: float | None = None
    speed_limit_mps: float | None = None
    paused_for_companion: bool = False
    critic_alerts: list[CriticAlert] = field(default_factory=list)
    cues: list[NarrationCue] = field(default_factory=list)
    arrival_framed: bool = False
    qa_turns: int = 0
    control_log: list[dict[str, Any]] = field(default_factory=list)
    loop_mode: str = "once"
    failure_policy: str = "stop"
    optimize_order: bool = False
    waypoint_mission_active: bool = False
    completed_waypoints: int = 0
    skipped_waypoints: int = 0
    native_hold: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "trip_id": self.trip_id,
            "destination": self.destination,
            "mode": self.mode,
            "narration": self.narration,
            "stage": self.stage,
            "task_id": self.task_id,
            "anchor": self.anchor.to_dict(),
            "waypoints": [wp.to_dict() for wp in self.waypoints],
            "waypoint_idx": self.waypoint_idx,
            "companion_distance_m": self.companion_distance_m,
            "speed_limit_mps": self.speed_limit_mps,
            "paused_for_companion": self.paused_for_companion,
            "arrival_framed": self.arrival_framed,
            "qa_turns": self.qa_turns,
            "loop_mode": self.loop_mode,
            "failure_policy": self.failure_policy,
            "optimize_order": self.optimize_order,
            "waypoint_mission_active": self.waypoint_mission_active,
            "completed_waypoints": self.completed_waypoints,
            "skipped_waypoints": self.skipped_waypoints,
            "native_hold": self.native_hold,
            "critic_alerts": [
                {"kind": a.kind, "reason": a.reason, "entity_id": a.entity_id, "metrics": a.metrics}
                for a in self.critic_alerts
            ],
            "cues": [c.to_dict() for c in self.cues],
            "control_log": list(self.control_log),
        }


class GuideController:
    """Coordinates anchoring, segmented escort pacing, narration, critic, and framing."""

    def __init__(
        self,
        *,
        narration_router: NarrationRouter | None = None,
        critic: ExecutionCritic | None = None,
        metacognition: MetacognitiveMonitor | None = None,
        scout: LocalNavigationScout | None = None,
        pause_fn: Callable[[str, str], Any] | None = None,
        resume_fn: Callable[[str, str], Any] | None = None,
        speed_fn: Callable[[str, float, str], Any] | None = None,
        cancel_fn: Callable[[str, str], Any] | None = None,
        retarget_fn: Callable[[tuple[float, float], str], Any] | None = None,
        on_cancel_requested: Callable[[str], None] | None = None,
        waypoints_client: Any | None = None,
        escort_pause_m: float = 3.2,
        escort_slow_m: float = 2.0,
        escort_resume_m: float = 1.6,
        slow_speed_mps: float = 0.45,
        normal_speed_mps: float = 0.85,
        arrival_radius_m: float = 0.95,
    ) -> None:
        self.narration = narration_router or NarrationRouter()
        self.critic = critic or ExecutionCritic()
        self.metacognition = metacognition or MetacognitiveMonitor()
        self.scout = scout or LocalNavigationScout()
        self._critic_bound_idx = -1
        self._critic_key: tuple[Any, ...] | None = None
        self._critic_pending = False
        self._stop_anchors: dict[str, GuideAnchor] = {}
        self._input_wps: list[GuideWaypoint] = []
        self._home_pose: tuple[float, float, float, float] | None = None
        self._last_pose: tuple[float, float, float, float] | None = None
        self._mission_synced = False
        self._returning_home = False
        self._home_entry_comp: int | None = None
        self._home_completed = False
        self._preview_ordered = False
        self._is_tour = False
        self._skip_key: tuple[int, str] | None = None
        self._skip_hits = 0
        self._last_skip_xy: tuple[float, float] | None = None
        self._last_skip_ts = -1e18
        self._block_hits_by_wp: dict[int, int] = {}
        self._retarget_hits_by_wp: dict[int, int] = {}
        self._cancel_pending_reason = ""
        self._blocked_stop_reason = ""
        self._cancel_retry_ts = -1e18
        self._pause_hold_seen = False
        self._pause_fn = pause_fn
        self._resume_fn = resume_fn
        self._speed_fn = speed_fn
        self._cancel_fn = cancel_fn
        self._retarget_fn = retarget_fn
        self._on_cancel_requested = on_cancel_requested
        self._waypoints_client = waypoints_client
        self._escort_pause_m = float(escort_pause_m)
        self._escort_slow_m = float(escort_slow_m)
        self._escort_resume_m = float(escort_resume_m)
        self._slow_speed_mps = float(slow_speed_mps)
        self._normal_speed_mps = float(normal_speed_mps)
        self._arrival_radius_m = float(arrival_radius_m)
        self.state: GuideState | None = None

    def bind_waypoints_client(self, client: Any | None) -> None:
        """Bind or replace the duck-typed multi-point navigation client."""
        self._waypoints_client = client

    @property
    def active(self) -> bool:
        return self.state is not None and self.state.stage not in {"arrived", "cancelled", "failed"}

    def bind_task_id(self, task_id: str) -> None:
        if self.state is not None:
            self.state.task_id = str(task_id or "").strip()

    def set_task_callbacks(
        self,
        *,
        pause_fn: Callable[[str, str], Any] | None = None,
        resume_fn: Callable[[str, str], Any] | None = None,
        speed_fn: Callable[[str, float, str], Any] | None = None,
        cancel_fn: Callable[[str, str], Any] | None = None,
        retarget_fn: Callable[[tuple[float, float], str], Any] | None = None,
    ) -> None:
        """Bind or replace optional task control callbacks."""
        if pause_fn is not None:
            self._pause_fn = pause_fn
        if resume_fn is not None:
            self._resume_fn = resume_fn
        if speed_fn is not None:
            self._speed_fn = speed_fn
        if cancel_fn is not None:
            self._cancel_fn = cancel_fn
        if retarget_fn is not None:
            self._retarget_fn = retarget_fn

    def set_native_hold(self, held: bool) -> None:
        """Suspend or resume trip stall monitoring across intentional navigation holds."""
        state = self.state
        if state is None:
            return
        want = bool(held)
        if want == state.native_hold:
            return
        state.native_hold = want
        if not want:
            self.metacognition.reset_trip()
            self.critic.clear_target()
            self._critic_key = None

    def _reset_trip_sync(
        self,
        *,
        is_tour: bool,
        robot_pose: tuple[float, float, float, float],
    ) -> None:
        pose = (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), float(robot_pose[3]))
        self._critic_bound_idx = -1
        self._critic_key = None
        self._critic_pending = False
        self._stop_anchors.clear()
        self._input_wps.clear()
        self._home_pose = pose
        self._last_pose = pose
        self._mission_synced = False
        self._returning_home = False
        self._home_entry_comp = None
        self._home_completed = False
        self._preview_ordered = False
        self._is_tour = is_tour
        self._skip_key = None
        self._skip_hits = 0
        self._last_skip_xy = None
        self._last_skip_ts = -1e18
        self._block_hits_by_wp.clear()
        self._retarget_hits_by_wp.clear()
        self._cancel_pending_reason = ""
        self._blocked_stop_reason = ""
        self._cancel_retry_ts = -1e18
        self._pause_hold_seen = False

    def _anchor_for_wp(self, wp: GuideWaypoint, fallback: GuideAnchor) -> GuideAnchor:
        cached = self._stop_anchors.get(_wp_id(wp))
        if cached is not None:
            return cached
        same_lbl = wp.label == fallback.label
        return GuideAnchor(
            kind="place" if wp.place_id else fallback.kind,
            label=wp.label or fallback.label,
            target_xyz=(float(wp.x), float(wp.y), float(wp.z)),
            arrival_yaw=float(wp.yaw),
            room=fallback.room if same_lbl else "",
            site=fallback.site if same_lbl else "",
            snapshot_id=fallback.snapshot_id if same_lbl else "",
            needs_verification=fallback.needs_verification if same_lbl else False,
            source=fallback.source,
            place_id=wp.place_id,
        )

    def _is_input_echo(self, payload: Any) -> bool:
        if not isinstance(payload, dict) or str(payload.get("state") or "").upper() != "PLANNING":
            return False
        raw_seq = payload.get("waypoints")
        if not isinstance(raw_seq, Sequence) or isinstance(raw_seq, (str, bytes)):
            return False
        ids = [
            str(w.get("id") or w.get("waypoint_id") or "").strip() if isinstance(w, dict) else str(w or "").strip()
            for w in raw_seq
        ]
        return ids == [_wp_id(w) for w in self._input_wps]

    def _commit_wp_order(self, state: GuideState, reordered: list[GuideWaypoint]) -> bool:
        if [_wp_id(w) for w in reordered] == [_wp_id(w) for w in state.waypoints]:
            return False
        state.waypoints = reordered
        state.anchor = self._anchor_for_wp(reordered[-1], state.anchor)
        if self._is_tour:
            state.destination = " -> ".join(wp.label for wp in reordered)
        self._critic_key = None
        self._critic_pending = False
        return True

    def _apply_order(self, state: GuideState, indices: Any) -> bool:
        if not isinstance(indices, Sequence) or isinstance(indices, (str, bytes)):
            return False
        base = self._input_wps or state.waypoints
        n = len(base)
        if n == 0 or len(indices) != n:
            return False
        try:
            order = [int(i) for i in indices]
        except (TypeError, ValueError):
            return False
        if set(order) != set(range(n)):
            return False
        return self._commit_wp_order(state, [base[i] for i in order])

    def _align_waypoints(self, state: GuideState, payload: Any) -> bool:
        if not isinstance(payload, dict):
            return False
        if self._apply_order(state, payload.get("ordered_indices")):
            return True
        raw_seq = payload.get("waypoints") or payload.get("waypoint_ids") or payload.get("ordered_waypoint_ids")
        if not isinstance(raw_seq, Sequence) or isinstance(raw_seq, (str, bytes)) or not raw_seq:
            return False
        target_ids: list[str] = []
        for item in raw_seq:
            if isinstance(item, dict):
                wid = str(item.get("id") or item.get("waypoint_id") or "").strip()
            else:
                wid = str(item or "").strip()
            if not wid:
                return False
            target_ids.append(wid)
        if target_ids == [_wp_id(w) for w in state.waypoints] or len(target_ids) != len(state.waypoints):
            return False
        pool: dict[str, deque[GuideWaypoint]] = {}
        for wp in state.waypoints:
            pool.setdefault(_wp_id(wp), deque()).append(wp)
        reordered: list[GuideWaypoint] = []
        for wid in target_ids:
            q = pool.get(wid)
            if not q:
                return False
            reordered.append(q.popleft())
        return self._commit_wp_order(state, reordered)

    def _peek_wp_idx(self, state: GuideState, mission: dict[str, Any]) -> int | None:
        if not state.waypoints:
            return None
        cur_id = str(mission.get("current_waypoint_id") or "").strip()
        raw_idx = mission.get("current_index")
        idx_cand: int | None = None
        if raw_idx is not None:
            try:
                idx_cand = max(0, min(len(state.waypoints) - 1, int(raw_idx)))
            except (TypeError, ValueError):
                idx_cand = None
        if cur_id:
            if idx_cand is not None and _wp_id(state.waypoints[idx_cand]) == cur_id:
                return idx_cand
            for i, wp in enumerate(state.waypoints):
                if _wp_id(wp) == cur_id or wp.waypoint_id == cur_id or wp.place_id == cur_id:
                    return i
            cur_label = str(mission.get("current_waypoint_label") or "").strip()
            if cur_label:
                for i, wp in enumerate(state.waypoints):
                    if wp.label == cur_label:
                        return i
        if idx_cand is not None:
            return idx_cand
        if str(mission.get("state") or "").upper() == "SUCCEEDED":
            return len(state.waypoints) - 1
        return None

    def _resolve_wp_idx(self, state: GuideState, mission: dict[str, Any]) -> None:
        if "returning_home" in mission:
            self._returning_home = bool(mission.get("returning_home"))
        cur_id = str(mission.get("current_waypoint_id") or "").strip()
        if not self._returning_home and cur_id == "home" and not any(_wp_id(w) == "home" for w in state.waypoints):
            self._returning_home = True
        if self._returning_home or not state.waypoints:
            return
        resolved = self._peek_wp_idx(state, mission)
        if resolved is not None:
            state.waypoint_idx = resolved

    def _sync_arrival_anchor(self, state: GuideState) -> None:
        if self._returning_home and self._home_pose is not None:
            state.anchor = GuideAnchor(
                kind="place",
                label="起点返航",
                target_xyz=self._home_pose[:3],
                arrival_yaw=self._home_pose[3],
                source="odometry",
            )
            return
        if not state.waypoints:
            return
        if self._mission_synced:
            idx = max(0, min(len(state.waypoints) - 1, int(state.waypoint_idx)))
            target_wp = state.waypoints[idx]
        else:
            target_wp = state.waypoints[-1]
        state.anchor = self._anchor_for_wp(target_wp, state.anchor)

    def _allow_auto_skip(
        self,
        state: GuideState,
        active_site: str,
        rx: float,
        ry: float,
        goal_xy: tuple[float, float] | None,
        ts: float,
    ) -> bool:
        if self._last_skip_xy is not None:
            moved = math.hypot(rx - self._last_skip_xy[0], ry - self._last_skip_xy[1])
            if moved < _AUTO_SKIP_CASCADE_MOVE_M and (float(ts) - self._last_skip_ts) < _AUTO_SKIP_CASCADE_S:
                return False
        dist_to_goal = math.hypot(float(goal_xy[0]) - rx, float(goal_xy[1]) - ry) if goal_xy is not None else 999.0
        if dist_to_goal > _AUTO_SKIP_NEAR_M:
            key = (int(state.waypoint_idx), active_site)
            self._skip_hits = (self._skip_hits + 1) if key == self._skip_key else 1
            self._skip_key = key
            if self._skip_hits < 2:
                return False
        self._skip_key = None
        self._skip_hits = 0
        return True

    def _bind_target_horizon(
        self,
        bound_idx: int,
        key: tuple[Any, ...],
        entity_id: str,
        label: str,
        xyz: tuple[float, float, float],
        robot_pose: tuple[float, float, float, float],
    ) -> None:
        dist_xy = math.hypot(float(xyz[0]) - float(robot_pose[0]), float(xyz[1]) - float(robot_pose[1]))
        if key == self._critic_key:
            if not self._critic_pending or dist_xy > _CRITIC_BIND_RADIUS_M:
                return
            self._critic_pending = False
            self.critic.bind_target(entity_id, label, xyz, robot_pose)
            return
        self._critic_bound_idx = bound_idx
        self._critic_key = key
        if dist_xy > _CRITIC_BIND_RADIUS_M:
            # Defer critic tracking across distant walled rooms until within local approach horizon.
            self._critic_pending = True
            self.critic.clear_target()
            return
        self._critic_pending = False
        self.critic.bind_target(entity_id, label, xyz, robot_pose)

    def _bind_critic_to_waypoint(
        self,
        state: GuideState,
        robot_pose: tuple[float, float, float, float],
    ) -> None:
        if self._returning_home and self._home_pose is not None:
            key: tuple[Any, ...] = ("home", round(self._home_pose[0], 3), round(self._home_pose[1], 3))
            self._bind_target_horizon(-3, key, "home", "起点返航", self._home_pose[:3], robot_pose)
            return
        if state.waypoints:
            idx = max(0, min(len(state.waypoints) - 1, int(state.waypoint_idx)))
            wp = state.waypoints[idx]
            key = ("wp", idx, _wp_id(wp), round(float(wp.x), 3), round(float(wp.y), 3))
            self._bind_target_horizon(
                idx,
                key,
                f"wp:{idx}:{wp.label}",
                wp.label,
                (float(wp.x), float(wp.y), float(wp.z)),
                robot_pose,
            )
            return
        if state.anchor.target_xyz is None:
            return
        key = ("anchor", state.anchor.label)
        self._bind_target_horizon(
            -2,
            key,
            state.anchor.site or state.anchor.place_id or "destination",
            state.anchor.label,
            state.anchor.target_xyz,
            robot_pose,
        )

    @staticmethod
    def compute_arrival_pose(
        robot_pose: tuple[float, float, float, float],
        target_xyz: tuple[float, float, float],
    ) -> tuple[float, float, float, float]:
        """Compute arrival pose keeping robot XYZ and turning yaw toward `target_xyz`."""
        rx, ry, rz, _ = (float(v) for v in robot_pose[:4])
        yaw = _facing_yaw((rx, ry), (target_xyz[0], target_xyz[1]))
        return (rx, ry, rz, yaw)

    def anchor_destination(
        self,
        destination: str,
        memory: Any | None,
        robot_pose: tuple[float, float, float, float],
        *,
        snapshot_id: str = "",
        site: str = "",
    ) -> GuideAnchor:
        """Resolve destination across explicit sighting, ObjectMemory, PlaceForest, or fallback search."""
        rx, ry, rz = float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])
        place_hint, obj_hint = _extract_target_text(destination)
        query_label = obj_hint or place_hint or str(destination or "").strip()
        is_explicit_object = bool(obj_hint)

        # 1. Explicit historical sighting reference always triggers visual re-verification.
        if memory is not None and snapshot_id and site and callable(getattr(memory, "get_snapshot", None)):
            snap = memory.get_snapshot(snapshot_id)
            if snap is not None:
                region = next((r for r in snap.regions if r.site == site), None)
                if region is not None:
                    pos = tuple(float(v) for v in region.target.position)
                    return GuideAnchor(
                        kind="object_memory",
                        label=region.target.label,
                        target_xyz=pos,
                        arrival_yaw=_facing_yaw((rx, ry), (pos[0], pos[1])),
                        room=snap.room if snap.room != "unknown" else "",
                        site=site,
                        snapshot_id=snapshot_id,
                        needs_verification=True,
                        source="camera",
                    )

        # 2. Check remembered places first when the phrase does not explicitly request an object search.
        places: list[dict[str, Any]] = []
        if memory is not None and callable(getattr(memory, "query_places", None)):
            places = list(memory.query_places(place_hint or destination, near_xy=(rx, ry), limit=4))

        if not is_explicit_object and places:
            # Prefer exact/strong place hit (rooms or operator-named spots).
            top = places[0]
            px, py = float(top["x"]), float(top["y"])
            pz = float(top.get("z", rz))
            return GuideAnchor(
                kind="place",
                label=str(top.get("name") or top.get("room_label") or place_hint),
                target_xyz=(px, py, pz),
                arrival_yaw=_facing_yaw((rx, ry), (px, py)),
                room=str(top.get("room_label") or ""),
                snapshot_id=str(top.get("snapshot_id") or ""),
                needs_verification=False,
                source=str(top.get("source") or "camera"),
                place_id=str(top.get("place_id") or ""),
            )

        # 3. Compound target resolution via resolve_target when available.
        obj_query = obj_hint or destination
        _, rel_pred, rel_anchor = parse_relation_filter(obj_query)
        parsed = parse_object_query(obj_query)
        mem_query = obj_query if (rel_pred and rel_anchor) else (parsed.phrase if parsed else query_label)
        if memory is not None and callable(getattr(memory, "resolve_target", None)):
            res = memory.resolve_target(
                mem_query,
                room=place_hint if is_explicit_object else "",
                snapshot_id=snapshot_id,
                site=site,
            )
            status = str(res.get("status") or "unseen")
            best = res.get("best")
            if status in {"resolved_exact", "ambiguous"} and isinstance(best, dict):
                pos = tuple(float(v) for v in best["object_position"])
                room_hint = str(best.get("room") or "") or (str(places[0].get("room_label") or "") if places else "")
                return GuideAnchor(
                    kind="object_memory",
                    label=str(best.get("label") or mem_query),
                    target_xyz=pos,
                    arrival_yaw=_facing_yaw((rx, ry), (pos[0], pos[1])),
                    room=room_hint,
                    site=str(best.get("site") or ""),
                    snapshot_id=str(best.get("snapshot_id") or ""),
                    needs_verification=True,
                    source="camera",
                    clarity_score=float(res.get("clarity_score", 0.5)),
                    status=status,
                    matched_constraints=tuple(best.get("matched_constraints") or ()),
                    missing_constraints=tuple(best.get("missing_constraints") or ()),
                    needs_clarification=(status == "ambiguous"),
                    clarification=res.get("clarification"),
                    alternatives=tuple(res.get("alternatives") or ()),
                )
            if status == "support_surface_lead" and res.get("support_leads"):
                lead = res["support_leads"][0]
                pos = tuple(float(v) for v in lead["object_position"])
                return GuideAnchor(
                    kind="support_surface",
                    label=str(lead.get("label") or mem_query),
                    target_xyz=pos,
                    arrival_yaw=_facing_yaw((rx, ry), (pos[0], pos[1])),
                    room=str(lead.get("room") or ""),
                    site=str(lead.get("site") or ""),
                    snapshot_id=str(lead.get("snapshot_id") or ""),
                    needs_verification=True,
                    source="camera",
                    clarity_score=float(res.get("clarity_score", 0.55)),
                    status=status,
                )
            room_hint = str(res.get("spec", {}).get("room") or "") or (str(places[0].get("room_label") or "") if places else "")
            return GuideAnchor(
                kind="search_fallback",
                label=obj_hint or query_label,
                target_xyz=None,
                arrival_yaw=0.0,
                room=room_hint,
                needs_verification=True,
                source="",
                place_id=str(places[0].get("place_id") or "") if places else "",
                clarity_score=float(res.get("clarity_score", 0.0)),
                status=status,
            )

        if memory is not None and callable(getattr(memory, "location_history", None)):
            candidates = list(memory.location_history(mem_query))
            active_cands = [
                row for row in candidates if row.get("state") not in {"clear", "appearance_changed"}
            ]
            if active_cands:
                best = active_cands[0]
                pos = tuple(float(v) for v in best["object_position"])
                room_hint = str(places[0].get("room_label") or "") if places else ""
                if not room_hint and callable(getattr(memory, "place_at", None)):
                    place_here = memory.place_at(pos[0], pos[1])
                    if isinstance(place_here, dict):
                        room_hint = str(place_here.get("room_label") or "")
                return GuideAnchor(
                    kind="object_memory",
                    label=str(best.get("label") or mem_query),
                    target_xyz=pos,
                    arrival_yaw=_facing_yaw((rx, ry), (pos[0], pos[1])),
                    room=room_hint,
                    site=str(best.get("site") or ""),
                    snapshot_id=str(best.get("snapshot_id") or ""),
                    needs_verification=True,
                    source="camera",
                )

        # 4. Fallback to SearchPolicy / SG-Nav frontier exploration with optional room hint.
        room_hint = str(places[0].get("room_label") or "") if places else ""
        return GuideAnchor(
            kind="search_fallback",
            label=obj_hint or query_label,
            target_xyz=None,
            arrival_yaw=0.0,
            room=room_hint,
            needs_verification=True,
            source="",
            place_id=str(places[0].get("place_id") or "") if places else "",
        )

    def plan_waypoints(
        self,
        start_xy: tuple[float, float],
        anchor: GuideAnchor,
        memory: Any | None,
        *,
        z: float = 0.0,
    ) -> list[GuideWaypoint]:
        """Build segmented room/junction waypoints using PlaceForest neighbors when available."""
        if anchor.target_xyz is None:
            return []
        tx, ty, tz = anchor.target_xyz
        eff_z = float(tz if math.isfinite(tz) else z)
        forest = getattr(memory, "_places", None) if memory is not None else None
        nodes = getattr(forest, "_nodes", None) if forest is not None else None
        path_nodes: list[Any] = []
        if isinstance(nodes, dict) and callable(getattr(forest, "place_at", None)):
            start_node = forest.place_at(float(start_xy[0]), float(start_xy[1]))
            goal_node = nodes.get(anchor.place_id) if anchor.place_id else forest.place_at(tx, ty)
            start_zone = nodes.get(start_node.parent_place_id) if (start_node is not None and start_node.parent_place_id in nodes) else start_node
            goal_zone = nodes.get(goal_node.parent_place_id) if (goal_node is not None and goal_node.parent_place_id in nodes) else goal_node
            if start_zone is not None and goal_zone is not None and start_zone.place_id != goal_zone.place_id:
                queue: deque[tuple[str, list[str]]] = deque([(start_zone.place_id, [start_zone.place_id])])
                visited = {start_zone.place_id}
                while queue:
                    cur_id, trail = queue.popleft()
                    if cur_id == goal_zone.place_id:
                        # Include goal_zone when the final anchor is a child spot inside it.
                        end_slice = len(trail) if (goal_node is not None and goal_node.place_id != goal_zone.place_id) else len(trail) - 1
                        path_nodes = [nodes[pid] for pid in trail[1:end_slice] if pid in nodes]
                        break
                    cur = nodes.get(cur_id)
                    if cur is None:
                        continue
                    for nb in cur.neighbors:
                        if nb not in visited and nb in nodes:
                            visited.add(nb)
                            queue.append((nb, [*trail, nb]))

        waypoints: list[GuideWaypoint] = []
        prev_xy = (float(start_xy[0]), float(start_xy[1]))
        for node in path_nodes:
            nx, ny = float(node.center_xy[0]), float(node.center_xy[1])
            nz = float(getattr(node, "center_z", eff_z))
            yaw = _facing_yaw(prev_xy, (nx, ny))
            waypoints.append(
                GuideWaypoint(
                    nx,
                    ny,
                    nz,
                    yaw,
                    str(node.name or node.room_label),
                    node.place_id,
                    waypoint_id=node.place_id,
                    pass_through=True,
                )
            )
            prev_xy = (nx, ny)
        final_yaw = anchor.arrival_yaw if anchor.arrival_yaw else _facing_yaw(prev_xy, (tx, ty))
        waypoints.append(
            GuideWaypoint(
                tx,
                ty,
                eff_z,
                final_yaw,
                anchor.label,
                anchor.place_id,
                waypoint_id=anchor.place_id or anchor.site or "dest",
                pass_through=False,
            )
        )
        return waypoints

    def start_guide(
        self,
        destination: str,
        memory: Any | None,
        robot_pose: tuple[float, float, float, float],
        *,
        mode: str = "escort",
        narration: bool = True,
        failure_policy: str = "stop",
        task_id: str = "",
        snapshot_id: str = "",
        site: str = "",
        ts: float | None = None,
    ) -> GuideState:
        """Initialize a new four-stage guide session."""
        now_ts = float(ts if ts is not None else time.time())
        trip_id = f"guide-{uuid.uuid4().hex[:8]}"
        norm_policy = str(failure_policy or "stop").strip().lower() or "stop"
        anchor = self.anchor_destination(destination, memory, robot_pose, snapshot_id=snapshot_id, site=site)
        waypoints = self.plan_waypoints((robot_pose[0], robot_pose[1]), anchor, memory, z=robot_pose[2])
        stage = "searching" if anchor.kind == "search_fallback" else "escorting"
        self.critic.reset()
        self.metacognition.reset_trip()
        self.scout.reset(clear_markers=False)
        self._reset_trip_sync(is_tour=False, robot_pose=robot_pose)
        self._input_wps = list(waypoints)
        if waypoints:
            self._stop_anchors[_wp_id(waypoints[-1])] = anchor
        self.narration.start_trip(trip_id, destination, now_ts)
        self.state = GuideState(
            trip_id=trip_id,
            destination=str(destination),
            mode=str(mode or "escort"),
            narration=bool(narration),
            stage=stage,
            anchor=anchor,
            waypoints=waypoints,
            task_id=str(task_id or "").strip(),
            speed_limit_mps=self._normal_speed_mps,
            failure_policy=norm_policy,
        )
        self._bind_critic_to_waypoint(self.state, robot_pose)
        return self.state

    def build_waypoint_payloads(
        self,
        *,
        body_z_offset: float = 0.0,
        acceptance_radius_m: float | None = None,
        max_speed_mps: float | None = None,
    ) -> list[dict[str, Any]]:
        """Serialize active guide waypoints into continuous navigation payloads."""
        state = self.state
        if state is None:
            return []
        return [
            wp.to_nav_payload(
                body_z_offset=body_z_offset,
                default_radius_m=acceptance_radius_m,
                default_speed_mps=max_speed_mps,
            )
            for wp in state.waypoints
        ]

    def start_tour(
        self,
        destinations: Sequence[str | dict[str, Any]],
        memory: Any | None,
        robot_pose: tuple[float, float, float, float],
        *,
        mode: str = "escort",
        narration: bool = True,
        loop_mode: str = "once",
        failure_policy: str = "skip",
        optimize_order: bool = False,
        default_dwell_s: float = 0.0,
        task_id: str = "",
        ts: float | None = None,
    ) -> GuideState:
        """Build a multi-stop continuous tour anchored against SceneMemory."""
        now_ts = float(ts if ts is not None else time.time())
        trip_id = f"guide-{uuid.uuid4().hex[:8]}"
        cur_pose = (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), float(robot_pose[3]))
        self._reset_trip_sync(is_tour=True, robot_pose=cur_pose)
        stitched: list[GuideWaypoint] = []
        stop_anchors: dict[str, GuideAnchor] = {}
        last_anchor: GuideAnchor | None = None

        for idx, raw in enumerate(destinations):
            if isinstance(raw, dict):
                dest_text = str(raw.get("destination") or raw.get("label") or raw.get("poi") or "").strip()
                dwell_s = float(raw.get("dwell_s", default_dwell_s) or 0.0)
                explicit_pt = raw.get("pass_through")
                radius_m = float(raw["acceptance_radius_m"]) if raw.get("acceptance_radius_m") is not None else None
                max_spd = float(raw["max_speed_mps"]) if raw.get("max_speed_mps") is not None else None
                wp_id = str(raw.get("id") or "")
            else:
                dest_text = str(raw or "").strip()
                dwell_s = float(default_dwell_s)
                explicit_pt = None
                radius_m = None
                max_spd = None
                wp_id = ""
            if not dest_text:
                continue
            anchor = self.anchor_destination(dest_text, memory, cur_pose)
            if anchor.target_xyz is None:
                continue
            last_anchor = anchor
            tx, ty, tz = anchor.target_xyz
            is_last_stop = idx == len(destinations) - 1
            pass_through = bool(explicit_pt) if explicit_pt is not None else (dwell_s <= 0.0 and not is_last_stop)
            if dwell_s > 0.0:
                pass_through = False
            yaw = _facing_yaw((cur_pose[0], cur_pose[1]), (tx, ty))
            if stitched and math.hypot(stitched[-1].x - tx, stitched[-1].y - ty) < 0.6:
                stitched[-1] = GuideWaypoint(
                    tx,
                    ty,
                    tz,
                    yaw,
                    anchor.label,
                    anchor.place_id,
                    waypoint_id=wp_id or stitched[-1].waypoint_id or f"stop-{idx + 1}",
                    pass_through=pass_through,
                    dwell_s=max(0.0, dwell_s),
                    acceptance_radius_m=radius_m,
                    max_speed_mps=max_spd,
                )
            else:
                stitched.append(
                    GuideWaypoint(
                        tx,
                        ty,
                        tz,
                        yaw,
                        anchor.label,
                        anchor.place_id,
                        waypoint_id=wp_id or anchor.place_id or f"stop-{idx + 1}",
                        pass_through=pass_through,
                        dwell_s=max(0.0, dwell_s),
                        acceptance_radius_m=radius_m,
                        max_speed_mps=max_spd,
                    )
                )
            stop_anchors[_wp_id(stitched[-1])] = anchor
            cur_pose = (tx, ty, tz, yaw)

        if stitched and stitched[-1].pass_through:
            tail = stitched[-1]
            stitched[-1] = GuideWaypoint(
                tail.x,
                tail.y,
                tail.z,
                tail.yaw,
                tail.label,
                tail.place_id,
                waypoint_id=tail.waypoint_id,
                pass_through=False,
                dwell_s=tail.dwell_s,
                acceptance_radius_m=tail.acceptance_radius_m,
                max_speed_mps=tail.max_speed_mps,
            )

        summary_dest = " -> ".join(wp.label for wp in stitched) if stitched else ""
        if last_anchor is None:
            last_anchor = GuideAnchor(
                kind="search_fallback",
                label=summary_dest or "tour",
                target_xyz=None,
                arrival_yaw=0.0,
                needs_verification=True,
            )
        stage = "escorting" if stitched else "searching"
        self.critic.reset()
        self.metacognition.reset_trip()
        self.scout.reset(clear_markers=False)
        self._input_wps = list(stitched)
        self._stop_anchors = stop_anchors
        self.narration.start_trip(trip_id, summary_dest or "tour", now_ts)
        self.state = GuideState(
            trip_id=trip_id,
            destination=summary_dest,
            mode=str(mode or "escort"),
            narration=bool(narration),
            stage=stage,
            anchor=last_anchor,
            waypoints=stitched,
            task_id=str(task_id or "").strip(),
            speed_limit_mps=self._normal_speed_mps,
            loop_mode=str(loop_mode or "once"),
            failure_policy=str(failure_policy or "skip").strip().lower() or "skip",
            optimize_order=bool(optimize_order),
        )
        self._bind_critic_to_waypoint(self.state, robot_pose)
        return self.state

    def dispatch_waypoints(
        self,
        *,
        body_z_offset: float = 0.0,
        acceptance_radius_m: float | None = None,
        max_speed_mps: float | None = None,
        loop_count: int = 1,
        preview: bool = False,
        client_id: str = "guide",
    ) -> dict[str, Any]:
        """Submit active guide waypoints to the bound continuous multi-point client."""
        state = self.state
        if state is None or not state.waypoints:
            return {"accepted": False, "reason": "no_waypoints"}
        client = self._waypoints_client
        if client is None or not callable(getattr(client, "go_waypoints", None)):
            return {"accepted": False, "reason": "waypoints_client_unavailable"}

        payloads = self.build_waypoint_payloads(
            body_z_offset=body_z_offset,
            acceptance_radius_m=acceptance_radius_m,
            max_speed_mps=max_speed_mps,
        )
        preview_res: dict[str, Any] | None = None
        if preview and callable(getattr(client, "preview_route", None)):
            preview_res = client.preview_route(
                payloads,
                optimize_order=state.optimize_order,
                closed_loop=(state.loop_mode == "return_home"),
                acceptance_radius_m=acceptance_radius_m,
            )

        if not state.task_id:
            state.task_id = f"wp-{uuid.uuid4().hex[:12]}"

        eff_policy = str(state.failure_policy or "").strip().lower()
        max_retries = 2 if eff_policy == "retry" else 0
        go_kwargs: dict[str, Any] = {
            "loop_mode": state.loop_mode,
            "loop_count": int(loop_count),
            "failure_policy": state.failure_policy,
            "pass_through": True,
            "optimize_order": state.optimize_order,
            "acceptance_radius_m": acceptance_radius_m,
            "max_speed_mps": max_speed_mps,
            "task_id": state.task_id,
            "client_id": client_id,
        }
        try:
            params = inspect.signature(client.go_waypoints).parameters
            has_kw = "max_retries" in params or any(
                p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values()
            )
        except (TypeError, ValueError):
            has_kw = True
        if has_kw:
            go_kwargs["max_retries"] = max_retries

        try:
            res = client.go_waypoints(payloads, **go_kwargs)
            receipt = _extract_cmd_receipt(res)
            dispatch_unknown = _is_unknown_dispatch_receipt(receipt)
        except (TimeoutError, ConnectionError, OSError) as exc:
            err_msg = str(exc) or type(exc).__name__
            receipt = {
                "accepted": False,
                "task_id": state.task_id,
                "request_id": "",
                "reason": err_msg,
                "raw": {"ok": False, "error": err_msg},
            }
            dispatch_unknown = True

        if receipt["task_id"]:
            state.task_id = receipt["task_id"]
        else:
            receipt["task_id"] = state.task_id
        if dispatch_unknown:
            receipt["dispatch_unknown"] = True
        state.waypoint_mission_active = bool(receipt["accepted"] or dispatch_unknown)
        if receipt["accepted"]:
            raw_ack = receipt["raw"] if isinstance(receipt["raw"], dict) else {}
            raw_mission = raw_ack.get("mission") if isinstance(raw_ack.get("mission"), dict) else {}
            self._preview_ordered = isinstance(preview_res, dict) and self._apply_order(
                state, preview_res.get("ordered_indices")
            )
            ack_order = raw_ack.get("ordered_indices") or raw_mission.get("ordered_indices")
            if self._apply_order(state, ack_order):
                self._preview_ordered = True
            elif not (self._preview_ordered and self._is_input_echo(raw_mission)):
                if not self._align_waypoints(state, raw_ack):
                    self._align_waypoints(state, raw_mission)
            if raw_ack.get("current_waypoint_id"):
                self._resolve_wp_idx(state, raw_ack)
            elif raw_mission.get("current_waypoint_id") and not (
                self._preview_ordered and self._is_input_echo(raw_mission)
            ):
                self._resolve_wp_idx(state, raw_mission)
            if self._last_pose is not None:
                self._bind_critic_to_waypoint(state, self._last_pose)
        state.control_log.append(
            {
                "action": "go_waypoints",
                "task_id": state.task_id,
                "accepted": receipt["accepted"],
                **({"dispatch_unknown": True} if dispatch_unknown else {}),
                "waypoint_count": len(payloads),
                "loop_mode": state.loop_mode,
                "failure_policy": state.failure_policy,
                "max_retries": max_retries,
            }
        )
        receipt["max_retries"] = max_retries
        if preview_res is not None:
            receipt["preview"] = preview_res
        return receipt

    def append_stop(
        self,
        destination: str,
        memory: Any | None,
        robot_pose: tuple[float, float, float, float],
        *,
        dwell_s: float = 0.0,
        pass_through: bool = False,
        body_z_offset: float = 0.0,
        acceptance_radius_m: float | None = None,
        max_speed_mps: float | None = None,
        client_id: str = "guide",
    ) -> dict[str, Any]:
        """Anchor and append a stop dynamically onto an active guide mission."""
        state = self.state
        if state is None:
            return {"accepted": False, "reason": "no_active_guide"}
        anchor = self.anchor_destination(destination, memory, robot_pose)
        if anchor.target_xyz is None:
            return {"accepted": False, "reason": "destination_unanchored"}
        tx, ty, tz = anchor.target_xyz
        prev = state.waypoints[-1] if state.waypoints else None
        ref_xy = (prev.x, prev.y) if prev is not None else (float(robot_pose[0]), float(robot_pose[1]))
        eff_pt = bool(pass_through) and float(dwell_s) <= 0.0
        wp = GuideWaypoint(
            tx,
            ty,
            tz,
            _facing_yaw(ref_xy, (tx, ty)),
            anchor.label,
            anchor.place_id,
            waypoint_id=f"{anchor.place_id or 'stop'}-appended-{len(state.waypoints) + 1}",
            pass_through=eff_pt,
            dwell_s=max(0.0, float(dwell_s)),
            acceptance_radius_m=acceptance_radius_m,
            max_speed_mps=max_speed_mps,
        )
        payload = wp.to_nav_payload(
            body_z_offset=body_z_offset,
            default_radius_m=acceptance_radius_m,
            default_speed_mps=max_speed_mps,
        )
        if state.waypoint_mission_active and self._waypoints_client is not None:
            res = self._waypoints_client.append_waypoints([payload], pass_through=eff_pt, client_id=client_id)
            receipt = _extract_cmd_receipt(res)
            if receipt["accepted"]:
                state.waypoints.append(wp)
                self._input_wps.append(wp)
                self._stop_anchors[_wp_id(wp)] = anchor
                state.anchor = anchor
            state.control_log.append(
                {"action": "append_waypoints", "label": wp.label, "accepted": receipt["accepted"]}
            )
            return receipt
        state.waypoints.append(wp)
        self._input_wps.append(wp)
        self._stop_anchors[_wp_id(wp)] = anchor
        state.anchor = anchor
        return {"accepted": True, "task_id": state.task_id, "reason": "queued_local", "raw": payload}

    def _retire_superseded(self, state: GuideState, own_reason: str, *, failed: bool = False) -> None:
        self._cancel_pending_reason = ""
        if not failed:
            self._blocked_stop_reason = ""
        self._pause_hold_seen = False
        state.waypoint_mission_active = False
        state.paused_for_companion = False
        state.native_hold = False
        state.stage = "failed" if failed else "cancelled"
        state.control_log.append({"action": "retire_superseded_guide", "reason": own_reason})

    def _gate_waypoint_action(self, state: GuideState, pending_action: str) -> tuple[bool, str]:
        owned, own_reason = self._owns_active_waypoints(state)
        if owned:
            return True, ""
        if own_reason.startswith(("superseded_task_id:", "unowned_active_task_id:")):
            self._retire_superseded(state, own_reason)
            return False, own_reason
        state.control_log.append({"action": pending_action, "reason": own_reason})
        return False, own_reason

    def skip_current_stop(self, reason: str = "guide_skip") -> dict[str, Any]:
        """Skip the currently executing waypoint on the active guide mission."""
        state = self.state
        client = self._waypoints_client
        if state is None or not state.waypoint_mission_active or client is None:
            return {"accepted": False, "reason": "no_active_waypoint_mission"}
        ok, own_reason = self._gate_waypoint_action(state, "skip_status_pending")
        if not ok:
            return {"accepted": False, "reason": own_reason}
        receipt = _extract_cmd_receipt(client.skip_waypoint(reason=reason))
        state.control_log.append({"action": "skip_waypoint", "accepted": receipt["accepted"], "reason": reason})
        return receipt

    def _owns_active_waypoints(self, state: GuideState) -> tuple[bool, str]:
        """Confirm active navd waypoint mission matches state.task_id before mutating."""
        client = self._waypoints_client
        if client is None:
            return False, "waypoints_client_unavailable"
        status_fn = getattr(client, "waypoints_status", None)
        if not callable(status_fn):
            return True, ""
        try:
            resp = status_fn()
        except Exception:
            return False, "waypoints_status_error"
        mission = resp.get("mission") if isinstance(resp, dict) else None
        if not isinstance(mission, dict) or not mission:
            return False, "waypoints_status_empty"
        cur_tid = str(mission.get("task_id") or "").strip()
        if state.task_id:
            if "task_id" in mission and cur_tid != state.task_id:
                return False, f"superseded_task_id:{cur_tid}"
        elif cur_tid:
            return False, f"unowned_active_task_id:{cur_tid}"
        return True, ""

    def cancel_guide(self, reason: str = "guide_cancel") -> dict[str, Any]:
        """Cancel the active guide mission through the bound motion owner."""
        state = self.state
        if state is None:
            return {"accepted": False, "stop_confirmed": True, "cancel_pending": False, "reason": "no_active_guide"}
        receipt = {"accepted": True, "task_id": state.task_id, "reason": reason, "raw": {}}
        cancel_action = "cancel_guide"
        if state.waypoint_mission_active and self._waypoints_client is not None:
            cancel_action = "cancel_waypoints"
            owned, own_reason = self._owns_active_waypoints(state)
            if not owned:
                if own_reason.startswith(("superseded_task_id:", "unowned_active_task_id:")):
                    self._retire_superseded(state, own_reason)
                    return {
                        "accepted": False,
                        "stop_confirmed": False,
                        "cancel_pending": False,
                        "task_id": state.task_id,
                        "reason": own_reason,
                        "raw": {},
                    }
                self._cancel_pending_reason = reason
                state.stage = "cancelling"
                state.control_log.append({"action": "cancel_status_pending", "reason": own_reason})
                return {
                    "accepted": False,
                    "stop_confirmed": False,
                    "cancel_pending": True,
                    "task_id": state.task_id,
                    "reason": own_reason,
                    "raw": {},
                }
            receipt = _extract_cmd_receipt(self._waypoints_client.cancel_waypoints(reason=reason))
            if not (receipt["accepted"] and _stopped_in_receipt(receipt)):
                self._cancel_pending_reason = reason
                state.stage = "cancelling"
                state.control_log.append(
                    {
                        "action": "cancel_waypoints",
                        "accepted": receipt["accepted"],
                        "confirmed": False,
                        "reason": reason,
                    }
                )
                return {
                    **receipt,
                    "stop_confirmed": False,
                    "cancel_pending": True,
                }
        elif callable(self._cancel_fn) or state.task_id:
            cancel_action = "cancel_task"
            if callable(self._cancel_fn):
                raw_res = self._cancel_fn(state.task_id, reason)
                if raw_res is None and not state.task_id:
                    cancel_action = "cancel_guide"
                else:
                    receipt = (
                        {"accepted": False, "task_id": state.task_id, "reason": "cancel_hook_no_receipt", "raw": {}}
                        if raw_res is None
                        else (
                            {"accepted": raw_res, "task_id": state.task_id, "reason": reason, "raw": {}}
                            if isinstance(raw_res, bool)
                            else _extract_cmd_receipt(raw_res)
                        )
                    )
                    if not (receipt["accepted"] and _stopped_in_receipt(receipt)):
                        self._cancel_pending_reason = reason
                        state.stage = "cancelling"
                        state.control_log.append(
                            {
                                "action": "cancel_task",
                                "accepted": receipt["accepted"],
                                "confirmed": False,
                                "reason": reason,
                            }
                        )
                        return {
                            **receipt,
                            "stop_confirmed": False,
                            "cancel_pending": True,
                        }
            else:
                self._cancel_pending_reason = reason
                state.stage = "cancelling"
                state.control_log.append(
                    {"action": "cancel_task", "accepted": False, "confirmed": False, "reason": "no_cancel_hook"}
                )
                return {
                    "accepted": False,
                    "task_id": state.task_id,
                    "reason": "no_cancel_hook",
                    "raw": {},
                    "stop_confirmed": False,
                    "cancel_pending": True,
                }
        self._cancel_pending_reason = ""
        self._blocked_stop_reason = ""
        self._pause_hold_seen = False
        state.waypoint_mission_active = False
        state.paused_for_companion = False
        state.native_hold = False
        state.stage = "cancelled"
        state.control_log.append({"action": cancel_action, "accepted": receipt["accepted"], "reason": reason})
        return {**receipt, "stop_confirmed": True, "cancel_pending": False}

    def sync_waypoint_status(
        self,
        mission: dict[str, Any] | None = None,
        *,
        robot_pose: tuple[float, float, float, float] | None = None,
        ts: float | None = None,
    ) -> dict[str, Any]:
        """Sync mission progress, skip cues, and terminal arrival from waypoints_status."""
        state = self.state
        if state is None:
            return {"stage": "idle", "state": "IDLE", "returning_home": False, "stop_confirmed": None, "cues": []}
        resp_dict: dict[str, Any] = {}
        if mission is None:
            client = self._waypoints_client
            if client is None or not callable(getattr(client, "waypoints_status", None)):
                return {
                    "stage": state.stage,
                    "state": "UNKNOWN",
                    "returning_home": bool(self._returning_home),
                    "stop_confirmed": None,
                    "cues": [],
                }
            resp = client.waypoints_status()
            resp_dict = resp if isinstance(resp, dict) else {}
            mission = resp_dict.get("mission")
        if not isinstance(mission, dict) or not mission:
            if resp_dict.get("ok") is True and resp_dict.get("active") is False and not mission:
                return {
                    "stage": state.stage,
                    "state": "IDLE",
                    "no_active_mission": True,
                    "returning_home": bool(self._returning_home),
                    "stop_confirmed": None,
                    "cues": [],
                }
            return {
                "stage": state.stage,
                "state": "UNKNOWN",
                "returning_home": bool(self._returning_home),
                "stop_confirmed": None,
                "cues": [],
            }

        m_tid = str(mission.get("task_id") or "").strip()
        if state.task_id and m_tid and m_tid != state.task_id:
            # Mission replaced externally; retire stale guide state without adopting the new task.
            state.waypoint_mission_active = False
            state.paused_for_companion = False
            state.native_hold = False
            self._cancel_pending_reason = ""
            blocked_reason = self._blocked_stop_reason
            if state.stage == "cancelling" and blocked_reason:
                state.stage = "failed"
                eff_st = "FAILED"
            else:
                if state.stage not in {"arrived", "cancelled", "failed"}:
                    state.stage = "cancelled"
                eff_st = "FAILED" if state.stage == "failed" else "CANCELLED"
            return {
                "stage": state.stage,
                "state": eff_st,
                "reason": "superseded_task_id",
                "superseded": True,
                "stop_confirmed": False,
                **({"blocked_reason": blocked_reason} if blocked_reason else {}),
                "waypoint_idx": state.waypoint_idx,
                "completed_waypoints": state.completed_waypoints,
                "skipped_waypoints": state.skipped_waypoints,
                "returning_home": bool(self._returning_home or mission.get("returning_home")),
                "cues": [],
            }

        m_state = str(mission.get("state") or "UNKNOWN").upper()
        comp = int(mission.get("completed_waypoints") or 0)
        skip = int(mission.get("skipped_waypoints") or 0)
        prev_skip = state.skipped_waypoints
        state.completed_waypoints = comp
        state.skipped_waypoints = skip
        prev_returning = self._returning_home
        self._mission_synced = True
        if not (self._preview_ordered and self._is_input_echo(mission)):
            self._align_waypoints(state, mission)
            self._resolve_wp_idx(state, mission)
        cur_id = str(mission.get("current_waypoint_id") or "").strip()
        returning_home = bool(
            self._returning_home
            or mission.get("returning_home")
            or (cur_id == "home" and not any(_wp_id(w) == "home" for w in state.waypoints))
        )
        if returning_home:
            self._returning_home = True
            if prev_returning:
                if self._home_entry_comp is not None:
                    self._home_completed = comp > self._home_entry_comp
                elif mission.get("home_completed") is True:
                    self._home_completed = True
            elif m_state == "SUCCEEDED":
                self._home_completed = mission.get("home_completed") is True
            else:
                self._home_entry_comp = comp
                self._home_completed = False
        else:
            self._home_entry_comp = None
            self._home_completed = False
        if m_state in {"PAUSED", "DWELLING", "LOOP_WAITING", "WAITING_NEXT_LOOP", "HOLDING", "PAUSE_REQUESTED"}:
            self.set_native_hold(True)
            if state.paused_for_companion:
                self._pause_hold_seen = True
        elif m_state in {"EXECUTING", "RUNNING"}:
            was_held = state.native_hold
            self.set_native_hold(False)
            if state.paused_for_companion and (was_held or self._pause_hold_seen):
                state.paused_for_companion = False
                self._pause_hold_seen = False
                if state.stage == "paused_waiting_companion":
                    state.stage = "cancelling" if self._cancel_pending_reason else "escorting"
                self.metacognition.reset_trip()
                self.critic.clear_target()
                self._critic_key = None
        if robot_pose is not None:
            self._last_pose = (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), float(robot_pose[3]))
            self._bind_critic_to_waypoint(state, self._last_pose)

        now_ts = float(ts if ts is not None else time.time())
        rx_xy = (float(robot_pose[0]), float(robot_pose[1])) if robot_pose is not None else (0.0, 0.0)
        emitted: list[NarrationCue] = []
        if skip > prev_skip and state.narration:
            cue = self.narration.emit_pacing(
                "stop_skipped",
                "受阻点已跳过，继续前往下一站。",
                robot_xy=rx_xy,
                ts=now_ts,
            )
            if cue is not None:
                state.cues.append(cue)
                emitted.append(cue)

        eff_state = m_state
        eff_reason = str(mission.get("reason") or "").strip()
        if m_state == "SUCCEEDED":
            state.waypoint_mission_active = False
            state.native_hold = False
            wp_count = int(mission.get("waypoint_count") or len(state.waypoints) or 0)
            if returning_home:
                if self._home_entry_comp is not None:
                    dest_comp = max(0, comp - 1) if self._home_completed else comp
                elif wp_count > 0:
                    dest_comp = max(0, min(comp, max(0, wp_count - skip)))
                elif self._home_completed:
                    dest_comp = max(0, comp - 1)
                else:
                    dest_comp = comp
            else:
                dest_comp = comp
            if dest_comp == 0 and skip > 0:
                state.paused_for_companion = False
                state.stage = "failed"
                eff_state = "FAILED"
                eff_reason = "all_stops_blocked"
                self._cancel_pending_reason = ""
                if state.narration:
                    cue = self.narration.emit_pacing(
                        "all_stops_blocked",
                        "所有停靠点均受阻跳过，无法完成引导。",
                        robot_xy=rx_xy,
                        ts=now_ts,
                    )
                    if cue is not None:
                        state.cues.append(cue)
                        emitted.append(cue)
            elif state.stage != "arrived":
                self._cancel_pending_reason = ""
                if self._returning_home and self._home_pose is not None:
                    fallback_pose = self._home_pose
                elif state.waypoints:
                    wp = state.waypoints[max(0, min(len(state.waypoints) - 1, int(state.waypoint_idx)))]
                    fallback_pose = (wp.x, wp.y, wp.z, wp.yaw)
                else:
                    fallback_pose = (0.0, 0.0, 0.0, 0.0)
                eff_pose = robot_pose or fallback_pose
                self._sync_arrival_anchor(state)
                cue = self.mark_arrived(
                    eff_pose,
                    confirmed=(state.anchor.kind == "place"),
                    ts=now_ts,
                    snapshot_id=state.anchor.snapshot_id,
                )
                if cue is not None:
                    emitted.append(cue)
        elif m_state in {"FAILED", "CANCELLED", "CANCELED", "STOPPED"}:
            state.waypoint_mission_active = False
            state.paused_for_companion = False
            state.native_hold = False
            blocked_reason = self._blocked_stop_reason
            self._cancel_pending_reason = ""
            self._blocked_stop_reason = ""
            if blocked_reason:
                state.stage = "failed"
                eff_state = "FAILED"
                eff_reason = blocked_reason
            else:
                norm_st = "CANCELLED" if m_state in {"CANCELLED", "CANCELED"} else ("FAILED" if m_state == "FAILED" else "CANCELLED")
                state.stage = norm_st.lower()
                eff_state = norm_st
        return {
            "stage": state.stage,
            "state": eff_state,
            "reason": eff_reason,
            "stop_confirmed": _extract_stop_confirmed(mission, resp_dict),
            "waypoint_idx": state.waypoint_idx,
            "completed_waypoints": comp,
            "skipped_waypoints": skip,
            "returning_home": returning_home,
            "cues": [c.to_dict() for c in emitted],
        }

    def dispatch_disambiguation_tour(
        self,
        site: str,
        memory: Any,
        grid: Any,
        origin: float,
        res: float,
        robot_pose: tuple[float, float, float, float],
        *,
        max_views: int = 3,
        dwell_s: float = 1.0,
        body_z_offset: float = 0.0,
        acceptance_radius_m: float | None = 0.45,
        max_speed_mps: float | None = 0.75,
        ts: float | None = None,
    ) -> dict[str, Any]:
        """Turn proposed unseen-side NBV viewpoints into a continuous skip-tolerant tour."""
        views = memory.propose_disambiguation_views(
            site,
            grid,
            origin,
            res,
            (float(robot_pose[0]), float(robot_pose[1])),
            robot_z=float(robot_pose[2]),
            max_views=max_views,
        )
        if not views:
            return {"accepted": False, "reason": "no_disambiguation_views", "views": []}

        now_ts = float(ts if ts is not None else time.time())
        trip_id = f"disambig-{uuid.uuid4().hex[:8]}"
        waypoints: list[GuideWaypoint] = []
        for idx, view in enumerate(views):
            vx, vy = float(view["x"]), float(view["y"])
            vz = float(view.get("z", robot_pose[2]))
            vyaw = float(view.get("yaw", 0.0))
            waypoints.append(
                GuideWaypoint(
                    vx,
                    vy,
                    vz,
                    vyaw,
                    f"{site}_view_{idx + 1}",
                    waypoint_id=f"{site}-v{idx + 1}",
                    pass_through=False,
                    dwell_s=max(0.0, float(dwell_s)),
                    acceptance_radius_m=acceptance_radius_m,
                    max_speed_mps=max_speed_mps,
                )
            )
        last = waypoints[-1]
        anchor = GuideAnchor(
            kind="object_memory",
            label=site,
            target_xyz=(last.x, last.y, last.z),
            arrival_yaw=last.yaw,
            site=site,
            needs_verification=True,
            source="camera",
        )
        self._reset_trip_sync(is_tour=True, robot_pose=robot_pose)
        self._input_wps = list(waypoints)
        self._stop_anchors[_wp_id(waypoints[-1])] = anchor
        self.narration.start_trip(trip_id, site, now_ts)
        self.state = GuideState(
            trip_id=trip_id,
            destination=site,
            mode="direct",
            narration=False,
            stage="escorting",
            anchor=anchor,
            waypoints=waypoints,
            loop_mode="once",
            failure_policy="skip",
        )
        receipt = self.dispatch_waypoints(
            body_z_offset=body_z_offset,
            acceptance_radius_m=acceptance_radius_m,
            max_speed_mps=max_speed_mps,
            client_id="guide_disambig",
        )
        receipt["views"] = views
        return receipt

    def step_escort(
        self,
        robot_pose: tuple[float, float, float, float],
        *,
        ts: float,
        memory: Any | None = None,
        companion_xy: tuple[float, float] | None = None,
        companion_distance_m: float | None = None,
        doorways: Sequence[tuple[str, tuple[float, float, float], bool]] = (),
        recent_reviews: Sequence[dict[str, Any]] = (),
        bgr: Any | None = None,
        depth: Any | None = None,
        K: Any | None = None,
        cam_to_world: Any | None = None,
    ) -> dict[str, Any]:
        """Advance critic, metacognition, escort pacing, waypoint progress, and narration."""
        state = self.state
        if state is None:
            return {
                "stage": "idle",
                "cues": [],
                "alerts": [],
                "pacing_action": "",
                "arrival_pose": None,
                "metacognition": None,
                "scout": None,
            }
        rx, ry, rz, ryaw = (float(v) for v in robot_pose[:4])
        self._last_pose = (rx, ry, rz, ryaw)
        cues: list[NarrationCue] = []
        pacing_action = ""

        pending_cancel = (state.stage == "cancelling") or bool(self._cancel_pending_reason)
        inactive_stage = state.stage in {"awaiting_clarification", "arrived", "cancelled", "failed"}

        # 1. Companion escort pacing runs only when active and cancellation is not pending.
        eff_dist = companion_distance_m
        if eff_dist is None and companion_xy is not None:
            eff_dist = math.hypot(float(companion_xy[0]) - rx, float(companion_xy[1]) - ry)
        if eff_dist is not None:
            state.companion_distance_m = round(float(eff_dist), 3)
        if (
            not pending_cancel
            and not inactive_stage
            and state.mode == "escort"
            and eff_dist is not None
            and (state.task_id or state.waypoint_mission_active)
        ):
            if eff_dist > self._escort_pause_m:
                if not state.paused_for_companion:
                    pause_res: Any = True
                    if (
                        state.waypoint_mission_active
                        and self._waypoints_client is not None
                        and callable(getattr(self._waypoints_client, "pause_waypoints", None))
                    ):
                        ok, own_reason = self._gate_waypoint_action(state, "pause_status_pending")
                        pause_res = (
                            self._waypoints_client.pause_waypoints(reason="escort_companion_lag")
                            if ok
                            else {"accepted": False, "reason": own_reason}
                        )
                    elif callable(self._pause_fn):
                        pause_res = self._pause_fn(state.task_id, "escort_companion_lag")
                    pause_ok = True if pause_res is None else (
                        pause_res if isinstance(pause_res, bool) else _extract_cmd_receipt(pause_res).get("accepted", False)
                    )
                    state.control_log.append(
                        {
                            "action": "pause_navigation",
                            "task_id": state.task_id,
                            "distance_m": state.companion_distance_m,
                            "accepted": pause_ok,
                        }
                    )
                    if pause_ok:
                        state.paused_for_companion = True
                        self._pause_hold_seen = False
                        state.stage = "paused_waiting_companion"
                        pacing_action = "pause_navigation"
                        if state.narration:
                            cue = self.narration.emit_pacing("escort_wait", "我在这里等你。", robot_xy=(rx, ry), ts=ts)
                            if cue is not None:
                                cues.append(cue)
            elif eff_dist > self._escort_slow_m:
                if not state.paused_for_companion and state.speed_limit_mps != self._slow_speed_mps:
                    if callable(self._speed_fn) and state.task_id:
                        self._speed_fn(state.task_id, self._slow_speed_mps, "escort_pace_slow")
                    state.control_log.append(
                        {
                            "action": "set_navigation_speed",
                            "task_id": state.task_id,
                            "max_speed_mps": self._slow_speed_mps,
                        }
                    )
                    state.speed_limit_mps = self._slow_speed_mps
                    pacing_action = "set_navigation_speed"
            elif eff_dist <= self._escort_resume_m:
                if state.paused_for_companion:
                    resume_res: Any = True
                    if (
                        state.waypoint_mission_active
                        and self._waypoints_client is not None
                        and callable(getattr(self._waypoints_client, "resume_waypoints", None))
                    ):
                        ok, own_reason = self._gate_waypoint_action(state, "resume_status_pending")
                        resume_res = (
                            self._waypoints_client.resume_waypoints(reason="escort_companion_caught_up")
                            if ok
                            else {"accepted": False, "reason": own_reason}
                        )
                    elif callable(self._resume_fn):
                        resume_res = self._resume_fn(state.task_id, "escort_companion_caught_up")
                    resume_ok = True if resume_res is None else (
                        resume_res if isinstance(resume_res, bool) else _extract_cmd_receipt(resume_res).get("accepted", False)
                    )
                    state.control_log.append(
                        {
                            "action": "resume_navigation",
                            "task_id": state.task_id,
                            "distance_m": state.companion_distance_m,
                            "accepted": resume_ok,
                        }
                    )
                    if resume_ok:
                        state.paused_for_companion = False
                        self._pause_hold_seen = False
                        state.stage = "cancelling" if self._cancel_pending_reason else "escorting"
                        pacing_action = "resume_navigation"
                        self.metacognition.reset_trip()
                        self.critic.clear_target()
                        self._critic_key = None
                        if state.narration:
                            cue = self.narration.emit_pacing("escort_resume", "继续前进。", robot_xy=(rx, ry), ts=ts)
                            if cue is not None:
                                cues.append(cue)
                elif state.speed_limit_mps != self._normal_speed_mps:
                    if callable(self._speed_fn) and state.task_id:
                        self._speed_fn(state.task_id, self._normal_speed_mps, "escort_pace_normal")
                    state.control_log.append(
                        {
                            "action": "set_navigation_speed",
                            "task_id": state.task_id,
                            "max_speed_mps": self._normal_speed_mps,
                        }
                    )
                    state.speed_limit_mps = self._normal_speed_mps
                    pacing_action = "set_navigation_speed"

        # 2. Advisory GeometryExecutionCritic + ScoutNav + MetacognitiveMonitor (only while motion leg armed).
        alerts: list[CriticAlert] = []
        scout_pkt = None
        active_wp = (
            state.waypoints[state.waypoint_idx]
            if (not self._returning_home and state.waypoints and 0 <= state.waypoint_idx < len(state.waypoints))
            else None
        )
        if self._returning_home:
            active_goal_xy: tuple[float, float] | None = (
                (float(self._home_pose[0]), float(self._home_pose[1]))
                if self._home_pose is not None
                else None
            )
        elif active_wp is not None:
            active_goal_xy = (float(active_wp.x), float(active_wp.y))
        elif state.anchor.target_xyz is not None:
            active_goal_xy = (float(state.anchor.target_xyz[0]), float(state.anchor.target_xyz[1]))
        else:
            active_goal_xy = None
        unarmed_search = (state.stage == "searching") or (
            state.anchor.kind == "search_fallback"
            and active_goal_xy is None
            and not state.waypoint_mission_active
        )
        inactive_stage = state.stage in {"awaiting_clarification", "arrived", "cancelled", "failed"}
        if pending_cancel:
            if (ts - self._cancel_retry_ts) >= 1.0:
                if self._blocked_stop_reason:
                    pacing_action = self._cancel_blocked_mission(
                        state, self._cancel_pending_reason or self._blocked_stop_reason, rx, ry, ts, cues
                    )
                else:
                    self._cancel_retry_ts = float(ts)
                    rec = self.cancel_guide(self._cancel_pending_reason or "guide_cancel")
                    pacing_action = "cancel_pending" if rec.get("cancel_pending") else "cancel_waypoints"
            else:
                pacing_action = "cancel_pending"
            diag = MetacognitiveDiagnosis(should_intervene=False, action="none", reason="cancel_pending")
        elif inactive_stage or state.paused_for_companion or state.native_hold or unarmed_search:
            if inactive_stage:
                hold_reason = state.stage
            elif state.paused_for_companion:
                hold_reason = "paused_for_companion"
            elif state.native_hold:
                hold_reason = "mission_hold"
            else:
                hold_reason = "searching_unanchored"
            diag = MetacognitiveDiagnosis(should_intervene=False, action="none", reason=hold_reason)
        else:
            self._bind_critic_to_waypoint(state, (rx, ry, rz, ryaw))
            active_site = (
                "home"
                if self._returning_home
                else (
                    (active_wp.place_id or active_wp.label)
                    if active_wp is not None
                    else (state.anchor.site or state.anchor.place_id or state.anchor.label)
                )
            )
            if doorways:
                self.critic.update_entrances(doorways, (rx, ry, rz, ryaw))
            prog_count = len(getattr(memory, "nodes", ())) if memory is not None else 0
            alerts = self.critic.step(
                (rx, ry, rz, ryaw),
                instruction="起点返航" if self._returning_home else (active_wp.label if active_wp is not None else state.destination),
                progress_count=prog_count,
            )
            if alerts:
                state.critic_alerts.extend(alerts)
                if state.narration:
                    for alert in alerts:
                        cue = self.narration.emit_critic(alert, robot_xy=(rx, ry), ts=ts)
                        if cue is not None:
                            cues.append(cue)

            min_clear_m = None
            if depth is not None or bgr is not None:
                scout_pkt = self.scout.observe(
                    bgr,
                    depth,
                    K,
                    cam_to_world,
                    robot_xy=(rx, ry),
                    robot_z=rz,
                    ts=ts,
                    critic_alerts=alerts,
                    commit_markers=False,
                )
                if scout_pkt.min_clearance_m is not None:
                    min_clear_m = float(scout_pkt.min_clearance_m)
                elif scout_pkt.markers:
                    min_clear_m = min(float(m["clearance_m"]) for m in scout_pkt.markers)

            diag = self.metacognition.step(
                robot_xy=(rx, ry),
                goal_xy=active_goal_xy,
                ts=ts,
                critic_alerts=alerts,
                clearance_m=min_clear_m,
                scout_markers=scout_pkt.markers if scout_pkt is not None else (),
                site=active_site,
                failure_policy=state.failure_policy,
            )
            wp_idx = -3 if self._returning_home else int(state.waypoint_idx)
            if diag.should_intervene:
                block_hits = self._block_hits_by_wp.get(wp_idx, 0) + 1
                self._block_hits_by_wp[wp_idx] = block_hits
                retarget_ok = False
                if diag.action == "retarget_local" and diag.alternate_xy is not None and callable(self._retarget_fn):
                    retarget_hits = self._retarget_hits_by_wp.get(wp_idx, 0) + 1
                    self._retarget_hits_by_wp[wp_idx] = retarget_hits
                    if retarget_hits <= 1:
                        rt_raw = self._retarget_fn(diag.alternate_xy, diag.reason)
                        rt_ok = rt_raw if isinstance(rt_raw, bool) else _extract_cmd_receipt(rt_raw).get("accepted", False)
                        if rt_ok:
                            retarget_ok = True
                            state.control_log.append(
                                {
                                    "action": "retarget_local",
                                    "alternate_xy": [round(float(diag.alternate_xy[0]), 3), round(float(diag.alternate_xy[1]), 3)],
                                    "reason": diag.reason,
                                }
                            )
                            pacing_action = "retarget_local"
                            if state.narration:
                                cue = self.narration.emit_pacing(
                                    "retarget_local",
                                    "前方受阻，尝试绕行。",
                                    robot_xy=(rx, ry),
                                    ts=ts,
                                )
                                if cue is not None:
                                    cues.append(cue)
                if not retarget_ok:
                    if (
                        diag.action in {"skip_waypoint", "retarget_local"}
                        and state.waypoint_mission_active
                        and not self._returning_home
                        and state.failure_policy == "skip"
                        and self._waypoints_client is not None
                        and callable(getattr(self._waypoints_client, "skip_waypoint", None))
                        and self._allow_auto_skip(state, active_site, rx, ry, active_goal_xy, ts)
                        and not self._cursor_stale_before_skip(state, (rx, ry, rz, ryaw), ts)
                    ):
                        receipt = self.skip_current_stop(reason=diag.reason)
                        if receipt.get("accepted"):
                            self._last_skip_xy = (rx, ry)
                            self._last_skip_ts = float(ts)
                    elif state.failure_policy == "stop" and block_hits >= 2:
                        pacing_action = self._cancel_blocked_mission(state, diag.reason, rx, ry, ts, cues)

        # Let sync_waypoint_status own index progression whenever navd status is available;
        # offline doubles without waypoints_status fall back to local radius advance.
        navd_owns_idx = state.waypoint_mission_active and (
            self._mission_synced
            or callable(getattr(self._waypoints_client, "waypoints_status", None))
        )
        if not navd_owns_idx and not inactive_stage:
            while state.waypoint_idx < len(state.waypoints) - 1:
                wp = state.waypoints[state.waypoint_idx]
                if math.hypot(wp.x - rx, wp.y - ry) <= self._arrival_radius_m:
                    state.waypoint_idx += 1
                else:
                    break
        self._bind_critic_to_waypoint(state, (rx, ry, rz, ryaw))

        # 4. Proactive tour narration (suppressed while paused, cancelling, clarifying, or terminal).
        if state.narration and not state.paused_for_companion and not pending_cancel and not inactive_stage:
            dest_id = state.anchor.site or state.anchor.place_id or state.anchor.label
            step_cues = self.narration.on_step(
                (rx, ry),
                ts,
                memory=memory,
                recent_reviews=recent_reviews,
                destination_id=dest_id,
            )
            cues.extend(step_cues)

        state.cues.extend(cues)
        arrival_pose = None
        if state.anchor.target_xyz is not None and math.hypot(
            state.anchor.target_xyz[0] - rx, state.anchor.target_xyz[1] - ry
        ) <= self._arrival_radius_m:
            arrival_pose = self.compute_arrival_pose((rx, ry, rz, ryaw), state.anchor.target_xyz)
        return {
            "stage": state.stage,
            "cues": [c.to_dict() for c in cues],
            "alerts": [
                {"kind": a.kind, "reason": a.reason, "entity_id": a.entity_id, "metrics": a.metrics}
                for a in alerts
            ],
            "pacing_action": pacing_action,
            "arrival_pose": arrival_pose,
            "metacognition": diag.to_dict(),
            "scout": scout_pkt.to_dict() if scout_pkt is not None else None,
        }

    def _cursor_stale_before_skip(
        self,
        state: GuideState,
        robot_pose: tuple[float, float, float, float],
        ts: float,
    ) -> bool:
        """Confirm live navd cursor still matches state before issuing skip_waypoint."""
        client = self._waypoints_client
        status_fn = getattr(client, "waypoints_status", None) if client is not None else None
        if not callable(status_fn):
            return False
        try:
            resp = status_fn()
        except Exception:
            state.control_log.append({"action": "skip_status_pending", "reason": "waypoints_status_error"})
            return True
        mission = resp.get("mission") if isinstance(resp, dict) else None
        if not isinstance(mission, dict) or not mission:
            state.control_log.append({"action": "skip_status_pending", "reason": "waypoints_status_empty"})
            return True
        cur_tid = str(mission.get("task_id") or "").strip()
        if (state.task_id and "task_id" in mission and cur_tid != state.task_id) or (not state.task_id and cur_tid):
            self.sync_waypoint_status(mission, robot_pose=robot_pose, ts=ts)
            return True
        m_state = str(mission.get("state") or "UNKNOWN").upper()
        cur_id = str(mission.get("current_waypoint_id") or "").strip()
        live_home = bool(
            mission.get("returning_home")
            or (cur_id == "home" and not any(_wp_id(w) == "home" for w in state.waypoints))
        )
        live_skip = int(mission.get("skipped_waypoints") or 0)
        cursor_changed = (
            m_state in {
                "SUCCEEDED", "FAILED", "CANCELLED", "CANCELED", "STOPPED",
                "PAUSED", "DWELLING", "LOOP_WAITING", "WAITING_NEXT_LOOP", "HOLDING", "PAUSE_REQUESTED",
            }
            or live_home
            or live_skip > state.skipped_waypoints
        )
        if not cursor_changed and state.waypoints and not (self._preview_ordered and self._is_input_echo(mission)):
            live_idx = self._peek_wp_idx(state, mission)
            if live_idx is not None and live_idx != state.waypoint_idx:
                cursor_changed = True
        if cursor_changed:
            self.sync_waypoint_status(mission, robot_pose=robot_pose, ts=ts)
            self.critic.clear_target()
            self._critic_key = None
            state.control_log.append({"action": "discard_stale_skip", "state": m_state, "wp_idx": state.waypoint_idx})
            return True
        return False

    def confirm_blocked_stop(self, status: dict[str, Any] | None = None, *, ts: float | None = None) -> dict[str, Any]:
        """Confirm a pending blocked-mission cancellation from a status dict or receipt."""
        state = self.state
        if state is None:
            return {"stage": "idle", "state": "IDLE", "confirmed": False, "reason": ""}
        if not isinstance(status, dict):
            return {"stage": state.stage, "state": "UNKNOWN", "confirmed": False, "reason": self._cancel_pending_reason}
        raw = status.get("raw") if isinstance(status.get("raw"), dict) else status
        mission = raw.get("mission") if isinstance(raw.get("mission"), dict) else raw
        raw_state = str(mission.get("state") or raw.get("state") or status.get("state") or "").strip().upper()
        sc = (
            status["stop_confirmed"]
            if "stop_confirmed" in status
            else (
                raw["stop_confirmed"]
                if "stop_confirmed" in raw
                else status.get("stopped", raw.get("stopped", mission.get("stopped")))
            )
        )
        confirmed = bool(sc is True or (sc is not False and raw_state in {"CANCELLED", "CANCELED", "FAILED", "STOPPED", "IDLE"}))
        if not confirmed:
            return {
                "stage": state.stage,
                "state": raw_state or "RUNNING",
                "confirmed": False,
                "reason": self._cancel_pending_reason,
            }
        reason = self._cancel_pending_reason or self._blocked_stop_reason or str(status.get("reason") or "route_blocked")
        self._cancel_pending_reason = ""
        self._blocked_stop_reason = reason
        state.waypoint_mission_active = False
        state.paused_for_companion = False
        state.native_hold = False
        state.stage = "failed"
        state.control_log.append({"action": "fail_blocked_mission", "reason": reason})
        if state.narration:
            now_ts = float(ts if ts is not None else time.time())
            rx_xy = (self._last_pose[0], self._last_pose[1]) if self._last_pose is not None else (0.0, 0.0)
            cue = self.narration.emit_pacing(
                "route_blocked_stop",
                "路线持续受阻，引导已停止。",
                robot_xy=rx_xy,
                ts=now_ts,
            )
            if cue is not None:
                state.cues.append(cue)
        return {"stage": "failed", "state": "FAILED", "confirmed": True, "reason": reason}

    def _cancel_blocked_mission(
        self,
        state: GuideState,
        reason: str,
        rx: float,
        ry: float,
        ts: float,
        cues: list[NarrationCue],
    ) -> str:
        """Issue cancel against active motion owner and confirm stop before marking failed."""
        self._cancel_retry_ts = float(ts)
        self._cancel_pending_reason = reason
        self._blocked_stop_reason = reason
        confirmed = False

        if state.waypoint_mission_active and self._waypoints_client is not None:
            owned, own_reason = self._owns_active_waypoints(state)
            if not owned:
                if own_reason.startswith(("superseded_task_id:", "unowned_active_task_id:")):
                    # Active navd mission belongs to a newer or foreign task; retire locally.
                    self._retire_superseded(state, own_reason, failed=True)
                    return "fail_blocked_mission"
                # Status is unavailable or empty; stay armed in cancelling and retry next step.
                state.stage = "cancelling"
                state.control_log.append({"action": "cancel_status_pending", "reason": own_reason})
                return "cancel_pending"
            was_cancelling = state.stage == "cancelling"
            cancel_wp = getattr(self._waypoints_client, "cancel_waypoints", None)
            if callable(cancel_wp):
                if not was_cancelling and callable(self._on_cancel_requested):
                    try:
                        self._on_cancel_requested(reason)
                    except Exception:
                        pass
                receipt = _extract_cmd_receipt(cancel_wp(reason=reason))
                confirmed = _stopped_in_receipt(receipt)
                state.control_log.append(
                    {"action": "cancel_waypoints", "accepted": receipt["accepted"], "confirmed": confirmed, "reason": reason}
                )
        elif callable(self._cancel_fn):
            if state.stage != "cancelling" and callable(self._on_cancel_requested):
                try:
                    self._on_cancel_requested(reason)
                except Exception:
                    pass
            raw_res = self._cancel_fn(state.task_id, reason)
            receipt = {"accepted": raw_res, "raw": {}} if isinstance(raw_res, bool) else _extract_cmd_receipt(raw_res)
            confirmed = _stopped_in_receipt(receipt)
            state.control_log.append(
                {"action": "cancel_task", "accepted": receipt["accepted"], "confirmed": confirmed, "reason": reason}
            )
        elif not state.task_id:
            confirmed = True

        if not confirmed:
            state.stage = "cancelling"
            return "cancel_pending"

        self._cancel_pending_reason = ""
        state.waypoint_mission_active = False
        state.paused_for_companion = False
        state.native_hold = False
        state.stage = "failed"
        state.control_log.append({"action": "fail_blocked_mission", "reason": reason})
        if state.narration:
            cue = self.narration.emit_pacing(
                "route_blocked_stop",
                "路线持续受阻，引导已停止。",
                robot_xy=(rx, ry),
                ts=ts,
            )
            if cue is not None:
                cues.append(cue)
        return "fail_blocked_mission"

    def mark_arrived(
        self,
        robot_pose: tuple[float, float, float, float],
        *,
        confirmed: bool = True,
        ts: float | None = None,
        snapshot_id: str = "",
    ) -> NarrationCue | None:
        """Complete Stage 4 arrival pose framing and emit the arrival cue."""
        state = self.state
        if state is None:
            return None
        now_ts = float(ts if ts is not None else time.time())
        self._sync_arrival_anchor(state)
        state.stage = "arrived"
        state.arrival_framed = True
        state.paused_for_companion = False
        if not state.narration:
            return None
        cue = self.narration.emit_arrival(
            state.anchor.label or state.destination,
            confirmed=confirmed,
            robot_xy=(robot_pose[0], robot_pose[1]),
            ts=now_ts,
            snapshot_id=snapshot_id or state.anchor.snapshot_id,
        )
        if cue is not None:
            state.cues.append(cue)
        return cue

    def handle_reactive_qa(
        self,
        question: str,
        *,
        memory: Any | None,
        visible_labels: Sequence[str] = (),
    ) -> dict[str, Any]:
        """Answer a mid-tour user question read-only without cancelling the active task."""
        state = self.state
        result = self.narration.answer_reactive_qa(
            question,
            memory=memory,
            visible_labels=visible_labels,
        )
        if state is not None:
            state.qa_turns += 1
            result["active_task_id"] = state.task_id
            result["trip_id"] = state.trip_id
            result["stage"] = state.stage
        else:
            result["active_task_id"] = ""
            result["trip_id"] = ""
            result["stage"] = "idle"
        return result
