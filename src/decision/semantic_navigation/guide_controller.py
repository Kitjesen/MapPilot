"""Four-stage companion guide controller with escort pacing and critic feedback."""

from __future__ import annotations

import math
import re
import time
import uuid
from collections import deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field
from typing import Any

from decision.semantic_navigation.execution_critic import CriticAlert, ExecutionCritic
from decision.semantic_navigation.narration import NarrationCue, NarrationRouter
from decision.semantic_navigation.query import parse_object_query, parse_relation_filter

_FIND_SPLIT_RE = re.compile(r"(?:去找|去拿|去看看|帮我找|找一下|find\s+)", re.IGNORECASE)
_ROOM_PREFIX_RE = re.compile(r"^(?:请|麻烦|带我去|带我到|领我去|去|到|前往|go\s+to\s+|take\s+me\s+to\s+)", re.IGNORECASE)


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

    def to_dict(self) -> dict[str, Any]:
        return {
            "x": round(float(self.x), 3),
            "y": round(float(self.y), 3),
            "z": round(float(self.z), 3),
            "yaw": round(float(self.yaw), 4),
            "label": self.label,
            "place_id": self.place_id,
        }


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
        pause_fn: Callable[[str, str], Any] | None = None,
        resume_fn: Callable[[str, str], Any] | None = None,
        speed_fn: Callable[[str, float, str], Any] | None = None,
        escort_pause_m: float = 3.2,
        escort_slow_m: float = 2.0,
        escort_resume_m: float = 1.6,
        slow_speed_mps: float = 0.45,
        normal_speed_mps: float = 0.85,
        arrival_radius_m: float = 0.95,
    ) -> None:
        self.narration = narration_router or NarrationRouter()
        self.critic = critic or ExecutionCritic()
        self._pause_fn = pause_fn
        self._resume_fn = resume_fn
        self._speed_fn = speed_fn
        self._escort_pause_m = float(escort_pause_m)
        self._escort_slow_m = float(escort_slow_m)
        self._escort_resume_m = float(escort_resume_m)
        self._slow_speed_mps = float(slow_speed_mps)
        self._normal_speed_mps = float(normal_speed_mps)
        self._arrival_radius_m = float(arrival_radius_m)
        self.state: GuideState | None = None

    @property
    def active(self) -> bool:
        return self.state is not None and self.state.stage not in {"arrived", "cancelled", "failed"}

    def bind_task_id(self, task_id: str) -> None:
        if self.state is not None:
            self.state.task_id = str(task_id or "").strip()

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
            return GuideAnchor(
                kind="place",
                label=str(top.get("name") or top.get("room_label") or place_hint),
                target_xyz=(px, py, rz),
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
            yaw = _facing_yaw(prev_xy, (nx, ny))
            waypoints.append(GuideWaypoint(nx, ny, eff_z, yaw, str(node.name or node.room_label), node.place_id))
            prev_xy = (nx, ny)
        final_yaw = anchor.arrival_yaw if anchor.arrival_yaw else _facing_yaw(prev_xy, (tx, ty))
        waypoints.append(GuideWaypoint(tx, ty, eff_z, final_yaw, anchor.label, anchor.place_id))
        return waypoints

    def start_guide(
        self,
        destination: str,
        memory: Any | None,
        robot_pose: tuple[float, float, float, float],
        *,
        mode: str = "escort",
        narration: bool = True,
        task_id: str = "",
        snapshot_id: str = "",
        site: str = "",
        ts: float | None = None,
    ) -> GuideState:
        """Initialize a new four-stage guide session."""
        now_ts = float(ts if ts is not None else time.time())
        trip_id = f"guide-{uuid.uuid4().hex[:8]}"
        anchor = self.anchor_destination(destination, memory, robot_pose, snapshot_id=snapshot_id, site=site)
        waypoints = self.plan_waypoints((robot_pose[0], robot_pose[1]), anchor, memory, z=robot_pose[2])
        stage = "searching" if anchor.kind == "search_fallback" else "escorting"
        self.critic.reset()
        if anchor.target_xyz is not None:
            self.critic.bind_target(
                anchor.site or anchor.place_id or "destination",
                anchor.label,
                anchor.target_xyz,
                robot_pose,
            )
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
        )
        return self.state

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
    ) -> dict[str, Any]:
        """Advance critic, escort pacing, waypoint progress, and narration for one pose sample."""
        state = self.state
        if state is None:
            return {"stage": "idle", "cues": [], "alerts": [], "pacing_action": "", "arrival_pose": None}
        rx, ry, rz, ryaw = (float(v) for v in robot_pose[:4])
        cues: list[NarrationCue] = []
        pacing_action = ""

        # 1. Advisory GeometryExecutionCritic monitoring.
        if doorways:
            self.critic.update_entrances(doorways, (rx, ry, rz, ryaw))
        alerts = self.critic.step((rx, ry, rz, ryaw), instruction=state.destination)
        if alerts:
            state.critic_alerts.extend(alerts)
            if state.narration:
                for alert in alerts:
                    cue = self.narration.emit_critic(alert, robot_xy=(rx, ry), ts=ts)
                    if cue is not None:
                        cues.append(cue)

        # 2. Companion escort pacing strictly via owned pause/resume/speed callbacks.
        eff_dist = companion_distance_m
        if eff_dist is None and companion_xy is not None:
            eff_dist = math.hypot(float(companion_xy[0]) - rx, float(companion_xy[1]) - ry)
        if eff_dist is not None:
            state.companion_distance_m = round(float(eff_dist), 3)
        if state.mode == "escort" and eff_dist is not None and state.task_id:
            if eff_dist > self._escort_pause_m:
                if not state.paused_for_companion:
                    if callable(self._pause_fn):
                        self._pause_fn(state.task_id, "escort_companion_lag")
                    state.control_log.append(
                        {"action": "pause_navigation", "task_id": state.task_id, "distance_m": state.companion_distance_m}
                    )
                    state.paused_for_companion = True
                    state.stage = "paused_waiting_companion"
                    pacing_action = "pause_navigation"
                    if state.narration:
                        cue = self.narration.emit_pacing("escort_wait", "我在这里等你。", robot_xy=(rx, ry), ts=ts)
                        if cue is not None:
                            cues.append(cue)
            elif eff_dist > self._escort_slow_m:
                if not state.paused_for_companion and state.speed_limit_mps != self._slow_speed_mps:
                    if callable(self._speed_fn):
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
                    if callable(self._resume_fn):
                        self._resume_fn(state.task_id, "escort_companion_caught_up")
                    state.control_log.append(
                        {"action": "resume_navigation", "task_id": state.task_id, "distance_m": state.companion_distance_m}
                    )
                    state.paused_for_companion = False
                    state.stage = "escorting"
                    pacing_action = "resume_navigation"
                    if state.narration:
                        cue = self.narration.emit_pacing("escort_resume", "继续前进。", robot_xy=(rx, ry), ts=ts)
                        if cue is not None:
                            cues.append(cue)
                elif state.speed_limit_mps != self._normal_speed_mps:
                    if callable(self._speed_fn):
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

        # 3. Advance intermediate waypoints when reached.
        while state.waypoint_idx < len(state.waypoints) - 1:
            wp = state.waypoints[state.waypoint_idx]
            if math.hypot(wp.x - rx, wp.y - ry) <= self._arrival_radius_m:
                state.waypoint_idx += 1
            else:
                break

        # 4. Proactive tour narration (suppressed while waiting for companion).
        if state.narration and not state.paused_for_companion:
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
        }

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
            snapshot_id=snapshot_id,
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
