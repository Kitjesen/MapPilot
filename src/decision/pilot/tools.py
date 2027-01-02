"""Minimal 5-tool NavPilot action contract (digital map + physical pixel goals)."""

from __future__ import annotations

import asyncio
import inspect
import json
import math
from collections import OrderedDict
from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Any

from decision.pilot.map_snapshot import encode_png_data_url, render_route_map_png
from decision.pilot.observation import ObservationTicket
from decision.pilot.pose_buffer import Pose3D
from decision.pilot.raycaster import LidarPixelRaycaster, RaycastGoal
from decision.pilot.route_provider import (
    AmapAPIError,
    AmapRouteClient,
    MacroRoute,
    wgs84_to_gcj02,
)
from decision.pilot.state_gate import MotionStateGate, RobotMotionState

PILOT_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "move_pixel",
            "description": (
                "Move toward a visible traversable ground point in one of the current panoramic views. "
                "Non-blocking: replaces the active 3D goal immediately while the robot keeps moving."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "obs_id": {"type": "string", "description": "Observation ID of the current frame"},
                    "view_idx": {
                        "type": "integer",
                        "description": "Camera view index (0=front, 1=right, 2=back, 3=left)",
                        "minimum": 0,
                        "maximum": 3,
                    },
                    "u": {
                        "type": "number",
                        "description": "Normalized horizontal pixel coordinate in [0.0, 1.0] (left to right)",
                        "minimum": 0.0,
                        "maximum": 1.0,
                    },
                    "v": {
                        "type": "number",
                        "description": "Normalized vertical pixel coordinate in [0.0, 1.0] (top to bottom)",
                        "minimum": 0.0,
                        "maximum": 1.0,
                    },
                    "reason": {"type": "string", "description": "Brief intent for this waypoint"},
                },
                "required": ["obs_id", "view_idx", "u", "v"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "wait",
            "description": "Pause locomotion temporarily with active brake hold (traffic light, elevator/escalator, door, pedestrian) while keeping the task active.",
            "parameters": {
                "type": "object",
                "properties": {
                    "seconds": {"type": "number", "description": "Duration to wait in seconds (0.5-15)", "minimum": 0.5, "maximum": 15.0},
                    "reason": {"type": "string", "description": "Why the robot is waiting"},
                },
                "required": ["seconds", "reason"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "stop",
            "description": "Terminate the navigation task and halt the robot once the user's request is fulfilled or impossible.",
            "parameters": {
                "type": "object",
                "properties": {
                    "success": {"type": "boolean", "description": "True if the user's navigation request is completed"},
                    "summary": {"type": "string", "description": "Concise final summary"},
                },
                "required": ["success", "summary"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "poi_search",
            "description": "Search outdoor places / buildings / shops via Amap POI search to find candidate coordinates.",
            "parameters": {
                "type": "object",
                "properties": {
                    "query": {"type": "string", "description": "Place name or keywords to search"},
                    "region": {"type": "string", "description": "Optional city/district filter"},
                },
                "required": ["query"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "map_route_image",
            "description": (
                "Query an outdoor walking route to a destination and return a top-down navigation map image "
                "showing the robot's current position, heading arrow, crosswalks, and walking route."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "dest_lng": {"type": "number", "description": "Destination longitude (GCJ-02 from poi_search)"},
                    "dest_lat": {"type": "number", "description": "Destination latitude (GCJ-02 from poi_search)"},
                    "dest_name": {"type": "string", "description": "Destination label"},
                    "dest_id": {"type": "string", "description": "Optional Amap POI ID"},
                },
                "required": ["dest_lng", "dest_lat"],
            },
        },
    },
]

OPENXNAV_TOOLS = PILOT_TOOLS

DispatchGoalFn = Callable[..., dict[str, Any] | Awaitable[dict[str, Any]]]
StopMotionFn = Callable[[str], dict[str, Any] | Awaitable[dict[str, Any]]]
HoldMotionFn = Callable[[str, bool], dict[str, Any] | Awaitable[dict[str, Any]]]
SetPostureFn = Callable[[str, str], dict[str, Any] | Awaitable[dict[str, Any]]]


@dataclass
class PilotActionPorts:
    """Boundary callbacks injected by PilotModule/sim without importing nav or gateway packages."""

    dispatch_goal: DispatchGoalFn
    stop_motion: StopMotionFn
    amap_client: AmapRouteClient | None = None
    hold_motion: HoldMotionFn | None = None
    set_posture: SetPostureFn | None = None
    current_pose: Callable[[], Pose3D | None] | None = None


OpenXNavActionPorts = PilotActionPorts


@dataclass
class ToolExecOutcome:
    """Structured result of executing one NavPilot tool call."""

    tool_name: str
    ok: bool
    payload: dict[str, Any]
    image_data_urls: tuple[str, ...] = ()
    raycast_goal: RaycastGoal | None = None
    route: MacroRoute | None = None
    wait_seconds: float = 0.0
    terminal: bool = False
    terminal_success: bool = False
    terminal_summary: str = ""

    def payload_json(self) -> str:
        return json.dumps(self.payload, ensure_ascii=False)


class PilotToolExecutor:
    """Executes the 5 NavPilot tools against capture-time ObservationTickets and action ports."""

    def __init__(
        self,
        *,
        session_task_id: str,
        raycaster: LidarPixelRaycaster,
        ports: PilotActionPorts,
        max_ticket_cache: int = 16,
    ) -> None:
        self.session_task_id = session_task_id
        self.raycaster = raycaster
        self.ports = ports
        self._max_ticket_cache = max(4, int(max_ticket_cache))
        self._tickets: OrderedDict[str, ObservationTicket] = OrderedDict()
        self._latest_ticket: ObservationTicket | None = None
        self.active_route: MacroRoute | None = None
        self.state_gate = MotionStateGate()

    @property
    def motion_state(self) -> RobotMotionState:
        return self.state_gate.state

    def register_ticket(self, ticket: ObservationTicket) -> None:
        self._tickets[ticket.obs_id] = ticket
        self._tickets.move_to_end(ticket.obs_id)
        self._latest_ticket = ticket
        self.state_gate.sync_observation(ticket.motion_state)
        while len(self._tickets) > self._max_ticket_cache:
            self._tickets.popitem(last=False)

    async def execute(self, tool_name: str, args: dict[str, Any]) -> ToolExecOutcome:
        if tool_name == "move_pixel":
            return await self._exec_move_pixel(args)
        if tool_name == "wait":
            return await self._exec_wait(args)
        if tool_name == "stop":
            return await self._exec_stop(args)
        if tool_name == "poi_search":
            return await asyncio.to_thread(self._exec_poi_search, args)
        if tool_name == "map_route_image":
            return await asyncio.to_thread(self._exec_map_route_image, args)
        return ToolExecOutcome(
            tool_name=tool_name,
            ok=False,
            payload={"ok": False, "error": f"unknown_tool:{tool_name}"},
        )

    async def _exec_move_pixel(self, args: dict[str, Any]) -> ToolExecOutcome:
        obs_id = str(args.get("obs_id") or "").strip()
        ticket = self._tickets.get(obs_id) if obs_id else self._latest_ticket
        if ticket is None:
            return ToolExecOutcome(
                tool_name="move_pixel",
                ok=False,
                payload={"ok": False, "error": "unknown_or_expired_obs_id", "obs_id": obs_id},
            )
        try:
            view_idx = int(args["view_idx"])
            u = float(args["u"])
            v = float(args["v"])
        except (KeyError, TypeError, ValueError):
            return ToolExecOutcome(
                tool_name="move_pixel",
                ok=False,
                payload={"ok": False, "error": "invalid_pixel_arguments"},
            )

        gate = self.state_gate.check_move()
        if not gate.allowed:
            return ToolExecOutcome(
                tool_name="move_pixel",
                ok=False,
                payload={
                    "ok": False,
                    "error": gate.reason,
                    "posture": self.state_gate.state.posture.value,
                    "motion_phase": self.state_gate.state.motion_phase.value,
                },
            )
        if gate.pre_action == "stand_up" and self.ports.set_posture is None:
            return ToolExecOutcome(
                tool_name="move_pixel",
                ok=False,
                payload={
                    "ok": False,
                    "error": "robot_sitting_no_stand_callback",
                    "posture": self.state_gate.state.posture.value,
                },
            )

        # Ground pixel before releasing brake or changing posture so an invalid click never drops hold.
        rg = self.raycaster.project_pixel_to_3d(ticket, view_idx, u, v)
        if not rg.ok:
            return ToolExecOutcome(
                tool_name="move_pixel",
                ok=False,
                payload={"ok": False, "error": rg.reason, "obs_id": ticket.obs_id, "view_idx": view_idx},
                raycast_goal=rg,
            )

        # D-03a: guard against behind-robot U-turns when robot passed capture-time goal during VLM latency.
        if self.ports.current_pose is not None:
            now_pose = self.ports.current_pose()
            if now_pose is not None:
                cap = ticket.body_pose
                mx = now_pose.x - cap.x
                my = now_pose.y - cap.y
                moved_m = math.hypot(mx, my)
                if moved_m >= 0.45:
                    mux, muy = mx / moved_m, my / moved_m
                    cap_gx = rg.goal_xyz[0] - cap.x
                    cap_gy = rg.goal_xyz[1] - cap.y
                    cap_dist = math.hypot(cap_gx, cap_gy)
                    forward_intent = (cap_gx * mux + cap_gy * muy) / max(cap_dist, 1e-6)
                    rem_along = (rg.goal_xyz[0] - now_pose.x) * mux + (rg.goal_xyz[1] - now_pose.y) * muy
                    cross_err = abs(-(rg.goal_xyz[0] - now_pose.x) * muy + (rg.goal_xyz[1] - now_pose.y) * mux)
                    if forward_intent > 0.5 and rem_along < 0.25 and cross_err < 1.2:
                        return ToolExecOutcome(
                            tool_name="move_pixel",
                            ok=True,
                            payload={
                                "ok": True,
                                "skipped_stale_behind_robot": True,
                                "obs_id": ticket.obs_id,
                                "moved_during_reasoning_m": round(moved_m, 3),
                                "remaining_along_m": round(rem_along, 3),
                                "goal_xyz": list(rg.goal_xyz),
                                "note": "Robot already passed capture-time goal during VLM latency; keeping forward motion.",
                            },
                            raycast_goal=rg,
                        )

        if gate.pre_action == "stand_up" and self.ports.set_posture is not None:
            raw_stand = self.ports.set_posture("stand", "pilot_move")
            stand_res = await raw_stand if inspect.isawaitable(raw_stand) else raw_stand
            if isinstance(stand_res, dict) and not bool(stand_res.get("ok", True)):
                return ToolExecOutcome(
                    tool_name="move_pixel",
                    ok=False,
                    payload={
                        "ok": False,
                        "error": str(stand_res.get("error") or "stand_up_failed"),
                        "posture": self.state_gate.state.posture.value,
                    },
                )
            self.state_gate.mark_standing()
        elif gate.pre_action == "release_brake" and self.ports.hold_motion is not None:
            raw_rel = self.ports.hold_motion("pilot_resume_move", False)
            if inspect.isawaitable(raw_rel):
                await raw_rel
            self.state_gate.mark_standing()

        gx, gy, gz = rg.goal_xyz
        raw_res = self.ports.dispatch_goal(
            x=gx,
            y=gy,
            z=gz,
            yaw_rad=rg.goal_yaw_rad,
            task_id=self.session_task_id,
            continue_motion=True,
        )
        nav_res = await raw_res if inspect.isawaitable(raw_res) else raw_res
        accepted = bool(nav_res.get("ok", nav_res.get("accepted", True))) if isinstance(nav_res, dict) else True
        if accepted:
            self.state_gate.mark_moving(goal_dist_m=rg.distance_m)
        payload = {
            "ok": accepted,
            "obs_id": ticket.obs_id,
            "view_idx": view_idx,
            "u": round(u, 4),
            "v": round(v, 4),
            "goal_xyz": list(rg.goal_xyz),
            "distance_m": rg.distance_m,
            "source": rg.source,
            "posture": self.state_gate.state.posture.value,
            "motion_phase": self.state_gate.state.motion_phase.value,
            "task_id": self.session_task_id,
            "continue_motion": True,
            "nav": nav_res if isinstance(nav_res, dict) else {"status": str(nav_res)},
        }
        return ToolExecOutcome(tool_name="move_pixel", ok=accepted, payload=payload, raycast_goal=rg)

    async def _exec_wait(self, args: dict[str, Any]) -> ToolExecOutcome:
        try:
            seconds = max(0.5, min(15.0, float(args.get("seconds", 2.0))))
        except (TypeError, ValueError):
            seconds = 2.0
        reason = str(args.get("reason") or "waiting")
        if self.ports.hold_motion is not None:
            raw_res = self.ports.hold_motion(f"pilot_wait:{reason}", True)
        else:
            raw_res = self.ports.stop_motion(f"pilot_wait:{reason}")
        if inspect.isawaitable(raw_res):
            await raw_res
        self.state_gate.mark_waiting(brake_locked=True)
        return ToolExecOutcome(
            tool_name="wait",
            ok=True,
            payload={
                "ok": True,
                "action": "wait",
                "seconds": seconds,
                "reason": reason,
                "brake_locked": True,
                "posture": self.state_gate.state.posture.value,
                "motion_phase": self.state_gate.state.motion_phase.value,
            },
            wait_seconds=seconds,
        )

    async def _exec_stop(self, args: dict[str, Any]) -> ToolExecOutcome:
        # Default False so truncated/empty stop tool arguments never falsely report success.
        success = bool(args.get("success", False))
        summary = str(args.get("summary") or ("task completed" if success else "task stopped"))
        if self.state_gate.state.brake_locked and self.ports.hold_motion is not None:
            raw_rel = self.ports.hold_motion("pilot_stop_release", False)
            if inspect.isawaitable(raw_rel):
                await raw_rel
        raw_res = self.ports.stop_motion("pilot_stop")
        if inspect.isawaitable(raw_res):
            await raw_res
        self.state_gate.mark_stopped()
        return ToolExecOutcome(
            tool_name="stop",
            ok=True,
            payload={
                "ok": True,
                "action": "stop",
                "success": success,
                "summary": summary,
                "posture": self.state_gate.state.posture.value,
                "motion_phase": self.state_gate.state.motion_phase.value,
            },
            terminal=True,
            terminal_success=success,
            terminal_summary=summary,
        )

    def _exec_poi_search(self, args: dict[str, Any]) -> ToolExecOutcome:
        client = self.ports.amap_client
        if client is None:
            return ToolExecOutcome(
                tool_name="poi_search",
                ok=False,
                payload={"ok": False, "error": "amap_client_unconfigured"},
            )
        query = str(args.get("query") or "").strip()
        if not query:
            return ToolExecOutcome(tool_name="poi_search", ok=False, payload={"ok": False, "error": "empty_query"})
        region = str(args.get("region") or "").strip() or None
        try:
            pois = client.search_poi(query, region=region, page_size=5)
        except AmapAPIError as exc:
            return ToolExecOutcome(tool_name="poi_search", ok=False, payload={"ok": False, "error": str(exc)})
        items = [
            {
                "id": p.poi_id,
                "name": p.name,
                "address": p.address,
                "lng": round(p.lnglat[0], 6),
                "lat": round(p.lnglat[1], 6),
                "type": p.type_name,
            }
            for p in pois
        ]
        return ToolExecOutcome(tool_name="poi_search", ok=True, payload={"ok": True, "query": query, "pois": items})

    def _exec_map_route_image(self, args: dict[str, Any]) -> ToolExecOutcome:
        client = self.ports.amap_client
        if client is None:
            return ToolExecOutcome(
                tool_name="map_route_image",
                ok=False,
                payload={"ok": False, "error": "amap_client_unconfigured"},
            )
        try:
            dest_lng = float(args["dest_lng"])
            dest_lat = float(args["dest_lat"])
        except (KeyError, TypeError, ValueError):
            return ToolExecOutcome(
                tool_name="map_route_image",
                ok=False,
                payload={"ok": False, "error": "invalid_destination_coordinates"},
            )
        if not (math.isfinite(dest_lng) and math.isfinite(dest_lat)):
            return ToolExecOutcome(
                tool_name="map_route_image",
                ok=False,
                payload={"ok": False, "error": "non_finite_destination_coordinates"},
            )
        dest_name = str(args.get("dest_name") or "Destination")
        dest_id = str(args.get("dest_id") or "").strip() or None

        ticket = self._latest_ticket
        robot_xy = (ticket.body_pose.x, ticket.body_pose.y) if ticket is not None else (0.0, 0.0)
        robot_yaw = ticket.body_pose.yaw if ticket is not None else 0.0
        accuracy_m = ticket.gnss.accuracy_m if (ticket is not None and ticket.gnss is not None) else None

        if ticket is not None and ticket.gnss is not None:
            g = ticket.gnss
            if (
                g.fix_type <= 0
                or not (math.isfinite(g.latitude) and math.isfinite(g.longitude))
                or (g.accuracy_m is not None and (not math.isfinite(g.accuracy_m) or g.accuracy_m > 25.0))
            ):
                return ToolExecOutcome(
                    tool_name="map_route_image",
                    ok=False,
                    payload={
                        "ok": False,
                        "error": "gnss_fix_lost_or_degraded",
                        "fix_type": g.fix_type,
                        "accuracy_m": g.accuracy_m,
                        "note": "GNSS fix unavailable or degraded indoors; continue using visual move_pixel navigation.",
                    },
                )
            origin_gcj = (
                wgs84_to_gcj02(g.longitude, g.latitude)
                if client.georef.gcj02_enabled
                else (g.longitude, g.latitude)
            )
            origin_is_lnglat = True
            origin_arg = origin_gcj
        else:
            origin_is_lnglat = False
            origin_arg = robot_xy

        try:
            routes = client.plan_walking(
                origin_arg,
                (dest_lng, dest_lat),
                origin_is_lnglat=origin_is_lnglat,
                dest_is_lnglat=True,
                destination_id=dest_id,
                alternative_route=3,
            )
        except AmapAPIError as exc:
            return ToolExecOutcome(tool_name="map_route_image", ok=False, payload={"ok": False, "error": str(exc)})
        if not routes:
            return ToolExecOutcome(tool_name="map_route_image", ok=False, payload={"ok": False, "error": "no_route_found"})

        best = next((r for r in routes if not r.contains_forbidden_facility), routes[0])
        self.active_route = best
        png_bytes = render_route_map_png(
            best,
            robot_xy=robot_xy,
            robot_yaw_rad=robot_yaw,
            dest_name=dest_name,
            accuracy_m=accuracy_m,
        )
        data_url = encode_png_data_url(png_bytes)
        steps_summary = [
            {
                "index": s.index,
                "instruction": s.instruction,
                "distance_m": round(s.step_distance_m, 1),
                "facility": s.facility.value,
            }
            for s in best.steps[:12]
        ]
        return ToolExecOutcome(
            tool_name="map_route_image",
            ok=True,
            payload={
                "ok": True,
                "destination": dest_name,
                "distance_m": round(best.distance_m, 1),
                "duration_s": round(best.duration_s, 1),
                "steps": steps_summary,
                "robot_yaw_deg": round(math.degrees(robot_yaw), 1),
                "note": "Top-down north-up walking route image attached; red=DEST, blue=route, amber=crosswalk, green arrow=robot.",
            },
            image_data_urls=(data_url,),
            route=best,
        )


OpenXNavToolExecutor = PilotToolExecutor
