"""Navigation, localization, execution evidence and exploration."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Any, Iterable
from urllib.parse import quote

from ._common import _new_request_id
from .models import (
    CommandResult,
    NavigationStatus,
    NavigationTask,
    Pose2D,
    Position,
    _mapping,
    _parse_navigation_status,
)

if TYPE_CHECKING:
    from .client import LingTuClient


_NAVIGATION_FAILURE_STATES = frozenset({"FAILED", "CANCELLED"})
_WAYPOINT_TERMINAL_STATES = frozenset({"SUCCEEDED", "FAILED", "CANCELLED"})


def _normalize_waypoint(item: Any) -> dict[str, Any]:
    """Convert Pose2D, Position, tuple/list, or dict into a gateway waypoint payload."""
    if isinstance(item, dict):
        return dict(item)
    if isinstance(item, Pose2D):
        return {"x": float(item.x), "y": float(item.y), "yaw": float(item.yaw)}
    if isinstance(item, Position):
        return {"x": float(item.x), "y": float(item.y), "z": float(item.z)}
    if isinstance(item, (tuple, list)) and 2 <= len(item) <= 4:
        out: dict[str, Any] = {"x": float(item[0]), "y": float(item[1])}
        if len(item) >= 3 and item[2] is not None:
            out["z"] = float(item[2])
        if len(item) == 4 and item[3] is not None:
            out["yaw"] = float(item[3])
        return out
    raise ValueError(f"unsupported waypoint specification: {item!r}")


class NavigationClient:
    """Navigation, localization, execution evidence and exploration."""

    def __init__(self, client: LingTuClient) -> None:
        self._client = client

    def go(
        self, x: float, y: float, yaw: float | None = None, *,
        z: float | None = None, task_id: str | None = None, request_id: str | None = None,
        acceptance_radius_m: float | None = None, max_speed_mps: float | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Navigate in the active map; omitted yaw requests position only."""
        return self._goal("/api/v1/goal", x, y, yaw, z=z, task_id=task_id, request_id=request_id,
            acceptance_radius_m=acceptance_radius_m, max_speed_mps=max_speed_mps,
            client_id=client_id)

    def go_to_click(
        self, x: float, y: float, yaw: float | None = None, *,
        z: float | None = None, task_id: str | None = None, request_id: str | None = None,
        acceptance_radius_m: float | None = None, max_speed_mps: float | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Navigate to a 3D map click. Yaw is radians, omitted yaw requests position only."""
        return self._goal("/api/v1/navigate/click", x, y, yaw, z=z, task_id=task_id, request_id=request_id,
            acceptance_radius_m=acceptance_radius_m, max_speed_mps=max_speed_mps,
            client_id=client_id)

    def go_waypoints(
        self,
        waypoints: Iterable[Any],
        *,
        loop_mode: str = "once",
        loop_count: int = 1,
        loop_interval_s: float = 0.0,
        failure_policy: str = "stop",
        max_retries: int = 0,
        pass_through: bool = True,
        optimize_order: bool = False,
        acceptance_radius_m: float | None = None,
        max_speed_mps: float | None = None,
        task_id: str | None = None,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Navigate continuously through multiple waypoints (once, loop, ping_pong, or return_home)."""
        items = [_normalize_waypoint(wp) for wp in waypoints]
        if not items:
            raise ValueError("waypoints must be non-empty")
        resolved_request_id = str(request_id or "").strip() or _new_request_id()
        body: dict[str, Any] = {
            "waypoints": items,
            "loop_mode": loop_mode,
            "loop_count": int(loop_count),
            "loop_interval_s": float(loop_interval_s),
            "failure_policy": failure_policy,
            "max_retries": int(max_retries),
            "pass_through": bool(pass_through),
            "optimize_order": bool(optimize_order),
            "request_id": resolved_request_id,
            "client_id": client_id,
        }
        if task_id is not None:
            body["task_id"] = task_id
        if acceptance_radius_m is not None:
            body["default_radius_m"] = float(acceptance_radius_m)
        if max_speed_mps is not None:
            body["default_speed_mps"] = float(max_speed_mps)
        result = self._client._command("/api/v1/navigation/waypoints", body)
        if result.request_id is None:
            result.request_id = resolved_request_id
        return result

    def patrol(
        self,
        waypoints: Iterable[Any],
        *,
        ping_pong: bool = False,
        loops: int = 0,
        interval_s: float = 0.0,
        failure_policy: str = "skip",
        max_retries: int = 1,
        pass_through: bool = True,
        optimize_order: bool = False,
        max_speed_mps: float | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Start a repeating patrol (loop or ping_pong; loops=0 repeats until cancelled)."""
        return self.go_waypoints(
            waypoints,
            loop_mode="ping_pong" if ping_pong else "loop",
            loop_count=loops,
            loop_interval_s=interval_s,
            failure_policy=failure_policy,
            max_retries=max_retries,
            pass_through=pass_through,
            optimize_order=optimize_order,
            max_speed_mps=max_speed_mps,
            client_id=client_id,
        )

    def waypoints_status(self) -> dict[str, Any]:
        """Get current multi-point waypoint mission status."""
        return self._client._get("/api/v1/navigation/waypoints")

    def append_waypoints(
        self,
        waypoints: Iterable[Any],
        *,
        pass_through: bool = True,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Append waypoints onto an active or paused waypoint mission."""
        items = [_normalize_waypoint(wp) for wp in waypoints]
        if not items:
            raise ValueError("waypoints must be non-empty")
        resolved_request_id = str(request_id or "").strip() or _new_request_id()
        result = self._client._command(
            "/api/v1/navigation/waypoints/append",
            {
                "waypoints": items,
                "pass_through": bool(pass_through),
                "request_id": resolved_request_id,
                "client_id": client_id,
            },
        )
        if result.request_id is None:
            result.request_id = resolved_request_id
        return result

    def skip_waypoint(
        self,
        reason: str = "client_skip",
        *,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Skip the currently targeted waypoint and proceed to the next one."""
        return self._waypoint_control("skip", reason=reason, request_id=request_id, client_id=client_id)

    def jump_to_waypoint(
        self,
        target_index: int,
        reason: str = "client_jump",
        *,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Jump an active waypoint mission directly to target_index."""
        if target_index < 0:
            raise ValueError("target_index must be non-negative")
        return self._waypoint_control(
            "jump",
            reason=reason,
            request_id=request_id,
            client_id=client_id,
            target_index=int(target_index),
        )

    def pause_waypoints(
        self,
        reason: str = "client_pause",
        *,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Pause the active waypoint mission."""
        return self._waypoint_control("pause", reason=reason, request_id=request_id, client_id=client_id)

    def resume_waypoints(
        self,
        reason: str = "client_resume",
        *,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Resume a paused waypoint mission."""
        return self._waypoint_control("resume", reason=reason, request_id=request_id, client_id=client_id)

    def cancel_waypoints(
        self,
        reason: str = "client_cancel",
        *,
        request_id: str | None = None,
        client_id: str = "sdk",
    ) -> CommandResult:
        """Cancel the active waypoint mission."""
        return self._waypoint_control("cancel", reason=reason, request_id=request_id, client_id=client_id)

    def preview_route(
        self,
        waypoints: Iterable[Any],
        *,
        optimize_order: bool = False,
        closed_loop: bool = False,
        acceptance_radius_m: float | None = None,
        timeout_s: float | None = None,
    ) -> dict[str, Any]:
        """Preview a stitched multi-leg 3D path without starting motion."""
        items = [_normalize_waypoint(wp) for wp in waypoints]
        if not items:
            raise ValueError("waypoints must be non-empty")
        body: dict[str, Any] = {
            "waypoints": items,
            "optimize_order": bool(optimize_order),
            "closed_loop": bool(closed_loop),
        }
        if acceptance_radius_m is not None:
            body["acceptance_radius_m"] = float(acceptance_radius_m)
        if timeout_s is not None:
            body["timeout_s"] = float(timeout_s)
        return self._client._request_json("/api/v1/navigation/plan/multi", body)

    def wait_for_waypoints(
        self,
        task_id: str | None = None,
        *,
        timeout: float = 300.0,
        poll_interval: float = 0.5,
    ) -> dict[str, Any]:
        """Block until the active waypoint mission finishes or fails."""
        deadline = time.monotonic() + timeout
        last_state = "UNKNOWN"
        target_id = str(task_id or "").strip()
        while time.monotonic() < deadline:
            payload = self.waypoints_status()
            mission = _mapping(payload.get("mission"))
            if mission:
                observed_id = str(mission.get("task_id") or "").strip()
                if not target_id or observed_id == target_id:
                    last_state = str(mission.get("state") or "UNKNOWN").upper()
                    if last_state == "SUCCEEDED":
                        return mission
                    if last_state in _NAVIGATION_FAILURE_STATES:
                        raise RuntimeError(
                            f"Waypoint mission {last_state}: {mission.get('reason') or 'unknown reason'}"
                        )
            time.sleep(poll_interval)
        raise TimeoutError(f"Waypoint mission did not finish within {timeout}s (state={last_state})")

    def _waypoint_control(
        self,
        action: str,
        *,
        reason: str,
        request_id: str | None,
        client_id: str,
        target_index: int | None = None,
    ) -> CommandResult:
        resolved_request_id = str(request_id or "").strip() or _new_request_id()
        body: dict[str, Any] = {
            "reason": reason,
            "request_id": resolved_request_id,
            "client_id": client_id,
        }
        if target_index is not None:
            body["target_index"] = target_index
        result = self._client._command(f"/api/v1/navigation/waypoints/{action}", body)
        if result.request_id is None:
            result.request_id = resolved_request_id
        return result

    def _goal(
        self, path: str, x: float, y: float, yaw: float | None, *, z: float | None,
        task_id: str | None, request_id: str | None, acceptance_radius_m: float | None,
        max_speed_mps: float | None, client_id: str,
    ) -> CommandResult:
        resolved_request_id = str(request_id or "").strip() or _new_request_id()
        body: dict[str, Any] = {
            "x": x, "y": y, "yaw": yaw,
            "request_id": resolved_request_id, "client_id": client_id,
        }
        body.update({key: value for key, value in {
            "z": z,
            "task_id": task_id, "acceptance_radius_m": acceptance_radius_m,
            "max_speed_mps": max_speed_mps,
        }.items() if value is not None})
        result = self._client._command(path, body)
        if result.request_id is None:
            result.request_id = resolved_request_id
        return result

    def select_planner(
        self, name: str, *, request_id: str | None = None, client_id: str = "sdk",
    ) -> CommandResult:
        """Select SCAN while idle; success means the native switch completed."""
        return self._client._command("/api/v1/navigation/planner", {
            "name": name, "request_id": request_id or _new_request_id(), "client_id": client_id,
        })

    def cancel(
        self, reason: str = "client_cancel", *, task_id: str | None = None,
        request_id: str | None = None, client_id: str = "sdk",
    ) -> CommandResult:
        """Cancel an identified task, or the current task when omitted."""
        if task_id is not None:
            return self._control("cancel", task_id, reason, request_id, client_id)
        body = {"reason": reason, "client_id": client_id}
        if request_id is not None:
            body["request_id"] = request_id
        return self._client._command("/api/v1/navigation/cancel", body)

    def pause(
        self, task_id: str, *, reason: str = "operator_pause",
        request_id: str | None = None, client_id: str = "sdk",
    ) -> CommandResult:
        """Request pause; the receipt does not confirm physical standstill."""
        return self._control("pause", task_id, reason, request_id, client_id)

    def resume(
        self, task_id: str, *, reason: str = "operator_resume",
        request_id: str | None = None, client_id: str = "sdk",
    ) -> CommandResult:
        """Continue the same task without submitting a new goal."""
        return self._control("resume", task_id, reason, request_id, client_id)

    def set_speed_limit(
        self, task_id: str, max_speed_mps: float, *,
        request_id: str | None = None, client_id: str = "sdk",
    ) -> CommandResult:
        """Set the active task speed limit through native admission."""
        return self._control("speed-limit", task_id, "", request_id, client_id,
                             max_speed_mps=max_speed_mps)

    def _control(
        self, action: str, task_id: str, reason: str, request_id: str | None,
        client_id: str, **fields: float,
    ) -> CommandResult:
        task_id = str(task_id).strip()
        if not task_id:
            raise ValueError("task_id is required")
        body = {"task_id": task_id, "request_id": request_id or _new_request_id(),
                "client_id": client_id, "reason": reason, **fields}
        return self._client._command(
            f"/api/v1/navigation/tasks/{quote(task_id, safe='')}/{action}", body,
        )

    def wait_until_arrived(
        self,
        task_id: str | None = None,
        timeout: float = 120.0,
        poll_interval: float = 0.5,
    ) -> NavigationStatus:
        """Block until a navigation task completes.

        A task identity uses the task ledger. Without one, only the current v3
        task state is observed; no goal or legacy-status correlation is used.
        """
        normalized_task_id = str(task_id or "").strip()
        if normalized_task_id:
            return self._wait_for_navigation_task(
                normalized_task_id,
                timeout=timeout,
                poll_interval=poll_interval,
            )

        deadline = time.monotonic() + timeout
        last_state = "UNKNOWN"
        while time.monotonic() < deadline:
            result = self.status()
            last_state = result.task.state.upper()
            if last_state == "SUCCESS":
                return result
            if last_state in _NAVIGATION_FAILURE_STATES:
                raise RuntimeError(f"Navigation {last_state}: {result.task.reason or 'unknown reason'}")
            time.sleep(poll_interval)

        raise TimeoutError(f"Navigation did not complete within {timeout}s (state={last_state})")

    def status(self) -> NavigationStatus:
        """Get current navigation mission status."""
        raw = self._client._get("/api/v1/navigation/status")
        return _parse_navigation_status(raw)

    def task(self, task_id: str) -> dict[str, Any]:
        """Get lifecycle evidence for one stable navigation task identity."""
        normalized = str(task_id or "").strip()
        if not normalized:
            raise ValueError("task_id is required")
        return self._client._get(f"/api/v1/navigation/tasks/{quote(normalized, safe='')}")

    def path(self) -> dict[str, Any]:
        """Get the latest planned global path as a list of poses."""
        return self._client._get("/api/v1/path")

    def goal_status(self, request_id: str) -> dict[str, Any]:
        """Reconcile a goal submission using its caller-selected request identity."""
        return self._client._get(f"/api/v1/navigation/goals/{quote(request_id, safe='')}")

    def start_exploration(self) -> CommandResult:
        """Start autonomous frontier exploration."""
        return self._client._command("/api/v1/explore/start")

    def stop_exploration(self) -> CommandResult:
        """Stop autonomous frontier exploration."""
        return self._client._command("/api/v1/explore/stop")

    def exploration_status(self) -> dict[str, Any]:
        """Get exploration status."""
        return self._client._get("/api/v1/explore/status")

    def _wait_for_navigation_task(
        self,
        task_id: str,
        *,
        timeout: float,
        poll_interval: float,
    ) -> NavigationStatus:
        deadline = time.monotonic() + timeout
        last_state = "UNKNOWN"
        while time.monotonic() < deadline:
            payload = self.task(task_id)
            status_payload = _mapping(payload.get("status"))
            observed_task_id = str(status_payload.get("task_id") or payload.get("task_id") or "").strip()
            identity_matches = observed_task_id == task_id
            if payload.get("found") is True and status_payload and identity_matches:
                last_state = str(
                    status_payload.get("lifecycle_state_name") or status_payload.get("state_name") or "UNKNOWN"
                ).upper()
                result = NavigationStatus(
                    task=NavigationTask(
                        state=last_state,
                        task_id=task_id,
                        reason=str(
                            status_payload.get("failure_reason")
                            or status_payload.get("reason")
                            or payload.get("reason")
                            or ""
                        ),
                    ),
                    raw=dict(payload),
                )
                if last_state == "SUCCESS":
                    return result
                if last_state in _NAVIGATION_FAILURE_STATES:
                    reason = str(
                        status_payload.get("failure_reason")
                        or status_payload.get("reason")
                        or payload.get("reason")
                        or "unknown reason"
                    )
                    raise RuntimeError(f"Navigation {last_state}: {reason}")
            time.sleep(poll_interval)

        raise TimeoutError(f"Navigation task {task_id} did not complete within {timeout}s (state={last_state})")

    def relocalize(
        self,
        map_name: str,
        *,
        initial_pose: Pose2D,
        request_id: str | None = None,
    ) -> CommandResult:
        """Relocalize on the active map from a caller-provided pose seed."""
        body: dict[str, Any] = {
            "mode": "seeded",
            "map_name": map_name,
            "initial_pose": {
                "x": initial_pose.x,
                "y": initial_pose.y,
                "yaw": initial_pose.yaw,
            },
        }
        if request_id is not None:
            body["request_id"] = request_id
        return self._client._command("/api/v1/localization/relocalizations", body)

    def global_relocalize(
        self,
        map_name: str,
        *,
        request_id: str | None = None,
    ) -> CommandResult:
        """Relocalize on the active map without a pose seed."""
        body: dict[str, Any] = {"mode": "global", "map_name": map_name}
        if request_id is not None:
            body["request_id"] = request_id
        return self._client._command("/api/v1/localization/relocalizations", body)

    def start_map_tracking(
        self,
        map_name: str,
        *,
        request_id: str | None = None,
    ) -> CommandResult:
        """Start continuous alignment against the active map."""
        body: dict[str, Any] = {"map_name": map_name}
        if request_id is not None:
            body["request_id"] = request_id
        return self._client._command("/api/v1/localization/map-tracking", body)

    def localization_status(self) -> dict[str, Any]:
        """Get localization health: alignment, residual, fix quality."""
        return self._client._get("/api/v1/localization/status")

    def position(self) -> Position:
        """Get the current map-frame position."""
        position = self._client.system.state().odometry
        if position is None:
            raise RuntimeError("current map-frame position is unavailable")
        return position
