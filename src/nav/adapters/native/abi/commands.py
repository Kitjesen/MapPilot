"""NativeCommandSession mixin: task, mode, planner, exploration, and external control RPCs."""

from __future__ import annotations

import ctypes
import math
from typing import Any

from .structs import (
    NATIVE_COMMAND_ABI_VERSION,
    NativeCommandClientError,
    NATIVE_JOINT_STATE_MAX_JOINTS,
    NATIVE_MAP_SCENE_MAX_GRID_CELLS_PER_LAYER,
    NATIVE_MAP_SCENE_MAX_PAYLOAD_BYTES,
    NATIVE_MAP_SCENE_MAX_POINTS_PER_LAYER,
    NATIVE_MAP_SCENE_MAX_TOTAL_GRID_CELLS,
    NATIVE_MAP_SCENE_MAX_TOTAL_POINTS,
    NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES,
    NATIVE_SEMANTIC_VIEW_MAX_VIEWS,
    NATIVE_TRAVERSABILITY_MAX_CELLS,
    _NativeExternalJoint,
    _NativeSlamCommandResponse,
    _NativeExternalState,
    _NativeJointState,
    _NativeOperatorMotionStatus,
    _NativeNavigationState,
    _NativeNavigationGoalStatus,
    _NativeNavigationCommandReceipt,
    _NativeInspectionTaskEvent,
    _NativeExplorationCommandReceipt,
    _NativeExplorationRunEvent,
    _NativePathPoint,
    _NativePathHeader,
    _NativePlanResult,
    _NativeSemanticCameraView,
    _NativeSemanticViewCandidate,
    _NativeSemanticViewResult,
    _NativeTraversabilityGridHeader,
    _NativeMapScenePoint,
    _NativeOperatorMotionReceipt,
    _NativeMapSceneGridHeader,
    _NativeMapSceneHeader,
    _NativeMapSceneBuffers,
    _NativeMapSceneHealth,
)


class _CommandsMixin:
    def call_with_exploration_receipt(
        self,
        function_name: str,
        *args: object,
    ) -> dict[str, object]:
        """Invoke one exploration command and return its correlated ACK."""

        function = self._func(function_name)
        receipt = _NativeExplorationCommandReceipt()
        with self._call_scope() as handle:
            result = int(function(handle, *args, ctypes.byref(receipt)))
            if result != 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "accepted": bool(receipt.accepted),
                "request_id": self._decode_fixed_text(receipt.request_id),
                "exploration_run_id": self._decode_fixed_text(
                    receipt.exploration_run_id
                ),
                "reason": self._decode_fixed_text(receipt.reason),
                "duplicate": bool(receipt.duplicate),
            }

    def query_semantic_views(
        self,
        *,
        boot_id: str,
        map_id: str,
        map_content_epoch: int,
        frame_id: str,
        frame_epoch: int,
        reference_z: float,
        camera_range_m: float,
        camera_horizontal_fov_rad: float,
        views: list[dict[str, object]] | None,
        timeout_ms: int,
    ) -> dict[str, object]:
        """Query native 3D observation candidates without issuing motion."""

        views = list(views or [])
        if len(views) > NATIVE_SEMANTIC_VIEW_MAX_VIEWS:
            raise ValueError(
                f"semantic view history exceeds {NATIVE_SEMANTIC_VIEW_MAX_VIEWS} views"
            )
        view_buffer = (_NativeSemanticCameraView * len(views))()
        for index, view in enumerate(views):
            view_buffer[index] = _NativeSemanticCameraView(
                float(view["x"]),
                float(view["y"]),
                float(view["yaw"]),
                float(view.get("range_m", camera_range_m)),
                float(view.get("horizontal_fov_rad", camera_horizontal_fov_rad)),
            )
        result = _NativeSemanticViewResult()
        function = self._func("lingtu_nav_client_query_semantic_views")
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    str(boot_id).encode("utf-8"),
                    str(map_id).encode("utf-8"),
                    int(map_content_epoch),
                    str(frame_id or "map").encode("utf-8"),
                    int(frame_epoch),
                    float(reference_z),
                    float(camera_range_m),
                    float(camera_horizontal_fov_rad),
                    view_buffer if views else None,
                    len(views),
                    max(1, int(timeout_ms)),
                    ctypes.byref(result),
                )
            )
            if status < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if status != 0:
                raise NativeCommandClientError(
                    f"native semantic view query returned unexpected status {status}"
                )
            count = int(result.candidate_count)
            if count > NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES:
                raise NativeCommandClientError(
                    "native semantic view query exceeded candidate capacity"
                )
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": self._decode_fixed_text(result.frame_id),
                "request_id": self._decode_fixed_text(result.request_id),
                "boot_id": self._decode_fixed_text(result.boot_id),
                "map_id": self._decode_fixed_text(result.map_id),
                "map_content_epoch": int(result.map_content_epoch),
                "frame_epoch": int(result.frame_epoch),
                "reference_z": float(result.reference_z),
                "available": bool(result.available),
                "geometry_exhausted": bool(result.geometry_exhausted),
                "reason": self._decode_fixed_text(result.reason),
                "candidates": [
                    {
                        "x": float(candidate.x),
                        "y": float(candidate.y),
                        "z": float(candidate.z),
                        "yaw": float(candidate.yaw),
                        "score": float(candidate.score),
                        "route_cost_m": float(candidate.route_cost_m),
                        "visible_cells": int(candidate.visible_cells),
                    }
                    for candidate in result.candidates[:count]
                ],
            }

    def start_navigation_task(
        self,
        task_id: str,
        request_id: str,
        x: float,
        y: float,
        z: float,
        yaw: float | None,
        max_speed_mps: float | None = None,
        acceptance_radius_m: float | None = None,
        map_id: str | None = None,
        map_content_epoch: int = 0,
        continue_motion: bool = False,
    ) -> dict[str, object]:
        """Submit one navigation task and return the correlated native ACK."""

        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        expected_map_id = str(map_id or "").strip()
        expected_map_epoch = int(map_content_epoch)
        if bool(expected_map_id) != (expected_map_epoch > 0):
            raise ValueError(
                "saved-map goal requires map_id and positive map_content_epoch together"
            )
        speed = 0.0 if max_speed_mps is None else float(max_speed_mps)
        radius = 0.0 if acceptance_radius_m is None else float(acceptance_radius_m)
        if not math.isfinite(speed) or speed < 0.0 or not math.isfinite(radius) or radius < 0.0:
            raise ValueError("goal constraints must be nonnegative and finite")
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_start_task"),
            task.encode("utf-8"),
            request.encode("utf-8"),
            float(x),
            float(y),
            float(z),
            math.nan if yaw is None else float(yaw),
            expected_map_id.encode("utf-8"),
            expected_map_epoch,
            speed,
            radius,
            1 if continue_motion else 0,
            self.goal_timeout_ms,
        )

    def cancel_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Cancel one logical navigation task and return the correlated ACK."""

        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_cancel_task"),
            task.encode("utf-8"),
            request.encode("utf-8"),
            str(reason or "cancel").encode("utf-8"),
            self.cancel_timeout_ms,
        )

    def preview_plan(
        self,
        request_id: str,
        x: float,
        y: float,
        z: float,
        *,
        acceptance_radius_m: float | None = None,
    ) -> dict[str, object]:
        """Run the endpoint planner without creating a navigation task."""

        request = str(request_id or "").strip()
        if not request:
            raise ValueError("request_id is required")
        acceptance_radius = (
            0.0 if acceptance_radius_m is None else float(acceptance_radius_m)
        )
        function = self._func("lingtu_nav_client_preview_plan")
        result = _NativePlanResult()
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    request.encode("utf-8"),
                    float(x),
                    float(y),
                    float(z),
                    acceptance_radius,
                    self.goal_timeout_ms,
                    ctypes.byref(result),
                    None,
                    0,
                )
            )
            point_count = int(result.point_count)
            if status == 1:
                if point_count:
                    raise NativeCommandClientError(
                        "native plan preview skipped the required path buffer probe"
                    )
                path: list[dict[str, float]] = []
            elif status == 2:
                point_buffer = (_NativePathPoint * point_count)()
                status = int(
                    function(
                        handle,
                        request.encode("utf-8"),
                        float(x),
                        float(y),
                        float(z),
                        acceptance_radius,
                        self.goal_timeout_ms,
                        ctypes.byref(result),
                        point_buffer,
                        point_count,
                    )
                )
                if status != 1:
                    if status < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError(
                        "native plan preview did not complete its buffered copy"
                    )
                actual_count = int(result.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError(
                        "native plan preview returned inconsistent point count"
                    )
                path = [
                    {"x": float(point.x), "y": float(point.y), "z": float(point.z)}
                    for point in point_buffer[:actual_count]
                ]
            else:
                if status < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    f"native plan preview returned unexpected status {status}"
                )
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": self._decode_fixed_text(result.frame_id),
                "request_id": self._decode_fixed_text(result.request_id),
                "feasible": bool(result.feasible),
                "start_valid": bool(result.start_valid),
                "reason": self._decode_fixed_text(result.reason),
                "elapsed_ms": float(result.elapsed_ms),
                "planner": self._decode_fixed_text(result.planner),
                "start": {
                    "x": float(result.start.x),
                    "y": float(result.start.y),
                    "z": float(result.start.z),
                },
                "goal": {
                    "x": float(result.goal.x),
                    "y": float(result.goal.y),
                    "z": float(result.goal.z),
                },
                "point_count": int(result.point_count),
                "path": path,
            }

    def select_navigation_planner(self, name: str, request_id: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_select_planner"),
            name.encode("utf-8"),
            request_id.encode("utf-8"),
            10000,
        )

    def configure_navigation_mode(
        self,
        *,
        control_mode: int,
        teleop_local_planner: bool,
        map_path: str = "",
        map_id: str = "",
        map_content_epoch: int = 0,
        map_frame: str = "map",
        mode_name: str = "",
        request_id: str = "",
        reason: str = "mode_switch",
        timeout_ms: int = 10000,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_configure_mode"),
            int(control_mode),
            1 if teleop_local_planner else 0,
            str(map_path or "").encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(mode_name or "").encode("utf-8"),
            str(request_id or "").encode("utf-8"),
            str(reason or "mode_switch").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def prewarm_navigation_map(
        self,
        *,
        map_path: str,
        map_id: str,
        map_content_epoch: int,
        map_frame: str = "map",
        request_id: str = "",
        reason: str = "save_map_prewarm",
        timeout_ms: int = 2000,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_prewarm_map"),
            str(map_path or "").encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(request_id or "").encode("utf-8"),
            str(reason or "save_map_prewarm").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def slam_command(
        self,
        action: str,
        *,
        map_path: str = "",
        initial_pose: tuple[float, ...] | None = None,
        timeout_ms: int = 20000,
        request_id: str = "",
    ) -> dict[str, object]:
        """Issue one SLAM mode/relocalization command over the resident DDS participant."""

        has_pose = initial_pose is not None
        px = float(initial_pose[0]) if has_pose else 0.0
        py = float(initial_pose[1]) if has_pose else 0.0
        if has_pose and len(initial_pose) == 4:
            pz = float(initial_pose[2])
            pyaw = float(initial_pose[3])
        elif has_pose:
            pz = 0.0
            pyaw = float(initial_pose[2])
        else:
            pz = 0.0
            pyaw = 0.0
        # slamd's wire protocol uses underscored action names (e.g. start_odometry),
        # while RuntimeModeController passes CLI-style hyphenated names (start-odometry).
        wire_action = str(action or "").strip().replace("-", "_")
        response = _NativeSlamCommandResponse()
        function = self._func("lingtu_nav_client_slam_command")
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    wire_action.encode("utf-8"),
                    str(map_path or "").encode("utf-8"),
                    1 if has_pose else 0,
                    px,
                    py,
                    pz,
                    pyaw,
                    max(100, int(timeout_ms)),
                    str(request_id or "").encode("utf-8"),
                    ctypes.byref(response),
                )
            )
            if status != 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "success": bool(response.success),
                "map_loaded": bool(response.map_loaded),
                "request_id": self._decode_fixed_text(response.request_id),
                "action": self._decode_fixed_text(response.action),
                "engine": self._decode_fixed_text(response.engine),
                "state": self._decode_fixed_text(response.state),
                "message": self._decode_fixed_text(response.message),
                "quality": float(response.quality),
            }

    def configure_exploration_route(
        self,
        *,
        route: str,
        product_session_id: str,
        map_id: str = "",
        map_content_epoch: int = 0,
        map_frame: str = "map",
        occupancy_path: str = "",
        request_id: str = "",
        reason: str = "mode_switch",
        timeout_ms: int = 5000,
    ) -> dict[str, object]:
        return self.call_with_exploration_receipt(
            "lingtu_nav_client_configure_exploration_route",
            str(request_id or "").encode("utf-8"),
            str(route).encode("utf-8"),
            str(product_session_id).encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(occupancy_path or "").encode("utf-8"),
            str(reason or "mode_switch").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def set_navigation_task_speed_limit(
        self, task_id: str, request_id: str, max_speed_mps: float,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_set_task_speed_limit"),
            task_id.encode("utf-8"),
            request_id.encode("utf-8"),
            max_speed_mps,
            self.cancel_timeout_ms,
        )

    def pause_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Request a stop-confirmed pause for one logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_pause_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_pause",
        )

    def resume_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Request continuation of the same paused logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_resume_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_resume",
        )

    def resume_autonomy_with_receipt(
        self,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Release manual takeover and return the correlated native ACK."""

        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_resume_autonomy_with_receipt"),
            str(request_id or "").encode("utf-8"),
            str(reason or "resume_autonomy").encode("utf-8"),
            self.cancel_timeout_ms,
        )

    def posture(self, action: str, request_id: str, reason: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func(f"lingtu_nav_client_{action}"),
            request_id.encode("utf-8"),
            reason.encode("utf-8"),
            max(10000, self.cancel_timeout_ms),
        )

    def switch_profile(self, name: str, request_id: str, reason: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_switch_profile"),
            request_id.encode("utf-8"),
            name.encode("utf-8"),
            reason.encode("utf-8"),
            max(10000, self.cancel_timeout_ms),
        )

    def external_control(self, kind, session_id, reason, request_id):
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_external_control"),
            kind,
            session_id.encode(),
            str(request_id or "").encode(),
            reason.encode(),
            max(10000, self.cancel_timeout_ms),
        )

    def external_frame(self, session_id, sequence, joints, input_window):
        if len(joints) != 16 or not 1 <= sequence <= 0xFFFFFFFFFFFFFFFF:
            raise ValueError("external frame requires 16 joints and positive uint64 sequence")
        targets = (_NativeExternalJoint * 16)(
            *[
                _NativeExternalJoint(
                    *(float(joint[field]) for field in ("q", "dq", "kp", "kd", "tau"))
                )
                for joint in joints
            ]
        )
        function = self._func("lingtu_nav_client_external_frame")
        with self._call_scope() as handle:
            if function(handle, session_id.encode(), sequence, input_window, targets, 16) < 0:
                raise NativeCommandClientError(self.last_error(handle))
        return True

    def external_heartbeat(self, session_id):
        function = self._func("lingtu_nav_client_external_heartbeat")
        with self._call_scope() as handle:
            if function(handle, session_id.encode()) < 0:
                raise NativeCommandClientError(self.last_error(handle))
        return True

    def external_status(self):
        function = self._func("lingtu_nav_client_external_status")
        state = _NativeExternalState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        return {
            "session_id": self._decode_fixed_text(state.session_id),
            "selected": bool(state.selected),
            "active": bool(state.active),
            "motors_enabled": bool(state.motors_enabled),
            "fresh": bool(state.fresh),
            "last_sequence": int(state.last_sequence),
            "joint_count": int(state.joint_count),
            "reason": self._decode_fixed_text(state.reason),
            "input_window": int(state.input_window),
            "motor_disable_confirmed": bool(state.motor_disable_confirmed),
        }

    def _request_navigation_task_lifecycle(
        self,
        symbol: str,
        *,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        function = self._func(symbol)
        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        if task == request:
            raise ValueError("task_id and request_id must be distinct")
        return self._write_navigation_command_receipt(
            function,
            task.encode("utf-8"),
            request.encode("utf-8"),
            str(reason).encode("utf-8"),
            self.cancel_timeout_ms,
        )
