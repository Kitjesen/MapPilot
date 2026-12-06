"""NativeCommandSession mixin: state, path, map-scene, traversability, and joint readers."""

from __future__ import annotations

import ctypes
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


class _ReadersMixin:
    def read_navigation_state(self) -> dict[str, object] | None:
        """Return the latest owning native navigation snapshot, if published."""

        function = self._func("lingtu_nav_client_read_navigation_state")
        state = _NativeNavigationState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(state.timestamp_s),
                "frame_id": self._decode_fixed_text(state.frame_id),
                "boot_id": self._decode_fixed_text(state.boot_id),
                "sequence": int(state.sequence),
                "control_mode": int(state.control_mode),
                "teleop_local_planner": bool(state.teleop_local_planner),
                "lifecycle_state": int(state.lifecycle_state),
                "active_task_id": self._decode_fixed_text(state.active_task_id),
                "active_request_id": self._decode_fixed_text(state.active_request_id),
                "goal_epoch": int(state.goal_epoch),
                "map_id": self._decode_fixed_text(state.map_id),
                "map_content_epoch": int(state.map_content_epoch),
                "planning_state": int(state.planning_state),
                "execution_state": int(state.execution_state),
                "recovery_state": int(state.recovery_state),
                "progress": float(state.progress),
                "authority": self._decode_fixed_text(state.authority),
                "hold_reason": self._decode_fixed_text(state.hold_reason),
                "failure_code": self._decode_fixed_text(state.failure_code),
            }

    def read_operator_motion_status(self, max_age_ms: int = 250) -> dict[str, object] | None:
        """Read source ownership; stale snapshots retain facts with fresh=False."""

        if not 1 <= max_age_ms <= 0xFFFFFFFF:
            raise ValueError("operator motion status age must be a positive uint32")
        function = self._func("lingtu_nav_client_read_operator_motion_status")
        state = _NativeOperatorMotionStatus()
        with self._call_scope() as handle:
            result = int(function(handle, max_age_ms, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        flags = (
            state.has_active_authority,
            state.holding,
            state.has_active_sample,
            state.fresh,
        )
        if (
            result != 1
            or any(flag not in (0, 1) for flag in flags)
            or not math.isfinite(state.timestamp_s)
            or state.timestamp_s <= 0
            or not math.isfinite(state.received_age_ms)
            or state.received_age_ms < 0
        ):
            raise NativeCommandClientError("invalid native operator motion status")
        source_id = self._decode_fixed_text(state.active_source_id)
        if state.has_active_authority and (not source_id or state.active_source_epoch == 0):
            raise NativeCommandClientError(
                "native operator motion status has no active source identity"
            )
        return {
            "timestamp_s": float(state.timestamp_s),
            "active_source_id": source_id,
            "active_source_epoch": int(state.active_source_epoch),
            "has_active_authority": bool(state.has_active_authority),
            "holding": bool(state.holding),
            "has_active_sample": bool(state.has_active_sample),
            "last_sample_sequence": int(state.last_sample_sequence),
            "admitted_sequence": int(state.admitted_sequence),
            "final_output_sequence": int(state.final_output_sequence),
            "authority_reason": self._decode_fixed_text(state.authority_reason),
            "input_gate_reason": self._decode_fixed_text(state.input_gate_reason),
            "received_age_ms": float(state.received_age_ms),
            "fresh": bool(state.fresh) and state.received_age_ms <= max_age_ms,
        }

    def take_navigation_goal_status(self) -> dict[str, object] | None:
        """Pop the next buffered native navigation goal status, if available."""

        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_take_navigation_goal_status"),
        )

    def get_navigation_goal_status(self, request_id: str) -> dict[str, object] | None:
        """Return the retained latest lifecycle state for one request."""

        normalized = str(request_id or "").strip()
        if not normalized:
            raise ValueError("request_id is required")
        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_get_navigation_goal_status"),
            normalized.encode("utf-8"),
        )

    def get_navigation_task_status(self, task_id: str) -> dict[str, object] | None:
        """Return the retained latest lifecycle state for one logical task."""

        normalized = str(task_id or "").strip()
        if not normalized:
            raise ValueError("task_id is required")
        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_get_navigation_task_status"),
            normalized.encode("utf-8"),
        )

    def take_inspection_task_event(self) -> dict[str, object] | None:
        """Pop one native inspection task fact without inventing lifecycle state."""

        function = self._func("lingtu_nav_client_take_inspection_task_event")
        event = _NativeInspectionTaskEvent()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(event)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(event.timestamp_s),
                "frame_id": self._decode_fixed_text(event.frame_id),
                "boot_id": self._decode_fixed_text(event.boot_id),
                "event_sequence": int(event.event_sequence),
                "kind": int(event.kind),
                "task_id": self._decode_fixed_text(event.task_id),
                "request_id": self._decode_fixed_text(event.request_id),
                "state": int(event.state),
                "map_id": self._decode_fixed_text(event.map_id),
                "map_content_epoch": int(event.map_content_epoch),
                "route_id": self._decode_fixed_text(event.route_id),
                "route_revision": int(event.route_revision),
                "point_index": int(event.point_index),
                "point_count": int(event.point_count),
                "loop_index": int(event.loop_index),
                "retry_count": int(event.retry_count),
                "action": self._decode_fixed_text(event.action),
                "action_request_id": self._decode_fixed_text(
                    event.action_request_id
                ),
                "evidence_id": self._decode_fixed_text(event.evidence_id),
                "reason": self._decode_fixed_text(event.reason),
            }

    def take_exploration_run_event(self) -> dict[str, object] | None:
        """Pop one validated native Explore lifecycle fact."""

        function = self._func("lingtu_nav_client_take_exploration_run_event")
        event = _NativeExplorationRunEvent()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(event)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(event.timestamp_s),
                "frame_id": self._decode_fixed_text(event.frame_id),
                "boot_id": self._decode_fixed_text(event.boot_id),
                "event_sequence": int(event.event_sequence),
                "kind": int(event.kind),
                "exploration_run_id": self._decode_fixed_text(
                    event.exploration_run_id
                ),
                "start_request_id": self._decode_fixed_text(event.start_request_id),
                "command_request_id": self._decode_fixed_text(
                    event.command_request_id
                ),
                "product_session_id": self._decode_fixed_text(
                    event.product_session_id
                ),
                "state": int(event.state),
                "route": self._decode_fixed_text(event.route),
                "map_id": self._decode_fixed_text(event.map_id),
                "map_content_epoch": int(event.map_content_epoch),
                "reason": self._decode_fixed_text(event.reason),
                "motion_stop_confirmed": bool(event.motion_stop_confirmed),
                "motion_stop_reason": self._decode_fixed_text(
                    event.motion_stop_reason
                ),
            }

    def take_global_path(self) -> dict[str, object] | None:
        """Pop the latest complete native global path sample."""

        return self._take_path(self._func("lingtu_nav_client_take_global_path"))

    def take_local_path(self) -> dict[str, object] | None:
        """Pop the latest complete native local path sample."""

        return self._take_path(self._func("lingtu_nav_client_take_local_path"))

    def _take_path(self, function: Any) -> dict[str, object] | None:
        header = _NativePathHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None, 0))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            point_count = int(header.point_count)
            if result == 1:
                if point_count != 0:
                    raise NativeCommandClientError(
                        "native path telemetry returned a non-empty path without a buffer probe"
                    )
                points: list[dict[str, float]] = []
            elif result == 2:
                if point_count <= 0:
                    raise NativeCommandClientError(
                        "native path telemetry requested an invalid point buffer"
                    )
                point_buffer = (_NativePathPoint * point_count)()
                result = int(
                    function(handle, ctypes.byref(header), point_buffer, point_count)
                )
                if result != 1:
                    if result < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError(
                        "native path telemetry did not complete its buffered copy"
                    )
                actual_count = int(header.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError(
                        "native path telemetry returned inconsistent point count"
                    )
                points = [
                    {"x": float(point.x), "y": float(point.y), "z": float(point.z)}
                    for point in point_buffer[:actual_count]
                ]
            else:
                raise NativeCommandClientError(
                    f"native path telemetry returned unexpected status {result}"
                )
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": self._decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "points": points,
            }

    def take_map_scene(self) -> dict[str, object] | None:
        """Pop one coherent MapScene validated and bounded by the C++ client."""

        function = self._func("lingtu_nav_client_take_map_scene")
        header = _NativeMapSceneHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            if result == 1:
                return self._map_scene_result(header, {}, {})
            if result != 2:
                raise NativeCommandClientError(
                    f"native map scene returned unexpected status {result}"
                )

            point_counts = {
                "live": int(header.live_point_count),
                "voxel": int(header.voxel_point_count),
                "accumulated": int(header.accumulated_point_count),
            }
            grid_counts = {
                name: int(getattr(header, name).cell_count)
                for name in (
                    "occupancy",
                    "elevation",
                    "esdf",
                    "surface_projection",
                    "ground_height",
                    "ground_roughness",
                    "ground_support",
                )
            }
            point_buffers = {
                name: (_NativeMapScenePoint * count)()
                for name, count in point_counts.items()
                if count
            }
            grid_buffers = {
                name: (ctypes.c_float * count)()
                for name, count in grid_counts.items()
                if count
            }
            buffers = _NativeMapSceneBuffers()
            for name, count in point_counts.items():
                setattr(buffers, f"{name}_points", point_buffers.get(name))
                setattr(buffers, f"{name}_point_capacity", count)
            for name, count in grid_counts.items():
                setattr(buffers, f"{name}_cells", grid_buffers.get(name))
                setattr(buffers, f"{name}_cell_capacity", count)

            result = int(function(handle, ctypes.byref(header), ctypes.byref(buffers)))
            if result != 1:
                if result < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    "native map scene did not complete its buffered copy"
                )
            copied_point_counts = {
                "live": int(header.live_point_count),
                "voxel": int(header.voxel_point_count),
                "accumulated": int(header.accumulated_point_count),
            }
            copied_grid_counts = {
                name: int(getattr(header, name).cell_count)
                for name in grid_counts
            }
            point_stride = ctypes.sizeof(_NativeMapScenePoint)
            point_bytes: dict[str, bytes] = {}
            for name, actual in copied_point_counts.items():
                if actual < 0 or actual > point_counts[name]:
                    raise NativeCommandClientError(
                        f"native map scene returned inconsistent {name} point count"
                    )
                buf = point_buffers.get(name)
                point_bytes[name] = (
                    ctypes.string_at(ctypes.addressof(buf), actual * point_stride)
                    if actual and buf is not None
                    else b""
                )
            grid_stride = ctypes.sizeof(ctypes.c_float)
            grid_bytes: dict[str, bytes] = {}
            for name, actual in copied_grid_counts.items():
                if actual < 0 or actual > grid_counts[name]:
                    raise NativeCommandClientError(
                        f"native map scene returned inconsistent {name} cell count"
                    )
                buf = grid_buffers.get(name)
                grid_bytes[name] = (
                    ctypes.string_at(ctypes.addressof(buf), actual * grid_stride)
                    if actual and buf is not None
                    else b""
                )
            return self._map_scene_result(header, point_bytes, grid_bytes)

    def take_traversability_grid(self) -> dict[str, object] | None:
        """Pop one native traversability-grid sample validated by the C++ client."""

        function = self._func("lingtu_nav_client_take_traversability_grid")
        header = _NativeTraversabilityGridHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None, 0))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            if result != 2:
                raise NativeCommandClientError(
                    "native traversability grid did not provide a capacity probe"
                )
            count = int(header.cell_count)
            cells = (ctypes.c_uint8 * count)()
            result = int(function(handle, ctypes.byref(header), cells, count))
            if result != 1:
                if result < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    "native traversability grid buffered copy was incomplete"
                )
            actual_count = int(header.cell_count)
            if actual_count < 0 or actual_count > count:
                raise NativeCommandClientError(
                    "native traversability grid returned inconsistent cell count"
                )
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": self._decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "reset_epoch": int(header.reset_epoch),
                "width": int(header.width),
                "height": int(header.height),
                "resolution": float(header.resolution),
                "origin": {
                    "x": float(header.origin_x),
                    "y": float(header.origin_y),
                    "z": float(header.origin_z),
                },
                "yaw": float(header.yaw),
                "cells_u8": bytes(cells)[:actual_count],
            }

    def take_joint_state(self) -> dict[str, object] | None:
        """Pop one latest-only sample without altering its source timestamp."""

        function = self._func("lingtu_nav_client_take_joint_state")
        state = _NativeJointState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        count = int(state.joint_count)
        if result != 1 or not 1 <= count <= NATIVE_JOINT_STATE_MAX_JOINTS:
            raise NativeCommandClientError("native joint state header is invalid")
        return {
            "timestamp_s": float(state.timestamp_s),
            "robot_model": self._decode_fixed_text(state.robot_model),
            "names": [
                self._decode_fixed_text(bytes(state.names[index]))
                for index in range(count)
            ],
            "position": list(state.position[:count]),
            "velocity": list(state.velocity[:count]),
            "effort": list(state.effort[:count]),
        }

    def read_map_scene_health(self) -> dict[str, object]:
        """Return native MapScene receive, rejection, and capacity counters."""

        function = self._func("lingtu_nav_client_read_map_scene_health")
        health = _NativeMapSceneHealth()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(health)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "received_samples": int(health.received_samples),
                "valid_samples": int(health.valid_samples),
                "stale_samples": int(health.stale_samples),
                "invalid_samples": int(health.invalid_samples),
                "capacity_rejections": int(health.capacity_rejections),
                "replaced_samples": int(health.replaced_samples),
                "consumer_buffer_retries": int(health.consumer_buffer_retries),
                "last_receive_sequence": int(health.last_receive_sequence),
                "last_generation": int(health.last_generation),
                "last_sample_timestamp_s": float(health.last_sample_timestamp_s),
                "pending": bool(health.pending),
                "last_error": self._decode_fixed_text(health.last_error),
                "state_received_samples": int(health.state_received_samples),
                "state_valid_samples": int(health.state_valid_samples),
                "state_stale_samples": int(health.state_stale_samples),
                "state_invalid_samples": int(health.state_invalid_samples),
                "state_timestamp_s": float(health.state_timestamp_s),
                "state_producer_boot_id": self._decode_fixed_text(
                    health.state_producer_boot_id
                ),
                "state_received": bool(health.state_received),
                "state_running": bool(health.state_running),
                "state_live": bool(health.state_live),
                "state_required_publications_ready": bool(
                    health.state_required_publications_ready
                ),
                "state_current_generation_published": bool(
                    health.state_current_generation_published
                ),
                "state_capacity_limited": bool(health.state_capacity_limited),
                "state_reset_epoch": int(health.state_reset_epoch),
                "state_observation_sequence": int(health.state_observation_sequence),
                "state_generation": int(health.state_generation),
                "state_scene_published_generation": int(
                    health.state_scene_published_generation
                ),
                "state_error": self._decode_fixed_text(health.state_error),
            }

    @classmethod
    def _map_scene_result(
        cls,
        header: _NativeMapSceneHeader,
        point_bytes: dict[str, bytes],
        grid_bytes: dict[str, bytes],
    ) -> dict[str, object]:
        def grid(name: str, value: _NativeMapSceneGridHeader) -> dict[str, object]:
            return {
                "width": int(value.width),
                "height": int(value.height),
                "resolution": float(value.resolution),
                "origin": {
                    "x": float(value.origin_x),
                    "y": float(value.origin_y),
                    "z": float(value.origin_z),
                    "qx": float(value.origin_qx),
                    "qy": float(value.origin_qy),
                    "qz": float(value.origin_qz),
                    "qw": float(value.origin_qw),
                },
                "cell_count": int(value.cell_count),
                "values_f32": grid_bytes.get(name, b""),
            }

        return {
            "timestamp_s": float(header.timestamp_s),
            "frame_id": cls._decode_fixed_text(header.frame_id),
            "producer_boot_id": cls._decode_fixed_text(header.producer_boot_id),
            "receive_sequence": int(header.receive_sequence),
            "reset_epoch": int(header.reset_epoch),
            "observation_sequence": int(header.observation_sequence),
            "generation": int(header.generation),
            "live": bool(header.live),
            "sensor_pose": {
                "x": float(header.sensor_x),
                "y": float(header.sensor_y),
                "z": float(header.sensor_z),
                "qx": float(header.sensor_qx),
                "qy": float(header.sensor_qy),
                "qz": float(header.sensor_qz),
                "qw": float(header.sensor_qw),
            },
            "payload_bytes": int(header.payload_bytes),
            "clouds": {
                "live": {
                    "point_count": int(header.live_point_count),
                    "points_xyzi_f32": point_bytes.get("live", b""),
                },
                "voxel": {
                    "point_count": int(header.voxel_point_count),
                    "points_xyzi_f32": point_bytes.get("voxel", b""),
                },
                "accumulated": {
                    "point_count": int(header.accumulated_point_count),
                    "points_xyzi_f32": point_bytes.get("accumulated", b""),
                },
            },
            "grids": {
                "occupancy": grid("occupancy", header.occupancy),
                "elevation": grid("elevation", header.elevation),
                "esdf": grid("esdf", header.esdf),
                "surface_projection": grid("surface_projection", header.surface_projection),
                "ground_height": grid("ground_height", header.ground_height),
                "ground_roughness": grid("ground_roughness", header.ground_roughness),
                "ground_support": grid("ground_support", header.ground_support),
            },
        }

    def _read_navigation_goal_status(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object] | None:
        status = _NativeNavigationGoalStatus()
        with self._call_scope() as handle:
            result = int(function(handle, *arguments, ctypes.byref(status)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(status.timestamp_s),
                "frame_id": self._decode_fixed_text(status.frame_id),
                "boot_id": self._decode_fixed_text(status.boot_id),
                "sequence": int(status.sequence),
                "task_id": self._decode_fixed_text(status.task_id),
                "request_id": self._decode_fixed_text(status.request_id),
                "state": int(status.state),
                "goal_epoch": int(status.goal_epoch),
                "reason": self._decode_fixed_text(status.reason),
            }

    def _write_navigation_command_receipt(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object]:
        receipt = _NativeNavigationCommandReceipt()
        with self._call_scope() as handle:
            result = int(function(handle, *arguments, ctypes.byref(receipt)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "accepted": bool(receipt.accepted),
                "kind": int(receipt.kind),
                "task_id": self._decode_fixed_text(receipt.task_id),
                "request_id": self._decode_fixed_text(receipt.request_id),
                "endpoint_timestamp_s": float(receipt.endpoint_timestamp_s),
                "reason": self._decode_fixed_text(receipt.reason),
            }

    @staticmethod
    def _decode_fixed_text(value: bytes | bytearray | memoryview) -> str:
        return bytes(value).split(b"\0", 1)[0].decode("utf-8", errors="replace")
