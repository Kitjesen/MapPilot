"""C++ SLAM status-file adapter for the field runtime."""

from __future__ import annotations

import json
import logging
import math
import os
import threading
import time
from collections import Counter
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from message.topics import TOPICS
from runtime.backend_status import BackendStatus
from runtime.contracts.localization import degeneracy_level
from runtime.module import Module
from runtime.msgs.geometry import Pose, Quaternion, Transform, Twist, Vector3
from runtime.msgs.map import MapCloudFrame, MapObservationFrame
from runtime.msgs.nav import Odometry
from runtime.msgs.sensor import PointCloud2
from runtime.registry import register
from runtime.runtime_policy import backend_capability_defaults
from runtime.stream import Out
from runtime.tf.conversions import map_from_odom_transform_from_mapping, map_from_odom_transform_to_dict
from runtime.tf.frames import body_frame_id, map_frame_id, odom_frame_id, topic_default_frame_id

logger = logging.getLogger(__name__)

STATUS_SNAPSHOT_SCHEMA = "lingtu.slam.status_snapshot.v1"
DEFAULT_STATUS_SNAPSHOT_PATH = "/tmp/lingtu_slam_status.json"
DEFAULT_CLOUD_SNAPSHOT_DIR = "/dev/shm/lingtu_slam"
STATUS_SNAPSHOT_HEALTH_SOURCE = "slam_runtime"
SOURCE_RESET_REASONS = {
    "reset",
    "sensor_time_jump_reset_mapping",
    "sensor_time_jump_relocalization_required",
}


def _port_has_subscribers(port: Out[Any]) -> bool:
    return port.callback_count > 0 or bool(port._transport_bindings)


def _stat_signature(stat: os.stat_result) -> tuple[int, int, int]:
    """Return `(mtime_ns, size, ino)` so same-tick rewrites or atomic renames trigger reload."""
    mtime_ns = int(getattr(stat, "st_mtime_ns", int(stat.st_mtime * 1e9)))
    return (
        mtime_ns,
        int(getattr(stat, "st_size", -1)),
        int(getattr(stat, "st_ino", 0)),
    )


@register(
    "localization_adapter",
    "cpp_slam_status",
    description="Read LingTu C++ SLAM status snapshots into Module ports",
)
class CppSlamStatusAdapterModule(Module, layer=1):
    """Bridge the C++ SLAM runtime status snapshot into LingTu ports."""

    lidar_scan: Out[PointCloud2]
    registered_cloud: Out[PointCloud2]
    map_observation: Out[MapObservationFrame]
    map_cloud_frame: Out[MapCloudFrame]
    odometry: Out[Odometry]
    localization_quality: Out[float]
    alive: Out[bool]
    localization_status: Out[dict]
    gnss_fusion_health: Out[dict]
    map_odom_tf: Out[dict]
    map_frame_jump_event: Out[dict]
    scene_mode: Out[str]

    def __init__(
        self,
        backend_profile: str = "native_dds",
        status_snapshot_path: str | None = None,
        cloud_snapshot_dir: str | None = None,
        status_snapshot_interval_s: float | None = None,
        lidar_scan_snapshot_interval_s: float | None = None,
        status_snapshot_stale_after_s: float | None = None,
        **kw: Any,
    ) -> None:
        super().__init__(**kw)
        self._backend_profile = str(backend_profile or "native_dds")
        self._backend_capabilities = backend_capability_defaults(self._backend_profile)
        session_root = str(os.environ.get("LINGTU_SESSION_ROOT") or "").strip()
        session_status = (
            str(Path(session_root) / "slam.status.json")
            if session_root and os.environ.get("LINGTU_ENV", "").strip() == "sim"
            else DEFAULT_STATUS_SNAPSHOT_PATH
        )
        self._status_snapshot_path = str(
            status_snapshot_path
            or os.environ.get("LINGTU_SLAM_STATUS_JSON")
            or session_status
        )
        self._cloud_snapshot_dir = str(
            cloud_snapshot_dir or os.environ.get("LINGTU_SLAM_CLOUD_SNAPSHOT_DIR") or DEFAULT_CLOUD_SNAPSHOT_DIR
        )
        interval = (
            status_snapshot_interval_s
            if status_snapshot_interval_s is not None
            else os.environ.get("LINGTU_SLAM_STATUS_INTERVAL_S", "0.05")
        )
        self._status_snapshot_interval_s = max(0.05, float(interval))
        lidar_scan_interval = (
            lidar_scan_snapshot_interval_s
            if lidar_scan_snapshot_interval_s is not None
            else os.environ.get("LINGTU_SLAM_LIDAR_SCAN_INTERVAL_S", "0.02")
        )
        self._lidar_scan_snapshot_interval_s = max(0.01, float(lidar_scan_interval))
        stale_after = (
            status_snapshot_stale_after_s
            if status_snapshot_stale_after_s is not None
            else os.environ.get("LINGTU_SLAM_STATUS_STALE_AFTER_S", "2.0")
        )
        self._status_snapshot_stale_after_s = max(0.1, float(stale_after))
        self._status_snapshot_thread: threading.Thread | None = None
        self._lidar_scan_snapshot_thread: threading.Thread | None = None
        self._status_snapshot_stop = threading.Event()
        self._status_snapshot_mtime_ns = 0
        self._status_snapshot_sig: tuple[int, int, int] | None = None
        self._status_snapshot_raw: bytes | None = None
        self._status_snapshot_payload: Mapping[str, Any] | None = None
        self._cloud_snapshot_mtime_ns: dict[str, int] = {}
        self._cloud_snapshot_sig: dict[str, tuple[int, int, int]] = {}
        self._status_snapshot_schema = ""
        self._status_snapshot_stale = True
        self._stale_status_published = False
        self._message_counts: Counter[str] = Counter()
        self._decode_errors: Counter[str] = Counter()
        self._last_message_ts = 0.0
        self._last_status_monotonic = 0.0
        self._last_map_odom_tf: dict[str, Any] | None = None
        self._latest_observation_status: dict[str, Any] | None = None
        self._latest_registered_cloud: PointCloud2 | None = None
        self._last_observation_sequence = 0
        self._last_published_observation_epoch = 0
        self._last_published_observation_sequence = 0
        self._last_observation_runtime_id: str | None = None
        self._source_epoch: int | None = None
        self._last_source_observation_sequence = 0
        self._last_source_observation_stamp_s = 0.0
        self._last_source_progress_monotonic = 0.0
        self._source_data_stale = False
        self._backend_status = BackendStatus.configured_as("cpp_slam_status")

    def setup(self) -> None:
        self._status_snapshot_stop.clear()
        if self._status_snapshot_thread is None or not self._status_snapshot_thread.is_alive():
            self._status_snapshot_thread = threading.Thread(
                target=self._status_snapshot_loop,
                name="cpp_slam_status_reader",
                daemon=True,
            )
            self._status_snapshot_thread.start()
        if (
            self._lidar_scan_snapshot_thread is None
            or not self._lidar_scan_snapshot_thread.is_alive()
        ):
            self._lidar_scan_snapshot_thread = threading.Thread(
                target=self._lidar_scan_snapshot_loop,
                name="cpp_slam_lidar_scan_reader",
                daemon=True,
            )
            self._lidar_scan_snapshot_thread.start()

    def stop(self) -> None:
        self._status_snapshot_stop.set()
        current = threading.current_thread()
        thread = self._status_snapshot_thread
        if thread is not None and thread is not current and thread.is_alive():
            thread.join(timeout=1.0)
        self._status_snapshot_thread = None
        thread = self._lidar_scan_snapshot_thread
        if thread is not None and thread is not current and thread.is_alive():
            thread.join(timeout=1.0)
        self._lidar_scan_snapshot_thread = None
        super().stop()

    def health(self) -> dict[str, Any]:
        now = time.monotonic()
        snapshot_age_s = (
            max(0.0, now - self._last_status_monotonic)
            if self._last_status_monotonic
            else None
        )
        source_data_age_s = (
            max(0.0, now - self._last_source_progress_monotonic)
            if self._last_source_progress_monotonic
            else None
        )
        return {
            **self._backend_status.as_health_fields(),
            "transport": "cpp_status_snapshot",
            "snapshot_backend": "file",
            "status_snapshot_contract": STATUS_SNAPSHOT_SCHEMA,
            "status_snapshot_path": self._status_snapshot_path,
            "cloud_snapshot_dir": self._cloud_snapshot_dir,
            "status_snapshot_schema": self._status_snapshot_schema,
            "status_snapshot_stale_after_s": self._status_snapshot_stale_after_s,
            "lidar_scan_snapshot_interval_s": self._lidar_scan_snapshot_interval_s,
            "status_snapshot_age_s": snapshot_age_s,
            "status_snapshot_stale": self._status_snapshot_stale,
            "source_data_age_s": source_data_age_s,
            "source_data_stale": self._source_data_stale,
            "source_epoch": self._source_epoch,
            "payload_contract": "status_and_cloud_snapshots",
            "cloud_payloads": "binary_pointcloud2_snapshot",
            "message_counts": dict(self._message_counts),
            "decode_errors": dict(self._decode_errors),
            "last_message_ts": self._last_message_ts,
            "last_observation_sequence": self._last_observation_sequence,
        }

    def _poll_status_snapshot(self, path: str | Path | None = None) -> bool:
        """Poll the SLAM status JSON once, short-circuiting unchanged snapshots."""
        status_path = self._status_snapshot_path if path is None else str(path)
        try:
            stat = os.stat(status_path)
        except OSError:
            self._publish_stale_if_needed()
            return False
        sig = _stat_signature(stat)
        if sig == self._status_snapshot_sig:
            self._publish_stale_if_needed()
            return False
        try:
            with open(status_path, "rb") as fh:
                raw = fh.read()
        except OSError:
            self._record_decode_error("slam_status_snapshot")
            self._publish_stale_if_needed()
            return False
        self._status_snapshot_sig = sig
        self._status_snapshot_mtime_ns = sig[0]
        if raw == self._status_snapshot_raw and self._status_snapshot_payload is not None:
            now = time.monotonic()
            source_stalled = (
                not self._source_data_stale
                and self._last_source_progress_monotonic > 0.0
                and now - self._last_source_progress_monotonic > self._status_snapshot_stale_after_s
            )
            if self._status_snapshot_stale or source_stalled:
                self._publish_status_snapshot(self._status_snapshot_payload)
            else:
                self._last_status_monotonic = now
                self._stale_status_published = False
            self._publish_stale_if_needed()
            return False
        try:
            payload = json.loads(raw)
            if isinstance(payload, Mapping):
                schema = str(payload.get("schema_version") or "")
                self._status_snapshot_schema = schema
                if schema != STATUS_SNAPSHOT_SCHEMA:
                    self._status_snapshot_raw = None
                    self._status_snapshot_payload = None
                    self._record_decode_error("slam_status_schema")
                    self._publish_stale_if_needed()
                    return False
                self._status_snapshot_raw = raw
                self._status_snapshot_payload = payload
                self._publish_status_snapshot(payload)
                self._publish_stale_if_needed()
                return True
        except Exception:
            self._status_snapshot_raw = None
            self._status_snapshot_payload = None
            self._record_decode_error("slam_status_snapshot")
        self._publish_stale_if_needed()
        return False

    def _status_snapshot_loop(self) -> None:
        status_path = self._status_snapshot_path
        while not self._status_snapshot_stop.wait(self._status_snapshot_interval_s):
            self._poll_cloud_snapshots()
            self._poll_status_snapshot(status_path)

    def _lidar_scan_snapshot_loop(self) -> None:
        # Back off to 5 Hz when no consumer is subscribed so idle hosts avoid 50 Hz wakeups.
        idle_interval_s = max(self._lidar_scan_snapshot_interval_s, 0.2)
        while True:
            wait_s = (
                self._lidar_scan_snapshot_interval_s
                if _port_has_subscribers(self.lidar_scan)
                else idle_interval_s
            )
            if self._status_snapshot_stop.wait(wait_s):
                return
            if not _port_has_subscribers(self.lidar_scan):
                continue
            self._poll_one_cloud_snapshot(
                "lidar_scan",
                "lidar_scan.bin",
                TOPICS.lidar_scan,
            )

    def _publish_status_snapshot(self, payload: Mapping[str, Any]) -> None:
        reported_state = str(payload.get("state") or "UNKNOWN").upper()
        stamp_s = _float(payload.get("stamp_s"), time.time())
        source_data_age_s, source_boundary_reason, runtime_id, source_epoch = (
            self._update_source_progress(payload)
        )
        quality = _float(payload.get("localization_quality", payload.get("confidence")), 0.0)
        ltlio_velocity = payload.get("ltlio_velocity")
        ltlio_speed_mps: float | None = None
        if isinstance(ltlio_velocity, Mapping):
            components = (
                _float(ltlio_velocity.get("x"), math.nan),
                _float(ltlio_velocity.get("y"), math.nan),
                _float(ltlio_velocity.get("z"), math.nan),
            )
            if all(math.isfinite(value) for value in components):
                ltlio_speed_mps = math.sqrt(sum(value * value for value in components))
        source_stalled = (
            self._source_data_stale
            and bool(payload.get("alive", False))
            and reported_state not in {"LOST", "FAILED", "DIVERGED"}
        )
        state = "STALE" if source_stalled else reported_state
        reason = "slam_runtime_source_stale" if source_stalled else str(payload.get("reason") or "")
        if source_stalled:
            quality = 0.0
        faulted = state in {"LOST", "FAILED", "DIVERGED", "STALE"}
        alive = bool(payload.get("alive", False)) and not faulted
        raw_has_odom = bool(payload.get("has_odom", False))
        has_odom = raw_has_odom and not faulted
        pose_fresh = has_odom and not source_stalled
        odom_age_ms = (
            round(source_data_age_s * 1000.0, 1)
            if (raw_has_odom or source_stalled)
            else None
        )
        reported_ltlio_velocity = (
            None
            if source_stalled
            else (dict(ltlio_velocity) if isinstance(ltlio_velocity, Mapping) else None)
        )
        ltlio_degeneracy = _ltlio_degeneracy(payload.get("ltlio_degeneracy"))
        ltlio_lidar_update = payload.get("ltlio_lidar_update")
        reported_ltlio_lidar_update = (
            dict(ltlio_lidar_update)
            if isinstance(ltlio_lidar_update, Mapping)
            else None
        )
        status = {
            "runtime_instance_id": runtime_id,
            "source_epoch": 0 if source_epoch is None else source_epoch,
            "state": state,
            "reported_state": reported_state,
            "confidence": 0.0 if source_stalled else _float(payload.get("confidence"), quality),
            "quality": quality,
            "backend": str(payload.get("backend") or "cpp_cyclone_slam"),
            "mode": str(payload.get("mode") or ""),
            "backend_profile": self._backend_profile,
            "health_source": STATUS_SNAPSHOT_HEALTH_SOURCE,
            "source": str(payload.get("source") or "cpp_cyclone_slam"),
            "reason": reason,
            "ts": stamp_s,
            "alive": alive,
            "has_odom": has_odom,
            "pose_fresh": pose_fresh,
            "odom_age_ms": odom_age_ms,
            "source_data_age_s": source_data_age_s,
            "source_data_stale": source_stalled,
            "ltlio_velocity": reported_ltlio_velocity,
            "ltlio_speed_mps": None if source_stalled else ltlio_speed_mps,
            "ltlio_degeneracy": ltlio_degeneracy,
            "degeneracy": degeneracy_level(
                {"ltlio_degeneracy": ltlio_degeneracy}
            ),
            "ltlio_lidar_update": reported_ltlio_lidar_update,
            "status_target_hz": _float(payload.get("status_target_hz"), 0.0),
            "imu_input_hz": 0.0 if source_stalled else _float(payload.get("imu_input_hz"), 0.0),
            "lidar_input_hz": 0.0 if source_stalled else _float(payload.get("lidar_input_hz"), 0.0),
            "slam_tick_hz": 0.0 if source_stalled else _float(payload.get("slam_tick_hz"), 0.0),
            "processed_scan_hz": 0.0 if source_stalled else _float(payload.get("processed_scan_hz"), 0.0),
            "registered_points": _int(payload.get("registered_points")),
            "observation_sequence": _int(payload.get("observation_sequence")),
            "map_points": _int(payload.get("map_points")),
            "saved_map_points": _int(payload.get("saved_map_points")),
            "global_mapping": dict(payload.get("global_mapping") or {}),
            "registered_cloud_frame_id": str(payload.get("registered_cloud_frame_id") or ""),
            "map_cloud_frame_id": str(payload.get("map_cloud_frame_id") or ""),
            "saved_map_cloud_frame_id": str(payload.get("saved_map_cloud_frame_id") or ""),
            "scan_start_s": _float(payload.get("scan_start_s"), 0.0),
            "scan_end_s": _float(payload.get("scan_end_s"), 0.0),
            "last_imu_s": _float(payload.get("last_imu_s"), 0.0),
            "imu_batch": _int(payload.get("imu_batch")),
            "sync_wait_count": _int(payload.get("sync_wait_count")),
            "imu_rollback_count": _int(payload.get("imu_rollback_count")),
            "lidar_rollback_count": _int(payload.get("lidar_rollback_count")),
            "map_loaded": bool(payload.get("map_loaded", False)),
            "map_frame_jump": bool(payload.get("map_frame_jump", False)),
            "map_frame_jump_sequence": _int(payload.get("map_frame_jump_sequence")),
            "scene_mode": str(payload.get("scene_mode") or "unknown"),
            "buffers": {
                "imu": _int(payload.get("imu_buffer")),
                "lidar": _int(payload.get("lidar_buffer")),
                "imu_batch": _int(payload.get("imu_batch")),
                "dropped_lidar_frames": _int(payload.get("dropped_lidar_frames")),
                "dropped_imu_frames": _int(payload.get("dropped_imu_frames")),
                "sync_wait_count": _int(payload.get("sync_wait_count")),
                "imu_rollback_count": _int(payload.get("imu_rollback_count")),
                "lidar_rollback_count": _int(payload.get("lidar_rollback_count")),
            },
            "relocalization_supported": bool(payload.get("relocalization_supported", False)),
            "saved_map_relocalization_supported": bool(payload.get("saved_map_relocalization_supported", False)),
            "relocalization_state": str(payload.get("relocalization_state") or "unsupported"),
            "relocalization_progress": (
                dict(payload["relocalization_progress"])
                if isinstance(payload.get("relocalization_progress"), Mapping)
                else None
            ),
            "last_relocalization_message": str(payload.get("last_relocalization_message") or ""),
            "relocalization_quality": _float(payload.get("relocalization_quality"), -1.0),
            "relocalization_map_body": payload.get("relocalization_map_body"),
            "relocalization_refine_backend": str(payload.get("relocalization_refine_backend") or ""),
            "relocalization_refine_iterations": _int(payload.get("relocalization_refine_iterations")),
            "relocalization_refine_inliers": _int(payload.get("relocalization_refine_inliers")),
            "relocalization_refine_input_points": _int(
                payload.get("relocalization_refine_input_points")
            ),
            "relocalization_refine_evaluated_points": _int(
                payload.get("relocalization_refine_evaluated_points")
            ),
            "relocalization_min_inliers": _int(
                payload.get("relocalization_min_inliers")
            ),
            "relocalization_min_evaluated_points": _int(
                payload.get("relocalization_min_evaluated_points")
            ),
            "relocalization_refine_support_ratio": _float(
                payload.get("relocalization_refine_support_ratio"), -1.0
            ),
            "relocalization_refine_overlap_inlier_ratio": _float(
                payload.get("relocalization_refine_overlap_inlier_ratio"), -1.0
            ),
            "relocalization_refine_converged": bool(payload.get("relocalization_refine_converged", False)),
            "relocalization_refine_pos_cov_trace": _float(payload.get("relocalization_refine_pos_cov_trace"), -1.0),
            "restart_recovery_supported": bool(
                self._backend_capabilities["restart_recovery_supported"]
            ),
            "map_save_supported": bool(
                self._backend_capabilities["map_save_supported"]
            ),
            "map_save_source": self._backend_capabilities["map_save_source"],
        }
        if ltlio_degeneracy is not None:
            status.update(
                {
                    "degeneracy_detected": ltlio_degeneracy["detected"],
                    "degenerate_dof_count": ltlio_degeneracy["degenerate_dof_count"],
                    "condition_number": ltlio_degeneracy["condition_number"],
                    "min_eigenvalue": ltlio_degeneracy["min_eigenvalue"],
                    "max_eigenvalue": ltlio_degeneracy["max_eigenvalue"],
                    "effective_ratio": ltlio_degeneracy["effective_ratio"],
                    "pos_cov_trace": ltlio_degeneracy["pos_cov_trace"],
                    "ieskf_iter_num": ltlio_degeneracy["iter_num"],
                    "ieskf_converged": ltlio_degeneracy["converged"],
                }
            )
        prev_tf = self._last_map_odom_tf
        tf_invalid_state = faulted or state in {"STALE", "LOST", "FAULT"}
        map_from_odom_transform = None
        if not tf_invalid_state and isinstance(payload.get("map_odom_tf"), Mapping):
            map_from_odom_transform = map_from_odom_transform_from_mapping(payload["map_odom_tf"])
            if map_from_odom_transform is not None:
                status["map_odom_tf"] = map_from_odom_transform_to_dict(map_from_odom_transform)

        invalidation: dict[str, Any] | None = None
        if source_boundary_reason is not None and map_from_odom_transform is None:
            invalidation = self._invalidate_map_odom_tf(
                reason=source_boundary_reason,
                stamp_s=stamp_s,
                runtime_id=runtime_id,
                source_epoch=source_epoch,
                reset=True,
            )
        elif map_from_odom_transform is None and self._last_map_odom_tf is not None:
            inv_reason = (
                f"slam_state_{state.lower()}"
                if tf_invalid_state
                else "map_odom_tf_invalid"
                if "map_odom_tf" in payload
                else "map_odom_tf_missing"
            )
            invalidation = self._invalidate_map_odom_tf(
                reason=inv_reason,
                stamp_s=stamp_s,
                runtime_id=runtime_id,
                source_epoch=source_epoch,
                reset=False,
            )
        if map_from_odom_transform is None and invalidation is not None:
            status["map_odom_tf"] = dict(invalidation)
        if "global_relocalization_supported" in payload:
            status["global_relocalization_supported"] = bool(
                payload["global_relocalization_supported"]
            )
        if isinstance(payload.get("track_against_map"), Mapping):
            status["track_against_map"] = dict(payload["track_against_map"])
        if isinstance(payload.get("gnss_fusion_health"), Mapping):
            status["gnss_fusion_health"] = dict(payload["gnss_fusion_health"])
        if isinstance(payload.get("elevator"), Mapping):
            status["elevator"] = dict(payload["elevator"])
        if status["map_frame_jump"] or (
            source_boundary_reason is not None and map_from_odom_transform is not None
        ):
            self._last_map_odom_tf = prev_tf
            jump_event = self._map_frame_jump_event(status, stamp_s)
            if jump_event:
                status["map_frame_jump_event"] = jump_event

        odom = None if faulted else _odometry_from_status_snapshot(payload)
        if odom is not None:
            self.odometry.publish(odom)
            self._record_message(TOPICS.odometry)
        self.localization_status.publish(status)
        self.localization_quality.publish(quality)
        self.alive.publish(alive)
        if map_from_odom_transform is not None:
            canonical_tf = dict(status["map_odom_tf"])
            self._last_map_odom_tf = canonical_tf
            self.map_odom_tf.publish(canonical_tf)
        if isinstance(status.get("gnss_fusion_health"), dict):
            self.gnss_fusion_health.publish(dict(status["gnss_fusion_health"]))
        if isinstance(status.get("map_frame_jump_event"), dict):
            self.map_frame_jump_event.publish(dict(status["map_frame_jump_event"]))
        self.scene_mode.publish(str(status["scene_mode"]))
        if faulted:
            self._latest_observation_status = None
            self._latest_registered_cloud = None
        else:
            self._latest_observation_status = dict(payload)
            self._publish_map_observation_if_ready()
        self._last_status_monotonic = time.monotonic()
        self._record_message(TOPICS.localization_health)
        self._status_snapshot_stale = False
        self._stale_status_published = False

    def _update_source_progress(
        self,
        payload: Mapping[str, Any],
    ) -> tuple[float, str | None, str, int | None]:
        runtime_id = str(payload.get("runtime_instance_id") or "").strip()
        source_epoch_present = payload.get("source_epoch") is not None
        source_epoch = _int(payload.get("source_epoch")) if source_epoch_present else None
        sequence = _int(payload.get("observation_sequence"))
        observation = payload.get("state_estimation_at_scan")
        if isinstance(observation, Mapping):
            observation_stamp_s = _float(observation.get("stamp_s"), 0.0)
        else:
            observation_stamp_s = _float(payload.get("scan_end_s"), 0.0)
            if observation_stamp_s <= 0.0:
                observation_stamp_s = _float(payload.get("stamp_s"), 0.0)

        now = time.monotonic()
        first_snapshot = self._last_observation_runtime_id is None
        runtime_changed = not first_snapshot and runtime_id != self._last_observation_runtime_id
        source_epoch_changed = (
            source_epoch is not None
            and self._source_epoch is not None
            and source_epoch != self._source_epoch
        )
        source_timestamp_rollback = (
            observation_stamp_s > 0.0
            and self._last_source_observation_stamp_s > 0.0
            and observation_stamp_s + 1e-6 < self._last_source_observation_stamp_s
        )
        source_rollback = (
            sequence < self._last_source_observation_sequence
            or source_timestamp_rollback
        )
        explicit_source_reset = _source_reset_reason(payload) and source_rollback
        source_boundary_reason = None
        if runtime_changed:
            source_boundary_reason = "runtime_instance_changed"
        elif source_epoch_changed:
            source_boundary_reason = "source_epoch_changed"
        elif source_timestamp_rollback:
            source_boundary_reason = "source_timestamp_rollback"
        elif explicit_source_reset:
            source_boundary_reason = "source_reset"
        source_boundary_changed = source_boundary_reason is not None

        if runtime_changed:
            self._last_observation_sequence = 0
            self._last_published_observation_epoch = 0
            self._last_published_observation_sequence = 0
        elif source_epoch_changed or explicit_source_reset:
            self._last_observation_sequence = 0
            if explicit_source_reset:
                self._last_published_observation_sequence = 0

        has_source_marker = sequence > 0 or observation_stamp_s > 0.0
        marker_changed = (
            sequence != self._last_source_observation_sequence
            or abs(observation_stamp_s - self._last_source_observation_stamp_s) > 1e-6
        )
        progressed = (
            first_snapshot
            or sequence > self._last_source_observation_sequence
            or observation_stamp_s > self._last_source_observation_stamp_s + 1e-6
            or (source_boundary_changed and has_source_marker and marker_changed)
        )
        self._last_observation_runtime_id = runtime_id
        if source_epoch is not None:
            self._source_epoch = source_epoch
        if progressed:
            self._last_source_observation_sequence = sequence
            self._last_source_observation_stamp_s = observation_stamp_s
            self._last_source_progress_monotonic = now
            self._source_data_stale = False
            return 0.0, source_boundary_reason, runtime_id, source_epoch

        if source_boundary_changed:
            self._last_source_observation_sequence = sequence
            self._last_source_observation_stamp_s = observation_stamp_s

        age_s = max(0.0, now - self._last_source_progress_monotonic)
        self._source_data_stale = age_s > self._status_snapshot_stale_after_s
        return age_s, source_boundary_reason, runtime_id, source_epoch

    def _invalidate_map_odom_tf(
        self,
        *,
        reason: str,
        stamp_s: float,
        runtime_id: str,
        source_epoch: int | None,
        reset: bool,
    ) -> dict[str, Any]:
        """Clear cached ``T_map_from_odom`` and notify downstream consumers."""

        self._last_map_odom_tf = None
        invalidation = {
            "valid": False,
            "frame_id": map_frame_id(),
            "child_frame_id": odom_frame_id(),
            "reason": reason,
            "reset": reset,
            "ts": stamp_s,
            "runtime_instance_id": runtime_id,
            "source_epoch": source_epoch,
        }
        self.map_odom_tf.publish(dict(invalidation))
        self.map_frame_jump_event.publish(
            {
                "type": "map_frame_jump",
                "source": "cpp_slam_status",
                "ts": stamp_s,
                "reason": reason,
                "reset": reset,
            }
        )
        return invalidation

    def _map_frame_jump_event(self, status: Mapping[str, Any], stamp_s: float) -> dict[str, Any] | None:
        tf = status.get("map_odom_tf")
        if not isinstance(tf, Mapping) or tf.get("valid") is False:
            return {
                "type": "map_frame_jump",
                "source": status["source"],
                "ts": stamp_s,
                "reason": status["reason"],
            }

        current = dict(tf)
        previous = self._last_map_odom_tf
        event: dict[str, Any] = {
            "type": "map_frame_jump",
            "source": status["source"],
            "ts": stamp_s,
            "reason": status["reason"],
            "new_xyz": [
                _float(current.get("tx"), 0.0),
                _float(current.get("ty"), 0.0),
                _float(current.get("tz"), 0.0),
            ],
        }
        if isinstance(previous, Mapping):
            prev_xyz, prev_yaw = _tf_xyz_yaw(previous)
            next_xyz, next_yaw = _tf_xyz_yaw(current)
            event.update(
                {
                    "dt_m": round(_xyz_distance(prev_xyz, next_xyz), 4),
                    "dyaw_deg": round(_yaw_delta_deg(prev_yaw, next_yaw), 2),
                    "old_xyz": [round(v, 4) for v in prev_xyz],
                    "new_xyz": [round(v, 4) for v in next_xyz],
                }
            )
        else:
            event.update(
                {
                    "dt_m": 0.0,
                    "dyaw_deg": 0.0,
                    "old_xyz": None,
                    "baseline_missing": True,
                }
            )
        return event

    def _poll_cloud_snapshots(self) -> None:
        if _port_has_subscribers(self.registered_cloud) or _port_has_subscribers(
            self.map_observation
        ):
            self._poll_one_cloud_snapshot(
                "registered_cloud",
                "registered_cloud.bin",
                TOPICS.registered_cloud,
            )
        if _port_has_subscribers(self.map_cloud_frame):
            self._poll_one_cloud_snapshot(
                "map_cloud_frame",
                "map_cloud.bin",
                TOPICS.map_cloud,
            )

    def _poll_one_cloud_snapshot(
        self,
        attr_name: str,
        filename: str,
        topic: str,
    ) -> None:
        filepath = os.path.join(self._cloud_snapshot_dir, filename)
        try:
            stat = os.stat(filepath)
        except OSError:
            return
        sig = _stat_signature(stat)
        if (
            filename in self._cloud_snapshot_mtime_ns
            and sig == self._cloud_snapshot_sig.get(filename)
        ):
            return
        try:
            with open(filepath, "rb") as fh:
                raw = fh.read()
        except OSError:
            self._record_decode_error(f"cloud_snapshot:{filename}")
            return
        self._cloud_snapshot_sig[filename] = sig
        self._cloud_snapshot_mtime_ns[filename] = sig[0]
        try:
            cloud = PointCloud2.decode(raw)
        except Exception:
            self._record_decode_error(f"cloud_snapshot:{filename}")
            return
        if attr_name == "map_cloud_frame":
            self.map_cloud_frame.publish(
                MapCloudFrame.from_pointcloud2(
                    cloud,
                    mode="FULL",
                    source="cpp_slam_status:map_cloud",
                    sequence=self._last_observation_sequence,
                )
            )
        else:
            getattr(self, attr_name).publish(cloud)
        if attr_name == "registered_cloud":
            self._latest_registered_cloud = cloud
            self._publish_map_observation_if_ready()
        self._record_message(topic)

    def _publish_map_observation_if_ready(self) -> None:
        status = self._latest_observation_status
        cloud = self._latest_registered_cloud
        if not isinstance(status, Mapping) or cloud is None:
            return
        sequence = _int(status.get("observation_sequence"))
        source_epoch = _int(status.get("source_epoch"))
        if source_epoch <= 0 or sequence <= 0:
            return
        if not (
            source_epoch > self._last_published_observation_epoch
            or (
                source_epoch == self._last_published_observation_epoch
                and sequence > self._last_published_observation_sequence
            )
        ):
            return
        scan_state = status.get("map_scan_pose")
        if not isinstance(scan_state, Mapping):
            return
        scan_stamp = _float(scan_state.get("stamp_s"), 0.0)
        if scan_stamp <= 0.0 or not math.isfinite(scan_stamp):
            self._record_decode_error("map_observation")
            return
        cloud_stamp = float(cloud.ts)
        if not math.isfinite(cloud_stamp):
            self._record_decode_error("map_observation")
            return
        if abs(cloud_stamp - scan_stamp) > 1e-4:
            return
        scan_pose = scan_state.get("pose")
        if not isinstance(scan_pose, Mapping):
            self._record_decode_error("map_observation")
            return
        map_frame = str(scan_state.get("frame_id") or "")
        sensor_frame = str(scan_state.get("child_frame_id") or "")
        if not map_frame or not sensor_frame:
            self._record_decode_error("map_observation")
            return
        if str(cloud.frame_id) != sensor_frame:
            return
        if map_frame != map_frame_id():
            self._record_decode_error("map_observation")
            return
        origin = scan_state.get("sensor_origin")
        if not isinstance(origin, Mapping):
            self._record_decode_error("map_observation")
            return
        pose_fields = ("x", "y", "z", "qx", "qy", "qz", "qw")
        if not set(pose_fields) <= scan_pose.keys():
            self._record_decode_error("map_observation")
            return
        try:
            pose_values = tuple(float(scan_pose[field]) for field in pose_fields)
            if not all(math.isfinite(value) for value in pose_values):
                raise ValueError("scan pose contains non-finite values")
            map_sensor = Transform(
                translation=Vector3(*pose_values[:3]),
                rotation=Quaternion(*pose_values[3:]).normalize(),
                frame_id=map_frame,
                child_frame_id=sensor_frame,
                ts=scan_stamp,
            )
            observation = MapObservationFrame(
                points=cloud.points,
                sequence=sequence,
                reset_epoch=source_epoch,
                ts=scan_stamp,
                frame_id=map_sensor.frame_id,
                sensor_frame_id=sensor_frame,
                sensor_origin=Vector3(*(float(origin[axis]) for axis in ("x", "y", "z"))),
                map_sensor_pose=Pose(map_sensor.translation, map_sensor.rotation),
                map_sensor_transform=map_sensor,
                pose_quality={
                    "confidence": _float(status.get("confidence"), 0.0),
                    "localization_quality": _float(status.get("localization_quality"), 0.0),
                    "state": str(status.get("state") or ""),
                    "reason": str(status.get("reason") or ""),
                },
                source="cpp_slam_status:registered_cloud_body",
            )
        except (TypeError, ValueError, ZeroDivisionError):
            self._record_decode_error("map_observation")
            return
        self.map_observation.publish(observation)
        self._last_published_observation_epoch = source_epoch
        self._last_published_observation_sequence = sequence
        self._last_observation_sequence = sequence

    def _publish_stale_if_needed(self) -> None:
        if not self._last_status_monotonic:
            return
        age_s = max(0.0, time.monotonic() - self._last_status_monotonic)
        if age_s <= self._status_snapshot_stale_after_s or self._stale_status_published:
            return
        self._status_snapshot_stale = True
        self._stale_status_published = True
        latest = self._latest_observation_status or {}
        status = {
            "runtime_instance_id": str(latest.get("runtime_instance_id") or ""),
            "source_epoch": _int(latest.get("source_epoch")),
            "observation_sequence": _int(latest.get("observation_sequence")),
            "map_frame_jump_sequence": _int(latest.get("map_frame_jump_sequence")),
            "state": "STALE",
            "confidence": 0.0,
            "quality": 0.0,
            "backend": "slam_runtime",
            "backend_profile": self._backend_profile,
            "health_source": STATUS_SNAPSHOT_HEALTH_SOURCE,
            "source": "slam_runtime_adapter",
            "reason": "slam_runtime_status_stale",
            "ts": time.time(),
            "alive": False,
            "has_odom": False,
            "pose_fresh": False,
            "odom_age_ms": round(age_s * 1000.0, 1),
            "status_snapshot_age_s": age_s,
        }
        if self._last_map_odom_tf is not None:
            invalidation = self._invalidate_map_odom_tf(
                reason="slam_runtime_status_stale",
                stamp_s=status["ts"],
                runtime_id=status["runtime_instance_id"],
                source_epoch=status["source_epoch"],
                reset=False,
            )
            status["map_odom_tf"] = dict(invalidation)
        self.localization_status.publish(status)
        self.localization_quality.publish(0.0)
        self.alive.publish(False)
        self._record_message(TOPICS.localization_health)

    def _record_message(self, topic: str) -> None:
        self._message_counts[topic] += 1
        self._last_message_ts = time.time()

    def _record_decode_error(self, topic: str) -> None:
        self._decode_errors[topic] += 1
        logger.debug("C++ SLAM status decode failed for %s", topic, exc_info=True)

def _source_reset_reason(payload: Mapping[str, Any]) -> bool:
    reason = str(payload.get("reason") or "").strip().lower()
    return reason in SOURCE_RESET_REASONS


def _ltlio_degeneracy(raw: Any) -> dict[str, Any] | None:
    if not isinstance(raw, Mapping):
        return None

    available_value = raw.get("available")
    available = None if available_value is None else bool(available_value)
    detected = bool(raw.get("detected", False)) if available is not False else False
    dof_count = max(0, _int(raw.get("degenerate_dof_count")))
    condition_number = (
        None
        if available is False or raw.get("condition_number") is None
        else _float(raw.get("condition_number"), 0.0)
    )
    converged = bool(raw.get("converged", False))

    def _finite_vector(value: Any, length: int) -> list[float] | None:
        if not isinstance(value, (list, tuple)) or len(value) != length:
            return None
        parsed = [_float(item, math.nan) for item in value]
        return parsed if all(math.isfinite(item) for item in parsed) else None

    principal = raw.get("principal_directions")
    principal_directions = None
    if isinstance(principal, (list, tuple)) and len(principal) == 6:
        rows = [_finite_vector(row, 6) for row in principal]
        if all(row is not None for row in rows):
            principal_directions = rows
    categories = raw.get("categories")
    categories = (
        list(categories)
        if isinstance(categories, (list, tuple))
        and len(categories) == 6
        and all(item in {"OBSERVABLE", "PARTIAL", "UNOBSERVABLE"} for item in categories)
        else None
    )
    support_ratios = _finite_vector(raw.get("support_ratios"), 6)
    if support_ratios is not None and any(value < 0.0 or value > 1.0 for value in support_ratios):
        support_ratios = None
    return {
        "available": available,
        "detected": detected,
        "degenerate_dof_count": dof_count,
        "condition_number": condition_number,
        "min_eigenvalue": None if available is False else _float(raw.get("min_eigenvalue"), 0.0),
        "max_eigenvalue": None if available is False else _float(raw.get("max_eigenvalue"), 0.0),
        "effective_ratio": _float(raw.get("effective_ratio"), 0.0),
        "pos_cov_trace": _float(raw.get("pos_cov_trace"), 0.0),
        "iter_num": _int(raw.get("iter_num")),
        "converged": converged,
        "direction_frame": str(raw.get("direction_frame") or "") or None,
        "rotation_scale_m": None if available is False else _float(raw.get("rotation_scale_m"), 0.0),
        "eigenvalues": None if available is False else _finite_vector(raw.get("eigenvalues"), 6),
        "principal_directions": principal_directions,
        "categories": categories,
        "support_ratios": support_ratios,
        "update_applied": bool(raw.get("update_applied", False)),
        "guidance": str(raw.get("guidance") or "none"),
    }


def _odometry_from_status_snapshot(payload: Mapping[str, Any]) -> Odometry | None:
    if not bool(payload.get("has_odom", False)):
        return None
    raw_odom = payload.get("map_odometry")
    raw_pose = raw_odom.get("pose") if isinstance(raw_odom, Mapping) else None
    if not isinstance(raw_odom, Mapping) or not isinstance(raw_pose, Mapping):
        return None
    orientation = Quaternion(
        _float(raw_pose.get("qx"), 0.0),
        _float(raw_pose.get("qy"), 0.0),
        _float(raw_pose.get("qz"), 0.0),
        _float(raw_pose.get("qw"), 1.0),
    )
    raw_twist = raw_odom.get("twist")
    if raw_odom.get("frame_id") != "map" or not isinstance(raw_twist, Mapping):
        return None
    # Native SLAM resolves map pose and body twist from the same source snapshot.
    linear = Vector3(*(float(raw_twist[axis]) for axis in ("vx", "vy", "vz")))
    angular = Vector3(*(float(raw_twist[axis]) for axis in ("wx", "wy", "wz")))
    return Odometry(
        pose=Pose(
            position=Vector3(
                _float(raw_pose.get("x"), 0.0),
                _float(raw_pose.get("y"), 0.0),
                _float(raw_pose.get("z"), 0.0),
            ),
            orientation=orientation,
        ),
        twist=Twist(linear=linear, angular=angular),
        twist_available=True,
        ts=_float(payload.get("stamp_s"), 0.0),
        frame_id=str(raw_odom.get("frame_id") or topic_default_frame_id(TOPICS.odometry)),
        child_frame_id=str(raw_odom.get("child_frame_id") or body_frame_id()),
        session_distance_m=raw_odom.get("session_distance_m"),
        session_distance_source=raw_odom.get("session_distance_source"),
    )


def _tf_xyz_yaw(tf: Mapping[str, Any]) -> tuple[tuple[float, float, float], float]:
    xyz = (
        _float(tf.get("tx"), 0.0),
        _float(tf.get("ty"), 0.0),
        _float(tf.get("tz"), 0.0),
    )
    qx = _float(tf.get("qx"), 0.0)
    qy = _float(tf.get("qy"), 0.0)
    qz = _float(tf.get("qz"), 0.0)
    qw = _float(tf.get("qw"), 1.0)
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return xyz, math.degrees(math.atan2(siny_cosp, cosy_cosp))


def _xyz_distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]))


def _yaw_delta_deg(a: float, b: float) -> float:
    delta = (b - a + 180.0) % 360.0 - 180.0
    return abs(delta)


def _float(value: Any, default: float) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _int(value: Any, default: int = 0) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default
