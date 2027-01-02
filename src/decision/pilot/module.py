"""PilotModule — managed Host Module wrapping LingTu NavPilot (RUA).

Ports:
  In:  odometry, color_image, camera_info, lidar_scan,
       navigation_state, navigation_goal_status, gnss_fusion_health, map_odom_tf
  Out: agent_message
"""

from __future__ import annotations

import asyncio
import json
import logging
import math
import threading
import time
import uuid
from collections.abc import Mapping
from typing import Any

import numpy as np

from decision.pilot.agent_loop import (
    NavPilot,
    PilotResult,
    PilotStepEvent,
    make_llm_client_vlm_fn,
)
from decision.pilot.observation import (
    CameraIntrinsics as PilotCameraIntrinsics,
)
from decision.pilot.observation import (
    CameraView,
    GnssSnapshot,
    ObservationTicket,
    build_camera_extrinsic,
    split_equirectangular_4views,
)
from decision.pilot.pose_buffer import Pose3D, PoseHistoryBuffer
from decision.pilot.raycaster import LidarPixelRaycaster, RollingLidarVoxelMap
from decision.pilot.route_provider import AmapRouteClient, GeoReference
from decision.pilot.state_gate import MotionPhase, RobotMotionState, RobotPosture
from decision.pilot.tools import PilotActionPorts
from message.generated.enums import (
    NavigationControlMode,
    NavigationExecutionState,
    NavigationGoalState,
    NavigationLifecycle,
)
from runtime.module import Module, skill
from runtime.msgs.nav import NavigationGoalStatus, NavigationState, Odometry
from runtime.msgs.sensor import CameraIntrinsics, Image, PointCloud2
from runtime.registry import register
from runtime.stream import In, Out

logger = logging.getLogger(__name__)


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rot_to_rpy(rot: np.ndarray) -> tuple[float, float, float]:
    sin_p = max(-1.0, min(1.0, -float(rot[2, 0])))
    pitch = math.asin(sin_p)
    roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
    yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return roll, pitch, yaw


def _parse_tf_matrix(data: Mapping[str, Any]) -> np.ndarray | None:
    try:
        if "translation" in data and "rotation" in data:
            tr = data["translation"]
            ro = data["rotation"]
            tx, ty, tz = float(tr["x"]), float(tr["y"]), float(tr["z"])
            qx, qy, qz, qw = float(ro["x"]), float(ro["y"]), float(ro["z"]), float(ro["w"])
        elif "tx" in data and "qw" in data:
            tx, ty, tz = float(data["tx"]), float(data["ty"]), float(data["tz"])
            qx, qy, qz, qw = float(data["qx"]), float(data["qy"]), float(data["qz"]), float(data["qw"])
        else:
            return None
        if not all(math.isfinite(v) for v in (tx, ty, tz, qx, qy, qz, qw)):
            return None
        mat = np.eye(4, dtype=np.float64)
        mat[:3, :3] = _quat_to_rot(qx, qy, qz, qw)
        mat[:3, 3] = (tx, ty, tz)
        return mat
    except (KeyError, TypeError, ValueError):
        return None


@register("pilot", "default", description="Generalist VLM navigation pilot (RUA)")
class PilotModule(Module, layer=4):
    """Managed Host Module exposing LingTu NavPilot over sensor streams and nav.commands RPC."""

    runtime_id = "PilotModule"

    odometry: In[Odometry]
    color_image: In[Image]
    camera_info: In[CameraIntrinsics]
    lidar_scan: In[PointCloud2]
    navigation_state: In[NavigationState]
    navigation_goal_status: In[NavigationGoalStatus]
    gnss_fusion_health: In[dict]
    map_odom_tf: In[dict]

    agent_message: Out[dict]

    def __init__(
        self,
        *,
        llm_backend: str = "kimi",
        llm_model: str = "",
        llm_base_url: str = "",
        llm_api_key_env: str = "",
        llm_timeout_sec: float = 20.0,
        thinking_mode: str = "disabled",
        max_steps: int = 120,
        min_cycle_interval_s: float = 0.25,
        voxel_size_m: float = 0.14,
        support_height_m: float = 0.42,
        camera_mount_xyz: tuple[float, float, float] = (0.28, 0.0, 0.12),
        camera_pitch_rad: float = 0.0,
        max_image_age_s: float = 1.5,
        max_consecutive_failures: int = 5,
        equirectangular_pano: bool = False,
        amap_client: Any = None,
        vlm_turn_override: Any = None,
        **config: Any,
    ) -> None:
        super().__init__(**config)
        self._llm_backend = str(llm_backend or "kimi")
        self._llm_model = str(llm_model or "")
        self._llm_base_url = str(llm_base_url or "")
        self._llm_api_key_env = str(llm_api_key_env or "")
        self._llm_timeout_sec = max(5.0, float(llm_timeout_sec))
        self._thinking_mode = str(thinking_mode or "disabled")
        self._max_steps = max(1, int(max_steps))
        self._min_cycle_interval_s = max(0.0, float(min_cycle_interval_s))
        self._support_height_m = float(support_height_m)
        self._camera_mount_xyz = tuple(float(v) for v in camera_mount_xyz)
        self._camera_pitch_rad = float(camera_pitch_rad)
        self._max_image_age_s = max(0.0, float(max_image_age_s))
        self._max_consecutive_failures = max(1, int(max_consecutive_failures))
        self._equirectangular_pano = bool(equirectangular_pano)
        self._amap_client = amap_client
        self._vlm_turn_override = vlm_turn_override

        self._nav_commands: Any = None
        self._llm_module: Any = None
        self._fallback_llm_client: Any = None

        self._sensor_lock = threading.RLock()
        self._pose_buffer = PoseHistoryBuffer(max_samples=3000)
        self._voxel_map = RollingLidarVoxelMap(voxel_size_m=float(voxel_size_m))
        self._raycaster = LidarPixelRaycaster(
            self._voxel_map,
            support_height_m=self._support_height_m,
        )
        self._t_map_odom: np.ndarray | None = None
        self._latest_bgr: np.ndarray | None = None
        self._latest_image_ts: float = 0.0
        self._latest_image_rx_mono: float = 0.0
        self._latest_lidar_rx_mono: float = 0.0
        self._clock_skew_s: float = 0.0
        self._latest_intrinsics: PilotCameraIntrinsics | None = None
        self._latest_gnss: GnssSnapshot | None = None
        self._latest_speed_mps: float = 0.0
        self._latest_pitch_deg: float = 0.0
        self._motion_state = RobotMotionState()
        self._obs_seq = 0

        self._run_lock = threading.RLock()
        self._active_agent: NavPilot | None = None
        self._active_thread: threading.Thread | None = None
        self._active_run_id: str | None = None
        self._active_instruction: str = ""
        self._active_task_id: str = ""
        self._active_paused: bool = False
        self._last_event: dict[str, Any] | None = None
        self._last_result: dict[str, Any] | None = None
        self._steps_executed: int = 0
        self._started_at: float | None = None

    def on_system_modules(self, modules: Mapping[str, Any]) -> None:
        self._nav_commands = modules.get("nav.commands")
        self._llm_module = modules.get("LLMModule")

    def setup(self) -> None:
        self.odometry.subscribe(self._on_odometry)
        self.color_image.subscribe(self._on_color_image)
        self.camera_info.subscribe(self._on_camera_info)
        self.lidar_scan.subscribe(self._on_lidar_scan)
        self.navigation_state.subscribe(self._on_navigation_state)
        self.navigation_goal_status.subscribe(self._on_navigation_goal_status)
        self.gnss_fusion_health.subscribe(self._on_gnss_fusion_health)
        self.map_odom_tf.subscribe(self._on_map_odom_tf)

    def start(self) -> None:
        super().start()

    def stop(self) -> None:
        self.stop_run(reason="module_stop", wait_timeout_s=0.5)
        super().stop()

    def health(self) -> dict[str, Any]:
        return {
            "ok": True,
            "running": bool(self._running),
            "pilot": self.run_status(),
        }

    # -- Sensor ingestion ---------------------------------------------------

    def _on_map_odom_tf(self, msg: Any) -> None:
        if not isinstance(msg, Mapping):
            return
        if msg.get("valid") is False:
            with self._sensor_lock:
                self._t_map_odom = None
            return
        mat = _parse_tf_matrix(msg)
        if mat is not None:
            with self._sensor_lock:
                self._t_map_odom = mat

    def _on_odometry(self, odom: Odometry) -> None:
        pose = getattr(odom, "pose", None)
        if pose is None:
            return
        ts = float(getattr(odom, "ts", 0.0) or time.time())
        pos = np.array([float(pose.x), float(pose.y), float(pose.z)], dtype=np.float64)
        q = getattr(pose, "orientation", None)
        if q is not None:
            rot = _quat_to_rot(float(q.x), float(q.y), float(q.z), float(q.w))
        else:
            yaw = float(getattr(pose, "yaw", 0.0))
            c, s = math.cos(yaw), math.sin(yaw)
            rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

        frame_id = str(getattr(odom, "frame_id", "") or "").strip().lstrip("/").lower()
        with self._sensor_lock:
            if frame_id not in {"map", "world"} and self._t_map_odom is not None:
                pos = self._t_map_odom[:3, :3] @ pos + self._t_map_odom[:3, 3]
                rot = self._t_map_odom[:3, :3] @ rot
            roll, pitch, yaw = _rot_to_rpy(rot)
            self._latest_speed_mps = math.hypot(float(odom.vx), float(odom.vy))
            self._latest_pitch_deg = math.degrees(pitch)
            self._pose_buffer.push(
                Pose3D.from_xyz_rpy(
                    ts,
                    float(pos[0]),
                    float(pos[1]),
                    float(pos[2]),
                    roll=roll,
                    pitch=pitch,
                    yaw=yaw,
                )
            )

    def _on_color_image(self, img: Image) -> None:
        try:
            bgr = img.to_bgr().data
            if bgr is None or not hasattr(bgr, "shape") or bgr.ndim < 2:
                return
            arr = np.ascontiguousarray(bgr, dtype=np.uint8)
            ts = float(getattr(img, "ts", 0.0) or time.time())
            with self._sensor_lock:
                self._latest_bgr = arr
                self._latest_image_ts = ts
                self._latest_image_rx_mono = time.monotonic()
        except Exception:
            logger.debug("PilotModule color_image decode skipped", exc_info=True)

    def _on_camera_info(self, info: CameraIntrinsics) -> None:
        fx = float(getattr(info, "fx", 0.0) or 0.0)
        fy = float(getattr(info, "fy", 0.0) or 0.0)
        w = int(getattr(info, "width", 0) or 0)
        h = int(getattr(info, "height", 0) or 0)
        if fx > 0.0 and fy > 0.0 and w > 0 and h > 0:
            intr = PilotCameraIntrinsics(
                width=w,
                height=h,
                fx=fx,
                fy=fy,
                cx=float(getattr(info, "cx", w * 0.5)),
                cy=float(getattr(info, "cy", h * 0.5)),
            )
            with self._sensor_lock:
                self._latest_intrinsics = intr

    def _on_lidar_scan(self, cloud: PointCloud2) -> None:
        pts = getattr(cloud, "points", None)
        if pts is None or not hasattr(pts, "shape") or pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 3:
            return
        xyz = np.asarray(pts[:, :3], dtype=np.float64)
        finite = np.isfinite(xyz).all(axis=1)
        xyz = xyz[finite]
        if xyz.shape[0] == 0:
            return

        ts = float(getattr(cloud, "ts", 0.0) or time.time())
        frame_id = str(getattr(cloud, "frame_id", "") or "").strip().lstrip("/").lower()
        with self._sensor_lock:
            pose = self._pose_buffer.interpolate(ts) or self._pose_buffer.latest()
            if frame_id in {"map", "world"}:
                world_pts = xyz
            elif frame_id in {"odom", "camera_init"}:
                world_pts = (
                    (xyz @ self._t_map_odom[:3, :3].T) + self._t_map_odom[:3, 3]
                    if self._t_map_odom is not None
                    else xyz
                )
            elif pose is not None:
                # D-01: full 3D SO(3) rotation preserves roll/pitch on stairs and slopes.
                rot = pose.rotation_matrix()
                world_pts = (xyz @ rot.T) + np.array([pose.x, pose.y, pose.z], dtype=np.float64)
            else:
                world_pts = xyz
            robot_xyz = (pose.x, pose.y, pose.z) if pose is not None else (0.0, 0.0, self._support_height_m)
            self._latest_lidar_rx_mono = time.monotonic()
        self._voxel_map.ingest_world_points(world_pts, robot_xyz=robot_xyz, stamp_s=ts)

    def _on_navigation_state(self, state: NavigationState) -> None:
        authority = str(getattr(state, "authority", "") or "").strip().lower()
        control_mode = int(getattr(state, "control_mode", int(NavigationControlMode.UNKNOWN)))
        lifecycle = int(getattr(state, "lifecycle_state", int(NavigationLifecycle.IDLE)))
        exec_state = int(getattr(state, "execution_state", int(NavigationExecutionState.IDLE)))
        hold_reason = str(getattr(state, "hold_reason", "") or "").strip()
        failure_code = str(getattr(state, "failure_code", "") or "").strip()

        estop_active = authority == "estop"
        autonomy_allowed = control_mode in {
            int(NavigationControlMode.AUTONOMY),
            int(NavigationControlMode.UNKNOWN),
        }

        if estop_active:
            posture = RobotPosture.BRAKE_HOLD
            phase = MotionPhase.STOPPED
        elif lifecycle == int(NavigationLifecycle.PAUSED) or bool(hold_reason):
            posture = RobotPosture.BRAKE_HOLD
            phase = MotionPhase.WAITING
        elif exec_state == int(NavigationExecutionState.FOLLOWING) or lifecycle == int(NavigationLifecycle.EXECUTING):
            posture = RobotPosture.WALKING
            phase = MotionPhase.MOVING
        elif exec_state == int(NavigationExecutionState.REACHED) or lifecycle == int(NavigationLifecycle.SUCCESS):
            posture = RobotPosture.STAND_IDLE
            phase = MotionPhase.GOAL_REACHED
        elif exec_state == int(NavigationExecutionState.BLOCKED) or lifecycle == int(NavigationLifecycle.FAILED):
            posture = RobotPosture.STAND_IDLE
            phase = MotionPhase.BLOCKED
        else:
            posture = RobotPosture.STAND_IDLE
            phase = MotionPhase.IDLE

        with self._sensor_lock:
            self._motion_state = RobotMotionState(
                posture=posture,
                motion_phase=phase,
                speed_mps=self._latest_speed_mps,
                pitch_deg=self._latest_pitch_deg,
                brake_locked=(posture is RobotPosture.BRAKE_HOLD),
                estop_active=estop_active,
                autonomy_allowed=autonomy_allowed,
                blocked_reason=failure_code or hold_reason,
            )

        if estop_active or not autonomy_allowed:
            reason = "estop_nav_state" if estop_active else "autonomy_revoked"
            self._cancel_active_async(reason)

    def _on_navigation_goal_status(self, status: NavigationGoalStatus) -> None:
        raw_state = getattr(status, "state", None)
        try:
            code = int(raw_state) if raw_state is not None else 0
        except (TypeError, ValueError):
            code = 0
        with self._sensor_lock:
            cur = self._motion_state
            if code == int(NavigationGoalState.REACHED):
                self._motion_state = RobotMotionState(
                    posture=RobotPosture.STAND_IDLE,
                    motion_phase=MotionPhase.GOAL_REACHED,
                    speed_mps=self._latest_speed_mps,
                    pitch_deg=self._latest_pitch_deg,
                    brake_locked=cur.brake_locked,
                    estop_active=cur.estop_active,
                    autonomy_allowed=cur.autonomy_allowed,
                )
            elif code == int(NavigationGoalState.FAILED):
                self._motion_state = RobotMotionState(
                    posture=RobotPosture.STAND_IDLE,
                    motion_phase=MotionPhase.BLOCKED,
                    speed_mps=self._latest_speed_mps,
                    pitch_deg=self._latest_pitch_deg,
                    brake_locked=cur.brake_locked,
                    estop_active=cur.estop_active,
                    autonomy_allowed=cur.autonomy_allowed,
                    blocked_reason=str(getattr(status, "reason", "") or "goal_failed"),
                )
            elif code == int(NavigationGoalState.PAUSED):
                self._motion_state = RobotMotionState(
                    posture=RobotPosture.BRAKE_HOLD,
                    motion_phase=MotionPhase.WAITING,
                    speed_mps=self._latest_speed_mps,
                    pitch_deg=self._latest_pitch_deg,
                    brake_locked=True,
                    estop_active=cur.estop_active,
                    autonomy_allowed=cur.autonomy_allowed,
                )

    def _on_gnss_fusion_health(self, data: Any) -> None:
        if not isinstance(data, Mapping):
            return
        try:
            raw_fix = data.get("fix_type")
            fix_type = int(raw_fix) if raw_fix is not None else 1
            raw_acc = data.get("accuracy_m", data.get("hdop", 1.5))
            acc = float(raw_acc) if raw_acc is not None else 1.5
        except (TypeError, ValueError):
            return
        lat = data.get("latitude", data.get("lat"))
        lng = data.get("longitude", data.get("lng", data.get("lon")))
        if lat is None or lng is None:
            # Record indoor fix loss even when coordinates are omitted so stale outdoor RTK is cleared.
            if fix_type <= 0:
                with self._sensor_lock:
                    prev = self._latest_gnss
                    self._latest_gnss = GnssSnapshot(
                        latitude=prev.latitude if prev is not None else 0.0,
                        longitude=prev.longitude if prev is not None else 0.0,
                        altitude=prev.altitude if prev is not None else 0.0,
                        accuracy_m=max(acc, 99.0),
                        heading_deg=None,
                        fix_type=fix_type,
                    )
            return
        try:
            f_lat, f_lng = float(lat), float(lng)
            if not (math.isfinite(f_lat) and math.isfinite(f_lng)):
                return
            snap = GnssSnapshot(
                latitude=f_lat,
                longitude=f_lng,
                altitude=float(data.get("altitude", data.get("alt", 0.0)) or 0.0),
                accuracy_m=acc,
                heading_deg=float(data["heading_deg"]) if data.get("heading_deg") is not None else None,
                fix_type=fix_type,
            )
            with self._sensor_lock:
                self._latest_gnss = snap
        except (TypeError, ValueError):
            return

    # -- Observation ticket builder ----------------------------------------

    def _capture_ticket(self) -> ObservationTicket | None:
        now_mono = time.monotonic()
        with self._sensor_lock:
            bgr = self._latest_bgr
            img_ts = self._latest_image_ts
            img_rx = self._latest_image_rx_mono
            intr = self._latest_intrinsics
            gnss = self._latest_gnss
            ms = self._motion_state
            if bgr is None:
                return None
            # D-03b: reject frozen camera frames older than max_image_age_s.
            if self._max_image_age_s > 0.0 and img_rx > 0.0 and (now_mono - img_rx) > self._max_image_age_s:
                logger.warning("PilotModule skipping stale camera frame (age=%.2fs)", now_mono - img_rx)
                return None
            latest_pose = self._pose_buffer.latest()
            if latest_pose is not None and img_ts > 0.0:
                skew = abs(img_ts - latest_pose.stamp_s)
                self._clock_skew_s = skew
                if skew > 2.0:
                    logger.warning("PilotModule camera/odom clock skew detected (%.2fs); falling back to latest pose", skew)
            pose = self._pose_buffer.interpolate(img_ts) or latest_pose
            if pose is None:
                return None
            self._obs_seq += 1
            obs_id = f"obs_{self._obs_seq:04d}"

        h, w = int(bgr.shape[0]), int(bgr.shape[1])
        is_pano = self._equirectangular_pano or (w >= 2 * h - 16 and w >= 512)
        if is_pano:
            return split_equirectangular_4views(
                bgr,
                body_pose=pose,
                obs_id=obs_id,
                capture_ts=img_ts or time.time(),
                mount_offset_body_m=self._camera_mount_xyz,
                gnss=gnss,
                motion_state=ms,
            )

        if intr is None or intr.width != w or intr.height != h:
            intr = PilotCameraIntrinsics.from_hfov(w, h, hfov_deg=90.0)
        t_world_cam = build_camera_extrinsic(
            pose,
            mount_offset_body_m=self._camera_mount_xyz,
            view_yaw_rad=0.0,
            view_pitch_rad=self._camera_pitch_rad,
        )
        view = CameraView(
            view_idx=0,
            name="front",
            image_bgr=bgr,
            intrinsics=intr,
            T_world_cam=t_world_cam,
        )
        return ObservationTicket(
            obs_id=obs_id,
            capture_ts=img_ts or time.time(),
            body_pose=pose,
            views=(view,),
            gnss=gnss,
            motion_state=ms,
        )

    # -- Nav command RPC bridges -------------------------------------------

    def _dispatch_goal(
        self,
        *,
        x: float,
        y: float,
        z: float,
        yaw_rad: float | None = None,
        yaw: float | None = None,
        task_id: str,
        continue_motion: bool = True,
        request_id: str | None = None,
    ) -> dict[str, Any]:
        nav = self._nav_commands
        if nav is None:
            return {"ok": False, "error": "nav_commands_unavailable"}
        req_id = request_id or f"pilot-req-{uuid.uuid4().hex[:10]}"
        eff_yaw = yaw_rad if yaw_rad is not None else yaw
        receipt = nav.send_goal(
            float(x),
            float(y),
            float(z),
            eff_yaw,
            task_id=task_id,
            request_id=req_id,
            continue_motion=bool(continue_motion),
        )
        with self._run_lock:
            self._active_task_id = task_id
            self._active_paused = False
        if hasattr(receipt, "to_dict"):
            data = receipt.to_dict()
            return {"ok": bool(data.get("accepted", True)), **data}
        if isinstance(receipt, Mapping):
            return {"ok": bool(receipt.get("accepted", True)), **dict(receipt)}
        return {"ok": True, "task_id": task_id, "request_id": req_id}

    def _stop_motion(self, reason: str) -> dict[str, Any]:
        nav = self._nav_commands
        if nav is None:
            return {"ok": False, "error": "nav_commands_unavailable"}
        with self._run_lock:
            task_id = self._active_task_id
            self._active_task_id = ""
            self._active_paused = False
        if task_id and callable(getattr(nav, "cancel_task", None)):
            try:
                nav.cancel_task(task_id, reason=reason)
            except Exception:
                logger.debug("PilotModule cancel_task skipped", exc_info=True)
        nav.stop_motion(reason=reason)
        return {"ok": True, "reason": reason}

    def _hold_motion(self, reason: str, lock: bool) -> dict[str, Any]:
        nav = self._nav_commands
        if nav is None:
            return {"ok": False, "error": "nav_commands_unavailable"}
        with self._run_lock:
            task_id = self._active_task_id
            was_paused = self._active_paused
        if lock:
            if task_id and callable(getattr(nav, "pause_task", None)):
                try:
                    nav.pause_task(task_id, reason=reason)
                    with self._run_lock:
                        self._active_paused = True
                    return {"ok": True, "locked": True, "via": "pause_task"}
                except Exception:
                    logger.debug("PilotModule pause_task fallback to stop_motion", exc_info=True)
            nav.stop_motion(reason=reason)
            with self._run_lock:
                self._active_paused = True
            return {"ok": True, "locked": True, "via": "stop_motion"}

        with self._run_lock:
            self._active_paused = False
        if was_paused and task_id and callable(getattr(nav, "resume_task", None)):
            try:
                nav.resume_task(task_id, reason=reason)
                return {"ok": True, "locked": False, "via": "resume_task"}
            except Exception:
                logger.debug("PilotModule resume_task skipped before next goal", exc_info=True)
        return {"ok": True, "locked": False}

    def _set_posture(self, target: str, reason: str) -> dict[str, Any]:
        nav = self._nav_commands
        if nav is None:
            return {"ok": False, "error": "nav_commands_unavailable"}
        if target == "stand" and callable(getattr(nav, "stand", None)):
            res = nav.stand(reason=reason)
            return {"ok": True, "result": res}
        if target == "sit" and callable(getattr(nav, "sit", None)):
            res = nav.sit(reason=reason)
            return {"ok": True, "result": res}
        if target == "release_brake" and callable(getattr(nav, "resume_autonomy", None)):
            res = nav.resume_autonomy(reason=reason)
            return {"ok": True, "result": res}
        return {"ok": True, "target": target, "noop": True}

    def _resolve_vlm_turn(self) -> Any:
        if self._vlm_turn_override is not None:
            return self._vlm_turn_override
        if self._llm_module is not None and callable(getattr(self._llm_module, "chat_with_tools", None)):
            return make_llm_client_vlm_fn(
                self._llm_module,
                thinking_mode=self._thinking_mode,
                step_timeout_s=self._llm_timeout_sec,
            )
        if self._fallback_llm_client is None:
            from decision.llm.client import LLMConfig, create_llm_client

            cfg = LLMConfig(
                backend=self._llm_backend,
                model=self._llm_model,
                base_url=self._llm_base_url,
                api_key_env=self._llm_api_key_env,
                timeout_sec=self._llm_timeout_sec,
                thinking_mode=self._thinking_mode,
            )
            self._fallback_llm_client = create_llm_client(cfg)
        return make_llm_client_vlm_fn(
            self._fallback_llm_client,
            thinking_mode=self._thinking_mode,
            step_timeout_s=self._llm_timeout_sec,
        )

    def _resolve_amap_client(self) -> AmapRouteClient | None:
        if self._amap_client is not None:
            return self._amap_client
        with self._sensor_lock:
            gnss = self._latest_gnss
        if gnss is None or gnss.fix_type <= 0:
            return None
        georef = GeoReference(
            origin_lat_deg=gnss.latitude,
            origin_lng_deg=gnss.longitude,
            origin_alt_m=gnss.altitude,
        )
        client = AmapRouteClient(georef=georef)
        return client if (client.api_key or client.proxy_token) else None

    # -- Event publishing --------------------------------------------------

    def _publish_event(self, phase: str, text: str, *, run_id: str, metadata: dict[str, Any]) -> None:
        try:
            self.agent_message.publish(
                {
                    "type": "agent_message",
                    "role": "assistant",
                    "phase": phase,
                    "run_id": run_id,
                    "text": text,
                    "metadata": metadata,
                    "ts": time.time(),
                }
            )
        except Exception:
            logger.debug("PilotModule agent_message publish failed", exc_info=True)

    def _on_step_event(self, ev: PilotStepEvent) -> None:
        ev_dict = ev.as_dict()
        with self._run_lock:
            self._last_event = ev_dict
            self._steps_executed = ev.step_idx
        self._publish_event(
            "pilot_step",
            f"[{ev.tool_name}] {ev.summary}" if ev.summary else f"[{ev.tool_name}]",
            run_id=ev.run_id,
            metadata=ev_dict,
        )

    # -- Task lifecycle API ------------------------------------------------

    def start_run(self, instruction: str, body: Mapping[str, Any] | None = None) -> dict[str, Any]:
        clean = str(instruction or "").strip()
        if not clean:
            return {"ok": False, "running": False, "error": "instruction_required"}

        opts = dict(body or {})
        replace = bool(opts.get("replace", False))

        with self._run_lock:
            if self._active_thread is not None and self._active_thread.is_alive():
                if not replace:
                    return {
                        "ok": False,
                        "running": True,
                        "error": "pilot_already_running",
                        "run_id": self._active_run_id,
                        "instruction": self._active_instruction,
                    }
            with self._sensor_lock:
                ms = self._motion_state
            if ms.estop_active:
                return {"ok": False, "running": False, "error": "estop_active"}
            if not ms.autonomy_allowed:
                return {"ok": False, "running": False, "error": "autonomy_mode_disabled"}

        if replace:
            self.stop_run(reason="pilot_replaced", wait_timeout_s=0.5)

        run_id = f"pilot-{uuid.uuid4().hex[:10]}"
        max_steps = int(opts.get("max_steps") or self._max_steps)
        vlm_turn = self._resolve_vlm_turn()
        ports = PilotActionPorts(
            dispatch_goal=self._dispatch_goal,
            stop_motion=self._stop_motion,
            hold_motion=self._hold_motion,
            set_posture=self._set_posture,
            amap_client=self._resolve_amap_client(),
            current_pose=self._pose_buffer.latest,
        )
        agent = NavPilot(
            capture_ticket=self._capture_ticket,
            vlm_turn=vlm_turn,
            raycaster=self._raycaster,
            ports=ports,
            max_steps=max_steps,
            min_cycle_interval_s=self._min_cycle_interval_s,
            max_consecutive_failures=self._max_consecutive_failures,
            on_step=self._on_step_event,
        )

        def _worker() -> None:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            result: PilotResult | None = None
            err: str | None = None
            try:
                result = loop.run_until_complete(agent.run(clean, run_id=run_id))
            except Exception as exc:
                err = str(exc)
                logger.warning("PilotModule run %s crashed: %s", run_id, exc, exc_info=True)
            finally:
                loop.close()
                with self._run_lock:
                    if self._active_run_id == run_id:
                        self._active_agent = None
                        self._active_thread = None
                    if result is not None:
                        self._last_result = {
                            "run_id": result.run_id,
                            "instruction": clean,
                            "success": result.success,
                            "summary": result.summary,
                            "steps_executed": result.steps_executed,
                            "compaction_count": result.compaction_count,
                        }
                    else:
                        self._last_result = {
                            "run_id": run_id,
                            "instruction": clean,
                            "success": False,
                            "summary": err or "aborted",
                            "steps_executed": self._steps_executed,
                        }
                summary_text = (result.summary if result is not None else err) or "stopped"
                self._publish_event(
                    "pilot_finished",
                    summary_text,
                    run_id=run_id,
                    metadata=dict(self._last_result or {}),
                )

        thread = threading.Thread(target=_worker, name=f"lingtu-{run_id}", daemon=True)
        with self._run_lock:
            self._active_agent = agent
            self._active_thread = thread
            self._active_run_id = run_id
            self._active_instruction = clean
            self._steps_executed = 0
            self._last_event = None
            self._started_at = time.time()
        self._publish_event(
            "pilot_started",
            clean,
            run_id=run_id,
            metadata={"run_id": run_id, "instruction": clean},
        )
        thread.start()
        return {
            "ok": True,
            "running": True,
            "run_id": run_id,
            "instruction": clean,
        }

    def _cancel_active_async(self, reason: str) -> bool:
        with self._run_lock:
            agent = self._active_agent
        if agent is None:
            return False
        agent.request_cancel()
        logger.info("PilotModule cancel requested (%s)", reason)
        return True

    def stop_run(self, reason: str = "operator_stop", *, wait_timeout_s: float = 0.5) -> dict[str, Any]:
        with self._run_lock:
            agent = self._active_agent
            thread = self._active_thread
            run_id = self._active_run_id
        was_running = agent is not None or (thread is not None and thread.is_alive())
        if agent is not None:
            agent.request_cancel()
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=max(0.0, float(wait_timeout_s)))
        if was_running and self._nav_commands is not None:
            try:
                self._stop_motion(reason)
            except Exception:
                logger.debug("PilotModule stop_motion after cancel failed", exc_info=True)
        return {
            "ok": True,
            "running": bool(thread is not None and thread.is_alive()),
            "stopped": was_running,
            "run_id": run_id,
            "reason": reason,
        }

    def cancel_all_for_estop(self, reason: str = "estop") -> None:
        self.stop_run(reason=reason, wait_timeout_s=0.5)

    def reset_for_map_clear(self, reason: str = "map_clear") -> None:
        self.stop_run(reason=reason, wait_timeout_s=0.5)
        with self._sensor_lock:
            self._pose_buffer.clear()
            self._voxel_map.clear()
            self._t_map_odom = None

    def run_status(self) -> dict[str, Any]:
        with self._run_lock:
            running = self._active_thread is not None and self._active_thread.is_alive()
            run_id = self._active_run_id
            instruction = self._active_instruction
            last_event = dict(self._last_event) if isinstance(self._last_event, dict) else None
            last_result = dict(self._last_result) if isinstance(self._last_result, dict) else None
            steps = self._steps_executed
            started_at = self._started_at
        with self._sensor_lock:
            ms = self._motion_state.as_dict()
            has_camera = self._latest_bgr is not None
            img_age_s = (time.monotonic() - self._latest_image_rx_mono) if self._latest_image_rx_mono > 0.0 else None
            lidar_age_s = (time.monotonic() - self._latest_lidar_rx_mono) if self._latest_lidar_rx_mono > 0.0 else None
            stale_camera = bool(
                self._max_image_age_s > 0.0 and img_age_s is not None and img_age_s > self._max_image_age_s
            )
            skew_s = round(self._clock_skew_s, 3)
            pose_count = len(self._pose_buffer)
            voxel_count = len(self._voxel_map)
        return {
            "running": running,
            "run_id": run_id,
            "instruction": instruction,
            "steps_executed": steps,
            "started_at": started_at,
            "last_event": last_event,
            "last_result": last_result,
            "motion_state": ms,
            "sensors": {
                "has_camera": has_camera,
                "stale_camera": stale_camera,
                "image_age_s": round(img_age_s, 3) if img_age_s is not None else None,
                "lidar_age_s": round(lidar_age_s, 3) if lidar_age_s is not None else None,
                "clock_skew_s": skew_s,
                "pose_samples": pose_count,
                "lidar_voxels": voxel_count,
            },
        }

    # -- Registered MCP / Gateway skills -----------------------------------

    @skill
    def start_pilot(self, instruction: str) -> str:
        """Start an open-world visual navigation run with NavPilot."""
        return json.dumps(self.start_run(instruction), ensure_ascii=False)

    @skill
    def stop_pilot(self, reason: str = "skill_stop") -> str:
        """Stop the active NavPilot navigation run."""
        return json.dumps(self.stop_run(reason=reason), ensure_ascii=False)

    @skill
    def get_pilot_status(self) -> str:
        """Return current NavPilot run and sensor status."""
        return json.dumps(self.run_status(), ensure_ascii=False)
