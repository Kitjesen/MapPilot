"""Visual servo Module."""

from __future__ import annotations

import asyncio
import base64
import logging
import math
import os
import threading
import time
import uuid
from typing import Any

from decision.vision.candidates import PersonReviewCache, candidate_geometry, review_person_candidates
from decision.vision.follow_tasks import FollowTaskLedger
from decision.vision.person import PersonTracker, verify_candidate
from runtime.module import Module, skill
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalStatus, NavigationState, VisualGoalCancel, VisualGoalRequest
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import Detection3D, SemanticObservation
from runtime.registry import get, register
from runtime.stream import In, Out
from runtime.tf.frames import map_frame_id

logger = logging.getLogger(__name__)

MODE_IDLE = "idle"
MODE_FIND = "find"
MODE_FOLLOW = "follow"  # person following
VISUAL_SERVO_MAP_FRAME_ID = map_frame_id()

_FOLLOW_RECEIPT_SCHEMA = {
    "type": "object",
    "description": "Submission receipt; accepted does not establish execution or motion completion.",
    "properties": {
        "accepted": {"type": "boolean"},
        "request_id": {"type": "string"},
        "reason": {"type": "string"},
        "product_session_id": {"type": "string"},
        "execution_confirmed": {"type": "boolean", "const": False},
        "follow_task_id": {"type": "string", "description": "Present when a retained task is referenced."},
        "state": {"type": "string"},
        "terminal": {"type": "boolean"},
        "confirmation_required": {"type": "boolean"},
    },
    "required": ["accepted", "request_id", "reason", "product_session_id", "execution_confirmed"],
}

_FOLLOW_TASK_SCHEMA = {
    "type": "object",
    "description": "Task snapshot. If found=false the task state is unknown; otherwise inspect terminal, result and reason.",
    "properties": {
        "found": {"type": "boolean"},
        "reason": {"type": "string"},
        "follow_task_id": {"type": "string"},
        "product_session_id": {"type": "string"},
        "state": {"type": "string"},
        "phase": {"type": "string"},
        "confirmation_required": {"type": "boolean"},
        "confirmed_target_id": {"type": "string"},
        "terminal": {"type": "boolean", "description": "True only after the domain task reaches a terminal state."},
        "result": {"type": ["string", "null"], "description": "Terminal outcome, or null while pending."},
        "children": {"type": "object", "description": "Owned native navigation tasks and their feedback."},
        "available_operations": {"type": "array", "items": {"type": "string"}},
        "details": {"type": "object"},
    },
    "required": ["found", "reason"],
}

_SERVO_STATUS_SCHEMA = {
    "type": "object",
    "description": "Current visual-servo state. A submitted goal is not physical completion.",
    "properties": {
        "mode": {"type": "string"},
        "state": {"type": "string"},
        "reason": {"type": "string"},
        "follow_task_id": {"type": ["string", "null"]},
        "product_session_id": {"type": "string"},
        "task_state": {"type": ["string", "null"]},
        "task_terminal": {"type": ["boolean", "null"]},
        "target": {"type": "string"},
        "target_id": {"type": ["string", "null"]},
        "target_visible": {"type": "boolean"},
        "navigation_state": {"type": "string"},
        "navigation_task_id": {"type": ["string", "null"]},
        "navigation_reason": {"type": "string"},
        "available_operations": {"type": "array", "items": {"type": "string"}},
    },
}


@register("visual_servo", "default", description="Map-frame object approach and person following")
class VisualServoModule(Module, layer=4):
    """Turn current map-frame detections into native navigation goals."""

    _GOAL_YAW_DEADBAND_RAD = math.radians(10.0)
    _MISSING_DETECTION_GRACE_S = 0.5
    _LOST_SEARCH_STEP_DWELL_S = 2.0
    _LOST_SEARCH_YAW_TOLERANCE_RAD = math.radians(14.0)
    _UNBOUND_PERSON_REFERENCES = frozenset({
        "我", "本人", "他", "她", "这个人", "那个人", "这位", "那位",
        "me", "myself", "him", "her", "this person", "that person",
    })

    # -- Inputs --
    observation: In[SemanticObservation]
    servo_target: In[str]  # "find:red chair" / "follow:person in red" / "stop"
    goal_status: In[dict]
    navigation_goal_status: In[NavigationGoalStatus]
    navigation_state: In[NavigationState]

    # -- Outputs --
    goal_pose: Out[VisualGoalRequest]
    goal_cancel: Out[VisualGoalCancel]
    servo_status: Out[dict]

    def __init__(
        self,
        follow_distance: float = 1.5,
        target_distance: float = 1.5,
        lost_timeout: float = 5.0,
        goal_rate_hz: float = 2.5,
        goal_deadband_m: float = 0.25,
        person_text_model_path: str = "",
        person_text_device: str = "auto",
        person_appearance_model: str = "",
        person_appearance_device: str = "auto",
        person_appearance_cpu_threads: int = 4,
        person_appearance_min_similarity: float = 0.65,
        person_appearance_margin: float = 0.03,
        person_provisional_min_similarity: float | None = 0.75,
        vision_service_url: str = "",
        product_session_id: str = "",
        lost_search_enabled: bool = True,
        lost_search_timeout_s: float = 8.0,
        lost_search_step_deg: float = 45.0,
        lost_search_max_angle_deg: float = 180.0,
        **kw,
    ):
        super().__init__(**kw)

        self._person_tracker = PersonTracker(
            follow_distance=follow_distance,
            lost_timeout=lost_timeout,
            dino_min_similarity=person_appearance_min_similarity,
            dino_margin=person_appearance_margin,
        )
        # Provisional following is enabled per tick, only while a VLM verifier exists.
        self._provisional_min_similarity = person_provisional_min_similarity
        self._target_distance = float(target_distance)
        self._person_text_model_path = person_text_model_path
        self._person_text_device = person_text_device
        self._person_appearance_model = person_appearance_model
        self._person_appearance_device = person_appearance_device
        self._person_appearance_cpu_threads = int(person_appearance_cpu_threads)
        self._vision_service_url = vision_service_url
        self._remote_vision_client = None
        self._owned_encoders: list[Any] = []
        self._lost_timeout = float(lost_timeout)

        self._mode: str = MODE_IDLE
        self._target_label: str = ""
        self._target_id: str | None = None

        self._robot_pose: tuple = (0.0, 0.0, 0.0)  # (x, y, yaw)
        self._robot_ground_z = 0.0
        self._latest_detections: list[Detection3D] = []
        self._latest_observation: SemanticObservation | None = None
        self._person_reviews = PersonReviewCache(max_gap_s=self._lost_timeout)
        self._latest_detection_ts = 0.0
        self._observation_boundary: tuple[int, str, int] | None = None
        self._latest_observation_sequence = 0
        self._latest_observation_source_ts = 0.0
        self._motion_observation_ready = False
        self._observation_reason = "waiting_perception"
        self._target_last_seen = 0.0
        self._target_visible = False
        self._lost_search_enabled = bool(lost_search_enabled)
        self._lost_search_timeout_s = max(0.0, float(lost_search_timeout_s))
        self._lost_search_step_rad = math.radians(max(10.0, float(lost_search_step_deg)))
        self._lost_search_max_angle_rad = math.radians(max(0.0, float(lost_search_max_angle_deg)))
        self._last_target_bearing_rad: float | None = None
        self._last_target_exit_sign = 1
        self._lost_search_active = False
        self._lost_search_completed = False
        self._lost_search_started_at = 0.0
        self._lost_search_step_started_at = 0.0
        self._lost_search_step = 0
        self._lost_search_anchor_yaw = 0.0
        self._lost_search_goal_yaw: float | None = None

        self._last_status_time = 0.0
        self._goal_interval_s = 1.0 / float(goal_rate_hz)
        self._goal_deadband_m = float(goal_deadband_m)
        self._last_goal_position: tuple[float, float, float] | None = None
        self._last_goal_yaw: float | None = None
        self._last_goal_time = 0.0
        self._goal_published = False
        self._navigation_tasks: set[str] = set()
        self._navigation_task_id: str | None = None
        self._navigation_state = "idle"
        self._navigation_reason = ""
        self._goal_requests: dict[str, str] = {}
        self._product_session_id = str(
            product_session_id or os.environ.get("LINGTU_PRODUCT_SESSION_ID", "")
        ).strip()
        self._follow_task_id = ""
        self._follow_tasks = FollowTaskLedger()
        self._follow_selection: dict | None = None
        self._follow_selection_future = None
        self._follow_selection_evidence = {}
        self._goals = None

        # Person-following target selection (description-based "person in red")
        self._vision_client = None  # LLM client w/ vision (VLM select)
        self._latest_bgr: np.ndarray | None = None  # BGR frame for CLIP/VLM selection
        self._latest_bgr_ts = 0.0
        self._follow_select_pending = False  # need to (re)select target
        self._follow_select_running = False  # VLM selection in flight
        self._follow_select_future = None
        self._follow_verify_running = False  # identity verification in flight
        self._follow_verify_key: tuple[int, str, float | None] | None = None
        self._follow_verify_future = None
        self._follow_select_method = ""  # clip | vlm | unavailable
        self._follow_reference_crop: np.ndarray | None = None
        self._intent_generation = 0
        self._state_lock = threading.RLock()
        self._last_perception_time = 0.0
        self._watchdog_stop = threading.Event()
        self._watchdog_thread: threading.Thread | None = None
        self._llm_module = None
        self._estop_active = False

    def on_system_modules(self, modules: dict) -> None:
        """Discover the optional vision-capable LLM."""
        self._llm_module = modules.get("LLMModule")
        goals = modules.get("nav.goals")
        self._goals = goals
        if goals is not None:
            self._product_session_id = goals.product_session_id
        self._refresh_vision_client()

    def _refresh_vision_client(self) -> None:
        if self._remote_vision_client is not None:
            self._vision_client = self._remote_vision_client
            return
        client = getattr(self._llm_module, "client", None)
        self._vision_client = (
            client
            if self._client_supports_vision(client) and client.is_available()
            else None
        )

    def can_select_follow_target(self) -> bool:
        """Return whether descriptive person selection is available."""
        self._refresh_vision_client()
        return (
            self._single_person_id() is not None
            or self._person_tracker.has_image_selector
            or self._vision_client is not None
        )

    def _single_person_id(self) -> str | None:
        if (
            self._last_perception_time <= 0.0
            or time.monotonic() - self._last_perception_time > self._lost_timeout
        ):
            return None
        people = [
            detection
            for detection in self._person_reviews.filter(self._latest_detections)
            if (detection.label or "").lower() in self._PERSON_LABELS
        ]
        if len(people) != 1 or not people[0].id:
            return None
        return str(people[0].id)

    @staticmethod
    def _client_supports_vision(client) -> bool:
        """Use the client's declared capability instead of guessing from its name."""
        return bool(
            client is not None
            and getattr(client, "supports_vision", False) is True
            and callable(getattr(client, "chat", None))
        )

    def setup(self) -> None:
        """Subscribe to current perception and operator intent."""
        if self._person_text_model_path:
            provider = get("encoder", "clip")
            encoder = provider.create(
                model_path=self._person_text_model_path,
                device=self._person_text_device,
            )
            encoder.load_model()
            self._owned_encoders.append(encoder)
            self._person_tracker.set_clip_encoder(encoder)
        elif self._vision_service_url:
            clip_encoder = get("encoder", "clip_remote").create(
                server_url=self._vision_service_url,
            )
            clip_encoder.load_model()
            self._owned_encoders.append(clip_encoder)
            self._person_tracker.set_clip_encoder(clip_encoder)

        if self._person_appearance_model:
            provider = get("encoder", "dino")
            encoder = provider.create(
                model_path=self._person_appearance_model,
                device=self._person_appearance_device,
                cpu_threads=self._person_appearance_cpu_threads,
            )
            encoder.load_model()
            self._owned_encoders.append(encoder)
            self._person_tracker.set_dino_encoder(encoder)
        elif self._vision_service_url:
            dino_encoder = get("encoder", "dino_remote").create(
                server_url=self._vision_service_url,
            )
            dino_encoder.load_model()
            self._owned_encoders.append(dino_encoder)
            self._person_tracker.set_dino_encoder(dino_encoder)

        if self._vision_service_url:
            self._remote_vision_client = get("vlm", "remote").create(
                server_url=self._vision_service_url,
            )
            self._remote_vision_client.load_model()
            self._refresh_vision_client()
        self.observation.subscribe(self._on_observation)
        self.servo_target.subscribe(self._on_servo_target)
        self.goal_status.subscribe(self._on_goal_status)
        self.navigation_goal_status.subscribe(self._on_navigation_goal_status)
        self.navigation_state.subscribe(self._on_navigation_state)

    def start(self) -> None:
        """Start the timeout check after every Module has completed setup."""
        self._refresh_vision_client()
        super().start()
        self._watchdog_stop.clear()
        self._watchdog_thread = threading.Thread(
            target=self._watch_perception,
            name="visual-servo-watchdog",
            daemon=True,
        )
        self._watchdog_thread.start()
        self._publish_status(force=True)

    def stop(self) -> None:
        """Cancel owned motion before stopping the Module."""
        self._watchdog_stop.set()
        watchdog = self._watchdog_thread
        if watchdog is not None and watchdog is not threading.current_thread():
            watchdog.join(timeout=0.5)
        with self._state_lock:
            self._cancel_tracking()
            for encoder in self._owned_encoders:
                shutdown = getattr(encoder, "shutdown", None)
                if callable(shutdown):
                    shutdown()
            self._owned_encoders.clear()
        super().stop()

    def _watch_perception(self) -> None:
        interval = min(0.1, max(0.01, self._lost_timeout / 2.0))
        while not self._watchdog_stop.wait(interval):
            with self._state_lock:
                if (
                    (not self._goal_published and not self._navigation_tasks)
                    or self._last_perception_time <= 0.0
                    or time.monotonic() - self._last_perception_time <= self._lost_timeout
                ):
                    continue
                self._intent_generation += 1
                self._clear_target_selection()
                self._clear_identity_verification()
                self._clear_lost_search_state()
                self._last_target_bearing_rad = None
                self._target_visible = False
                self._cancel_navigation_goal("visual_servo_perception_stale")
                self._latest_detections = []
                self._latest_detection_ts = 0.0
                self._motion_observation_ready = False
                self._observation_reason = "visual_servo_perception_stale"
                self._latest_observation = None
                self._person_reviews.clear()
                if self._mode == MODE_FOLLOW:
                    if self._person_tracker.has_identity_reference:
                        self._person_tracker.invalidate_reacquisition()
                    else:
                        self._person_tracker.reset()
                        self._person_tracker.set_description(self._target_label)
                        self._follow_select_pending = True
                        self._follow_select_method = ""
                self._last_perception_time = 0.0
                self._publish_status(force=True)

    @staticmethod
    def _observation_context(
        observation: SemanticObservation,
    ) -> tuple[int, str, int]:
        return (
            int(observation.source_generation),
            str(observation.map_id),
            int(observation.content_epoch),
        )

    def _change_observation_context(
        self,
        boundary: tuple[int, str, int],
        reason: str,
    ) -> None:
        previous = self._observation_boundary
        if previous == boundary:
            return
        if previous is not None:
            self._intent_generation += 1
            self._clear_target_selection()
            self._clear_identity_verification()
            self._clear_lost_search_state()
            self._last_target_bearing_rad = None
            self._cancel_navigation_goal(reason or "visual_observation_context_changed")
            self._target_visible = False
            self._target_last_seen = 0.0
            if self._mode == MODE_FOLLOW:
                if not self._person_tracker.reset_observation_context():
                    task = self._follow_tasks.get(self._follow_task_id)
                    if task is not None and not task["terminal"]:
                        task.update(
                            state="cancelling",
                            reason="identity_reference_unavailable",
                        )
                    self._reset_tracking_state()
                    self._finish_follow_cancel()
        self._observation_boundary = boundary
        self._latest_observation = None
        self._person_reviews.clear()
        self._latest_observation_source_ts = 0.0
        self._latest_detections = []
        self._latest_detection_ts = 0.0
        self._latest_bgr = None
        self._latest_bgr_ts = 0.0
        self._last_perception_time = 0.0
        self._motion_observation_ready = False
        self._observation_reason = reason or "visual_observation_context_changed"

    def _on_observation(self, observation: SemanticObservation) -> None:
        """Consume one image, pose, map identity, and detection snapshot atomically."""
        process_follow = False
        with self._state_lock:
            if observation.product_session_id != self._product_session_id:
                return
            sequence = int(observation.sequence)
            if sequence <= self._latest_observation_sequence:
                return
            self._latest_observation_sequence = sequence
            boundary = self._observation_context(observation)
            current = self._observation_boundary
            if current != boundary:
                self._change_observation_context(
                    boundary,
                    observation.reason or "visual_observation_context_changed",
                )
            status = str(observation.status).lower()
            # A degraded perception frame still carries a valid pose and the
            # current detections; keep following from that snapshot while
            # preserving hard failure/invalid-input stops below.
            if status not in {"positive", "negative", "degraded"}:
                self._intent_generation += 1
                self._clear_target_selection()
                self._clear_identity_verification()
                self._clear_lost_search_state()
                self._last_target_bearing_rad = None
                self._target_visible = False
                self._motion_observation_ready = False
                self._observation_reason = observation.reason or status
                self._latest_observation = None
                self._person_reviews.clear()
                self._cancel_navigation_goal(
                    observation.reason or "visual_observation_unavailable"
                )
                if self._mode == MODE_FOLLOW:
                    self._person_tracker.invalidate_reacquisition()
                self._last_perception_time = 0.0
                self._publish_status(force=True)
                return

            # Freshness is tracked via monotonic receipt time (_last_perception_time);
            # source_ts is sensor time and is only compared with prior source_ts.
            source_ts = float(observation.source_ts)
            if not math.isfinite(source_ts) or source_ts <= 0.0:
                return
            if (
                self._latest_observation_source_ts > 0.0
                and source_ts <= self._latest_observation_source_ts
            ):
                return
            self._latest_observation_source_ts = source_ts

            follow_available_before = self.can_select_follow_target()
            previous_single_id = self._single_person_id()
            self._last_perception_time = time.monotonic()
            self._observation_reason = ""
            self._latest_bgr = (
                observation.image.to_bgr().data
                if observation.image is not None and hasattr(observation.image, "to_bgr")
                else (observation.image.data if observation.image is not None else None)
            )
            self._latest_bgr_ts = source_ts if self._latest_bgr is not None else 0.0
            self._latest_detections = [
                detection
                for detection in observation.detections
                if isinstance(detection, Detection3D)
            ]
            self._latest_detection_ts = (
                source_ts if self._latest_detections else 0.0
            )
            self._latest_observation = observation
            self._person_reviews.update(
                self._latest_detections, self._latest_bgr, source_ts,
                map_valid=bool(
                    observation.robot_pose is not None
                    and observation.robot_pose.frame_id == VISUAL_SERVO_MAP_FRAME_ID
                ),
                now=time.monotonic(),
            )
            current_single_id = self._single_person_id()
            single_person_confirmed = current_single_id is not None and current_single_id == previous_single_id
            pose = observation.robot_pose
            pose_valid = bool(
                pose is not None and pose.frame_id == VISUAL_SERVO_MAP_FRAME_ID
            )
            if pose_valid:
                self._robot_pose = (pose.x, pose.y, pose.yaw)
                self._robot_ground_z = pose.z
            # Support both saved-map localization (map_id set) and live mapless odometry (map_id empty).
            self._motion_observation_ready = bool(
                pose_valid
                and all(
                    detection.position is not None
                    for detection in self._latest_detections
                )
            )
            if self._mode == MODE_FIND:
                self._tick_find()
            elif self._mode == MODE_FOLLOW:
                if self._target_id is not None:
                    process_follow = True
                elif (
                    not self._follow_select_pending
                    or single_person_confirmed
                    or self._selection_image_matches()
                ):
                    process_follow = True
            elif follow_available_before != self.can_select_follow_target():
                self._publish_status(force=True)

        if process_follow:
            self._process_follow_frame(single_person_confirmed=single_person_confirmed)

    def _on_servo_target(self, target: str) -> None:
        """Parse servo command: 'find:<desc>', 'follow:<desc>', 'stop'."""
        target = target.strip()
        mode, separator, label = target.partition(":")
        if separator and mode.strip().lower() in {"follow", "follow_id"}:
            self.start_follow(
                description=label.strip() if mode.strip().lower() == "follow" else "",
                target_id=label.strip() if mode.strip().lower() == "follow_id" else "",
            )
            return
        with self._state_lock:
            target = target.strip()
            if target.lower() == "stop":
                if self._follow_task_id and not self._follow_tasks[self._follow_task_id]["terminal"]:
                    logger.warning("Follow cancellation requires its task and Product session IDs")
                    return
                self._cancel_tracking()
                return

            if ":" in target:
                mode_str, label = target.split(":", 1)
                mode_str = mode_str.strip().lower()
                label = label.strip()
            else:
                mode_str = "find"
                label = target

            if self._follow_task_id and not self._follow_tasks[self._follow_task_id]["terminal"]:
                logger.warning("Cancel the active Follow before starting another visual task")
                return
            self._follow_task_id = ""

            if mode_str != MODE_FIND:
                logger.warning("VisualServo: unknown mode '%s'", mode_str)
                return

            if (
                self._mode == mode_str
                and self._target_label == label
                and self._target_id is None
            ):
                return
            self._intent_generation += 1
            if self._goal_published or self._navigation_tasks:
                self._cancel_navigation_goal("visual_servo_target_changed")
            self._reset_tracking_state()
            if not self._navigation_tasks:
                self._navigation_state = "idle"
                self._navigation_reason = ""

            if mode_str == MODE_FIND:
                self._mode = MODE_FIND
                self._target_label = label
                logger.info("VisualServo: find mode - target='%s'", label)
            self._publish_status(force=True)

    @skill(
        description=(
            "Start following one visually described person or an existing tracker identity. "
            "Provide description or target_id. accepted=true is only admission, not successful following. "
            "Unbound references such as me or him require a visual description or a selected target_id. "
            "Retain follow_task_id and product_session_id from the receipt and query get_follow_task; "
            "use cancel_follow_task with the same pair to stop this task."
        ),
        parameters={
            "description": "Visual appearance of the person, such as clothing or carried items; empty if using target_id.",
            "target_id": "Identity from current person tracking; empty when selecting by description.",
            "request_id": "Optional caller request ID; replay matching requires both request_id and client_id.",
            "client_id": "Caller identity paired with request_id; reusing the pair with another target is rejected.",
            "require_confirmation": "Hold navigation until the operator confirms a person in the Web selection card.",
        },
        output_schema=_FOLLOW_RECEIPT_SCHEMA,
        read_only=False,
    )
    def start_follow(
        self, description: str = "", target_id: str = "",
        request_id: str = "", client_id: str = "",
        require_confirmation: bool = False,
    ) -> dict:
        """Start one Follow execution; retain the returned task and session IDs."""
        with self._state_lock:
            description, target_id = description.strip(), target_id.strip()
            request_id = str(request_id or "")
            client_id = str(client_id or "")
            if request_id and client_id:
                task = self._follow_tasks.find_request(request_id, client_id)
                if task is not None:
                    if (task["target"], task["target_id"], task.get("require_confirmation", False)) != (
                        description, target_id, require_confirmation,
                    ):
                        return self._follow_receipt(False, request_id, "request_id_conflict")
                    return self._follow_receipt(True, request_id, "replayed", task)
            if not description and not target_id:
                return self._follow_receipt(False, request_id, "follow_target_required")
            reference = description.casefold().strip(" \t\r\n.,!?;:，。！？；：")
            if not require_confirmation and not target_id and reference in self._UNBOUND_PERSON_REFERENCES:
                return self._follow_receipt(False, request_id, "follow_target_ambiguous")
            if self._goals is not None and not self._goals.visual_tasks_ready:
                return self._follow_receipt(False, request_id, "recovering_visual_tasks")
            current = self._follow_tasks.get(self._follow_task_id)
            if current is not None and not current["terminal"]:
                return self._follow_receipt(False, request_id, "follow_busy", current)
            if self._navigation_tasks or self._mode != MODE_IDLE:
                return self._follow_receipt(False, request_id, "visual_servo_busy")

            self._intent_generation += 1
            self._reset_tracking_state()
            self._goal_requests.clear()
            self._navigation_task_id = None
            self._navigation_state, self._navigation_reason = "idle", ""
            self._follow_task_id = uuid.uuid4().hex
            task = self._follow_tasks.create(
                follow_task_id=self._follow_task_id,
                product_session_id=self._product_session_id,
                request_id=request_id or uuid.uuid4().hex,
                client_id=client_id,
                target=description,
                target_id=target_id,
            )
            task.update(require_confirmation=require_confirmation, confirmation_required=require_confirmation)
            self._mode = MODE_FOLLOW
            self._target_label, self._target_id = description, target_id or None
            self._person_tracker.set_description(description)
            self._follow_select_pending = True
            self._publish_status(force=True)
            receipt = self._follow_receipt(True, task["request_id"], "accepted", task)
        if target_id:
            self._process_follow_frame()
        return receipt

    def _follow_receipt(
        self, accepted: bool, request_id: str, reason: str, task: dict | None = None,
    ) -> dict:
        result = {
            "accepted": accepted, "request_id": request_id, "reason": reason,
            "product_session_id": self._product_session_id,
            "execution_confirmed": False,
        }
        if task is not None:
            result.update(
                follow_task_id=task["follow_task_id"],
                state=task["state"], terminal=task["terminal"],
                confirmation_required=task.get("confirmation_required", False),
            )
        return result

    def get_follow_selection(self, follow_task_id: str, product_session_id: str, refresh: bool = False) -> dict:
        """Return boxes and pixels from one observation, retained until explicit refresh."""
        with self._state_lock:
            task = self.get_follow_task(follow_task_id, product_session_id)
            if not task.get("found") or task.get("terminal") or not task.get("confirmation_required"):
                return {key: task[key] for key in (
                    "found", "reason", "state", "terminal", "confirmation_required", "confirmed_target_id",
                ) if key in task}
            if (not self._selection_image_matches() or self._last_perception_time <= 0
                    or time.monotonic() - self._last_perception_time > self._lost_timeout):
                return {"found": True, "confirmation_required": True, "reason": "waiting_selection_image"}
            if refresh or (self._follow_selection is not None
                           and self._follow_selection["generation"] != self._intent_generation):
                if self._follow_selection_future is not None:
                    self._follow_selection_future.cancel()
                    self._follow_selection_future = None
                self._follow_selection = None
            if self._follow_selection is None:
                import cv2

                height, width = self._latest_bgr.shape[:2]
                candidates = []
                for obj in self._scene_objects_from_detections(self._latest_detections):
                    if obj["label"].lower() not in self._PERSON_LABELS or not obj["id"] or len(obj["bbox"]) != 4:
                        continue
                    x1, y1, x2, y2 = obj["bbox"]
                    if not all(math.isfinite(value) for value in (x1, y1, x2, y2)):
                        continue
                    box = [max(0, min(width, x1)), max(0, min(height, y1)),
                           max(0, min(width, x2)), max(0, min(height, y2))]
                    if box[2] <= box[0] or box[3] <= box[1]:
                        continue
                    candidate = {"target_id": str(obj["id"]), "bbox": box,
                                 "geometry": candidate_geometry(self._latest_observation, box, obj["position"])}
                    cached = self._person_reviews.verdict(candidate["target_id"])
                    if cached is not None:
                        candidate.update(cached)
                    candidates.append(candidate)
                if not candidates:
                    return {"found": True, "confirmation_required": True, "reason": "target_not_visible"}
                ok, encoded = cv2.imencode(".jpg", self._latest_bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if not ok:
                    return {"found": True, "confirmation_required": True, "reason": "selection_image_unavailable"}
                person = self._person_tracker.status() or {}
                self._follow_selection_evidence = self._person_reviews.capture()
                unreviewed = [candidate for candidate in candidates if candidate.get("kind") != "non_person"]
                self._follow_selection = {
                    "generation": self._intent_generation,
                    "observation_sequence": self._latest_observation_sequence,
                    "source_ts": self._latest_bgr_ts, "width": width, "height": height,
                    "image": "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii"),
                    "candidates": candidates, "suggested_target_id": str(person.get("id") or ""),
                    "review_state": "unavailable" if unreviewed else "ready",
                }
                loop = getattr(self._llm_module, "_loop", None)
                if unreviewed and self._vision_client is not None and loop is not None and loop.is_running():
                    self._follow_selection["review_state"] = "reviewing"
                    self._follow_selection_future = asyncio.run_coroutine_threadsafe(
                        asyncio.wait_for(review_person_candidates(
                            self._follow_selection["image"], unreviewed, self._vlm_chat,
                        ), timeout=self._llm_module._timeout_sec), loop,
                    )
            future = self._follow_selection_future
            if future is not None and future.done():
                self._follow_selection_future = None
                try:
                    reviewed = future.result()
                    for candidate in self._follow_selection["candidates"]:
                        if candidate["target_id"] in reviewed:
                            candidate.update(reviewed[candidate["target_id"]], review_source="model")
                    self._person_reviews.remember(reviewed, self._follow_selection_evidence, now=time.monotonic())
                    self._follow_selection["review_state"] = "ready"
                except Exception as exc:
                    logger.warning("Follow candidate review failed: %s", exc)
                    self._follow_selection["review_state"] = "unavailable"
            return {"found": True, "confirmation_required": True, **self._follow_selection}

    def confirm_follow_target(
        self, follow_task_id: str, product_session_id: str, target_id: str,
        observation_sequence: int, request_id: str = "",
    ) -> dict:
        """Accept an operator's selection; this is intentionally not an Agent skill."""
        with self._state_lock:
            task = self.get_follow_task(follow_task_id, product_session_id)
            reason = ""
            preview = self._follow_selection
            if not task.get("found"):
                reason = task.get("reason", "follow_task_not_found")
            elif task["state"] != "running" or task["terminal"] or follow_task_id != self._follow_task_id:
                reason = "follow_task_not_active"
            elif not task.get("confirmation_required"):
                same = task.get("confirmed_target_id") == target_id
                return self._follow_receipt(same, request_id, "already_confirmed" if same else "target_already_confirmed",
                                            self._follow_tasks[follow_task_id])
            elif (preview is None or preview["observation_sequence"] != observation_sequence
                  or preview["generation"] != self._intent_generation):
                reason = "selection_stale"
            elif target_id not in {item["target_id"] for item in preview["candidates"]}:
                reason = "selection_target_invalid"
            elif (preview["review_state"] != "ready" or not any(
                item["target_id"] == target_id and item.get("kind") == "person" for item in preview["candidates"]
            )):
                reason = "person_not_verified"
            elif (self._last_perception_time <= 0
                  or time.monotonic() - self._last_perception_time > self._lost_timeout
                  or not self._selection_image_matches()):
                reason = "waiting_selection_image"
            elif not any(str(obj.id) == target_id and (obj.label or "").lower() in self._PERSON_LABELS
                         for obj in self._person_reviews.filter(self._latest_detections)):
                reason = "target_not_visible"
            if reason:
                return self._follow_receipt(False, request_id, reason)
            # Discard any in-flight model choice before binding the operator's person.
            self._intent_generation += 1
            self._clear_target_selection()
            self._clear_identity_verification()
            self._person_tracker.reset()
            self._person_tracker.set_description(self._target_label)
            self._target_id = target_id
            self._follow_select_pending = True
            self._follow_select_method = ""
            self._follow_tasks[follow_task_id].update(confirmation_required=False, confirmed_target_id=target_id)
            self._follow_selection = None
            self._follow_selection_evidence = {}
        self._process_follow_frame()
        return self._follow_receipt(True, request_id, "target_confirmed", self._follow_tasks[follow_task_id])

    @skill(
        description=(
            "Query one Follow execution using the exact follow_task_id and product_session_id from start_follow. "
            "When found=true, inspect phase for tracking progress and terminal/result/reason for completion. "
            "found=false is unknown, not success. Only the last 64 Host executions are retained; no restart recovery."
        ),
        parameters={
            "follow_task_id": "Follow task ID returned by start_follow, not a tracker ID or native child task ID.",
            "product_session_id": "Product session ID returned by the same start_follow call.",
        },
        output_schema=_FOLLOW_TASK_SCHEMA,
        read_only=True,
    )
    def get_follow_task(self, follow_task_id: str, product_session_id: str) -> dict:
        """Query a Follow in this Host's last 64 executions; no restart recovery."""
        with self._state_lock:
            if product_session_id != self._product_session_id:
                return {"found": False, "reason": "product_session_mismatch"}
            task = self._follow_tasks.get(follow_task_id)
            if task is None:
                return {"found": False, "reason": "follow_task_not_found"}
            current = follow_task_id == self._follow_task_id and not task["terminal"]
            view = self._follow_tasks.snapshot(
                follow_task_id,
                current=current,
                details=self._status() if current else None,
                phase=self._runtime_state() if current else "",
                reason=(
                    self._navigation_reason
                    or self._tracking_reason(self._person_tracker.status())
                ) if current else "",
            )
            if view is None:
                return {"found": False, "reason": "follow_task_not_found"}
            return view

    @skill(
        description=(
            "Request cancellation of exactly the referenced Follow execution. "
            "accepted=true acknowledges the request; it does not prove motion has stopped. "
            "Query get_follow_task with the same IDs until terminal=true, after owned native children terminate."
        ),
        parameters={
            "follow_task_id": "Exact Follow task ID returned by start_follow.",
            "product_session_id": "Product session ID returned with that Follow task.",
            "reason": "Human-readable reason recorded with the cancellation.",
            "request_id": "Optional request ID for the cancellation receipt.",
            "client_id": "Optional caller identity; cancellation is scoped by the task/session pair.",
        },
        output_schema=_FOLLOW_RECEIPT_SCHEMA,
        read_only=False,
    )
    def cancel_follow_task(
        self, follow_task_id: str, product_session_id: str,
        reason: str = "operator_cancel", request_id: str = "", client_id: str = "",
    ) -> dict:
        """Cancel only the referenced Follow and wait for its native child terminals."""
        with self._state_lock:
            request_id = request_id or uuid.uuid4().hex
            if product_session_id != self._product_session_id:
                return self._follow_receipt(False, request_id, "product_session_mismatch")
            task = self._follow_tasks.get(follow_task_id)
            if task is None:
                return self._follow_receipt(False, request_id, "follow_task_not_found")
            if task["terminal"]:
                return self._follow_receipt(True, request_id, "already_terminal", task)
            if task["state"] == "cancelling":
                if self._navigation_state == "unknown" or any(
                    child.get("cancel_state") == "unknown" and not child.get("terminal")
                    for child in task["children"].values()
                ):
                    self._cancel_navigation_goal(reason)
                return self._follow_receipt(True, request_id, "cancel_requested", task)
            task["state"], task["reason"] = "cancelling", reason
            self._cancel_tracking()
            self._finish_follow_cancel()
            self._publish_status(force=True)
            return self._follow_receipt(True, request_id, "cancel_requested", task)

    def _finish_follow_cancel(self) -> None:
        task = self._follow_tasks.get(self._follow_task_id)
        if task is None or task["state"] != "cancelling" or self._navigation_tasks:
            return
        self._follow_tasks.finish_cancel(self._follow_task_id, self._status())

    @staticmethod
    def _is_estop_reason(reason: Any) -> bool:
        text = str(reason or "").strip().lower()
        return text in {"estop", "estop_active", "estop_latched", "safety_stop"} or text.startswith("estop_")

    @classmethod
    def _is_estop_state(cls, state: Any) -> bool:
        if state is None:
            return False
        authority = str(getattr(state, "authority", "") or "").strip().lower()
        hold_reason = getattr(state, "hold_reason", "")
        return authority == "estop" or cls._is_estop_reason(hold_reason)

    def _on_navigation_state(self, state: NavigationState) -> None:
        estop_active = self._is_estop_state(state)
        with self._state_lock:
            self._estop_active = estop_active
            if estop_active:
                self.cancel_for_estop("estop")

    def cancel_for_estop(self, reason: str = "estop") -> dict:
        """Cancel active follow or find tracking so E-stop release never resumes motion."""
        with self._state_lock:
            task = self._follow_tasks.get(self._follow_task_id)
            active_task = task is not None and not task["terminal"]
            if (
                not active_task
                and self._mode == MODE_IDLE
                and not self._navigation_tasks
                and not self._goal_published
            ):
                return {
                    "cancelled": False,
                    "reason": "idle",
                    "follow_task_id": self._follow_task_id or None,
                }
            if active_task:
                task["state"] = "cancelling"
                task["reason"] = reason
            self._cancel_tracking(reason=reason, publish_status=True)
            return {
                "cancelled": True,
                "reason": reason,
                "follow_task_id": self._follow_task_id or None,
            }

    def _on_goal_status(self, status: dict) -> None:
        """Consume admission ACKs; native lifecycle comes through the typed input."""
        if not isinstance(status, dict) or status.get("source") == "native_goal_status":
            return
        action = status.get("action")
        if action not in {"visual_servo", "visual_servo_stop"}:
            return
        task_id = str(status.get("task_id") or "")
        with self._state_lock:
            if task_id not in self._navigation_tasks:
                return
            reason = str(status.get("reason") or status.get("message") or "")
            task = self._follow_tasks.get(self._follow_task_id)
            child = task["children"].get(task_id) if task else None
            if action == "visual_servo_stop":
                if child is not None:
                    child.update(
                        cancel_state="requested" if status.get("accepted") else "unknown",
                        cancel_reason=reason,
                    )
                if task_id == self._navigation_task_id:
                    self._navigation_state = "cancel_requested" if status.get("accepted") else "unknown"
                    self._navigation_reason = reason
                self._publish_status(force=True)
                return
            if status.get("request_id") != self._goal_requests.get(task_id):
                return
            if child is not None and child.get("native_status"):
                # A late ACK must not roll native progress back to 'accepted'.
                return
            accepted = status.get("accepted") is True
            unconfirmed = status.get("admission_unconfirmed") is True or status.get("state") == "unknown"
            state = str(status.get("state") or ("accepted" if accepted else "rejected")).lower()
            if child is not None:
                child.update(state=state, reason=reason, accepted=accepted, terminal=not accepted and not unconfirmed)
            if not accepted and not unconfirmed:
                self._navigation_tasks.discard(task_id)
                self._goal_requests.pop(task_id, None)
                if task is not None:
                    self._follow_tasks.trim_child_history(task)
            if task_id == self._navigation_task_id:
                self._navigation_state, self._navigation_reason = state, reason
                if not accepted:
                    self._goal_published = False
                    self._clear_goal_request(keep_rate_limit=True)
            if not accepted and self._is_estop_reason(reason):
                self.cancel_for_estop(reason or "estop")
                return
            if accepted and self._mode == MODE_IDLE:
                self.goal_cancel.publish(VisualGoalCancel(
                    task_ids=(task_id,), reason="visual_servo_stop",
                    product_session_id=self._product_session_id,
                ))
            self._finish_follow_cancel()
            self._publish_status(force=True)

    def _on_navigation_goal_status(self, status: NavigationGoalStatus) -> None:
        """Apply the ledger-ordered native event only to a currently owned child."""
        with self._state_lock:
            task_id = status.task_id
            if task_id not in self._navigation_tasks:
                return
            state = str(status.to_dict()["state_name"]).lower()
            task = self._follow_tasks.get(self._follow_task_id)
            if task is not None and task_id in task["children"]:
                task["children"][task_id].update(
                    state=state, reason=status.reason, terminal=status.terminal,
                    native_status={
                        "state": state, "reason": status.reason,
                        "terminal": status.terminal, "ts": status.ts,
                        "request_id": status.request_id,
                    },
                )
            if task_id == self._navigation_task_id:
                self._navigation_state, self._navigation_reason = state, status.reason
                if status.terminal:
                    self._navigation_task_id = None
                    self._goal_published = False
                    self._clear_goal_request(keep_rate_limit=state == "failed")
            if status.terminal:
                self._navigation_tasks.discard(task_id)
                self._goal_requests.pop(task_id, None)
                if task is not None:
                    self._follow_tasks.trim_child_history(task)
            if status.terminal and self._is_estop_reason(status.reason):
                self.cancel_for_estop(status.reason or "estop")
                return
            self._finish_follow_cancel()
            self._publish_status(force=True)

    def _selection_image_matches(self) -> bool:
        return (
            self._latest_bgr is not None
            and self._latest_bgr_ts > 0.0
            and self._latest_detection_ts > 0.0
            and self._latest_bgr_ts == self._latest_detection_ts
        )

    def _tick_find(self) -> None:
        """Tick find."""
        target = self._find_target_detection()
        if target is None:
            self._target_visible = False
            if (
                (self._goal_published or self._navigation_tasks)
                and self._target_last_seen > 0.0
                and time.monotonic() - self._target_last_seen > self._lost_timeout
            ):
                self._cancel_navigation_goal("visual_servo_target_lost")
            self._publish_status()
            return

        self._target_visible = True
        self._target_last_seen = time.monotonic()

        target_position = (
            float(target.position.x),
            float(target.position.y),
            float(target.position.z),
        )
        distance = math.hypot(
            target_position[0] - self._robot_pose[0],
            target_position[1] - self._robot_pose[1],
        )
        if distance <= self._target_distance:
            logger.info("VisualServo: arrived at target '%s'", self._target_label)
            self._cancel_tracking()
            return

        if self._motion_observation_ready:
            self._publish_goal_from_3d(
                self._standoff_position(
                    target_position,
                    self._target_distance,
                )
            )

        self._publish_status()

    def _find_target_detection(self) -> Detection3D | None:
        target_lower = self._target_label.lower()
        matches = [
            detection
            for detection in self._latest_detections
            if detection.label
            and (
                target_lower in detection.label.lower()
                or detection.label.lower() in target_lower
            )
        ]
        return max(matches, key=lambda detection: detection.confidence, default=None)

    def _standoff_position(
        self,
        target: tuple[float, float, float],
        distance: float,
    ) -> np.ndarray:
        robot_x, robot_y, _ = self._robot_pose
        dx = target[0] - robot_x
        dy = target[1] - robot_y
        target_distance = math.hypot(dx, dy)
        if target_distance <= distance or target_distance < 1e-6:
            return np.array([robot_x, robot_y, self._robot_ground_z])
        travel = target_distance - distance
        return np.array(
            [
                robot_x + dx / target_distance * travel,
                robot_y + dy / target_distance * travel,
                self._robot_ground_z,
            ]
        )

    def _process_follow_frame(self, *, single_person_confirmed: bool = False) -> None:
        """Prepare appearance outside state locks, then commit only the current frame."""
        with self._state_lock:
            if self._mode != MODE_FOLLOW:
                return
            task = self._follow_tasks.get(self._follow_task_id)
            if task is not None and task.get("confirmation_required"):
                # The operator card owns selection; do not run a second VLM chooser.
                self._publish_status()
                return
            if self._follow_select_running:
                self._target_visible = False
                self._publish_status()
                return
            generation = self._intent_generation
            sequence = self._latest_observation_sequence
            tracker = self._person_tracker
            scene_objects = self._scene_objects_from_detections(self._person_reviews.filter(self._latest_detections))
            frame = self._latest_bgr if self._selection_image_matches() else None
            description = self._target_label if self._follow_select_pending and self._target_id is None else None
        prepared = tracker.prepare_observation(scene_objects, frame, description=description)
        with self._state_lock:
            if (
                generation != self._intent_generation
                or sequence != self._latest_observation_sequence
                or self._mode != MODE_FOLLOW
            ):
                return
            if self._last_perception_time > 0 and time.monotonic() - self._last_perception_time > self._lost_timeout:
                return
            self._tick_follow(scene_objects=prepared, single_person_confirmed=single_person_confirmed)

    def _tick_follow(
        self, *, single_person_confirmed: bool = False, scene_objects: list[dict] | None = None,
    ) -> None:
        """Tick follow."""
        if scene_objects is None:
            scene_objects = self._scene_objects_from_detections(self._person_reviews.filter(self._latest_detections))
        matched_bgr = self._latest_bgr if self._selection_image_matches() else None
        selected_from_current_frame = False

        if self._target_id is not None and not self._person_tracker.target_selected:
            detections_are_fresh = (
                self._last_perception_time > 0.0
                and time.monotonic() - self._last_perception_time <= self._lost_timeout
            )
            matching_id_objects = (
                [obj for obj in scene_objects if obj.get("id") == self._target_id]
                if detections_are_fresh
                else []
            )
            exact_objects = [
                obj
                for obj in matching_id_objects
                if obj.get("label", "").lower() in self._PERSON_LABELS
            ]
            if not exact_objects:
                if matching_id_objects:
                    self._cancel_tracking(reason="target_id_not_person")
                    self._observation_reason = "target_id_not_person"
                    self._publish_status(force=True)
                    return
                visible_people = [
                    obj for obj in scene_objects
                    if obj.get("label", "").lower() in ("person", "people", "human", "pedestrian")
                ]
                if detections_are_fresh and visible_people and all(
                    not str(obj.get("id") or "").strip() for obj in visible_people
                ):
                    self._cancel_tracking(reason="target_id_unavailable")
                    self._observation_reason = "target_id_unavailable"
                    self._publish_status(force=True)
                    return
                self._target_visible = False
                self._publish_status()
                return
            crop = None
            if matched_bgr is not None:
                crop = PersonTracker._crop_person(matched_bgr, exact_objects[0])
            if self._person_tracker.has_dino_encoder and crop is None:
                self._target_visible = False
                self._publish_status()
                return
            self._person_tracker.lock_target(exact_objects[0], crop)
            self._follow_select_pending = False
            self._follow_select_method = "id"
            selected_from_current_frame = True

        elif self._follow_select_method and self._person_tracker.is_lost():
            if not self._lost_search_active:
                self._cancel_navigation_goal("visual_servo_target_lost")
            if not self._person_tracker.has_identity_reference:
                self._clear_lost_search_state()
                self._last_target_bearing_rad = None
                self._person_tracker.reset()
                self._person_tracker.set_description(self._target_label)
                self._follow_select_pending = True
                self._follow_select_method = ""

        # Legacy selectors must choose again after their Re-ID window. A DINO
        # identity reference stays locked so later frames can recover the same
        # person instead of treating a visible bystander as a new selection.
        if self._target_id is None and (
            self._follow_select_method
            and not self._follow_select_pending
            and not self._follow_select_running
            and not self._person_tracker.has_identity_reference
            and self._person_tracker.needs_vlm_reselect()
        ):
            logger.info("VisualServo: follow target lost - re-selecting '%s'", self._target_label)
            self._cancel_navigation_goal("visual_servo_target_lost")
            self._person_tracker.reset()
            self._person_tracker.set_description(self._target_label)
            self._follow_select_pending = True
            self._follow_select_method = ""

        # Lock onto the described person before plain tracking (once per follow).
        if (
            self._target_id is None
            and self._follow_select_pending
            and not self._follow_select_running
        ):
            can_lock_single_without_image = (
                single_person_confirmed
                and self._is_generic_person_target()
                and self._vision_client is None
                and not self._person_tracker.has_image_selector
                and not self._person_tracker.has_dino_encoder
            )
            if matched_bgr is None and not can_lock_single_without_image:
                self._target_visible = False
                self._publish_status()
                return
            if single_person_confirmed:
                self._try_select_follow_target(
                    scene_objects,
                    single_person_confirmed=True,
                )
            else:
                self._try_select_follow_target(scene_objects)
            selected_from_current_frame = (
                not self._follow_select_pending
                and self._person_tracker.target_selected
            )

        if (
            self._follow_select_pending
            or self._follow_select_running
            or not self._person_tracker.target_selected
        ):
            self._target_visible = False
            self._publish_status()
            return

        self._person_tracker.set_provisional_min_similarity(
            self._provisional_min_similarity if self._vision_client is not None else None
        )
        # Track (BGR frame for CLIP/OSNet Re-ID) and emit follow waypoint.
        self._target_visible = selected_from_current_frame or self._person_tracker.update(
            scene_objects,
            matched_bgr,
        )
        if self._person_tracker.consume_provisional_revocation():
            self._cancel_navigation_goal("visual_servo_identity_revoked")
        if not self._target_visible:
            candidate = self._person_tracker.identity_candidate()
            if (
                candidate is not None
                and self._vision_client is not None
            ):
                self._start_identity_verification(candidate)
            person = self._person_tracker.status()
            last_seen = float((person or {}).get("last_seen") or 0.0)
            missing_for_s = time.time() - last_seen if last_seen > 0.0 else math.inf
            if missing_for_s >= self._MISSING_DETECTION_GRACE_S:
                if not self._lost_search_active and (self._goal_published or self._navigation_tasks):
                    if self._navigation_state != "cancel_requested":
                        self._cancel_navigation_goal("visual_servo_target_lost")
                else:
                    self._maybe_tick_lost_search(
                        time.monotonic(),
                        candidate_pending=(candidate is not None),
                    )
            self._publish_status()
            return

        # A provisionally followed return still owes the VLM its identity check.
        candidate = self._person_tracker.identity_candidate()
        if candidate is not None and self._vision_client is not None:
            self._start_identity_verification(candidate)

        tracked = self._person_tracker.status()
        current_track_id = str((tracked or {}).get("id") or "")
        if self._target_id is not None and current_track_id:
            self._target_id = current_track_id

        person_position = self._person_tracker.get_person_position()
        self._record_visible_target_motion(person_position, tracked)

        waypoint = self._person_tracker.get_follow_waypoint(list(self._robot_pose))
        if waypoint is not None and self._motion_observation_ready:
            person_yaw = None
            if person_position is not None:
                person_yaw = math.atan2(
                    person_position[1] - self._robot_pose[1],
                    person_position[0] - self._robot_pose[0],
                )
            # Person following always goes through the native planning stack.
            self._publish_goal_from_3d(
                np.array(
                    [
                        float(waypoint["x"]),
                        float(waypoint["y"]),
                        self._robot_ground_z,
                    ]
                ),
                yaw=person_yaw,
            )

        self._publish_status()

    def _scene_objects_from_detections(
        self,
        detections: list[Detection3D],
    ) -> list[dict]:
        """Convert current map-frame detections for person tracking."""
        scene_objects = []
        for obj in detections:
            scene_objects.append(
                {
                    "id": obj.id,
                    "label": obj.label or "",
                    "position": [
                        float(getattr(obj.position, "x", 0)),
                        float(getattr(obj.position, "y", 0)),
                        float(getattr(obj.position, "z", 0)),
                    ]
                    if obj.position
                    else [0, 0, 0],
                    "bbox": list(obj.bbox_2d),
                    "confidence": float(getattr(obj, "confidence", 0.5)),
                    "dino_feature": getattr(obj, "dino_feature", None),
                    "ts": float(self._latest_observation_source_ts or obj.ts),
                }
            )
        return scene_objects

    _PERSON_LABELS = ("person", "people", "human", "pedestrian")

    def _is_generic_person_target(self) -> bool:
        return " ".join(self._target_label.lower().split()) in {
            *self._PERSON_LABELS, "the visible person", "visible person",
            "人", "行人", "这个人", "当前可见的人",
        }

    def _try_select_follow_target(
        self,
        scene_objects: list[dict],
        *,
        single_person_confirmed: bool = False,
    ) -> None:
        """Try select follow target."""
        persons = [o for o in scene_objects if o.get("label", "").lower() in self._PERSON_LABELS]
        if not persons:
            return
        matched_bgr = self._latest_bgr if self._selection_image_matches() else None

        if (
            len(persons) == 1
            and single_person_confirmed
            and self._is_generic_person_target()
            and self._vision_client is None
            and self._follow_reference_crop is None
        ):
            crop = None
            if matched_bgr is not None:
                crop = PersonTracker._crop_person(matched_bgr, persons[0])
            self._person_tracker.lock_target(persons[0], crop)
            if crop is not None:
                self._follow_reference_crop = crop.copy()
            self._follow_select_pending = False
            self._follow_select_method = "single"
            logger.info("VisualServo: locked the only visible person")
            return

        if matched_bgr is None:
            return

        crops, valid = [], []
        for p in persons:
            crop = PersonTracker._crop_person(matched_bgr, p)
            if crop is not None and crop.size > 0:
                crops.append(crop)
                valid.append(p)
        if not crops:
            return

        desc = self._target_label

        idx = -1
        if self._follow_reference_crop is None:
            if all("_description_score" in obj for obj in valid):
                idx = self._person_tracker.select_by_clip(
                    desc, crops, valid, scores=[obj["_description_score"] for obj in valid],
                )
            else:
                idx = self._person_tracker.select_by_clip(desc, crops, valid)
        if idx >= 0:
            self._follow_reference_crop = crops[idx].copy()
            self._follow_select_pending = False
            self._follow_select_method = "clip"
            logger.info("VisualServo: locked follow target via CLIP (#%d)", idx + 1)
            return

        if self._vision_client is not None:
            self._follow_select_running = True
            generation = self._intent_generation
            threading.Thread(
                target=self._run_vlm_select_sync,
                args=(desc, crops, valid, generation),
                name="vs_vlm_select",
                daemon=True,
            ).start()
            return

        if len(persons) == 1 and self._follow_reference_crop is None:
            return

        # A descriptive target without an image-capable selector is not a safe
        # instruction to follow an arbitrary nearby person.
        self._follow_select_pending = False
        self._follow_select_method = "unavailable"
        logger.warning(
            "VisualServo: target selection unavailable for '%s'",
            desc,
        )

    def _run_vlm_select_sync(
        self,
        desc: str,
        crops: list,
        persons: list,
        generation: int,
    ) -> None:
        """Background thread: run async VLM person selection (look at crops)."""
        try:
            loop = getattr(self._llm_module, "_loop", None)
            if loop is None:
                raise RuntimeError("LLMModule is not running")
            reference_crop = (
                self._follow_reference_crop.copy()
                if self._follow_reference_crop is not None
                else None
            )

            async def select_and_verify() -> tuple[int, str | None]:
                idx = await self._person_tracker.choose_target_with_vlm(
                    desc,
                    crops,
                    self._vlm_chat,
                    reference_crop_bgr=reference_crop,
                )
                if idx < 0:
                    return idx, None
                verdict, _ = await verify_candidate(
                    desc,
                    crops[idx],
                    idx,
                    self._vlm_chat,
                    reference_crop_bgr=reference_crop,
                )
                return idx, verdict

            # The shared API client's connections belong to the LLMModule loop.
            future = asyncio.run_coroutine_threadsafe(
                asyncio.wait_for(
                    select_and_verify(),
                    timeout=self._llm_module._timeout_sec,
                ),
                loop,
            )
            with self._state_lock:
                if generation != self._intent_generation:
                    future.cancel()
                else:
                    self._follow_select_future = future
            idx, verdict = future.result()
            selected = None
            if idx >= 0 and verdict == "MATCH":
                crop = crops[idx]
                local = dict(persons[idx], bbox=[0, 0, crop.shape[1], crop.shape[0]])
                features = self._person_tracker.prepare_observation(
                    [local], crop, description=desc,
                )[0]["_appearance"]
                selected = dict(persons[idx], _appearance=features)
            with self._state_lock:
                if (
                    generation != self._intent_generation
                    or self._mode != MODE_FOLLOW
                    or self._target_label != desc
                ):
                    return
                if selected is not None:
                    self._person_tracker.lock_target(selected, crops[idx])
                    if self._follow_reference_crop is None:
                        self._follow_reference_crop = crops[idx].copy()
                    self._follow_select_method = "vlm"
                else:
                    self._follow_select_method = "unavailable"
            logger.info(
                "VisualServo: VLM follow selection -> idx=%d verdict=%s",
                idx,
                verdict,
            )
        except Exception:
            with self._state_lock:
                if generation != self._intent_generation:
                    return
                self._follow_select_method = "unavailable"
            logger.exception("VisualServo: VLM follow selection failed")
        finally:
            with self._state_lock:
                if generation == self._intent_generation:
                    self._follow_select_future = None
                    self._follow_select_running = False
                    self._follow_select_pending = False

    def _clear_target_selection(self) -> None:
        future = self._follow_select_future
        self._follow_select_future = None
        self._follow_select_running = False
        if future is not None and not future.done():
            future.cancel()

    def _clear_identity_verification(self) -> None:
        future = self._follow_verify_future
        self._follow_verify_future = None
        self._follow_verify_key = None
        self._follow_verify_running = False
        if future is not None and not future.done():
            future.cancel()

    def _start_identity_verification(self, candidate: dict) -> None:
        obj = candidate.get("object")
        crop = candidate.get("crop")
        reference = candidate.get("reference_crop")
        if not isinstance(obj, dict) or crop is None or reference is None:
            return
        candidate_id = str(obj.get("id") or "")
        if not candidate_id:
            return
        source_ts_value = obj.get("ts")
        source_ts = None if source_ts_value is None else float(source_ts_value)
        request_key = (self._intent_generation, candidate_id, source_ts)
        if self._follow_verify_key == request_key:
            return
        self._clear_identity_verification()
        reference_crops = [
            item.copy() for item in candidate.get("reference_crops", ())
        ]
        candidate_crops = [item.copy() for item in candidate.get("crops", ())]
        if not candidate_crops:
            candidate_crops = [crop.copy()]
        self._follow_verify_running = True
        self._follow_verify_key = request_key
        threading.Thread(
            target=self._run_identity_verification_sync,
            args=(
                self._target_label,
                candidate_id,
                source_ts,
                crop.copy(),
                reference.copy(),
                reference_crops,
                candidate_crops,
                request_key,
            ),
            name="vs_identity_verify",
            daemon=True,
        ).start()

    def _run_identity_verification_sync(
        self,
        desc: str,
        candidate_id: str,
        source_ts: float | None,
        crop: np.ndarray,
        reference: np.ndarray,
        reference_crops: list[np.ndarray],
        candidate_crops: list[np.ndarray],
        request_key: tuple[int, str, float | None],
    ) -> None:
        """Verify a DINO reacquisition without committing its pose."""
        generation = request_key[0]
        try:
            loop = getattr(self._llm_module, "_loop", None)
            if loop is None:
                raise RuntimeError("LLMModule is not running")
            future = asyncio.run_coroutine_threadsafe(
                asyncio.wait_for(
                    verify_candidate(
                        desc,
                        crop,
                        candidate_id,
                        self._vlm_chat,
                        reference_crop_bgr=reference,
                        reference_crops_bgr=reference_crops,
                        candidate_crops_bgr=candidate_crops,
                    ),
                    timeout=self._llm_module._timeout_sec,
                ),
                loop,
            )
            with self._state_lock:
                if self._follow_verify_key != request_key:
                    future.cancel()
                else:
                    self._follow_verify_future = future
            verdict, _ = future.result()
            with self._state_lock:
                if (
                    self._follow_verify_key != request_key
                    or generation != self._intent_generation
                    or self._mode != MODE_FOLLOW
                    or self._target_label != desc
                ):
                    return
                self._person_tracker.resolve_identity(candidate_id, source_ts, verdict)
                if self._person_tracker.consume_provisional_revocation():
                    self._cancel_navigation_goal("visual_servo_identity_revoked")
        except Exception:
            with self._state_lock:
                if self._follow_verify_key != request_key:
                    return
            logger.exception("VisualServo: identity verification failed")
            with self._state_lock:
                if (
                    self._follow_verify_key == request_key
                    and generation == self._intent_generation
                    and self._mode == MODE_FOLLOW
                    and self._target_label == desc
                ):
                    self._person_tracker.resolve_identity(
                        candidate_id,
                        source_ts,
                        "UNKNOWN",
                    )
                    if self._person_tracker.consume_provisional_revocation():
                        self._cancel_navigation_goal("visual_servo_identity_revoked")
        finally:
            with self._state_lock:
                if self._follow_verify_key == request_key:
                    self._follow_verify_future = None
                    self._follow_verify_key = None
                    self._follow_verify_running = False

    async def _vlm_chat(self, messages: list) -> str:
        """Async VLM call for person selection (OpenAI multimodal messages)."""
        client = self._vision_client
        if client is None:
            return ""
        return await client.chat(messages, temperature=0.3)

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _clear_lost_search_state(self) -> None:
        self._lost_search_active = False
        self._lost_search_completed = False
        self._lost_search_started_at = 0.0
        self._lost_search_step_started_at = 0.0
        self._lost_search_step = 0
        self._lost_search_anchor_yaw = 0.0
        self._lost_search_goal_yaw = None

    def _record_visible_target_motion(
        self,
        person_position: list[float] | None,
        person_status: dict | None,
    ) -> None:
        """Remember the target's last bearing and exit side for bounded lost-target search."""
        self._clear_lost_search_state()
        if person_position is None or len(person_position) < 2:
            return
        rx, ry, ryaw = self._robot_pose
        bearing = math.atan2(
            float(person_position[1]) - ry,
            float(person_position[0]) - rx,
        )
        self._last_target_bearing_rad = bearing

        # Priority 1: lateral velocity in robot body frame (+Y is robot left).
        vel = (person_status or {}).get("velocity")
        if isinstance(vel, (list, tuple)) and len(vel) >= 2:
            vx, vy = float(vel[0]), float(vel[1])
            lateral_v = -math.sin(ryaw) * vx + math.cos(ryaw) * vy
            if abs(lateral_v) >= 0.15:
                self._last_target_exit_sign = 1 if lateral_v > 0.0 else -1
                return

        # Priority 2: last bounding-box horizontal edge in the camera frame.
        bbox = getattr(self._person_tracker._person, "bbox", None)
        if bbox is not None and len(bbox) >= 4 and self._latest_bgr is not None:
            width = float(self._latest_bgr.shape[1])
            if width > 1.0:
                center_x = 0.5 * (float(bbox[0]) + float(bbox[2]))
                if center_x < 0.45 * width:
                    self._last_target_exit_sign = 1
                    return
                if center_x > 0.55 * width:
                    self._last_target_exit_sign = -1
                    return

        # Fallback: relative bearing offset from robot heading.
        rel = self._wrap_angle(bearing - ryaw)
        if abs(rel) > 0.05:
            self._last_target_exit_sign = 1 if rel > 0.0 else -1

    def _maybe_tick_lost_search(self, now_mono: float, *, candidate_pending: bool) -> None:
        """Sweep in place toward the target's exit side through native navd goals."""
        if (
            not self._lost_search_enabled
            or self._lost_search_completed
            or self._lost_search_timeout_s <= 0.0
            or self._lost_search_max_angle_rad <= 0.0
            or not self._motion_observation_ready
            or self._last_target_bearing_rad is None
        ):
            return

        if candidate_pending or self._follow_verify_running:
            if self._lost_search_active:
                self._lost_search_active = False
                self._cancel_navigation_goal("visual_servo_search_paused")
            return

        if not self._lost_search_active:
            if self._goal_published or self._navigation_tasks:
                return
            self._lost_search_active = True
            self._lost_search_started_at = now_mono
            self._lost_search_step_started_at = now_mono
            self._lost_search_anchor_yaw = self._robot_pose[2]
            self._lost_search_goal_yaw = None
            bearing_err = abs(self._wrap_angle(self._last_target_bearing_rad - self._robot_pose[2]))
            self._lost_search_step = 0 if bearing_err > math.radians(15.0) else 1

        if now_mono - self._lost_search_started_at >= self._lost_search_timeout_s:
            self._lost_search_active = False
            self._lost_search_completed = True
            self._cancel_navigation_goal("visual_servo_search_exhausted")
            return

        rx, ry, ryaw = self._robot_pose
        if self._lost_search_goal_yaw is not None:
            yaw_err = abs(self._wrap_angle(self._lost_search_goal_yaw - ryaw))
            step_elapsed = now_mono - self._lost_search_step_started_at
            if yaw_err <= self._LOST_SEARCH_YAW_TOLERANCE_RAD or step_elapsed >= self._LOST_SEARCH_STEP_DWELL_S:
                self._lost_search_step += 1
                self._lost_search_step_started_at = now_mono
                self._lost_search_goal_yaw = None

        if self._lost_search_step == 0:
            target_yaw = self._last_target_bearing_rad
        else:
            offset = self._lost_search_step * self._lost_search_step_rad
            if offset > self._lost_search_max_angle_rad + 1e-6:
                self._lost_search_active = False
                self._lost_search_completed = True
                self._cancel_navigation_goal("visual_servo_search_exhausted")
                return
            target_yaw = self._wrap_angle(
                self._lost_search_anchor_yaw + self._last_target_exit_sign * offset
            )

        if self._lost_search_goal_yaw is None:
            published = self._publish_goal_from_3d(
                np.array([rx, ry, self._robot_ground_z]),
                yaw=target_yaw,
            )
            if published:
                self._lost_search_goal_yaw = target_yaw
                self._lost_search_step_started_at = now_mono

    def _reset_tracking_state(self) -> None:
        """Reset local target selection."""
        self._person_tracker.reset()
        if self._follow_selection_future is not None:
            self._follow_selection_future.cancel()
            self._follow_selection_future = None
        self._follow_selection = None
        self._mode = MODE_IDLE
        self._follow_selection_evidence = {}
        self._target_label = ""
        self._target_id = None
        self._follow_select_pending = False
        self._clear_target_selection()
        self._clear_identity_verification()
        self._clear_lost_search_state()
        self._last_target_bearing_rad = None
        self._last_target_exit_sign = 1
        self._follow_select_method = ""
        self._follow_reference_crop = None
        self._target_visible = False
        self._target_last_seen = 0.0
        self._last_goal_position = None
        self._last_goal_yaw = None
        self._last_goal_time = 0.0

    def _clear_goal_request(self, *, keep_rate_limit: bool = False) -> None:
        self._last_goal_position = None
        self._last_goal_yaw = None
        if not keep_rate_limit:
            self._last_goal_time = 0.0

    def _cancel_tracking(
        self,
        *,
        reason: str = "visual_servo_stop",
        publish_status: bool = True,
    ) -> None:
        """Return to idle and cancel only the navigation task owned by this module."""
        with self._state_lock:
            self._intent_generation += 1
            task = self._follow_tasks.get(self._follow_task_id)
            if task is not None and not task["terminal"]:
                task.update(state="cancelling", reason=task["reason"] or reason)
            self._reset_tracking_state()
            self._cancel_navigation_goal(reason)
            self._finish_follow_cancel()
            logger.info("VisualServo: tracking cancelled, idle")
            if publish_status:
                self._publish_status(force=True)

    def _cancel_navigation_goal(self, reason: str) -> None:
        if not self._goal_published and not self._navigation_tasks:
            return
        task_ids = tuple(sorted(self._navigation_tasks))
        self._goal_published = False
        if self._navigation_tasks:
            self._navigation_state = "cancel_requested"
            self._navigation_reason = reason
        self._clear_goal_request()
        if task_ids:
            self.goal_cancel.publish(VisualGoalCancel(
                task_ids=task_ids, reason=reason,
                product_session_id=self._product_session_id,
            ))

    def _publish_goal_from_3d(
        self,
        pos_3d: np.ndarray,
        *,
        yaw: float | None = None,
    ) -> bool:
        """Publish a changed map goal at the bounded visual-follow update rate."""
        if self._estop_active:
            return False
        task = self._follow_tasks.get(self._follow_task_id)
        if task is not None and not task["terminal"] and task.get("confirmation_required"):
            return False
        if self._navigation_tasks and self._navigation_state in {"unknown", "cancel_requested"}:
            return False
        position = (float(pos_3d[0]), float(pos_3d[1]), float(pos_3d[2]))
        now = time.monotonic()

        if yaw is None:
            rx, ry, _ = self._robot_pose
            yaw = math.atan2(position[1] - ry, position[0] - rx)

        if self._last_goal_time > 0.0 and now - self._last_goal_time < self._goal_interval_s:
            return False
        if self._last_goal_position is not None:
            moved = math.hypot(
                position[0] - self._last_goal_position[0],
                position[1] - self._last_goal_position[1],
            )
            yaw_delta = (
                abs(
                    math.atan2(
                        math.sin(yaw - self._last_goal_yaw),
                        math.cos(yaw - self._last_goal_yaw),
                    )
                )
                if self._last_goal_yaw is not None
                else math.inf
            )
            if moved < self._goal_deadband_m and yaw_delta < self._GOAL_YAW_DEADBAND_RAD:
                return False

        self._last_goal_position = position
        self._last_goal_yaw = yaw
        self._last_goal_time = now
        self._goal_published = True
        task_id, request_id = uuid.uuid4().hex, uuid.uuid4().hex
        self._goal_requests[task_id] = request_id
        self._navigation_tasks.add(task_id)
        self._navigation_task_id = task_id
        self._navigation_state, self._navigation_reason = "submitting", ""
        task = self._follow_tasks.get(self._follow_task_id)
        if task is not None and not task["terminal"]:
            task["children"][task_id] = {
                "request_id": request_id, "state": "submitting", "terminal": False,
            }
        self.goal_pose.publish(
            VisualGoalRequest(goal=PoseStamped(
                pose=Pose(
                    position=Vector3(x=position[0], y=position[1], z=position[2]),
                    orientation=Quaternion.from_euler(0, 0, yaw),
                ),
                frame_id=VISUAL_SERVO_MAP_FRAME_ID,
            ), task_id=task_id, request_id=request_id, product_session_id=self._product_session_id)
        )
        return True

    def _publish_status(self, *, force: bool = False) -> None:
        """Publish servo status at max 2 Hz."""
        now_mono = time.monotonic()
        if not force and self._last_status_time > 0.0 and now_mono - self._last_status_time < 0.5:
            return
        self._last_status_time = now_mono

        self.servo_status.publish(self._status(time.time()))

    def _status(self, now: float | None = None) -> dict:
        task = self._follow_tasks.get(self._follow_task_id)
        if self._follow_select_running or self._follow_select_pending:
            select_state = "selecting"
        else:
            select_state = self._follow_select_method
        person = self._person_tracker.status()
        robot_position = [
            float(self._robot_pose[0]),
            float(self._robot_pose[1]),
            float(self._robot_ground_z),
        ]
        goal_position = (
            list(self._last_goal_position)
            if self._last_goal_position is not None
            else None
        )
        distance_m = None
        if person is not None:
            position = person.get("position")
            if isinstance(position, list) and len(position) >= 2:
                distance_m = math.hypot(
                    float(position[0]) - robot_position[0],
                    float(position[1]) - robot_position[1],
                )
        active_task = task is not None and not task["terminal"]
        if active_task:
            available_operations = ["query", "cancel"]
        elif self._mode == MODE_IDLE and not self._navigation_tasks:
            available_operations = ["find", "follow"]
        else:
            available_operations = ["query", "stop"]
        return {
            "follow_task_id": self._follow_task_id or None,
            "product_session_id": self._product_session_id,
            "task_state": task["state"] if task else None,
            "task_terminal": task["terminal"] if task else None,
            "available_operations": available_operations,
            "follow_capabilities": {
                "supported_operations": ["start", "query", "cancel"],
                "retention": self._follow_tasks.retention_label,
                "resume_after_restart": False,
            },
            "ts": time.time() if now is None else now,
            "frame_id": VISUAL_SERVO_MAP_FRAME_ID,
            "mode": self._mode,
            "target": self._target_label,
            "target_id": self._target_id,
            "target_identity_id": person.get("identity_id") if person else None,
            "native_track_id": person.get("native_track_id") if person else None,
            "select": select_state,
            "follow_available": self.can_select_follow_target(),
            "target_visible": self._target_visible,
            "search_active": self._lost_search_active,
            "state": self._runtime_state(),
            "reason": self._tracking_reason(person),
            "navigation_state": self._navigation_state,
            "navigation_task_id": self._navigation_task_id,
            "navigation_reason": self._navigation_reason,
            "goal_rate_hz": 1.0 / self._goal_interval_s,
            "robot_position": robot_position,
            "goal_position": goal_position,
            "distance_m": distance_m,
            "desired_distance_m": float(self._person_tracker.follow_distance),
            "person": person,
        }

    def _tracking_reason(self, person: dict | None) -> str:
        """Explain visual evidence separately from native navigation and motion."""
        if self._mode == MODE_IDLE:
            return ""
        if (
            self._last_perception_time <= 0.0
            or time.monotonic() - self._last_perception_time > self._lost_timeout
        ):
            if self._observation_reason:
                return self._observation_reason
            return (
                "visual_servo_perception_stale"
                if person is not None or self._navigation_reason == "visual_servo_perception_stale"
                else "waiting_perception"
            )
        if self._mode == MODE_FIND:
            return "" if self._target_visible else "target_not_visible"
        if self._follow_select_running:
            return "target_selection_running"
        if self._follow_select_method == "unavailable":
            return "target_selection_unavailable"
        if not self._person_tracker.target_selected:
            people = [
                detection for detection in self._person_reviews.filter(self._latest_detections)
                if (detection.label or "").lower() in self._PERSON_LABELS
                and (self._target_id is None or str(detection.id) == self._target_id)
            ]
            if not people:
                return "target_not_visible"
            if not self._selection_image_matches() and (
                self._person_tracker.has_dino_encoder
                or self._person_tracker.has_image_selector
                or self._vision_client is not None
                or (self._target_id is None and len(people) > 1)
            ):
                return "waiting_selection_image"
            return "selecting_target"
        if self._target_visible:
            return ""
        if self._follow_verify_running:
            return "identity_verification_running"
        observation_reason = (person or {}).get("observation_reason")
        if observation_reason:
            return str(observation_reason)
        event = str((person or {}).get("dino_event") or "")
        if event == "awaiting_identity_verification" and self._vision_client is None:
            return "identity_verification_unavailable"
        if event and event not in {"disabled", "ready", "locked", "matched", "identity_verified"}:
            return event
        return "target_not_visible"

    def _runtime_state(self) -> str:
        if self._mode == MODE_IDLE:
            return "stopping" if self._navigation_tasks else "idle"
        if self._navigation_state in {"failed", "rejected", "unknown"}:
            return "failed"
        if self._mode == MODE_FIND:
            return "approaching" if self._target_visible else "searching"
        task = self._follow_tasks.get(self._follow_task_id)
        if task is not None and task.get("confirmation_required") and self._selection_image_matches():
            return "awaiting_confirmation"
        if (
            self._follow_select_pending
            or self._follow_select_running
            or not self._person_tracker.target_selected
        ):
            return "selecting"
        if self._lost_search_active:
            return "searching"
        if self._person_tracker.has_identity_reference and not self._target_visible:
            return "reacquiring"
        return "following" if self._target_visible else "lost"

    def health(self) -> dict[str, Any]:
        """Return current visual tracking capability and request state."""
        info = super().port_summary()
        info["tracking_active"] = self._mode != MODE_IDLE
        info["mode"] = self._mode
        info["follow_available"] = self.can_select_follow_target()
        info["state"] = self._runtime_state()
        info["navigation_state"] = self._navigation_state
        return info

    @skill(
        description=(
            "Find and approach a visual target. This returns a command result, not proof that the target was reached. "
            "Use get_servo_status for the current state."
        ),
        parameters={"target": "Object or visual target description."},
        read_only=False,
    )
    def find_object(self, target: str) -> str:
        """Trigger visual find mode for a target object."""
        self._on_servo_target(f"find:{target}")
        return f"Visual servo: finding '{target}'"

    @skill(
        description=(
            "Start an Agent-owned continuous follow task. accepted=true means the task was admitted. "
            "Use the returned task reference and get_follow_task to inspect execution."
        ),
        parameters={
            "description": "Visible clothing or appearance description of the person to follow.",
            "request_id": "Optional idempotency key from the caller.",
            "client_id": "Caller identity paired with request_id.",
        },
        output_schema=_FOLLOW_RECEIPT_SCHEMA,
        read_only=False,
    )
    def follow_person(self, description: str, request_id: str = "", client_id: str = "") -> dict:
        """Trigger person following mode."""
        return self.start_follow(description=description, request_id=request_id, client_id=client_id)

    @skill(
        description=(
            "Request cancellation of a visual task. The response confirms the cancellation request. "
            "Query the task or servo status until the terminal state is reported."
        ),
        parameters={
            "follow_task_id": "Exact Follow task ID returned by follow_person or start_follow.",
            "product_session_id": "Product session ID returned with the Follow task.",
        },
        output_schema=_FOLLOW_RECEIPT_SCHEMA,
        read_only=False,
    )
    def stop_servo(self, follow_task_id: str = "", product_session_id: str = "") -> dict:
        """Cancel Follow by reference, or stop the current object approach."""
        with self._state_lock:
            if follow_task_id:
                return self.cancel_follow_task(follow_task_id, product_session_id)
            if self._follow_task_id and not self._follow_tasks[self._follow_task_id]["terminal"]:
                return self._follow_receipt(False, "", "follow_task_reference_required")
            self._cancel_tracking()
            return {"accepted": True, "reason": "stop_requested", "execution_confirmed": False}

    def cancel_for_mode_switch(self, reason: str = "mode_switch") -> bool:
        """Unconditionally cancel any active Follow or Find task during a mode switch."""
        with self._state_lock:
            task = self._follow_tasks.get(self._follow_task_id)
            active_follow = task is not None and not task["terminal"]
            if self._mode == MODE_IDLE and not active_follow and not self._navigation_tasks:
                return False
            if active_follow:
                task["state"], task["reason"] = "cancelling", reason
            self._cancel_tracking(reason=reason, publish_status=True)
            return True

    @skill(
        description="Read the current visual task, target, navigation state, and machine-readable reason.",
        output_schema=_SERVO_STATUS_SCHEMA,
        read_only=True,
    )
    def get_servo_status(self) -> dict:
        """Return current servo state."""
        with self._state_lock:
            return self._status()
