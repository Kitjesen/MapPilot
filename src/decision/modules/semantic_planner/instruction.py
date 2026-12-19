"""SemanticPlannerModule mixin: instruction."""

from __future__ import annotations

import json as _json
import logging
import math
import os
import re
import sys
import uuid
from typing import Any

from decision.modules.llm import LLMRequest, LLMResponse
from decision.semantic_navigation.execution import GoalExecution
from decision.semantic_navigation.intent import (
    HybridSemanticIntentParser,
    SemanticAction,
    SemanticIntent,
    TravelMode,
)
from decision.semantic_navigation.intent import (
    normalize_floor_id as normalize_semantic_floor_id,
)
from decision.semantic_navigation.observation import (
    ObjectTarget,
    ObservationRequest,
    observation_candidates,
)
from decision.semantic_navigation.query import parse_object_query
from decision.semantic_navigation.scene_memory import ObjectReference, OnlineSceneMemory, ViewSnapshot
from decision.semantic_navigation.search import SearchHistory, camera_view
from decision.semantic_navigation.verification import (
    TargetVerification,
    VerificationSample,
    image_bbox,
    parse_verdict,
    verification_messages,
)
from memory.spatial.places import PlaceCatalog, PlaceCatalogError, PlaceRef
from runtime.module import skill
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import Image
from runtime.tf.frames import map_frame_id

logger = logging.getLogger("decision.modules.semantic_planner")
SEMANTIC_PLANNER_MAP_FRAME_ID = map_frame_id()


def _pkg() -> Any:
    return sys.modules[__package__]


class _InstructionMixin:
    _scene_memory: OnlineSceneMemory
    _attempt_id: str

    def _replace_instruction(self, owner_id: str = "") -> None:
        self._scene_memory.interrupt_attempt(self._attempt_id, "semantic_instruction_replaced")
        self._begin_symbolic_llm_instruction_epoch()
        self._instruction_owner = owner_id
        self._cancel_owned_goals("semantic_instruction_replaced")
        self._stop_visual_handoff()
        self._active_goal = None
        # Scene resolution owns only instructions that reach that branch.
        # Follow and symbolic routes must not retain an older scene goal.
        with self._lera_lock:
            self._current_instruction = ""
            self._current_goal_pose = None
            self._last_goal_publish_signature = None
            self._last_published_goal_pose = None
            self._failure_count = 0
            self._requery_count = 0
            self._last_nav_state = ""
            self._last_lera_time = 0.0

    def _on_instruction(
        self, text: str, *, owner_id: str = "", memory_view: ViewSnapshot | None = None,
        reference: ObjectReference | None = None,
    ) -> None:
        """New instruction ->decompose ->resolve (or hand off person-following)."""
        with self._instruction_lock:
            self._replace_instruction(owner_id)
            self._memory_view = memory_view
            self._target_reference = reference
            query = parse_object_query(text)
            if query is not None:
                self._attempt_id = self._scene_memory.start_attempt(
                    owner_id, text, query.phrase, memory_view.snapshot_id if memory_view else "", reference=reference,
                )
            self._process_instruction(text)

    def _process_instruction(self, text: str) -> None:
        # Person-following intent ->VisualServo follow mode (bypass goal resolve).
        follow_target = self._detect_follow_intent(text)
        if follow_target is not None:
            servo = self._backends.get("VisualServoModule") if self._backends else None
            receipt = servo.start_follow(description=follow_target) if servo else {"accepted": False}
            if receipt.get("accepted") is not True:
                self._instruction_failure = str(receipt.get("reason") or "follow_unavailable")
                if self._instruction_failure == "follow_target_ambiguous":
                    self._chat(
                        "assistant",
                        "请描述要跟随的人的衣着，或在画面中选择目标。当前还未把“我／他”与具体人物绑定。",
                        phase="follow_target",
                    )
                self.planner_status.publish("FAILED")
                return
            self._follow_ref = receipt
            self._visual_handoff = True
            self.planner_status.publish("FOLLOW")
            self._chat("assistant", f"Following target: {follow_target}", phase="follow")
            logger.info("Semantic planner: follow intent ->'%s'", follow_target)
            return

        self.planner_status.publish("PROCESSING")
        self._chat("thinking", "Parsing instruction", phase="parse")

        # Compound instructions must become an ordered symbolic plan before
        # any single-goal semantic shortcut is allowed to run.  Otherwise a
        # phrase such as "先去会议室，然后找箱子" can dispatch only its first
        # destination and silently drop the second step.
        decomposition = self._decompose(text)
        if decomposition and decomposition.get("status") == "needs_llm":
            self.task_plan.publish(decomposition)
            self._fail_instruction("TASK_DECOMPOSITION_REQUIRED")
            self._chat(
                "assistant",
                "This is a multi-step task. I need its symbolic task plan before grounding a target.",
                phase="decompose",
            )
            return

        if self._try_semantic_navigation_intent(text):
            return

        self._continue_scene_resolution(text)

    def _continue_scene_resolution(self, text: str) -> None:
        """Run scene-graph, vector-memory, and frontier resolution for ``text``."""
        self._current_instruction = text
        plan = self._decompose(text)
        if plan:
            self.task_plan.publish(plan)
            if plan.get("status") == "needs_llm":
                self._fail_instruction("TASK_DECOMPOSITION_REQUIRED")
                return
            subtasks = plan.get("subtasks") or []
            if len(subtasks) > 1:
                self._chat(
                    "assistant",
                    f"Created {len(subtasks)} subtasks: " + " -> ".join(subtasks[:4]),
                    phase="decompose",
                )

        if self._latest_sg:
            self._chat("thinking", "Resolving goal from scene graph", phase="resolve")
            self._try_resolve(text, self._latest_sg)
        else:
            self._chat("assistant", "No scene graph available", phase="no_sg")

    def _try_semantic_navigation_intent(self, text: str) -> bool:
        """Handle first-version symbolic navigation commands before scene-graph matching.

        Returns True when the command has been safely handled or intentionally
        refused. Returns False when scene-graph/vector/frontier resolution
        should continue.
        """

        try:
            intent = self._semantic_intent_parser.parse(text)
        except Exception as exc:
            logger.warning("Semantic intent parsing rejected instruction: %s", exc)
            self._fail_instruction("SEMANTIC_INTENT_REJECTED")
            self._chat("assistant", "I could not safely interpret that navigation command.", phase="semantic_intent")
            return True
        if intent is None:
            if self._maybe_request_symbolic_llm_intent(text):
                return True
            return False

        if intent.action is not SemanticAction.NAVIGATE:
            self._handle_tour_intent(intent)
            return True
        return self._handle_place_navigation_intent(intent)

    _SYMBOLIC_LLM_STRONG_FEATURE_RE = re.compile(
        r"(导览|参观|展厅|(?:第)?(?:负)?(?:\d{1,3}|[零〇一二两三四五六七八九十百]+)(?:楼|层)|电梯|升降梯|楼梯|步梯)"
    )
    _SYMBOLIC_LLM_MOVEMENT_RE = re.compile(r"(导航|带路|领路|带我|前往|过去|去往|去|到)")
    _SYMBOLIC_LLM_PLACE_KIND_RE = re.compile(r"(公司|会议室|办公室|展位|展区|房间|前台|大厅|展厅|工位|电梯厅|楼梯间)")
    _SYMBOLIC_LLM_REQUEST_MAX_CHARS = 160
    _SYMBOLIC_LLM_MAX_PENDING = 2

    def _maybe_request_symbolic_llm_intent(self, text: str) -> bool:
        raw_text = str(text or "").strip()
        if not raw_text or len(raw_text) > self._SYMBOLIC_LLM_REQUEST_MAX_CHARS:
            return False
        has_strong_feature = self._SYMBOLIC_LLM_STRONG_FEATURE_RE.search(raw_text) is not None
        has_place_movement = (
            self._SYMBOLIC_LLM_MOVEMENT_RE.search(raw_text) is not None
            and self._SYMBOLIC_LLM_PLACE_KIND_RE.search(raw_text) is not None
        )
        if not (has_strong_feature or has_place_movement):
            return False

        request_id = self._register_symbolic_llm_request(raw_text)
        self.llm_request.publish(
            LLMRequest(
                messages=self._symbolic_llm_messages(raw_text),
                request_id=request_id,
                temperature=0.0,
                caller="SemanticPlannerModule.symbolic_intent",
            )
        )
        self.planner_status.publish("SYMBOLIC_LLM_PENDING")
        self._chat("thinking", "Asking language model for a symbolic navigation intent.", phase="semantic_llm")
        return True

    def _register_symbolic_llm_request(self, raw_text: str) -> str:
        with self._symbolic_llm_lock:
            self._symbolic_llm_seq += 1
            request_id = f"semantic-intent-{_pkg().time.time_ns()}-{self._symbolic_llm_seq}"
            self._symbolic_llm_current_request_id = request_id
            self._symbolic_llm_pending[request_id] = (
                raw_text[: self._SYMBOLIC_LLM_REQUEST_MAX_CHARS],
                self._symbolic_llm_instruction_epoch,
            )
            while len(self._symbolic_llm_pending) > self._SYMBOLIC_LLM_MAX_PENDING:
                oldest = next(iter(self._symbolic_llm_pending))
                if oldest == request_id:
                    break
                self._symbolic_llm_pending.pop(oldest, None)
            return request_id

    def _begin_symbolic_llm_instruction_epoch(self) -> None:
        self._attempt_id = ""
        self._instruction_owner = ""
        self._instruction_failure = ""
        self._instruction_cancel_requested = False
        self._instruction_cancel_reason = ""
        with self._symbolic_llm_lock:
            self._symbolic_llm_instruction_epoch += 1
            self._symbolic_llm_current_request_id = ""
            self._symbolic_llm_pending.clear()
            self._pending_observation = None
            self._observation_retry_after = 0.0
        self._cancel_target_verification()
        self._reset_visual_search_state()
        self._observation_image = None
        self._object_candidates.clear()
        self._object_verifications.clear()
        self._latest_observation = None
        self._latest_observation_rx_mono = 0.0
        self._search = None
        self._memory_view = None
        self._target_reference = None

    def _symbolic_llm_epoch_is_current(self, epoch: int) -> bool:
        with self._symbolic_llm_lock:
            return epoch == self._symbolic_llm_instruction_epoch

    def _has_symbolic_llm_pending(self) -> bool:
        with self._symbolic_llm_lock:
            return bool(self._symbolic_llm_current_request_id)

    @staticmethod
    def _symbolic_llm_messages(raw_text: str) -> list[dict[str, str]]:
        schema = (
            "Return ONLY one JSON object with exactly these fields when relevant: "
            "action,target_query,floor_id,tour_id,travel_mode,confidence,"
            "needs_clarification,reason. "
            "Allowed action values: navigate,start_tour,pause_tour,resume_tour,cancel_tour. "
            "Allowed travel_mode values: any,stairs,elevator. "
            "Never include coordinates, pose, position, x, y, z, yaw, latitude, or longitude. "
            "If destination is missing, set needs_clarification true and do not invent a target. "
            "If it is not a navigation or tour-control command, return null."
        )
        return [
            {
                "role": "system",
                "content": (
                    "You extract a safe symbolic navigation intent for a quadruped robot. "
                    "You are forbidden to output coordinates or executable motion data."
                ),
            },
            {"role": "user", "content": f"{schema}\nUtterance: {raw_text}"},
        ]

    def _on_llm_response(self, resp: LLMResponse) -> None:
        request_id = str(getattr(resp, "request_id", "") or "")
        if request_id.startswith("semantic-verification-"):
            self._on_verification_response(resp)
            return
        if request_id.startswith("semantic-visual-search-"):
            self._on_visual_search_response(resp)
            return
        with self._symbolic_llm_lock:
            pending = self._symbolic_llm_pending.get(request_id)
            raw_text, epoch = pending if pending is not None else ("", -1)
            is_current = bool(
                request_id
                and request_id == self._symbolic_llm_current_request_id
                and epoch == self._symbolic_llm_instruction_epoch
            )
            if not is_current:
                return
            self._symbolic_llm_pending.pop(request_id, None)
            self._symbolic_llm_current_request_id = ""

        # The LLM loop can publish this callback from a background thread.
        # Parse/map/publish outside the pending lock so a new instruction can
        # replace state without deadlocking on slow map calls or stream callbacks.
        if getattr(resp, "error", ""):
            self._fail_instruction("SYMBOLIC_LLM_FAILED", expected_epoch=epoch)
            self._chat("assistant", "I could not safely interpret that navigation command.", phase="semantic_llm")
            return
        try:
            payload = self._parse_symbolic_llm_json(getattr(resp, "text", ""))
            if payload is None:
                self._fail_instruction("SYMBOLIC_LLM_NO_INTENT", expected_epoch=epoch)
                self._chat(
                    "assistant",
                    "I could not map that sentence to a supported navigation command.",
                    phase="semantic_llm",
                )
                return
            intent = HybridSemanticIntentParser.from_symbolic_mapping(payload, raw_text=raw_text)
        except Exception as exc:
            logger.warning("Symbolic semantic LLM response rejected: %s", exc)
            self._fail_instruction("SYMBOLIC_LLM_REJECTED", expected_epoch=epoch)
            self._chat("assistant", "I could not safely interpret that navigation command.", phase="semantic_llm")
            return

        if not self._symbolic_llm_epoch_is_current(epoch):
            return
        if intent.needs_clarification:
            self._fail_instruction("PLACE_CLARIFICATION_REQUIRED", expected_epoch=epoch)
            self._chat("assistant", "Please name the place you want to go to.", phase="semantic_llm")
            return
        if intent.action is not SemanticAction.NAVIGATE:
            self._handle_tour_intent(intent, expected_symbolic_epoch=epoch)
            return
        if not self._handle_place_navigation_intent(intent, expected_symbolic_epoch=epoch):
            if not self._symbolic_llm_epoch_is_current(epoch):
                return
            self._chat(
                "thinking",
                "Symbolic intent was not grounded; trying scene-based resolution.",
                phase="semantic_llm",
            )
            self._continue_scene_resolution(raw_text)

    @staticmethod
    def _parse_symbolic_llm_json(text: str) -> dict[str, Any] | None:
        cleaned = str(text or "").strip()
        if not cleaned:
            raise ValueError("empty symbolic LLM response")
        fence = re.fullmatch(r"```(?:json)?\s*(.*?)\s*```", cleaned, flags=re.IGNORECASE | re.DOTALL)
        if fence:
            cleaned = fence.group(1).strip()
        payload = _json.loads(cleaned)
        if payload is None:
            return None
        if not isinstance(payload, dict):
            raise ValueError("symbolic LLM response must be a JSON object or null")
        return payload

    def _handle_tour_intent(self, intent: SemanticIntent, *, expected_symbolic_epoch: int | None = None) -> None:
        if not self._nav_goal_service_available:
            self._fail_instruction("TOUR_COMMAND_UNAVAILABLE", expected_epoch=expected_symbolic_epoch)
            self._chat(
                "assistant",
                "Tour control is recognized, but the navigation command service is unavailable.",
                phase="tour",
            )
            return

        if intent.action in {
            SemanticAction.PAUSE_TOUR,
            SemanticAction.RESUME_TOUR,
            SemanticAction.CANCEL_TOUR,
        }:
            # A semantic phrase such as "pause the tour" has no stable task
            # identity.  Sending it to a singleton/current-task compatibility
            # API could control a different operator's run, so keep the
            # selection explicit in the task console until session-scoped task
            # selection is designed and wired end-to-end.
            self._fail_instruction("TOUR_TASK_SELECTION_REQUIRED", expected_epoch=expected_symbolic_epoch)
            self._chat(
                "assistant",
                "Select the inspection task in the operations console before pausing, resuming, or cancelling it.",
                phase="tour",
            )
            return
        if intent.action is not SemanticAction.START_TOUR:
            self._fail_instruction("TOUR_COMMAND_REJECTED", expected_epoch=expected_symbolic_epoch)
            return
        payload = {
            "action": "inspection",
            "route_id": intent.tour_id,
        }
        if expected_symbolic_epoch is not None and not self._symbolic_llm_epoch_is_current(expected_symbolic_epoch):
            return
        self.nav_command.publish(_json.dumps(payload, ensure_ascii=False, separators=(",", ":")))
        self.planner_status.publish("TOUR_SUBMISSION_REQUESTED")
        self._chat(
            "assistant",
            "Tour task submission requested; waiting for native task confirmation.",
            phase="tour",
        )

    def _handle_place_navigation_intent(
        self,
        intent: SemanticIntent,
        *,
        expected_symbolic_epoch: int | None = None,
    ) -> bool:
        explicit_place_route = bool(intent.floor_id or intent.travel_mode is not TravelMode.ANY)
        if intent.needs_clarification or not intent.target_query:
            self._fail_instruction("PLACE_CLARIFICATION_REQUIRED", expected_epoch=expected_symbolic_epoch)
            self._chat("assistant", "Please name the place you want to go to.", phase="place")
            return True
        if self._place_catalog is None:
            if explicit_place_route:
                self._refuse_place_navigation("PLACE_CATALOG_UNAVAILABLE", "Place map is unavailable.", expected_epoch=expected_symbolic_epoch)
                return True
            return False

        active_map = self._active_map_id()
        if not active_map:
            if explicit_place_route:
                self._refuse_place_navigation("ACTIVE_MAP_REQUIRED", "No active map is selected.", expected_epoch=expected_symbolic_epoch)
                return True
            return False

        try:
            resolution = self._place_catalog.resolve(
                intent.target_query,
                map_id=active_map,
                floor_id=normalize_semantic_floor_id(intent.floor_id) if intent.floor_id else None,
            )
            if resolution.status == "not_found":
                global_resolution = self._place_catalog.resolve(
                    intent.target_query,
                    floor_id=(normalize_semantic_floor_id(intent.floor_id) if intent.floor_id else None),
                )
                if global_resolution.status != "not_found":
                    resolution = global_resolution
        except PlaceCatalogError as exc:
            logger.warning("Semantic place lookup failed: %s", exc)
            if explicit_place_route:
                self._refuse_place_navigation("PLACE_LOOKUP_FAILED", "Place lookup failed.", expected_epoch=expected_symbolic_epoch)
                return True
            return False
        except Exception as exc:
            logger.warning("Semantic place lookup unavailable: %s", exc)
            if explicit_place_route:
                self._refuse_place_navigation("PLACE_LOOKUP_UNAVAILABLE", "Place lookup is unavailable.", expected_epoch=expected_symbolic_epoch)
                return True
            return False

        if expected_symbolic_epoch is not None and not self._symbolic_llm_epoch_is_current(expected_symbolic_epoch):
            return True
        if resolution.status != "resolved" or resolution.place is None:
            if explicit_place_route or resolution.status in {"ambiguous", "stale_map"}:
                self._refuse_place_navigation(
                    f"PLACE_{resolution.status.upper()}",
                    self._place_refusal_text(resolution.status),
                    expected_epoch=expected_symbolic_epoch,
                )
                return True
            return False

        place = resolution.place
        if not self._nav_goal_service_available:
            self._refuse_place_navigation(
                "NAVIGATION_SERVICE_REQUIRED",
                "Named-place navigation is unavailable.",
                expected_epoch=expected_symbolic_epoch,
            )
            return True
        if place.map_id and place.map_id != active_map:
            self._refuse_place_navigation(
                "CROSS_MAP_NAVIGATION_UNSUPPORTED",
                "The place is on another map; cross-map navigation is not supported.",
                expected_epoch=expected_symbolic_epoch,
            )
            return True
        if not self._place_is_executable(place):
            self._refuse_place_navigation(
                "PLACE_NOT_EXECUTABLE",
                f"Place is not executable: {place.non_executable_reason or 'missing map pose'}.",
                expected_epoch=expected_symbolic_epoch,
            )
            return True
        self._publish_place_navigation(place, expected_symbolic_epoch=expected_symbolic_epoch)
        return True

    @staticmethod
    def _place_is_executable(place: PlaceRef) -> bool:
        return (
            place.executable
            and place.x is not None
            and place.y is not None
            and place.z is not None
            and bool(place.frame_id)
        )

    def _publish_place_navigation(
        self,
        place: PlaceRef,
        *,
        expected_symbolic_epoch: int | None = None,
    ) -> None:
        if expected_symbolic_epoch is not None and not self._symbolic_llm_epoch_is_current(expected_symbolic_epoch):
            return
        self.planner_status.publish("PLACE_GOAL_DISPATCHED")
        task = self._dispatch_navigation_goal(
            PoseStamped(
                Pose(Vector3(float(place.x), float(place.y), float(place.z)), Quaternion.from_yaw(float(place.yaw or 0.0))),
                frame_id=place.frame_id,
            ),
            instruction=place.name,
            purpose="place",
        )
        if task.state not in {"rejected", "unconfirmed"}:
            self._chat(
                "assistant",
                f"Navigation goal sent for {place.name}.",
                phase="place",
            )

    def _fail_instruction(self, status: str, *, expected_epoch: int | None = None) -> bool:
        with self._instruction_lock:
            if expected_epoch is not None and not self._symbolic_llm_epoch_is_current(expected_epoch):
                return False
            self._instruction_failure = status
            self._scene_memory.record_action(self._attempt_id, "failed", reason=status)
            self._attempt_id = ""
            self._current_instruction = ""
            self.planner_status.publish(status)
            return True

    def _refuse_place_navigation(self, status: str, text: str, *, expected_epoch: int | None = None) -> None:
        if self._fail_instruction(status, expected_epoch=expected_epoch):
            self._chat("assistant", text, phase="place")

    @staticmethod
    def _place_refusal_text(status: str) -> str:
        if status == "ambiguous":
            return "More than one matching place was found; I will not guess."
        if status == "stale_map":
            return "The matching place is not bound to the current map version."
        return "I could not find that place in the active place map."

    def _active_map_id(self) -> str:
        service = getattr(self._map_query, "service", None)
        if not callable(service):
            return ""
        try:
            response = service("get_active_map")
        except Exception:
            logger.debug("active map query failed", exc_info=True)
            return ""
        if isinstance(response, dict) and response.get("success") is True:
            return str(response.get("active") or response.get("map_id") or "")
        return ""

    # Follow-verb patterns: explicit multi-character Chinese verbs plus "follow".
    _FOLLOW_PATTERN = re.compile(
        r"(\u8ddf\u968f|\u8ddf\u7740|\u8ddf\u4f4f|\u5c3e\u968f|follow)\s*(.*)",
        re.IGNORECASE,
    )

    def _detect_follow_intent(self, text: str) -> str | None:
        """Return the person description if `text` is a follow request, else None.

        Examples::

            "follow the person in red" -> "the person in red"
            "tell me where the person is" -> None

        """
        raw = (text or "").strip()
        if not raw:
            return None
        m = self._FOLLOW_PATTERN.search(raw)
        if not m:
            return None
        target = m.group(2).strip(" \t\r\n.!,;:")
        return target or "person"
