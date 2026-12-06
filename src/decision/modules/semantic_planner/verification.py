"""SemanticPlannerModule mixin: verification."""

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
    normalize_floor_id as normalize_semantic_floor_id,
)
from decision.semantic_navigation.observation import (
    ObjectTarget,
    ObservationRequest,
    observation_candidates,
)
from decision.semantic_navigation.query import parse_object_query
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


class _VerificationMixin:
    def _cancel_target_verification(self) -> None:
        with self._verification_lock:
            if self._verification is not None and not self._verification.terminal:
                self._verification.state = "cancelled"
                self._verification.reason = "instruction_or_context_changed"
                self._verification.sample = None
                self._verification.request_id = ""
            self._verification = None
            if self._verification_timer is not None:
                self._verification_timer.cancel()
                self._verification_timer = None

    def _verification_is_current(self, state: TargetVerification) -> bool:
        return (
            self._verification is state and not state.terminal
            and state.instruction_epoch == self._symbolic_llm_instruction_epoch
            and self._active_goal is not None and self._active_goal.task_id == state.task_id
        )

    def _start_target_verification(self, task: GoalExecution, arrived_at: float) -> None:
        state = task.verification
        if state is not None and self._verification_is_current(state):
            # Reaching another view does not renew the original time/call budget.
            with self._verification_lock:
                state.state, state.arrived_at, state.view_attempts = "waiting", arrived_at, 0
                self.planner_status.publish("VERIFYING_TARGET")
            return
        self._cancel_target_verification()
        state = TargetVerification(
            task.task_id, task.instruction_epoch, task.instruction, task.target,
            arrived_at, _pkg().time.monotonic() + self._verification_timeout_s,
        )
        with self._verification_lock:
            state.viewpoints.append((task.pose.x, task.pose.y, task.pose.z))
            task.verification = self._verification = state
            llm = self._backends.llm_module if self._backends else None
            client = getattr(llm, "client", None)
            if getattr(client, "supports_vision", False) is not True:
                self._finish_target_verification(state, "unavailable", "vision_model_unavailable")
                return
            self.planner_status.publish("VERIFYING_TARGET")
            self._chat("thinking", "Reached the observation position; checking the requested object.", phase="target_verification")
            self._verification_timer = _pkg().threading.Timer(
                self._verification_timeout_s, self._expire_target_verification, args=(state,),
            )
            self._verification_timer.daemon = True
            self._verification_timer.start()

    def _expire_target_verification(self, state: TargetVerification) -> None:
        with self._verification_lock:
            if not self._verification_is_current(state):
                return
            self._pending_observation = None
            self._finish_target_verification(state, "timeout", "verification_deadline_exceeded")
            self._cancel_owned_goals("semantic_verification_timeout")

    def _expire_alternative_preview(self, state: TargetVerification) -> None:
        with self._verification_lock:
            if (
                self._verification is not state or not state.terminal
                or not self._symbolic_llm_epoch_is_current(state.instruction_epoch)
                or self._active_goal is None or self._active_goal.task_id != state.task_id
                or not self._active_goal.terminal
            ):
                return
            self._pending_observation = None
            for object_id, stage in self._object_candidates.items():
                if stage in {"waiting_path", "checking_path"}:
                    self._object_candidates[object_id] = "path_wait_expired"
            if self._verification_timer is not None:
                self._verification_timer.cancel()
                self._verification_timer = None
            self.planner_status.publish(state.status)

    def _finish_target_verification(self, state: TargetVerification, outcome: str, reason: str) -> None:
        with self._verification_lock:
            if not self._verification_is_current(state):
                return
            state.state, state.reason = outcome, reason
            self._current_goal_pose = None
            self._object_candidates[state.target.object_id] = outcome
            state.sample, state.request_id = None, ""
            self._object_verifications[state.target.object_id] = state.to_dict()
            if self._verification_timer is not None:
                self._verification_timer.cancel()
                self._verification_timer = None
            self.planner_status.publish(state.status)
            self._chat("assistant", {
                "confirmed": "The candidate visually matches the requested target in two fresh observations.",
                "mismatch": "The observed candidate does not match the requested target.",
                "uncertain": "The available views are inconclusive; the target is not confirmed.",
                "timeout": "Target verification timed out; the target is not confirmed.",
                "unavailable": "Visual verification is unavailable; arrival alone does not confirm the target.",
            }[outcome], phase="target_verification")
            if outcome in {"mismatch", "uncertain"}:
                self._continue_object_search(state)

    def _continue_object_search(self, state: TargetVerification) -> None:
        """Try another freshly observed candidate, not the rejected object's memory."""
        if (
            self._verification is not state or not state.terminal
            or not self._symbolic_llm_epoch_is_current(state.instruction_epoch)
            or self._active_goal is None or not self._active_goal.terminal
            or self._active_goal.cancel_request_id
            or len(self._object_candidates) >= 3 or self._goal_resolver is None
        ):
            return
        scene, robot = self._current_scene_graph, self._current_robot_pose
        if scene is None or robot is None or self._map_sample_is_stale(scene) or self._map_sample_is_stale(robot):
            return
        grounding = self._grounding_scene()
        candidates = {str(obj["id"]) for obj in grounding["objects"]} - self._object_candidates.keys()
        if not candidates:
            self._resume_native_search(state)
            return
        try:
            result = self._goal_resolver.fast_resolve(
                state.instruction, _json.dumps(grounding),
                robot_position=dict(zip(("x", "y", "z"), map(float, self._robot_pos))),
                excluded_object_ids=set(self._object_candidates),
            )
        except Exception:
            logger.exception("Alternative target resolution failed")
            return
        object_id = str(getattr(result, "candidate_id", ""))
        if (
            getattr(result, "confidence", 0.0) >= self._fast_threshold
            and getattr(result, "action", "navigate") != "explore"
            and object_id in candidates
            and self._verification is state
            and self._symbolic_llm_epoch_is_current(state.instruction_epoch)
        ):
            self._queue_observation_goal(state.instruction, object_id, after_verification=state)
        else:
            self._resume_native_search(state)

    def _resume_native_search(self, state: TargetVerification) -> None:
        commands = self._backends.get("nav.commands") if self._backends else None
        if not callable(getattr(commands, "query_semantic_views", None)):
            return
        self._cancel_target_verification()
        self._active_goal = None
        self._current_instruction = state.instruction
        self._explore_frontier(state.instruction)

    def _retry_target_view(self, state: TargetVerification) -> None:
        if not self._verification_is_current(state):
            return
        llm = self._backends.llm_module if self._backends else None
        if getattr(getattr(llm, "client", None), "supports_vision", False) is not True:
            self._finish_target_verification(state, "unavailable", "vision_model_unavailable")
            return
        if len(state.viewpoints) >= 3:
            self._finish_target_verification(state, "uncertain", "observation_view_budget_exhausted")
            return
        if state.state != "repositioning":
            state.state = "repositioning"
            self.planner_status.publish("REOBSERVING_TARGET")
            self._chat("thinking", "The current view is inconclusive; checking another observation position.",
                       phase="target_verification")
        self._queue_observation_goal(state.instruction, state.target.object_id, after_verification=state)

    def _verification_observation(self, state: TargetVerification):
        scene, robot, image = self._current_scene_graph, self._current_robot_pose, self._observation_image
        if scene is None or robot is None or image is None:
            return None
        if self._map_sample_is_stale(scene) or self._map_sample_is_stale(robot) or self._timestamp_is_stale(image.ts):
            return None
        obj = scene.get_object_by_id(state.target.object_id)
        if obj is None or obj.ts != scene.ts or image.ts != scene.ts or robot.ts != scene.ts:
            return None
        if obj.ts <= state.arrived_at or obj.label.casefold() != state.target.label.casefold():
            return None
        position = (obj.position.x, obj.position.y, obj.position.z)
        if not all(math.isfinite(value) for value in position):
            return None
        if math.dist(position, state.target.position) > max(0.15, self._goal_republish_position_epsilon_m):
            return None
        if math.hypot(robot.x - position[0], robot.y - position[1]) > self._approach_dist + 0.5:
            return None
        bbox = image_bbox(obj.bbox_2d, image.width, image.height)
        if bbox is None:
            return None
        return obj, robot, image, bbox

    def _try_verify_target(self) -> None:
        with self._verification_lock:
            state = self._verification
            if state is not None and state.terminal:
                waiting = next((oid for oid, stage in self._object_candidates.items() if stage == "waiting_path"), None)
                if (
                    waiting is not None and self._symbolic_llm_epoch_is_current(state.instruction_epoch)
                    and self._active_goal is not None and self._active_goal.task_id == state.task_id
                    and self._active_goal.terminal and not self._active_goal.cancel_request_id
                ):
                    if _pkg().time.monotonic() >= state.deadline:
                        self._expire_alternative_preview(state)
                    else:
                        self._queue_observation_goal(state.instruction, waiting, after_verification=state)
                return
            if state is None or not self._verification_is_current(state) or state.request_id:
                return
            if _pkg().time.monotonic() >= state.deadline:
                self._expire_target_verification(state)
                return
            if state.state == "repositioning":
                if self._active_goal.terminal:
                    self._retry_target_view(state)
                return
            observation = self._verification_observation(state)
            if observation is None:
                return
            obj, robot, image, bbox = observation
            if obj.ts <= state.last_sample_ts or (state.attempts and obj.ts - state.last_sample_ts < 0.5):
                return
            try:
                sample = VerificationSample(
                    obj.ts, (obj.position.x, obj.position.y, obj.position.z),
                    (robot.x, robot.y, robot.z), bbox, image.to_bgr().data.copy(),
                )
            except (ValueError, TypeError):
                self._finish_target_verification(state, "unavailable", "invalid_observation_image")
                return
            state.state, state.reason = "checking", ""
            state.attempts += 1
            state.view_attempts += 1
            state.sample = sample
            state.last_sample_ts = sample.timestamp
            state.request_id = f"semantic-verification-{uuid.uuid4().hex}"
            _pkg().threading.Thread(
                target=self._publish_verification_request, args=(state, state.request_id, sample),
                name="semantic-verification", daemon=True,
            ).start()

    def _publish_verification_request(self, state: TargetVerification, request_id: str, sample: VerificationSample) -> None:
        try:
            messages = verification_messages(state.instruction, state.target, sample)
        except Exception:
            logger.exception("Target verification image preparation failed")
            self._finish_target_verification(state, "unavailable", "image_encoding_failed")
            return
        with self._verification_lock:
            if not self._verification_is_current(state) or state.request_id != request_id:
                return
            self.llm_request.publish(LLMRequest(
                messages=messages, request_id=request_id, temperature=0.0,
                caller="SemanticPlannerModule.target_verification",
            ))

    def _on_verification_response(self, response: LLMResponse) -> None:
        with self._verification_lock:
            state = self._verification
            if state is None or not self._verification_is_current(state) or response.request_id != state.request_id:
                return
            if _pkg().time.monotonic() >= state.deadline:
                self._expire_target_verification(state)
                return
            if response.error:
                self._finish_target_verification(state, "unavailable", "vision_model_error")
                return
            try:
                verdict, reason = parse_verdict(response.text, state.target.object_id)
            except (ValueError, TypeError):
                self._finish_target_verification(state, "unavailable", "invalid_vision_response")
                return
            sample = state.sample
            state.request_id, state.sample = "", None
            current = self._verification_observation(state)
            if current is None or current[0].ts < sample.timestamp:
                verdict, reason = "uncertain", "observation_changed_during_verification"
            state.evidence.append({
                "task_id": state.task_id, "view_index": len(state.viewpoints) - 1,
                "timestamp": sample.timestamp, "robot_position": list(sample.robot_position),
                "object_position": list(sample.position), "bbox_pixels": list(sample.bbox),
                "verdict": verdict, "reason": reason, "model": response.model,
            })
            state.reason = reason
            if verdict == "mismatch":
                self._finish_target_verification(state, "mismatch", reason)
            elif verdict == "match":
                state.confirmations += 1
                if state.confirmations >= 2:
                    self._finish_target_verification(state, "confirmed", reason)
                else:
                    state.state = "waiting"
            else:
                state.state = "waiting"
            if not state.terminal and state.view_attempts >= 3:
                self._retry_target_view(state)
            if not state.terminal:
                self._try_verify_target()

    def _on_topo_summary(self, summary: str) -> None:
        self._latest_topo_summary = summary or ""

    def _on_room_graph(self, snapshot: dict) -> None:
        if not isinstance(snapshot, dict):
            return
        self._latest_room_graph = snapshot
        if self._goal_resolver is not None and hasattr(self._goal_resolver, "set_topology_graph_snapshot"):
            self._goal_resolver.set_topology_graph_snapshot(snapshot)

    def _on_navigation_state(self, status: NavigationState) -> None:
        """Cache native state; native recovery retains ownership until failure."""
        context = (status.boot_id, status.map_id, int(status.map_content_epoch))
        previous = self._navigation_context
        if previous is not None and previous[0] == context[0] and status.sequence <= self._navigation_sequence:
            return
        self._navigation_context = context
        self._navigation_sequence = int(status.sequence)
        if previous is not None and previous != context:
            self._observation_boundary = None
            self._latest_observation_source_ts = 0.0
            self._begin_symbolic_llm_instruction_epoch()
            self._current_instruction = ""
            self._current_goal_pose = None
            self._latest_sg = None
            self._current_scene_graph = None
            self._current_robot_pose = None
            self._last_goal_publish_signature = None
            self._last_published_goal_pose = None
            self._cancel_owned_goals("semantic_navigation_context_changed")
            self._stop_visual_handoff()
            self._active_goal = None
            self.planner_status.publish("NAVIGATION_CONTEXT_CHANGED")
            return
        state = str(status.to_dict().get("lifecycle_state_name") or "")
        task = self._active_goal
        if task is None or status.active_task_id != task.task_id or task.cancel_request_id:
            return
        if task.boot_id and status.boot_id != task.boot_id:
            return

        with self._lera_lock:
            self._last_nav_state = state

    def _request_recovery(self, task: GoalExecution) -> None:
        """Recover only a failed goal owned by the current semantic instruction."""
        with self._lera_lock:
            if not self._current_instruction or task is not self._active_goal or task.state != "failed":
                return
            if self._lera_running:
                return
            task.state = "recovering"
            self._failure_count += 1
            self._lera_count += 1
            self._lera_running = True

            # Snapshot mutable state for the background thread (avoids races).
            labels: list[str] = (
                [obj.label for obj in self._current_scene_graph.objects if obj.label]
                if self._current_scene_graph
                else []
            )
            instruction = self._current_instruction
            failure_count = self._failure_count
            llm_client = getattr(self._goal_resolver, "_primary", None) if self._goal_resolver else None

        logger.info(
            "[LERa] Triggered: task=%s failure#%d instruction='%s'", task.task_id, failure_count, instruction[:40]
        )

        # Publish RECOVERING synchronously before thread launch so the UI
        # reflects the state change without waiting for the LLM call.
        self.planner_status.publish("RECOVERING")

        # Dispatch Explain+Replan to a daemon thread -never block odom chain.
        _pkg().threading.Thread(
            target=self._run_lera,
            args=(instruction, labels, failure_count, llm_client, task),
            daemon=True,
            name="lera-recovery",
        ).start()

    def _run_lera(
        self,
        instruction: str,
        labels: list[str],
        failure_count: int,
        llm_client: Any | None,
        task: GoalExecution,
    ) -> None:
        """Explain/replan off the callback thread and discard superseded results."""
        try:
            # Delay a distinct retry instead of dropping its sole terminal event.
            delay = max(0.0, self._last_lera_time + self._lera_cooldown - _pkg().time.monotonic())
            if delay:
                _pkg().threading.Event().wait(delay)
            if not self._recovery_is_current(task):
                return
            self._last_lera_time = _pkg().time.monotonic()
            if self._action_executor is not None:
                strategy = self._action_executor.lera_recover(
                    failed_action=instruction,
                    current_labels=labels,
                    original_goal=instruction,
                    failure_count=failure_count,
                    llm_client=llm_client,
                    event_loop=None,
                )
            else:
                # Rule-based fallback (mirrors ActionExecutor defaults).
                if failure_count >= 3:
                    strategy = "abort"
                elif failure_count >= 2:
                    strategy = "expand_search"
                else:
                    strategy = "retry_different_path"

            # An LLM response can arrive seconds after another instruction.
            if not self._recovery_is_current(task):
                return
            logger.info("[LERa] Strategy: %s (failure#%d)", strategy, failure_count)
            self._lera_recoveries += 1
            self._dispatch_recovery(strategy)
        except Exception:
            logger.exception("[LERa] Unexpected error in recovery thread")
            if self._recovery_is_current(task):
                self._current_instruction = ""
                self.planner_status.publish("FAILED")
        finally:
            with self._lera_lock:
                self._lera_running = False
            # A replacement can fail while the previous worker is returning.
            current = self._active_goal
            if current is not None and current is not task and current.terminal and current.state == "failed":
                self._request_recovery(current)

    def _recovery_is_current(self, task: GoalExecution) -> bool:
        return (
            task is self._active_goal
            and bool(self._current_instruction)
            and self._symbolic_llm_epoch_is_current(task.instruction_epoch)
        )

    # LERa recovery dispatch

    def _dispatch_recovery(self, strategy: str) -> None:
        """Map LERa strategy string to port actions."""
        if strategy == "retry_different_path":
            # Resolve again: a cached object pose may have expired during recovery.
            self._last_goal_publish_signature = None
            self._active_goal.state = "failed"
            self._try_resolve(self._current_instruction, self._latest_sg or "")

        elif strategy == "expand_search":
            # Ask FrontierScorer for an unexplored vantage point.
            self._active_goal.state = "failed"
            self._explore_frontier(self._current_instruction)

        elif strategy == "requery_goal":
            with self._lera_lock:
                self._requery_count += 1
                requery_count = self._requery_count
            if requery_count > 2:
                # LLM kept suggesting requery -force abort to avoid infinite loop.
                logger.warning("[LERa] requery_goal capped (%d), forcing abort", requery_count)
                self._cancel_owned_goals("lera_abort")
                self.planner_status.publish("ABORTED")
                with self._lera_lock:
                    self._failure_count = 0
                    self._requery_count = 0
                self._current_instruction = ""
                self._current_goal_pose = None
                self._last_goal_publish_signature = None
                self._last_published_goal_pose = None
            else:
                # Re-run full Fast->Slow resolution with the current scene graph.
                with self._lera_lock:
                    self._failure_count = 0
                self._last_goal_publish_signature = None
                self._active_goal.state = "failed"
                if self._latest_sg and self._current_instruction:
                    self._try_resolve(self._current_instruction, self._latest_sg)
                else:
                    self.planner_status.publish("FAILED")

        elif strategy == "abort":
            self._cancel_owned_goals("lera_abort")
            self.planner_status.publish("ABORTED")
            self._failure_count = 0
            self._current_instruction = ""
            self._current_goal_pose = None
            self._last_goal_publish_signature = None
            self._last_published_goal_pose = None

        else:
            logger.warning("[LERa] Unknown strategy '%s', defaulting to abort", strategy)
            self._dispatch_recovery("abort")
