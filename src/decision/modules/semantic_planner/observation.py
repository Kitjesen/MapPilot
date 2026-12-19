"""SemanticPlannerModule mixin: observation."""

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
from decision.semantic_navigation.metacognition import is_spatial_failure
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

from .grounding import _GroundingMixin

logger = logging.getLogger("decision.modules.semantic_planner")
SEMANTIC_PLANNER_MAP_FRAME_ID = map_frame_id()


def _pkg() -> Any:
    return sys.modules[__package__]


_LAZY_SG_UNSET = object()


class _ObservationMixin(_GroundingMixin):
    @property
    def _latest_sg(self) -> str | None:
        val = getattr(self, "_latest_sg_value", None)
        if val is _LAZY_SG_UNSET:
            sg = getattr(self, "_current_scene_graph", None)
            if sg is None:
                self._latest_sg_value = None
                return None
            val = sg.to_json() if hasattr(sg, "to_json") else str(sg)
            self._latest_sg_value = val
        return val

    @_latest_sg.setter
    def _latest_sg(self, value: str | None) -> None:
        self._latest_sg_value = value
    def _on_observation(self, observation: SemanticObservation) -> None:
        """Use one perception snapshot, including immediate source invalidation."""
        if observation.product_session_id != self._product_session_id:
            return
        if observation.sequence <= self._latest_observation_sequence:
            return
        self._latest_observation_sequence = observation.sequence
        boundary = (observation.source_generation, observation.map_id, observation.content_epoch)
        context = self._navigation_context
        if context is not None and boundary[1:] != context[1:]:
            return
        if observation.status in {"positive", "negative"} and (
            self._timestamp_is_stale(observation.source_ts)
            or (boundary == self._observation_boundary
                and observation.source_ts <= self._latest_observation_source_ts)
        ):
            return
        if self._observation_boundary is not None and boundary != self._observation_boundary:
            self._invalidate_object_context(observation.reason or "perception_context_changed")
            self._latest_observation_source_ts = 0.0
        self._observation_boundary = boundary
        scene, pose, image = observation.scene_graph, observation.robot_pose, observation.image
        if (
            observation.status not in {"positive", "negative"}
            or (not observation.map_id and not self._allow_live_mapless)
            or scene is None or pose is None or image is None
            or (scene.map_id, scene.content_epoch) != boundary[1:]
            or scene.ts != observation.source_ts or pose.ts != scene.ts or image.ts != scene.ts
        ):
            self._clear_observation()
            self._pending_observation = None
            with self._verification_lock:
                state = self._verification
                if state is not None and not state.terminal:
                    state.request_id, state.sample, state.confirmations = "", None, 0
                    if state.state == "checking":
                        state.state = "waiting"
            if self._current_instruction:
                self.planner_status.publish("WAITING_FOR_FRESH_OBSERVATION")
            return
        self._latest_observation_source_ts = observation.source_ts
        # The scene callback may resolve or verify a target; install its image
        # and capture-time pose first, never values from another publication.
        self._observation_image = image
        self._latest_observation = observation
        self._latest_observation_rx_mono = float(_pkg().time.monotonic())
        self._on_robot_pose(pose)
        self._on_scene_graph(scene)

    def _clear_observation(self) -> None:
        self._latest_observation = None
        self._latest_observation_rx_mono = 0.0
        self._observation_image = None
        self._current_robot_pose = None
        self._robot_pos = None
        self._current_scene_graph = None
        self._latest_sg = None

    def _invalidate_object_context(self, reason: str) -> None:
        self._clear_observation()
        # Named-place tasks and Follow have their own context/lifecycle owner.
        verifying = self._verification is not None and not self._verification.terminal
        searching = self._pending_observation is not None or any(
            stage in {"checking_path", "waiting_path"} for stage in self._object_candidates.values()
        )
        if not self._current_instruction and not verifying and not searching:
            return
        owner = self._instruction_owner
        self._scene_memory.interrupt_attempt(self._attempt_id, reason)
        self._begin_symbolic_llm_instruction_epoch()
        self._instruction_owner = owner
        self._instruction_failure = reason
        self._current_instruction = ""
        self._current_goal_pose = None
        self._last_goal_publish_signature = None
        self._last_published_goal_pose = None
        self._cancel_owned_goals(reason)
        self._stop_visual_handoff()
        self._active_goal = None
        self.planner_status.publish("PERCEPTION_CONTEXT_CHANGED")

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        """Scene graph update ->cache + re-resolve if active instruction."""
        if self._map_sample_is_stale(sg):
            self._latest_sg = None
            self._current_scene_graph = None
            if self._current_instruction:
                self.planner_status.publish("WAITING_FOR_FRESH_SCENE_GRAPH")
            return
        self._current_scene_graph = sg  # keep object for LERa label extraction
        # Defer sg.to_json() until an explicit string reader accesses _latest_sg.
        self._latest_sg_value = _LAZY_SG_UNSET
        observation = self._latest_observation
        if (self._visual_search and observation is not None and observation.scene_graph is sg
                and self._current_robot_pose is observation.robot_pose):
            # A new view can contradict the very landmark the resolver is about to use.
            self.record_view_snapshot(observation)
        self._try_verify_target()
        if self._visual_search:
            self._maybe_trigger_midroute_visual_check()

        if (
            self._current_instruction
            and (self._goal_resolver is not None or self._visual_search)
            and not self._has_symbolic_llm_pending()
        ):
            self._try_resolve(self._current_instruction, "")

    def _on_robot_pose(self, pose: PoseStamped) -> None:
        if self._map_sample_is_stale(pose) or not all(math.isfinite(float(v)) for v in (pose.x, pose.y, pose.z)):
            self._current_robot_pose = None
            self._robot_pos = None
            return
        self._current_robot_pose = pose
        self._robot_pos = (pose.x, pose.y, pose.z)
        self._step_execution_critic(
            pose,
            instruction=self._current_instruction or (self._search.instruction if self._search is not None else ""),
        )

    def _goal_pose_within_republish_hysteresis(
        self,
        previous: PoseStamped,
        current: PoseStamped,
    ) -> bool:
        dx = float(current.x) - float(previous.x)
        dy = float(current.y) - float(previous.y)
        dz = float(current.z) - float(previous.z)
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        if not math.isfinite(distance):
            return False
        if distance > self._goal_republish_position_epsilon_m:
            return False
        yaw_delta = self._wrap_angle_delta_rad(float(current.yaw), float(previous.yaw))
        return yaw_delta <= self._goal_republish_yaw_epsilon_rad

    def _goal_updates_suspended(self) -> bool:
        verification = self._verification
        if (
            verification is not None
            and verification.state in {"confirmed", "timeout", "unavailable"}
            and self._symbolic_llm_epoch_is_current(verification.instruction_epoch)
        ):
            return True
        task = self._active_goal
        return task is not None and (
            task.state in {"unconfirmed", "cancel_requested", "recovering", "paused"}
            or (not task.terminal and self._last_nav_state in {"RECOVERING", "PAUSED"})
        )

    def _publish_goal_pose_once(
        self, instruction: str, pose: PoseStamped, *, purpose: str = "object", target: ObjectTarget | None = None,
    ) -> bool:
        if self._goal_updates_suspended():
            return False
        signature = (instruction, str(pose.frame_id or ""), purpose, target.object_id if target else "")
        self._current_goal_pose = pose
        if (
            signature == self._last_goal_publish_signature
            and self._last_published_goal_pose is not None
            and self._goal_pose_within_republish_hysteresis(
                self._last_published_goal_pose,
                pose,
            )
        ):
            return False
        self._last_goal_publish_signature = signature
        self._last_published_goal_pose = pose
        self.planner_status.publish({"object": "RESOLVED", "memory": "VECTOR_MEMORY", "frontier": "EXPLORING"}[purpose])
        task = self._dispatch_navigation_goal(pose, instruction=instruction, purpose=purpose, target=target)
        return task.state in {"dispatching", "accepted", "planning", "path_active", "paused"}

    def _dispatch_navigation_goal(
        self, pose: PoseStamped, *, instruction: str, purpose: str, target: ObjectTarget | None = None,
        verification: TargetVerification | None = None, snapshot_id: str = "",
    ) -> GoalExecution:
        self._stop_visual_handoff()
        task = GoalExecution(
            task_id=f"semantic-task-{uuid.uuid4().hex}",
            request_id=f"semantic-goal-{uuid.uuid4().hex}",
            instruction_epoch=self._symbolic_llm_instruction_epoch,
            instruction=instruction,
            purpose=purpose,
            pose=pose,
            target=target,
            verification=verification,
            attempt_id=self._attempt_id,
        )
        if verification is not None:
            verification.task_id = task.task_id
            verification.viewpoints.append((pose.x, pose.y, pose.z))
        elif self._verification is not None and self._verification.terminal:
            self._cancel_target_verification()
        self._navigation_goals[task.task_id] = task
        self._active_goal = task
        self._last_nav_state = ""
        self._scene_memory.record_action(
            task.attempt_id, "dispatched", purpose=purpose, task_id=task.task_id, request_id=task.request_id,
            pose=[pose.x, pose.y, pose.z, pose.yaw], snapshot_id=snapshot_id,
            site=target.site if target else "", object_id=target.object_id if target else "",
        )
        self.nav_command.publish(_json.dumps({
            "action": "goto", "task_id": task.task_id, "request_id": task.request_id,
            "source": "semantic", "frame_id": pose.frame_id,
            "x": float(pose.x), "y": float(pose.y), "z": float(pose.z), "yaw": float(pose.yaw),
            # A new view must not be accepted inside the previous view's radius.
            **({"acceptance_radius_m": 0.15} if verification is not None else {}),
            **({"continue_motion": True} if (verification is not None or purpose == "object" or (purpose == "search" and self._visual_search)) else {}),
        }))
        return task

    def _cancel_owned_goals(self, reason: str) -> None:
        for task in tuple(self._navigation_goals.values()):
            if task.terminal or task.cancel_request_id:
                continue
            task.cancel_request_id = f"semantic-cancel-{uuid.uuid4().hex}"
            task.state = "cancel_requested"
            self.nav_command.publish(_json.dumps({
                "action": "cancel", "task_id": task.task_id,
                "request_id": task.cancel_request_id, "reason": reason,
            }))

    def _on_goal_status(self, status: dict) -> None:
        task = self._navigation_goals.get(str(status.get("task_id") or ""))
        if (task is None and status.get("action") in {"goal", "goal_pose"}
                and status.get("accepted") is True and not status.get("replay")
                and isinstance(status.get("target"), dict)):
            # Operator/API goals use the same GoalService, but do not enter the
            # semantic instruction port. Invalidate pending model work here.
            with self._instruction_lock:
                self._replace_instruction()
                self.planner_status.publish("SUPERSEDED")
            return
        if task is None or task.terminal:
            return
        request_id = str(status.get("request_id") or "")
        if request_id == task.cancel_request_id:
            # A cancel ACK is admission, not proof that motion has ended.
            if task is self._active_goal:
                self.planner_status.publish("CANCELLING" if status.get("accepted") is True else "CANCEL_UNCONFIRMED")
            return
        if request_id != task.request_id or task.cancel_request_id:
            return
        # Native lifecycle evidence can arrive before its synchronous ACK.
        if task.sequence:
            return
        task.reason = str(status.get("reason") or status.get("message") or "")
        if status.get("admission_unconfirmed") is True:
            task.state = "unconfirmed"
        elif status.get("accepted") is True:
            task.state = "accepted"
        else:
            task.state = "rejected"
            task.terminal = True
            self._navigation_goals.pop(task.task_id, None)
            if task is self._active_goal:
                self._current_instruction = ""
                self._cancel_owned_goals("semantic_replacement_rejected")
        self._scene_memory.record_action(task.attempt_id, task.state, task_id=task.task_id, reason=task.reason)
        if task is self._active_goal:
            self.planner_status.publish(f"NAVIGATION_{task.state.upper()}")
            if task.verification is not None and task.state in {"rejected", "unconfirmed"}:
                self._finish_target_verification(task.verification, "unavailable", f"observation_goal_{task.state}")
                if not task.terminal:
                    self._cancel_owned_goals("semantic_observation_admission_unconfirmed")

    def _on_navigation_goal_status(self, status: NavigationGoalStatus) -> None:
        # GoalService has validated this event against the admitted task ledger.
        task = self._navigation_goals.get(status.task_id)
        if task is None or task.terminal or status.frame_id != task.pose.frame_id:
            return
        if task.boot_id and status.boot_id != task.boot_id:
            return
        if int(status.sequence) <= task.sequence:
            return
        task.boot_id = status.boot_id
        task.sequence = int(status.sequence)
        task.reason = status.reason
        task.state = str(status.to_dict()["state_name"]).lower()
        task.terminal = status.terminal
        if status.terminal:
            self._navigation_goals.pop(task.task_id, None)
            self._scene_memory.record_action(
                task.attempt_id, task.state, task_id=task.task_id, reason=task.reason, timestamp=float(status.ts),
            )
        if task is not self._active_goal or not self._symbolic_llm_epoch_is_current(task.instruction_epoch):
            return
        if task.cancel_request_id and not status.terminal:
            task.state = "cancel_requested"
            return
        if task.verification is not None and task.verification.terminal:
            self.planner_status.publish(task.verification.status)
            return
        if task.purpose == "search" and self._search is not None and status.terminal:
            self._finish_search_move(task, status)
            return
        if int(status.state) == int(NavigationGoalState.REACHED):
            self._current_instruction = ""
            self._current_goal_pose = None
            if task.target is not None:
                self._failed_approach_poses.pop(task.target.object_id, None)
            if task.purpose == "object" and task.target is not None and not task.cancel_request_id:
                self._start_target_verification(task, float(status.ts))
            else:
                self.planner_status.publish("COMPLETED" if task.purpose == "place" else "TARGET_VERIFICATION_REQUIRED")
        elif int(status.state) == int(NavigationGoalState.CANCELLED):
            self._begin_symbolic_llm_instruction_epoch()
            self._current_instruction = ""
            self._current_goal_pose = None
            self.planner_status.publish("CANCELLED")
        elif int(status.state) == int(NavigationGoalState.FAILED):
            fail_reason = str(status.reason or "nav_failed")
            if is_spatial_failure(fail_reason):
                self.metacognition.record_failure(
                    (float(task.pose.x), float(task.pose.y)),
                    ts=float(status.ts) if float(status.ts or 0.0) > 0.0 else self._active_clock_ts(),
                    reason=fail_reason,
                    site=task.target.site if task.target is not None else "",
                )
            self.planner_status.publish("NAVIGATION_FAILED")
            if task.verification is not None:
                self._finish_target_verification(task.verification, "uncertain", "observation_navigation_failed")
            elif task.cancel_request_id:
                self._current_instruction = ""
                self._current_goal_pose = None
            elif (
                self._visual_search
                and task.purpose == "object"
                and task.target is not None
                and task.target.object_id in self._visual_grounded_targets
            ):
                if str(status.reason or "") in {"no_path", "motion_blocked", "execution_grid_path_blocked"}:
                    failed = self._failed_approach_poses.setdefault(task.target.object_id, [])
                    failed.append((float(task.pose.x), float(task.pose.y)))
                    if len(failed) <= 2:
                        self._active_goal = None
                        self._current_goal_pose = None
                        self._current_instruction = self._current_instruction or task.instruction
                        self._observation_retry_after = 0.0
                        self._queue_observation_goal(self._current_instruction, task.target.object_id)
                        if self._pending_observation is not None or self._active_goal is not None:
                            return
                self._object_candidates[task.target.object_id] = "path_blocked"
                self._failed_approach_poses.pop(task.target.object_id, None)
                pos = task.target.position
                robot = self._current_robot_pose
                if robot is not None:
                    az = math.atan2(float(robot.y) - float(pos[1]), float(robot.x) - float(pos[0]))
                    self._visual_demoted_targets.append((pos, az, _pkg().time.monotonic() + 6.0))
                else:
                    self._visual_rejected_positions.append(pos)
                self._active_goal = None
                self._current_goal_pose = None
                self._current_instruction = self._current_instruction or task.instruction
                self._explore_frontier(self._current_instruction)
            elif task.purpose != "place":
                self._request_recovery(task)
        else:
            self.planner_status.publish(f"NAVIGATION_{task.state.upper()}")
