"""SemanticPlannerModule mixin: verification."""

from __future__ import annotations

import json as _json
import logging
import math
import os
import re
import sys
import threading
import uuid
from collections.abc import Mapping
from types import SimpleNamespace
from typing import Any

from decision.modules.llm import LLMRequest, LLMResponse
from decision.semantic_navigation._rust_kernels import get_vision_fn
from decision.semantic_navigation.active_viewpoints import propose_nbv_verification_pose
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
from decision.semantic_navigation.route_review import (
    RouteReviewVerdict,
    fallback_route_review,
    parse_route_review,
    route_review_messages,
)
from decision.semantic_navigation.scene_memory import (
    _label_matches_query,
    _region_crop_bgr,
    _region_extent,
)
from decision.semantic_navigation.search import SearchHistory, camera_view
from decision.semantic_navigation.verification import (
    TargetVerification,
    VerificationSample,
    image_bbox,
    parse_verdict,
    verification_messages,
)
from decision.semantic_navigation.visual_grounding import (
    _foreground_cluster_mask,
    bbox_depth_quality,
    project_target_to_bbox,
)
from memory.spatial.identity import (
    bhattacharyya_sim,
    extent_compatibility,
    extract_crop_patches,
    extract_lab_hist,
    patch_mnn_score,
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
_DepthContext = tuple[float, "np.ndarray", float]


def _pkg() -> Any:
    return sys.modules[__package__]


class _VerificationMixin(_GroundingMixin):
    _object_verifications: dict[str, dict]
    _verification_timeout_s: float
    _failure_count: int
    _lera_lock: threading.Lock
    _lera_count: int

    def _cancel_target_verification(self) -> None:
        with self._instruction_lock:
            with self._verification_lock:
                if self._verification is not None and not self._verification.terminal:
                    self._verification.state = "cancelled"
                    self._verification.reason = "instruction_or_context_changed"
                    self._verification.sample = None
                    self._verification.request_id = ""
                self._close_in_pending = ""
                self._close_in_active = None
                self._verification = None
                if self._verification_timer is not None:
                    self._verification_timer.cancel()
                    self._verification_timer = None

    def _close_in_match(self, state: TargetVerification, task_id: str | None = None) -> tuple[str, TargetVerification, str] | None:
        entry = getattr(self, "_close_in_active", None)
        if not entry or entry[1] is not state:
            return None
        if task_id is not None and entry[0] != task_id:
            return None
        return entry

    def _close_in_preview_ok(self, plan: Any, cur_d: float) -> bool:
        if not isinstance(plan, Mapping):
            return False
        if (
            plan.get("feasible") is not True
            or plan.get("start_valid") is not True
            or plan.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID
            or not plan.get("path")
        ):
            return False
        pts = plan["path"]
        if len(pts) >= 2:
            if isinstance(pts[0], Mapping) and "x" in pts[0] and "y" in pts[0]:
                plen = sum(
                    math.hypot(float(pts[i]["x"]) - float(pts[i - 1]["x"]), float(pts[i]["y"]) - float(pts[i - 1]["y"]))
                    for i in range(1, len(pts))
                )
            elif isinstance(pts[0], (list, tuple)) and len(pts[0]) >= 2:
                plen = sum(
                    math.hypot(float(pts[i][0]) - float(pts[i - 1][0]), float(pts[i][1]) - float(pts[i - 1][1]))
                    for i in range(1, len(pts))
                )
            else:
                plen = 0.0
            if plen > max(2.5, cur_d + 1.0):
                return False
        return True

    def _close_in_approach_limit(self) -> float:
        return max(0.35, float(getattr(self, "_approach_dist", 1.5) or 1.5))

    def _close_in_target_dist(self, state: TargetVerification) -> float | None:
        robot = self._current_robot_pose
        tx, ty = float(state.target.position[0]), float(state.target.position[1])
        if robot is None or not all(math.isfinite(v) for v in (float(robot.x), float(robot.y), tx, ty)):
            return None
        return math.hypot(float(robot.x) - tx, float(robot.y) - ty)

    def _maybe_start_close_in(self, state: TargetVerification, reason: str) -> bool:
        # Never finalize visual confirmation beyond approach_dist; finish failed if close-in cannot run.
        if not self._visual_search or state.target.object_id not in self._visual_grounded_targets:
            return False
        approach_limit = self._close_in_approach_limit()
        cur_d = self._close_in_target_dist(state)
        if cur_d is not None and cur_d <= approach_limit:
            return False
        if getattr(self, "_close_in_done_for", "") == state.task_id:
            self._finish_target_verification(state, "uncertain", "close_in_distance_exceeded")
            return True
        if getattr(self, "_close_in_pending", "") or getattr(self, "_close_in_active", None) is not None:
            return True
        if cur_d is None:
            self._finish_target_verification(state, "unavailable", "close_in_pose_unavailable")
            return True
        commands = self._backends.get("nav.commands") if self._backends else None
        preview = getattr(commands, "preview_plan", None)
        if not callable(preview):
            self._finish_target_verification(state, "unavailable", "close_in_preview_unavailable")
            return True
        robot = self._current_robot_pose
        assert robot is not None
        self._close_in_done_for = state.task_id
        self._close_in_pending = state.task_id
        state.state = "waiting"
        state.reason = reason
        _pkg().threading.Thread(
            target=self._run_close_in,
            args=(state, reason, (float(robot.x), float(robot.y), float(robot.z), str(robot.frame_id or SEMANTIC_PLANNER_MAP_FRAME_ID)), cur_d, preview),
            daemon=True,
            name="semantic-close-in",
        ).start()
        return True

    def _run_close_in(
        self,
        state: TargetVerification,
        reason: str,
        robot_xyzf: tuple[float, float, float, str],
        cur_d: float,
        preview: Any,
    ) -> None:
        rx, ry, rz, frame_id = robot_xyzf
        tx, ty = float(state.target.position[0]), float(state.target.position[1])
        ux, uy = (rx - tx) / cur_d, (ry - ty) / cur_d
        approach_limit = self._close_in_approach_limit()
        radii = (
            (1.18, 1.28, 1.35, 1.45)
            if approach_limit >= 1.45
            else (round(approach_limit * 0.78, 3), round(approach_limit * 0.88, 3))
        )
        chosen: PoseStamped | None = None
        for radius_m in radii:
            if radius_m > approach_limit or radius_m >= cur_d - 0.12:
                continue
            px, py = tx + radius_m * ux, ty + radius_m * uy
            try:
                plan = preview(px, py, rz)
            except Exception:
                logger.debug("Close-in preview failed at r=%.2f", radius_m, exc_info=True)
                continue
            if self._close_in_preview_ok(plan, cur_d):
                chosen = PoseStamped(
                    Pose(Vector3(px, py, rz), Quaternion.from_yaw(math.atan2(ty - py, tx - px))),
                    frame_id=frame_id,
                    ts=_pkg().time.time(),
                )
                break
        with self._instruction_lock:
            with self._verification_lock:
                if getattr(self, "_close_in_pending", "") == state.task_id:
                    self._close_in_pending = ""
                if (
                    self._verification is not state
                    or state.terminal
                    or not self._symbolic_llm_epoch_is_current(state.instruction_epoch)
                ):
                    return
                cur_now = self._close_in_target_dist(state)
                if chosen is None:
                    if cur_now is not None and cur_now <= approach_limit:
                        self._finish_target_verification(state, "confirmed", reason)
                    else:
                        self._finish_target_verification(state, "uncertain", "close_in_no_feasible_path")
                    return
                self._current_goal_pose = chosen
                task = self._dispatch_navigation_goal(
                    chosen,
                    instruction=state.instruction,
                    purpose="object",
                    target=state.target,
                    verification=state,
                )
                if task is None or task.state == "rejected":
                    if cur_now is not None and cur_now <= approach_limit:
                        self._finish_target_verification(state, "confirmed", reason)
                    else:
                        self._finish_target_verification(state, "unavailable", "close_in_goal_rejected")
                    return
                self._close_in_done_for = task.task_id
                self._close_in_active = (task.task_id, state, reason)

    def _verification_goal(self, state: TargetVerification) -> GoalExecution | None:
        goal = self._active_goal
        if (self._verification is state and not state.terminal
                and state.instruction_epoch == self._symbolic_llm_instruction_epoch
                and goal is not None and goal.task_id == state.task_id):
            return goal
        return None

    def _start_target_verification(self, task: GoalExecution, arrived_at: float) -> None:
        with self._instruction_lock:
            state = task.verification
            close_in = self._close_in_match(state, task.task_id) if state is not None else None
            if close_in is not None:
                self._close_in_active = None
                cur_now = self._close_in_target_dist(state)
                if cur_now is not None and cur_now <= self._close_in_approach_limit():
                    self._finish_target_verification(state, "confirmed", close_in[2])
                elif cur_now is None:
                    self._finish_target_verification(state, "unavailable", "close_in_pose_unavailable")
                else:
                    self._finish_target_verification(state, "uncertain", "close_in_distance_exceeded")
                return
            if state is not None and self._verification_goal(state) is not None:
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
                if not self._verification_backend_available(state):
                    self._finish_target_verification(state, "unavailable", "vision_model_unavailable")
                    return
                self.planner_status.publish("VERIFYING_TARGET")
                self._chat("thinking", "Reached the observation position; checking the requested object.", phase="target_verification")
                self._verification_timer = _pkg().threading.Timer(
                    self._verification_timeout_s, self._expire_target_verification, args=(state,),
                )
                self._verification_timer.daemon = True
                self._verification_timer.start()

    def _verification_backend_available(self, state: TargetVerification) -> bool:
        llm = self._backends.llm_module if self._backends else None
        client = getattr(llm, "client", None)
        if getattr(client, "supports_vision", False) is True:
            return True
        return self._fast_vision is not None and (
            self._visual_search or state.target.object_id in self._visual_grounded_targets
        )

    def _record_visual_demotion(self, state: TargetVerification, *, ttl_s: float = 25.0) -> None:
        if not (self._visual_search and state.target.object_id in self._visual_grounded_targets):
            return
        tx, ty, _ = state.target.position
        poses = state.viewpoints or ([self._robot_pos] if self._robot_pos is not None else ())
        for vp in poses:
            az = math.atan2(float(vp[1]) - float(ty), float(vp[0]) - float(tx))
            self._add_visual_demotion(state.target.position, az, ttl_s=ttl_s)

    def _expire_target_verification(self, state: TargetVerification) -> None:
        resume_search = False
        with self._instruction_lock:
            with self._verification_lock:
                if self._verification_goal(state) is None:
                    return
                self._pending_observation = None
                close_in = self._close_in_match(state)
                pending_close = getattr(self, "_close_in_pending", "") == state.task_id
                if close_in is not None:
                    self._close_in_active = None
                if pending_close:
                    self._close_in_pending = ""
                resume_search = self._visual_search and state.target.object_id in self._visual_grounded_targets
                if resume_search:
                    self._record_visual_demotion(state)
                timeout_reason = (
                    "close_in_verification_timeout"
                    if (close_in is not None or pending_close)
                    else "verification_deadline_exceeded"
                )
                self._cancel_owned_goals(
                    "semantic_close_in_timeout" if close_in is not None else "semantic_verification_timeout"
                )
                self._finish_target_verification(state, "timeout", timeout_reason)
            if resume_search:
                self._resume_native_search(state)

    def _expire_alternative_preview(self, state: TargetVerification) -> None:
        with self._instruction_lock:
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
        with self._instruction_lock:
            with self._verification_lock:
                close_in = self._close_in_match(state)
                if close_in is not None and outcome != "waiting":
                    self._close_in_active = None
                if self._verification_goal(state) is None:
                    return
                state.reason = reason
                self._current_goal_pose = None
                self._object_candidates[state.target.object_id] = outcome
                state.sample, state.request_id = None, ""
                if outcome in {"mismatch", "uncertain"} and self._visual_search and state.target.object_id in self._visual_grounded_targets:
                    if outcome == "mismatch":
                        self._visual_rejected_positions.append(state.target.position)
                        self._ensure_frontier_state()
                        self._metacognition.add_taboo(
                            (state.target.position[0], state.target.position[1]),
                            ts=_pkg().time.time(),
                            kind="target_mismatch",
                            reason=reason,
                        )
                        zone_fn = getattr(self._scene_memory, "_nearest_observed_zone", None)
                        prev_field = getattr(self._scene_memory, "_prevalence", None)
                        if callable(zone_fn) and prev_field is not None:
                            zid = zone_fn(state.target.position[0], state.target.position[1], max_dist_m=6.0)
                            if zid:
                                prev_field.record_observation(
                                    zid, "unknown", (), ts=_pkg().time.time(), coverage=1.0,
                                    cleared_labels=(state.target.label,),
                                )
                    else:
                        ttl_s = 45.0 if str(reason or "").startswith("glass_dropout") else 25.0
                        self._record_visual_demotion(state, ttl_s=ttl_s)
                        if str(reason or "").startswith("glass_dropout") and state.sample is not None:
                            self._ensure_frontier_state()
                            self._metacognition.add_taboo(
                                (float(state.sample.robot_position[0]), float(state.sample.robot_position[1])),
                                ts=_pkg().time.time(),
                                kind="glass_viewpoint",
                                reason=reason,
                            )
                state.state = outcome
                self._scene_memory.record_action(
                    self._attempt_id, outcome, task_id=state.task_id, site=state.target.site,
                    reason=reason, confirmations=state.confirmations,
                )
                if outcome == "confirmed":
                    self._attempt_id = ""
                self._object_verifications[state.target.object_id] = state.to_dict()
                if self._verification_timer is not None:
                    self._verification_timer.cancel()
                    self._verification_timer = None
                self._chat("assistant", {
                    "confirmed": "The candidate visually matches the requested target in two fresh observations.",
                    "mismatch": "The observed candidate does not match the requested target.",
                    "uncertain": "The available views are inconclusive; the target is not confirmed.",
                    "timeout": "Target verification timed out; the target is not confirmed.",
                    "unavailable": "Visual verification is unavailable; arrival alone does not confirm the target.",
                }[outcome], phase="target_verification")
                if outcome in {"mismatch", "uncertain"}:
                    self._continue_object_search(state)
                if self._verification is state and state.terminal and self._pending_observation is None:
                    self.planner_status.publish(state.status)

    def _continue_object_search(self, state: TargetVerification) -> None:
        """Prefer a fresh match, then a distinct site observed alongside the rejected target."""
        max_candidates = self._max_visual_candidates if self._visual_search else 3
        is_visual_target = self._visual_search and state.target.object_id in self._visual_grounded_targets
        if (
            self._verification is not state or not state.terminal
            or not self._symbolic_llm_epoch_is_current(state.instruction_epoch)
            or (self._active_goal is not None and (not self._active_goal.terminal or bool(self._active_goal.cancel_request_id)))
            or (self._active_goal is None and not is_visual_target)
            or len(self._object_candidates) >= max_candidates
            or (self._goal_resolver is None and not self._visual_search)
        ):
            return
        if self._target_reference:
            self._resume_native_search(state)
            return
        if is_visual_target:
            pending_visual = self._pending_visual_target()
            if pending_visual is not None:
                self._queue_observation_goal(state.instruction, pending_visual.object_id, after_verification=state)
                return
        scene, robot = self._current_scene_graph, self._current_robot_pose
        if scene is None or robot is None or self._map_sample_is_stale(scene) or self._map_sample_is_stale(robot):
            if self._visual_search:
                self._resume_native_search(state)
            return
        grounding = self._grounding_scene(scene)
        excluded = set(self._object_candidates)
        retry_site = state.state == "mismatch" and bool(state.target.site)
        if retry_site:
            # A memory target and a live detection can have different IDs for the same site.
            excluded.update(n.track for n in self._scene_memory.nodes
                            if n.site == state.target.site and n.track and n.last_seen == scene.ts)
        candidates = {str(obj["id"]) for obj in grounding["objects"]} - excluded
        if candidates and self._goal_resolver is not None:
            try:
                result = self._goal_resolver.fast_resolve(
                    state.instruction, _json.dumps(grounding),
                    robot_position=(
                        dict(zip(("x", "y", "z"), map(float, self._robot_pos)))
                        if self._robot_pos is not None
                        else None
                    ),
                    excluded_object_ids=excluded,
                )
            except Exception:
                logger.exception("Alternative target resolution failed")
                return
            if self._verification is not state or not self._symbolic_llm_epoch_is_current(state.instruction_epoch):
                return
            object_id = str(getattr(result, "candidate_id", ""))
            if (getattr(result, "confidence", 0.0) >= self._fast_threshold
                    and getattr(result, "action", "navigate") != "explore" and object_id in candidates):
                self._queue_observation_goal(state.instruction, object_id, after_verification=state)
                return
        if retry_site and self._recall_landmark(state.instruction, after_verification=state):
            return
        self._resume_native_search(state)

    def _resume_native_search(self, state: TargetVerification) -> None:
        commands = self._backends.get("nav.commands") if self._backends else None
        if not callable(getattr(commands, "query_semantic_views", None)):
            return
        self._cancel_target_verification()
        self._active_goal = None
        self._current_instruction = state.instruction
        if self._search is not None:
            self._search.pending = False
            self._search.retry_after = 0.0
        self._explore_frontier(state.instruction)

    def _retry_target_view(self, state: TargetVerification) -> None:
        if self._verification_goal(state) is None:
            return
        if not self._verification_backend_available(state):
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
        if obj is None:
            if self._visual_search and state.target.object_id in self._visual_grounded_targets:
                obs = self._latest_observation
                if obs is None or image.ts != scene.ts or robot.ts != scene.ts:
                    return None
                if float(scene.ts) <= state.arrived_at:
                    return None
                position = state.target.position
                if not all(math.isfinite(value) for value in position):
                    return None
                if math.hypot(robot.x - position[0], robot.y - position[1]) > max(
                    self._approach_dist + 1.85,
                    self._active_target_standoff_m + 1.0,
                ):
                    return None
                boxes = []
                if self._target_reference:
                    boxes = [
                        box for detection in obs.detections
                        if _label_matches_query(detection.label, state.target.label)
                        and (box := image_bbox(detection.bbox_2d, image.width, image.height))
                    ]
                bbox = project_target_to_bbox(
                    position, obs.map_from_camera, obs.camera_info, half_extent_m=0.70, detections=boxes,
                )
                if bbox is None:
                    return None
                obj_proxy = SimpleNamespace(
                    ts=float(scene.ts),
                    position=Vector3(float(position[0]), float(position[1]), float(position[2])),
                    label=state.target.label,
                )
                return obj_proxy, robot, image, bbox
            return None
        if obj.position is None or obj.ts != scene.ts or image.ts != scene.ts or robot.ts != scene.ts:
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
        with self._instruction_lock:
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
                if state is None:
                    return
                goal = self._verification_goal(state)
                if goal is None:
                    return
                # A newer frame can retire the site while the previous image is still under review.
                if state.target.site and not self._scene_memory.has_site(state.target.site):
                    self._finish_target_verification(state, "uncertain", "target_site_no_longer_supported")
                    return
                if state.request_id:
                    return
                if getattr(self, "_close_in_pending", "") or getattr(self, "_close_in_active", None) is not None:
                    return
                if _pkg().time.monotonic() >= state.deadline:
                    self._expire_target_verification(state)
                    return
                if state.state == "repositioning":
                    if goal.terminal and self._pending_observation is None:
                        self._retry_target_view(state)
                    return
                observation = self._verification_observation(state)
                if observation is None:
                    if (
                        self._visual_search
                        and state.target.object_id in self._visual_grounded_targets
                        and state.state == "waiting"
                        and self._latest_observation is not None
                        and float(self._latest_observation.source_ts) >= state.arrived_at + 1.5
                    ):
                        self._retry_target_view(state)
                    return
                obj, robot, image, bbox = observation
                min_gap_s = float(getattr(self, "_verification_min_interval_s", 0.5))
                if obj.ts <= state.last_sample_ts or (state.attempts and min_gap_s > 0.0 and obj.ts - state.last_sample_ts < min_gap_s):
                    return
                try:
                    bgr = image.to_bgr().data.copy()
                    snap = None
                    if self._visual_search:
                        obs_for_snap = (
                            self._latest_observation
                            if (self._latest_observation is not None
                                and float(self._latest_observation.source_ts) == float(obj.ts))
                            else None
                        )
                        snap = self._scene_memory.record_snapshot(
                            bgr, robot.x, robot.y, robot.z, robot.yaw,
                            ts=obj.ts, sequence=self._latest_observation_sequence,
                            verification={"task_id": state.task_id, "target": state.target.label},
                            **self._snapshot_rgbd_kwargs(obs_for_snap, None, bgr.shape[:2]),
                        )
                    live_site = ""
                    if snap is not None and snap.regions:
                        live_site = next((r.site for r in snap.regions if r.box == bbox), "")
                        if not live_site and state.target.site:
                            live_site = next(
                                (r.site for r in snap.regions
                                 if r.site == state.target.site and _label_matches_query(r.target.label, state.target.label)),
                                "",
                            )
                    sample = VerificationSample(
                        obj.ts, (obj.position.x, obj.position.y, obj.position.z),
                        (robot.x, robot.y, robot.z), bbox, bgr, snap.snapshot_id if snap else "",
                        live_site or state.target.site,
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
                # The model may return after newer camera frames have already arrived.
                _pkg().threading.Thread(
                    target=self._publish_verification_request,
                    args=(state, state.request_id, sample, self._latest_observation),
                    name="semantic-verification", daemon=True,
                ).start()

    def _target_depth_context(
        self, state: TargetVerification, obs: SemanticObservation | None,
    ) -> _DepthContext | None:
        if not (self._visual_search and state.target.object_id in self._visual_grounded_targets):
            return None
        if obs is None or obs.map_from_camera is None:
            return None
        raw_depth = self._extract_depth_raw(obs)
        if raw_depth is None or raw_depth[0].ndim != 2:
            return None
        depth_raw, d_scale = raw_depth
        mat = np.asarray(obs.map_from_camera, dtype=np.float64)
        if mat.shape != (4, 4) or not np.isfinite(mat).all():
            return None
        try:
            cam_from_map = np.linalg.inv(mat)
        except np.linalg.LinAlgError:
            return None
        px, py, pz = state.target.position
        expected_d = float((cam_from_map @ np.array([px, py, pz, 1.0], dtype=np.float64))[2])
        if not math.isfinite(expected_d) or expected_d <= 0.3:
            return None
        return expected_d, depth_raw, float(d_scale)

    @staticmethod
    def _patch_depth_p25(
        depth_raw: np.ndarray,
        d_scale: float,
        bbox: Any,
        *,
        margin_div: int,
        min_valid: int,
        fallback_full: bool,
    ) -> float | None:
        dh, dw = depth_raw.shape[:2]
        x0 = max(0, min(dw, int(bbox[0])))
        y0 = max(0, min(dh, int(bbox[1])))
        x1 = max(x0, min(dw, int(bbox[2])))
        y1 = max(y0, min(dh, int(bbox[3])))
        bw, bh = x1 - x0, y1 - y0
        if bw <= 0 or bh <= 0:
            return None
        mx, my = bw // margin_div, bh // margin_div
        ix0, ix1 = x0 + mx, x1 - mx
        iy0, iy1 = y0 + my, y1 - my
        if ix1 <= ix0 or iy1 <= iy0:
            if not fallback_full:
                return None
            ix0, iy0, ix1, iy1 = x0, y0, x1, y1
        native = get_vision_fn("depth_patch_p25")
        if native is not None:
            estimate: float | None = native(depth_raw, (ix0, iy0, ix1, iy1), d_scale, min_valid)
            return estimate
        patch = np.asarray(depth_raw[iy0:iy1, ix0:ix1], dtype=np.float32)
        if d_scale != 1.0:
            patch = patch * d_scale
        valid = patch[np.isfinite(patch) & (patch >= 0.25) & (patch <= 20.0)]
        if valid.size < min_valid:
            return None
        if patch.size >= 100 and (valid.size / float(patch.size)) < 0.03:
            return None
        if valid.size >= 5:
            valid = valid[_foreground_cluster_mask(valid)]
        if valid.size < max(3, min_valid // 2):
            return None
        # NumPy 2 otherwise rounds the interpolated result back to float32.
        return float(np.percentile(valid.astype(np.float64), 25, overwrite_input=True))

    def _visual_target_depth_mismatch(self, ctx: _DepthContext | None, sample: VerificationSample) -> str | None:
        if ctx is None:
            return None
        expected_d, depth_raw, d_scale = ctx
        p25 = self._patch_depth_p25(
            depth_raw, d_scale, sample.bbox, margin_div=4, min_valid=16, fallback_full=False,
        )
        if p25 is None:
            return None
        if p25 > expected_d + 2.5:
            return f"no_surface_at_target_depth(expected={expected_d:.1f}m,observed={p25:.1f}m)"
        return None

    def _subbox_depth_mismatch(self, ctx: _DepthContext | None, full_sub_bbox: Any) -> str | None:
        """Reject sub-box matches located in distant background behind the candidate hypothesis."""
        if not isinstance(full_sub_bbox, (list, tuple)) or len(full_sub_bbox) != 4:
            return None
        if ctx is None:
            return None
        expected_d, depth_raw, d_scale = ctx
        p25 = self._patch_depth_p25(
            depth_raw, d_scale, full_sub_bbox, margin_div=6, min_valid=8, fallback_full=True,
        )
        if p25 is None:
            return None
        standoff_m = float(getattr(self, "_active_target_standoff_m", 0.72) or 0.72)
        max_fg = max(1.95, standoff_m + 0.85)
        if p25 > expected_d + 0.95 or p25 > max_fg:
            return f"background_subbox_depth(expected={expected_d:.1f}m,sub={p25:.1f}m)"
        return None

    def _verification_memory_context(
        self,
        state: TargetVerification,
        sample: VerificationSample,
    ) -> tuple[dict[str, Any] | None, list[dict[str, Any]]]:
        appearance_ev: dict[str, Any] | None = None
        spatial_rels: list[dict[str, Any]] = []
        mem = self._scene_memory
        ref = self._target_reference
        if ref is not None:
            ref_snap = mem.get_snapshot(ref.snapshot_id)
            ref_obj = next((r for r in ref_snap.regions if r.site == ref.site), None) if ref_snap else None
            x0, y0, x1, y1 = sample.bbox
            crop_bgr = sample.bgr[y0:y1, x0:x1]
            if ref_obj is not None and crop_bgr is not None and crop_bgr.size:
                if ref_obj.lab_hist is None or ref_obj.patches is None:
                    ref_crop = _region_crop_bgr(ref_snap, ref_obj)
                    if ref_crop is not None and ref_crop.size:
                        if ref_obj.lab_hist is None:
                            ref_obj.lab_hist = extract_lab_hist(ref_crop)
                        if ref_obj.patches is None:
                            ref_obj.patches = extract_crop_patches(ref_crop)
                live_hist = extract_lab_hist(crop_bgr)
                live_patches = extract_crop_patches(crop_bgr)
                ev: dict[str, Any] = {}
                if ref_obj.colour:
                    ev["ref_colour"] = ref_obj.colour
                if ref_obj.lab_hist is not None and live_hist is not None:
                    ev["color_sim"] = round(float(bhattacharyya_sim(ref_obj.lab_hist, live_hist)), 3)
                if ref_obj.patches is not None and live_patches is not None:
                    frac, sim, _ = patch_mnn_score(ref_obj.patches, live_patches)
                    ev["patch_mnn_frac"] = round(float(frac), 3)
                    ev["patch_mnn_sim"] = round(float(sim), 3)
                if sample.site:
                    live_snap = mem.get_snapshot(sample.snapshot_id) if sample.snapshot_id else None
                    live_obj = (
                        next((r for r in live_snap.regions if r.site == sample.site), None) if live_snap else None
                    )
                    if live_obj is not None:
                        if live_obj.colour:
                            ev["live_colour"] = live_obj.colour
                        if ref_obj.surface is not None and live_obj.surface is not None:
                            ev["extent_compat"] = round(
                                float(extent_compatibility(_region_extent(ref_obj), _region_extent(live_obj))), 3
                            )
                if ev:
                    appearance_ev = ev
        if sample.site:
            rels = mem.query_relations(site=sample.site, active_only=True)
            spatial_rels = [
                {"predicate": r["predicate"], "subject": r["subject_label"], "object": r["object_label"]}
                for r in rels[:6]
            ]
        return appearance_ev, spatial_rels

    def _detect_glass_dropout(
        self,
        observation: SemanticObservation | None,
        bbox: tuple[int, int, int, int] | list[int],
    ) -> str | None:
        if observation is None or len(bbox) != 4:
            return None
        raw_depth = self._extract_depth_raw(observation)
        if raw_depth is None or raw_depth[0].ndim != 2:
            return None
        depth_raw, d_scale = raw_depth
        depth_m = depth_raw if d_scale == 1.0 else (depth_raw.astype(np.float32) * float(d_scale))
        dh, dw = depth_m.shape[:2]
        x0 = max(0, min(dw, int(bbox[0])))
        y0 = max(0, min(dh, int(bbox[1])))
        x1 = max(x0, min(dw, int(bbox[2])))
        y1 = max(y0, min(dh, int(bbox[3])))
        if (x1 - x0) * (y1 - y0) < 36:
            return None
        img = getattr(observation, "image", None)
        img_shape = (int(img.height), int(img.width)) if img is not None and getattr(img, "height", 0) > 0 else (dh, dw)
        dq = bbox_depth_quality(
            depth_m,
            bbox,
            img_shape=img_shape,
            glass_mask=self._observation_glass_mask(observation),
        )
        if dq.get("glass_suspected"):
            return f"glass_dropout(invalid={float(dq['invalid_frac']):.2f},area={float(dq['area_frac']):.2f})"
        return None

    def _reject_coarse_glass(
        self,
        fv: Mapping[str, Any],
        observation: SemanticObservation | None,
        sample: VerificationSample,
    ) -> str | None:
        if str(fv.get("verdict") or "") != "match":
            return None
        sub_box = fv.get("full_sub_bbox") or fv.get("bbox") or sample.bbox
        raw_depth = self._extract_depth_raw(observation) if observation is not None else None
        dq: dict[str, Any] | None = None
        if raw_depth is not None and raw_depth[0].ndim == 2:
            depth_raw, d_scale = raw_depth
            depth_m = depth_raw if d_scale == 1.0 else (depth_raw.astype(np.float32) * float(d_scale))
            dq = bbox_depth_quality(
                depth_m,
                sub_box,
                img_shape=sample.bgr.shape[:2],
                glass_mask=self._observation_glass_mask(observation),
            )
            if dq.get("glass_suspected") or float(dq.get("invalid_frac", 0.0)) > 0.45:
                return f"glass_dropout(invalid={float(dq['invalid_frac']):.2f},area={float(dq['area_frac']):.2f})"
        coarse = bool(fv.get("coarse_match", False))
        area_frac = float(fv.get("bbox_area_frac", 0.0) or 0.0)
        in_area = float(fv.get("input_bbox_area_frac", 0.0) or 0.0)
        max_area = max(area_frac, in_area if coarse else 0.0)
        if coarse or area_frac > 0.60:
            fg_depth = dq.get("foreground_depth_m") if dq is not None else None
            clean_close = (
                not coarse
                and dq is not None
                and dq.get("ok") is True
                and float(dq.get("invalid_frac", 1.0)) <= 0.24
                and fg_depth is not None
                and float(fg_depth) <= max(1.65, float(getattr(self, "_approach_dist", 1.5) or 1.5) + 0.15)
            )
            if not clean_close:
                return f"glass_dropout_coarse_crop(area={max_area:.2f})"
        return None

    def _nbv_obstacles_xy(
        self,
        target_xyz: tuple[float, float, float],
        target_site: str,
    ) -> list[tuple[float, float]]:
        obstacles: list[tuple[float, float]] = []
        tx, ty = float(target_xyz[0]), float(target_xyz[1])
        for node in getattr(self._scene_memory, "nodes", ()):
            if target_site and getattr(node, "site", "") == target_site:
                continue
            d = math.hypot(float(node.x) - tx, float(node.y) - ty)
            if 0.35 <= d <= 4.5:
                obstacles.append((float(node.x), float(node.y)))
        return obstacles

    def _maybe_schedule_nbv_retry(
        self,
        state: TargetVerification,
        sample: VerificationSample,
        reason: str,
        *,
        margin: float | None = None,
        verdict: str = "",
        observation: SemanticObservation | None = None,
    ) -> bool:
        """Schedule up to 1 NBV occlusion-escape pose on glass dropout, sub-box mismatch, or low margin."""
        if not (self._visual_search and state.target.object_id in self._visual_grounded_targets):
            return False
        self._ensure_frontier_state()
        oid = state.target.object_id
        if oid in self._nbv_retried_targets or len(state.viewpoints) >= 3:
            return False
        if _pkg().time.monotonic() >= state.deadline:
            return False
        r_low = str(reason or "").lower()
        if "color mismatch" in r_low or "observation_changed" in r_low:
            return False
        obs_cur = observation if observation is not None else self._latest_observation
        eligible = (
            "glass_dropout" in r_low
            or "background_subbox_depth" in r_low
            or "low_margin" in r_low
            or "occlu" in r_low
            or ("no_surface_at_target_depth" in r_low and self._detect_glass_dropout(obs_cur, sample.bbox) is not None)
            or (verdict == "uncertain" and margin is not None and margin <= 0.06)
            or (verdict == "mismatch" and margin is not None and margin >= -0.05)
        )
        if not eligible:
            return False
        cand = propose_nbv_verification_pose(
            state.target.position,
            (float(sample.robot_position[0]), float(sample.robot_position[1])),
            standoff_m=max(0.95, float(getattr(self, "_approach_dist", 1.45) or 1.45)),
            obstacles_xy=self._nbv_obstacles_xy(state.target.position, state.target.site),
        )
        if cand is None:
            return False
        self._nbv_retried_targets.add(oid)
        self._nbv_pose_for_target[oid] = PoseStamped(
            Pose(Vector3(float(cand.x), float(cand.y), float(sample.robot_position[2])), Quaternion.from_yaw(float(cand.yaw))),
            frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
        )
        self._nbv_retries += 1
        return True

    @staticmethod
    def _augment_verification_messages(
        messages: list[dict[str, Any]],
        state: TargetVerification,
        sample: VerificationSample,
        *,
        appearance_evidence: dict[str, Any] | None = None,
        spatial_relations: list[dict[str, Any]] | None = None,
    ) -> list[dict[str, Any]]:
        if len(messages) < 2:
            return messages
        lower = f"{state.instruction} {state.target.label}".lower()
        notes: list[str] = []
        if any(tok in lower for tok in ("server rack", "server cabinet", "服务器", "机柜")):
            notes.append(
                "Category check: a server rack must be a tall enclosed multi-bay compute cabinet with chassis slots or LEDs; "
                "return mismatch if it is an open warehouse storage shelf, flat workbench, or white electrical panel."
            )
        elif any(tok in lower for tok in ("rack", "shelf", "货架")):
            notes.append(
                "Scale/structure check: a storage rack or shelving unit must be a tall multi-tier open frame; "
                "return mismatch if the foreground candidate is a waist-high wheeled rolling drawer cart, closed cabinet, or flat workbench."
            )
        elif any(tok in lower for tok in ("cart", "工具车", "工具柜")):
            notes.append(
                "Scale/structure check: a tool cart must be a compact wheeled drawer cart or trolley; "
                "return mismatch if it is a tall fixed multi-tier storage rack."
            )
        elif any(tok in lower for tok in ("charging station", "ev charger", "充电")):
            notes.append(
                "Category check: a charging station must be a standalone charger pedestal with connector or charge display; "
                "return mismatch if the candidate is a beverage vending machine, electrical breaker cabinet, or server rack."
            )
        elif any(tok in lower for tok in ("vending machine", "售货机")):
            notes.append(
                "Category check: a vending machine must show beverage/snack rows behind glass or a retail dispenser front; "
                "return mismatch if it is an EV charging pedestal or electrical warning cabinet."
            )
        elif any(tok in lower for tok in ("electrical cabinet", "switchgear", "配电柜", "开关柜")):
            notes.append(
                "Category check: an electrical cabinet must be an industrial switchgear/breaker enclosure with panel doors or hazard markings; "
                "return mismatch if it is a kitchen refrigerator, multi-bay LED server rack, or vending machine."
            )
        elif any(tok in lower for tok in ("workbench", "workstation", "工作台")):
            notes.append(
                "Category check: a workbench must be a stationary work surface/table; "
                "return mismatch if it is a motorized conveyor belt carrying items or a compact rolling tool cart."
            )
        elif any(tok in lower for tok in ("conveyor", "传送带", "流水线")):
            notes.append(
                "Category check: a conveyor belt must be an elongated roller or belt transport line; "
                "return mismatch if it is an office desk, table, or stationary storage shelf."
            )
        elif any(tok in lower for tok in ("forklift", "叉车")):
            notes.append(
                "Category check: a forklift must show lifting forks, vertical mast, and vehicle body; "
                "return mismatch if it is a rolling drawer cart or stacked wooden pallets."
            )
        elif any(tok in lower for tok in ("sofa", "couch", "沙发")):
            notes.append(
                "Scale/category check: a sofa/couch must have wide multi-person seating; "
                "return mismatch if it is a single-seat armchair or dining chair."
            )
        elif any(tok in lower for tok in ("television", "tv", "monitor", "电视")):
            notes.append(
                "Category check: return mismatch if the object is framed wall art, a mirror, a bright window, a lamp, or a small laptop rather than a television display."
            )
        elif any(tok in lower for tok in ("plant", "绿植", "盆栽")):
            notes.append(
                "Category check: require real potted foliage or leaves; return mismatch if the candidate is a table lamp or plain side table."
            )

        h, w = sample.bgr.shape[:2]
        x0, y0, x1, y1 = sample.bbox
        range_m = math.hypot(sample.position[0] - sample.robot_position[0], sample.position[1] - sample.robot_position[1])
        z_m = float(sample.position[2])
        if z_m < 0.78 and any(tok in lower for tok in ("rack", "shelf", "warehouse", "货架")):
            notes.append(
                f"Metric hint: candidate center z={z_m:.2f}m is waist-high; inspect closely for low drawer-cart distractors before returning match."
            )
        if appearance_evidence or spatial_relations:
            notes.append(
                "Quantitative appearance_evidence and spatial_relations are auxiliary cues; base your final verdict on visible pixels."
            )
        if notes:
            sys_msg = messages[0]
            sys_msg["content"] = str(sys_msg.get("content") or "") + " " + " ".join(notes)
        user_content = messages[1].get("content")
        if isinstance(user_content, list) and user_content and user_content[0].get("type") == "text":
            try:
                meta = _json.loads(user_content[0]["text"])
                if isinstance(meta, dict):
                    meta["metric_hints"] = {
                        "target_z_m": round(z_m, 2),
                        "range_m": round(range_m, 2),
                        "bbox_wh_frac": [
                            round(max(0, x1 - x0) / max(1, w), 2),
                            round(max(0, y1 - y0) / max(1, h), 2),
                        ],
                    }
                    if appearance_evidence:
                        meta["appearance_evidence"] = appearance_evidence
                    if spatial_relations:
                        meta["spatial_relations"] = spatial_relations
                    user_content[0]["text"] = _json.dumps(meta, ensure_ascii=False)
            except (TypeError, ValueError):
                pass
        return messages

    def _verify_crop_with_fast_vision(
        self,
        bgr: np.ndarray,
        bbox: Any,
        instruction: str,
    ) -> dict[str, Any] | None:
        fv_client = self._fast_vision
        if fv_client is None:
            return None
        in_backoff_fn = getattr(fv_client, "_in_backoff", None)
        if callable(in_backoff_fn) and in_backoff_fn():
            return None
        fv = fv_client.verify_crop(bgr, bbox, instruction)
        bump_fn = getattr(self, "_bump_fast_vision_calls", None)
        if callable(bump_fn):
            bump_fn()
        else:
            self._fast_vision_calls += 1
        return fv

    def _publish_verification_request(
        self, state: TargetVerification, request_id: str, sample: VerificationSample,
        observation: SemanticObservation | None,
    ) -> None:
        ctx = self._target_depth_context(state, observation)
        is_visual_target = self._visual_search and state.target.object_id in self._visual_grounded_targets
        if is_visual_target:
            self._ensure_frontier_state()
            # Never allow completion through glass, even after NBV sidestep has run once.
            glass_err = self._detect_glass_dropout(observation, sample.bbox)
            if glass_err is not None:
                self._on_verification_response(
                    LLMResponse(
                        request_id=request_id,
                        model="depth-check",
                        text=_json.dumps({
                            "target_id": state.target.object_id,
                            "verdict": "uncertain",
                            "reason": glass_err,
                            "margin": 0.0,
                        }),
                    )
                )
                return
        depth_err = self._visual_target_depth_mismatch(ctx, sample)
        if depth_err is not None:
            self._on_verification_response(
                LLMResponse(
                    request_id=request_id,
                    model="depth-check",
                    text=_json.dumps({
                        "target_id": state.target.object_id,
                        "verdict": "mismatch",
                        "reason": depth_err,
                    }),
                )
            )
            return
        llm = self._backends.llm_module if self._backends else None
        llm_client = getattr(llm, "client", None)
        throttled = self._vlm_throttled() or getattr(llm_client, "supports_vision", False) is not True
        is_local_vlm = bool(getattr(llm_client, "is_fast_vision_local", False)) or throttled
        reference = self._target_reference
        if reference is None and self._fast_vision is not None and (
            state.target.object_id in self._visual_grounded_targets or is_local_vlm
        ):
            fv = self._verify_crop_with_fast_vision(sample.bgr, sample.bbox, state.instruction)
            if fv is not None:
                state._fv_none_count = 0
                verdict = str(fv.get("verdict") or "uncertain")
                prob = float(fv.get("prob", 0.0) or 0.0)
                margin = float(fv.get("margin", 0.0) or 0.0)
                model_tag = str(fv.get("model") or "fast-vision:siglip2-vit-b-16")
                reason_txt = str(fv.get("reason") or f"fast_vision_{verdict}")
                if verdict == "match":
                    glass_coarse = self._reject_coarse_glass(fv, observation, sample)
                    if glass_coarse is not None:
                        verdict = "uncertain"
                        prob = 0.0
                        margin = 0.0
                        reason_txt = glass_coarse
                    elif fv.get("full_sub_bbox") is not None:
                        sub_err = self._subbox_depth_mismatch(ctx, fv["full_sub_bbox"])
                        if sub_err is not None:
                            verdict = "mismatch"
                            prob = 0.0
                            margin = -1.0
                            reason_txt = sub_err
                shot1_match = verdict == "match" and (is_local_vlm or (prob >= 0.88 and margin >= 0.025))
                shot1_reject = verdict == "mismatch" and (is_local_vlm or (prob <= 0.15 and margin <= -0.025))
                shot2_decisive = state.confirmations >= 1 and verdict in {"match", "mismatch"}
                if (
                    (state.confirmations == 0 and (shot1_match or shot1_reject or is_local_vlm))
                    or shot2_decisive
                    or is_local_vlm
                ):
                    if shot1_match or (shot2_decisive and verdict == "match"):
                        self._fast_vision_verify_hits += 1
                    self._on_verification_response(
                        LLMResponse(
                            request_id=request_id,
                            model=model_tag,
                            text=_json.dumps({
                                "target_id": state.target.object_id,
                                "verdict": verdict,
                                "reason": reason_txt,
                                "margin": round(margin, 4),
                            }),
                        )
                    )
                    return
        if throttled:
            if reference is None and self._fast_vision is not None:
                misses = int(getattr(state, "_fv_none_count", 0) or 0) + 1
                state._fv_none_count = misses
                if misses < 3:
                    with self._verification_lock:
                        if self._verification is state and state.request_id == request_id and not state.terminal:
                            state.request_id = ""
                            state.sample = None
                            state.state = "waiting"
                            state.view_attempts = max(0, int(state.view_attempts) - 1)
                            return
            self._finish_target_verification(state, "unavailable", "vlm_throttled_local_verify_unavailable")
            return
        try:
            appearance_ev, spatial_rels = self._verification_memory_context(state, sample)
            sh, sw = sample.bgr.shape[:2]
            use_clarity = sh >= 64 and sw >= 64
            messages = self._augment_verification_messages(
                verification_messages(
                    state.instruction,
                    state.target,
                    sample,
                    reference_url=reference.image_url if reference else "",
                    pad_ratio=0.18 if use_clarity else 0.0,
                    min_crop_dim=224 if use_clarity else 0,
                ),
                state,
                sample,
                appearance_evidence=appearance_ev,
                spatial_relations=spatial_rels,
            )
        except Exception:
            logger.exception("Target verification image preparation failed")
            self._finish_target_verification(state, "unavailable", "image_encoding_failed")
            return
        with self._verification_lock:
            if self._verification_goal(state) is None or state.request_id != request_id:
                return
        self.llm_request.publish(LLMRequest(
            messages=messages, request_id=request_id, temperature=0.0,
            caller="SemanticPlannerModule.target_verification",
            reasoning_effort="low",
        ))

    def _on_verification_response(self, response: LLMResponse) -> None:
        with self._instruction_lock:
            with self._verification_lock:
                state = self._verification
                if (state is None or state.sample is None or self._verification_goal(state) is None
                        or response.request_id != state.request_id):
                    return
                if _pkg().time.monotonic() >= state.deadline:
                    self._expire_target_verification(state)
                    return
                if response.error:
                    throttled = self._note_vlm_error(response.error)
                    if throttled and self._fast_vision is not None and self._target_reference is None:
                        fv = self._verify_crop_with_fast_vision(state.sample.bgr, state.sample.bbox, state.instruction)
                        if fv is not None:
                            verdict = str(fv.get("verdict") or "uncertain")
                            reason = str(fv.get("reason") or f"fast_vision_{verdict}")
                            model_tag = str(fv.get("model") or "fast-vision:local-fallback")
                            if verdict == "match":
                                glass_coarse = self._reject_coarse_glass(fv, self._latest_observation, state.sample)
                                if glass_coarse is not None:
                                    verdict = "uncertain"
                                    reason = glass_coarse
                            if verdict == "match":
                                self._fast_vision_verify_hits += 1
                            response = LLMResponse(
                                request_id=response.request_id,
                                model=model_tag,
                                text=_json.dumps({
                                    "target_id": state.target.object_id,
                                    "verdict": verdict,
                                    "reason": reason,
                                }),
                            )
                    if response.error:
                        self._finish_target_verification(state, "unavailable", "vision_model_error")
                        return
                try:
                    verdict, reason = parse_verdict(
                        response.text, state.target.object_id, specific=self._target_reference is not None,
                    )
                except (ValueError, TypeError):
                    self._finish_target_verification(state, "unavailable", "invalid_vision_response")
                    return
                resp_margin: float | None = None
                try:
                    raw_meta = _json.loads(response.text.strip())
                    if isinstance(raw_meta, dict) and raw_meta.get("margin") is not None:
                        resp_margin = float(raw_meta["margin"])
                except (TypeError, ValueError):
                    resp_margin = None
                sample = state.sample
                state.request_id, state.sample = "", None
                is_visual_target = self._visual_search and state.target.object_id in self._visual_grounded_targets
                current = self._verification_observation(state)
                if current is None or current[0].ts < sample.timestamp:
                    keep_visual = False
                    if is_visual_target and current is None:
                        robot = self._current_robot_pose
                        px, py, _ = state.target.position
                        max_dist = max(self._approach_dist + 1.5, self._active_target_standoff_m + 0.85)
                        keep_visual = (
                            robot is not None
                            and not self._map_sample_is_stale(robot)
                            and float(robot.ts) >= float(sample.timestamp)
                            and math.hypot(float(robot.x) - float(px), float(robot.y) - float(py)) <= max_dist
                        )
                    if not keep_visual and verdict != "mismatch":
                        verdict, reason = "uncertain", "observation_changed_during_verification"
                if verdict in {"mismatch", "uncertain"} and self._maybe_schedule_nbv_retry(
                    state, sample, reason, margin=resp_margin, verdict=verdict,
                ):
                    esc_reason = f"nbv_escape:{reason}"
                    state.reason = esc_reason
                    state.state = "waiting"
                    state.evidence.append({
                        "task_id": state.task_id, "view_index": len(state.viewpoints) - 1,
                        "snapshot_id": sample.snapshot_id, "site": sample.site or state.target.site,
                        "timestamp": sample.timestamp, "robot_position": list(sample.robot_position),
                        "object_position": list(sample.position), "bbox_pixels": list(sample.bbox),
                        "verdict": "uncertain", "reason": esc_reason, "model": response.model,
                    })
                    self._scene_memory.record_action(
                        self._attempt_id, "reviewed", **state.evidence[-1],
                    )
                    self._retry_target_view(state)
                    return
                state.evidence.append({
                    "task_id": state.task_id, "view_index": len(state.viewpoints) - 1,
                    "snapshot_id": sample.snapshot_id, "site": sample.site or state.target.site,
                    "timestamp": sample.timestamp, "robot_position": list(sample.robot_position),
                    "object_position": list(sample.position), "bbox_pixels": list(sample.bbox),
                    "verdict": verdict, "reason": reason, "model": response.model,
                })
                self._scene_memory.record_action(
                    self._attempt_id, "reviewed", **state.evidence[-1],
                )
                state.reason = reason
                if verdict == "match":
                    state.confirmations += 1
                confirmed = state.confirmations >= 2
                if sample.snapshot_id:
                    self._scene_memory.review_snapshot(
                        sample.snapshot_id, ObjectTarget(state.target.object_id, state.target.label, sample.position),
                        verdict, confirmed=confirmed,
                    )
                if verdict == "mismatch":
                    self._finish_target_verification(state, "mismatch", reason)
                elif verdict == "uncertain" and str(reason or "").startswith("glass_dropout"):
                    self._finish_target_verification(state, "uncertain", reason)
                elif confirmed:
                    if not self._maybe_start_close_in(state, reason):
                        self._finish_target_verification(state, "confirmed", reason)
                else:
                    state.state = "waiting"
                if not state.terminal and (
                    state.view_attempts >= 3
                    or (is_visual_target and verdict == "uncertain" and state.confirmations == 0 and state.view_attempts >= 2)
                ):
                    self._retry_target_view(state)
                if not state.terminal and state.state != "repositioning":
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
        # Mapless observations can arrive before the first navigation state.
        boundary = self._observation_boundary
        mismatch = boundary is not None and boundary[1:] != context[1:]
        changed = (previous is not None and previous != context) or mismatch
        if changed:
            self._scene_memory.interrupt_attempt(self._attempt_id, "semantic_navigation_context_changed")
        if previous is None and mismatch:
            self._scene_memory.reset()
        self._scene_memory.bind_context(context)
        if changed:
            self._clear_context_state(
                reason="semantic_navigation_context_changed",
                reset_scene_memory=False,
            )
            return
        state = str(status.to_dict().get("lifecycle_state_name") or "")
        task = self._active_goal
        if task is None or status.active_task_id != task.task_id or task.cancel_request_id:
            return
        if task.boot_id and status.boot_id != task.boot_id:
            return

        with self._lera_lock:
            self._last_nav_state = state

    def _clear_context_state(self, *, reason: str, reset_scene_memory: bool) -> None:
        if reset_scene_memory:
            self._scene_memory.reset()
        self.metacognition.reset()
        self._observation_boundary = None
        self._latest_observation = None
        self._latest_observation_rx_mono = 0.0
        self._observation_image = None
        self._latest_observation_source_ts = 0.0
        self._begin_symbolic_llm_instruction_epoch()
        self._current_instruction = ""
        self._current_goal_pose = None
        self._latest_sg = None
        self._current_scene_graph = None
        self._current_robot_pose = None
        self._robot_pos = None
        self._last_goal_publish_signature = None
        self._last_published_goal_pose = None
        self._cancel_target_verification()
        self._reset_visual_search_state()
        self._object_candidates.clear()
        self._object_verifications.clear()
        self._search = None
        self._memory_view = None
        self._target_reference = None
        self._last_nav_state = ""
        self._cancel_owned_goals(reason)
        self._stop_visual_handoff()
        self._active_goal = None
        self.planner_status.publish("NAVIGATION_CONTEXT_CHANGED")

    def reset_for_map_clear(self, reason: str = "map_cleared") -> None:
        """Reset planner context and map-bound scene memory after an online map wipe."""
        reason_str = str(reason or "map_cleared")
        self._scene_memory.interrupt_attempt(self._attempt_id, reason_str)
        self._scene_memory.finish_visit()
        self._clear_context_state(reason=reason_str, reset_scene_memory=True)

    def _handle_visual_approach_failure(self, task: GoalExecution) -> bool:
        with self._instruction_lock:
            if not self._current_instruction or task is not self._active_goal or task.state != "failed":
                return False
            target = task.target
            if target is None:
                return False
            oid = target.object_id
            self._ensure_frontier_state()
            robot = self._current_robot_pose
            if task.verification is None and self._try_inplace_close_verify(
                self._current_instruction or task.instruction,
                target,
                task=task,
            ):
                return True
            failed = self._failed_approach_poses.setdefault(oid, [])
            failed.append((float(task.pose.x), float(task.pose.y)))
            if len(failed) <= 2:
                self._active_goal = None
                self._current_goal_pose = None
                self._current_instruction = self._current_instruction or task.instruction
                self._observation_retry_after = 0.0
                self._queue_observation_goal(self._current_instruction, oid)
                if self._pending_observation is not None or self._active_goal is not None:
                    return True
            self._object_candidates[oid] = "path_blocked"
            self._failed_approach_poses.pop(oid, None)
            pos = target.position
            if robot is not None:
                az = math.atan2(float(robot.y) - float(pos[1]), float(robot.x) - float(pos[0]))
                self._add_visual_demotion(pos, az, ttl_s=6.0)
            else:
                self._visual_rejected_positions.append(pos)
            self._active_goal = None
            self._current_goal_pose = None
            self._current_instruction = self._current_instruction or task.instruction
            self._explore_frontier(self._current_instruction)
            return True

    def _request_recovery(self, task: GoalExecution) -> None:
        """Recover only a failed goal owned by the current semantic instruction."""
        if (
            self._visual_search
            and task.purpose == "object"
            and task.target is not None
            and task.target.object_id in self._visual_grounded_targets
            and str(task.reason or "") in {
                "recovery_retries_exhausted",
                "no_path",
                "motion_blocked",
                "execution_grid_path_blocked",
            }
        ):
            if self._handle_visual_approach_failure(task):
                return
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
            verdict = self._run_route_review(instruction, "nav_failed", failure_count, llm_client)
            if verdict is not None:
                if not self._recovery_is_current(task):
                    return
                logger.info(
                    "[RouteReview] decision=%s node=%s snaps=%s",
                    verdict.decision,
                    verdict.return_node_id,
                    ",".join(verdict.snapshot_ids),
                )
                self._lera_recoveries += 1
                self._dispatch_route_review(verdict)
                return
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

    def _run_route_review(
        self,
        instruction: str,
        trigger: str,
        failure_count: int,
        llm_client: Any | None,
        *,
        close_client: bool = False,
    ) -> RouteReviewVerdict | None:
        if not self._scene_memory.visited_nodes and not self._scene_memory.snapshots:
            return None
        robot: PoseStamped | tuple[float, float, float, float]
        if self._current_robot_pose is not None:
            robot = self._current_robot_pose
        elif self._scene_memory.visited_nodes:
            v_last = self._scene_memory.visited_nodes[-1]
            robot = (v_last.x, v_last.y, v_last.z, v_last.yaw)
        else:
            robot = (0.0, 0.0, 0.0, 0.0)

        snaps = self._scene_memory.select_history_snapshots(max_frames=4)
        node_table = self._scene_memory.visited_node_table(robot, limit=12)
        valid_node_ids = [int(n["node_id"]) for n in node_table if type(n.get("node_id")) is int]
        supplied_ids = [s.snapshot_id for s in snaps]

        disp_m = 0.0
        delta_z = 0.0
        if self._scene_memory.visited_nodes:
            v0 = self._scene_memory.visited_nodes[0]
            rx, ry, rz = (robot.x, robot.y, robot.z) if isinstance(robot, PoseStamped) else robot[:3]
            disp_m = math.hypot(rx - v0.x, ry - v0.y)
            delta_z = rz - v0.z

        live_bgr = None
        obs = getattr(self, "_latest_observation", None)
        if obs is not None and getattr(obs, "image", None) is not None:
            try:
                live_bgr = obs.image.to_bgr().data
            except Exception:
                live_bgr = None

        if llm_client is not None and getattr(llm_client, "supports_vision", False) is True:
            import asyncio

            messages = route_review_messages(
                instruction,
                trigger,
                robot_pose=robot,
                displacement_m=disp_m,
                delta_z_m=delta_z,
                visited_nodes=node_table,
                snapshots=snaps,
                live_bgr=live_bgr,
                critic_notes=self._critic_notes,
                failure_count=failure_count,
            )
            tmp_loop = asyncio.new_event_loop()
            try:
                raw = tmp_loop.run_until_complete(llm_client.chat(messages, temperature=0.1))
                verdict = parse_route_review(
                    str(raw or ""),
                    supplied_snapshot_ids=supplied_ids,
                    valid_node_ids=valid_node_ids,
                )
                if verdict is not None:
                    return verdict
            except Exception as exc:
                self._note_vlm_error(str(exc))
                logger.warning("[RouteReview] VLM review failed, falling back: %s", exc)
            finally:
                if close_client:
                    close_fn = getattr(llm_client, "close", None)
                    if callable(close_fn):
                        try:
                            close_res = close_fn()
                            if asyncio.iscoroutine(close_res):
                                tmp_loop.run_until_complete(close_res)
                        except Exception:
                            pass
                tmp_loop.close()

        fb = fallback_route_review(
            trigger,
            failure_count=failure_count,
            visited_nodes=node_table,
            current_node_id=self._scene_memory.current_node_id,
        )
        if fb.decision in {"backtrack", "execution_blocked"}:
            return fb
        return None

    def _dispatch_route_review(
        self,
        verdict: RouteReviewVerdict,
        *,
        from_nav_failure: bool = True,
    ) -> None:
        self._last_route_review = verdict.to_dict()
        self._route_review_count += 1
        if verdict.decision == "backtrack":
            node = (
                self._scene_memory.get_visited_node(verdict.return_node_id)
                if verdict.return_node_id is not None
                else None
            )
            if node is None:
                if from_nav_failure:
                    self._dispatch_recovery("expand_search")
                return
            branch_note = verdict.prediction_errors[0] if verdict.prediction_errors else verdict.evidence[:60]
            self._scene_memory.mark_branch_rejected(node.node_id, branch_note)
            commands = self._backends.get("nav.commands") if self._backends else None
            preview = getattr(commands, "preview_plan", None)
            if callable(preview):
                plan = preview(float(node.x), float(node.y), float(node.z))
                if (
                    plan.get("feasible") is not True
                    or plan.get("start_valid") is not True
                    or plan.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID
                    or not plan.get("path")
                ):
                    self._ensure_frontier_state()
                    self._metacognition.add_taboo(
                        (float(node.x), float(node.y)),
                        ts=_pkg().time.time(),
                        kind="backtrack_rejected",
                        reason=str(plan.get("reason") or "no_reachable_view"),
                    )
                    if self._search is not None and self._search_is_current(self._search):
                        self._search.rejected.append((float(node.x), float(node.y), float(node.z), float(node.yaw)))
                        self._search.pending = False
                    self._dispatch_recovery("expand_search")
                    return
            pose = PoseStamped(
                Pose(
                    Vector3(float(node.x), float(node.y), float(node.z)),
                    Quaternion.from_yaw(float(node.yaw)),
                ),
                frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
                ts=_pkg().time.time(),
            )
            if self._search is not None and self._search_is_current(self._search):
                self._search.pending = False
            self._last_goal_publish_signature = None
            if self._active_goal is not None:
                self._active_goal.state = "failed"
            bt_instr = self._current_instruction or (self._search.instruction if self._search is not None else "")
            task = self._dispatch_navigation_goal(pose, instruction=bt_instr, purpose="search")
            if task is not None and task.state == "rejected" and self._search is not None and self._search_is_current(self._search):
                self._recover_rejected_search(task, self._search)
                self._dispatch_recovery("expand_search")
            return
        if verdict.decision == "inspect_required":
            self._critic_notes.append(f"review_inspect: {verdict.next_check}")
            del self._critic_notes[:-6]
            self._critic_wake_pending = True
            if from_nav_failure or self._active_goal is None:
                self._dispatch_recovery("expand_search")
            return
        if verdict.decision == "continue":
            if from_nav_failure:
                self._dispatch_recovery("retry_different_path")
            return
        self._dispatch_recovery("abort")

    # LERa recovery dispatch

    def _dispatch_recovery(self, strategy: str) -> None:
        """Map LERa strategy string to port actions."""
        if strategy == "retry_different_path":
            # Resolve again: a cached object pose may have expired during recovery.
            self._last_goal_publish_signature = None
            if self._active_goal is not None:
                self._active_goal.state = "failed"
            self._try_resolve(self._current_instruction, self._latest_sg or "")

        elif strategy == "expand_search":
            # Ask FrontierScorer for an unexplored vantage point.
            if self._active_goal is not None:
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
                if self._active_goal is not None:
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
