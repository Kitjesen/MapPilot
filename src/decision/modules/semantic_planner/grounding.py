"""SemanticPlannerModule mixin: grounding."""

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


class _GroundingMixin:
    def _decompose(self, instruction: str) -> dict | None:
        if self._task_decomposer is None:
            return {"subtasks": [instruction]}
        try:
            if self._decomposer_strategy == "rules":
                plan = self._task_decomposer.decompose_with_rules(instruction)
                if plan is None:
                    return {
                        "status": "needs_llm",
                        "instruction": instruction,
                        "subtasks": [],
                        "subgoals": [],
                        "decomposition_prompt": self._task_decomposer.build_decomposition_prompt(instruction),
                    }
                # decompose_with_rules returns a TaskPlan dataclass; normalize
                # to the dict shape that _on_instruction reads ("subtasks").
                return {
                    "instruction": plan.instruction,
                    "subtasks": [sg.target for sg in plan.subgoals],
                    "subgoals": [sg.to_dict() for sg in plan.subgoals],
                }
            return {"subtasks": [instruction]}
        except Exception:
            logger.exception("Task decomposition failed")
            return {"subtasks": [instruction]}

    # Goal Resolution

    def _try_resolve(self, instruction: str, sg_json: str) -> None:
        search = self._search
        if search is not None and search.after_ts:
            observation = self._latest_observation
            if observation is None or observation.source_ts <= search.after_ts:
                self.planner_status.publish("SEARCH_WAITING_FOR_OBSERVATION")
                return
            search.after_ts = 0.0
        if self._goal_updates_suspended():
            return
        # A graph fresh on arrival can expire while perception is disconnected.
        # Recheck when consuming the cache, including recovery and LLM fallback.
        if self._current_scene_graph is None or self._map_sample_is_stale(self._current_scene_graph):
            self._latest_sg = None
            self._current_scene_graph = None
            self.planner_status.publish("WAITING_FOR_FRESH_SCENE_GRAPH")
            return
        self._last_vector_memory_query_only = False
        if self._current_robot_pose is None or self._map_sample_is_stale(self._current_robot_pose):
            self.planner_status.publish("WAITING_FOR_MAP_POSE")
            return
        active = self._active_goal
        if active is not None and not active.terminal and active.target is not None:
            # A transient recognition miss must not replace an admitted approach.
            # Native navigation still owns obstacle handling and task failure.
            self._queue_observation_goal(instruction, active.target.object_id)
            return
        if self._goal_resolver is None:
            # No GoalResolver -skip Fast Path, try remaining fallbacks
            if self._try_vector_memory(instruction):
                return
            if self._last_vector_memory_query_only:
                return
            self._explore_frontier(instruction)
            return

        # Level 2: Fast Path (scene graph matching)
        try:
            self._goal_resolver.maybe_reload_kg()
            grounding_scene = self._grounding_scene()
            query = parse_object_query(instruction)
            resolver_instruction = instruction
            if query is not None and not any(
                token in instruction.lower() for token in ("旁边", "附近", "near", "next to", "close by")
            ):
                # Resolve known object phrases through the same canonical label
                # used by the persisted instance index. The resolver still
                # supplies the observed geometry; this step only normalizes
                # language and never creates a pose.
                resolver_instruction = f"find {query.label.replace('_', ' ')}"
                aliases = {str(alias).strip().lower() for alias in query.aliases}
                for obj in grounding_scene.get("objects", []):
                    if str(obj.get("label", "")).strip().lower() in aliases:
                        obj["label"] = query.label.replace("_", " ")
            excluded = {key for key, outcome in self._object_candidates.items()
                        if outcome in {"mismatch", "uncertain", "path_blocked"}}
            result = self._goal_resolver.fast_resolve(
                resolver_instruction,
                _json.dumps(grounding_scene),
                robot_position=dict(zip(("x", "y", "z"), map(float, self._robot_pos))),
                **({"excluded_object_ids": excluded} if excluded else {}),
            )
            if result and hasattr(result, "confidence") and result.confidence >= self._fast_threshold:
                self._resolve_count += 1
                if getattr(result, "action", "navigate") == "explore":
                    self._explore_frontier(instruction)
                else:
                    self._queue_observation_goal(instruction, str(getattr(result, "candidate_id", "")))
                return
        except Exception:
            logger.exception("Fast path resolution failed")

        # Level 3: Vector Memory (CLIP embedding search)
        self._chat("thinking", "Fast path failed; checking vector memory", phase="vector")
        if self._try_vector_memory(instruction):
            return
        if self._last_vector_memory_query_only:
            return

        # Level 4: Frontier exploration ->Level 5: Visual servo
        self._chat("thinking", "Trying frontier exploration", phase="frontier")
        self._explore_frontier(instruction)

    def _grounding_scene(self) -> dict:
        # Retained tracks are memory, not current object-goal candidates.
        scene = self._current_scene_graph.to_dict()
        scene["objects"] = [obj for obj in scene["objects"]
                            if not self._timestamp_is_stale(float(obj["ts"]))]
        current_ids = {obj["id"] for obj in scene["objects"]}
        scene["relations"] = [rel for rel in scene["relations"]
                              if rel["subject_id"] in current_ids and rel["object_id"] in current_ids]
        for region in scene["regions"]:
            region["object_ids"] = [oid for oid in region["object_ids"] if oid in current_ids]
        return scene

    def _observed_target(self, object_id: str) -> ObjectTarget | None:
        scene = self._current_scene_graph
        if scene is None or self._map_sample_is_stale(scene):
            return None
        obj = scene.get_object_by_id(object_id)
        if obj is None:
            return None
        # Scene graphs can retain a track after its last actual observation.
        if self._timestamp_is_stale(float(obj.ts)):
            return None
        position = (float(obj.position.x), float(obj.position.y), float(obj.position.z))
        if not all(math.isfinite(v) for v in position):
            return None
        return ObjectTarget(object_id, obj.label, position)

    def _queue_observation_goal(
        self, instruction: str, object_id: str, *, after_verification: TargetVerification | None = None,
    ) -> None:
        active = self._active_goal
        if active is not None and active.purpose == "search" and not active.terminal and self._search is not None:
            self._search.interrupting = True
            self._cancel_owned_goals("semantic_target_observed")
            self.planner_status.publish("TARGET_OBSERVED_WAITING_FOR_STOP")
            return
        if self._pending_observation is not None or _pkg().time.monotonic() < self._observation_retry_after:
            return
        robot = self._current_robot_pose
        if robot is None or self._map_sample_is_stale(robot):
            self.planner_status.publish("WAITING_FOR_MAP_POSE")
            return
        target = self._observed_target(object_id)
        if target is None:
            self.planner_status.publish("TARGET_NOT_OBSERVED")
            return
        if object_id not in self._object_candidates and len(self._object_candidates) >= 3:
            self.planner_status.publish("TARGET_SEARCH_EXHAUSTED")
            return
        if after_verification is not None and (
            self._verification is not after_verification
            or not self._symbolic_llm_epoch_is_current(after_verification.instruction_epoch)
            or _pkg().time.monotonic() >= after_verification.deadline
        ):
            return
        active = self._active_goal
        if active is not None and not active.terminal and active.target is not None:
            if active.target.object_id == object_id and math.dist(active.target.position, target.position) <= self._goal_republish_position_epsilon_m:
                return
        commands = self._backends.get("nav.commands") if self._backends else None
        preview = getattr(commands, "preview_plan", None)
        if not callable(preview):
            self.planner_status.publish("OBSERVATION_PLANNER_UNAVAILABLE")
            if after_verification is not None and not after_verification.terminal:
                self._finish_target_verification(after_verification, "unavailable", "observation_planner_unavailable")
            return
        request = ObservationRequest(self._symbolic_llm_instruction_epoch, instruction, target, robot,
                                     after_verification.task_id if after_verification is not None else "")
        self._object_candidates[object_id] = "checking_path"
        self._pending_observation = request
        if after_verification is not None and after_verification.terminal and self._verification_timer is None:
            self._verification_timer = _pkg().threading.Timer(
                max(0.0, after_verification.deadline - _pkg().time.monotonic()),
                self._expire_alternative_preview, args=(after_verification,),
            )
            self._verification_timer.daemon = True
            self._verification_timer.start()
        self.planner_status.publish("CHECKING_OBSERVATION_PATH")
        _pkg().threading.Thread(
            target=self._select_observation_goal, args=(request, preview),
            daemon=True, name="semantic-observation",
        ).start()

    def _observation_request_is_current(self, request: ObservationRequest) -> bool:
        if request.verification_task_id:
            state = self._verification
            return (
                self._pending_observation is request and state is not None
                and self._symbolic_llm_epoch_is_current(request.instruction_epoch)
                and state.task_id == request.verification_task_id
                and _pkg().time.monotonic() < state.deadline
                and ((state.state == "repositioning" and state.target.object_id == request.target.object_id)
                     or (state.state in {"mismatch", "uncertain"} and state.target.object_id != request.target.object_id))
            )
        return (
            self._pending_observation is request
            and self._symbolic_llm_epoch_is_current(request.instruction_epoch)
            and self._current_instruction == request.instruction
        )

    def _select_observation_goal(self, request: ObservationRequest, preview: Any) -> None:
        """Check bounded hypotheses through the registered native read-only RPC."""
        try:
            state = self._verification if request.verification_task_id else None
            changing_view = state is not None and state.target.object_id == request.target.object_id
            candidates = observation_candidates(request.target, request.robot_pose, self._approach_dist)
            for pose in candidates:
                if not self._observation_request_is_current(request):
                    return
                if changing_view and any(math.hypot(pose.x - old[0], pose.y - old[1]) < 0.30
                                         for old in [*state.viewpoints, (request.robot_pose.x, request.robot_pose.y)]):
                    continue
                result = preview(pose.x, pose.y, pose.z)
                if not self._observation_request_is_current(request):
                    return
                if result.get("reason") in {"navigation_busy", "planner_busy", "odometry_not_ready", "map_odom_tf_not_ready"}:
                    if state is not None and not changing_view:
                        self._object_candidates[request.target.object_id] = "waiting_path"
                    self.planner_status.publish("OBSERVATION_PLANNER_WAITING")
                    return
                if result.get("feasible") is not True or result.get("start_valid") is not True or result.get("frame_id") != "map" or not result.get("path"):
                    continue
                target = self._observed_target(request.target.object_id)
                if target is None or math.dist(target.position, request.target.position) > self._goal_republish_position_epsilon_m:
                    self.planner_status.publish("WAITING_FOR_FRESH_TARGET")
                    return
                robot = self._current_robot_pose
                if robot is None or self._map_sample_is_stale(robot):
                    self.planner_status.publish("WAITING_FOR_MAP_POSE")
                    return
                with self._verification_lock:
                    if not self._observation_request_is_current(request):
                        return
                    pose.ts = _pkg().time.time()
                    # Retire the preview and register its task before another verification retry.
                    self._pending_observation = None
                    self._observation_retry_after = 0.0
                    self._object_candidates[target.object_id] = "approaching"
                    if changing_view:
                        self._current_goal_pose = pose
                        self._dispatch_navigation_goal(pose, instruction=request.instruction, purpose="object",
                                                       target=target, verification=state)
                        return
                    dispatched = self._publish_goal_pose_once(request.instruction, pose, target=target)
                    if dispatched:
                        self._chat("assistant", f"Approaching an observation position for {target.label}.", phase="observation")
                return
            self._pending_observation = None
            self._object_candidates[request.target.object_id] = "path_blocked"
            if changing_view:
                self._finish_target_verification(state, "uncertain", "no_reachable_untried_viewpoint")
            elif state is not None:
                self.planner_status.publish(state.status)
                self._continue_object_search(state)
            else:
                self._observation_retry_after = _pkg().time.monotonic() + 1.0
                self.planner_status.publish("OBSERVATION_PATH_BLOCKED")
        except Exception:
            logger.exception("Native observation-goal preview failed")
            if self._observation_request_is_current(request):
                self.planner_status.publish("OBSERVATION_PLANNER_UNAVAILABLE")
        finally:
            if self._pending_observation is request:
                self._pending_observation = None
                # Do not run eight previews again on every perception frame.
                self._observation_retry_after = _pkg().time.monotonic() + 1.0

    # Vector Memory Search

    def _vector_memory_allows_navigation(self, result: dict[str, Any]) -> bool:
        if result.get("navigable") is not True:
            return False
        if result.get("degraded") is not False:
            return False
        if result.get("semantic_encoder_ready") is not True:
            return False
        best = result.get("best") or {}
        context = self._navigation_context
        if (
            context is None or not context[1] or context[2] <= 0
            or best.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID
            or best.get("map_id") != context[1]
            or best.get("map_content_epoch") != context[2]
            or best.get("navigable") is not True
        ):
            return False

        stats_fn = getattr(self._backends.vector_memory, "get_memory_stats", None)
        if not callable(stats_fn):
            return False

        try:
            raw = stats_fn()
            # get_memory_stats is a @skill method returning JSON string
            stats = _json.loads(raw) if isinstance(raw, str) else raw
        except Exception as exc:
            logger.debug("Vector memory stats unavailable: %s", exc)
            return False

        if stats.get("degraded") is not False:
            return False
        if stats.get("semantic_encoder_ready") is not True:
            return False
        return True

    def _try_vector_memory(self, instruction: str) -> bool:
        """Query VectorMemoryModule for fuzzy location match. Returns True if navigating."""
        self._last_vector_memory_query_only = False
        if self._backends is None or self._backends.vector_memory is None:
            return False
        try:
            raw = self._backends.vector_memory.query_location(instruction)
            # query_location is a @skill method returning JSON string
            result = _json.loads(raw) if isinstance(raw, str) else raw
            if not result.get("found"):
                return False
            if not self._vector_memory_allows_navigation(result):
                logger.info(
                    "Vector memory hit lacks a usable encoder or current map binding: %s",
                    result.get("encoder_type", "unknown"),
                )
                self._last_vector_memory_query_only = True
                self.planner_status.publish("VECTOR_MEMORY_QUERY_ONLY")
                self._chat(
                    "thinking",
                    "Vector memory hit is query-only; its encoder or map binding is not ready for navigation.",
                    phase="vector",
                )
                return False
            best = result["best"]
            if best.get("score", 0) < 0.3:
                return False
            pose = PoseStamped(
                pose=Pose(
                    position=Vector3(
                        x=float(best["x"]),
                        y=float(best["y"]),
                        z=float(best.get("z", 0.0)),
                    ),
                    orientation=Quaternion(0, 0, 0, 1),
                ),
                frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
                ts=_pkg().time.time(),
            )
            if self._publish_goal_pose_once(instruction, pose, purpose="memory"):
                self._chat(
                    "assistant",
                    f"Vector memory hit: ({best['x']:.2f}, {best['y']:.2f}) score={best.get('score', 0):.2f}",
                    phase="vector",
                )
            logger.info(
                "Vector memory hit: '%s' ->(%.1f, %.1f) score=%.2f", instruction, best["x"], best["y"], best["score"]
            )
            return True
        except Exception as e:
            logger.debug("Vector memory query failed: %s", e)
            return False

    # Frontier Exploration

    def _search_is_current(self, search: SearchHistory) -> bool:
        return (
            self._search is search
            and self._symbolic_llm_epoch_is_current(search.instruction_epoch)
            and self._current_instruction == search.instruction
            and self._navigation_context == search.navigation_context
            and self._observation_boundary == search.observation_boundary
        )

    def _queue_search_view(self, instruction: str, query: Any, preview: Any) -> None:
        active = self._active_goal
        if active is not None and not active.terminal:
            return
        observation, context = self._latest_observation, self._navigation_context
        if observation is None or self._timestamp_is_stale(observation.source_ts) or context is None:
            self.planner_status.publish("SEARCH_WAITING_FOR_OBSERVATION")
            return
        search = self._search
        if search is None:
            search = self._search = SearchHistory(
                instruction, self._symbolic_llm_instruction_epoch, context, self._observation_boundary,
            )
        if not self._search_is_current(search) or search.pending or _pkg().time.monotonic() < search.retry_after:
            return
        if search.moves >= self._max_frontiers or len(search.views) >= 256:
            self._fail_instruction("SEARCH_BUDGET_EXHAUSTED", expected_epoch=search.instruction_epoch)
            return
        try:
            view = camera_view(observation)
        except (TypeError, ValueError):
            self.planner_status.publish("SEARCH_WAITING_FOR_CAMERA_GEOMETRY")
            return
        if not callable(preview):
            self._fail_instruction("SEARCH_PLANNER_UNAVAILABLE", expected_epoch=search.instruction_epoch)
            return
        if search.frame_epoch:
            search.observe(view)
        search.pending = True
        self.planner_status.publish("SEARCH_QUERYING_VIEWS")
        _pkg().threading.Thread(
            target=self._select_search_view, args=(search, query, preview, view),
            daemon=True, name="semantic-search",
        ).start()

    def _select_search_view(self, search: SearchHistory, query: Any, preview: Any, view: dict) -> None:
        """Native proposals and a native 3D preview precede every search goal."""
        had_history = bool(search.views)
        try:
            boot_id, map_id, content_epoch = search.navigation_context
            result = query(
                boot_id=boot_id, map_id=map_id, map_content_epoch=content_epoch,
                frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID, frame_epoch=search.frame_epoch,
                reference_z=search.reference_z, camera_range_m=view["range_m"],
                camera_horizontal_fov_rad=view["horizontal_fov_rad"],
                views=[dict(old) for old in search.views],
            )
            if not self._search_is_current(search):
                return
            if result.get("reason") in {"navigation_busy", "semantic_search_query_busy", "semantic_search_inputs_not_ready"}:
                self.planner_status.publish("SEARCH_WAITING_FOR_NAVIGATION")
                return
            if result.get("available") is not True:
                self._fail_instruction(str(result.get("reason") or "SEARCH_QUERY_UNAVAILABLE"),
                                       expected_epoch=search.instruction_epoch)
                return
            identity = (result.get("boot_id"), result.get("map_id"), result.get("map_content_epoch"))
            frame_epoch = int(result.get("frame_epoch", 0))
            if (identity != search.navigation_context or result.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID
                    or frame_epoch <= 0 or (search.frame_epoch and frame_epoch != search.frame_epoch)):
                self._fail_instruction("SEARCH_CONTEXT_CHANGED", expected_epoch=search.instruction_epoch)
                return
            search.frame_epoch, search.reference_z = frame_epoch, float(result["reference_z"])
            search.observe(view)
            if result.get("geometry_exhausted") is True:
                self._fail_instruction("SEARCH_COVERAGE_EXHAUSTED", expected_epoch=search.instruction_epoch)
                return
            for candidate in result.get("candidates", []):
                coordinates = tuple(float(candidate[key]) for key in ("x", "y", "z", "yaw"))
                if not all(math.isfinite(value) for value in coordinates) or search.excludes(coordinates):
                    continue
                robot = self._current_robot_pose
                if robot is None or self._map_sample_is_stale(robot):
                    return
                if (math.dist(coordinates[:3], (robot.x, robot.y, robot.z)) < 0.15
                        and self._wrap_angle_delta_rad(coordinates[3], robot.yaw) < 0.15):
                    continue
                plan = preview(*coordinates[:3])
                if not self._search_is_current(search):
                    return
                if plan.get("reason") in {"navigation_busy", "planner_busy"}:
                    return
                if (plan.get("feasible") is not True or plan.get("start_valid") is not True
                        or plan.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID or not plan.get("path")):
                    search.rejected.append(coordinates)
                    continue
                with self._instruction_lock:
                    if not self._search_is_current(search):
                        return
                    observation = self._latest_observation
                    active = self._active_goal
                    if (observation is None or self._timestamp_is_stale(observation.source_ts)
                            or self._pending_observation is not None or (active is not None and not active.terminal)):
                        return
                    pose = PoseStamped(Pose(Vector3(*coordinates[:3]), Quaternion.from_yaw(coordinates[3])),
                                       frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID)
                    task = self._dispatch_navigation_goal(pose, instruction=search.instruction, purpose="search")
                    search.moves += 1
                    self._frontier_count += 1
                    if task.state == "rejected":
                        search.rejected.append(coordinates)
                        self._fail_instruction("SEARCH_GOAL_REJECTED", expected_epoch=search.instruction_epoch)
                        return
                    if task.state == "unconfirmed":
                        self._cancel_owned_goals("semantic_search_admission_unconfirmed")
                        self._fail_instruction("SEARCH_ADMISSION_UNCONFIRMED", expected_epoch=search.instruction_epoch)
                        return
                    self.planner_status.publish("SEARCH_MOVING_TO_VIEW")
                return
            if had_history:
                self._fail_instruction("SEARCH_NO_REACHABLE_VIEW", expected_epoch=search.instruction_epoch)
        except Exception:
            logger.exception("Native semantic view query failed")
            if self._search_is_current(search):
                self._fail_instruction("SEARCH_QUERY_UNAVAILABLE", expected_epoch=search.instruction_epoch)
        finally:
            search.pending = False
            search.retry_after = _pkg().time.monotonic() + 1.0

    def _finish_search_move(self, task: GoalExecution, status: NavigationGoalStatus) -> None:
        search = self._search
        if search is None or not self._search_is_current(search):
            return
        if int(status.state) == int(NavigationGoalState.CANCELLED) and not search.interrupting:
            self._fail_instruction("SEARCH_CANCELLED", expected_epoch=search.instruction_epoch)
            return
        if int(status.state) == int(NavigationGoalState.FAILED):
            search.rejected.append((task.pose.x, task.pose.y, task.pose.z, task.pose.yaw))
        search.interrupting = False
        search.after_ts = float(status.ts)
        self._last_nav_state = ""
        self._current_goal_pose = None
        self.planner_status.publish("SEARCH_WAITING_FOR_OBSERVATION")

    def _explore_frontier(self, instruction: str) -> None:
        commands = self._backends.get("nav.commands") if self._backends else None
        query = getattr(commands, "query_semantic_views", None)
        if callable(query) and parse_object_query(instruction) is not None:
            self._queue_search_view(instruction, query, getattr(commands, "preview_plan", None))
            return
        if self._frontier_scorer is None:
            self._fallback_visual_servo(instruction)
            return
        try:
            best = self._frontier_scorer.get_best_frontier()
            if best is not None:
                pos = best.center_world
                pose = PoseStamped(
                    pose=Pose(
                        position=Vector3(float(pos[0]), float(pos[1]), 0.0),
                        orientation=Quaternion(0, 0, 0, 1),
                    ),
                    frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
                    ts=_pkg().time.time(),
                )
                if self._publish_goal_pose_once(instruction, pose, purpose="frontier"):
                    self._frontier_count += 1
                    self._chat(
                        "assistant",
                        f"Exploring frontier near ({pos[0]:.2f}, {pos[1]:.2f})",
                        phase="frontier",
                    )
            else:
                self._chat("assistant", "No frontier found; falling back to visual servo", phase="visual_servo")
                self._fallback_visual_servo(instruction)
        except Exception:
            logger.exception("Frontier exploration failed")
            self._fallback_visual_servo(instruction)
