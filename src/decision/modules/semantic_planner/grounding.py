"""SemanticPlannerModule mixin: grounding."""

from __future__ import annotations

import json as _json
import logging
import math
import os
import re
import sys
import threading
import uuid
from collections.abc import Mapping, Sequence
from contextlib import nullcontext
from typing import TYPE_CHECKING, Any

import cv2

from decision.backends import BackendManager
from decision.goals.fast import FastPathMixin
from decision.modules.llm import LLMRequest, LLMResponse
from decision.semantic_navigation.active_viewpoints import MemorySiteHint, propose_inspection_views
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
    dynamic_standoff_radii,
    observation_candidates,
)
from decision.semantic_navigation.query import parse_object_query
from decision.semantic_navigation.route_review import select_uniform_history
from decision.semantic_navigation.scene_memory import FrameObject, ObjectReference, OnlineSceneMemory, ViewSnapshot
from decision.semantic_navigation.search import SearchHistory, camera_view
from decision.semantic_navigation.verification import (
    TargetVerification,
    VerificationSample,
    image_bbox,
    parse_verdict,
    verification_messages,
)
from decision.semantic_navigation.visual_grounding import (
    VisualSearchCandidate,
    VisualSearchDecision,
    annotate_view_candidates_som,
    parse_visual_search_decision,
    project_bbox_to_target,
    project_native_view_candidates,
    project_visual_point_to_target,
    rank_search_candidates,
    render_frontier_snapshots,
    render_topdown_minimap,
    visual_search_messages,
)
from decision.vision.vlm_scene import encode_image_b64
from memory.spatial.places import PlaceCatalog, PlaceCatalogError, PlaceRef
from memory.spatial.visibility import DepthView
from runtime.module import skill
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import Image
from runtime.tf.frames import map_frame_id

if TYPE_CHECKING:
    from decision.frontiers.scorer import FrontierScorer
    from decision.goals.resolver import GoalResolver
    from decision.semantic_navigation.execution_critic import ExecutionCritic
    from decision.semantic_navigation.visual_policy import FastVisionClient
    from runtime.stream import Out

logger = logging.getLogger("decision.modules.semantic_planner")
SEMANTIC_PLANNER_MAP_FRAME_ID = map_frame_id()


def _pkg() -> Any:
    return sys.modules[__package__]


def _candidate_pose(row: Mapping[str, Any]) -> tuple[float, float, float, float]:
    return float(row["x"]), float(row["y"]), float(row["z"]), float(row["yaw"])


class _GroundingMixin:
    if TYPE_CHECKING:
        planner_status: Out[str]
        llm_request: Out[LLMRequest]
        nav_command: Out[str]
        _goal_resolver: GoalResolver | None
        _execution_critic: ExecutionCritic
        _fast_vision: FastVisionClient | None
        _frontier_scorer: FrontierScorer | None

        # Supplied by the instruction, observation and Host portions of SemanticPlannerModule.
        def _symbolic_llm_epoch_is_current(self, epoch: int) -> bool: ...
        def _fail_instruction(self, status: str, *, expected_epoch: int | None = None) -> bool: ...
        def _chat(self, role: str, text: str, phase: str | None = None) -> None: ...
        def _cancel_owned_goals(self, reason: str) -> None: ...
        def _publish_goal_pose_once(
            self, instruction: str, pose: PoseStamped, *, purpose: str = "object", target: ObjectTarget | None = None,
        ) -> bool: ...
        def _dispatch_navigation_goal(
            self, pose: PoseStamped, *, instruction: str, purpose: str, target: ObjectTarget | None = None,
            verification: TargetVerification | None = None, snapshot_id: str = "",
        ) -> GoalExecution: ...

    _scene_memory: OnlineSceneMemory
    _attempt_id: str
    _memory_view: ViewSnapshot | None
    _target_reference: ObjectReference | None
    _visual_search: bool
    _visual_search_pending: dict[str, Any] | None
    _visual_search_history: list[tuple[int, str, str]]
    _visual_search_preparing: bool
    _visual_search_actions: list[str]
    _visual_history_poses: list[tuple[float, float, float]]
    _visual_search_memory: list[str]
    _visual_search_timer: threading.Timer | None
    _visual_search_recheck_s: float
    _visual_search_prefetch_m: float
    _fast_vision_lock: threading.RLock
    _fast_vision_verify_only: bool
    _fast_threshold: float
    _visual_search_lock: threading.RLock
    _instruction_lock: threading.RLock
    _max_visual_candidates: int
    _visual_grounded_targets: dict[str, ObjectTarget]
    _visual_rejected_positions: list[tuple[float, float, float]]
    _visual_demoted_targets: list[tuple[tuple[float, float, float], float, float]]
    _object_candidates: dict[str, str]
    _failed_approach_poses: dict[str, list[tuple[float, float]]]
    _navigation_context: tuple[str, str, int] | None
    _navigation_sequence: int
    _scene_graph_max_age_s: float
    _scene_graph_future_tolerance_s: float
    _robot_pos: tuple[float, float, float] | None
    _current_robot_pose: PoseStamped | None
    _current_goal_pose: PoseStamped | None
    _pending_observation: ObservationRequest | None
    _latest_sg: str | None
    _current_scene_graph: SceneGraph | None
    _last_route_review: dict[str, Any] | None
    _navigation_goals: dict[str, GoalExecution]
    _verification: TargetVerification | None
    _latest_observation: SemanticObservation | None
    _latest_observation_rx_mono: float
    _observation_boundary: tuple[int, str, int] | None
    _search: SearchHistory | None
    _backends: BackendManager | None
    _active_goal: GoalExecution | None
    _critic_last_pose_key: tuple[float, float, float, float] | None
    _critic_doorways_rev: int
    _critic_notes: list[str]
    _resolve_count: int
    _frontier_count: int
    _symbolic_llm_instruction_epoch: int
    _current_instruction: str
    _latest_observation_sequence: int
    _approach_dist: float
    _streaming_visual_search: bool
    _verification_lock: threading.RLock
    _verification_timer: threading.Timer | None

    def _map_sample_is_stale(self, sg: SceneGraph | PoseStamped) -> bool:
        frame_id = str(getattr(sg, "frame_id", "") or "")
        if frame_id != SEMANTIC_PLANNER_MAP_FRAME_ID:
            return True
        return self._timestamp_is_stale(float(getattr(sg, "ts", 0.0) or 0.0))

    def _timestamp_is_stale(self, ts: float) -> bool:
        if ts <= 0.0 or not math.isfinite(ts):
            return True
        age = float(_pkg().time.time()) - ts
        if age < -self._scene_graph_future_tolerance_s:
            return True
        if self._scene_graph_max_age_s <= 0.0:
            return False
        return age > self._scene_graph_max_age_s

    @staticmethod
    def _wrap_angle_delta_rad(a: float, b: float) -> float:
        return abs(math.atan2(math.sin(a - b), math.cos(a - b)))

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
        if self._visual_search:
            visual_target = self._pending_visual_target()
            if visual_target is not None:
                self._queue_observation_goal(instruction, visual_target.object_id)
                return
            if self._memory_view is not None or self._target_reference is not None:
                self._explore_frontier(instruction)
                return

        match = self._resolve_current(instruction, self._current_scene_graph)
        if match is not None and getattr(match, "action", "navigate") != "explore":
            self._queue_observation_goal(instruction, str(getattr(match, "candidate_id", "")))
            return
        if self._visual_search and self._search is None and self._recall_landmark(instruction):
            return
        if match is None and self._try_vector_memory(instruction):
            return
        if self._last_vector_memory_query_only and not self._visual_search:
            return
        self._explore_frontier(instruction)

    def _resolve_current(self, instruction: str, source: SceneGraph) -> Any:
        if self._goal_resolver is None:
            return None
        try:
            self._goal_resolver.maybe_reload_kg()
            grounding_scene = self._grounding_scene(source)
            query = parse_object_query(instruction)
            resolver_instruction = instruction
            if query is not None and not query.relation and not any(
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
            resolver = self._goal_resolver
            scene_input: Any = (
                grounding_scene
                if (
                    isinstance(resolver, FastPathMixin)
                    and "fast_resolve" not in getattr(resolver, "__dict__", ())
                )
                else _json.dumps(grounding_scene)
            )
            result = resolver.fast_resolve(
                resolver_instruction,
                scene_input,
                robot_position=(
                    dict(zip(("x", "y", "z"), map(float, self._robot_pos)))
                    if self._robot_pos is not None
                    else None
                ),
                **({"excluded_object_ids": excluded} if excluded else {}),
            )
            if result and result.confidence >= self._fast_threshold:
                self._resolve_count += 1
                return result
        except Exception:
            logger.exception("Fast path resolution failed")
        return None

    def _recall_landmark(self, instruction: str, *, after_verification: TargetVerification | None = None) -> bool:
        query_obj = parse_object_query(instruction)
        if query_obj is not None:
            query_text = query_obj.phrase if query_obj.anchor else query_obj.label.replace("_", " ")
        else:
            query_text = instruction
        mem_hits = self._scene_memory.matching_sites(query_text)
        tried_positions = [
            t.position
            for oid, t in self._visual_grounded_targets.items()
            if oid in self._object_candidates
        ]
        for lm in mem_hits[:3]:
            if lm.conf < 0.55 and not lm.confirmed:
                continue
            if after_verification and not self._scene_memory.seen_together(after_verification.target.site, lm.site):
                continue
            pos = (lm.x, lm.y, lm.z)
            if self._visual_candidate_already_rejected(pos, self._current_robot_pose, site=lm.site):
                continue
            if any(math.hypot(pos[0] - tp[0], pos[1] - tp[1]) <= 1.2
                   and not self._separate_candidate(lm.site, tp) for tp in tried_positions):
                continue
            mem_id = f"memory-target-{self._symbolic_llm_instruction_epoch}-{len(self._visual_grounded_targets)}"
            mem_target = ObjectTarget(
                object_id=mem_id,
                label=lm.label,
                position=pos,
                site=lm.site,
            )
            self._visual_grounded_targets[mem_id] = mem_target
            self._last_visual_search_reason = f"memory_hit({mem_target.label}@{pos[0]:.1f},{pos[1]:.1f})"
            self._chat(
                "assistant",
                f"Recalling {mem_target.label} from spatial memory near ({pos[0]:.1f}, {pos[1]:.1f}); verifying.",
                phase="visual_search",
            )
            self._queue_observation_goal(instruction, mem_id, after_verification=after_verification)
            return True
        return False

    @staticmethod
    def _grounding_scene(source: SceneGraph) -> dict:
        # Only measurements from this capture can be current object-goal candidates.
        scene = source.to_dict()
        scene["objects"] = [obj for obj in scene["objects"] if obj["ts"] == scene["ts"]]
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
            if self._visual_search:
                target = self._visual_grounded_targets.get(object_id)
                if (
                    target is not None
                    and (not target.site or self._scene_memory.has_site(target.site))
                    and not self._visual_candidate_already_rejected(target.position, self._current_robot_pose, site=target.site)
                    and all(math.isfinite(v) for v in target.position)
                ):
                    return target
            return None
        # Scene graphs can retain a track after its last actual observation.
        if obj.position is None or self._timestamp_is_stale(float(obj.ts)):
            return None
        position = (float(obj.position.x), float(obj.position.y), float(obj.position.z))
        if not all(math.isfinite(v) for v in position):
            return None
        site = next((
            n.site for n in self._scene_memory.nodes
            if object_id and n.track == object_id and n.last_seen == obj.ts
        ), "")
        return ObjectTarget(object_id, obj.label, position, site)

    def _queue_observation_goal(
        self, instruction: str, object_id: str, *, after_verification: TargetVerification | None = None,
    ) -> None:
        active = self._active_goal
        if (
            active is not None
            and active.purpose == "search"
            and not active.terminal
            and self._search is not None
            and not self._streaming_visual_search
        ):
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
        max_candidates = self._max_visual_candidates if self._visual_search else 3
        if object_id not in self._object_candidates and len(self._object_candidates) >= max_candidates:
            self.planner_status.publish("TARGET_SEARCH_EXHAUSTED")
            if after_verification is None or after_verification.terminal:
                self._fail_instruction("TARGET_SEARCH_EXHAUSTED")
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
        if request.target.site and not self._scene_memory.has_site(request.target.site):
            return False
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

    def _prioritize_observation_candidates(
        self,
        request: ObservationRequest,
        candidates: list[tuple[float, PoseStamped]],
        standoffs: Sequence[float],
        changing_view: TargetVerification | None,
    ) -> list[tuple[float, PoseStamped]]:
        blocked_poses: list[tuple[float, float]] = []
        if request.target.site:
            for ev in self._scene_memory._site_events(sites={request.target.site}).get(request.target.site, ()):
                if ev.state in {"blocked", "partial"} and ev.observer is not None:
                    blocked_poses.append((float(ev.observer[0]), float(ev.observer[1])))
        if changing_view is not None:
            blocked_poses.extend((float(vp[0]), float(vp[1])) for vp in changing_view.viewpoints)
        if not blocked_poses:
            return candidates
        blocked_poses = list(dict.fromkeys(blocked_poses))
        tx, ty, _ = request.target.position
        rx, ry, rz = float(request.robot_pose.x), float(request.robot_pose.y), float(request.robot_pose.z)

        commands = self._backends.get("nav.commands") if self._backends else None
        dmap = getattr(commands, "depth_map", None) if commands is not None else None
        if dmap is not None and hasattr(dmap, "grid"):
            lock = getattr(dmap, "_lock", None)
            with lock if lock is not None else nullcontext():
                grid = np.asarray(dmap.grid, dtype=np.uint8).copy()
                origin = float(getattr(dmap, "origin", 0.0))
                res = float(getattr(dmap, "res", 0.20))
            if grid.ndim == 2 and grid.size > 0 and res > 0.0:
                hint = MemorySiteHint(
                    site=request.target.site or request.target.object_id,
                    label=request.target.label,
                    position=request.target.position,
                    state="blocked",
                    age_s=0.0,
                    blocked_observer_poses=tuple(blocked_poses),
                )
                nbv = propose_inspection_views(
                    grid,
                    origin,
                    res,
                    hint,
                    (rx, ry),
                    robot_z=rz,
                    radii=tuple(float(d) for d in standoffs) or (float(self._approach_dist),),
                    n_angles=16,
                    max_views=6,
                )
                if nbv:
                    nbv_cands = [
                        (
                            round(math.hypot(c.x - tx, c.y - ty), 3),
                            PoseStamped(
                                Pose(Vector3(float(c.x), float(c.y), rz), Quaternion.from_yaw(float(c.yaw))),
                                frame_id=request.robot_pose.frame_id,
                            ),
                        )
                        for c in nbv
                    ]
                    deduped = [
                        pair
                        for pair in candidates
                        if not any(math.hypot(pair[1].x - np_p.x, pair[1].y - np_p.y) < 0.25 for _, np_p in nbv_cands)
                    ]
                    return nbv_cands + deduped

        blocked_az = [
            math.atan2(oy - ty, ox - tx)
            for ox, oy in blocked_poses
            if math.hypot(ox - tx, oy - ty) > 1e-4
        ]
        if not blocked_az:
            return candidates

        def _escape_score(pair: tuple[float, PoseStamped]) -> float:
            _, pose = pair
            az = math.atan2(float(pose.y) - ty, float(pose.x) - tx)
            occ_esc = min(0.5 * (1.0 - math.cos(az - b)) for b in blocked_az)
            travel_m = math.hypot(float(pose.x) - rx, float(pose.y) - ry)
            return occ_esc / (1.0 + 0.25 * travel_m)

        return sorted(candidates, key=_escape_score, reverse=True)

    def _select_observation_goal(self, request: ObservationRequest, preview: Any) -> None:
        """Check bounded hypotheses through the registered native read-only RPC."""
        try:
            state = self._verification if request.verification_task_id else None
            changing_view = state if state is not None and state.target.object_id == request.target.object_id else None
            standoffs = dynamic_standoff_radii(request.target, request.robot_pose, self._approach_dist)
            if changing_view and self._visual_search and request.target.object_id in self._visual_grounded_targets:
                cur_d = math.hypot(
                    float(request.robot_pose.x) - float(request.target.position[0]),
                    float(request.robot_pose.y) - float(request.target.position[1]),
                )
                if cur_d <= 1.26:
                    min_step_out = max(1.05, cur_d + 0.06)
                    standoffs = tuple(sorted(standoffs, key=lambda d: (0 if d >= min_step_out else 1, d)))
            candidates = [
                (dist_m, pose)
                for dist_m in standoffs
                for pose in observation_candidates(request.target, request.robot_pose, dist_m)
            ]
            if changing_view and self._visual_search and request.target.object_id in self._visual_grounded_targets:
                tx, ty, _ = request.target.position
                rx, ry, rz = float(request.robot_pose.x), float(request.robot_pose.y), float(request.robot_pose.z)
                cur_dist = math.hypot(rx - tx, ry - ty)
                to_target_yaw = math.atan2(ty - ry, tx - rx)
                heading_err = abs(
                    math.atan2(
                        math.sin(float(request.robot_pose.yaw) - to_target_yaw),
                        math.cos(float(request.robot_pose.yaw) - to_target_yaw),
                    )
                )
                if heading_err > 0.45 and cur_dist >= 1.80:
                    bearing = math.atan2(ry - ty, rx - tx)
                    radial: list[tuple[float, PoseStamped]] = []
                    last_rd: float | None = None
                    for step_m in (0.95, 0.65):
                        rd = round(max(1.15, cur_dist - step_m), 3)
                        if cur_dist - rd < 0.45:
                            continue
                        if last_rd is not None and abs(rd - last_rd) < 0.15:
                            continue
                        last_rd = rd
                        px, py = tx + rd * math.cos(bearing), ty + rd * math.sin(bearing)
                        radial.append((
                            rd,
                            PoseStamped(
                                Pose(Vector3(px, py, rz), Quaternion.from_yaw(math.atan2(ty - py, tx - px))),
                                frame_id=request.robot_pose.frame_id,
                            ),
                        ))
                    if radial:
                        candidates = radial + candidates
                elif cur_dist <= 1.30 and not any(d >= max(1.05, cur_dist + 0.32) for d in standoffs):
                    # Step radially back when every nominal standoff sits inside the 0.30 m viewpoint dedup radius.
                    rd = round(min(1.56, max(1.32, cur_dist + 0.34)), 3)
                    if rd - cur_dist >= 0.30:
                        back_bearing = math.atan2(ry - ty, rx - tx)
                        bx, by = tx + rd * math.cos(back_bearing), ty + rd * math.sin(back_bearing)
                        candidates = [
                            (
                                rd,
                                PoseStamped(
                                    Pose(Vector3(bx, by, rz), Quaternion.from_yaw(math.atan2(ty - by, tx - bx))),
                                    frame_id=request.robot_pose.frame_id,
                                ),
                            ),
                            *candidates,
                        ]
            candidates = self._prioritize_observation_candidates(request, candidates, standoffs, changing_view)
            failed_xy = tuple(self._failed_approach_poses.get(request.target.object_id, ()))
            for dist_m, pose in candidates:
                if not self._observation_request_is_current(request):
                    return
                if changing_view and any(math.hypot(pose.x - old[0], pose.y - old[1]) < 0.30
                                         for old in [*changing_view.viewpoints, (request.robot_pose.x, request.robot_pose.y)]):
                    continue
                if not changing_view and failed_xy and any(
                    math.hypot(pose.x - fx, pose.y - fy) < 0.40 for fx, fy in failed_xy
                ):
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
                if changing_view:
                    path_pts = result["path"]
                    if len(path_pts) >= 2 and isinstance(path_pts[0], Mapping) and "x" in path_pts[0] and "y" in path_pts[0]:
                        path_len = sum(
                            math.hypot(
                                float(path_pts[i]["x"]) - float(path_pts[i - 1]["x"]),
                                float(path_pts[i]["y"]) - float(path_pts[i - 1]["y"]),
                            )
                            for i in range(1, len(path_pts))
                        )
                        cur_obs_d = math.hypot(
                            float(request.robot_pose.x) - float(request.target.position[0]),
                            float(request.robot_pose.y) - float(request.target.position[1]),
                        )
                        if path_len > max(4.5, cur_obs_d + 3.0):
                            continue
                target = self._observed_target(request.target.object_id)
                if target is None or math.dist(target.position, request.target.position) > self._goal_republish_position_epsilon_m:
                    self.planner_status.publish("WAITING_FOR_FRESH_TARGET")
                    return
                robot = self._current_robot_pose
                if robot is None or self._map_sample_is_stale(robot):
                    self.planner_status.publish("WAITING_FOR_MAP_POSE")
                    return
                with self._instruction_lock:
                    with self._verification_lock:
                        if not self._observation_request_is_current(request):
                            return
                        pose.ts = _pkg().time.time()
                        # Retire the preview and register its task before another verification retry.
                        self._pending_observation = None
                        self._observation_retry_after = 0.0
                        self._active_target_standoff_m = float(dist_m)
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
            if self._visual_search and request.target.object_id in self._visual_grounded_targets and not changing_view:
                self._failed_approach_poses.pop(request.target.object_id, None)
                pos = request.target.position
                az = math.atan2(
                    float(request.robot_pose.y) - float(pos[1]),
                    float(request.robot_pose.x) - float(pos[0]),
                )
                self._visual_demoted_targets.append((pos, az, _pkg().time.monotonic() + 6.0))
            if changing_view:
                self._finish_target_verification(state, "uncertain", "no_reachable_untried_viewpoint")
            elif state is not None:
                self.planner_status.publish(state.status)
                self._continue_object_search(state)
            else:
                self._observation_retry_after = _pkg().time.monotonic() + 1.0
                self.planner_status.publish("OBSERVATION_PATH_BLOCKED")
                if (
                    self._visual_search
                    and self._backends is not None
                    and callable(getattr(self._backends.get("nav.commands"), "query_semantic_views", None))
                ):
                    with self._instruction_lock:
                        if self._symbolic_llm_epoch_is_current(request.instruction_epoch) and self._active_goal is None:
                            self._explore_frontier(request.instruction)
        except Exception:
            logger.exception("Native observation-goal preview failed")
            if self._observation_request_is_current(request):
                self.planner_status.publish("OBSERVATION_PLANNER_UNAVAILABLE")
        finally:
            if self._pending_observation is request:
                self._pending_observation = None
                # Do not repeat all approach previews on every perception frame.
                self._observation_retry_after = _pkg().time.monotonic() + 1.0

    # Vector Memory Search

    def _vector_memory_allows_navigation(self, result: dict[str, Any], vector_memory: Any) -> bool:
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

        stats_fn = getattr(vector_memory, "get_memory_stats", None)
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
        if self._search is not None:
            return False
        if self._backends is None or self._backends.vector_memory is None:
            return False
        try:
            raw = self._backends.vector_memory.query_location(instruction)
            # query_location is a @skill method returning JSON string
            result = _json.loads(raw) if isinstance(raw, str) else raw
            if not result.get("found"):
                return False
            if not self._vector_memory_allows_navigation(result, self._backends.vector_memory):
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
            if self._visual_search and parse_object_query(instruction) is not None:
                # An embedding describes the observer's view. Recover that exact pose and yaw
                # or continue normal object search without converting it into a place goal.
                view = self._scene_memory.match_snapshot(best)
                self._memory_view = view if view and self._scene_memory.can_revisit(view, instruction) else None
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

    def _active_clock_ts(self, search: SearchHistory | None = None) -> float:
        obs = self._latest_observation
        robot = self._current_robot_pose
        meta = getattr(self, "metacognition", None) or getattr(self, "_metacognition", None)
        raw = [
            getattr(obs, "source_ts", None) if obs is not None else None,
            getattr(robot, "ts", None) if robot is not None else None,
            getattr(self, "_latest_observation_source_ts", None),
            getattr(meta, "_last_ts", None) if meta is not None else None,
        ]
        if search is not None:
            raw.extend((getattr(search, "after_ts", None), getattr(search, "started_ts", None)))
        stamps = [
            float(v)
            for v in raw
            if isinstance(v, (int, float))
            and not isinstance(v, bool)
            and math.isfinite(float(v))
            and float(v) > 0.0
        ]
        return max(stamps) if stamps else _pkg().time.time()

    def _queue_search_view(self, instruction: str, query: Any, preview: Any) -> None:
        active = self._active_goal
        if active is not None and not active.terminal:
            return
        observation, context = self._latest_observation, self._navigation_context
        boundary, robot = self._observation_boundary, self._current_robot_pose
        if (observation is None or self._timestamp_is_stale(observation.source_ts)
                or context is None or boundary is None or robot is None):
            self.planner_status.publish("SEARCH_WAITING_FOR_OBSERVATION")
            return
        search = self._search
        if search is None:
            search = self._search = SearchHistory(
                instruction,
                self._symbolic_llm_instruction_epoch,
                context,
                boundary,
                started_ts=self._active_clock_ts(),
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
        if self._memory_view is not None:
            # A previous camera view is a search waypoint, never an object confirmation.
            snap, self._memory_view = self._memory_view, None
            candidate = {"x": snap.x, "y": snap.y, "z": snap.z, "yaw": snap.yaw, "snapshot_id": snap.snapshot_id}
            self._last_visual_search_reason = f"revisit({snap.snapshot_id})"
            self.planner_status.publish("CHECKING_OBSERVATION_PATH")
            _pkg().threading.Thread(
                target=self._select_and_dispatch_search_candidate,
                args=(search, preview, [candidate], False), kwargs={"manage_pending": True},
                daemon=True, name="semantic-revisit",
            ).start()
            return
        if search.revisit_id or (self._target_reference and not self._visual_search_step_seq):
            # Inspect the current RGB-D frame before choosing a same-class object by label.
            search.revisit_id = ""
            if self._visual_llm_available() and self._dispatch_visual_search_request(
                search, preview, observation, robot, [], [], False, midroute=False,
            ):
                return
        if not callable(query):
            search.pending = False
            self._fail_instruction("SEARCH_QUERY_UNAVAILABLE", expected_epoch=search.instruction_epoch)
            return
        self.planner_status.publish("SEARCH_QUERYING_VIEWS")
        _pkg().threading.Thread(
            target=self._select_search_view, args=(search, query, preview, view),
            daemon=True, name="semantic-search",
        ).start()

    def _reset_visual_search_state(self) -> None:
        with self._visual_search_lock:
            if self._visual_search_timer is not None:
                self._visual_search_timer.cancel()
                self._visual_search_timer = None
            self._visual_search_pending = None
            self._visual_search_last_check_s = 0.0
            self._visual_search_history.clear()
            self._visual_search_actions.clear()
            self._visual_search_step_seq = 0
            self._visual_grounded_targets.clear()
            self._visual_rejected_positions.clear()
            self._visual_demoted_targets.clear()
            self._failed_approach_poses.clear()
            self._visual_history_poses.clear()
            self._visual_search_memory.clear()
            self._active_target_standoff_m = float(self._approach_dist)
            if not self._persist_scene_memory:
                self._scene_memory.reset()
            self._last_visual_search_reason = ""
        with self._fast_vision_lock:
            self._fast_vision_pending = False
            self._fast_vision_last_s = 0.0
            self._fast_vision_hits.clear()
            self._fast_vision_calls = 0
            self._fast_vision_triggers = 0
            self._fast_vision_verify_hits = 0
        self._execution_critic.reset()
        self._critic_notes.clear()
        self._critic_last_pose_key = None
        self._critic_wake_pending = False
        self._route_review_last_mono = -100.0
        self._last_route_review = None

    def set_room_affinity(self, instruction: str, affinity: Mapping[str, float]) -> None:
        """Register zero-shot room affinity deltas for an unseen instruction."""
        self._scene_memory.set_room_affinity_override(instruction, affinity)

    def frontier_room_prior(self, x: float, y: float) -> float:
        if not self._current_instruction:
            return 0.0
        return self._scene_memory.frontier_room_prior(x, y, self._current_instruction)

    def record_view_snapshot(
        self,
        obs: SemanticObservation,
        *,
        landmarks: Sequence[Mapping[str, Any]] = (),
    ) -> None:
        """Ingest landmark observations into 3D scene memory and retain sparse directional snapshots."""
        robot = obs.robot_pose
        if robot is None or obs.image is None:
            return
        # A fused scene may retain objects that are no longer in the image.
        detections = obs.detections if obs.status == "positive" else ()
        bgr = obs.image.to_bgr().data
        height, width = bgr.shape[:2]
        camera = None
        raw_depth = self._extract_depth_raw(obs)
        info = obs.camera_info
        camera = self._build_depth_view(obs, height, width, raw_depth)
        tracks = {
            (obj.label, tuple(obj.bbox_2d)): obj.id for obj in obs.scene_graph.objects
            if obj.ts == obs.source_ts and obj.bbox_2d
        } if obs.scene_graph is not None else {}
        objects: list[FrameObject] = []
        for obj in detections:
            label = obj.label.strip().lower()
            if obj.position is None or not label or label == "person":
                continue
            xyz = (float(obj.position.x), float(obj.position.y), float(obj.position.z))
            if not all(math.isfinite(v) for v in xyz):
                continue
            track = tracks.get((obj.label, tuple(obj.bbox_2d)), obj.id)
            box = image_bbox(obj.bbox_2d, width, height)
            objects.append(FrameObject(ObjectTarget(track, label, xyz), float(obj.confidence), box))
        labels = [obj.label for obj in detections]
        labels.extend(str(lm["label"]) for lm in landmarks if lm.get("label"))
        if landmarks and raw_depth is not None and info is not None and obs.map_from_camera is not None:
            depth, scale = raw_depth
            geometry = depth, info, obs.map_from_camera
            min_depth, max_depth, min_z, max_z = 0.25, 9.0, 0.1, 2.8
            for lm in landmarks:
                label = str(lm.get("label") or "").strip().lower()
                if not label:
                    continue
                bbox, point = lm.get("bbox"), lm.get("point_norm")
                grounded = None
                if bbox is not None:
                    grounded = project_bbox_to_target(
                        bbox, *geometry, object_id="lm", label=label, depth_scale=scale,
                        min_depth=min_depth, max_depth=max_depth, min_z=min_z, max_z=max_z,
                    )
                if grounded is None and point is not None:
                    grounded = project_visual_point_to_target(
                        float(point[0]), float(point[1]), *geometry, object_id="lm", label=label, depth_scale=scale,
                        min_depth=min_depth, max_depth=max_depth, min_z=min_z, max_z=max_z,
                    )
                if grounded is None:
                    continue
                target, bounds = grounded
                if any(o.target.label == label and (
                    o.target.position == target.position or o.covers(target.position, camera, "", "")
                ) for o in objects):
                    continue
                box = image_bbox(list(bounds), width, height)
                objects.append(FrameObject(target, float(lm.get("conf", 0.5) or 0.5), box))

        FrameObject.measure_many(objects, bgr, camera)
        with self._visual_search_lock:
            changed, reviews = self._scene_memory.observe_frame(
                objects, camera, ts=obs.source_ts, sequence=obs.sequence, source_generation=obs.source_generation,
                supplement=bool(landmarks),
            )
            self._scene_memory.record_snapshot(
                bgr, robot.x, robot.y, robot.z, robot.yaw, labels=labels,
                ts=obs.source_ts, sequence=obs.sequence, objects=tuple(o.target for o in objects),
                changed=changed, reviews=reviews, regions=tuple(objects), source_generation=obs.source_generation,
                **self._snapshot_rgbd_kwargs(obs, camera, (height, width)),
            )

    def _build_depth_view(
        self,
        obs: SemanticObservation,
        height: int,
        width: int,
        raw_depth: tuple[np.ndarray, float] | None = None,
    ) -> DepthView | None:
        depth_pair = raw_depth if raw_depth is not None else self._extract_depth_raw(obs)
        info = obs.camera_info
        if depth_pair is None or info is None or obs.map_from_camera is None:
            return None
        mat = np.asarray(obs.map_from_camera, dtype=np.float64)
        if (mat.shape == (4, 4) and np.isfinite(mat).all() and info.fx > 0 and info.fy > 0
                and depth_pair[0].shape == (height, width)):
            intrinsics = np.array([[info.fx, 0, info.cx], [0, info.fy, info.cy], [0, 0, 1.0]])
            return DepthView(*depth_pair, intrinsics, mat, self._obs_depth_bounds(obs))
        return None

    def _snapshot_rgbd_kwargs(
        self,
        obs: SemanticObservation | None,
        camera: DepthView | None = None,
        image_hw: tuple[int, int] | None = None,
    ) -> dict[str, Any]:
        if obs is None:
            return {}
        if camera is None and image_hw is not None:
            camera = self._build_depth_view(obs, image_hw[0], image_hw[1])
        if camera is None:
            return {}
        depth_f32 = self._extract_depth_f32(obs)
        if depth_f32 is None or depth_f32.shape != camera.depth.shape:
            return {}
        kwargs: dict[str, Any] = {
            "depth": depth_f32,
            "K": camera.intrinsics,
            "cam_to_world": camera.map_from_camera,
        }
        info = obs.camera_info
        d_vec = getattr(info, "D_vector", None) if info is not None else None
        if d_vec is not None:
            kwargs["D"] = np.asarray(d_vec, dtype=np.float64)
        return kwargs

    def _separate_candidate(self, site: str, previous: tuple[float, float, float]) -> bool:
        """Only co-visible objects can disambiguate a nearby semantic mismatch."""
        return bool(site) and any(
            target.position == previous and self._object_candidates.get(oid) == "mismatch"
            and self._scene_memory.seen_together(site, target.site)
            for oid, target in self._visual_grounded_targets.items()
        )

    def _visual_candidate_already_rejected(
        self,
        xyz: tuple[float, float, float],
        robot_pose: PoseStamped | None = None,
        *,
        site: str = "",
    ) -> bool:
        if any(math.hypot(xyz[0] - pos[0], xyz[1] - pos[1]) < 0.95
               and not self._separate_candidate(site, pos) for pos in self._visual_rejected_positions):
            return True
        if not self._visual_demoted_targets:
            return False
        now_mono = _pkg().time.monotonic()
        for pos, old_az, expires_at in self._visual_demoted_targets:
            if math.hypot(xyz[0] - pos[0], xyz[1] - pos[1]) >= 1.25 or now_mono >= expires_at:
                continue
            if robot_pose is None:
                return True
            cur_az = math.atan2(float(robot_pose.y) - float(xyz[1]), float(robot_pose.x) - float(xyz[0]))
            if self._wrap_angle_delta_rad(cur_az, old_az) < math.radians(45.0):
                return True
        return False

    def _duplicate_visual_target_id(self, xyz: tuple[float, float, float]) -> str | None:
        for oid, existing in self._visual_grounded_targets.items():
            if math.hypot(xyz[0] - existing.position[0], xyz[1] - existing.position[1]) <= 0.85:
                return oid
        return None

    def _pending_visual_target(self) -> ObjectTarget | None:
        if not self._visual_search:
            return None
        for target in reversed(list(self._visual_grounded_targets.values())):
            stage = self._object_candidates.get(target.object_id, "")
            if stage in {"mismatch", "uncertain", "path_blocked"}:
                continue
            if target.site and not self._scene_memory.has_site(target.site):
                continue
            if self._visual_candidate_already_rejected(target.position, self._current_robot_pose, site=target.site):
                continue
            return target
        return None

    @staticmethod
    def _extract_depth_f32(obs: SemanticObservation) -> np.ndarray | None:
        depth, info = obs.depth, obs.camera_info
        if depth is None or info is None:
            return None
        arr = np.asarray(depth.data)
        if arr.ndim != 2:
            return None
        depth_f32 = arr.astype(np.float32)
        if arr.dtype.kind in "ui":
            raw_scale = obs.depth_scale_m if obs.depth_scale_m is not None else info.depth_scale
            scale = float(raw_scale) if raw_scale is not None else 0.0
            if not math.isfinite(scale) or scale <= 0.0:
                return None
            depth_f32 *= scale
        return depth_f32

    @staticmethod
    def _extract_depth_raw(obs: SemanticObservation) -> tuple[np.ndarray, float] | None:
        depth, info = obs.depth, obs.camera_info
        if depth is None or info is None:
            return None
        arr = np.asarray(depth.data)
        if arr.ndim != 2 or arr.size == 0:
            return None
        if arr.dtype == np.uint16:
            raw_scale = obs.depth_scale_m if obs.depth_scale_m is not None else info.depth_scale
            scale = float(raw_scale) if raw_scale is not None else 0.0
            if not math.isfinite(scale) or scale <= 0.0:
                return None
            return arr, scale
        if arr.dtype.kind in "ui":
            raw_scale = obs.depth_scale_m if obs.depth_scale_m is not None else info.depth_scale
            scale = float(raw_scale) if raw_scale is not None else 0.0
            if not math.isfinite(scale) or scale <= 0.0:
                return None
            return (arr.astype(np.float32) * scale), 1.0
        if arr.dtype in (np.float32, np.float64):
            return arr, 1.0
        return arr.astype(np.float32), 1.0

    @classmethod
    def _has_valid_depth(cls, obs: SemanticObservation) -> bool:
        return cls._extract_depth_raw(obs) is not None

    @staticmethod
    def _obs_depth_bounds(obs: SemanticObservation) -> tuple[float, float]:
        min_d, max_d = 0.35, 20.0
        if obs.depth_range_m is not None and len(obs.depth_range_m) == 2:
            lo, hi = float(obs.depth_range_m[0]), float(obs.depth_range_m[1])
            if math.isfinite(lo) and math.isfinite(hi) and 0.0 < lo < hi:
                min_d, max_d = max(0.1, lo), hi
        return min_d, max_d

    @staticmethod
    def _target_min_z(instruction: str) -> float | None:
        lower = str(instruction or "").lower()
        if any(tok in lower for tok in ("mat", "rug", "carpet", "pad", "floor", "mark", "line", "垫", "毯", "地标", "标线")):
            return None
        return 0.15

    @staticmethod
    def _target_max_z(instruction: str) -> float | None:
        lower = str(instruction or "").lower()
        if any(tok in lower for tok in ("ceiling", "roof", "lamp", "light", "beam", "pipe", "sign", "天花板", "顶", "灯", "牌", "管")):
            return None
        return 2.6

    def _visual_llm_available(self) -> bool:
        llm = self._backends.llm_module if self._backends else None
        return getattr(getattr(llm, "client", None), "supports_vision", False) is True or self._vla_policy is not None

    def _filter_search_candidates(self, search: SearchHistory, candidates: list[dict[str, Any]]) -> list[dict[str, Any]]:
        filtered: list[dict[str, Any]] = []
        robot = self._current_robot_pose
        if robot is not None and self._map_sample_is_stale(robot):
            robot = None
        for candidate in candidates:
            try:
                coordinates = _candidate_pose(candidate)
            except (KeyError, TypeError, ValueError):
                continue
            if not all(math.isfinite(value) for value in coordinates) or search.excludes(coordinates):
                continue
            min_robot_m = 1.2 if self._streaming_visual_search else 0.8
            visited_r = 2.5 if self._streaming_visual_search else 1.5
            if robot is not None and math.hypot(coordinates[0] - robot.x, coordinates[1] - robot.y) < min_robot_m:
                continue
            if any(math.hypot(coordinates[0] - v[0], coordinates[1] - v[1]) < visited_r for v in search.visited_goals):
                continue
            filtered.append(candidate)
        if not filtered and search.visited_goals:
            fallback = [
                c for c in candidates
                if all(k in c for k in ("x", "y", "z", "yaw"))
                and not search.excludes(_candidate_pose(c))
            ]
            if robot is not None:
                away = [
                    c for c in fallback
                    if math.hypot(float(c["x"]) - robot.x, float(c["y"]) - robot.y) >= 0.65
                ]
                if away:
                    fallback = away
            fallback.sort(
                key=lambda c: min(
                    math.hypot(float(c["x"]) - v[0], float(c["y"]) - v[1])
                    for v in search.visited_goals
                ),
                reverse=True,
            )
            return fallback
        return filtered

    def _notify_visual_search_step(
        self,
        pending: dict[str, Any],
        decision: VisualSearchDecision,
        target: ObjectTarget | None,
        *,
        latency_ms: float = 0.0,
        model: str = "",
    ) -> None:
        cb = self._visual_search_step_callback
        if not callable(cb):
            return
        try:
            cb({
                "step": int(pending["step_idx"]),
                "midroute": bool(pending["midroute"]),
                "instruction": pending["search"].instruction,
                "robot_pose": pending["robot"],
                "candidates": list(pending["projected"]),
                "som_bgr": pending["som_bgr"],
                "decision": decision,
                "target": target,
                "latency_ms": float(latency_ms),
                "model": str(model or ""),
                "critic_alerts": list(self._critic_notes[-3:]),
            })
        except Exception:
            logger.debug("visual_search_step_callback failed", exc_info=True)

    @classmethod
    def _encode_prompt_history(
        cls,
        robot: PoseStamped,
        snaps: Sequence[Any],
        visited_nodes: Sequence[Any],
        history: Sequence[tuple[int, str, str]],
        history_poses: Sequence[tuple[float, float, float]],
    ) -> list[tuple[int, str, str]]:
        if snaps:
            node_tags = {node.snapshot_id: node for node in visited_nodes if node.snapshot_id}
            frames: list[tuple[int, str, str]] = []
            for idx, snap in enumerate(snaps, 1):
                if len(snaps) > 1 and snap is snaps[-1]:
                    dist = math.hypot(snap.x - float(robot.x), snap.y - float(robot.y))
                    ang = cls._wrap_angle_delta_rad(snap.yaw, float(robot.yaw))
                    if dist < 0.35 and ang < math.radians(12.0):
                        continue
                b64 = snap.jpeg_b64()
                if not b64:
                    continue
                tail = snap.snapshot_id.rsplit("_", 1)[-1]
                step_num = int(tail) if snap.snapshot_id.startswith("snap_") and tail.isdigit() else idx
                tags = [snap.snapshot_id]
                if snap.room and snap.room != "unknown":
                    tags.append(snap.room)
                vnode = node_tags.get(snap.snapshot_id)
                if vnode is not None and vnode.rejected_branches:
                    tags.append(f"rejected={','.join(vnode.rejected_branches[-2:])}")
                elif vnode is not None and vnode.visits > 1:
                    tags.append(f"junction(x{vnode.visits})")
                if snap.note:
                    tags.append(snap.note)
                frames.append((step_num, b64, " ".join(tags)))
            if frames:
                return frames[:4]

        if not history:
            return []
        anchor_coords = [
            (node.x, node.y)
            for node in visited_nodes
            if node.visits > 1 or node.rejected_branches
        ]
        key_indices: list[int] = []
        if anchor_coords and len(history_poses) == len(history):
            for idx, (hx, hy, _hyaw) in enumerate(history_poses):
                if any(math.hypot(hx - ax, hy - ay) <= 2.2 for ax, ay in anchor_coords):
                    key_indices.append(idx)
        return select_uniform_history(history, max_frames=4, key_indices=key_indices)

    def _select_prompt_history(self, robot: PoseStamped) -> list[tuple[int, str, str]]:
        return self._encode_prompt_history(
            robot,
            self._scene_memory.select_history_snapshots(max_frames=5),
            self._scene_memory.visited_nodes,
            list(self._visual_search_history),
            list(self._visual_history_poses),
        )

    def _dispatch_visual_search_request(
        self,
        search: SearchHistory,
        preview: Any,
        obs: SemanticObservation,
        robot: PoseStamped,
        projected: list[VisualSearchCandidate],
        raw_candidates: list[dict[str, Any]],
        had_history: bool,
        *,
        midroute: bool,
        prefetch: bool = False,
    ) -> bool:
        if not self._search_is_current(search):
            return False
        request_id = f"semantic-visual-search-{uuid.uuid4().hex}"
        with self._visual_search_lock:
            if self._visual_search_pending is not None or self._visual_search_preparing:
                return False
            self._visual_search_preparing = True
            self._visual_search_step_seq += 1
            step_idx = self._visual_search_step_seq
            view_snapshots = self._scene_memory.snapshots
            rejected_snap = list(self._visual_rejected_positions)
            demoted_snap = [pos for pos, _, _ in self._visual_demoted_targets]
            actions_snap = list(self._visual_search_actions)
            memory_snap = list(self._visual_search_memory)
            critic_snap = list(self._critic_notes)
            topo_snap = self._latest_topo_summary.strip()
            history_snaps = self._scene_memory.select_history_snapshots(max_frames=5)
            visited_nodes_snap = self._scene_memory.visited_nodes
            hist_fallback = list(self._visual_search_history)
            hist_poses_fallback = list(self._visual_history_poses)

        try:
            bgr_src = obs.image.to_bgr().data
            som_bgr = annotate_view_candidates_som(
                bgr_src,
                projected,
                step_idx=step_idx,
                instruction=search.instruction,
                status_text="midroute" if midroute else "search",
            )
            topdown_bgr = None
            frontier_collage_bgr = None
            if not midroute and projected:
                topdown_bgr = render_topdown_minimap(
                    robot,
                    projected,
                    views=search.views,
                    visited_goals=search.visited_goals,
                    rejected_targets=rejected_snap,
                    demoted_targets=demoted_snap,
                )
                frontier_collage_bgr = render_frontier_snapshots(projected, view_snapshots)
            scene_note = self._scene_memory.summarize_for_prompt(
                (robot.x, robot.y),
                projected if not midroute else (),
            )
            combined_topo = " | ".join(p for p in (topo_snap, scene_note.strip()) if p)
            som_b64 = encode_image_b64(som_bgr)
            history_frames = self._encode_prompt_history(
                robot,
                history_snaps,
                visited_nodes_snap,
                hist_fallback,
                hist_poses_fallback,
            )
            messages = visual_search_messages(
                search.instruction,
                som_bgr,
                projected,
                robot,
                recent_actions=actions_snap,
                history_frames=history_frames,
                rejected_targets=rejected_snap,
                demoted_targets=demoted_snap,
                scene_memory=memory_snap,
                topo_summary=combined_topo,
                critic_notes=critic_snap,
                topdown_bgr=topdown_bgr,
                frontier_collage_bgr=frontier_collage_bgr,
                som_b64=som_b64,
                reference_url=self._target_reference.image_url if self._target_reference else "",
            )
        except Exception:
            with self._visual_search_lock:
                self._visual_search_preparing = False
            logger.exception("Visual search prompt preparation failed")
            return False

        with self._visual_search_lock:
            self._visual_search_preparing = False
            if not self._search_is_current(search) or self._visual_search_pending is not None:
                return False
            self._visual_search_last_check_s = _pkg().time.monotonic()
            self._visual_search_pending = {
                "request_id": request_id,
                "search": search,
                "preview": preview,
                "obs": obs,
                "robot": robot,
                "projected": projected,
                "raw_candidates": list(raw_candidates),
                "had_history": had_history,
                "midroute": midroute,
                "prefetch": prefetch,
                "moves_at_dispatch": int(search.moves),
                "active_task_id": self._active_goal.task_id if self._active_goal is not None else "",
                "step_idx": step_idx,
                "som_bgr": som_bgr,
                "som_b64": som_b64,
            }
            if self._visual_search_timer is not None:
                self._visual_search_timer.cancel()
            timer = _pkg().threading.Timer(
                self._visual_search_timeout_s,
                self._on_visual_search_timeout,
                args=(request_id,),
            )
            timer.daemon = True
            self._visual_search_timer = timer
            timer.start()
        self.planner_status.publish("SEARCH_VISUAL_REASONING" if not midroute else "SEARCH_MOVING_TO_VIEW")
        if self._vla_policy is not None and not prefetch and self._target_reference is None:
            _pkg().threading.Thread(
                target=self._run_vla_policy_step,
                args=(request_id, bgr_src.copy(), search.instruction, robot, messages),
                daemon=True,
                name="semantic-vla-policy",
            ).start()
            return True
        self.llm_request.publish(
            LLMRequest(
                messages=messages,
                request_id=request_id,
                temperature=0.1,
                caller="SemanticPlannerModule.visual_search",
                reasoning_effort="none",
            )
        )
        return True

    def _run_vla_policy_step(
        self,
        request_id: str,
        bgr: np.ndarray,
        instruction: str,
        robot: PoseStamped,
        fallback_messages: list[dict[str, Any]],
    ) -> None:
        vla = self._vla_policy
        out = vla.predict(bgr, instruction, robot) if vla is not None else None
        if out is not None:
            payload = _json.dumps({
                "target_visible": out.target_visible,
                "object_point": list(out.object_point) if out.object_point is not None else None,
                "affordance_point": list(out.affordance_point) if out.affordance_point is not None else None,
                "candidate_id": out.candidate_id,
                "reason": out.reason,
            })
            self._on_visual_search_response(LLMResponse(request_id=request_id, model="vla_policy", text=payload))
            return
        self.llm_request.publish(
            LLMRequest(
                messages=fallback_messages,
                request_id=request_id,
                temperature=0.1,
                caller="SemanticPlannerModule.visual_search",
                reasoning_effort="none",
            )
        )

    @staticmethod
    def _median_val(vals: Sequence[float]) -> float:
        s = sorted(float(v) for v in vals)
        n = len(s)
        if n == 0:
            return 0.0
        mid = n // 2
        return s[mid] if (n % 2 == 1) else 0.5 * (s[mid - 1] + s[mid])

    @classmethod
    def _fuse_hit_cluster(
        cls,
        cluster: Sequence[tuple[float, tuple[float, float, float], float, tuple[float, float, float]]],
    ) -> tuple[
        tuple[float, float, float],
        list[tuple[float, tuple[float, float, float], float, tuple[float, float, float]]],
    ]:
        """Reject depth/elevation outliers via median+MAD before confidence-weighted fusion."""
        if len(cluster) < 2:
            pos = cluster[0][1] if cluster else (0.0, 0.0, 0.0)
            return pos, list(cluster)
        z_med = cls._median_val([hit[1][2] for hit in cluster])
        z_inliers = [hit for hit in cluster if abs(hit[1][2] - z_med) <= 0.65]
        if len(z_inliers) < 2:
            z_inliers = list(cluster)
        med_xyz = (
            cls._median_val([hit[1][0] for hit in z_inliers]),
            cls._median_val([hit[1][1] for hit in z_inliers]),
            cls._median_val([hit[1][2] for hit in z_inliers]),
        )
        dists = [math.dist(hit[1], med_xyz) for hit in z_inliers]
        cutoff = max(0.45, 2.5 * cls._median_val(dists))
        inliers = [hit for hit, d in zip(z_inliers, dists) if d <= cutoff]
        if len(inliers) < 2:
            inliers = z_inliers
        w_tot = sum(max(0.1, float(hit[2])) for hit in inliers)
        fused = (
            sum(hit[1][0] * max(0.1, float(hit[2])) for hit in inliers) / w_tot,
            sum(hit[1][1] * max(0.1, float(hit[2])) for hit in inliers) / w_tot,
            sum(hit[1][2] * max(0.1, float(hit[2])) for hit in inliers) / w_tot,
        )
        return fused, inliers

    def ingest_fast_vision_hit(
        self,
        obs: SemanticObservation,
        out: Any,
        *,
        allow_lock: bool = True,
    ) -> bool:
        """Fuse fast-vision detections across views and lock multi-view 3D target consensus."""
        search = self._search
        if (
            search is None
            or not self._search_is_current(search)
            or out is None
            or not getattr(out, "target_visible", False)
            or getattr(out, "object_point", None) is None
        ):
            return False
        raw_depth = self._extract_depth_raw(obs)
        robot = obs.robot_pose or self._current_robot_pose
        if raw_depth is None or obs.camera_info is None or obs.map_from_camera is None or robot is None:
            return False
        depth_arr, d_scale = raw_depth
        min_d, max_d = self._obs_depth_bounds(obs)
        query_obj = parse_object_query(search.instruction)
        label = query_obj.label if query_obj is not None else search.instruction
        bbox_out = getattr(out, "bbox", None)
        grounded = (
            project_bbox_to_target(
                bbox_out,
                depth_arr,
                obs.camera_info,
                obs.map_from_camera,
                object_id=f"fast-target-{self._fast_vision_calls}",
                label=label,
                min_depth=min_d,
                max_depth=min(max_d, 14.0),
                min_z=self._target_min_z(search.instruction),
                max_z=self._target_max_z(search.instruction),
                depth_scale=d_scale,
            )
            if bbox_out is not None
            else None
        )
        if grounded is None:
            grounded = project_visual_point_to_target(
                out.object_point[0],
                out.object_point[1],
                depth_arr,
                obs.camera_info,
                obs.map_from_camera,
                object_id=f"fast-target-{self._fast_vision_calls}",
                label=label,
                min_depth=min_d,
                max_depth=min(max_d, 14.0),
                min_z=self._target_min_z(search.instruction),
                max_z=self._target_max_z(search.instruction),
                depth_scale=d_scale,
            )
        if grounded is None or self._visual_candidate_already_rejected(grounded[0].position, robot):
            return False

        target = grounded[0]
        now_mono = _pkg().time.monotonic()
        pose_key = (float(robot.x), float(robot.y), float(robot.yaw))
        cluster_target: ObjectTarget | None = None
        cluster_size = 0
        with self._fast_vision_lock:
            self._fast_vision_hits = [
                hit for hit in self._fast_vision_hits if now_mono - hit[0] <= 45.0
            ]
            self._fast_vision_hits.append((now_mono, target.position, float(out.prob), pose_key))
            self._fast_vision_triggers += 1
            cluster = [
                hit for hit in self._fast_vision_hits
                if math.dist(hit[1], target.position) <= 0.9
            ]
            fused_pos, inliers = self._fuse_hit_cluster(cluster)
            distinct_views = any(
                math.hypot(h1[3][0] - h2[3][0], h1[3][1] - h2[3][1]) >= 0.45
                or self._wrap_angle_delta_rad(h1[3][2], h2[3][2]) >= math.radians(18.0)
                for i, h1 in enumerate(inliers)
                for h2 in inliers[i + 1 :]
            )
            verifying = self._verification is not None and not self._verification.terminal
            dist_xy = math.hypot(float(robot.x) - target.position[0], float(robot.y) - target.position[1])
            is_coarse_tile = "src=tile" in str(getattr(out, "reason", "") or "")
            strong_close_hit = not is_coarse_tile and (
                (float(out.prob) >= 0.96 and float(getattr(out, "score", 0.0)) >= 0.125 and dist_xy <= 3.5)
                or (float(out.prob) >= 0.94 and float(getattr(out, "score", 0.0)) >= 0.130 and dist_xy <= 4.5)
            )
            multi_view_hit = (
                len(inliers) >= 2
                and max(hit[2] for hit in inliers) >= 0.62
                and (distinct_views or len(inliers) >= 3)
            )
            if allow_lock and not verifying and (multi_view_hit or strong_close_hit):
                cluster_size = len(inliers) if multi_view_hit else 1
                lock_pos = fused_pos if multi_view_hit else target.position
                cluster_set = {id(hit) for hit in cluster}
                self._fast_vision_hits = [hit for hit in self._fast_vision_hits if id(hit) not in cluster_set]
                cluster_target = ObjectTarget(
                    object_id=f"fast-fused-{self._fast_vision_calls}-{self._fast_vision_triggers}",
                    label=label,
                    position=lock_pos,
                )

        if cluster_target is not None:
            with self._visual_search_lock:
                if self._visual_search_timer is not None:
                    self._visual_search_timer.cancel()
                    self._visual_search_timer = None
                prev_pending = self._visual_search_pending
                self._visual_search_pending = None
            if prev_pending is not None and not prev_pending.get("midroute"):
                search.pending = False
            if not self._search_is_current(search):
                return False
            dup_id = self._duplicate_visual_target_id(cluster_target.position)
            target_id = dup_id or cluster_target.object_id
            if dup_id is not None and self._object_candidates.get(dup_id) in {"approaching", "checking_path", "waiting_path"}:
                return True
            if dup_id is not None:
                cluster_target = ObjectTarget(
                    object_id=target_id,
                    label=cluster_target.label,
                    position=cluster_target.position,
                )
            self._visual_grounded_targets[target_id] = cluster_target
            self._last_visual_search_reason = f"fast_vision_consensus({cluster_size} views)"
            self._chat(
                "assistant",
                f"Spotted {cluster_target.label} across {cluster_size} views near "
                f"({cluster_target.position[0]:.1f}, {cluster_target.position[1]:.1f}); verifying closer.",
                phase="visual_search",
            )
            self._queue_observation_goal(search.instruction, target_id)
            return True

        if float(out.prob) >= 0.65:
            with self._visual_search_lock:
                if now_mono - self._visual_search_last_check_s >= 1.5:
                    self._visual_search_last_check_s = now_mono - self._visual_search_recheck_s
        return False

    def _run_fast_vision_check(
        self,
        search: SearchHistory,
        preview: Any,
        obs: SemanticObservation,
        robot: PoseStamped,
    ) -> None:
        del preview, robot
        try:
            fv = self._fast_vision
            if fv is None or not self._search_is_current(search):
                return
            out = fv.detect(obs.image.to_bgr().data, search.instruction)
            self._fast_vision_calls += 1
            if out is None or not self._search_is_current(search):
                return
            if out.landmarks:
                self.record_view_snapshot(obs, landmarks=out.landmarks)
            self.ingest_fast_vision_hit(obs, out, allow_lock=True)
        except Exception:
            logger.debug("Fast-vision check failed", exc_info=True)
        finally:
            with self._fast_vision_lock:
                self._fast_vision_pending = False

    def _run_prefetch_search_query(
        self,
        search: SearchHistory,
        query: Any,
        preview: Any,
        obs: SemanticObservation,
        robot: PoseStamped,
    ) -> None:
        try:
            if not self._search_is_current(search):
                return
            view = camera_view(obs)
            search.observe(view)
            boot_id, map_id, content_epoch = search.navigation_context
            result = query(
                boot_id=boot_id,
                map_id=map_id,
                map_content_epoch=content_epoch,
                frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
                frame_epoch=search.frame_epoch,
                reference_z=search.reference_z,
                camera_range_m=view["range_m"],
                camera_horizontal_fov_rad=view["horizontal_fov_rad"],
                views=[dict(old) for old in search.views],
            )
            if not self._search_is_current(search) or result.get("available") is not True:
                return
            filtered = self._filter_search_candidates(search, list(result.get("candidates", [])))
            if not filtered:
                return
            forward_raw = [
                cand for cand in filtered
                if self._wrap_angle_delta_rad(
                    math.atan2(float(cand["y"]) - robot.y, float(cand["x"]) - robot.x),
                    robot.yaw,
                ) <= math.radians(85.0)
                and float(cand.get("score", 0.0)) >= 20.0
            ]
            if not forward_raw:
                return
            projected = project_native_view_candidates(
                forward_raw, robot, obs.map_from_camera, obs.camera_info, max_candidates=6,
            )
            self._dispatch_visual_search_request(
                search, preview, obs, robot, projected, forward_raw, True, midroute=False, prefetch=True,
            )
        except Exception:
            logger.debug("Prefetch visual search failed", exc_info=True)

    def _step_execution_critic(
        self,
        pose: PoseStamped,
        *,
        instruction: str = "",
    ) -> list[Any]:
        if not all(math.isfinite(float(v)) for v in (pose.x, pose.y, pose.z, pose.yaw)):
            return []
        pose_key = (
            round(float(pose.x), 3),
            round(float(pose.y), 3),
            round(float(pose.yaw), 3),
            round(float(getattr(pose, "ts", 0.0) or 0.0), 4),
        )
        if self._critic_last_pose_key == pose_key:
            return []
        self._critic_last_pose_key = pose_key
        pose_t = (float(pose.x), float(pose.y), float(pose.z), float(pose.yaw))
        self._scene_memory.record_pose(*pose_t)
        mem_rev = self._scene_memory.revision
        if mem_rev != self._critic_doorways_rev:
            self._critic_doorways_cache = [
                (f"door_{i}", (node.x, node.y, node.z), True)
                for i, node in enumerate(self._scene_memory.nodes)
                if node.label == "doorway"
            ]
            self._critic_doorways_rev = mem_rev
        if self._critic_doorways_cache:
            self._execution_critic.update_entrances(self._critic_doorways_cache, pose_t)
        active_instr = str(instruction or self._current_instruction or "").strip()
        alerts = self._execution_critic.step(
            pose_t,
            instruction=active_instr,
            progress_count=len(self._scene_memory.nodes),
        )
        if alerts:
            for alert in alerts:
                self._critic_notes.append(f"{alert.kind}: {alert.reason}")
            del self._critic_notes[:-6]
            self._critic_wake_pending = True
            logger.info("[ExecutionCritic] %s", "; ".join(f"{a.kind}({a.reason})" for a in alerts))
            if active_instr:
                self._maybe_trigger_critic_route_review(alerts, active_instr)
        return alerts

    def _maybe_trigger_critic_route_review(self, alerts: Sequence[Any], instruction: str) -> None:
        severe = {"loop_suspected", "climb_stalled", "climb_contradicted", "target_receding", "target_passed"}
        trigger = next((a.kind for a in alerts if a.kind in severe), "")
        if not trigger:
            has_entrance = any(a.kind == "entrance_passed" for a in alerts)
            active = self._active_goal
            in_search_leg = (
                self._visual_search
                and active is not None
                and active.purpose == "search"
                and not active.terminal
            )
            entrance_hits = int(self._execution_critic.stats().get("entrance_passed", 0))
            if has_entrance and (not in_search_leg or entrance_hits >= 2):
                trigger = "entrance_passed"
        if not trigger:
            return
        llm_client = getattr(self._goal_resolver, "_primary", None) if self._goal_resolver else None
        if (
            llm_client is None
            or getattr(llm_client, "supports_vision", False) is not True
            or bool(getattr(llm_client, "is_fast_vision_local", False))
        ):
            return
        now_mono = _pkg().time.monotonic()
        if now_mono - self._route_review_last_mono < 6.0:
            return
        self._route_review_last_mono = now_mono
        epoch = self._symbolic_llm_instruction_epoch
        _pkg().threading.Thread(
            target=self._run_critic_route_review,
            args=(instruction, trigger, epoch),
            daemon=True,
            name="semantic-critic-review",
        ).start()

    def _run_critic_route_review(self, instruction: str, trigger: str, epoch: int) -> None:
        if not self._symbolic_llm_epoch_is_current(epoch):
            return
        llm_client = getattr(self._goal_resolver, "_primary", None) if self._goal_resolver else None
        verdict = self._run_route_review(
            instruction,
            trigger,
            self._failure_count,
            llm_client,
            close_client=False,
        )
        if verdict is None or not self._symbolic_llm_epoch_is_current(epoch):
            return
        if not (self._current_instruction or (self._search is not None and self._search_is_current(self._search))):
            return
        logger.info(
            "[CriticRouteReview] trigger=%s decision=%s node=%s",
            trigger,
            verdict.decision,
            verdict.return_node_id,
        )
        self._dispatch_route_review(verdict, from_nav_failure=False)

    def _maybe_trigger_midroute_visual_check(self) -> None:
        if not self._visual_search:
            return
        search = self._search
        active = self._active_goal
        obs = self._latest_observation
        robot = self._current_robot_pose
        if (
            search is None
            or search.pending
            or search.interrupting
            or not self._search_is_current(search)
            or active is None
            or active.purpose != "search"
            or active.terminal
            or self._pending_observation is not None
            or (self._verification is not None and not self._verification.terminal)
            or not self._visual_llm_available()
            or obs is None
            or obs.image is None
            or not self._has_valid_depth(obs)
            or obs.camera_info is None
            or obs.map_from_camera is None
            or robot is None
            or self._map_sample_is_stale(robot)
        ):
            return
        commands = self._backends.get("nav.commands") if self._backends else None
        preview = getattr(commands, "preview_plan", None)
        if not callable(preview):
            return
        if self._streaming_visual_search:
            try:
                search.observe(camera_view(obs))
            except ValueError:
                pass

        now_mono = _pkg().time.monotonic()
        self._step_execution_critic(robot, instruction=search.instruction)
        critic_wake = bool(self._critic_wake_pending)
        if critic_wake:
            self._critic_wake_pending = False
        # A fast result wakes the next observation, regardless of worker timing.
        min_gap_s = 1.5 if critic_wake else self._visual_search_recheck_s
        with self._visual_search_lock:
            review_due = now_mono - self._visual_search_last_check_s >= min_gap_s
        trigger_fast = False
        with self._fast_vision_lock:
            if (
                self._fast_vision is not None
                and self._target_reference is None
                and not self._fast_vision_verify_only
                and not self._fast_vision_pending
                and now_mono - self._fast_vision_last_s >= 0.25
            ):
                self._fast_vision_pending = True
                self._fast_vision_last_s = now_mono
                trigger_fast = True
        if trigger_fast:
            _pkg().threading.Thread(
                target=self._run_fast_vision_check,
                args=(search, preview, obs, robot),
                daemon=True,
                name="semantic-fast-vision",
            ).start()

        with self._visual_search_lock:
            if self._visual_search_pending is not None:
                return

        if self._streaming_visual_search and active.task_id not in search.prefetched_tasks:
            query = getattr(commands, "query_semantic_views", None)
            if callable(query) and math.hypot(active.pose.x - robot.x, active.pose.y - robot.y) <= self._visual_search_prefetch_m:
                search.prefetched_tasks.add(active.task_id)
                _pkg().threading.Thread(
                    target=self._run_prefetch_search_query,
                    args=(search, query, preview, obs, robot),
                    daemon=True,
                    name="semantic-search-prefetch",
                ).start()
                return

        if review_due:
            self._dispatch_visual_search_request(
                search, preview, obs, robot, [], [], False, midroute=True,
            )

    def _on_visual_search_timeout(self, request_id: str) -> None:
        with self._visual_search_lock:
            pending = self._visual_search_pending
            if pending is None or pending.get("request_id") != request_id:
                return
            self._visual_search_pending = None
            self._visual_search_timer = None
            self._visual_search_last_check_s = _pkg().time.monotonic()
            self._visual_search_actions.append(f"s{pending['step_idx']}:timeout")
            del self._visual_search_actions[:-12]
        search = pending["search"]
        if not self._search_is_current(search):
            return
        self._notify_visual_search_step(
            pending,
            VisualSearchDecision(False, None, None, "vlm_timeout"),
            None,
        )
        if not pending["midroute"]:
            ranked = rank_search_candidates(
                pending["projected"],
                VisualSearchDecision(False, None, None, "vlm_timeout"),
            )
            ordered: list[dict[str, Any]] = [
                {"x": cand.x, "y": cand.y, "z": cand.z, "yaw": cand.yaw}
                for cand in ranked
            ]
            for raw in pending["raw_candidates"]:
                rx, ry, rz = float(raw["x"]), float(raw["y"]), float(raw["z"])
                if not any(math.dist((rx, ry, rz), (o["x"], o["y"], o["z"])) < 0.05 for o in ordered):
                    ordered.append(raw)
            self._select_and_dispatch_search_candidate(
                search,
                pending["preview"],
                ordered,
                pending["had_history"],
                manage_pending=True,
                allow_replace_search=bool(pending.get("prefetch")),
            )

    def _on_visual_search_response(self, resp: LLMResponse) -> None:
        with self._visual_search_lock:
            pending = self._visual_search_pending
            if pending is None or pending.get("request_id") != resp.request_id:
                return
            if self._visual_search_timer is not None:
                self._visual_search_timer.cancel()
                self._visual_search_timer = None
            self._visual_search_pending = None
            self._visual_search_last_check_s = _pkg().time.monotonic()
        search = pending["search"]
        if not self._search_is_current(search):
            return
        if resp.error:
            decision = VisualSearchDecision(False, None, None, f"llm_error:{resp.error}")
        else:
            decision = parse_visual_search_decision(resp.text)

        grounded_target: ObjectTarget | None = None
        has_inview_cand = any(cand.pixel_uv is not None for cand in pending["projected"])
        if decision.target_visible and decision.object_point is not None and (
            decision.confidence == "high" or (decision.confidence == "medium" and not has_inview_cand)
        ):
            obs = pending["obs"]
            raw_depth = self._extract_depth_raw(obs)
            query_obj = parse_object_query(search.instruction)
            label = query_obj.label if query_obj is not None else search.instruction
            grounded = None
            if raw_depth is not None and obs.camera_info is not None and obs.map_from_camera is not None:
                depth_arr, d_scale = raw_depth
                min_d, max_d = self._obs_depth_bounds(obs)
                grounded = project_visual_point_to_target(
                    decision.object_point[0],
                    decision.object_point[1],
                    depth_arr,
                    obs.camera_info,
                    obs.map_from_camera,
                    object_id=f"visual-target-{pending['step_idx']}",
                    label=label,
                    min_depth=min_d,
                    max_depth=min(max_d, 14.0),
                    min_z=self._target_min_z(search.instruction),
                    max_z=self._target_max_z(search.instruction),
                    depth_scale=d_scale,
                )
                if grounded is not None and not self._visual_candidate_already_rejected(
                    grounded[0].position, pending["robot"],
                ):
                    grounded_target = grounded[0]
            if grounded_target is None:
                tag = "[rejected_area]" if grounded is not None else "[unprojected_3d]"
                downgraded_reason = f"{decision.reason} {tag}".strip()[:180]
                decision = VisualSearchDecision(
                    target_visible=False,
                    object_point=None,
                    candidate_id=decision.candidate_id,
                    reason=downgraded_reason,
                    raw_text=decision.raw_text,
                    affordance_point=decision.affordance_point,
                    scene=decision.scene,
                    confidence="low",
                    candidate_scores=decision.candidate_scores,
                )

        note = (
            f"s{pending['step_idx']}:spotted"
            if grounded_target is not None
            else f"s{pending['step_idx']}:cand={decision.candidate_id or 'none'}"
        )
        self._visual_search_actions.append(note)
        del self._visual_search_actions[:-12]
        reason_text = (decision.reason or "").strip()
        self._last_visual_search_reason = reason_text or note
        mem_note = (decision.scene or reason_text).strip()
        if mem_note:
            robot_pose = pending["robot"]
            self._visual_search_memory.append(
                f"s{pending['step_idx']}@({robot_pose.x:.1f},{robot_pose.y:.1f}): {mem_note[:100]}"
            )
            del self._visual_search_memory[:-8]
        thumb_b64 = pending.get("som_b64") or encode_image_b64(pending["som_bgr"])
        if thumb_b64:
            rx_h = float(pending["robot"].x)
            ry_h = float(pending["robot"].y)
            ryaw_h = float(pending["robot"].yaw)
            last_pose = self._visual_history_poses[-1] if self._visual_history_poses else None
            if (
                last_pose is None
                or math.hypot(rx_h - last_pose[0], ry_h - last_pose[1]) >= 3.0
                or self._wrap_angle_delta_rad(ryaw_h, last_pose[2]) >= math.radians(45.0)
            ):
                self._visual_search_history.append((int(pending["step_idx"]), thumb_b64, mem_note or note))
                self._visual_history_poses.append((rx_h, ry_h, ryaw_h))
                del self._visual_search_history[:-16]
                del self._visual_history_poses[:-16]

        self._notify_visual_search_step(
            pending,
            decision,
            grounded_target,
            latency_ms=float(getattr(resp, "latency_ms", 0.0) or 0.0),
            model=str(getattr(resp, "model", "") or ""),
        )
        if grounded_target is not None:
            self._execution_critic.clear_target()
            dup_id = self._duplicate_visual_target_id(grounded_target.position)
            target_id = dup_id or grounded_target.object_id
            if dup_id is not None:
                stage = self._object_candidates.get(dup_id)
                if stage in {"approaching", "checking_path", "waiting_path"}:
                    return
                grounded_target = ObjectTarget(
                    object_id=target_id,
                    label=grounded_target.label,
                    position=grounded_target.position,
                )
            self._visual_grounded_targets[target_id] = grounded_target
            if not pending["midroute"]:
                search.pending = False
                search.retry_after = 0.0
            self._chat(
                "assistant",
                f"Spotted {grounded_target.label} near ({grounded_target.position[0]:.1f}, {grounded_target.position[1]:.1f}).",
                phase="visual_search",
            )
            self._queue_observation_goal(search.instruction, target_id)
            return

        if decision.target_visible and decision.confidence == "medium" and decision.object_point is not None:
            obs_med = pending["obs"]
            raw_med = self._extract_depth_raw(obs_med)
            if raw_med is not None and obs_med.camera_info is not None and obs_med.map_from_camera is not None:
                depth_med, d_scale_med = raw_med
                min_d, max_d = self._obs_depth_bounds(obs_med)
                query_obj = parse_object_query(search.instruction)
                label = query_obj.label if query_obj is not None else search.instruction
                provisional = project_visual_point_to_target(
                    decision.object_point[0],
                    decision.object_point[1],
                    depth_med,
                    obs_med.camera_info,
                    obs_med.map_from_camera,
                    object_id=f"provisional-{pending['step_idx']}",
                    label=label,
                    min_depth=min_d,
                    max_depth=min(max_d, 14.0),
                    min_z=self._target_min_z(search.instruction),
                    max_z=self._target_max_z(search.instruction),
                    max_depth_iqr_m=0.6,
                    depth_scale=d_scale_med,
                )
                if provisional is not None and not self._visual_candidate_already_rejected(
                    provisional[0].position, pending["robot"],
                ):
                    rp = pending["robot"]
                    self._execution_critic.bind_target(
                        provisional[0].object_id,
                        label,
                        provisional[0].position,
                        (float(rp.x), float(rp.y), float(rp.z), float(rp.yaw)),
                    )

        if pending["midroute"]:
            return

        projected: list[VisualSearchCandidate] = list(pending["projected"])
        if decision.candidate_scores:
            best_score = max(decision.candidate_scores.values(), default=0.0)
            if best_score >= 6.0:
                for cand in projected:
                    if decision.candidate_scores.get(cand.label, 5.0) <= 1.5:
                        search.rejected.append((cand.x, cand.y, cand.z, cand.yaw))
        obs = pending["obs"]
        img_sz = (obs.camera_info.width, obs.camera_info.height) if obs.camera_info is not None else (640, 480)
        ranked_cands = rank_search_candidates(projected, decision, image_size=img_sz)
        ordered: list[dict[str, Any]] = [
            {"x": cand.x, "y": cand.y, "z": cand.z, "yaw": cand.yaw}
            for cand in ranked_cands
        ]
        if pending.get("prefetch"):
            active = self._active_goal
            cur_robot = self._current_robot_pose
            moves_at_dispatch = int(pending.get("moves_at_dispatch", 0))
            dispatch_tid = str(pending.get("active_task_id") or "")
            stale_leg = search.moves > moves_at_dispatch + 1 or (
                bool(dispatch_tid) and active is not None and active.task_id != dispatch_tid
            )
            top_already_served = False
            if ordered:
                tx, ty = float(ordered[0]["x"]), float(ordered[0]["y"])
                if active is not None and not active.terminal and active.purpose == "search":
                    if math.hypot(tx - active.pose.x, ty - active.pose.y) < 1.5:
                        top_already_served = True
                if cur_robot is not None and math.hypot(tx - cur_robot.x, ty - cur_robot.y) < 1.5:
                    top_already_served = True
            if stale_leg or top_already_served:
                search.pending = False
                return
        if ranked_cands and (decision.candidate_id or decision.candidate_scores or decision.confidence == "medium"):
            top_cand = ranked_cands[0]
            self._chat(
                "assistant",
                f"Checking frontier {top_cand.label} near ({top_cand.x:.1f}, {top_cand.y:.1f}).",
                phase="visual_search",
            )
        for raw in pending["raw_candidates"]:
            rx, ry, rz = float(raw["x"]), float(raw["y"]), float(raw["z"])
            if not any(math.dist((rx, ry, rz), (o["x"], o["y"], o["z"])) < 0.05 for o in ordered):
                ordered.append(raw)

        _pkg().threading.Thread(
            target=self._select_and_dispatch_search_candidate,
            args=(search, pending["preview"], ordered, pending["had_history"]),
            kwargs={"manage_pending": True, "allow_replace_search": bool(pending.get("prefetch"))},
            daemon=True,
            name="semantic-search-dispatch",
        ).start()

    def _select_and_dispatch_search_candidate(
        self,
        search: SearchHistory,
        preview: Any,
        candidates: list[dict[str, Any]],
        had_history: bool,
        *,
        manage_pending: bool = False,
        allow_replace_search: bool = False,
    ) -> None:
        try:
            for candidate in candidates:
                coordinates = _candidate_pose(candidate)
                if not all(math.isfinite(value) for value in coordinates) or search.excludes(coordinates):
                    continue
                robot = self._current_robot_pose
                if robot is None or self._map_sample_is_stale(robot):
                    return
                if (
                    math.dist(coordinates[:3], (robot.x, robot.y, robot.z)) < 0.15
                    and self._wrap_angle_delta_rad(coordinates[3], robot.yaw) < 0.15
                ):
                    search.revisit_id = str(candidate.get("snapshot_id", ""))
                    continue
                plan = preview(*coordinates[:3])
                if not self._search_is_current(search):
                    return
                if plan.get("reason") in {"navigation_busy", "planner_busy"}:
                    if allow_replace_search:
                        _pkg().time.sleep(0.25)
                        if not self._search_is_current(search):
                            return
                        plan = preview(*coordinates[:3])
                        if not self._search_is_current(search):
                            return
                    if plan.get("reason") in {"navigation_busy", "planner_busy"}:
                        return
                if (
                    plan.get("feasible") is not True
                    or plan.get("start_valid") is not True
                    or plan.get("frame_id") != SEMANTIC_PLANNER_MAP_FRAME_ID
                    or not plan.get("path")
                ):
                    logger.warning(
                        "Native semantic preview rejected (%.2f, %.2f, %.2f): feasible=%s start_valid=%s frame=%s reason=%s pts=%d",
                        coordinates[0],
                        coordinates[1],
                        coordinates[2],
                        plan.get("feasible"),
                        plan.get("start_valid"),
                        plan.get("frame_id"),
                        plan.get("reason"),
                        len(plan.get("path") or ()),
                    )
                    search.rejected.append(coordinates)
                    if candidate.get("snapshot_id"):
                        self._scene_memory.record_action(
                            self._attempt_id, "preview_rejected", snapshot_id=candidate["snapshot_id"],
                            reason=plan.get("reason") or "no_reachable_view",
                        )
                    continue
                with self._instruction_lock:
                    if not self._search_is_current(search):
                        return
                    observation = self._latest_observation
                    active = self._active_goal
                    if (
                        observation is None
                        or self._timestamp_is_stale(observation.source_ts)
                        or self._pending_observation is not None
                        or (
                            active is not None
                            and not active.terminal
                            and not (allow_replace_search and active.purpose == "search")
                        )
                    ):
                        return
                    if (
                        allow_replace_search
                        and active is not None
                        and not active.terminal
                        and active.purpose == "search"
                        and math.hypot(coordinates[0] - active.pose.x, coordinates[1] - active.pose.y) < 1.5
                    ):
                        return
                    pose = PoseStamped(
                        Pose(Vector3(*coordinates[:3]), Quaternion.from_yaw(coordinates[3])),
                        frame_id=SEMANTIC_PLANNER_MAP_FRAME_ID,
                    )
                    task = self._dispatch_navigation_goal(
                        pose, instruction=search.instruction, purpose="search",
                        snapshot_id=str(candidate.get("snapshot_id", "")),
                    )
                    search.revisit_id = str(candidate.get("snapshot_id", ""))
                    search.visited_goals.append(coordinates)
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
            logger.exception("Native semantic view dispatch failed")
            if self._search_is_current(search):
                self._fail_instruction("SEARCH_QUERY_UNAVAILABLE", expected_epoch=search.instruction_epoch)
        finally:
            if manage_pending:
                search.pending = False
                search.retry_after = _pkg().time.monotonic() + 1.0

    def _select_search_view(self, search: SearchHistory, query: Any, preview: Any, view: dict) -> None:
        """Native proposals and a native 3D preview precede every search goal."""
        had_history = bool(search.views)
        handed_off = False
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
            raw_candidates = list(result.get("candidates", []))
            if raw_candidates:
                parsed = parse_object_query(search.instruction)
                if parsed is not None and parsed.label:
                    ranked = self._scene_memory.rank_frontiers_with_memory(
                        raw_candidates,
                        parsed.label,
                        now_ts=self._active_clock_ts(search),
                        anchor_label=parsed.anchor,
                        anchor_predicate=parsed.relation,
                        search_since_ts=search.started_ts,
                    )
                    if any(float(row.get("memory_delta", 0.0)) != 0.0 for row in ranked):
                        raw_candidates = ranked
            if self._visual_search and self._visual_llm_available():
                obs = self._latest_observation
                robot = self._current_robot_pose
                if (
                    obs is not None
                    and not self._timestamp_is_stale(obs.source_ts)
                    and obs.image is not None
                    and self._has_valid_depth(obs)
                    and obs.camera_info is not None
                    and obs.map_from_camera is not None
                    and robot is not None
                    and not self._map_sample_is_stale(robot)
                ):
                    if search.moves == 0 and not search.visited_goals:
                        search.visited_goals.append((robot.x, robot.y, robot.z, robot.yaw))
                    filtered = self._filter_search_candidates(search, raw_candidates)
                    projected = project_native_view_candidates(
                        filtered, robot, obs.map_from_camera, obs.camera_info, max_candidates=6,
                    )
                    if self._streaming_visual_search and search.moves == 0 and filtered:
                        if self._dispatch_visual_search_request(
                            search, preview, obs, robot, projected, filtered, had_history, midroute=False, prefetch=True,
                        ):
                            handed_off = True
                            fov_cos_lim = math.radians(45.0)
                            opt_cands = [
                                c for c in filtered
                                if self._wrap_angle_delta_rad(
                                    math.atan2(float(c["y"]) - robot.y, float(c["x"]) - robot.x),
                                    robot.yaw,
                                ) <= fov_cos_lim
                            ] + [
                                c for c in filtered
                                if self._wrap_angle_delta_rad(
                                    math.atan2(float(c["y"]) - robot.y, float(c["x"]) - robot.x),
                                    robot.yaw,
                                ) > fov_cos_lim
                            ]
                            self._select_and_dispatch_search_candidate(
                                search, preview, opt_cands, had_history, manage_pending=False,
                            )
                            return
                    if self._dispatch_visual_search_request(
                        search, preview, obs, robot, projected, filtered, had_history, midroute=False,
                    ):
                        handed_off = True
                        return
            self._select_and_dispatch_search_candidate(search, preview, raw_candidates, had_history, manage_pending=False)
        except Exception:
            logger.exception("Native semantic view query failed")
            if self._search_is_current(search):
                self._fail_instruction("SEARCH_QUERY_UNAVAILABLE", expected_epoch=search.instruction_epoch)
        finally:
            if not handed_off:
                search.pending = False
                search.retry_after = _pkg().time.monotonic() + 1.0

    def _finish_search_move(self, task: GoalExecution, status: NavigationGoalStatus) -> None:
        search = self._search
        if search is None or not self._search_is_current(search):
            return
        with self._visual_search_lock:
            pending = self._visual_search_pending
            if pending is not None and pending.get("midroute"):
                if self._visual_search_timer is not None:
                    self._visual_search_timer.cancel()
                    self._visual_search_timer = None
                self._visual_search_pending = None
        if int(status.state) == int(NavigationGoalState.CANCELLED) and not search.interrupting:
            self._fail_instruction("SEARCH_CANCELLED", expected_epoch=search.instruction_epoch)
            return
        if int(status.state) == int(NavigationGoalState.FAILED) or str(status.reason or "") == "goal_reached_near_obstacle":
            search.revisit_id = ""
            search.rejected.append((task.pose.x, task.pose.y, task.pose.z, task.pose.yaw))
            fail_reason = str(status.reason or "search_nav_failed")
            if is_spatial_failure(fail_reason):
                self.metacognition.record_failure(
                    (float(task.pose.x), float(task.pose.y)),
                    ts=float(status.ts) if float(status.ts or 0.0) > 0.0 else self._active_clock_ts(),
                    reason=fail_reason,
                    site=task.target.site if task.target is not None else "",
                )
        if search.revisit_id:
            search.retry_after = 0.0
        search.interrupting = False
        search.after_ts = float(status.ts)
        self._last_nav_state = ""
        self._current_goal_pose = None
        self.planner_status.publish("SEARCH_WAITING_FOR_OBSERVATION")

    def _explore_frontier(self, instruction: str) -> None:
        commands = self._backends.get("nav.commands") if self._backends else None
        query = getattr(commands, "query_semantic_views", None)
        if ((callable(query) or self._memory_view is not None or self._target_reference or self._search is not None)
                and parse_object_query(instruction) is not None):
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
