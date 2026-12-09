"""SemanticPlannerModule mixin: verification."""

from __future__ import annotations

import json as _json
import logging
import math
import os
import re
import sys
import uuid
from types import SimpleNamespace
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
from decision.semantic_navigation.route_review import (
    RouteReviewVerdict,
    fallback_route_review,
    parse_route_review,
    route_review_messages,
)
from decision.semantic_navigation.search import SearchHistory, camera_view
from decision.semantic_navigation.verification import (
    TargetVerification,
    VerificationSample,
    image_bbox,
    parse_verdict,
    verification_messages,
)
from decision.semantic_navigation.visual_grounding import project_target_to_bbox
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
        with self._instruction_lock:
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
        with self._instruction_lock:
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

    def _record_visual_demotion(self, state: TargetVerification) -> None:
        if not (self._visual_search and state.target.object_id in self._visual_grounded_targets):
            return
        now_mono = _pkg().time.monotonic()
        tx, ty, _ = state.target.position
        poses = state.viewpoints or [self._robot_pos]
        for vp in poses:
            az = math.atan2(float(vp[1]) - float(ty), float(vp[0]) - float(tx))
            self._visual_demoted_targets.append((state.target.position, az, now_mono))

    def _expire_target_verification(self, state: TargetVerification) -> None:
        resume_search = False
        with self._instruction_lock:
            with self._verification_lock:
                if not self._verification_is_current(state):
                    return
                self._pending_observation = None
                resume_search = self._visual_search and state.target.object_id in self._visual_grounded_targets
                if resume_search:
                    self._record_visual_demotion(state)
                self._finish_target_verification(state, "timeout", "verification_deadline_exceeded")
                self._cancel_owned_goals("semantic_verification_timeout")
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
                if not self._verification_is_current(state):
                    return
                state.reason = reason
                self._current_goal_pose = None
                self._object_candidates[state.target.object_id] = outcome
                state.sample, state.request_id = None, ""
                if outcome in {"mismatch", "uncertain"} and self._visual_search and state.target.object_id in self._visual_grounded_targets:
                    if outcome == "mismatch":
                        self._visual_rejected_positions.append(state.target.position)
                    else:
                        self._record_visual_demotion(state)
                state.state = outcome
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
        """Try another freshly observed candidate, not the rejected object's memory."""
        max_candidates = 6 if self._visual_search else 3
        if (
            self._verification is not state or not state.terminal
            or not self._symbolic_llm_epoch_is_current(state.instruction_epoch)
            or self._active_goal is None or not self._active_goal.terminal
            or self._active_goal.cancel_request_id
            or len(self._object_candidates) >= max_candidates
            or (self._goal_resolver is None and not self._visual_search)
        ):
            return
        if self._visual_search and state.target.object_id in self._visual_grounded_targets:
            pending_visual = self._pending_visual_target()
            if pending_visual is not None:
                self._queue_observation_goal(state.instruction, pending_visual.object_id, after_verification=state)
                return
            if self._goal_resolver is None:
                self._resume_native_search(state)
                return
        scene, robot = self._current_scene_graph, self._current_robot_pose
        if scene is None or robot is None or self._map_sample_is_stale(scene) or self._map_sample_is_stale(robot):
            if self._visual_search:
                self._resume_native_search(state)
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
        if self._search is not None:
            self._search.pending = False
            self._search.retry_after = 0.0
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
                    self._approach_dist + 1.5,
                    self._active_target_standoff_m + 0.85,
                ):
                    return None
                bbox = project_target_to_bbox(position, obs.map_from_camera, obs.camera_info, half_extent_m=1.1)
                if bbox is None:
                    return None
                obj_proxy = SimpleNamespace(
                    ts=float(scene.ts),
                    position=Vector3(float(position[0]), float(position[1]), float(position[2])),
                    label=state.target.label,
                )
                return obj_proxy, robot, image, bbox
            return None
        if obj.ts != scene.ts or image.ts != scene.ts or robot.ts != scene.ts:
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

    def _visual_target_depth_mismatch(self, state: TargetVerification, sample: VerificationSample) -> str | None:
        if not (self._visual_search and state.target.object_id in self._visual_grounded_targets):
            return None
        obs = self._latest_observation
        if obs is None or obs.map_from_camera is None:
            return None
        depth_f32 = self._extract_depth_f32(obs)
        if depth_f32 is None or depth_f32.ndim != 2:
            return None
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
        x0, y0, x1, y1 = sample.bbox
        bw, bh = x1 - x0, y1 - y0
        ix0, ix1 = x0 + bw // 4, x1 - bw // 4
        iy0, iy1 = y0 + bh // 4, y1 - bh // 4
        if ix1 <= ix0 or iy1 <= iy0:
            return None
        patch = depth_f32[iy0:iy1, ix0:ix1]
        valid = patch[np.isfinite(patch) & (patch >= 0.25)]
        if valid.size < 16:
            return None
        p25 = float(np.percentile(valid, 25))
        if p25 > expected_d + 2.5:
            return f"no_surface_at_target_depth(expected={expected_d:.1f}m,observed={p25:.1f}m)"
        return None

    @staticmethod
    def _augment_verification_messages(
        messages: list[dict[str, Any]],
        state: TargetVerification,
        sample: VerificationSample,
    ) -> list[dict[str, Any]]:
        if len(messages) < 2:
            return messages
        lower = f"{state.instruction} {state.target.label}".lower()
        notes: list[str] = []
        if any(tok in lower for tok in ("rack", "shelf", "货架")):
            notes.append(
                "Scale/structure check: a storage rack or shelving unit must be a tall multi-tier open frame; "
                "return mismatch if the foreground candidate is a waist-high wheeled rolling drawer cart, closed cabinet, or flat workbench."
            )
        elif any(tok in lower for tok in ("cart", "工具车", "工具柜")):
            notes.append(
                "Scale/structure check: a tool cart must be a compact wheeled drawer cart or trolley; "
                "return mismatch if it is a tall fixed multi-tier storage rack."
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
                    user_content[0]["text"] = _json.dumps(meta, ensure_ascii=False)
            except (TypeError, ValueError):
                pass
        return messages

    def _publish_verification_request(self, state: TargetVerification, request_id: str, sample: VerificationSample) -> None:
        depth_err = self._visual_target_depth_mismatch(state, sample)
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
        if state.confirmations >= 1 and self._fast_vision is not None and state.target.object_id in self._visual_grounded_targets:
            fv = self._fast_vision.verify_crop(sample.bgr, sample.bbox, state.instruction)
            if fv is not None and fv.get("verdict") == "match":
                self._fast_vision_verify_hits += 1
                self._on_verification_response(
                    LLMResponse(
                        request_id=request_id,
                        model=str(fv.get("model") or "fast-vision:clip-vit-b-32"),
                        text=_json.dumps({
                            "target_id": state.target.object_id,
                            "verdict": "match",
                            "reason": str(fv.get("reason") or "fast_vision_match"),
                        }),
                    )
                )
                return
        try:
            messages = self._augment_verification_messages(
                verification_messages(state.instruction, state.target, sample),
                state,
                sample,
            )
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
                reasoning_effort="low",
            ))

    def _on_verification_response(self, response: LLMResponse) -> None:
        with self._instruction_lock:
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
                if not state.terminal and (
                    state.view_attempts >= 3
                    or (is_visual_target and verdict == "uncertain" and state.confirmations == 0 and state.view_attempts >= 2)
                ):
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
        self._scene_memory.bind_context(context)
        if previous is not None and previous != context:
            self._observation_boundary = None
            self._latest_observation_source_ts = 0.0
            self._begin_symbolic_llm_instruction_epoch()
            self._reset_visual_search_state(clear_world=True)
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
        robot = self._current_robot_pose
        if robot is None and self._scene_memory.visited_nodes:
            v_last = self._scene_memory.visited_nodes[-1]
            robot = (v_last.x, v_last.y, v_last.z, v_last.yaw)
        elif robot is None:
            robot = (0.0, 0.0, 0.0, 0.0)

        snaps = self._scene_memory.select_history_snapshots(max_frames=4)
        node_table = self._scene_memory.visited_node_table(robot, limit=12)
        valid_node_ids = [int(n["node_id"]) for n in node_table if type(n.get("node_id")) is int]
        supplied_ids = [s.snapshot_id for s in snaps]

        disp_m = 0.0
        delta_z = 0.0
        if self._scene_memory.visited_nodes:
            v0 = self._scene_memory.visited_nodes[0]
            rx = float(robot.x) if hasattr(robot, "x") else float(robot[0])
            ry = float(robot.y) if hasattr(robot, "y") else float(robot[1])
            rz = float(robot.z) if hasattr(robot, "z") else float(robot[2])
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
            self._dispatch_navigation_goal(pose, instruction=self._current_instruction, purpose="search")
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
