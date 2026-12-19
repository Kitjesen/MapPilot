"""SemanticPlannerModule mixin: ownership."""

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
from decision.semantic_navigation.scene_memory import ObjectReference, OnlineSceneMemory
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


class _OwnershipMixin:
    _scene_memory: OnlineSceneMemory
    _target_reference: ObjectReference | None
    _attempt_id: str
    _navigation_context: tuple[str, str, int] | None
    _visual_search: bool
    _visual_search_pending: dict[str, Any] | None
    _visual_search_step_seq: int
    _visual_search_memory: list[str]

    def instruction_revision(self) -> int:
        return self._symbolic_llm_instruction_epoch

    def submit_owned_instruction(
        self, text: str, owner_id: str, *, expected_revision: int | None = None, snapshot_id: str = "",
        reference: dict[str, str] | None = None,
    ) -> dict:
        """Submit an Agent subgoal without exposing cancellation of other owners."""
        if not owner_id or not self._nav_goal_service_available:
            return {"owned": False, "terminal": True, "success": False, "state": "NAVIGATION_UNAVAILABLE"}
        with self._instruction_lock:
            if (expected_revision is not None and self._instruction_owner != owner_id
                    and self.instruction_revision() != expected_revision):
                return {"owned": False, "terminal": True, "success": False, "state": "SUPERSEDED"}
            view = self._scene_memory.get_snapshot(snapshot_id) if snapshot_id else None
            selected = None
            if snapshot_id or reference is not None:
                context = self._navigation_context
                if ((snapshot_id and view is None) or not self._visual_search or not context or not context[1]
                        or context[2] <= 0 or parse_object_query(text) is None):
                    return {"owned": False, "terminal": True, "success": False, "state": "MEMORY_VIEW_UNAVAILABLE"}
                if reference is not None:
                    selected = self._scene_memory.object_reference(reference)
                    if selected is None:
                        return {"owned": False, "terminal": True, "success": False, "state": "MEMORY_REFERENCE_UNAVAILABLE"}
                    llm = self._backends.llm_module if self._backends else None
                    client = getattr(llm, "client", None)
                    if getattr(client, "supports_vision", False) is not True or getattr(client, "is_fast_vision_local", False):
                        return {"owned": False, "terminal": True, "success": False, "state": "REFERENCE_VISION_UNAVAILABLE"}
            self._on_instruction(text, owner_id=owner_id, memory_view=view, reference=selected)
            return self.owned_instruction_status(owner_id)

    def submit_owned_pose(self, pose: PoseStamped, instruction: str, owner_id: str,
                          *, expected_revision: int | None = None) -> dict:
        if not owner_id or not self._nav_goal_service_available:
            return {"owned": False, "terminal": True, "success": False, "state": "NAVIGATION_UNAVAILABLE"}
        if pose.frame_id != SEMANTIC_PLANNER_MAP_FRAME_ID or not all(
            math.isfinite(value) for value in (pose.x, pose.y, pose.z, pose.yaw)
        ):
            return {"owned": False, "terminal": True, "success": False, "state": "INVALID_MAP_GOAL"}
        with self._instruction_lock:
            if (expected_revision is not None and self._instruction_owner != owner_id
                    and self.instruction_revision() != expected_revision):
                return {"owned": False, "terminal": True, "success": False, "state": "SUPERSEDED"}
            self._replace_instruction(owner_id)
            self._dispatch_navigation_goal(pose, instruction=instruction, purpose="place")
            return self.owned_instruction_status(owner_id)

    def cancel_owned_instruction(self, owner_id: str, reason: str = "agent_cancelled") -> bool:
        """Request scoped cancellation; True is not confirmation that motion stopped."""
        with self._instruction_lock:
            if not owner_id or self._instruction_owner != owner_id:
                return False
            if self._instruction_cancel_requested:
                return True
            follow_ref = self._follow_ref
            visual_handoff = self._visual_handoff
            attempt_id = self._attempt_id
            self._begin_symbolic_llm_instruction_epoch()
            self._instruction_owner = owner_id
            self._instruction_cancel_requested = True
            self._instruction_cancel_reason = reason
            self._current_instruction = ""
            self._current_goal_pose = None
            self._cancel_owned_goals(reason)
            if visual_handoff and follow_ref is not None:
                self._visual_handoff = True
                self._follow_ref = follow_ref
                servo = self._backends.get("VisualServoModule") if self._backends else None
                if servo is not None:
                    servo.cancel_follow_task(follow_ref["follow_task_id"], follow_ref["product_session_id"], reason=reason)
            elif visual_handoff:
                # The legacy visual handoff has no correlated terminal feedback.
                # Keep it visible as unconfirmed after requesting its stop.
                self._visual_handoff = True
                self.servo_target.publish("stop")
            status = self.owned_instruction_status(owner_id)
            self._scene_memory.record_action(
                attempt_id, "cancelled" if status.get("stop_confirmed") else "cancel_requested", reason=reason,
            )
            self.planner_status.publish("CANCELLED" if status.get("stop_confirmed") is True else "CANCELLING")
            return True

    def _control_owned_instruction(self, owner_id: str, operation: str, reason: str) -> dict:
        """Submit a pause or resume only for the Agent-owned native goal."""
        with self._instruction_lock:
            if not owner_id or self._instruction_owner != owner_id:
                return {"owned": False, "accepted": False, "reason": "not_current", "operation": operation}
            if self._instruction_cancel_requested:
                return {"owned": True, "accepted": False, "reason": "cancel_requested", "operation": operation}
            task = self._active_goal
            if task is None or task.terminal:
                return {"owned": True, "accepted": False, "reason": "task_not_running", "operation": operation}
            if self._visual_handoff:
                return {"owned": True, "accepted": False, "reason": "visual_task_control_unavailable", "operation": operation}
            if operation == "pause" and task.state in {"paused", "pause_requested"}:
                return {"owned": True, "accepted": False, "reason": "already_paused", "operation": operation,
                        "task_id": task.task_id}
            if operation == "pause" and task.state == "resume_requested":
                return {"owned": True, "accepted": False, "reason": "resume_pending", "operation": operation,
                        "task_id": task.task_id}
            if operation == "resume" and task.state == "pause_requested":
                return {"owned": True, "accepted": False, "reason": "pause_pending", "operation": operation,
                        "task_id": task.task_id}
            if operation == "resume" and task.state in {"path_active", "resume_requested", "accepted", "planning"}:
                return {"owned": True, "accepted": False, "reason": "already_running", "operation": operation,
                        "task_id": task.task_id}
            goals = self._backends.get("nav.goals") if self._backends is not None else None
            submit = getattr(goals, f"submit_{operation}", None)
            if not callable(submit):
                return {"owned": True, "accepted": False, "reason": "navigation_control_unavailable",
                        "operation": operation, "task_id": task.task_id}
            request_id = f"semantic-{operation}-{uuid.uuid4().hex}"
            result = submit(reason or f"agent_{operation}", task_id=task.task_id, request_id=request_id)
            if not isinstance(result, dict) or result.get("accepted") is not True:
                return {"owned": True, "accepted": False, "reason": str(
                    (result.get("reason") or "native_control_rejected")
                    if isinstance(result, dict) else "native_control_rejected"),
                    "operation": operation, "task_id": task.task_id, "request_id": request_id,
                    "native": result}
            task.state = f"{operation}_requested"
            self.planner_status.publish(f"{operation.upper()}_REQUESTED")
            return {"owned": True, "accepted": True, "operation": operation,
                    "task_id": task.task_id, "request_id": request_id,
                    "state": f"{operation}_requested", "execution_confirmed": False,
                    "native": result}

    def pause_owned_instruction(self, owner_id: str, reason: str = "agent_pause") -> dict:
        return self._control_owned_instruction(owner_id, "pause", reason)

    def resume_owned_instruction(self, owner_id: str, reason: str = "agent_resume") -> dict:
        return self._control_owned_instruction(owner_id, "resume", reason)

    def owned_instruction_status(self, owner_id: str) -> dict:
        """Separate command ownership, native arrival and visual task success."""
        with self._instruction_lock:
            if not owner_id or self._instruction_owner != owner_id:
                return {"owned": False, "terminal": True, "success": False, "state": "SUPERSEDED"}
            task = self._active_goal
            if self._instruction_cancel_requested:
                result = {
                    "owned": True,
                    "terminal": False,
                    "success": False,
                    "state": "CANCELLING",
                    "cancel_requested": True,
                    "stop_confirmed": False,
                    "reason": self._instruction_cancel_reason,
                }
                if self._follow_ref is not None:
                    ref = self._follow_ref
                    result.update(
                        follow_task_id=ref["follow_task_id"],
                        product_session_id=ref["product_session_id"],
                    )
                    servo = self._backends.get("VisualServoModule") if self._backends else None
                    if servo is None:
                        return {**result, "state": "FOLLOW_UNAVAILABLE"}
                    follow = servo.get_follow_task(ref["follow_task_id"], ref["product_session_id"])
                    if follow.get("found") is not True:
                        return {
                            **result,
                            "state": "FOLLOW_UNKNOWN",
                            "reason": str(follow.get("reason") or "follow_task_unknown"),
                        }
                    stopped = follow.get("terminal") is True
                    result.update(
                        state="CANCELLED" if stopped else "CANCELLING",
                        terminal=stopped,
                        stop_confirmed=stopped,
                        phase=str(follow.get("phase") or ""),
                        reason=str(follow.get("reason") or self._instruction_cancel_reason),
                        result=follow.get("result"),
                        children=follow.get("children", {}),
                        details=follow.get("details", {}),
                    )
                    return result
                if task is not None:
                    stopped = task.terminal
                    result.update(
                        state="CANCELLED" if stopped else "CANCELLING",
                        terminal=stopped,
                        stop_confirmed=stopped,
                        task_id=task.task_id,
                        request_id=task.request_id,
                        native_state=task.state,
                        native_reason=task.reason,
                    )
                    return result
                if self._visual_handoff:
                    result["state"] = "CANCEL_UNCONFIRMED"
                    return result
                return {**result, "state": "CANCELLED", "terminal": True, "stop_confirmed": True}
            if self._instruction_failure:
                return {"owned": True, "terminal": True, "success": False, "state": self._instruction_failure}
            result = {"owned": True, "terminal": False, "success": False,
                      "state": "FOLLOW" if self._visual_handoff else "RESOLVING"}
            if self._visual_handoff and self._follow_ref is not None:
                ref = self._follow_ref
                servo = self._backends.get("VisualServoModule") if self._backends else None
                if servo is None:
                    return {
                        **result,
                        "terminal": True,
                        "state": "FOLLOW_UNAVAILABLE",
                        "reason": "visual_servo_unavailable",
                    }
                follow = servo.get_follow_task(
                    ref["follow_task_id"],
                    ref["product_session_id"],
                )
                result.update(
                    follow_task_id=ref["follow_task_id"],
                    product_session_id=ref["product_session_id"],
                )
                if follow.get("found") is not True:
                    result.update(
                        terminal=True,
                        state="FOLLOW_UNKNOWN",
                        reason=str(follow.get("reason") or "follow_task_unknown"),
                    )
                    return result
                terminal = follow.get("terminal") is True
                domain_result = follow.get("result")
                result.update(
                    state=str(follow.get("state") or "unknown"),
                    terminal=terminal,
                    success=terminal and domain_result in {"success", "completed"},
                    phase=str(follow.get("phase") or ""),
                    reason=str(follow.get("reason") or ""),
                    result=domain_result,
                    children=follow.get("children", {}),
                    details=follow.get("details", {}),
                )
                return result
            with self._verification_lock:
                verification = self._verification
                if task is not None:
                    result.update(task_id=task.task_id, request_id=task.request_id)
                    if task.reason:
                        result["reason"] = task.reason
                if self._pending_observation is not None or "waiting_path" in self._object_candidates.values():
                    result["state"] = "CHECKING_OBSERVATION_PATH"
                elif (self._search is not None and self._search_is_current(self._search)
                      and (task is None or task.purpose == "search")):
                    result.update(state="SEARCHING", search_moves=self._search.moves,
                                  observed_views=len(self._search.views), pending_query=self._search.pending)
                elif verification is not None:
                    result.update(state=verification.status, terminal=verification.terminal,
                                  success=verification.state == "confirmed", confirmations=verification.confirmations)
                    if verification.evidence:
                        last_ev = verification.evidence[-1]
                        if last_ev.get("snapshot_id"):
                            result["last_observation"] = {
                                "snapshot_id": last_ev["snapshot_id"],
                                "site": last_ev.get("site", ""),
                                "verdict": last_ev["verdict"],
                            }
                    if verification.state == "confirmed":
                        evidence = verification.evidence[-1]
                        result["confirmed_target"] = {
                            "object_id": verification.target.object_id,
                            "label": verification.target.label,
                            "position": list(evidence["object_position"]),
                            "robot_position": list(evidence["robot_position"]),
                            "timestamp": evidence["timestamp"],
                        }
                        if self._target_reference:
                            result["confirmed_target"]["reference"] = self._target_reference.citation
                    if verification.reason:
                        result["reason"] = verification.reason
                elif task is not None:
                    result.update(state=task.state, task_id=task.task_id, request_id=task.request_id)
                    if task.state in {"rejected", "unconfirmed"} or (task.terminal and task.state != "recovering"):
                        result.update(
                            terminal=True,
                            success=task.state == "reached" and task.purpose == "place",
                        )
                return result

    def send_instruction(self, text: str) -> str:
        """Submit a direct domain instruction; public language tasks enter through Gateway/Agent.

        Args:
            text: Instruction in natural language, e.g. "go to the kitchen"
        """
        self._on_instruction(text)
        return _json.dumps({"status": "sent", "instruction": text})

    @skill(read_only=True)
    def get_planner_status(self) -> str:
        """Return current semantic planner state and counters."""
        state = self._last_nav_state or (f"NAVIGATION_{self._active_goal.state.upper()}" if self._active_goal else "IDLE")
        if self._verification is not None:
            state = self._verification.status
        if "waiting_path" in self._object_candidates.values():
            state = "OBSERVATION_PLANNER_WAITING"
        if self._pending_observation is not None:
            state = "CHECKING_OBSERVATION_PATH"
        pose = self._current_robot_pose
        pose_valid = (
            pose is not None
            and self._robot_pos is not None
            and not self._map_sample_is_stale(pose)
        )
        return _json.dumps(
            {
                "state": state,
                "object_candidates": dict(self._object_candidates),
                "object_verifications": dict(self._object_verifications),
                "current_instruction": self._current_instruction[:80] if self._current_instruction else "",
                "navigation_goal": self._active_goal.to_dict() if self._active_goal is not None else None,
                "resolve_count": self._resolve_count,
                "frontier_explores": self._frontier_count,
                "lera_triggers": self._lera_count,
                "failure_count": self._failure_count,
                "visual_search": {
                    "enabled": bool(self._visual_search),
                    "streaming": bool(self._streaming_visual_search),
                    "pending": self._visual_search_pending is not None,
                    "steps": int(self._visual_search_step_seq),
                    "rejected_positions": len(self._visual_rejected_positions),
                    "demoted_targets": len(self._visual_demoted_targets),
                    "grounded_targets": len(self._visual_grounded_targets),
                    "memory_count": len(self._visual_search_memory),
                    "last_reason": self._last_visual_search_reason[:120],
                    "fast_vision_enabled": self._fast_vision is not None,
                    "fast_vision_calls": int(self._fast_vision_calls),
                    "fast_vision_triggers": int(self._fast_vision_triggers),
                    "fast_vision_verify_hits": int(self._fast_vision_verify_hits),
                },
                "position_available": pose_valid,
                "position": (
                    [
                        round(float(self._robot_pos[0]), 3),
                        round(float(self._robot_pos[1]), 3),
                        round(float(self._robot_pos[2]), 3),
                    ]
                    if pose_valid and self._robot_pos is not None
                    else None
                ),
            }
        )

    @skill(
        description=(
            "Read objects from the latest scene graph as a JSON array of label, confidence and position. "
            "This is cached perception, not proof of a freshly confirmed target or an executable goal."
        ),
        read_only=True,
    )
    def get_scene_objects(self) -> str:
        """Return the latest scene graph objects for facade/API clients."""
        sg = self._current_scene_graph
        if sg is None or not getattr(sg, "objects", None):
            return _json.dumps([])
        objects: list[dict[str, Any]] = []
        for obj in sg.objects:
            pos = getattr(obj, "position", None)
            objects.append(
                {
                    "label": getattr(obj, "label", "") or "",
                    "confidence": float(getattr(obj, "confidence", 0.0)),
                    "position": [
                        float(getattr(pos, "x", 0.0)),
                        float(getattr(pos, "y", 0.0)),
                        float(getattr(pos, "z", 0.0)),
                    ]
                    if pos is not None
                    else [0.0, 0.0, 0.0],
                }
            )
        return _json.dumps(objects)

    @skill(
        description=(
            "Parse an instruction into a symbolic task plan without grounding or motion. "
            "status=parsed returns task_plan.v1; status=needs_llm returns a prompt, not a completed model request. "
            "A parsed plan still needs scene grounding with resolve_task_step and explicit execution."
        ),
        parameters={"instruction": "High-level natural-language task to decompose into ordered symbolic steps."},
        read_only=True,
    )
    def decompose_task(self, instruction: str) -> str:
        """Parse an instruction into a symbolic task plan without scene grounding.

        Rule-parsed instructions return ``status=parsed`` with a
        ``task_plan.v1`` payload.  Complex instructions return
        ``status=needs_llm`` and a decomposition prompt; neither result sends a
        navigation goal or resolves a scene object.

        Args:
            instruction: High-level task description, e.g. "fetch coffee from the kitchen"
        """
        if self._task_decomposer is None:
            return _json.dumps({"error": "task decomposer not loaded"})
        text = str(instruction or "").strip()
        if not text:
            return _json.dumps({"status": "invalid", "error": "instruction must not be blank"})
        try:
            plan = self._task_decomposer.decompose(text)
            if plan is None:
                return _json.dumps(
                    {
                        "status": "needs_llm",
                        "schema_version": "task_plan.v1",
                        "instruction": text,
                        "subgoals": [],
                        "subtasks": [],
                        "decomposition_prompt": self._task_decomposer.build_decomposition_prompt(text),
                    },
                    ensure_ascii=False,
                )
            payload = plan.to_dict()
            payload["status"] = "parsed"
            payload["subtasks"] = [goal.to_dict() for goal in plan.subgoals]
            return _json.dumps(payload, ensure_ascii=False)
        except Exception as exc:
            return _json.dumps({"error": str(exc)})

    @skill(
        description=(
            "Ground the active symbolic task step against the current scene and map identity. "
            "Pass JSON from decompose_task or a validated task_plan.v1. This returns a candidate only; "
            "it neither checks an executable route nor publishes motion. Waiting, invalid or needs_llm results "
            "are not successful execution."
        ),
        parameters={"task_plan": "Serialized task_plan.v1 JSON with instruction, ordered subgoals and current_step."},
        read_only=True,
    )
    def resolve_task_step(self, task_plan: str) -> str:
        """Ground the active symbolic task step against the current scene.

        ``task_plan`` is the JSON returned by :meth:`decompose_task` or by a
        validated symbolic LLM response.  This method only performs semantic
        grounding.  It returns a candidate with the current map identity and
        never calls ``preview_plan`` or publishes a navigation command.
        """
        try:
            payload = _json.loads(task_plan) if isinstance(task_plan, str) else task_plan
        except (TypeError, ValueError) as exc:
            return _json.dumps({"status": "invalid", "error": f"task plan must be JSON: {exc}"})
        if not isinstance(payload, dict):
            return _json.dumps({"status": "invalid", "error": "task plan must be an object"})
        if payload.get("status") == "needs_llm":
            return _json.dumps(
                {"status": "needs_llm", "instruction": payload.get("instruction", "")},
                ensure_ascii=False,
            )

        from decision.tasks.decomposition import SubGoalStatus, TaskDecomposer

        instruction = str(payload.get("instruction", "")).strip()
        raw_subgoals = payload.get("subgoals")
        if not isinstance(raw_subgoals, list):
            raw_subgoals = payload.get("subtasks")
        if not instruction or not isinstance(raw_subgoals, list):
            return _json.dumps({"status": "invalid", "error": "task plan requires instruction and subgoals"})
        try:
            plan = TaskDecomposer().parse_decomposition_response(
                instruction,
                {"subgoals": raw_subgoals},
            )
            for raw, goal in zip(raw_subgoals, plan.subgoals):
                if isinstance(raw, dict):
                    try:
                        goal.status = SubGoalStatus(str(raw.get("status", goal.status.value)))
                    except ValueError:
                        pass
            plan.current_step = int(payload.get("current_step", 0) or 0)
        except (TypeError, ValueError, OverflowError) as exc:
            return _json.dumps({"status": "invalid", "error": f"task plan is malformed: {exc}"})

        errors = plan.validate()
        if errors:
            return _json.dumps({"status": "invalid", "errors": list(errors)}, ensure_ascii=False)
        step = plan.active_subgoal
        if step is not None and step.step_id != plan.current_step:
            return _json.dumps(
                {
                    "status": "invalid",
                    "error": "current_step_does_not_match_active_subgoal",
                    "current_step": plan.current_step,
                    "active_step": step.step_id,
                },
                ensure_ascii=False,
            )
        if step is None:
            return _json.dumps({"status": "complete", "instruction": instruction}, ensure_ascii=False)

        from decision.tasks.decomposition import SubGoalAction

        if step.action not in {
            SubGoalAction.NAVIGATE,
            SubGoalAction.FIND,
            SubGoalAction.APPROACH,
            SubGoalAction.VERIFY,
        }:
            return _json.dumps(
                {
                    "status": "not_groundable",
                    "step_id": step.step_id,
                    "action": step.action.value,
                    "target": step.target,
                },
                ensure_ascii=False,
            )

        scene = self._current_scene_graph
        if scene is None or self._map_sample_is_stale(scene):
            return _json.dumps({"status": "waiting_for_fresh_scene_graph", "step_id": step.step_id})
        scene_map_id = str(getattr(scene, "map_id", "") or "")
        scene_epoch = int(getattr(scene, "content_epoch", 0) or 0)
        context = self._navigation_context
        if context is not None and context[1] and context[2] > 0:
            if (scene_map_id and scene_map_id != context[1]) or (scene_epoch and scene_epoch != context[2]):
                return _json.dumps(
                    {
                        "status": "stale_scene_map",
                        "step_id": step.step_id,
                        "scene_map_id": scene_map_id,
                        "scene_content_epoch": scene_epoch,
                        "active_map_id": context[1],
                        "active_content_epoch": context[2],
                    },
                    ensure_ascii=False,
                )
            scene_map_id = scene_map_id or context[1]
            scene_epoch = scene_epoch or context[2]
        hierarchy_errors = scene.validate_hierarchy()
        if hierarchy_errors:
            return _json.dumps(
                {"status": "scene_invalid", "errors": list(hierarchy_errors)}, ensure_ascii=False
            )
        if self._goal_resolver is None:
            return _json.dumps({"status": "resolver_unavailable", "step_id": step.step_id})

        query = step.target.strip()
        relation = step.parameters.get("relation")
        reference = step.parameters.get("reference")
        if relation and reference:
            query = f"{query} {relation} {reference}"
        grounding = self._grounding_scene(scene)
        object_query = parse_object_query(query) if not relation else None
        if object_query is not None:
            query = f"find {object_query.label.replace('_', ' ')}"
            aliases = {str(alias).strip().lower() for alias in object_query.aliases}
            for obj in grounding.get("objects", []):
                if str(obj.get("label", "")).strip().lower() in aliases:
                    obj["label"] = object_query.label.replace("_", " ")
        try:
            reload_kg = getattr(self._goal_resolver, "maybe_reload_kg", None)
            if callable(reload_kg):
                reload_kg()
            robot_pos = (
                self._robot_pos
                if (
                    self._current_robot_pose is not None
                    and self._robot_pos is not None
                    and not self._map_sample_is_stale(self._current_robot_pose)
                )
                else None
            )
            result = self._goal_resolver.fast_resolve(
                query,
                _json.dumps(grounding, ensure_ascii=False),
                robot_position=(
                    dict(zip(("x", "y", "z"), map(float, robot_pos)))
                    if robot_pos is not None
                    else None
                ),
            )
        except Exception as exc:
            logger.exception("Task-step semantic grounding failed")
            return _json.dumps({"status": "grounding_failed", "step_id": step.step_id, "error": str(exc)})
        if result is None or not bool(getattr(result, "is_valid", True)):
            return _json.dumps(
                {
                    "status": "unresolved",
                    "step_id": step.step_id,
                    "action": step.action.value,
                    "target": step.target,
                },
                ensure_ascii=False,
            )

        result_frame = str(getattr(result, "frame_id", "") or "")
        scene_frame = str(getattr(scene, "frame_id", "") or "")
        if result_frame and scene_frame and result_frame != scene_frame:
            return _json.dumps(
                {
                    "status": "stale_scene_frame",
                    "step_id": step.step_id,
                    "scene_frame_id": scene_frame,
                    "candidate_frame_id": result_frame,
                },
                ensure_ascii=False,
            )
        confidence = float(getattr(result, "confidence", 0.0) or 0.0)
        return _json.dumps(
            {
                "status": "resolved" if confidence >= self._fast_threshold else "candidate",
                "step_id": step.step_id,
                "action": step.action.value,
                "query": query,
                "target": step.target,
                "candidate_id": str(getattr(result, "candidate_id", "") or ""),
                "target_label": str(getattr(result, "target_label", "") or ""),
                "target_pose": {
                    "x": float(getattr(result, "target_x", 0.0) or 0.0),
                    "y": float(getattr(result, "target_y", 0.0) or 0.0),
                    "z": float(getattr(result, "target_z", 0.0) or 0.0),
                },
                "confidence": confidence,
                "evidence": {
                    "path": str(getattr(result, "path", "") or ""),
                    "reasoning": str(getattr(result, "reasoning", "") or ""),
                    "hint_room": str(getattr(result, "hint_room", "") or ""),
                },
                "map_id": scene_map_id,
                "content_epoch": scene_epoch,
                "frame_id": result_frame or scene_frame,
            },
            ensure_ascii=False,
        )

    # Visual Servo Fallback

    def _fallback_visual_servo(self, instruction: str) -> None:
        """Last resort: trigger VisualServoModule to find the target visually."""
        self._cancel_owned_goals("semantic_visual_handoff")
        self._current_instruction = ""
        self._current_goal_pose = None
        self._active_goal = None
        self._visual_handoff = True
        self.servo_target.publish(f"find:{instruction}")
        self.planner_status.publish("VISUAL_SERVO")
        logger.info("Semantic planner: fallback to visual servo for '%s'", instruction)

    def _stop_visual_handoff(self) -> None:
        if self._visual_handoff:
            self._visual_handoff = False
            if self._follow_ref is not None:
                ref, self._follow_ref = self._follow_ref, None
                servo = self._backends.get("VisualServoModule") if self._backends else None
                if servo is not None:
                    servo.cancel_follow_task(ref["follow_task_id"], ref["product_session_id"])
            else:
                self.servo_target.publish("stop")
