"""SemanticPlannerModule - unified semantic planning in one Module.

Replaces 4 separate modules (GoalResolver, Frontier, TaskDecomposer, ActionExecutor).
Internal strategies handle different algorithms.

The multi-turn agent loop has been extracted to AgentPlannerModule.
This module focuses on single-shot instruction processing.

Pipeline:
  instruction -> decompose -> resolve goal -> explore frontiers -> execute action
  own native NavigationGoalStatus (FAILED) -> LERa recovery -> new goal

Ports:
  In:  instruction, observation,
       navigation_state, goal_status, navigation_goal_status,
       topo_summary, room_graph
  Out: nav_command, task_plan, planner_status, servo_target, agent_message

Strategies:
  decomposer: "rules" | "llm"
  resolver:   "fast_slow" (default, Fast Path + Slow Path)
  explorer:   "frontier" (default, frontier scoring)
  executor:   "lera" (default, LERa recovery)

Usage::

    bp.add(SemanticPlannerModule, decomposer="rules")
    bp.add(LLMModule, backend="kimi")  # separate, wired via HostBuilder
"""

from __future__ import annotations

import json as _json
import logging
import math
import os
import re
import threading
import time
import uuid
from typing import Any

from decision.backends import BackendManager
from decision.modules.llm import LLMRequest, LLMResponse
from decision.semantic_navigation.execution import GoalExecution
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.intent import HybridSemanticIntentParser, SemanticAction, SemanticIntent, TravelMode
from decision.semantic_navigation.intent import normalize_floor_id as normalize_semantic_floor_id
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.observation import ObjectTarget, ObservationRequest, observation_candidates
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
from decision.semantic_navigation.visual_policy import FastVisionClient, HTTPVLAPolicyClient
from memory.spatial.places import PlaceCatalog, PlaceCatalogError, PlaceRef
from runtime.endpoints.mapd import MapClient
from runtime.module import Module, skill
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import Image
from runtime.registry import register
from runtime.stream import In, Out
from runtime.tf.frames import map_frame_id

logger = logging.getLogger(__name__)

# Minimum seconds between consecutive LERa triggers.
_LERA_COOLDOWN = 15.0
SEMANTIC_PLANNER_MAP_FRAME_ID = map_frame_id()


class _MapdPlaceQueries:
    """Expose the read-only mapd calls consumed by ``PlaceCatalog``."""

    def __init__(self, transport: object) -> None:
        self._transport = transport

    def list_maps(self) -> dict[str, Any]:
        return self._service("list_maps")

    def get_record(self, map_id: str) -> dict[str, Any]:
        return self._service("get_record", map_id=map_id)

    def poi_list(self, map_id: str = "") -> dict[str, Any]:
        return self._service("list_poi", map_id=map_id)

    def _service(self, action: str, **arguments: Any) -> dict[str, Any]:
        service = getattr(self._transport, "service", None)
        if not callable(service):
            raise TypeError("map query transport does not implement service")
        response = service(action, **arguments)
        if not isinstance(response, dict):
            raise TypeError(f"mapd {action} response must be an object")
        return response


from .instruction import _InstructionMixin
from .observation import _ObservationMixin
from .ownership import _OwnershipMixin
from .verification import _VerificationMixin


@register("semantic_planner", "default", description="Unified semantic planner module")
class SemanticPlannerModule(
    _InstructionMixin,
    _ObservationMixin,
    _VerificationMixin,
    _OwnershipMixin,
    Module,
    layer=4,
):
    """Unified semantic planner: decompose ->resolve ->explore ->execute.

    Internally composes GoalResolver, FrontierScorer, TaskDecomposer,
    ActionExecutor. Each is a strategy, not a separate Module.

    LERa integration
    ----------------
    Subscribes to correlated native NavigationGoalStatus. On own-task FAILED, calls
    ActionExecutor.lera_recover() and dispatches one of four strategies:
      retry_different_path -resolve a fresh goal (Navigation replans)
      expand_search        -ask FrontierScorer for an alternative frontier
      requery_goal         -re-run Fast->Slow goal resolution from scratch
      abort                -cancel owned tasks through nav_command
    """

    SOFT_DEPENDS = ["VectorMemoryModule", "TemporalMemoryModule", "SemanticMapperModule", "LLMModule"]

    # -- Inputs --
    instruction: In[str]  # single-shot resolve (Fast->Frontier->VisualServo)
    observation: In[SemanticObservation]
    navigation_state: In[NavigationState]
    goal_status: In[dict]
    navigation_goal_status: In[NavigationGoalStatus]
    topo_summary: In[str]  # from SemanticMapperModule
    room_graph: In[dict]  # serialized TopologySemGraph snapshot
    llm_response: In[LLMResponse]  # symbolic semantic-intent slow path

    # -- Outputs --
    task_plan: Out[dict]
    planner_status: Out[str]
    servo_target: Out[str]  # "find:<label>" ->VisualServoModule
    agent_message: Out[dict]
    nav_command: Out[str]  # symbolic inspection/building commands -> nav.goals
    llm_request: Out[LLMRequest]  # bounded symbolic semantic-intent request

    def __init__(
        self,
        decomposer: str = "rules",
        fast_path_threshold: float = 0.75,
        frontier_score_threshold: float = 0.2,
        max_frontiers: int = 10,
        approach_distance: float = 0.5,
        verification_timeout_s: float = 20.0,
        lera_cooldown: float = _LERA_COOLDOWN,
        llm_backend: str = "kimi",
        llm_model: str = "",
        scene_graph_max_age_s: float = 0.75,
        scene_graph_future_tolerance_s: float = 0.20,
        goal_republish_position_epsilon_m: float = 0.05,
        goal_republish_yaw_epsilon_rad: float = math.radians(5.0),
        save_dir: str = "",
        map_query: object | None = None,
        product_session_id: str = "",
        llm_base_url: str = "",
        llm_api_key_env: str = "OPENAI_API_KEY",
        llm_timeout_sec: float = 10.0,
        visual_search: bool = False,
        allow_live_mapless: bool = False,
        visual_search_timeout_s: float = 20.0,
        visual_search_recheck_s: float = 7.0,
        visual_search_step_callback: Any | None = None,
        streaming_visual_search: bool = False,
        visual_search_prefetch_m: float = 2.2,
        fast_vision_url: str = "",
        vla_policy_url: str = "",
        persist_scene_memory: bool = True,
        fast_vision_verify_only: bool = False,
        fast_vision_local: bool = False,
        verification_min_interval_s: float = 0.5,
        max_visual_candidates: int = 6,
        metacognition: MetacognitiveMonitor | None = None,
        **kw,
    ):
        super().__init__(**kw)
        self._product_session_id = product_session_id or os.environ.get("LINGTU_PRODUCT_SESSION_ID", "")
        self._observation_boundary: tuple[int, str, int] | None = None
        self._visual_search = bool(visual_search)
        self._allow_live_mapless = bool(allow_live_mapless)
        self._visual_search_timeout_s = max(1.0, float(visual_search_timeout_s))
        self._visual_search_recheck_s = max(1.0, float(visual_search_recheck_s))
        self._visual_search_step_callback = visual_search_step_callback
        self._streaming_visual_search = bool(streaming_visual_search)
        self._visual_search_prefetch_m = max(0.5, float(visual_search_prefetch_m))
        self._fast_vision = (
            FastVisionClient(fast_vision_url, local_lan=True if fast_vision_local else None)
            if str(fast_vision_url or "").strip()
            else None
        )
        self._fast_vision_verify_only = bool(fast_vision_verify_only)
        self._verification_min_interval_s = max(0.0, float(verification_min_interval_s))
        self._max_visual_candidates = max(1, int(max_visual_candidates))
        self._vla_policy = HTTPVLAPolicyClient(vla_policy_url) if str(vla_policy_url or "").strip() else None
        self._latest_observation_sequence = 0
        self._latest_observation_source_ts = 0.0
        self._latest_observation: SemanticObservation | None = None
        self._latest_observation_rx_mono = 0.0
        self._search: SearchHistory | None = None
        self._decomposer_strategy = decomposer
        self._fast_threshold = fast_path_threshold
        self._save_dir = save_dir
        self._frontier_threshold = frontier_score_threshold
        self._max_frontiers = max_frontiers
        self._approach_dist = approach_distance
        self._verification_timeout_s = float(verification_timeout_s)
        if not math.isfinite(self._verification_timeout_s) or self._verification_timeout_s <= 0:
            raise ValueError("verification_timeout_s must be finite and positive")
        self._lera_cooldown = lera_cooldown
        self._llm_backend = llm_backend
        self._llm_model = llm_model
        self._llm_base_url = llm_base_url
        self._llm_api_key_env = llm_api_key_env
        self._llm_timeout_sec = llm_timeout_sec
        self._scene_graph_max_age_s = max(0.0, float(scene_graph_max_age_s))
        self._scene_graph_future_tolerance_s = max(0.0, float(scene_graph_future_tolerance_s))
        self._goal_republish_position_epsilon_m = max(
            0.001,
            float(goal_republish_position_epsilon_m),
        )
        self._goal_republish_yaw_epsilon_rad = max(
            0.001,
            float(goal_republish_yaw_epsilon_rad),
        )

        # Backends (lazy init in setup)
        self._goal_resolver = None
        self._frontier_scorer = None
        self._task_decomposer = None
        self._action_executor = None
        self._backend_init_attempted = False
        self._backend_errors: dict[str, str] = {}

        # Map-frame pose published with perception, not raw odometry.
        self._robot_pos: tuple[float, float, float] | None = None
        self._current_robot_pose: PoseStamped | None = None

        # Scene graph -keep both JSON string (for GoalResolver) and
        # the original object (for LERa label extraction).
        self._latest_sg: str | None = None
        self._current_scene_graph: SceneGraph | None = None

        # Active instruction + resolved goal
        self._current_instruction: str = ""
        self._instruction_owner = ""
        self._attempt_id = ""
        self._instruction_failure = ""
        self._instruction_cancel_requested = False
        self._instruction_cancel_reason = ""
        self._instruction_lock = threading.RLock()
        self._current_goal_pose: PoseStamped | None = None
        self._last_goal_publish_signature: tuple[str, str, str, str] | None = None
        self._last_published_goal_pose: PoseStamped | None = None
        self._navigation_goals: dict[str, GoalExecution] = {}
        self._active_goal: GoalExecution | None = None
        self._visual_handoff = False
        self._follow_ref: dict | None = None
        self._pending_observation: ObservationRequest | None = None
        self._observation_retry_after = 0.0
        self._observation_image: Image | None = None
        self._verification: TargetVerification | None = None
        self._verification_lock = threading.RLock()
        self._verification_timer: threading.Timer | None = None
        self._object_candidates: dict[str, str] = {}
        self._object_verifications: dict[str, dict] = {}
        self._navigation_context: tuple[str, str, int] | None = None
        self._navigation_sequence = 0

        # LERa state -all guarded by _lera_lock
        self._lera_lock = threading.Lock()
        self._failure_count: int = 0
        self._last_nav_state: str = ""
        self._last_lera_time: float = 0.0
        self._lera_running: bool = False  # prevent concurrent LERa calls
        self._requery_count: int = 0  # cap requery_goal to avoid infinite loop

        # Sibling module references (set in on_system_modules)
        self._backends: BackendManager | None = None
        self._semantic_intent_parser = HybridSemanticIntentParser()
        self._map_query = map_query if map_query is not None else MapClient()
        self._place_catalog: PlaceCatalog | None = PlaceCatalog(_MapdPlaceQueries(self._map_query))
        self._nav_goal_service_available = False
        self._symbolic_llm_lock = threading.Lock()
        self._symbolic_llm_instruction_epoch = 0
        self._symbolic_llm_current_request_id = ""
        self._symbolic_llm_pending: dict[str, tuple[str, int]] = {}
        self._symbolic_llm_seq = 0
        self._last_vector_memory_query_only: bool = False
        self._latest_topo_summary: str = ""
        self._latest_room_graph: dict[str, Any] | None = None
        self._visual_search_lock = threading.RLock()
        self._visual_search_pending: dict[str, Any] | None = None
        self._visual_search_timer: threading.Timer | None = None
        self._visual_search_last_check_s: float = 0.0
        self._visual_search_history: list[tuple[int, str, str]] = []
        self._visual_search_actions: list[str] = []
        self._visual_search_step_seq: int = 0
        self._visual_grounded_targets: dict[str, ObjectTarget] = {}
        self._visual_rejected_positions: list[tuple[float, float, float]] = []
        self._visual_demoted_targets: list[tuple[tuple[float, float, float], float, float]] = []
        self._failed_approach_poses: dict[str, list[tuple[float, float]]] = {}
        self._visual_history_poses: list[tuple[float, float, float]] = []
        self._visual_search_memory: list[str] = []
        self._scene_memory = OnlineSceneMemory()
        if metacognition is not None:
            self._scene_memory.set_metacognition(metacognition)
        self._memory_view: ViewSnapshot | None = None
        self._target_reference: ObjectReference | None = None
        self._persist_scene_memory = bool(persist_scene_memory)
        self._active_target_standoff_m: float = float(self._approach_dist)
        self._last_visual_search_reason: str = ""
        self._fast_vision_lock = threading.RLock()
        self._fast_vision_pending: bool = False
        self._fast_vision_last_s: float = 0.0
        self._fast_vision_hits: list[
            tuple[float, tuple[float, float, float], float, tuple[float, float, float]]
        ] = []
        self._fast_vision_calls: int = 0
        self._fast_vision_triggers: int = 0
        self._fast_vision_verify_hits: int = 0
        self._execution_critic = ExecutionCritic()
        self._critic_notes: list[str] = []
        self._critic_last_pose_key: tuple[float, float, float, float] | None = None
        self._critic_doorways_rev: int = -1
        self._critic_doorways_cache: list[tuple[str, tuple[float, float, float], bool]] = []
        self._critic_wake_pending: bool = False
        self._visual_search_preparing: bool = False
        self._route_review_last_mono: float = -100.0

        # Stats
        self._resolve_count: int = 0
        self._frontier_count: int = 0
        self._lera_count: int = 0
        self._lera_recoveries: int = 0
        self._route_review_count: int = 0
        self._last_route_review: dict[str, Any] | None = None

    @property
    def world_memory(self) -> OnlineSceneMemory:
        """Persistent map-bound 3D semantic landmark and snapshot store."""
        return self._scene_memory

    @property
    def metacognition(self) -> MetacognitiveMonitor:
        """Shared spatial taboo and failure monitor bound to scene memory."""
        return self._scene_memory.metacognition

    def on_system_modules(self, modules: dict) -> None:
        self._backends = BackendManager(modules)
        self._nav_goal_service_available = self._backends.get("nav.goals") is not None

    def setup(self) -> None:
        self._init_backends()
        if self._visual_search and self._backends is not None:
            temporal = self._backends.get("TemporalMemoryModule") if self._persist_scene_memory else None
            self._scene_memory.use_history(temporal, self._product_session_id, self._backends.vector_memory)
        self.instruction.subscribe(self._on_instruction)
        self.observation.subscribe(self._on_observation)
        self.navigation_state.subscribe(self._on_navigation_state)
        self.goal_status.subscribe(self._on_goal_status)
        self.navigation_goal_status.subscribe(self._on_navigation_goal_status)
        self.topo_summary.subscribe(self._on_topo_summary)
        self.room_graph.subscribe(self._on_room_graph)
        self.llm_response.subscribe(self._on_llm_response)

    def stop(self) -> None:
        self._scene_memory.interrupt_attempt(self._attempt_id, "semantic_planner_stopped")
        self._begin_symbolic_llm_instruction_epoch()
        self._current_instruction = ""
        self._cancel_owned_goals("semantic_planner_stopped")
        self._stop_visual_handoff()
        self._scene_memory.finish_visit()
        super().stop()

    def _init_backends(self) -> None:
        """Lazy-load algorithm backends. Each backend is independent -one failure doesn't block others."""
        self._backend_init_attempted = True
        self._backend_errors.clear()
        self._goal_resolver = None
        self._frontier_scorer = None
        self._task_decomposer = None
        self._action_executor = None

        try:
            from decision.goals.resolver import GoalResolver
            from decision.llm.client import LLMConfig

            llm_cfg = LLMConfig(
                backend=self._llm_backend,
                model=self._llm_model,
                base_url=self._llm_base_url,
                api_key_env=self._llm_api_key_env,
                timeout_sec=self._llm_timeout_sec,
            )
            self._goal_resolver = GoalResolver(
                primary_config=llm_cfg,
                fast_path_threshold=self._fast_threshold,
                save_dir=self._save_dir,
            )
            prior_engine = getattr(self._goal_resolver, "_semantic_prior_engine", None)
            if prior_engine is not None:
                self._scene_memory.set_semantic_prior(prior_engine)
            logger.info("GoalResolver initialized (threshold=%.2f)", self._fast_threshold)
        except Exception as e:
            self._record_backend_error("goal_resolver", e)
            logger.warning("GoalResolver not available: %s", e)

        try:
            from decision.frontiers.scorer import FrontierScorer

            self._frontier_scorer = FrontierScorer()
            self._frontier_scorer.set_scene_memory(self._scene_memory)
            logger.info("FrontierScorer initialized")
        except Exception as e:
            self._record_backend_error("frontier_scorer", e)
            logger.warning("FrontierScorer not available: %s", e)

        try:
            from decision.tasks.decomposition import TaskDecomposer

            self._task_decomposer = TaskDecomposer()
            logger.info("TaskDecomposer initialized (strategy=%s)", self._decomposer_strategy)
        except Exception as e:
            self._record_backend_error("task_decomposer", e)
            logger.warning("TaskDecomposer not available: %s", e)

        try:
            from decision.tasks.actions import ActionExecutor

            self._action_executor = ActionExecutor(
                approach_distance=self._approach_dist,
            )
            logger.info("ActionExecutor (LERa) initialized")
        except Exception as e:
            self._record_backend_error("action_executor", e)
            logger.warning("ActionExecutor not available: %s", e)

    def _record_backend_error(self, backend: str, exc: Exception) -> None:
        detail = str(exc).strip()
        if detail:
            self._backend_errors[backend] = f"{type(exc).__name__}: {detail}"
        else:
            self._backend_errors[backend] = type(exc).__name__

    # Input handlers

    # Chat-facing message helpers
    def _chat(self, role: str, text: str, phase: str | None = None) -> None:
        """Publish a chat message for the Web ChatPanel.

        role: 'thinking' | 'assistant' | 'tool'
        phase: optional sub-state hint (e.g. 'decompose', 'fast_path', 'vector')
        """
        try:
            self.agent_message.publish(
                {
                    "role": role,
                    "text": text,
                    "ts": time.time(),
                    "phase": phase or "",
                    "run_id": self._instruction_owner,
                }
            )
        except Exception:
            pass  # never let chat failures affect planning


    def health(self) -> dict[str, Any]:
        info = super().port_summary()
        backends = {
            "goal_resolver": self._goal_resolver is not None,
            "frontier_scorer": self._frontier_scorer is not None,
            "task_decomposer": self._task_decomposer is not None,
            "action_executor": self._action_executor is not None,
        }
        missing = [name for name, ready in backends.items() if not ready]
        degraded = self._backend_init_attempted and bool(missing)
        degraded_reason = "; ".join(f"{name}: {self._backend_errors.get(name, 'unavailable')}" for name in missing)
        info["degraded"] = degraded
        info["degraded_reason"] = degraded_reason
        info["semantic_planner"] = {
            "decomposer": self._decomposer_strategy,
            "resolver": self._goal_resolver is not None,
            "frontier": self._frontier_scorer is not None,
            "executor": self._action_executor is not None,
            "backends": backends,
            "backend_init_attempted": self._backend_init_attempted,
            "backend_errors": dict(self._backend_errors),
            "degraded": degraded,
            "degraded_reason": degraded_reason,
            "resolves": self._resolve_count,
            "frontier_explores": self._frontier_count,
            "lera_triggers": self._lera_count,
            "failure_count": self._failure_count,
            "last_nav_state": self._last_nav_state,
            "current_instruction": self._current_instruction[:40] if self._current_instruction else "",
        }

        # Merge decision-layer metrics from GoalResolver.
        resolver = self._goal_resolver
        if resolver is not None and hasattr(resolver, "get_metrics"):
            info["semantic_planner"].update(resolver.get_metrics())
        info["semantic_planner"]["lera_recoveries"] = self._lera_recoveries
        info["semantic_planner"]["route_reviews"] = self._route_review_count
        info["semantic_planner"]["last_route_review"] = self._last_route_review
        info["semantic_planner"]["execution_critic"] = self._execution_critic.stats()

        return info
