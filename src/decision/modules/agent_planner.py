"""AgentPlannerModule - multi-turn agent loop for complex instructions.

Extracted from SemanticPlannerModule to separate single-shot instruction
resolution from multi-turn agent conversations.

The agent loop uses an LLM to decompose complex tasks into tool calls
(navigate_to, detect_object, query_memory, etc.), executing each step
and feeding results back until the task is complete or max steps reached.

Ports:
  In:  agent_instruction, scene_graph, robot_pose, mission_status
  Out: agent_message, planner_status

Usage::

    bp.add(AgentPlannerModule, alias="AgentPlannerModule", llm_backend="kimi")
"""

from __future__ import annotations

import asyncio
import concurrent.futures
import importlib.util
import json as _json
import logging
import math
import re
import threading
import time
import uuid
from collections.abc import Sequence
from dataclasses import dataclass, field
from functools import partial
from typing import Any

from decision.backends import BackendManager
from decision.semantic_navigation.agentic_harness import LocalNavigationScout, camera_pose_from_robot
from decision.semantic_navigation.clause_ledger import ClauseLedger
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.narration import NarrationCue, NarrationRouter
from decision.semantic_navigation.query import parse_object_query
from decision.semantic_navigation.search_memory import search_brief, search_plan
from decision.tasks.robot_memory import robot_owner
from decision.tasks.world_tools import AgentWorldToolAdapter
from runtime.module import Module, skill
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import InspectionTaskEvent, NavigationGoalStatus, NavigationState
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import SceneGraph
from runtime.msgs.sensor import Image, ImageFormat
from runtime.registry import register
from runtime.skills import discover_skills
from runtime.stream import In, Out
from runtime.tf.frames import map_frame_id

logger = logging.getLogger(__name__)

AGENT_PLANNER_MAP_FRAME_ID = map_frame_id()
_OBSERVATION_MAX_AGE_S = 0.75

# Skills blocked from the agent loop (safety-critical, must not be LLM-invoked).
_AGENT_SKILL_BLOCKLIST = {
    "navigate_to",  # keep motion through the planner-owned handler
    "navigate_to_object",
    "query_memory",  # keep memory filtering through the planner-owned handler
    "plan_search",
    "query_location",  # VectorMemory skill may expose query-only coordinates
    "send_instruction",  # avoid recursive self-triggering from inside the agent loop
    "emergency_stop",  # keep safety-state transitions outside the LLM control path
    "stop",
    "set_mode",
    "stop_navigation",
    "cancel_mission",
    "start_inspection",
    "navigate_to_deg", "find_object", "guide_to", "follow_person", "stop_servo",
    "start_follow", "cancel_follow_task",
    "run_agent_task", "cancel_agent_task",
    "vla_navigate", "go_to_tag",  # these adapters do not carry Agent task ownership
}


@dataclass
class AgentRun:
    instruction: str
    run_id: str = field(default_factory=lambda: f"agent-{uuid.uuid4().hex}")
    cancelled: bool = False
    future: concurrent.futures.Future | None = None
    planner: Any = None
    planner_revision: int | None = None
    follow_ref: dict[str, str] | None = None
    motion_attempted: bool = False
    motion_submitted: bool = False
    motion_success: bool = False
    follow_submitted: bool = False
    persistent_task: bool = False
    domain_task_id: str = ""
    domain_task_type: str = ""
    conversation_id: str = ""
    turn_id: str = ""
    domain_completion_reported: bool = False
    requires_execution_evidence: bool = True
    requires_object_confirmation: bool = False
    object_confirmed: bool = False
    object_query_instruction: str = ""
    state: str = "running"
    failure_reason: str = ""
    summary: str = ""
    completed_targets: list[dict[str, Any]] = field(default_factory=list)
    tool_audit: list[dict[str, Any]] = field(default_factory=list)
    clause_ledger: ClauseLedger | None = None


@register("agent_planner", "default", description="Multi-turn agent loop module")
class AgentPlannerModule(Module, layer=4):
    """Autonomous multi-turn agent loop for complex task decomposition and execution.

    Handles multi-turn conversations via the AgentLoop, producing navigation
    goals, servo targets, and chat messages.

    The module subscribes to scene graph and map-frame robot pose for context, and
    dispatches tool calls (navigate_to, detect_object, query_memory, etc.)
    through the AgentLoop's LLM-driven observe-think-act cycle.
    """

    SOFT_DEPENDS = ["VectorMemoryModule", "SemanticMapperModule", "LLMModule", "SemanticPlannerModule"]

    # -- Inputs --
    agent_instruction: In[str]  # multi-turn agent loop (observe->think->act cycle)
    scene_graph: In[SceneGraph]
    robot_pose: In[PoseStamped]
    observation_image: In[Image]
    navigation_state: In[NavigationState]
    navigation_goal_status: In[NavigationGoalStatus]
    inspection_task_event: In[InspectionTaskEvent]
    mission_status: In[dict]  # for nav_status context

    # -- Outputs --
    agent_message: Out[dict]  # chat-facing messages
    agent_event: Out[dict]  # structured turn/approval lifecycle events
    planner_status: Out[str]  # AGENT_RUNNING / AGENT_DONE / AGENT_FAILED

    def __init__(
        self,
        llm_backend: str = "kimi",
        llm_model: str = "",
        llm_base_url: str = "",
        llm_api_key_env: str = "",
        llm_timeout_sec: float = 10.0,
        max_steps: int = 10,
        timeout: float = 120.0,
        approach_distance: float = 0.5,
        conversation_db_path: str = "",
        waypoints_client: Any | None = None,
        scout_enabled: bool = False,
        scout: LocalNavigationScout | None = None,
        metacognition: MetacognitiveMonitor | None = None,
        **kw,
    ):
        super().__init__(**kw)
        self._llm_backend = llm_backend
        self._llm_model = llm_model
        self._llm_base_url = llm_base_url
        self._llm_api_key_env = llm_api_key_env
        self._llm_timeout_sec = float(llm_timeout_sec)
        self._max_steps = max_steps
        self._timeout = timeout
        self._approach_dist = approach_distance
        self._conversation_db_path = conversation_db_path or None
        self._conversations = None
        self._conversation_turn_futures: dict[str, concurrent.futures.Future] = {}

        # LLM client (lazy init in setup)
        self._llm_client = None
        self._llm_init_attempted = False

        # Map-frame position from the same perception pipeline as scene objects.
        self._robot_pos = [0.0, 0.0, 0.0]
        self._current_robot_pose: PoseStamped | None = None
        self._pose_rx_mono = 0.0
        self._navigation_context: tuple[str, str, int] | None = None
        self._navigation_sequence = 0

        # Scene graph - keep both JSON string and the original object.
        self._latest_sg: str | None = None
        self._current_scene_graph: SceneGraph | None = None
        self._scene_rx_mono = 0.0

        # Nav status (cached from mission_status for agent context)
        self._last_nav_state: str = ""
        self._estop_active: bool = False
        self._navigation_goal_status_by_request: dict[str, dict[str, Any]] = {}
        self._inspection_task_status_by_task: dict[str, dict[str, Any]] = {}

        # Latest camera / optional RGB-D frame for VLM tools and ScoutNav gating
        self._observation_image: Image | None = None
        self._observation_depth: np.ndarray | None = None
        self._camera_intrinsics: np.ndarray | None = None
        self._observation_map_from_camera: np.ndarray | None = None
        self._observation_ts: float | None = None
        self._latest_critic_alerts: list[Any] = []

        # Backend manager + agent tool discovery
        self._backends: BackendManager | None = None
        self._agent_tool_registry: dict[str, Any] = {}
        self._agent_tool_list: list[dict[str, Any]] = []

        # Stats
        self._agent_count: int = 0
        self._run_lock = threading.RLock()
        self._active_run: AgentRun | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._loop_thread: threading.Thread | None = None
        self._metacognition = metacognition or MetacognitiveMonitor()
        self._scout = scout or LocalNavigationScout()
        self._scout_enabled = bool(scout_enabled or scout is not None)
        self._world_tools = AgentWorldToolAdapter(self)
        self._guide = GuideController(
            narration_router=NarrationRouter(emit_fn=self._emit_narration),
            metacognition=self._metacognition,
            scout=self._scout,
            pause_fn=lambda tid, reason: self._guide_control("pause", tid, reason),
            resume_fn=lambda tid, reason: self._guide_control("resume", tid, reason),
            speed_fn=lambda tid, speed, reason: self._guide_speed(tid, speed, reason),
            waypoints_client=waypoints_client,
        )

    # ------------------------------------------------------------------
    # System integration
    # ------------------------------------------------------------------

    def on_system_modules(self, modules: dict) -> None:
        self._backends = BackendManager(modules)
        if self._guide._waypoints_client is None and modules.get("nav.waypoints") is not None:
            self._guide.bind_waypoints_client(modules.get("nav.waypoints"))
        self._refresh_agent_tools(modules)

    def _refresh_agent_tools(self, modules: dict[str, Any]) -> None:
        """Discover the Agent-allowed subset through the shared skill catalog."""
        self._agent_tool_registry, self._agent_tool_list = discover_skills(
            modules,
            exclude=_AGENT_SKILL_BLOCKLIST,
        )
        logger.info(
            "Agent planner tools: %d discovered (%d blocked)",
            len(self._agent_tool_list),
            len(_AGENT_SKILL_BLOCKLIST),
        )

    def setup(self) -> None:
        self._init_llm()
        self.agent_instruction.subscribe(self._on_agent_instruction)
        self.scene_graph.subscribe(self._on_scene_graph)
        self.robot_pose.subscribe(self._on_robot_pose)
        self.observation_image.subscribe(self._on_observation_image)
        self.navigation_state.subscribe(self._on_navigation_state)
        self.navigation_goal_status.subscribe(self._on_navigation_goal_status)
        self.inspection_task_event.subscribe(self._on_inspection_task_event)
        self.mission_status.subscribe(self._on_mission_status)

    def start(self) -> None:
        super().start()
        if self.conversation_available():
            from decision.llm.codex_app_server import app_server

            app_server.warm()

    def _init_llm(self) -> None:
        """Create LLM client for the agent loop."""
        self._llm_init_attempted = True
        try:
            from decision.llm.client import LLMConfig, create_llm_client
            from decision.llm.provider_credentials import apply_saved_credentials

            apply_saved_credentials()
            llm_cfg = LLMConfig(
                backend=self._llm_backend,
                model=self._llm_model,
                base_url=self._llm_base_url,
                api_key_env=self._llm_api_key_env,
                timeout_sec=self._llm_timeout_sec,
            )
            self._llm_client = create_llm_client(llm_cfg)
            logger.info(
                "AgentPlanner LLM client initialized (backend=%s)",
                self._llm_backend,
            )
        except Exception as e:
            logger.warning("AgentPlanner LLM client not available: %s", e)
            self._llm_client = None

    # ------------------------------------------------------------------
    # Input handlers
    # ------------------------------------------------------------------

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        """Cache scene graph for agent context."""
        sg_json = sg.to_json() if hasattr(sg, "to_json") else str(sg)
        self._latest_sg = sg_json
        self._current_scene_graph = sg
        self._scene_rx_mono = time.monotonic()

    # Freshness uses monotonic receipt time. Message stamps are sensor time, which
    # can differ from host wall time after an NTP step on boards without an RTC;
    # stamps are only compared with each other to keep observations aligned.
    def _valid_map_pose(self, pose: PoseStamped | None) -> bool:
        return (
            pose is not None and pose.frame_id == AGENT_PLANNER_MAP_FRAME_ID
            and all(math.isfinite(v) for v in (pose.x, pose.y, pose.z, pose.ts))
            and (pose is not self._current_robot_pose
                 or time.monotonic() - self._pose_rx_mono <= _OBSERVATION_MAX_AGE_S)
        )

    def _on_robot_pose(self, pose: PoseStamped) -> None:
        self._pose_rx_mono = time.monotonic()
        self._current_robot_pose = pose if self._valid_map_pose(pose) else None
        if self._current_robot_pose is not None:
            self._robot_pos = np.array([pose.x, pose.y, pose.z])
            if self._active_run is not None and self._active_run.clause_ledger is not None:
                self._active_run.clause_ledger.seed_pose((float(pose.x), float(pose.y), float(pose.z)))
            if self._guide.active:
                yaw = self._pose_yaw(pose)
                companion_dist: float | None = None
                scene = self._fresh_scene()
                if scene is not None:
                    dists = [
                        math.hypot(float(o["position"]["x"]) - float(pose.x), float(o["position"]["y"]) - float(pose.y))
                        for o in scene["objects"]
                        if "person" in str(o.get("label") or "").lower()
                    ]
                    if dists:
                        companion_dist = min(dists)
                memory = self._world_tools.get_memory() if self._backends is not None else None
                bgr = None
                if self._scout_enabled and self._observation_image is not None and self._observation_image.ts == pose.ts:
                    try:
                        bgr = self._observation_image.to_bgr().data
                    except (ValueError, TypeError):
                        bgr = None
                depth = self._observation_depth if self._scout_enabled else None
                k_arr = self._camera_intrinsics if self._scout_enabled else None
                cam_t = self._observation_map_from_camera if self._scout_enabled else None
                if depth is not None and cam_t is None:
                    cam_t = camera_pose_from_robot((float(pose.x), float(pose.y), float(pose.z), yaw))
                escort_res = self._guide.step_escort(
                    (float(pose.x), float(pose.y), float(pose.z), yaw),
                    ts=float(pose.ts or time.time()),
                    memory=memory,
                    companion_distance_m=companion_dist,
                    bgr=bgr,
                    depth=depth,
                    K=k_arr,
                    cam_to_world=cam_t,
                )
                self._latest_critic_alerts = list(escort_res.get("alerts") or ())

    @staticmethod
    def _pose_yaw(pose: Any | None) -> float:
        if pose is None:
            return 0.0
        if hasattr(pose, "pose") and hasattr(pose.pose, "orientation"):
            q = pose.pose.orientation
            return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return float(getattr(pose, "yaw", 0.0) or 0.0)

    def _on_observation_image(self, image: Image) -> None:
        self._observation_image = image

    def update_rgbd_observation(
        self,
        bgr: Any | None = None,
        depth: Any | None = None,
        K: Any | None = None,
        cam_to_world: Any | None = None,
        *,
        ts: float | None = None,
    ) -> None:
        """Cache aligned RGB-D inputs for WorldTools and optional ScoutNav gating."""
        eff_ts = float(ts if ts is not None else time.time())
        if bgr is not None:
            if isinstance(bgr, Image):
                self._observation_image = bgr
            else:
                self._observation_image = Image(np.asarray(bgr), format=ImageFormat.BGR, ts=eff_ts)
        if depth is not None:
            self._observation_depth = np.asarray(depth, dtype=np.float32)
        if K is not None:
            self._camera_intrinsics = np.asarray(K, dtype=np.float64)
        if cam_to_world is not None:
            self._observation_map_from_camera = np.asarray(cam_to_world, dtype=np.float64)
        if any(x is not None for x in (bgr, depth, K, cam_to_world)):
            self._observation_ts = eff_ts

    def step_scout(
        self,
        bgr: Any | None = None,
        depth: Any | None = None,
        K: Any | None = None,
        cam_to_world: Any | None = None,
        *,
        ts: float | None = None,
        critic_alerts: Sequence[Any] = (),
    ) -> Any | None:
        """Update RGB-D state and run one Look/Act ScoutNav step if scout is enabled."""
        self.update_rgbd_observation(bgr, depth, K, cam_to_world, ts=ts)
        if not self._scout_enabled:
            return None
        eff_depth = self._observation_depth
        eff_bgr = None
        if isinstance(bgr, np.ndarray):
            eff_bgr = bgr
        elif self._observation_image is not None:
            try:
                eff_bgr = self._observation_image.to_bgr().data
            except (ValueError, TypeError):
                eff_bgr = None
        if eff_depth is None and eff_bgr is None:
            return None
        pose = self._current_robot_pose
        if self._valid_map_pose(pose):
            rx, ry, rz = float(pose.x), float(pose.y), float(pose.z)
            yaw = self._pose_yaw(pose)
        else:
            rx = float(self._robot_pos[0])
            ry = float(self._robot_pos[1])
            rz = float(self._robot_pos[2]) if len(self._robot_pos) >= 3 else 0.0
            yaw = 0.0
        k_arr = self._camera_intrinsics if self._camera_intrinsics is not None else getattr(self, "_K", None)
        if eff_depth is not None and k_arr is None and getattr(eff_depth, "ndim", 0) >= 2 and eff_depth.shape[0] > 0 and eff_depth.shape[1] > 0:
            h, w = eff_depth.shape[:2]
            f = (0.5 * float(w)) / math.tan(math.radians(30.0))
            k_arr = np.array(
                [[f, 0.0, 0.5 * float(w - 1)], [0.0, f, 0.5 * float(h - 1)], [0.0, 0.0, 1.0]],
                dtype=np.float64,
            )
        cam_t = self._observation_map_from_camera if self._observation_map_from_camera is not None else getattr(self, "_map_from_camera", None)
        if eff_depth is not None and cam_t is None:
            cam_t = camera_pose_from_robot((rx, ry, rz, yaw))
        eff_ts = float(ts if ts is not None else (self._observation_ts if self._observation_ts is not None else time.monotonic()))
        return self._scout.observe(
            eff_bgr,
            eff_depth,
            k_arr,
            cam_t,
            robot_xy=(rx, ry),
            robot_z=rz,
            ts=eff_ts,
            critic_alerts=critic_alerts or self._latest_critic_alerts,
        )

    def _fresh_scene(self) -> dict | None:
        scene = self._current_scene_graph
        if (scene is None or scene.frame_id != AGENT_PLANNER_MAP_FRAME_ID
                or time.monotonic() - self._scene_rx_mono > _OBSERVATION_MAX_AGE_S):
            return None
        result = scene.to_dict()
        result["objects"] = [obj for obj in result["objects"] if obj["ts"] == scene.ts]
        ids = {obj["id"] for obj in result["objects"]}
        result["relations"] = [rel for rel in result["relations"]
                               if rel["subject_id"] in ids and rel["object_id"] in ids]
        for region in result["regions"]:
            region["object_ids"] = [oid for oid in region["object_ids"] if oid in ids]
        return result

    def _on_mission_status(self, status: dict) -> None:
        """Use legacy status only until native state is available."""
        if self._navigation_context is None:
            self._last_nav_state = status.get("state", "")

    def _on_navigation_state(self, state: NavigationState) -> None:
        context = (state.boot_id, state.map_id, int(state.map_content_epoch))
        if (self._navigation_context is not None and self._navigation_context[0] == state.boot_id
                and state.sequence <= self._navigation_sequence):
            return
        authority = str(getattr(state, "authority", "") or "").strip().lower()
        hold_reason = str(getattr(state, "hold_reason", "") or "").strip().lower()
        estop_active = (
            authority == "estop"
            or hold_reason in {"estop", "estop_active", "estop_latched", "safety_stop"}
            or hold_reason.startswith("estop_")
        )
        entered_estop = estop_active and not self._estop_active
        self._estop_active = estop_active
        self._world_tools.bind_context(context)
        if self._navigation_context is not None and self._navigation_context != context:
            if self._cancel_active_run("navigation_context_changed"):
                self.planner_status.publish("AGENT_CANCELLED")
            self._current_robot_pose = None
            self._current_scene_graph = None
            self._latest_sg = None
            self._observation_image = None
            self._observation_depth = None
            self._camera_intrinsics = None
            self._observation_map_from_camera = None
            self._observation_ts = None
            self._latest_critic_alerts.clear()
            self._metacognition.reset()
            self._scout.reset()
        self._navigation_context = context
        self._navigation_sequence = int(state.sequence)
        self._last_nav_state = state.to_dict()["lifecycle_state_name"]
        if entered_estop:
            self.cancel_all_for_estop("estop")

    def _on_navigation_goal_status(self, status: NavigationGoalStatus) -> None:
        data = status.to_dict()
        self._navigation_goal_status_by_request[status.request_id] = data
        if len(self._navigation_goal_status_by_request) > 256:
            oldest = next(iter(self._navigation_goal_status_by_request))
            self._navigation_goal_status_by_request.pop(oldest, None)
        self._sync_domain_task_status(data)

    def _on_inspection_task_event(self, event: InspectionTaskEvent) -> None:
        data = event.to_dict() if hasattr(event, "to_dict") else dict(event)
        task_id = str(data.get("task_id") or "").strip()
        if not task_id:
            return
        self._inspection_task_status_by_task[task_id] = data
        if len(self._inspection_task_status_by_task) > 256:
            oldest = next(iter(self._inspection_task_status_by_task))
            self._inspection_task_status_by_task.pop(oldest, None)
        self._sync_domain_task_status(data)

    # ------------------------------------------------------------------
    # Chat helper
    # ------------------------------------------------------------------

    def _chat(self, role: str, text: str, phase: str | None = None, *, run_id: str = "") -> None:
        """Publish a chat message for the Web ChatPanel.

        role: 'thinking' | 'assistant' | 'tool'
        phase: optional sub-state hint (e.g. 'agent_start', 'agent_done')
        """
        try:
            self.agent_message.publish(
                {
                    "role": role,
                    "text": text,
                    "ts": time.time(),
                    "phase": phase or "",
                    "run_id": run_id,
                }
            )
        except Exception:
            pass  # never let chat failures affect planning

    def _publish_conversation_event(self, event_type: str, conversation_id: str, **fields: Any) -> None:
        """Emit structured turn/approval lifecycle events without disturbing agent_message subscribers."""
        event = {
            "event_type": event_type,
            "type": event_type,
            "conversation_id": conversation_id,
            **fields,
            "ts": time.time(),
        }
        try:
            self.agent_event.publish(event)
        except Exception:
            pass
        gw = self._backends.get("GatewayModule") if self._backends is not None else None
        deliver = getattr(gw, "_on_agent_message", None) if gw is not None else None
        if callable(deliver):
            try:
                deliver(event)
            except Exception:
                logger.debug("Gateway conversation event delivery failed", exc_info=True)

    # ------------------------------------------------------------------
    # Multi-turn Agent Loop
    # ------------------------------------------------------------------

    def _on_agent_instruction(self, instruction: str) -> None:
        """Handle multi-turn agent instruction (observe->think->act cycle)."""
        if not instruction.strip() or self._closed:
            return
        with self._run_lock:
            run = self._new_run(instruction)
            if self._loop is None:
                self._loop = asyncio.new_event_loop()
                self._loop_thread = threading.Thread(target=self._loop.run_forever, name="agent_loop", daemon=True)
                self._loop_thread.start()
            self.planner_status.publish("AGENT_RUNNING")
            self._chat("thinking", "正在理解指令。", phase="agent_start", run_id=run.run_id)
            run.future = asyncio.run_coroutine_threadsafe(self._execute_run(run), self._loop)

    def _new_run(self, instruction: str) -> AgentRun:
        with self._run_lock:
            self._cancel_active_run("agent_instruction_replaced")
            self._active_run = AgentRun(instruction)
            pose = self._current_robot_pose
            start_pose = (float(pose.x), float(pose.y), float(pose.z)) if self._valid_map_pose(pose) else None
            ledger = ClauseLedger.from_instruction(instruction, start_pose=start_pose)
            self._active_run.clause_ledger = ledger
            # Reuse the typed task vocabulary for the completion contract. Only
            # an explicit, pure STATUS plan is informational; unknown or
            # unparsed instructions remain execution-gated.
            try:
                from decision.tasks.decomposition import SubGoalAction, TaskDecomposer

                decomposer = TaskDecomposer()
                entries = ledger.entries if ledger else []
                steps = decomposer.ordered_targets([entry.text for entry in entries]) if entries else []
                plan = None if steps else decomposer.decompose(instruction)
                if steps:
                    for entry, goal in zip(entries, steps, strict=True):
                        entry.target = re.sub(r"^(?:the|an?)\s+", "", goal.target, flags=re.IGNORECASE)
                        entry.requires_visual = goal.action is SubGoalAction.FIND
                actions = [goal.action for goal in plan.subgoals] if plan is not None else []
                self._active_run.requires_execution_evidence = not (
                    plan is not None
                    and bool(plan.subgoals)
                    and all(goal.action is SubGoalAction.STATUS for goal in plan.subgoals)
                )
                # Follow's rule plan may contain a symbolic FIND step for
                # person selection. That selection belongs to Follow's own
                # identity gate; it is not object-search confirmation.
                if (
                    plan is not None
                    and SubGoalAction.FIND in actions
                    and SubGoalAction.FOLLOW not in actions
                ):
                    self._active_run.requires_object_confirmation = True
                    targets = {goal.target.strip() for goal in plan.subgoals if goal.target.strip()}
                    if len(targets) == 1:
                        self._active_run.object_query_instruction = instruction
            except Exception:
                self._active_run.requires_execution_evidence = True
            planner = self._backends.get("SemanticPlannerModule") if self._backends else None
            if planner is not None:
                self._active_run.planner = planner
                self._active_run.planner_revision = planner.instruction_revision()
            if self._scout_enabled:
                self._scout.reset()
            self._agent_count += 1
            return self._active_run

    def _run_is_current(self, run: AgentRun) -> bool:
        return self._active_run is run and not run.cancelled and not self._closed

    @staticmethod
    def _motion_was_superseded(run: AgentRun) -> bool:
        if run.domain_task_id:
            return False
        if run.planner is None or run.follow_ref is not None:
            return False
        if not run.motion_submitted:
            return run.planner.instruction_revision() != run.planner_revision
        return run.planner.owned_instruction_status(run.run_id).get("state") == "SUPERSEDED"

    @staticmethod
    def _motion_status(run: AgentRun) -> dict | None:
        if run.planner is None or not run.motion_submitted:
            return None
        if run.follow_ref is None:
            return run.planner.owned_instruction_status(run.run_id)
        status = run.planner.get_follow_task(**run.follow_ref)
        found = status.get("found") is True
        terminal = found and status.get("terminal") is True
        details = status.get("details") or {}
        return {
            **run.follow_ref, **status,
            "owned": found, "terminal": terminal,
            "state": status.get("state", "FOLLOW_UNKNOWN"),
            "success": terminal and status.get("result") in {"success", "completed"},
            # Follow ends only after its owned native navigation children end.
            "stop_confirmed": terminal,
            "task_id": details.get("navigation_task_id") or next(reversed(status.get("children", {})), ""),
        }

    def _domain_task_status(self, run: AgentRun) -> dict | None:
        if not run.domain_task_id:
            return None
        if run.domain_task_type == "navigation":
            return next(
                (
                    item for item in reversed(list(self._navigation_goal_status_by_request.values()))
                    if str(item.get("task_id") or "") == run.domain_task_id
                ),
                None,
            )
        return self._inspection_task_status_by_task.get(run.domain_task_id)

    def _cancel_domain_task(self, run: AgentRun, reason: str) -> bool:
        if self._backends is None or not run.domain_task_id:
            return False
        request_id = f"agent-cancel-{uuid.uuid4().hex}"
        if run.domain_task_type == "inspection":
            inspection = self._backends.get("nav.inspection")
            cancel = getattr(inspection, "cancel_task", None) if inspection is not None else None
            if callable(cancel):
                try:
                    return cancel(task_id=run.domain_task_id, reason=reason, request_id=request_id) is True
                except Exception:
                    logger.warning("Agent failed to cancel inspection task %s", run.domain_task_id, exc_info=True)
                    return False
            commands = self._backends.get("nav.commands")
            cancel_cmd = getattr(commands, "cancel_inspection_task", None) if commands is not None else None
            if callable(cancel_cmd):
                try:
                    return cancel_cmd(task_id=run.domain_task_id, reason=reason, request_id=request_id) is True
                except Exception:
                    logger.warning("Agent failed to cancel inspection task %s", run.domain_task_id, exc_info=True)
                    return False
            return False
        goals = self._backends.get("nav.goals")
        submit_cancel = getattr(goals, "submit_cancel", None) if goals is not None else None
        if callable(submit_cancel):
            try:
                result = submit_cancel(reason, task_id=run.domain_task_id, request_id=request_id)
                return isinstance(result, dict) and (result.get("accepted") is True or result.get("success") is True)
            except Exception:
                logger.warning("Agent failed to cancel navigation task %s", run.domain_task_id, exc_info=True)
                return False
        commands = self._backends.get("nav.commands")
        cancel_task = getattr(commands, "cancel_task", None) if commands is not None else None
        if callable(cancel_task):
            try:
                receipt = cancel_task(run.domain_task_id, reason, request_id=request_id)
                if isinstance(receipt, dict):
                    return receipt.get("accepted") is True
                return getattr(receipt, "accepted", False) is True
            except Exception:
                logger.warning("Agent failed to cancel navigation task %s", run.domain_task_id, exc_info=True)
                return False
        return False

    def _control_domain_task(self, run: AgentRun, operation: str, reason: str) -> dict | None:
        if self._backends is None or not run.domain_task_id:
            return None
        request_id = f"agent-{operation}-{uuid.uuid4().hex}"
        if run.domain_task_type == "inspection":
            inspection = self._backends.get("nav.inspection")
            fn = getattr(inspection, f"{operation}_task", None) if inspection is not None else None
            if callable(fn):
                res = fn(task_id=run.domain_task_id, reason=reason, request_id=request_id)
                if isinstance(res, dict):
                    return res
                return {"accepted": res is True, "task_id": run.domain_task_id, "request_id": request_id}
            commands = self._backends.get("nav.commands")
            fn = getattr(commands, f"{operation}_inspection_task", None) if commands is not None else None
            if callable(fn):
                res = fn(task_id=run.domain_task_id, reason=reason, request_id=request_id)
                if isinstance(res, dict):
                    return res
                return {"accepted": res is True, "task_id": run.domain_task_id, "request_id": request_id}
            return None
        goals = self._backends.get("nav.goals")
        fn = getattr(goals, f"submit_{operation}", None) if goals is not None else None
        if callable(fn):
            res = fn(reason, task_id=run.domain_task_id, request_id=request_id)
            if isinstance(res, dict):
                return res
            return {"accepted": bool(res), "task_id": run.domain_task_id, "request_id": request_id}
        commands = self._backends.get("nav.commands")
        fn = getattr(commands, f"{operation}_task", None) if commands is not None else None
        if callable(fn):
            res = fn(run.domain_task_id, reason, request_id=request_id)
            if isinstance(res, dict):
                return res
            return {
                "accepted": getattr(res, "accepted", False) is True,
                "reason": str(getattr(res, "reason", "") or ""),
                "task_id": run.domain_task_id,
                "request_id": request_id,
            }
        return None

    def _cancel_run_motion(self, run: AgentRun, reason: str) -> bool:
        if run.domain_task_id:
            return self._cancel_domain_task(run, reason)
        if run.planner is None:
            return False
        if run.follow_ref is not None:
            return run.planner.cancel_follow_task(**run.follow_ref, reason=reason).get("accepted") is True
        return run.planner.cancel_owned_instruction(run.run_id, reason)

    def _cancel_active_run(self, reason: str) -> bool:
        with self._run_lock:
            run = self._active_run
            if (
                run is None
                or run.cancelled
                or (run.state in {"done", "failed"} and not run.persistent_task)
            ):
                return False
            run.cancelled, run.state = True, "cancelled"
            run.failure_reason = reason
            if run.future is not None:
                run.future.cancel()
            self._cancel_run_motion(run, reason)
            return True

    async def _execute_run(self, run: AgentRun):
        try:
            state = await self._run_agent_loop(run.instruction, run=run)
            with self._run_lock:
                if not self._run_is_current(run):
                    return state
                if self._motion_was_superseded(run):
                    raise asyncio.CancelledError
                refusal = self._completion_refusal(run)
                success = state is not None and state.completed and not state.failure_reason and refusal is None
                run.state = "done" if success else "failed"
                run.failure_reason = "" if success else str(
                    refusal or (state.failure_reason if state is not None else "") or "llm_unavailable"
                )
                run.summary = str(state.summary if state is not None else "")
                if not success:
                    self._cancel_run_motion(run, "agent_failed")
                self.planner_status.publish("AGENT_DONE" if success else "AGENT_FAILED")
                if success and run.requires_object_confirmation and run.object_confirmed:
                    message = "已找到与指令相符的候选目标，并完成视觉确认。"
                elif success and run.motion_success:
                    message = "任务已按执行反馈完成。"
                elif success:
                    message = run.summary
                else:
                    message = f"任务未完成：{run.failure_reason}"
                self._chat("assistant", message, phase="agent_done" if success else "agent_error",
                           run_id=run.run_id)
                return state
        except asyncio.CancelledError:
            self._cancel_run_motion(run, "agent_cancelled")
            if self._run_is_current(run):
                run.cancelled, run.state = True, "cancelled"
                run.failure_reason = "cancelled"
                self.planner_status.publish("AGENT_CANCELLED")
        except Exception:
            logger.exception("Agent loop failed")
            self._cancel_run_motion(run, "agent_error")
            if self._run_is_current(run):
                run.state = "failed"
                run.failure_reason = "agent_error"
                self.planner_status.publish("AGENT_FAILED")
                self._chat("assistant", "任务未完成，内部执行异常。", phase="agent_error",
                           run_id=run.run_id)

    def _run_agent_loop_sync(self, instruction: str) -> None:
        """Use the same managed loop for synchronous local callers."""
        self._on_agent_instruction(instruction)
        run = self._active_run
        if run is not None and run.future is not None:
            run.future.result(timeout=max(1.0, self._timeout + 5.0))

    def _conversation_store(self):
        from decision.tasks.conversation import ConversationStore

        with self._run_lock:
            if self._conversations is None:
                self._conversations = ConversationStore(self._conversation_db_path)
            return self._conversations

    def create_conversation(self, bot_id: str | None = None) -> dict:
        return self._conversation_store().create(bot_id)

    def list_conversations(self, archived: bool = False, bot_id: str | None = None) -> dict:
        return self._conversation_store().list(archived, bot_id)

    def search_conversations(self, query: str, archived: bool = False, bot_id: str | None = None) -> dict:
        return self._conversation_store().search(query, archived, bot_id)

    def fork_conversation(self, conversation_id: str, message_id: str) -> dict:
        return self._conversation_store().fork(conversation_id, message_id)

    def update_conversation(self, conversation_id: str, *, title: str | None = None,
                            archived: bool | None = None) -> dict:
        from decision.tasks.conversation import ConversationError

        with self._run_lock:
            store = self._conversation_store()
            if archived:
                status = _json.loads(self.get_agent_status())
                owns_run = any(turn.get("run_id") == status.get("run_id")
                               for turn in store.snapshot(conversation_id)["turns"] if turn.get("run_id"))
                if owns_run and (status["state"] == "running" or (
                    status["state"] in {"cancelled", "failed"} and not status["stop_confirmed"]
                )):
                    raise ConversationError("conversation_active")
            return store.update(conversation_id, title=title, archived=archived)

    def share_conversation(self, conversation_id: str) -> dict:
        return self._conversation_store().create_share(conversation_id)

    def revoke_conversation_share(self, conversation_id: str) -> dict:
        return self._conversation_store().revoke_share(conversation_id)

    def get_shared_conversation(self, token: str) -> dict:
        return self._conversation_store().shared(token)

    def get_conversation(self, conversation_id: str, before_seq: int | None = None) -> dict:
        snapshot = self._conversation_store().snapshot(conversation_id, before_seq=before_seq, limit=200)
        with self._run_lock:
            status = _json.loads(self.get_agent_status())
            run = self._active_run
            run_id = status.get("run_id")
            run_conversation_id = run.conversation_id if run is not None and run.run_id == run_id else ""
        owns_run = bool(run_id) and (
            run_conversation_id == conversation_id
            or (not run_conversation_id and any(turn.get("run_id") == run_id for turn in snapshot["turns"]))
        )
        is_active = status.get("state") == "running" or (
            status.get("state") in {"cancelled", "failed"} and not status.get("stop_confirmed")
        )
        snapshot["active_run"] = status if (owns_run and is_active) else None
        return snapshot

    def list_bots(self) -> dict:
        return self._conversation_store().list_bots()

    def save_bot(self, bot_id: str, profile: dict) -> dict:
        return self._conversation_store().save_bot(bot_id, profile)

    def delete_bot(self, bot_id: str) -> dict:
        return self._conversation_store().delete_bot(bot_id)

    def test_model_connection(self, provider: str, model: str | None = None) -> dict:
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import test_provider_connection

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        return test_provider_connection(self._llm_client.config, provider, model)

    def _sync_llm_client_key(self) -> None:
        import os

        if self._llm_client is None:
            return
        key_env = getattr(self._llm_client.config, "api_key_env", "")
        if key_env:
            self._llm_client._api_key = os.environ.get(key_env, "")
            if hasattr(self._llm_client, "_client"):
                self._llm_client._client = None

    def get_provider_credentials(self) -> dict:
        from decision.llm.provider_credentials import provider_credentials_status
        from decision.tasks.conversation import ConversationError

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        return provider_credentials_status()

    def save_provider_key(self, provider: str, api_key: str) -> dict:
        from decision.llm.provider_credentials import save_provider_key
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import invalidate_models_cache

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        result = save_provider_key(provider, api_key)
        invalidate_models_cache()
        self._sync_llm_client_key()
        return result

    def delete_provider_key(self, provider: str) -> dict:
        from decision.llm.provider_credentials import delete_provider_key
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import invalidate_models_cache

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        result = delete_provider_key(provider)
        invalidate_models_cache()
        self._sync_llm_client_key()
        return result

    def set_default_model(self, model: str) -> dict:
        from decision.llm.provider_credentials import save_default_model
        from decision.tasks.conversation import ConversationError

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        return save_default_model(model)

    def get_conversation_turn(self, conversation_id: str, turn_id: str) -> dict:
        return self._conversation_store().turn(conversation_id, turn_id)

    def cancel_all_for_estop(self, reason: str = "estop") -> dict:
        """Cancel all running/queued turns, pending approvals, and active motion on E-stop."""
        cancelled_turns = []
        orphan_approvals = []
        total_approvals = 0
        with self._run_lock:
            store = self._conversations
        if store is not None:
            cancelled_turns, orphan_approvals = store.cancel_active_turns(reason=reason)
            for cid, turn, final_message, approvals in cancelled_turns:
                if final_message is not None:
                    self.agent_message.publish(
                        {**final_message, "ts": time.time(), "phase": turn.get("kind") or "control"}
                    )
                for approval in approvals:
                    total_approvals += 1
                    self._publish_conversation_event("agent_approval", cid, approval=approval)
                future = self._conversation_turn_futures.get(turn["turn_id"])
                if future is not None:
                    future.cancel()
                self._publish_conversation_event("agent_turn", cid, turn=turn)
            for cid, approval in orphan_approvals:
                total_approvals += 1
                self._publish_conversation_event("agent_approval", cid, approval=approval)
        for future in list(self._conversation_turn_futures.values()):
            future.cancel()
        with self._run_lock:
            run_cancelled = self._cancel_active_run(reason)
            if run_cancelled:
                self.planner_status.publish("AGENT_CANCELLED")
        servo = self._backends.get("VisualServoModule") if self._backends is not None else None
        cancel_servo = getattr(servo, "cancel_for_estop", None) if servo is not None else None
        if callable(cancel_servo):
            try:
                cancel_servo(reason)
            except Exception:
                logger.warning("Agent failed to cancel VisualServoModule on E-stop", exc_info=True)
        return {
            "cancelled_turns": len(cancelled_turns),
            "cancelled_approvals": total_approvals,
            "cancelled_run": run_cancelled,
            "reason": reason,
        }

    def cancel_conversation_turn(self, conversation_id: str, turn_id: str) -> dict:
        store = self._conversation_store()
        turn, final_message, cancelled_approvals, changed = store._cancel_turn_details(
            conversation_id, turn_id
        )
        if not changed:
            return turn
        if final_message is not None:
            self.agent_message.publish(
                {**final_message, "ts": time.time(), "phase": turn.get("kind") or "control"}
            )
        for approval in cancelled_approvals:
            self._publish_conversation_event("agent_approval", conversation_id, approval=approval)
        future = self._conversation_turn_futures.get(turn_id)
        if future is not None:
            future.cancel()
        with self._run_lock:
            if self._active_run is not None and self._active_run.turn_id == turn_id:
                if self._cancel_active_run("turn_cancelled"):
                    self.planner_status.publish("AGENT_CANCELLED")
        self._publish_conversation_event("agent_turn", conversation_id, turn=turn)
        return turn

    def decide_conversation_approval(self, conversation_id: str, approval_id: str, approved: bool) -> dict:
        receipt = self._conversation_store().decide_approval(conversation_id, approval_id, approved)
        self._publish_conversation_event("agent_approval", conversation_id, approval=receipt)
        return receipt

    def conversation_available(self) -> bool:
        return not self._closed and self._llm_client is not None and importlib.util.find_spec("agents") is not None

    def get_conversation_options(self) -> dict:
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import get_conversation_options

        if not self.conversation_available():
            raise ConversationError("agent_unavailable")
        return {**get_conversation_options(self._llm_client.config),
                "permission_modes": ["read_only", "default", "full_access"], "default_permission_mode": "default"}

    def get_agent_providers(self) -> dict:
        """Describe external ACP providers without installing or authenticating them."""
        from decision.llm.acp import acp_provider_statuses
        from decision.tasks.conversation import ConversationError

        if self._closed or self._llm_client is None:
            raise ConversationError("agent_unavailable")
        return {"providers": acp_provider_statuses(self._llm_client.config)}

    def codex_connection(self, action: str = "status", login_id: str = "") -> dict:
        from decision.llm.codex_app_server import app_server

        if action == "status":
            return app_server.status()
        if action == "start":
            return app_server.start_login()
        if action == "poll":
            return app_server.poll_login(login_id)
        if action == "cancel":
            return app_server.cancel_login(login_id)
        if action == "disconnect":
            return app_server.disconnect()
        raise ValueError("unknown_connection_action")

    def upload_conversation_attachment(self, conversation_id: str, attachment_id: str,
                                       name: str, mime_type: str, data_base64: str, *, model: str | None = None) -> dict:
        import base64
        import binascii

        from decision.llm.conversation_models import conversation_config
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import prepare_attachment, validate_conversation_selection

        if not self.conversation_available():
            raise ConversationError("agent_unavailable")
        store = self._conversation_store()
        old = store.attachment(conversation_id, attachment_id)
        if old is not None:
            try:
                data = base64.b64decode(data_base64, validate=True)
            except (ValueError, binascii.Error) as exc:
                raise ConversationError("invalid_attachment_base64") from exc
            if old["name"] != name or old["data"] != data:
                raise ConversationError("attachment_id_conflict")
            return store.attachment_receipt(old)
        config = conversation_config(self._llm_client.config, model)
        validate_conversation_selection(config, model, "default", [])
        attachment = prepare_attachment(config, name, mime_type, data_base64)
        return store.save_attachment(conversation_id, attachment_id, attachment)

    def get_conversation_attachment(self, conversation_id: str, attachment_id: str) -> dict:
        """Return one stored attachment for the conversation download boundary."""
        from decision.tasks.conversation import ConversationError

        attachment = self._conversation_store().attachment(conversation_id, attachment_id)
        if attachment is None:
            raise ConversationError("attachment_not_found")
        return attachment

    def submit_conversation_message(self, conversation_id: str, message_id: str, text: str,
                                    reply_to_message_id: str | None = None, *, reply_quote: str | None = None, motion_guard=None,
                                    model: str | None = None, reasoning: str = "default",
                                    attachment_ids: list[str] | None = None, permission_mode: str = "default",
                                    domain_tools: list[dict] | None = None, invoke_domain_tool=None,
                                    map_context: dict | None = None, persona: str = "", enqueue: bool = False,
                                    workspace_cwd: str | None = None) -> dict:
        from decision.tasks.conversation import ConversationError
        from decision.tasks.conversation_inputs import validate_conversation_selection

        if not self.conversation_available():
            raise ConversationError("agent_unavailable")
        store = self._conversation_store()
        attachments = store.attachments(conversation_id, attachment_ids or [])
        validate_conversation_selection(self._llm_client.config, model, reasoning, attachments)
        resolved_model = model or getattr(self._llm_client.config, "model", None)
        receipt, created = store.accept(conversation_id, message_id, text, reply_to_message_id,
                                        reply_quote=reply_quote, enqueue=enqueue,
                                        control=self.classify_instruction_control(text) is not None,
                                        model=model, resolved_model=resolved_model, reasoning=reasoning,
                                        attachment_ids=attachment_ids, permission_mode=permission_mode, map_context=map_context, persona=persona)
        if not created:
            return receipt
        self._publish_conversation_event("agent_turn", conversation_id, turn=receipt)
        with self._run_lock:
            if self._loop is None:
                self._loop = asyncio.new_event_loop()
                self._loop_thread = threading.Thread(target=self._loop.run_forever, name="agent_loop", daemon=True)
                self._loop_thread.start()
            future = asyncio.run_coroutine_threadsafe(
                self._dispatch_conversation_turn(conversation_id, receipt["turn_id"], text, motion_guard,
                                                resolved_model, reasoning, attachments, permission_mode,
                                                domain_tools, invoke_domain_tool, map_context, persona,
                                                workspace_cwd), self._loop)
            self._conversation_turn_futures[receipt["turn_id"]] = future
            future.add_done_callback(lambda done: self._conversation_turn_futures.pop(receipt["turn_id"], None))
        return receipt

    def edit_queued_conversation(self, conversation_id: str, turn_id: str, text: str | None) -> dict:
        turn = self._conversation_store().edit_queued(conversation_id, turn_id, text)
        if text is None:
            future = self._conversation_turn_futures.get(turn_id)
            if future is not None:
                future.cancel()
            self._publish_conversation_event("agent_turn", conversation_id, turn=turn)
        return turn

    def promote_queued_conversation(self, conversation_id: str, turn_id: str) -> dict:
        return self._conversation_store().promote_queued(conversation_id, turn_id)

    async def _dispatch_conversation_turn(self, conversation_id, turn_id, text, *args):
        store = self._conversation_store()
        while store.turn(conversation_id, turn_id)["state"] == "queued":
            claimed = store.claim_queued(conversation_id, turn_id)
            if claimed is not None:
                text = claimed
                self._publish_conversation_event(
                    "agent_turn", conversation_id, turn=store.turn(conversation_id, turn_id)
                )
                break
            await asyncio.sleep(0.1)
        if store.turn(conversation_id, turn_id)["state"] == "running":
            await self._execute_conversation_turn(conversation_id, turn_id, text, *args)

    async def _execute_conversation_turn(self, conversation_id: str, turn_id: str, text: str, motion_guard,
                                         model: str | None = None, reasoning: str = "default",
                                         attachments: list[dict] | None = None, permission_mode: str = "default",
                                         domain_tools: list[dict] | None = None, invoke_domain_tool=None,
                                         map_context: dict | None = None, persona: str = "",
                                         workspace_cwd: str | None = None):
        from decision.tasks.conversation_runtime import execute_conversation_turn

        return await execute_conversation_turn(
            self,
            conversation_id,
            turn_id,
            text,
            motion_guard,
            model=model,
            reasoning=reasoning,
            attachments=attachments,
            permission_mode=permission_mode,
            domain_tools=domain_tools,
            invoke_domain_tool=invoke_domain_tool,
            map_context=map_context,
            persona=persona,
            workspace_cwd=workspace_cwd,
        )

    async def _run_agent_loop(self, instruction: str, *, run: AgentRun | None = None):
        """Build AgentLoop with tool bindings and run."""
        from decision.tasks.agent import AgentLoop

        run = run or self._new_run(instruction)
        if not self._run_is_current(run) or self._llm_client is None:
            return

        # Give the first decision the last outcome without replaying tools or restoring ownership.
        search_hint = ""
        query = parse_object_query(instruction) if not run.clause_ledger else None
        if query:
            plan = await asyncio.to_thread(self.plan_search, query.phrase)
            if plan["attempts"] or plan["locations"]:
                search_hint = _json.dumps(search_brief(plan), ensure_ascii=False)

        # Tool handlers bound to this module's capabilities
        handlers = {
            "navigate_to": partial(self._tool_navigate_to, run=run),
            "navigate_to_object": partial(self._tool_navigate_to_object, run=run),
            "navigate_to_deg": partial(self._tool_navigate_to_deg, run=run),
            "find_object": partial(self._tool_find_object, run=run),
            "guide_to": partial(self._tool_guide_to, run=run),
            "follow_person": partial(self._tool_follow_person, run=run),
            "stop_servo": partial(self._tool_stop_servo, run=run),
            "detect_object": self._tool_detect_object,
            "query_memory": self._tool_query_memory,
            "plan_search": self.plan_search,
            "say": partial(self._tool_say, run=run),
            **self._world_tools.handlers(run, navigate_fn=partial(self._tool_navigate_to_deg, run=run, waypoint=True)),
        }

        agent = AgentLoop(
            llm_client=self._llm_client,
            tool_registry=self._agent_tool_registry,
            tool_list=self._agent_tool_list,
            tool_handlers=handlers,
            context_fn=partial(self._agent_context, search_hint=search_hint),
            max_steps=self._max_steps,
            timeout=self._timeout,
            llm_timeout=self._llm_timeout_sec,
            cancelled=lambda: not self._run_is_current(run) or self._motion_was_superseded(run),
            completion_check=lambda: self._completion_refusal(run),
            audit_sink=run.tool_audit,
            scout=self._scout if self._scout_enabled else None,
        )
        try:
            return await agent.run(instruction)
        finally:
            run.tool_audit[:] = list(agent._tool_call_audit)

    @staticmethod
    def _completion_refusal(run: AgentRun) -> str | None:
        """Reject a claimed success without evidence for execution tasks."""
        if not run.requires_execution_evidence:
            return None
        if run.persistent_task:
            return None if run.follow_ref is not None else "The native task is still running; query its status before completing."
        if not run.motion_attempted:
            return "The task requires execution evidence, but no execution tool was called."
        if not run.motion_success:
            return "The requested motion has not completed successfully."
        if run.requires_object_confirmation and not run.object_confirmed:
            return "The requested object has not been visually confirmed."
        ledger = run.clause_ledger
        if ledger is not None:
            if ledger.has_contradiction():
                return "A route clause is marked contradicted; backtrack or re-verify before completing."
            if (ledger.updates_count or any(e.target for e in ledger.entries)) and not ledger.all_completed():
                pending = ", ".join(f"C{e.clause_id}" for e in ledger.unverified_clauses())
                return f"Multi-step route has unverified clauses: {pending}."
        return None

    @staticmethod
    def _finish_domain_task(run: AgentRun, status: dict[str, Any]) -> str:
        """A native terminal event and a status query describe the same motion."""
        state = str(status.get("state_name") or status.get("current_state") or "").upper()
        run.motion_success = state in {"SUCCESS", "SUCCEEDED", "REACHED"}
        run.persistent_task = False
        run.domain_completion_reported = True
        run.cancelled = state in {"CANCELLED", "CANCELED"}
        if run.motion_success:
            if run.domain_task_type == "navigation" and run.clause_ledger:
                run.clause_ledger.record_arrival(visual=False)
            run.failure_reason = AgentPlannerModule._completion_refusal(run) or ""
        else:
            run.failure_reason = str(status.get("reason") or state.lower() or "task_failed")
        if run.motion_success and run.failure_reason and run.future is not None and not run.future.done():
            run.state = "running"
            run.summary = "当前路段已到达，任务尚未完成。"
            run.failure_reason = ""
            return state
        run.state = "cancelled" if run.cancelled else ("failed" if run.failure_reason else "done")
        run.summary = f"任务未完成：{run.failure_reason}。" if run.failure_reason else "任务已按原生反馈完成。"
        return state

    def _sync_domain_task_status(self, status: dict[str, Any]) -> None:
        task_id = str(status.get("task_id") or "").strip()
        if not task_id or status.get("terminal") is not True:
            return
        with self._run_lock:
            run = self._active_run
            if (run is None or run.domain_task_id != task_id
                    or run.domain_completion_reported):
                return
            state = self._finish_domain_task(run, status)
            if run.state == "running":
                return
            success = run.state == "done"
            completion = {
                "run_id": run.run_id,
                "conversation_id": run.conversation_id,
                "turn_id": run.turn_id,
                "task_id": task_id,
                "task_type": run.domain_task_type,
                "state": state,
                "success": success,
                "reason": run.failure_reason,
            }
        self.planner_status.publish("AGENT_DONE" if success else "AGENT_FAILED")
        self._publish_domain_completion(run, completion)

    def _publish_domain_completion(self, run: AgentRun, completion: dict[str, Any]) -> None:
        text = (
            "当前步骤已完成，整项任务仍未完成。" if run.motion_success and not completion["success"]
            else "导航已到达目标。" if completion["task_type"] == "navigation" and completion["success"]
            else "巡检任务已完成。" if completion["task_type"] == "inspection" and completion["success"]
            else f"{('导航' if completion['task_type'] == 'navigation' else '巡检')}任务未完成，"
                 f"状态为 {completion['state']}。"
                 f"{(' 原因：' + completion['reason'] + '。') if completion['reason'] else ''}"
        )
        conversation_id = completion["conversation_id"]
        turn_id = completion["turn_id"]
        if conversation_id and turn_id:
            try:
                store = self._conversation_store()
                if store.turn(conversation_id, turn_id).get("state") == "running":
                    return
                message = store.append(
                    conversation_id,
                    turn_id,
                    "assistant",
                    text,
                    message_id=f"native-completion-{completion['run_id']}",
                    run_id=completion["run_id"],
                    kind=f"{completion['task_type']}_result",
                    metadata={
                        "status": "completed" if completion["success"] else "failed",
                        "activity_type": "model",
                        "activity_state": "completed" if completion["success"] else "failed",
                        "native_task": completion,
                    },
                )
                self.agent_message.publish({**message, "ts": time.time(), "phase": message["kind"]})
                return
            except Exception:
                logger.debug("native completion could not be persisted", exc_info=True)
        self._chat("assistant", text, phase=f"{completion['task_type']}_result", run_id=completion["run_id"])

    def _sync_cached_domain_task(self, run: AgentRun | None) -> None:
        if run is None or not run.domain_task_id or run.domain_completion_reported:
            return
        status = self._domain_task_status(run)
        if isinstance(status, dict):
            self._sync_domain_task_status(status)

    @staticmethod
    def _record_domain_task(run: AgentRun | None, name: str, result: Any) -> None:
        if run is None:
            return
        payload = result
        if isinstance(payload, str):
            try:
                payload = _json.loads(payload)
            except (TypeError, ValueError):
                return
        if not isinstance(payload, dict):
            return
        if name in {"start_navigation", "start_inspection_route"}:
            accepted = payload.get("accepted") is True or payload.get("ok") is True
            task_id = str(payload.get("task_id") or "").strip()
            run.motion_attempted = True
            if accepted and task_id:
                run.motion_submitted = True
                run.motion_success = False
                run.persistent_task = True
                run.domain_task_id = task_id
                run.domain_task_type = "inspection" if name == "start_inspection_route" else "navigation"
                run.domain_completion_reported = False
            return
        if name not in {"get_navigation_status", "get_inspection_status"}:
            return
        task_id = str(payload.get("task_id") or "")
        if not run.domain_task_id or task_id != run.domain_task_id or run.domain_completion_reported:
            return
        status = payload.get("status") if name == "get_navigation_status" else payload
        if name == "get_inspection_status" and isinstance(payload.get("latest_event"), dict):
            status = {**payload, **payload["latest_event"]}
        if not isinstance(status, dict) or status.get("terminal") is not True:
            return
        AgentPlannerModule._finish_domain_task(run, status)

    def stop(self) -> None:
        self._cancel_active_run("agent_stopped")
        loop = self._loop
        if loop is not None:
            async def shutdown():
                pending = [task for task in asyncio.all_tasks() if task is not asyncio.current_task()]
                for task in pending:
                    task.cancel()
                if pending:
                    await asyncio.gather(*pending, return_exceptions=True)
                if self._conversations is not None:
                    self._conversations.close()
                    self._conversations = None
                close = getattr(self._llm_client, "close", None)
                if close is not None:
                    await close()
            try:
                asyncio.run_coroutine_threadsafe(shutdown(), loop).result(timeout=3.0)
            except Exception:
                logger.exception("Agent shutdown did not finish cleanly")
            loop.call_soon_threadsafe(loop.stop)
            if self._loop_thread is not None:
                self._loop_thread.join(timeout=3.0)
            if not loop.is_running():
                loop.close()
            self._loop = self._loop_thread = None
        if loop is None and self._conversations is not None:
            self._conversations.close()
            self._conversations = None
        super().stop()

    @skill
    def run_agent_task(self, instruction: str) -> str:
        """Admit one task only after the previous task has relinquished motion."""
        with self._run_lock:
            if not instruction.strip() or self._closed:
                return _json.dumps({"run_id": "", "state": "unavailable", "accepted": False})
            current = _json.loads(self.get_agent_status())
            run = self._active_run
            reason = ""
            if run is not None:
                if run.state == "running":
                    reason = "task_active"
                elif run.state in {"cancelled", "failed"} and not current["stop_confirmed"]:
                    reason = "stop_unconfirmed"
            if reason:
                return _json.dumps({"accepted": False, "reason": reason,
                                    "run_id": run.run_id, "state": run.state, "task_status": current})
            self._on_agent_instruction(instruction)
            return _json.dumps({"accepted": True, "run_id": self._active_run.run_id,
                                "state": self._active_run.state})

    @staticmethod
    def classify_instruction_control(text: str) -> str | None:
        """Recognize complete control utterances without interpreting arbitrary tasks."""
        normalized = re.sub(r"\s+", " ", str(text).strip().lower()).strip("。！？!?.,，；;")
        controls = {
            "query": {"现在在干什么", "你现在在干什么", "现在在做什么", "现在什么状态", "当前任务", "任务状态",
                      "当前状态", "跟随状态", "为什么不走", "为什么停止",
                      "进展如何", "找到没有", "找到没", "current status", "task status", "what are you doing"},
            "cancel": {"停", "停下", "停止", "停下来", "不用跟了", "别跟了", "取消", "取消任务", "停止任务",
                       "结束当前任务", "取消当前任务", "停止当前任务", "停止跟随", "取消跟随", "请停止跟随",
                       "结束任务", "不用找了", "stop", "cancel", "cancel task", "stop following"},
            "keep": {"继续跟着他", "继续跟着我", "继续跟随", "继续找", "保持当前任务", "保持跟随",
                     "keep following", "keep searching"},
            "pause": {"暂停", "暂停一下", "暂停任务", "暂停导航", "暂停当前导航", "请暂停导航",
                       "等我一下", "pause", "pause task"},
            "resume": {"继续", "继续任务", "继续导航", "继续当前导航", "恢复", "恢复任务", "恢复导航",
                        "请恢复导航", "resume", "resume task"},
        }
        return next((operation for operation, phrases in controls.items() if normalized in phrases), None)

    def handle_instruction_control(self, text: str, expected_run_id: str | None = None) -> dict:
        """Handle current-task controls without waiting for a model response."""
        operation = self.classify_instruction_control(text)
        with self._run_lock:
            status = _json.loads(self.get_agent_status())
            status["found"] = bool(status.get("run_id"))
            result = {"operation": operation, "accepted": False, "ok": False, "executor": "agent",
                      "run_id": status.get("run_id", ""), "state": status["state"],
                      "instruction": status.get("instruction", ""), "task_status": status,
                      "execution_confirmed": False, "motor_confirmed": False}
            if expected_run_id is not None and expected_run_id != status.get("run_id"):
                return {**result, "reason": "not_current"}
            if operation is None:
                return {**result, "reason": "unsupported_control"}
            if operation == "query":
                return {**result, "accepted": True, "ok": True}
            if not status.get("run_id"):
                return {**result, "reason": "no_current_task"}
            if operation == "keep" and status["state"] != "running":
                return {**result, "reason": "task_not_running"}
            if operation in {"pause", "resume"}:
                run = self._active_run
                if run is None or run.state != "running":
                    return {**result, "reason": "task_not_running"}
                if run.domain_task_id:
                    receipt = self._control_domain_task(run, operation, f"agent_{operation}")
                    if not isinstance(receipt, dict):
                        return {**result, "reason": "navigation_control_unavailable"}
                    accepted = receipt.get("accepted") is True or receipt.get("ok") is True
                    return {
                        **result,
                        **receipt,
                        "accepted": accepted,
                        "ok": accepted,
                        "task_status": _json.loads(self.get_agent_status()),
                    }
                if not run.motion_submitted or run.planner is None:
                    return {**result, "reason": "navigation_not_submitted"}
                control = getattr(run.planner, f"{operation}_owned_instruction", None)
                if not callable(control):
                    return {**result, "reason": "navigation_control_unavailable"}
                receipt = control(run.run_id, f"agent_{operation}")
                if not isinstance(receipt, dict):
                    return {**result, "reason": "navigation_control_invalid"}
                accepted = receipt.get("accepted") is True
                return {
                    **result,
                    **receipt,
                    "accepted": accepted,
                    "ok": accepted,
                    "task_status": _json.loads(self.get_agent_status()),
                }
            if operation == "cancel":
                cancelled = _json.loads(self.cancel_agent_task(status["run_id"]))
                result.update(cancelled)
                status = _json.loads(self.get_agent_status())
                status["found"] = bool(status.get("run_id"))
                result.update(state=status["state"], task_status=status)
                accepted = cancelled.get("cancel_requested") is True
                return {**result, "accepted": accepted, "ok": accepted}
            return {**result, "accepted": True, "ok": True}

    @skill
    def cancel_agent_task(self, run_id: str) -> str:
        """Cancel only the specified Agent task; the result does not prove physical stopping."""
        with self._run_lock:
            if self._active_run is None or self._active_run.run_id != run_id:
                return _json.dumps({"cancel_requested": False, "reason": "not_current"})
            if self._active_run.state == "done":
                return _json.dumps({"cancel_requested": False, "reason": "task_not_running"})
            if self._active_run.cancelled and (
                self._active_run.follow_ref is not None or self._active_run.domain_task_id
            ):
                self._cancel_run_motion(self._active_run, "agent_user_cancel")
            else:
                self._cancel_active_run("agent_user_cancel")
            self.planner_status.publish("AGENT_CANCELLED")
            run = self._active_run
            navigation = self._motion_status(run)
            domain_status = self._domain_task_status(run)
            native_goal = None
            if isinstance(navigation, dict):
                request_id = str(navigation.get("request_id") or "")
                native_goal = self._navigation_goal_status_by_request.get(request_id)
                task_id = str(navigation.get("task_id") or "")
                if task_id:
                    matches = [item for item in self._navigation_goal_status_by_request.values()
                               if str(item.get("task_id") or "") == task_id]
                    if matches:
                        native_goal = max(matches, key=lambda item: int(item.get("sequence") or 0))
            stop_confirmed = (
                not run.motion_submitted
                or run.domain_completion_reported
                or (navigation is not None and navigation.get("stop_confirmed") is True)
            )
            return _json.dumps({
                "cancel_requested": True,
                "stop_confirmed": stop_confirmed,
                "navigation": navigation,
                "native_navigation_status": native_goal,
                "native_task_status": domain_status,
                "navigation_state": self._last_nav_state or "IDLE",
                "clause_ledger": run.clause_ledger.to_dict() if run.clause_ledger is not None else None,
            })

    @skill
    def get_agent_status(self) -> str:
        """Report loop state separately from verified motion and its native task."""
        with self._run_lock:
            run = self._active_run
            if run is None:
                return _json.dumps({"state": "idle"})
            navigation = self._motion_status(run)
            domain_status = self._domain_task_status(run)
            if run.follow_ref is not None and run.state == "running" and navigation["terminal"]:
                run.motion_success = navigation["success"]
                run.state = ("done" if run.motion_success else
                             "cancelled" if navigation.get("result") == "cancelled" else "failed")
                run.cancelled = run.state == "cancelled"
                run.failure_reason = str(navigation.get("reason") or "")
            native_goal = None
            if isinstance(navigation, dict):
                request_id = str(navigation.get("request_id") or "")
                native_goal = self._navigation_goal_status_by_request.get(request_id)
                task_id = str(navigation.get("task_id") or "")
                if task_id:
                    matches = [item for item in self._navigation_goal_status_by_request.values()
                               if str(item.get("task_id") or "") == task_id]
                    if matches:
                        native_goal = max(matches, key=lambda item: int(item.get("sequence") or 0))
            stop_confirmed = (
                run.state in {"cancelled", "failed"}
                and (
                    not run.motion_submitted
                    or run.domain_completion_reported
                    or (navigation is not None and navigation.get("stop_confirmed") is True)
                )
            )
            return _json.dumps({
                "run_id": run.run_id, "instruction": run.instruction,
                "state": run.state, "motion_attempted": run.motion_attempted,
                "motion_success": run.motion_success,
                "completed_targets": run.completed_targets,
                "follow_submitted": run.follow_submitted,
                "persistent_task": run.persistent_task,
                "domain_task_id": run.domain_task_id,
                "domain_task_type": run.domain_task_type,
                "requires_execution_evidence": run.requires_execution_evidence,
                "failure_reason": run.failure_reason,
                "summary": run.summary,
                "stop_confirmed": stop_confirmed,
                "navigation": navigation,
                "native_navigation_status": native_goal,
                "native_task_status": domain_status,
                "navigation_state": self._last_nav_state or "IDLE",
                "clause_ledger": run.clause_ledger.to_dict() if run.clause_ledger is not None else None,
            })

    def _agent_context(self, *, search_hint: str = "") -> dict:
        """Build context dict for the agent loop."""
        visible = ""
        scene_graph = self._fresh_scene()
        if scene_graph is not None:
            labels = [obj["label"] for obj in scene_graph["objects"] if obj["label"]]
            visible = ", ".join(labels[:20])
        memory_context = "none"
        if self._backends is not None and self._backends.vector_memory is not None:
            try:
                stats = self._backends.vector_memory.get_memory_stats()
                if isinstance(stats, str):
                    stats = _json.loads(stats)
                memory_context = f"vector_memory_entries={stats.get('entries', 0)}"
            except Exception:
                memory_context = "vector_memory_available"
        world_info = self._world_tools.world_state_block(self._active_run)
        world_note = self._world_tools.world_summary()
        if world_note:
            memory_context = world_note if memory_context == "none" else f"{memory_context} | {world_note}"
        with self._run_lock:
            run = self._active_run
            clause_note = run.clause_ledger.summary_line() if (run is not None and run.clause_ledger is not None) else ""
        if clause_note:
            memory_context = clause_note if memory_context == "none" else f"{memory_context} | {clause_note}"
        if search_hint:
            memory_context += " | Prior search evidence (historical only) " + search_hint
        camera_image = None
        image, pose = self._observation_image, self._current_robot_pose
        valid_pose = self._valid_map_pose(pose)
        if (image is not None and scene_graph is not None and valid_pose
                and image.ts == self._current_scene_graph.ts == pose.ts):
            try:
                camera_image = image.to_bgr().data.copy()
            except (ValueError, TypeError):
                pass
        yaw = self._pose_yaw(pose) if valid_pose else 0.0
        taboos = self._metacognition.active_taboo_zones()
        taboo_summary = "; ".join(f"{t.kind}@({t.center_xy[0]:.1f},{t.center_xy[1]:.1f})" for t in taboos[:3])
        k_arr = self._camera_intrinsics if self._camera_intrinsics is not None else getattr(self, "_K", None)
        cam_t = self._observation_map_from_camera if self._observation_map_from_camera is not None else getattr(self, "_map_from_camera", None)
        return {
            "robot_x": float(self._robot_pos[0]),
            "robot_y": float(self._robot_pos[1]),
            "robot_z": float(self._robot_pos[2]) if len(self._robot_pos) >= 3 else 0.0,
            "robot_yaw": yaw,
            "visible_objects": visible or "none",
            "nav_status": self._last_nav_state or "IDLE",
            "memory_context": memory_context,
            "map_revision": int(world_info.get("map_revision", 0)),
            "world_state_block": str(world_info.get("block", "")),
            "clause_summary": clause_note,
            "taboo_summary": taboo_summary,
            "camera_image": camera_image,
            "camera_available": camera_image is not None,
            "depth_image": self._observation_depth,
            "camera_intrinsics": k_arr,
            "cam_to_world": cam_t,
            "ts": self._observation_ts if self._observation_ts is not None else (
                float(pose.ts) if (valid_pose and pose is not None and pose.ts) else time.monotonic()
            ),
            "critic_alerts": list(self._latest_critic_alerts),
            "scene_graph": scene_graph,
        }

    # ------------------------------------------------------------------
    # Agent tool handlers
    # ------------------------------------------------------------------

    async def _tool_navigate_to(self, x: float, y: float, yaw: float = 0.0, z: float | None = None,
                                *, run: AgentRun | None = None, waypoint: bool = False) -> str:
        """Navigate to map coordinates in the global frame."""
        run = run or self._active_run
        if run is None or not self._run_is_current(run):
            raise asyncio.CancelledError
        run.motion_attempted, run.motion_success = True, False
        if z is None:
            if not self._valid_map_pose(self._current_robot_pose):
                return "Navigation unavailable: a fresh map pose is required when z is omitted"
            z = self._current_robot_pose.z
        if not all(math.isfinite(v) for v in (x, y, z, yaw)):
            return "Navigation unavailable: coordinates must be finite"
        q_w = np.cos(yaw / 2.0)
        q_z = np.sin(yaw / 2.0)
        pose = PoseStamped(
            pose=Pose(
                position=Vector3(x=x, y=y, z=z),
                orientation=Quaternion(0.0, 0.0, float(q_z), float(q_w)),
            ),
            frame_id=AGENT_PLANNER_MAP_FRAME_ID,
        )
        result = await self._submit_motion(run, pose=pose)
        if run.motion_success and run.clause_ledger and not waypoint:
            run.clause_ledger.record_arrival(visual=False, robot_pose=self._robot_pos)
        return result

    @staticmethod
    def _enrich_target_modifiers(label: str, instruction: str) -> str:
        clean_lbl = " ".join(str(label or "").split()).strip()
        if not clean_lbl or not instruction:
            return clean_lbl
        lbl_tokens = clean_lbl.lower().split()
        stop_lead = {
            "first", "then", "next", "after", "finally", "please", "and",
            "find", "locate", "reach", "visit", "check", "inspect",
            "go", "navigate", "head", "walk", "move", "return", "look",
            "to", "for", "at", "toward", "towards", "near", "the", "a", "an",
        }
        stop_tail = {"report", "each", "room", "location", "status"}
        chunks = re.split(r"[,;.]|\bthen\b|\band\b|\bafter\b", str(instruction), flags=re.IGNORECASE)
        matches: list[str] = []
        for chunk in chunks:
            words = [w.strip(" \t\r\n\"'") for w in chunk.split() if w.strip(" \t\r\n\"'")]
            while words and words[0].lower() in stop_lead:
                words.pop(0)
            while words and words[-1].lower() in stop_tail:
                words.pop()
            if not words:
                continue
            low_words = [w.lower() for w in words]
            if all(tok in low_words for tok in lbl_tokens) and len(words) > len(lbl_tokens) and len(words) <= 6:
                matches.append(" ".join(words))
        if len(matches) == 1:
            return matches[0]
        return clean_lbl

    async def _tool_navigate_to_object(
        self, label: str, *, run: AgentRun | None = None, snapshot_id: str = "",
        reference: dict[str, str] | None = None,
    ) -> str:
        """Use the same observation preview and visual verification as other semantic requests."""
        run = run or self._active_run
        if run is None or not self._run_is_current(run):
            raise asyncio.CancelledError
        enriched = label if reference is not None or run.object_query_instruction else self._enrich_target_modifiers(
            label, run.instruction,
        )
        entry = run.clause_ledger.active_clause() if run.clause_ledger else None
        if entry and entry.target:
            requested = parse_object_query(f"find {enriched}")
            expected = parse_object_query(f"find {entry.target}")
            if not requested or not expected or requested.label not in expected.label:
                return _json.dumps({
                    "success": False, "reason": "target_out_of_order",
                    "next_target": entry.target, "clause_id": entry.clause_id,
                }, ensure_ascii=False)
            enriched = entry.target
        run.motion_attempted, run.motion_success = True, False
        run.object_confirmed = False
        instruction = run.object_query_instruction if reference is None else ""
        instruction = instruction or f"find {enriched}"
        return await self._submit_motion(
            run, instruction=instruction, expect_target=True, snapshot_id=snapshot_id, reference=reference,
        )

    async def _submit_motion(self, run: AgentRun, *, pose: PoseStamped | None = None,
                             instruction: str = "", expect_target: bool = False, snapshot_id: str = "",
                             reference: dict[str, str] | None = None) -> str:
        with self._run_lock:
            if not self._run_is_current(run) or self._motion_was_superseded(run):
                raise asyncio.CancelledError
            if run.follow_ref is not None or run.persistent_task:
                return _json.dumps({"accepted": False, "reason": "task_active"})
            planner = self._backends.get("SemanticPlannerModule") if self._backends else None
            if planner is None:
                return "Semantic navigation unavailable: SemanticPlannerModule is not loaded"
            if run.planner is not None and run.planner is not planner:
                raise asyncio.CancelledError
            run.planner = planner
            result = (planner.submit_owned_pose(pose, run.instruction, run.run_id,
                                                expected_revision=run.planner_revision) if pose is not None
                      else planner.submit_owned_instruction(
                          instruction, run.run_id, expected_revision=run.planner_revision,
                          **({"snapshot_id": snapshot_id} if snapshot_id else {}),
                          **({"reference": reference} if reference is not None else {}),
                      ))
            run.motion_submitted = result.get("owned") is True
            if run.motion_submitted and run.domain_completion_reported:
                # Cancellation now belongs to the semantic task, not the finished native leg.
                run.domain_task_id = run.domain_task_type = ""
                run.domain_completion_reported = False
                run.state, run.summary, run.failure_reason = "running", "", ""
        while True:
            if not self._run_is_current(run):
                raise asyncio.CancelledError
            if result.get("state") == "SUPERSEDED":
                raise asyncio.CancelledError
            if result.get("terminal") is True:
                if run.follow_submitted and str(result.get("state") or "").lower() == "cancelled":
                    raise asyncio.CancelledError
                if expect_target and result.get("success") is True:
                    target = result.get("confirmed_target")
                    if target is None:
                        result = {**result, "success": False, "state": "TARGET_UNCONFIRMED",
                                  "reason": "arrival_without_visual_confirmation"}
                    else:
                        run.completed_targets.append(target)
                        run.object_confirmed = True
                        if run.clause_ledger:
                            run.clause_ledger.record_arrival(visual=True, robot_pose=target.get("robot_position"))
                run.motion_success = result.get("success") is True
                return _json.dumps(result)
            await asyncio.sleep(0.05)
            result = planner.owned_instruction_status(run.run_id)

    async def _tool_navigate_to_deg(self, x: float, y: float, yaw_deg: float = 0.0,
                                   z: float | None = None, *, run: AgentRun, waypoint: bool = False) -> str:
        return await self._tool_navigate_to(x, y, math.radians(yaw_deg), z, run=run, waypoint=waypoint)

    def _emit_narration(self, cue: NarrationCue) -> None:
        run = self._active_run
        run_id = run.run_id if run is not None else ""
        conv_id = run.conversation_id if run is not None else ""
        trip_id = self._guide.state.trip_id if self._guide.state is not None else ""
        self._chat("assistant", cue.text, phase="guide_narration", run_id=run_id)
        self._publish_conversation_event(
            "agent_narration",
            conv_id,
            run_id=run_id,
            trip_id=trip_id,
            text=cue.text,
            cue=cue.to_dict(),
        )

    def _guide_control(self, operation: str, task_id: str, reason: str) -> dict[str, Any] | None:
        wp_client = self._guide._waypoints_client
        gstate = self._guide.state
        if gstate is not None and gstate.waypoint_mission_active and wp_client is not None:
            method_map = {
                "pause": "pause_waypoints",
                "resume": "resume_waypoints",
                "cancel": "cancel_waypoints",
                "skip": "skip_waypoint",
            }
            fn = getattr(wp_client, method_map.get(operation, ""), None)
            if callable(fn):
                res = fn(reason=reason)
                if isinstance(res, dict):
                    return res
                return {"accepted": bool(getattr(res, "accepted", False)), "task_id": gstate.task_id}
        run = self._active_run
        if run is not None and run.domain_task_id == task_id:
            return self._control_domain_task(run, operation, reason)
        if self._backends is None:
            return None
        request_id = f"guide-{operation}-{uuid.uuid4().hex}"
        goals = self._backends.get("nav.goals")
        fn = getattr(goals, f"submit_{operation}", None) if goals is not None else None
        if callable(fn):
            res = fn(reason, task_id=task_id, request_id=request_id)
            return res if isinstance(res, dict) else {"accepted": bool(res), "task_id": task_id}
        planner = self._backends.get("SemanticPlannerModule")
        if run is not None and planner is not None:
            ctrl = getattr(planner, f"{operation}_owned_instruction", None)
            if callable(ctrl):
                res = ctrl(run.run_id, reason)
                return res if isinstance(res, dict) else {"accepted": bool(res), "task_id": task_id}
        return None

    def _guide_speed(self, task_id: str, max_speed_mps: float, reason: str) -> dict[str, Any] | None:
        if self._backends is None:
            return None
        request_id = f"guide-speed-{uuid.uuid4().hex}"
        goals = self._backends.get("nav.goals")
        fn = getattr(goals, "submit_speed_limit", None) if goals is not None else None
        if callable(fn):
            res = fn(float(max_speed_mps), task_id=task_id, reason=reason, request_id=request_id)
            return res if isinstance(res, dict) else {"accepted": bool(res), "task_id": task_id}
        commands = self._backends.get("nav.commands")
        cmd_fn = getattr(commands, "set_speed_limit", None) if commands is not None else None
        if callable(cmd_fn):
            res = cmd_fn(task_id, float(max_speed_mps), reason=reason, request_id=request_id)
            if isinstance(res, dict):
                return res
            return {"accepted": getattr(res, "accepted", False) is True, "task_id": task_id}
        return None

    def answer_guide_question(self, question: str) -> dict[str, Any]:
        """Answer a mid-tour question read-only without cancelling the active task."""
        memory = self._world_tools.get_memory() if self._backends is not None else None
        scene = self._fresh_scene()
        visible = [str(o.get("label") or "") for o in (scene or {}).get("objects", ()) if o.get("label")]
        return self._guide.handle_reactive_qa(question, memory=memory, visible_labels=visible)

    async def _tool_guide_to(
        self,
        destination: str = "",
        mode: str = "escort",
        narration: bool = True,
        snapshot_id: str = "",
        site: str = "",
        destinations: list[str] | None = None,
        loop_mode: str = "once",
        failure_policy: str = "skip",
        optimize_order: bool = False,
        body_z_offset: float = 0.0,
        *,
        run: AgentRun | None = None,
    ) -> str:
        """Guide the operator to a remembered place, tour, or object via owned native navigation."""
        run = run or self._active_run
        if run is None or not self._run_is_current(run):
            raise asyncio.CancelledError
        pose = self._current_robot_pose
        if pose is not None and self._valid_map_pose(pose):
            q = pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            robot_pose = (float(pose.x), float(pose.y), float(pose.z), yaw)
        else:
            robot_pose = (float(self._robot_pos[0]), float(self._robot_pos[1]), float(self._robot_pos[2]), 0.0)
        memory = self._world_tools.get_memory() if self._backends is not None else None
        clean_stops = [s for s in (destinations or ()) if (isinstance(s, dict) and s) or str(s or "").strip()]
        if len(clean_stops) >= 2:
            state = self._guide.start_tour(
                clean_stops,
                memory,
                robot_pose,
                mode=mode,
                narration=narration,
                loop_mode=loop_mode,
                failure_policy=failure_policy,
                optimize_order=optimize_order,
                task_id=run.domain_task_id,
                ts=float(pose.ts if pose is not None else time.time()),
            )
        else:
            eff_dest = destination or (str(clean_stops[0]) if clean_stops else "")
            state = self._guide.start_guide(
                eff_dest,
                memory,
                robot_pose,
                mode=mode,
                narration=narration,
                task_id=run.domain_task_id,
                snapshot_id=snapshot_id,
                site=site,
                ts=float(pose.ts if pose is not None else time.time()),
            )
        anchor = state.anchor
        if anchor.needs_clarification and anchor.clarification and len(clean_stops) < 2:
            state.stage = "awaiting_clarification"
            return _json.dumps(
                {
                    "guide": state.to_dict(),
                    "needs_clarification": True,
                    "clarification": anchor.clarification,
                },
                ensure_ascii=False,
            )
        raw_result: str
        use_waypoints = (
            self._guide._waypoints_client is not None
            and bool(state.waypoints)
            and (bool(clean_stops) or anchor.kind in {"place", "support_surface"})
        )
        if use_waypoints:
            receipt = self._guide.dispatch_waypoints(body_z_offset=body_z_offset)
            run.motion_attempted = True
            run.motion_submitted = bool(receipt.get("accepted"))
            if state.task_id:
                run.domain_task_id = state.task_id
                run.domain_task_type = "navigation"
            if not run.motion_submitted:
                run.motion_success = False
                raw_result = _json.dumps({"success": False, **receipt}, ensure_ascii=False)
            else:
                terminal_state = "RUNNING"
                last_sync: dict[str, Any] = {}
                while True:
                    if not self._run_is_current(run):
                        self._guide.cancel_guide("agent_cancelled")
                        raise asyncio.CancelledError
                    last_sync = self._guide.sync_waypoint_status(robot_pose=robot_pose)
                    terminal_state = str(last_sync.get("state") or "RUNNING").upper()
                    if terminal_state in {"SUCCEEDED", "FAILED", "CANCELLED"}:
                        break
                    await asyncio.sleep(0.1)
                run.motion_success = terminal_state == "SUCCEEDED"
                raw_result = _json.dumps(
                    {"success": run.motion_success, "state": terminal_state, **last_sync},
                    ensure_ascii=False,
                )
        elif anchor.kind in {"place", "support_surface"} and anchor.target_xyz is not None:
            for wp in state.waypoints[:-1]:
                await self._tool_navigate_to(wp.x, wp.y, wp.yaw, wp.z, run=run, waypoint=True)
                if not run.motion_success:
                    break
            final_wp = state.waypoints[-1] if state.waypoints else None
            if final_wp is not None and (len(state.waypoints) == 1 or run.motion_success):
                raw_result = await self._tool_navigate_to(
                    final_wp.x, final_wp.y, final_wp.yaw, final_wp.z, run=run,
                )
            else:
                raw_result = _json.dumps({"success": False, "reason": "waypoint_failed"})
            if run.motion_success:
                self._guide.mark_arrived(
                    (final_wp.x, final_wp.y, final_wp.z, final_wp.yaw) if final_wp else robot_pose,
                    confirmed=(anchor.kind == "place"),
                    snapshot_id=anchor.snapshot_id,
                )
        else:
            ref = {"snapshot_id": anchor.snapshot_id, "site": anchor.site} if (anchor.snapshot_id and anchor.site) else None
            raw_result = await self._tool_navigate_to_object(
                anchor.label or destination,
                run=run,
                snapshot_id=anchor.snapshot_id,
                reference=ref,
            )
            if run.motion_success and run.object_confirmed:
                self._guide.mark_arrived(robot_pose, confirmed=True, snapshot_id=anchor.snapshot_id)
        try:
            execution = _json.loads(raw_result) if isinstance(raw_result, str) else raw_result
        except (TypeError, ValueError):
            execution = {"raw": raw_result}
        return _json.dumps({"guide": state.to_dict(), "execution": execution}, ensure_ascii=False)

    async def _tool_find_object(
        self, target: str, *, run: AgentRun, snapshot_id: str = "", reference: dict[str, str] | None = None,
    ) -> str:
        return await self._tool_navigate_to_object(target, run=run, snapshot_id=snapshot_id, reference=reference)

    def _start_owned_follow(
        self,
        run: AgentRun,
        description: str,
        *,
        require_confirmation: bool,
    ) -> tuple[dict, Any | None]:
        """Admit a VisualServo follow task and bind its ownership to ``run``."""
        with self._run_lock:
            if not self._run_is_current(run) or self._motion_was_superseded(run):
                raise asyncio.CancelledError
            if (run.motion_submitted and not run.motion_success) or run.follow_ref is not None:
                return {"accepted": False, "reason": "task_active"}, None
            servo = self._backends.get("VisualServoModule") if self._backends else None
            if servo is None:
                return {"accepted": False, "reason": "visual_servo_unavailable"}, None
            run.motion_attempted = True
            run.motion_success = False
            result = servo.start_follow(
                description=description,
                request_id=run.run_id,
                client_id="agent",
                require_confirmation=require_confirmation,
            )
            if result.get("accepted") is not True:
                return result, None
            run.planner = servo
            run.follow_ref = {key: result[key] for key in ("follow_task_id", "product_session_id")}
            run.motion_submitted = run.follow_submitted = True
            run.persistent_task = not result["terminal"]
            return result, servo

    async def _tool_follow_person(self, description: str, *, run: AgentRun) -> str:
        if self._backends is None or self._backends.get("VisualServoModule") is None:
            run.motion_attempted, run.motion_success = True, False
            run.follow_submitted = True
            return await self._submit_motion(run, instruction=f"follow {description}")
        result, servo = self._start_owned_follow(run, description, require_confirmation=False)
        if servo is None:
            return _json.dumps(result, ensure_ascii=False)
        status = self._motion_status(run) or result
        while True:
            if not self._run_is_current(run):
                raise asyncio.CancelledError
            if status.get("terminal") is True:
                run.motion_success = status.get("success") is True
                run.persistent_task = False
                if str(status.get("state") or "").lower() == "cancelled":
                    raise asyncio.CancelledError
                return _json.dumps(status, ensure_ascii=False)
            await asyncio.sleep(0.05)
            status = self._motion_status(run) or {"terminal": True, "state": "cancelled"}

    async def _tool_start_follow_person(self, description: str, *, run: AgentRun) -> str:
        """Start a persistent follow task for conversation turns.

        The conversation turn must finish so a later control turn can stop the
        follow task. The native visual task remains owned by this Agent run.
        """
        result, servo = self._start_owned_follow(run, description, require_confirmation=True)
        if servo is None:
            return _json.dumps(result, ensure_ascii=False)
        return _json.dumps({
            **result,
            "phase": self._motion_status(run).get("phase", ""),
            "managed_by": "agent",
            "run_id": run.run_id,
        }, ensure_ascii=False)

    def _tool_stop_servo(self, *, run: AgentRun) -> str:
        with self._run_lock:
            if not self._run_is_current(run):
                raise asyncio.CancelledError
            requested = self._cancel_run_motion(run, "agent_stop_servo")
            return _json.dumps({"cancel_requested": requested, "stop_confirmed": False})

    def _tool_detect_object(self, label: str) -> str:
        """Check whether an object label is visible in the current scene graph."""
        scene = self._fresh_scene()
        if scene is None:
            return "No fresh scene graph"
        matches = [obj for obj in scene["objects"] if obj["label"] and label.lower() in obj["label"].lower()]
        if matches:
            positions = [f"({obj['position']['x']:.1f},{obj['position']['y']:.1f})" for obj in matches]
            return f"Found {len(matches)}: {', '.join(positions)}"
        return f"'{label}' not visible"

    def review_memory(
        self, snapshot_id: str, site: str, relative: str = "", after: str = "",
        since: float | None = None, as_of: float | None = None, detail: bool = False,
        similar: bool = False, exclude_sites: list[str] | None = None, all_frames: bool = False,
        relations: bool = False, support_surfaces: bool = False,
    ) -> dict[str, Any]:
        """Revisit a selected region in the current map's archive without starting an Agent run."""
        history = self._tool_query_memory(
            "", snapshot_id="" if similar else snapshot_id, similar_to=snapshot_id if similar else "",
            site=site, relative=relative, after=after, since=since, as_of=as_of,
            detail=detail, exclude_sites=exclude_sites, all_frames=all_frames, relations=relations,
            support_surfaces=support_surfaces,
        )
        error = history.get("error")
        if error in ("snapshot_unavailable", "site_unavailable"):
            raise ValueError("memory_reference_not_found")
        if error:
            raise ValueError(error)
        return history

    @skill(output_schema={"type": "object"}, read_only=True)
    def plan_search(
        self, target: str, snapshot_id: str = "", site: str = "", run_id: str = "",
        other_snapshot_id: str = "", other_site: str = "",
    ) -> dict:
        """Plan a search from recorded visits and past attempts without moving or confirming a target.
        Pass snapshot_id and site to inspect a detection, plus other_snapshot_id and other_site to
        compare a second one. run_id filters earlier task receipts.
        """
        memory = self._world_tools.get_memory()
        selections = []
        if snapshot_id or site or other_snapshot_id or other_site:
            selections.append((snapshot_id, site))
            if other_snapshot_id or other_site:
                selections.append((other_snapshot_id, other_site))
            if not all(photo and subject for photo, subject in selections):
                return {"error": "include_snapshot_id_and_site"}
            if len(set(selections)) != len(selections):
                return {"error": "choose_two_sightings"}
        refs = memory.sighting_refs(selections)
        if "error" in refs:
            return refs
        feedback = []
        companions: list[dict[str, Any]] = []
        if selections:
            store = self._conversation_store()
            records = store.read_robot_memory(layer="episodic", domain="robot", owner_id=robot_owner(), visual_refs=refs)
            first = refs["views"][0]
            for note in records["memories"]:
                cited = note["visual_refs"]
                if "identity_relation" not in cited:
                    continue
                other = next(v for v in cited["views"] if (v["snapshot_id"], v["site"]) !=
                             (first["snapshot_id"], first["site"]))
                feedback.append({
                    "id": note["id"], "relation": cited["identity_relation"], "source": "operator",
                    "updated_at": note["updated_at"],
                    "other": {key: other[key] for key in ("snapshot_id", "site", "ts", "session_id", "sequence")},
                })
            if len(selections) == 1:
                # Keep a direct link to the selected photo for each extra view.
                known = {
                    (r["other"]["snapshot_id"], r["other"]["site"]): r["other"]
                    for r in feedback if r["relation"] == "same"
                }
                companions = sorted(known.values(), key=lambda v: (v["ts"], v["sequence"]), reverse=True)[:2]
                if len(companions) == 2:
                    pair = store.read_robot_memory(
                        layer="episodic", domain="robot", owner_id=robot_owner(),
                        visual_refs={**refs, "views": companions},
                    )
                    for note in pair["memories"]:
                        if note["visual_refs"].get("identity_relation") == "different":
                            feedback.append({
                                "id": note["id"], "relation": "different", "source": "operator",
                                "updated_at": note["updated_at"], "between": companions,
                            })
        return search_plan(
            memory, target, run_id=run_id, sightings=refs["views"], feedback=feedback, companions=companions,
            occupancy=self._world_tools._get_occupancy_overlay(), robot_pose=self._robot_pos,
        )

    def _tool_query_memory(
        self, text: str, snapshot_id: str = "", after: str = "", as_of: float | None = None,
        similar_to: str = "", timeline: bool = False, since: float | None = None, site: str = "",
        relative: str = "", detail: bool = False, exclude_sites: list[str] | None = None, all_frames: bool = False,
        relations: bool = False, support_surfaces: bool = False,
    ) -> dict:
        """Read historical views and keep fuzzy location hints separate from sightings."""
        memory = self._world_tools.get_memory()
        history = memory.recall(
            text, snapshot_id=snapshot_id, after=after, as_of=as_of, similar_to=similar_to,
            timeline=timeline, since=since, site=site, relative=relative, detail=detail, exclude_sites=exclude_sites or (),
            all_frames=all_frames, relations=relations, support_surfaces=support_surfaces,
        )
        if (timeline or all_frames or site or relative or detail or exclude_sites or relations or support_surfaces or since is not None
                or snapshot_id or after or similar_to or as_of is not None
                or self._backends is None or self._backends.vector_memory is None):
            return history
        raw = self._backends.vector_memory.query_location(text)
        result = _json.loads(raw) if isinstance(raw, str) else raw
        if not result.get("found"):
            return history
        best = result["best"]
        coordinates_are_safe = (
            result.get("navigable") is True
            and result.get("semantic_encoder_ready") is True
            and result.get("degraded") is False
        )
        hint = {"labels": best.get("labels", ""), "score": best.get("score", 0),
                "query_only": not coordinates_are_safe}
        if coordinates_are_safe:
            hint["observed_from"] = [best["x"], best["y"], best.get("z", 0.0)]
            view = memory.match_snapshot(best)
            if view is not None:
                hint["snapshot_id"] = view.snapshot_id
                if not memory.can_revisit(view, text):
                    hint["query_only"] = True
                    hint["reason"] = "site_changed"
        history["vector_hint"] = hint
        return history

    def _tool_say(self, text: str, *, run: AgentRun | None = None) -> str:
        """Emit a short message for the operator."""
        if run is not None and not self._run_is_current(run):
            raise asyncio.CancelledError
        owner = run or self._active_run
        logger.info("Agent says: %s", text)
        self._chat("assistant", text, phase="agent_say", run_id=owner.run_id if owner is not None else "")
        return f"Said: {text}"

    # ------------------------------------------------------------------
    # Health
    # ------------------------------------------------------------------

    def health(self) -> dict[str, Any]:
        info = super().port_summary()
        info["agent_planner"] = {
            "llm_backend": self._llm_backend,
            "llm_ready": self._llm_client is not None,
            "llm_init_attempted": self._llm_init_attempted,
            "agent_runs": self._agent_count,
            "tools": len(self._agent_tool_list),
            "backends": self._backends.summary() if self._backends else {},
            "scout_enabled": self._scout_enabled,
            "scout": self._scout.stats(),
            "metacognition": self._metacognition.stats(),
        }
        return info
