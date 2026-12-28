"""Closed-loop HarnessNav-0 + 3DWorld-Nav benchmark runner (single & multi-step tasks)."""

from __future__ import annotations

import argparse
import json
import logging
import math
import random
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np

from decision.llm.client import LLMClientBase, LLMConfig
from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.llm import LLMModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.visual_policy import FastVisionClient
from nav.services.goals import GoalService
from runtime.host import HostBuilder
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.nav import NavigationGoalState, NavigationGoalStatus, NavigationState
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import Image, ImageFormat
from sim.evaluation.ai2thor.bridge import (
    AI2ThorNavCommands,
    MotionStepper,
    MultiGoalEvaluator,
    OnlineDepthMap,
    ai2thor_intrinsics,
    ai2thor_map_from_camera,
    map_to_unity,
    match_object_type,
    unity_to_map,
    unity_yaw_to_map,
)
from sim.evaluation.ai2thor.runner import (
    _DEFAULT_CATEGORIES,
    _build_controller,
    _iter_house_objects,
    _make_storyboard,
    _MockVisionClient,
    _pretty_target_name,
    _render_step_panel,
    _wait_planner_settle,
)

logger = logging.getLogger("sim.evaluation.ai2thor.compound_runner")


class _MockAgentLLMClient(LLMClientBase):
    """Deterministic multi-step mock tool caller exercising world tools + find_object."""

    supports_vision = True

    def __init__(self, targets: list[str]) -> None:
        super().__init__(LLMConfig(backend="mock", model="mock-agent"))
        self._targets = list(targets)
        self._stage = 0

    def is_available(self) -> bool:
        return True

    async def chat(self, messages: list[dict[str, Any]], temperature: float | None = None, **kwargs: Any) -> str:
        del messages, temperature, kwargs
        return "Mock crop inspection confirms the foreground object matches the request."

    async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict:
        del messages, tools
        stage = self._stage
        self._stage += 1
        if stage == 0:
            return {"tool_calls": [{"id": "c_q", "type": "function", "function": {"name": "query_world_map", "arguments": "{}"}}]}
        if stage <= len(self._targets):
            tgt = self._targets[stage - 1]
            return {"tool_calls": [{"id": f"c_find_{stage}", "type": "function", "function": {"name": "find_object", "arguments": json.dumps({"target": tgt})}}]}
        if stage == len(self._targets) + 1:
            return {"tool_calls": [{"id": "c_map", "type": "function", "function": {"name": "render_topdown_map", "arguments": "{}"}}]}
        if stage == len(self._targets) + 2:
            return {"tool_calls": [{"id": "c_zoom", "type": "function", "function": {"name": "inspect_view", "arguments": json.dumps({"source": "live"})}}]}
        summary = f"Found and verified: {', '.join(self._targets)}."
        return {"tool_calls": [{"id": "c_done", "type": "function", "function": {"name": "done", "arguments": json.dumps({"summary": summary, "success": True})}}]}


def _select_agent_episodes(
    houses: Any,
    categories: list[str],
    num_episodes: int,
    seed: int,
    house_indices: list[int] | None,
    task_type: str,
) -> list[tuple[int, list[str], dict[str, Any]]]:
    total = len(houses)
    if house_indices:
        order = [idx for idx in house_indices if 0 <= idx < total]
    else:
        order = list(range(total))
        random.Random(seed).shuffle(order)

    need = 2 if task_type == "compound" else 1
    selected: list[tuple[int, list[str], dict[str, Any]]] = []
    offset = 0
    for idx in order:
        house = houses[idx]
        if len(house.get("rooms", [])) < 3:
            continue
        agent_pos = (house.get("metadata") or {}).get("agent", {}).get("position")
        if not isinstance(agent_pos, dict):
            continue
        objs = _iter_house_objects(house)
        chosen: list[str] = []
        chosen_positions: list[tuple[float, float]] = [(float(agent_pos["x"]), float(agent_pos["z"]))]
        for shift in range(len(categories)):
            cat = categories[(offset + shift) % len(categories)]
            if cat in chosen:
                continue
            matches = [o for o in objs if match_object_type(str(o.get("id", "")).split("|")[0], cat)]
            ok_pos = None
            for obj in matches:
                pos = obj.get("position")
                if not isinstance(pos, dict):
                    continue
                px, pz = float(pos["x"]), float(pos["z"])
                if all(math.hypot(px - ax, pz - az) >= 2.5 for ax, az in chosen_positions):
                    ok_pos = (px, pz)
                    break
            if ok_pos is not None:
                chosen.append(cat)
                chosen_positions.append(ok_pos)
                if len(chosen) >= need:
                    break
        if len(chosen) >= need:
            selected.append((idx, chosen, house))
            offset += 1
            if len(selected) >= max(num_episodes * 2, num_episodes + 2):
                break
    return selected


def _build_instruction(target_cats: list[str], task_type: str) -> str:
    pretty = [_pretty_target_name(c) for c in target_cats]
    if task_type == "single" or len(pretty) == 1:
        return f"find the {pretty[0]}"
    return (
        f"First find the {pretty[0]}, then find the {pretty[1]}, "
        "using persistent spatial memory to plan efficiently, and summarize what room each is in."
    )


def _confirmation_checkpoint(target: dict[str, Any]) -> dict[str, Any]:
    x, y, z = map_to_unity(*target["robot_position"])
    return {"pos_unity": {"x": x, "y": y, "z": z}, "verified": True}


def _run_agent_episode(
    ctrl: Any,
    scene: Any,
    target_cats: list[str],
    episode_dir: Path,
    args: argparse.Namespace,
    fov_deg: float = 79.0,
) -> dict[str, Any]:
    episode_dir.mkdir(parents=True, exist_ok=True)
    ev = ctrl.reset(scene=scene)
    if float(ev.metadata["agent"].get("cameraHorizon", 0.0)) > 15.0:
        up_ev = ctrl.step(action="LookUp")
        if up_ev.metadata.get("lastActionSuccess"):
            ev = up_ev

    rp = ctrl.step(action="GetReachablePositions").metadata.get("actionReturn") or []
    start_unity = dict(ev.metadata["agent"]["position"])
    evaluator = MultiGoalEvaluator(rp, ev.metadata.get("objects") or [], target_cats, start_unity)
    if evaluator.l_star_1_5 == float("inf"):
        return {"skipped": True, "reason": "unreachable_targets"}

    depth_map = OnlineDepthMap()
    stepper = MotionStepper(rotate_deg=30.0)
    pose_lock = threading.Lock()
    latest_pose = [0.0, 0.0, 0.87, 0.0]

    def update_pose_from_ev(cur_ev: Any) -> tuple[float, float, float, float]:
        ag = cur_ev.metadata["agent"]
        mx, my, mz = unity_to_map(ag["position"])
        myaw = unity_yaw_to_map(ag["rotation"]["y"])
        with pose_lock:
            latest_pose[:] = [mx, my, mz, myaw]
        return mx, my, mz, myaw

    def get_pose() -> tuple[float, float, float, float]:
        with pose_lock:
            return tuple(latest_pose)  # type: ignore[return-value]

    commands = AI2ThorNavCommands(depth_map=depth_map, pose_provider=get_pose)
    vlm_model = args.vlm_model.strip() or ("kimi-k3.1-pro-highspeed" if args.vlm_backend == "kimi" else "mock")
    session_id = f"agent-{episode_dir.name}"
    instruction = _build_instruction(target_cats, args.task_type)

    step_frames: list[Path] = []
    vlm_latencies: list[float] = []
    vlm_calls = 0
    status_text = "INIT"

    def on_planner_status(val: str) -> None:
        nonlocal status_text
        status_text = str(val)

    def on_visual_step(info: dict[str, Any]) -> None:
        nonlocal vlm_calls
        vlm_calls += 1
        vlm_latencies.append(float(info.get("latency_ms", 0.0)))
        step_idx = int(info["step"])
        decision = info["decision"]
        target = info["target"]
        pose = info["robot_pose"]
        goal = commands.active_goal
        goal_xy = (float(goal["x"]), float(goal["y"])) if goal else None
        panel = _render_step_panel(
            info["som_bgr"],
            depth_map,
            (float(pose.x), float(pose.y)),
            float(pose.yaw),
            stepper.latest_path,
            goal_xy,
            [
                f"Agent Task: {' -> '.join(target_cats)}",
                f"State: {status_text} | S{step_idx}",
                f"VLM: vis={decision.target_visible} conf={decision.confidence}",
                f"Cand: {decision.candidate_id or '-'} | {info['latency_ms']:.0f}ms",
                f"Reason: {decision.reason[:38]}",
                f"3D: {tuple(round(x, 2) for x in target.position) if target else '-'}",
            ],
        )
        out_img = episode_dir / f"vlm_step_{vlm_calls:02d}_s{step_idx:02d}.png"
        cv2.imwrite(str(out_img), panel)
        step_frames.append(out_img)

    fv_client = (
        FastVisionClient(args.fast_vision_url, timeout_s=5.0, local_lan=True)
        if str(args.fast_vision_url or "").strip()
        else None
    )
    system = (
        HostBuilder()
        .add(commands)
        .add(GoalService, command_module="nav.commands", product_session_id=session_id)
        .add(LLMModule, backend=args.vlm_backend, model=vlm_model, timeout_sec=60.0)
        .add(
            SemanticPlannerModule,
            map_query=SimpleNamespace(),
            product_session_id=session_id,
            approach_distance=float(args.approach_distance),
            verification_timeout_s=90.0,
            max_frontiers=25,
            llm_backend=args.vlm_backend,
            llm_model=vlm_model,
            llm_timeout_sec=60.0,
            visual_search=True,
            allow_live_mapless=True,
            visual_search_timeout_s=60.0,
            visual_search_recheck_s=12.0 if fv_client is not None else 4.0,
            visual_search_step_callback=on_visual_step,
            streaming_visual_search=False,
            fast_vision_url=str(args.fast_vision_url or ""),
            fast_vision_verify_only=True,
            fast_vision_local=True,
            verification_min_interval_s=0.05,
            max_visual_candidates=10,
            persist_scene_memory=True,
            scene_graph_max_age_s=5.0,
        )
        .add(
            AgentPlannerModule,
            llm_backend=args.vlm_backend,
            llm_model=vlm_model,
            llm_timeout_sec=60.0,
            max_steps=int(args.agent_max_steps),
            timeout=float(args.timeout_s),
            approach_distance=float(args.approach_distance),
        )
        .wire("SemanticPlannerModule", "nav_command", "nav.goals", "goal_command")
        .wire("nav.goals", "goal_status", "SemanticPlannerModule", "goal_status")
        .wire("nav.goals", "task_status", "SemanticPlannerModule", "navigation_goal_status")
        .wire("SemanticPlannerModule", "llm_request", "LLMModule", "request")
        .wire("LLMModule", "response", "SemanticPlannerModule", "llm_response")
        .build()
    )

    planner: SemanticPlannerModule = system.get_module("SemanticPlannerModule")
    agent: AgentPlannerModule = system.get_module("AgentPlannerModule")
    goals: GoalService = system.get_module("nav.goals")
    llm_mod: LLMModule = system.get_module("LLMModule")
    planner.planner_status.subscribe(on_planner_status)
    commands.set_room_prior(lambda x, y: planner.frontier_room_prior(x, y))

    nav_seq = 0
    obs_seq = 0
    scan_steps = 0
    physical_steps = 0
    collisions = 0
    path_length_m = 0.0
    intrinsics = ai2thor_intrinsics(640, 480, fov_deg)

    def publish_nav_status(task_id: str, request_id: str, state: int, reason: str = "") -> None:
        nonlocal nav_seq
        nav_seq += 1
        goals.navigation_goal_status._deliver(NavigationGoalStatus(
            task_id=task_id,
            request_id=request_id,
            state=int(state),
            boot_id="ai2thor-nav",
            sequence=nav_seq,
            frame_id="map",
            ts=time.time(),
            reason=reason,
        ))

    def active_query_label() -> str:
        cur = str(getattr(planner, "_current_instruction", "") or "").strip()
        if cur:
            return cur
        completed = len(run.completed_targets) if run is not None else 0
        idx = min(completed, len(target_cats) - 1)
        return f"find the {_pretty_target_name(target_cats[idx])}"

    last_query_label = ""

    def make_obs(cur_ev: Any, *, update_value: bool = False) -> tuple[SemanticObservation, Any]:
        nonlocal obs_seq, last_query_label
        obs_seq += 1
        rx, ry, rz, ryaw = update_pose_from_ev(cur_ev)
        ag = cur_ev.metadata["agent"]
        mat = ai2thor_map_from_camera(cur_ev.metadata["cameraPosition"], ag["rotation"]["y"], ag["cameraHorizon"])
        depth_f32 = np.asarray(cur_ev.depth_frame, dtype=np.float32)
        depth_map.integrate_depth(depth_f32, intrinsics, mat, (rx, ry), max_range=5.5)
        raw_bgr = cv2.cvtColor(cur_ev.frame, cv2.COLOR_RGB2BGR)
        fv_out = None
        if update_value and fv_client is not None:
            q_label = active_query_label()
            if q_label != last_query_label:
                if last_query_label:
                    depth_map.clear_semantic_values()
                aff = fv_client.room_prior(q_label)
                if aff:
                    planner.set_room_affinity(q_label, aff)
            last_query_label = q_label
            fv_out, values_lcr = fv_client.detect_and_value(raw_bgr, q_label)
            if values_lcr is not None:
                depth_map.update_semantic_value(values_lcr, intrinsics, mat, depth_f32, (rx, ry), max_range=5.5)
        now_ts = time.time()
        obs_msg = SemanticObservation(
            product_session_id=session_id,
            sequence=obs_seq,
            source_ts=now_ts,
            completed_ts=now_ts,
            source_generation=1,
            map_id="",
            content_epoch=0,
            status="negative",
            reason="ai2thor_live_frame",
            image=Image(raw_bgr, format=ImageFormat.BGR, ts=now_ts),
            depth=Image(depth_f32, format=ImageFormat.DEPTH_F32, ts=now_ts),
            camera_info=intrinsics,
            robot_pose=PoseStamped(Pose(Vector3(rx, ry, rz), Quaternion.from_yaw(ryaw)), frame_id="map", ts=now_ts),
            map_from_camera=mat,
            scene_graph=SceneGraph(objects=[], ts=now_ts, frame_id="map", map_id="", content_epoch=0),
        )
        return obs_msg, fv_out

    def build_and_deliver_obs(cur_ev: Any, *, update_value: bool = False) -> None:
        obs_msg, fv_out = make_obs(cur_ev, update_value=update_value)
        planner.record_view_snapshot(obs_msg, landmarks=fv_out.landmarks if fv_out is not None else ())
        planner.observation._deliver(obs_msg)
        agent.robot_pose._deliver(obs_msg.robot_pose)
        agent.scene_graph._deliver(obs_msg.scene_graph)
        agent.observation_image._deliver(obs_msg.image)
        if fv_out is not None and fv_out.target_visible:
            planner.ingest_fast_vision_hit(obs_msg, fv_out, allow_lock=True)

    t0 = time.monotonic()
    run = None
    critic_stats: dict[str, Any] = {}
    route_reviews = 0
    landmarks_recorded = 0
    snapshots_recorded = 0
    try:
        system.start()
        if args.vlm_backend == "mock":
            llm_mod._client = _MockVisionClient()
            agent._llm_client = _MockAgentLLMClient([_pretty_target_name(c) for c in target_cats])

        nav_state = NavigationState(boot_id="ai2thor-nav", sequence=1, map_id="", map_content_epoch=0, frame_id="map", ts=time.time())
        goals.navigation_state._deliver(nav_state)
        planner.navigation_state._deliver(nav_state)
        agent.navigation_state._deliver(nav_state)

        if args.scan_360:
            for _scan_idx in range(12):
                obs_s, out_s = make_obs(ev, update_value=True)
                planner.record_view_snapshot(obs_s, landmarks=out_s.landmarks if out_s is not None else ())
                ev = ctrl.step(action="RotateRight", degrees=30.0)
                scan_steps += 1

        build_and_deliver_obs(ev, update_value=False)
        agent.agent_instruction._deliver(instruction)
        run = agent._active_run

        settle_timeout_s = 30.0 if args.vlm_backend == "kimi" else 5.0
        deadline = t0 + float(args.timeout_s)
        while time.monotonic() < deadline and physical_steps < int(args.max_steps):
            if run is not None and run.future is not None and run.future.done():
                break

            with commands._lock:
                cancels = list(commands.cancelled_goals)
                commands.cancelled_goals.clear()
                active = dict(commands.active_goal) if commands.active_goal else None
            for cid, creq, creason in cancels:
                publish_nav_status(cid, creq, int(NavigationGoalState.CANCELLED), reason=creason)

            if active is not None:
                if not active["dispatched_executing"]:
                    publish_nav_status(active["task_id"], active["request_id"], int(NavigationGoalState.PATH_ACTIVE))
                    with commands._lock:
                        if commands.active_goal and commands.active_goal["request_id"] == active["request_id"]:
                            commands.active_goal["dispatched_executing"] = True
                prev_x, prev_y, _, _ = update_pose_from_ev(ev)
                ev, term_state, reason, act_name = stepper.step(ctrl, ev, depth_map, active)
                if act_name not in ("Arrive", "Stop"):
                    physical_steps += 1
                if act_name == "MoveAhead(blocked)":
                    collisions += 1
                new_x, new_y, _, _ = update_pose_from_ev(ev)
                path_length_m += math.hypot(new_x - prev_x, new_y - prev_y)
                do_val = act_name != "MoveAhead(blocked)"
                build_and_deliver_obs(ev, update_value=do_val)
                if term_state is not None:
                    still_active = False
                    with commands._lock:
                        if commands.active_goal and commands.active_goal["request_id"] == active["request_id"]:
                            commands.active_goal = None
                            still_active = True
                    if still_active:
                        publish_nav_status(active["task_id"], active["request_id"], term_state, reason=reason)
                _wait_planner_settle(planner, timeout_s=min(settle_timeout_s, max(0.0, deadline - time.monotonic())))
            else:
                time.sleep(0.04)
                build_and_deliver_obs(ev, update_value=False)
                _wait_planner_settle(planner, timeout_s=min(settle_timeout_s, max(0.0, deadline - time.monotonic())))

        subgoal_checkpoints = (
            [_confirmation_checkpoint(target) for target in run.completed_targets] if run is not None else []
        )
    finally:
        saved_visuals = agent._world_tools.drain_visual_artifacts()
        for idx, vis in enumerate(saved_visuals):
            out_vis = episode_dir / f"world_tool_{idx:02d}_{vis['tool']}.png"
            cv2.imwrite(str(out_vis), vis["bgr"])
            step_frames.append(out_vis)
        try:
            rx, ry, rz, ryaw = get_pose()
            with depth_map._lock:
                occ_grid = depth_map.grid.copy()
            frontiers = depth_map.extract_frontiers(
                (rx, ry),
                ryaw,
                rz,
                room_prior_fn=lambda x, y: planner.frontier_room_prior(x, y),
            )
            frontier_pts = [(float(f["x"]), float(f["y"])) for f in frontiers] if frontiers else None
            rejected_pts = list(getattr(planner, "_visual_rejected_positions", ())) or None
            topdown_bgr, _ = agent._world_tools._world.render_topdown(
                (rx, ry, rz, ryaw),
                occ_grid=occ_grid,
                occ_origin_x=depth_map.origin,
                occ_origin_y=depth_map.origin,
                occ_res_m=depth_map.res,
                frontier_xy=frontier_pts,
                rejected_xy=rejected_pts,
            )
            td_path = episode_dir / "final_world_topdown.png"
            cv2.imwrite(str(td_path), topdown_bgr)
            step_frames.append(td_path)
        except Exception:
            pass
        critic_stats = planner._execution_critic.stats() if hasattr(planner, "_execution_critic") else {}
        route_reviews = int(getattr(planner, "_route_review_count", 0))
        landmarks_recorded = len(planner.world_memory.nodes)
        snapshots_recorded = len(planner.world_memory.snapshots)
        try:
            system.stop()
        except Exception:
            pass

    _rx, _ry, _, _ryaw = update_pose_from_ev(ev)
    run_state = run.state if run is not None else "unknown"
    run_ok = bool(run is not None and run.state == "done")
    tool_audit = list(run.tool_audit) if run is not None else []
    tool_names = [entry.get("tool_name", "") for entry in tool_audit]

    final_bgr = cv2.cvtColor(ev.frame, cv2.COLOR_RGB2BGR)
    final_panel = _render_step_panel(
        final_bgr,
        depth_map,
        (_rx, _ry),
        _ryaw,
        stepper.latest_path,
        None,
        [
            f"Agent: {' -> '.join(target_cats)}",
            f"State: {run_state} | Steps: {physical_steps}",
            f"Subgoals: {len(subgoal_checkpoints)}/{len(target_cats)}",
            f"Path: {path_length_m:.2f}m | Coll: {collisions}",
            f"Tools: {len(tool_names)} | VLM: {vlm_calls}",
        ],
    )
    final_img = episode_dir / "step_99_final.png"
    cv2.imwrite(str(final_img), final_panel)
    if not step_frames or len(step_frames) == 1:
        step_frames.append(final_img)
    _make_storyboard(step_frames, episode_dir / "storyboard.png")

    scored = evaluator.score_episode(
        run_succeeded=run_ok,
        subgoal_checkpoints=subgoal_checkpoints,
        total_path_length_m=path_length_m,
    )
    world_tools_used = {
        name: sum(1 for t in tool_names if t == name)
        for name in (
            "query_world_map",
            "render_topdown_map",
            "inspect_view",
            "select_topdown_point",
            "backtrack_to_node",
            "update_clause_state",
        )
    }
    ledger = getattr(run, "clause_ledger", None) if run is not None else None
    return {
        "skipped": False,
        "episode": episode_dir.name,
        "task_type": args.task_type,
        "categories": target_cats,
        "instruction": instruction,
        "agent_state": run_state,
        "agent_summary": run.summary if run is not None else "",
        "failure_reason": run.failure_reason if run is not None else "",
        "scan_steps": scan_steps,
        "physical_steps": physical_steps,
        "collisions": collisions,
        "vlm_calls": vlm_calls,
        "avg_vlm_latency_ms": round(float(np.mean(vlm_latencies)), 1) if vlm_latencies else 0.0,
        "execution_critic": critic_stats,
        "route_reviews": route_reviews,
        "clause_ledger": ledger.to_dict() if ledger is not None else None,
        "agent_tool_calls": tool_names,
        "world_tools_used": world_tools_used,
        "landmarks_recorded": landmarks_recorded,
        "snapshots_recorded": snapshots_recorded,
        "elapsed_s": round(time.monotonic() - t0, 2),
        **scored,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("procthor", "ithor"), default="procthor")
    parser.add_argument("--split", default="val")
    parser.add_argument("--task-type", choices=("single", "compound"), default="compound")
    parser.add_argument("--num-episodes", type=int, default=5)
    parser.add_argument("--house-indices", default="")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--categories", default=_DEFAULT_CATEGORIES)
    parser.add_argument("--vlm-backend", choices=("kimi", "mock"), default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--platform", choices=("auto", "linux64", "cloud"), default="auto")
    parser.add_argument("--max-steps", type=int, default=260)
    parser.add_argument("--agent-max-steps", type=int, default=16)
    parser.add_argument("--timeout-s", type=float, default=420.0)
    parser.add_argument("--approach-distance", type=float, default=0.72)
    parser.add_argument("--fast-vision-url", default="")
    parser.add_argument("--scan-360", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(name)s: %(message)s")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    cats = [c.strip() for c in args.categories.split(",") if c.strip()]
    h_indices = [int(x.strip()) for x in args.house_indices.split(",") if x.strip()] if args.house_indices else None

    if args.suite == "procthor":
        import prior

        try:
            houses = prior.load_dataset("procthor-10k", offline=True)[args.split]
        except Exception:
            houses = prior.load_dataset("procthor-10k")[args.split]
        pool = _select_agent_episodes(houses, cats, args.num_episodes, args.seed, h_indices, args.task_type)
    else:
        need = 2 if args.task_type == "compound" else 1
        pool = [
            (i, [cats[(i + k) % len(cats)] for k in range(need)], f"FloorPlan{i + 1}")
            for i in range(max(args.num_episodes * 2, 1))
        ]

    if not pool:
        raise RuntimeError("No matching benchmark episodes found")

    ctrl = _build_controller(pool[0][2], args.platform)
    results: list[dict[str, Any]] = []
    try:
        for h_idx, ep_cats, scene in pool:
            if len(results) >= args.num_episodes:
                break
            ep_tag = "_".join(ep_cats)
            ep_name = f"ep_{len(results):02d}_house_{h_idx}_{ep_tag}"
            res = _run_agent_episode(ctrl, scene, ep_cats, args.output_dir / ep_name, args)
            if not res.get("skipped"):
                results.append(res)
                logger.info("Finished %s: %s", ep_name, res)
                with (args.output_dir / "results.jsonl").open("a", encoding="utf-8") as rfh:
                    rfh.write(json.dumps(res, ensure_ascii=False) + "\n")
    finally:
        ctrl.stop()

    n = len(results)
    summary = {
        "suite": args.suite,
        "split": args.split,
        "task_type": args.task_type,
        "vlm_backend": args.vlm_backend,
        "vlm_model": args.vlm_model or ("kimi-k3.1-pro-highspeed" if args.vlm_backend == "kimi" else "mock"),
        "episodes": n,
        "all_sr_1_5m": round(sum(1 for r in results if r["all_success_1_5m"]) / max(1, n), 4),
        "all_sr_1_0m": round(sum(1 for r in results if r["all_success_1_0m"]) / max(1, n), 4),
        "avg_subgoal_sr_1_5m": round(sum(r["subgoal_sr_1_5m"] for r in results) / max(1, n), 4),
        "avg_subgoal_sr_1_0m": round(sum(r["subgoal_sr_1_0m"] for r in results) / max(1, n), 4),
        "spl_1_5m": round(sum(r["spl_1_5m"] for r in results) / max(1, n), 4),
        "spl_1_0m": round(sum(r["spl_1_0m"] for r in results) / max(1, n), 4),
        "avg_steps": round(sum(r["physical_steps"] for r in results) / max(1, n), 2),
        "avg_path_m": round(sum(r["path_length_m"] for r in results) / max(1, n), 2),
        "avg_vlm_calls": round(sum(r["vlm_calls"] for r in results) / max(1, n), 2),
        "avg_collisions": round(sum(r["collisions"] for r in results) / max(1, n), 2),
        "results": results,
    }
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
