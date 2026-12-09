"""Thin MuJoCo RGB-D bridge feeding the production Host semantic navigation stack."""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import threading
import time
from concurrent.futures import Future, ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco.rgbd_depth_noise import (
    DEPTH_NOISE_PROFILES,
    apply_depth_degradation,
    colorize_depth_with_holes,
)
from sim.scripts.mujoco.rgbd_follow_worker import restore_snapshot
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.llm import LLMModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.visual_policy import FastVisionClient
from decision.semantic_navigation.world_interface import render_semantic_topdown
from lingtu.assembly.host.native_state_bridge import HostBus
from nav.commands.module import Commands
from nav.services.goals import GoalService
from runtime.host import HostBuilder
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.semantic import SceneGraph, SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def _render_side_panel(
    depth_color: np.ndarray,
    *,
    width: int,
    height: int,
    status_lines: list[str],
) -> np.ndarray:
    top_h = height // 2
    bot_h = height - top_h
    top = np.full((top_h, width, 3), 20, dtype=np.uint8)
    for idx, line in enumerate(status_lines[:9]):
        y = 24 + idx * 22
        if y < top_h - 6:
            cv2.putText(top, line[:56], (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 236, 242), 1)
    bottom = cv2.resize(depth_color, (width, bot_h))
    return np.vstack([top, bottom])


def _snapshot_agent_report(agent: AgentPlannerModule | None, run: Any, planner: SemanticPlannerModule) -> dict[str, Any]:
    mem = planner.world_memory
    summary: dict[str, Any] = {
        "landmarks_recorded": len(mem.nodes),
        "snapshots_recorded": len(mem.list_snapshots(limit=200)),
        "execution_critic": planner._execution_critic.stats() if hasattr(planner, "_execution_critic") else {},
        "route_reviews": int(getattr(planner, "_route_review_count", 0)),
    }
    if agent is None:
        return summary
    audit = list(getattr(run, "tool_audit", []) or []) if run is not None else []
    tool_calls = [str(item.get("tool_name") or item.get("tool") or "") for item in audit]
    world_counts = {
        name: sum(1 for t in tool_calls if t == name)
        for name in (
            "query_world_map",
            "render_topdown_map",
            "inspect_view",
            "select_topdown_point",
            "backtrack_to_node",
            "update_clause_state",
        )
    }
    completed = [dict(t) for t in getattr(run, "completed_targets", [])] if run is not None else []
    ledger = getattr(run, "clause_ledger", None) if run is not None else None
    agent_state = str(getattr(run, "state", "") or "")
    agent_summary = str(getattr(run, "summary", "") or "")
    summary.update({
        "agent_state": agent_state,
        "agent_summary": agent_summary,
        "agent_tool_calls": tool_calls,
        "world_tools_used": world_counts,
        "completed_targets": completed,
        "clause_ledger": ledger.to_dict() if ledger is not None else None,
    })
    return summary


def _save_world_outputs(
    root: Path,
    planner: SemanticPlannerModule,
    agent: AgentPlannerModule | None,
    pose_xyyaw: tuple[float, float, float],
    highlight_targets: list[dict[str, Any]],
) -> None:
    try:
        topdown_bgr, _ = render_semantic_topdown(
            planner.world_memory,
            pose_xyyaw,
            size_px=512,
        )
        cv2.imwrite(str(root / "final_world_topdown.png"), topdown_bgr)
    except Exception:
        logging.getLogger("rgbd_visual_explore_worker").warning("render_semantic_topdown failed", exc_info=True)
    if agent is None:
        return
    try:
        for idx, vis in enumerate(agent._world_tools.drain_visual_artifacts()):
            out_vis = root / f"world_tool_{idx:02d}_{vis['tool']}.png"
            cv2.imwrite(str(out_vis), vis["bgr"])
    except Exception:
        pass


def run(args: argparse.Namespace) -> None:
    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(name)s: %(message)s")
    logging.getLogger("decision.goals.fast").setLevel(logging.WARNING)
    logger = logging.getLogger("rgbd_visual_explore_worker")
    root = Path(args.phase_dir)
    session_id = str(os.environ.get("LINGTU_PRODUCT_SESSION_ID") or "mujoco-visual-explore")
    cam_cfg = CameraConfig(width=640, height=480)
    engine = MuJoCoEngine(
        robot_config=RobotConfig.default_thunder_v4(),
        camera_configs=[cam_cfg],
        drive_mode="kinematic",
    )

    report_lock = threading.Lock()
    state: dict[str, object] = {
        "samples": 0,
        "vlm_calls": 0,
        "frontiers_extracted_total": 0,
        "accepted_goals": 0,
        "found_verified": False,
        "model": "",
        "phase": "idle",
        "target_3d": None,
        "verification": None,
        "visual_search": None,
        "steps": [],
        "latest_depth_color": np.zeros((cam_cfg.height, cam_cfg.width, 3), dtype=np.uint8),
        "latest_status_text": "IDLE",
    }

    io_lock = threading.Lock()
    io_closed = False
    trace_log = (root / "visual-explore-trace.jsonl").open("w", encoding="utf-8", buffering=1)
    video = cv2.VideoWriter(
        str(root / "rgbd-explore.avi"),
        cv2.VideoWriter_fourcc(*"MJPG"),
        4,
        (cam_cfg.width + cam_cfg.height, cam_cfg.height),
    )

    def on_visual_step(info: dict) -> None:
        decision = info["decision"]
        candidates = info["candidates"]
        target = info["target"]
        pose = info["robot_pose"]
        step_idx = int(info["step"])
        som_bgr = info["som_bgr"]
        with report_lock:
            state["vlm_calls"] = int(state["vlm_calls"]) + 1
            call_idx = int(state["vlm_calls"])
            state["frontiers_extracted_total"] = int(state["frontiers_extracted_total"]) + len(candidates)
            if info.get("model"):
                state["model"] = str(info["model"])
            if target is not None:
                state["target_3d"] = [round(v, 3) for v in target.position]
            depth_color = state["latest_depth_color"]
            status_text = str(state["latest_status_text"])

        lines = [
            f"Step {step_idx} ({'midroute' if info['midroute'] else 'search'})",
            f"State: {status_text}",
            f"Pose: ({pose.x:.2f}, {pose.y:.2f}) yaw={np.degrees(pose.yaw):.0f}d",
            f"VLM target_visible={decision.target_visible} cand={decision.candidate_id or '-'}",
            f"Latency: {info['latency_ms']:.0f}ms | {info.get('model') or args.vlm_backend}",
            f"Reason: {decision.reason[:48]}",
        ]
        if target is not None:
            lines.append(f"Target 3D: ({target.position[0]:.2f}, {target.position[1]:.2f}, {target.position[2]:.2f})")
        side_panel = _render_side_panel(depth_color, width=cam_cfg.height, height=cam_cfg.height, status_lines=lines)
        som_panel = np.hstack([som_bgr, side_panel])
        cv2.imwrite(str(root / f"step_{call_idx:02d}_s{step_idx:02d}_som.png"), som_panel)
        cv2.imwrite(str(root / "rgbd-explore-latest.png"), som_panel)
        with io_lock:
            if not io_closed:
                video.write(np.ascontiguousarray(som_panel))

        entry = {
            "step": step_idx,
            "midroute": bool(info["midroute"]),
            "robot_pose": [round(float(pose.x), 3), round(float(pose.y), 3), round(float(pose.z), 3), round(float(pose.yaw), 4)],
            "target_visible": bool(decision.target_visible),
            "object_point": list(decision.object_point) if decision.object_point is not None else None,
            "candidate_id": decision.candidate_id,
            "reason": decision.reason,
            "target_3d": [round(v, 3) for v in target.position] if target is not None else None,
            "vlm_latency_ms": round(float(info["latency_ms"]), 1),
            "critic_alerts": list(info.get("critic_alerts") or []),
            "candidates": [c.to_dict() for c in candidates],
        }
        with report_lock:
            steps: list = state["steps"]  # type: ignore[assignment]
            steps.append(entry)
        with io_lock:
            if not io_closed:
                trace_log.write(json.dumps(entry, ensure_ascii=False) + "\n")
                trace_log.flush()

    vlm_model = str(getattr(args, "vlm_model", "") or "").strip()
    if not vlm_model and str(args.vlm_backend).strip().lower() in {"kimi", "moonshot"}:
        vlm_model = "kimi-k3.1-pro-highspeed"

    agent_mode = bool(getattr(args, "agent_mode", False))
    approach_dist = float(getattr(args, "approach_distance", 2.2) or 2.2)
    if not agent_mode and abs(approach_dist - 2.2) < 1e-6:
        approach_dist = 2.5

    bp = (
        HostBuilder()
        .add(Commands)
        .add(HostBus, alias="host.bus", poll_period_s=0.05, enable_map_scene=False)
        .add(GoalService, command_module="nav.commands", product_session_id=session_id)
        .add(LLMModule, backend=args.vlm_backend, model=vlm_model, timeout_sec=45.0)
        .add(
            SemanticPlannerModule,
            map_query=SimpleNamespace(),
            product_session_id=session_id,
            approach_distance=approach_dist,
            verification_timeout_s=60.0,
            max_frontiers=int(args.max_vlm_calls),
            llm_backend=args.vlm_backend,
            llm_model=vlm_model,
            llm_timeout_sec=45.0,
            visual_search=True,
            allow_live_mapless=True,
            visual_search_timeout_s=45.0 if agent_mode else 30.0,
            visual_search_recheck_s=float(args.recheck_s),
            visual_search_step_callback=on_visual_step,
            streaming_visual_search=bool(args.streaming),
            visual_search_prefetch_m=2.2,
            fast_vision_url=str(args.fast_vision_url or ""),
            vla_policy_url=str(args.vla_policy_url or ""),
            persist_scene_memory=True,
        )
    )
    if agent_mode:
        bp = bp.add(
            AgentPlannerModule,
            llm_backend=args.vlm_backend,
            llm_model=vlm_model,
            llm_timeout_sec=45.0,
            max_steps=int(getattr(args, "agent_max_steps", 14) or 14),
            timeout=float(args.timeout_s),
            approach_distance=approach_dist,
        )
    bp = (
        bp.wire("host.bus", "navigation_state", "nav.goals", "navigation_state")
        .wire("host.bus", "navigation_goal_status", "nav.goals", "navigation_goal_status")
        .wire("host.bus", "navigation_state", "SemanticPlannerModule", "navigation_state")
        .wire("SemanticPlannerModule", "nav_command", "nav.goals", "goal_command")
        .wire("nav.goals", "goal_status", "SemanticPlannerModule", "goal_status")
        .wire("nav.goals", "task_status", "SemanticPlannerModule", "navigation_goal_status")
        .wire("SemanticPlannerModule", "llm_request", "LLMModule", "request")
        .wire("LLMModule", "response", "SemanticPlannerModule", "llm_response")
    )
    if agent_mode:
        bp = (
            bp.wire("host.bus", "navigation_state", "AgentPlannerModule", "navigation_state")
            .wire("nav.goals", "task_status", "AgentPlannerModule", "navigation_goal_status")
        )
    system = bp.build()

    planner: SemanticPlannerModule = system.get_module("SemanticPlannerModule")
    agent: AgentPlannerModule | None = system.get_module("AgentPlannerModule") if agent_mode else None
    goals: GoalService = system.get_module("nav.goals")

    def on_planner_status(val: str) -> None:
        logger.info("planner_status -> %s", val)
        with report_lock:
            state["latest_status_text"] = str(val)
            state["phase"] = str(val)

    def on_goal_status(st: dict) -> None:
        logger.info(
            "goal_status action=%s accepted=%s state=%s reason=%s",
            st.get("action"),
            st.get("accepted"),
            st.get("state"),
            st.get("reason"),
        )
        if st.get("accepted") is True and st.get("action") in {"goto", "goal", "goal_pose"}:
            with report_lock:
                state["accepted_goals"] = int(state["accepted_goals"]) + 1

    def on_task_status(st) -> None:
        if getattr(st, "terminal", False):
            logger.info(
                "task_status task=%s state=%s reason=%s",
                getattr(st, "task_id", ""),
                st.to_dict().get("state_name"),
                getattr(st, "reason", ""),
            )

    planner.planner_status.subscribe(on_planner_status)
    goals.goal_status.subscribe(on_goal_status)
    goals.task_status.subscribe(on_task_status)

    reader = None
    pending = ""
    depth_noise = getattr(args, "depth_noise", "none")
    error = ""
    submitted = False
    last_video_mono = 0.0
    fv_client = (
        FastVisionClient(str(args.fast_vision_url))
        if str(args.fast_vision_url or "").strip()
        else None
    )
    fv_pool = ThreadPoolExecutor(max_workers=1) if fv_client is not None else None
    fv_future: Future | None = None
    fv_probe_obs: SemanticObservation | None = None
    last_fv_probe_mono = 0.0
    last_snap_pose: tuple[float, float, float] | None = None
    last_snap_mono = 0.0
    latest_pose_xyyaw: tuple[float, float, float] = (0.0, 0.0, 0.0)
    agent_run: Any = None
    recorded_completed = 0
    completed_checkpoints: list[dict[str, Any]] = []
    agent_terminal_captured = False

    try:
        system.start()
        deadline = time.monotonic() + float(args.timeout_s)
        ready_to_load = False
        while time.monotonic() < deadline:
            if (root / "rgbd-explore.stop").exists():
                break
            if (root / "motion.jsonl").exists() or (root / "rgbd-explore.ready").exists():
                ready_to_load = True
                break
            time.sleep(0.05)

        if ready_to_load:
            engine.load(args.world)
            engine.reset()
            camera_id = engine._cameras["front_camera"].cam_id

        while ready_to_load and time.monotonic() < deadline:
            if (root / "rgbd-explore.stop").exists():
                break
            if not (root / "rgbd-explore.ready").exists():
                time.sleep(0.05)
                continue

            if reader is None:
                motion_path = root / "motion.jsonl"
                if not motion_path.exists():
                    time.sleep(0.05)
                    continue
                reader = motion_path.open(encoding="utf-8")

            pending += reader.read()
            lines = pending.split("\n")
            pending = lines.pop()
            latest_row = None
            for line in lines:
                if line.strip():
                    latest_row = json.loads(line)
            if latest_row is None:
                time.sleep(0.05)
                continue

            rx = float(latest_row["x"])
            ry = float(latest_row["y"])
            rz = float(latest_row["z"])
            ryaw = float(latest_row["yaw"])
            latest_pose_xyyaw = (rx, ry, ryaw)
            restore_snapshot(engine, latest_row)
            frame = engine.get_camera_data()
            with report_lock:
                samples = int(state["samples"]) + 1
                state["samples"] = samples
            if depth_noise != "none":
                depth_used, _ = apply_depth_degradation(frame.depth, frame.rgb, depth_noise, seed=samples)
            else:
                depth_used = frame.depth

            raw_bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
            depth_color = colorize_depth_with_holes(depth_used, max_range=12.0)

            fx, fy, cx, cy = frame.intrinsics
            h, w = depth_used.shape
            intrinsics = CameraIntrinsics(fx=fx, fy=fy, cx=cx, cy=cy, width=w, height=h)
            map_from_camera = camera_optical_transform(engine._data, camera_id)
            now_ts = time.time()

            with report_lock:
                state["latest_depth_color"] = depth_color
                status_text = str(state["latest_status_text"])

            now_mono = time.monotonic()
            if now_mono - last_video_mono >= 0.22:
                last_video_mono = now_mono
                panel = _render_side_panel(
                    depth_color,
                    width=cam_cfg.height,
                    height=cam_cfg.height,
                    status_lines=[
                        f"Status: {status_text}",
                        f"Pose: ({rx:.2f}, {ry:.2f}, {rz:.2f}) yaw={np.degrees(ryaw):.0f}d",
                        f"Goal: {args.instruction[:38]}",
                    ],
                )
                with io_lock:
                    if not io_closed:
                        video.write(np.ascontiguousarray(np.hstack([raw_bgr, panel])))

            nav_ctx = planner._navigation_context
            if nav_ctx is None:
                time.sleep(0.05)
                continue
            _, obs_map_id, obs_epoch = nav_ctx

            obs = SemanticObservation(
                product_session_id=session_id,
                sequence=samples,
                source_ts=now_ts,
                completed_ts=now_ts,
                source_generation=1,
                map_id=obs_map_id,
                content_epoch=obs_epoch,
                status="negative",
                reason="live_camera_frame",
                image=Image(raw_bgr, format=ImageFormat.BGR, ts=now_ts),
                depth=Image(np.asarray(depth_used, dtype=np.float32), format=ImageFormat.DEPTH_F32, ts=now_ts),
                camera_info=intrinsics,
                robot_pose=PoseStamped(
                    Pose(Vector3(rx, ry, rz), Quaternion.from_yaw(ryaw)),
                    frame_id="map",
                    ts=now_ts,
                ),
                map_from_camera=map_from_camera,
                scene_graph=SceneGraph(
                    objects=[],
                    ts=now_ts,
                    frame_id="map",
                    map_id=obs_map_id,
                    content_epoch=obs_epoch,
                ),
            )

            # Collect non-blocking background landmarks so persistent 3D memory stays rich.
            if fv_future is not None and fv_future.done():
                try:
                    fv_out = fv_future.result()
                except Exception:
                    fv_out = None
                if fv_out is not None and fv_probe_obs is not None:
                    planner.record_view_snapshot(fv_probe_obs, landmarks=fv_out.landmarks)
                    last_snap_pose = (
                        float(fv_probe_obs.robot_pose.x),
                        float(fv_probe_obs.robot_pose.y),
                        float(fv_probe_obs.robot_pose.yaw),
                    )
                    last_snap_mono = now_mono
                fv_future = None
                fv_probe_obs = None

            if fv_pool is not None and fv_client is not None and fv_future is None and (now_mono - last_fv_probe_mono >= 1.2):
                cur_q = str(getattr(planner, "_current_instruction", "") or args.instruction)
                fv_probe_obs = obs
                last_fv_probe_mono = now_mono
                fv_future = fv_pool.submit(fv_client.detect, raw_bgr.copy(), cur_q)
            else:
                moved = (
                    math.hypot(rx - last_snap_pose[0], ry - last_snap_pose[1])
                    if last_snap_pose is not None
                    else math.inf
                )
                dyaw = (
                    abs((ryaw - last_snap_pose[2] + math.pi) % (2.0 * math.pi) - math.pi)
                    if last_snap_pose is not None
                    else math.inf
                )
                if moved >= 0.35 or dyaw >= math.radians(18.0) or (now_mono - last_snap_mono >= 1.5):
                    planner.record_view_snapshot(obs)
                    last_snap_pose = (rx, ry, ryaw)
                    last_snap_mono = now_mono

            if not submitted:
                submitted = True
                if agent is not None:
                    logger.info(
                        "Submitting Agent instruction %r with nav context (%s, %s)",
                        args.instruction,
                        obs_map_id,
                        obs_epoch,
                    )
                    agent.robot_pose._deliver(obs.robot_pose)
                    agent.scene_graph._deliver(obs.scene_graph)
                    agent.observation_image._deliver(obs.image)
                    agent.agent_instruction._deliver(args.instruction)
                    agent_run = agent._active_run
                else:
                    logger.info("Submitting instruction %r with nav context (%s, %s)", args.instruction, obs_map_id, obs_epoch)
                    planner.submit_owned_instruction(args.instruction, "visual-explore")

            planner.observation._deliver(obs)
            if agent is not None:
                agent.robot_pose._deliver(obs.robot_pose)
                agent.scene_graph._deliver(obs.scene_graph)
                agent.observation_image._deliver(obs.image)

            if submitted:
                if agent is not None and agent_run is not None:
                    while len(agent_run.completed_targets) > recorded_completed:
                        item = dict(agent_run.completed_targets[recorded_completed])
                        completed_checkpoints.append({
                            "index": recorded_completed,
                            "label": str(item.get("label") or ""),
                            "x": round(rx, 3),
                            "y": round(ry, 3),
                            "z": round(rz, 3),
                            "yaw": round(ryaw, 4),
                            "sim_time_s": float(latest_row.get("sim_time_s", 0.0)),
                            "target_position": item.get("position"),
                        })
                        recorded_completed += 1
                    if agent_run.future is not None and agent_run.future.done() and not agent_terminal_captured:
                        agent_terminal_captured = True
                        stats = _snapshot_agent_report(agent, agent_run, planner)
                        with report_lock:
                            state.update(stats)
                            state["completed_targets"] = list(completed_checkpoints)
                            state["found_verified"] = bool(agent_run.state == "done")
                        _save_world_outputs(root, planner, agent, latest_pose_xyyaw, list(completed_checkpoints))
                else:
                    owned = planner.owned_instruction_status("visual-explore")
                    with report_lock:
                        if owned.get("terminal") and owned.get("success"):
                            state["found_verified"] = True
                with report_lock:
                    ver = planner._verification
                    if ver is not None:
                        state["verification"] = ver.to_dict()
                    if planner._active_goal is not None and planner._active_goal.target is not None:
                        state["target_3d"] = [round(v, 3) for v in planner._active_goal.target.position]
                    try:
                        state["visual_search"] = json.loads(planner.get_planner_status()).get("visual_search")
                    except Exception:
                        pass
            time.sleep(0.05)
        else:
            if ready_to_load or not (root / "rgbd-explore.stop").exists():
                error = "visual_explore_worker_timeout"
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        stats = _snapshot_agent_report(agent, agent_run, planner)
        with report_lock:
            for k, v in stats.items():
                if k == "agent_state" and state.get("agent_state") in {"done", "failed"}:
                    continue
                if k == "completed_targets" and state.get("completed_targets"):
                    continue
                state[k] = v
            if agent is not None and state.get("agent_state") == "done":
                state["found_verified"] = True
            elif "completed_targets" not in state:
                state["completed_targets"] = list(completed_checkpoints)
        if not (root / "final_world_topdown.png").exists():
            _save_world_outputs(root, planner, agent, latest_pose_xyyaw, list(completed_checkpoints))
        if fv_pool is not None:
            fv_pool.shutdown(wait=False, cancel_futures=True)
        if reader:
            reader.close()
        try:
            system.stop()
        except Exception:
            pass
        engine.close()
        with io_lock:
            io_closed = True
            video.release()
            trace_log.close()
        with report_lock:
            report = {
                "instruction": args.instruction,
                "agent_mode": agent_mode,
                "vlm_backend": args.vlm_backend,
                "vlm_model": state["model"],
                "samples": state["samples"],
                "vlm_calls": state["vlm_calls"],
                "frontiers_extracted_total": state["frontiers_extracted_total"],
                "accepted_goals": state["accepted_goals"],
                "found_verified": state["found_verified"],
                "phase": state["phase"],
                "target_3d_estimate": state["target_3d"],
                "verification": state["verification"],
                "visual_search": state["visual_search"],
                "execution_critic": state.get("execution_critic", {}),
                "route_reviews": state.get("route_reviews", 0),
                "clause_ledger": state.get("clause_ledger"),
                "agent_state": state.get("agent_state", ""),
                "agent_summary": state.get("agent_summary", ""),
                "agent_tool_calls": state.get("agent_tool_calls", []),
                "world_tools_used": state.get("world_tools_used", {}),
                "completed_targets": state.get("completed_targets", []),
                "landmarks_recorded": state.get("landmarks_recorded", 0),
                "snapshots_recorded": state.get("snapshots_recorded", 0),
                "error": error,
                "steps": state["steps"],
            }
        (root / "rgbd-explore-report.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--phase-dir", required=True)
    parser.add_argument("--control-binary", default="")
    parser.add_argument("--domain-id", type=int, required=True)
    parser.add_argument("--instruction", default="找到橙色集装箱")
    parser.add_argument("--vlm-backend", default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default="none")
    parser.add_argument("--timeout-s", type=float, default=480.0)
    parser.add_argument("--max-vlm-calls", type=int, default=28)
    parser.add_argument("--streaming", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fast-vision-url", default="")
    parser.add_argument("--vla-policy-url", default="")
    parser.add_argument("--recheck-s", type=float, default=4.5)
    parser.add_argument("--agent-mode", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--agent-max-steps", type=int, default=14)
    parser.add_argument("--approach-distance", type=float, default=2.2)
    run(parser.parse_args())
