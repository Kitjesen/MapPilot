"""Thin MuJoCo RGB-D bridge feeding the production Host semantic navigation stack."""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import threading
import time
from collections.abc import Sequence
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
    normalize_depth_noise_profile,
)
from sim.scripts.mujoco.rgbd_follow_worker import restore_snapshot
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform

from decision.modules.agent_planner import AgentPlannerModule
from decision.modules.llm import LLMModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.visual_grounding import annotate_view_candidates_som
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


def _read_fv_calls(planner: Any) -> int:
    return max(
        int(getattr(planner, "_total_fast_vision_calls", 0) or 0),
        int(getattr(planner, "_fast_vision_calls", 0) or 0),
    )


def _snapshot_explore_diagnostics(
    planner: Any,
    state: dict[str, object] | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    explore_diag = dict(planner.get_explore_diagnostics()) if hasattr(planner, "get_explore_diagnostics") else {}
    scout = explore_diag.get("scout")
    if state is not None and isinstance(scout, dict):
        if int(scout.get("steps") or 0) > 0:
            state["last_active_scout"] = dict(scout)
        elif isinstance(state.get("last_active_scout"), dict):
            explore_diag["scout"] = dict(state["last_active_scout"])  # type: ignore[arg-type]
    world_memory = getattr(planner, "world_memory", None)
    if world_memory is not None and hasattr(world_memory, "memory_diagnostics"):
        mem_diag = world_memory.memory_diagnostics()
    else:
        mem_diag = dict(explore_diag.get("memory_diagnostics", {}) or {})
    return explore_diag, mem_diag


def _merge_visual_search_snapshot(
    state: dict[str, object],
    vs_snap: object,
    peak_fv: int,
) -> dict[str, Any] | None:
    if not isinstance(vs_snap, dict):
        return None
    eff_fv = max(int(vs_snap.get("fast_vision_calls") or 0), int(peak_fv))
    last_vs = state.get("last_active_vs")
    if int(vs_snap.get("steps") or 0) > 0:
        out = dict(vs_snap)
        out["fast_vision_calls"] = eff_fv
        state["last_active_vs"] = dict(out)
        return out
    if isinstance(last_vs, dict) and int(last_vs.get("steps") or 0) > 0:
        out = dict(last_vs)
        out["fast_vision_calls"] = max(int(out.get("fast_vision_calls") or 0), eff_fv)
        return out
    out = dict(vs_snap)
    out["fast_vision_calls"] = eff_fv
    return out


def _write_done_marker(root: Path, state: dict[str, object]) -> None:
    target = root / "rgbd-explore.done"
    tmp = root / ".rgbd-explore.done.tmp"
    payload = {
        "done": True,
        "found_verified": bool(state.get("found_verified")),
        "phase": str(state.get("phase") or ""),
    }
    tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, target)


def _parse_sequence_arg(raw_cli: str, env_key: str, *, sep: str, fallback: Sequence[str] = ()) -> list[str]:
    text = str(raw_cli or "").strip() or str(os.environ.get(env_key, "") or "").strip()
    if text:
        if text.startswith("["):
            try:
                parsed = json.loads(text)
                if isinstance(parsed, list):
                    vals = [str(item).strip() for item in parsed if str(item).strip()]
                    if vals:
                        return vals
            except Exception:
                pass
        vals = [part.strip() for part in text.split(sep) if part.strip()]
        if vals:
            return vals
    return [str(v).strip() for v in fallback if str(v).strip()]


def _record_goat_goal_outcome(
    state: dict[str, object],
    active_meta: dict[str, Any] | None,
    *,
    found_verified: bool,
    final_xy: tuple[float, float],
    total_path_m: float,
    sim_time_s: float,
    end_recollect: int,
    last_reason: str,
    target_pos: list[float] | None,
    end_fv_calls: int = 0,
    phase_override: str = "",
) -> dict[str, Any] | None:
    if active_meta is None:
        return None
    start_rec = int(active_meta.get("start_recollect") or 0)
    start_fv = int(active_meta.get("start_fv_calls") or 0)
    recall_used = bool(
        end_recollect > start_rec
        or "memory_" in str(last_reason or "")
        or "recollect" in str(last_reason or "")
    )
    entry: dict[str, Any] = {
        "index": int(active_meta["index"]),
        "instruction": str(active_meta["instruction"]),
        "target_preset": str(active_meta.get("target_preset") or ""),
        "found_verified": bool(found_verified),
        "phase": "COMPLETED" if found_verified else str(phase_override or state.get("phase") or "FAILED"),
        "memory_recall_used": recall_used,
        "memory_recollection_delta": max(0, end_recollect - start_rec),
        "path_length_m": round(max(0.0, total_path_m - float(active_meta["start_path_m"])), 3),
        "final_distance_to_target_surface_m": None,
        "elapsed_s": round(max(0.0, time.monotonic() - float(active_meta["start_wall_s"])), 3),
        "sim_elapsed_s": round(max(0.0, sim_time_s - float(active_meta["start_sim_time_s"])), 3),
        "start_sim_time_s": round(float(active_meta["start_sim_time_s"]), 3),
        "end_sim_time_s": round(float(sim_time_s), 3),
        "final_xy": [round(float(final_xy[0]), 3), round(float(final_xy[1]), 3)],
        "target_3d": list(target_pos) if target_pos is not None else None,
        "vlm_calls": max(0, int(state["vlm_calls"]) - int(active_meta["start_vlm_calls"])),
        "fast_vision_calls": max(0, int(end_fv_calls) - start_fv),
        "steps_count": max(0, len(list(state["steps"])) - int(active_meta["start_steps"])),  # type: ignore[arg-type]
        "goal_timeout_triggered": bool(active_meta.get("goal_timeout_triggered")),
    }
    if active_meta.get("goal_sim_budget_s") is not None:
        entry["goal_sim_budget_s"] = round(float(active_meta["goal_sim_budget_s"]), 3)
    if active_meta.get("start_xy") is not None:
        entry["start_xy"] = list(active_meta["start_xy"])
    goals: list[dict[str, Any]] = list(state.get("goat_goals") or [])  # type: ignore[arg-type]
    goals.append(entry)
    state["goat_goals"] = goals
    return entry


def _write_explore_report(
    root: Path,
    *,
    report_lock: threading.Lock,
    state: dict[str, object],
    explore_diag: dict[str, Any],
    mem_diag: dict[str, Any],
    instruction: str,
    agent_mode: bool,
    vlm_backend: str,
    depth_noise: str,
    visual_fx: bool,
    error: str | None,
) -> Path:
    with report_lock:
        n_samples = max(1, int(state["samples"]))
        dsum = dict(state["depth_stats_sum"])  # type: ignore[arg-type]
        glass_n = int(state.get("depth_stats_glass_n") or 0)
        depth_stats_out = {
            "valid_fraction": round(float(dsum["valid_fraction"]) / n_samples, 4),
            "hole_fraction": round(float(dsum["hole_fraction"]) / n_samples, 4),
            "edge_fraction": round(float(dsum["edge_fraction"]) / n_samples, 4),
        }
        if glass_n > 0:
            depth_stats_out["glass_fraction"] = round(float(dsum["glass_fraction"]) / glass_n, 4)

        steps_list: list[dict[str, Any]] = list(state["steps"])  # type: ignore[arg-type]
        all_sem = [
            float(c.get("semantic_value", 0.0) or 0.0)
            for stp in steps_list
            for c in (stp.get("candidates") or [])
        ]
        sem_stats = {
            "candidates_scored": len(all_sem),
            "non_zero_fraction": round(sum(1 for v in all_sem if v > 0.0) / float(max(1, len(all_sem))), 4),
            "mean": round(sum(all_sem) / float(max(1, len(all_sem))), 4),
            "max": round(max(all_sem, default=0.0), 4),
        }
        disc_targets: list[dict[str, Any]] = list(state["discovered_targets"])  # type: ignore[arg-type]
        for ct in list(state.get("completed_targets") or []):
            tp = ct.get("target_position")
            if tp and not any(math.dist(tp, d.get("position", [0, 0, 0])) < 0.8 for d in disc_targets):
                disc_targets.append({
                    "label": str(ct.get("label") or ""),
                    "position": [round(float(v), 3) for v in tp],
                    "sim_time_s": float(ct.get("sim_time_s") or 0.0),
                    "status": "verified",
                })
        if state["found_verified"] and disc_targets:
            disc_targets[-1]["status"] = "verified"

        report = {
            "instruction": instruction,
            "agent_mode": agent_mode,
            "vlm_backend": vlm_backend,
            "vlm_model": state["model"],
            "depth_noise": depth_noise,
            "depth_stats": depth_stats_out,
            "visual_fx": visual_fx,
            "samples": state["samples"],
            "vlm_calls": state["vlm_calls"],
            "frontiers_extracted_total": state["frontiers_extracted_total"],
            "accepted_goals": state["accepted_goals"],
            "found_verified": state["found_verified"],
            "phase": state["phase"],
            "target_3d_estimate": state["target_3d"],
            "discovered_targets": disc_targets,
            "goat_goals": list(state.get("goat_goals") or []),
            "explore_timeline": list(state["explore_timeline"]),  # type: ignore[arg-type]
            "semantic_value_stats": sem_stats,
            "memory_diagnostics": mem_diag,
            "explore_diagnostics": explore_diag,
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
            "steps": steps_list,
        }
    report_path = root / "rgbd-explore-report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return report_path


def _record_checkpoints(checkpoints: list[dict], targets: list[dict], motion: dict) -> None:
    # A model response may arrive after the last motion row. Keep polling telemetry
    # separate from the capture pose used to score the confirmed target.
    for index in range(len(checkpoints), len(targets)):
        item = targets[index]
        checkpoints.append({
            "index": index,
            "label": str(item.get("label") or ""),
            "x": round(float(motion["x"]), 3),
            "y": round(float(motion["y"]), 3),
            "z": round(float(motion["z"]), 3),
            "yaw": round(float(motion["yaw"]), 4),
            "sim_time_s": float(motion.get("sim_time_s", 0.0)),
            "target_position": item.get("position"),
            "robot_position": item.get("robot_position"),
            "observation_ts": item.get("timestamp"),
            "object_id": item.get("object_id"),
        })


def _finalize_worker_teardown(
    *,
    root: Path,
    report_lock: threading.Lock,
    io_lock: threading.Lock,
    state: dict[str, object],
    planner: Any,
    agent: AgentPlannerModule | None,
    agent_run: Any,
    latest_pose_xyyaw: tuple[float, float, float],
    completed_checkpoints: list[dict[str, Any]],
    fv_pool: Any,
    reader: Any,
    system: Any,
    engine: Any,
    video: Any,
    trace_log: Any,
    mark_io_closed: Any,
    instruction: str,
    agent_mode: bool,
    vlm_backend: str,
    depth_noise: str,
    visual_fx: bool,
    error: str | None,
    active_goal_meta: dict[str, Any] | None = None,
    total_path_m: float = 0.0,
) -> Path:
    # Snapshot diagnostics and persist world outputs + JSON report before heavy MuJoCo/video teardown
    # so a shutdown deadline during engine.close() or video.release() never drops the report.
    stats = _snapshot_agent_report(agent, agent_run, planner)
    explore_diag, mem_diag = _snapshot_explore_diagnostics(planner, state)
    end_recollect = int(explore_diag.get("memory_recollection_hits") or 0)
    last_reason = str(getattr(planner, "_last_visual_search_reason", "") or "")
    with report_lock:
        for k, v in stats.items():
            if k == "agent_state" and state.get("agent_state") in {"done", "failed"}:
                continue
            if k == "completed_targets" and state.get("completed_targets"):
                continue
            state[k] = v
        cur_fv_tot = max(_read_fv_calls(planner), int(state.get("peak_fv_calls") or 0))
        merged_vs = _merge_visual_search_snapshot(state, state.get("visual_search"), cur_fv_tot)
        if merged_vs is not None:
            state["visual_search"] = merged_vs
        if agent is not None and state.get("agent_state") == "done":
            state["found_verified"] = True
        elif "completed_targets" not in state:
            state["completed_targets"] = list(completed_checkpoints)
        if active_goal_meta is not None:
            tpos = state.get("target_3d")
            end_fv = max(cur_fv_tot, int(active_goal_meta.get("peak_fv_calls") or 0))
            _record_goat_goal_outcome(
                state,
                active_goal_meta,
                found_verified=bool(state.get("found_verified")),
                final_xy=(float(latest_pose_xyyaw[0]), float(latest_pose_xyyaw[1])),
                total_path_m=total_path_m,
                sim_time_s=float(state.get("latest_sim_time_s") or 0.0),
                end_recollect=end_recollect,
                last_reason=last_reason,
                target_pos=list(tpos) if isinstance(tpos, (list, tuple)) else None,  # type: ignore[arg-type]
                end_fv_calls=end_fv,
            )
            goals_now: list[dict[str, Any]] = list(state.get("goat_goals") or [])  # type: ignore[arg-type]
            if goals_now:
                state["found_verified"] = all(bool(g.get("found_verified")) for g in goals_now)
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
    report_path = _write_explore_report(
        root,
        report_lock=report_lock,
        state=state,
        explore_diag=explore_diag,
        mem_diag=mem_diag,
        instruction=instruction,
        agent_mode=agent_mode,
        vlm_backend=vlm_backend,
        depth_noise=depth_noise,
        visual_fx=visual_fx,
        error=error,
    )
    try:
        engine.close()
    finally:
        with io_lock:
            mark_io_closed()
            video.release()
            trace_log.close()
    return report_path


def _apply_panel_visual_fx(rgb_u8: np.ndarray, clean_depth: np.ndarray) -> np.ndarray:
    """Apply lighting enhancement strictly to human-facing RGB panels (never planner inputs)."""
    from sim.packages.worlds.office_floor_3000m2.cinematic_fx import apply_cinematic_fx

    fx_rgb = apply_cinematic_fx(rgb_u8, clean_depth)
    return cv2.cvtColor(fx_rgb, cv2.COLOR_RGB2BGR)


def run(args: argparse.Namespace) -> None:
    logging.basicConfig(level=logging.INFO, format="[%(levelname)s] %(name)s: %(message)s")
    logging.getLogger("decision.goals.fast").setLevel(logging.WARNING)
    logger = logging.getLogger("rgbd_visual_explore_worker")
    root = Path(args.phase_dir)
    session_id = str(os.environ.get("LINGTU_PRODUCT_SESSION_ID") or "mujoco-visual-explore")
    raw_noise = getattr(args, "depth_noise", None)
    if raw_noise is None:
        raw_noise = os.environ.get("LINGTU_EXPLORE_DEPTH_NOISE") or "orbbec_355"
    depth_noise = normalize_depth_noise_profile(raw_noise)
    env_vfx = os.environ.get("LINGTU_EXPLORE_VISUAL_FX", "").strip().lower() in {"1", "true", "yes"}
    visual_fx = bool(getattr(args, "visual_fx", False)) or env_vfx
    cam_cfg = CameraConfig.orbbec_355() if depth_noise == "orbbec_355" else CameraConfig(width=640, height=480)
    engine = MuJoCoEngine(
        robot_config=RobotConfig.default_thunder_v4(),
        camera_configs=[cam_cfg],
        drive_mode="kinematic",
    )

    instructions_list = _parse_sequence_arg(
        getattr(args, "instructions", ""),
        "LINGTU_EXPLORE_INSTRUCTIONS",
        sep=";",
        fallback=(args.instruction,),
    )
    presets_list = _parse_sequence_arg(
        getattr(args, "target_presets", ""),
        "LINGTU_EXPLORE_TARGET_PRESETS",
        sep=",",
        fallback=(),
    )
    raw_per_goal = getattr(args, "per_goal_timeout_s", None)
    if raw_per_goal is None:
        raw_pg_env = os.environ.get("LINGTU_EXPLORE_PER_GOAL_TIMEOUT_S", "").strip()
        if raw_pg_env:
            try:
                raw_per_goal = float(raw_pg_env)
            except ValueError:
                raw_per_goal = None
    explicit_per_goal_s = float(raw_per_goal) if (raw_per_goal is not None and float(raw_per_goal) > 0.0) else None
    total_sim_duration_s = float(getattr(args, "duration_s", 0.0) or 0.0)
    if total_sim_duration_s <= 0.0:
        raw_dur_env = os.environ.get("LINGTU_EXPLORE_DURATION_S", "").strip()
        if raw_dur_env:
            try:
                total_sim_duration_s = float(raw_dur_env)
            except ValueError:
                total_sim_duration_s = 0.0
    if total_sim_duration_s <= 0.0:
        nav_manifest_path = root.parent.parent / "navigation.json"
        if nav_manifest_path.is_file():
            try:
                nav_manifest = json.loads(nav_manifest_path.read_text(encoding="utf-8"))
                total_sim_duration_s = float(((nav_manifest.get("phases") or {}).get("motion") or {}).get("duration_s") or 0.0)
            except Exception:
                total_sim_duration_s = 0.0

    report_lock = threading.Lock()
    state: dict[str, object] = {
        "samples": 0,
        "vlm_calls": 0,
        "frontiers_extracted_total": 0,
        "accepted_goals": 0,
        "found_verified": False,
        "completion_robot_xy": None,
        "completion_sim_time_s": None,
        "model": "",
        "phase": "idle",
        "target_3d": None,
        "verification": None,
        "visual_search": None,
        "peak_fv_calls": 0,
        "last_active_vs": None,
        "last_active_scout": None,
        "depth_noise": depth_noise,
        "visual_fx": visual_fx,
        "steps": [],
        "explore_timeline": [],
        "discovered_targets": [],
        "goat_goals": [],
        "depth_stats_sum": {"valid_fraction": 0.0, "hole_fraction": 0.0, "edge_fraction": 0.0, "glass_fraction": 0.0},
        "depth_stats_glass_n": 0,
        "latest_sim_time_s": 0.0,
        "latest_fx_bgr": None,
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
                disc: list = state["discovered_targets"]  # type: ignore[assignment]
                t_xyz = [round(float(v), 3) for v in target.position]
                if not any(math.dist(t_xyz, d.get("position", [0, 0, 0])) < 0.8 for d in disc):
                    disc.append({
                        "label": target.label,
                        "object_id": target.object_id,
                        "position": t_xyz,
                        "sim_time_s": round(float(state.get("latest_sim_time_s") or 0.0), 3),
                        "wall_ts": round(time.time(), 3),
                        "status": "detected",
                    })
            depth_color = state["latest_depth_color"]
            fx_bgr = state.get("latest_fx_bgr")
            sim_t = float(state.get("latest_sim_time_s") or 0.0)
            status_text = str(state["latest_status_text"])

        if visual_fx and fx_bgr is not None:
            som_bgr = annotate_view_candidates_som(
                fx_bgr,
                candidates,
                step_idx=step_idx,
                instruction=str(info.get("instruction") or args.instruction),
                status_text="midroute" if info["midroute"] else "search",
            )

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
            "sim_time_s": round(sim_t, 3),
            "model": str(info.get("model") or ""),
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
        timeline_ev = {
            "sim_time_s": round(sim_t, 3),
            "wall_ts": round(time.time(), 3),
            "event": "target_detected" if target is not None else "search_step",
            "step": step_idx,
            "midroute": bool(info["midroute"]),
            "model": str(info.get("model") or ""),
            "candidate_id": decision.candidate_id,
            "semantic_values": [round(float(c.semantic_value), 4) for c in candidates],
            "target_3d": entry["target_3d"],
            "pose": entry["robot_pose"],
            "reason": decision.reason[:120],
        }
        with report_lock:
            steps: list = state["steps"]  # type: ignore[assignment]
            steps.append(entry)
            timeline: list = state["explore_timeline"]  # type: ignore[assignment]
            timeline.append(timeline_ev)
        with io_lock:
            if not io_closed:
                trace_log.write(json.dumps(entry, ensure_ascii=False) + "\n")
                trace_log.flush()

    vlm_model = str(getattr(args, "vlm_model", "") or "").strip()
    if not vlm_model and str(args.vlm_backend).strip().lower() in {"kimi", "moonshot"}:
        vlm_model = "kimi-k3.1-pro-highspeed"

    agent_mode = bool(getattr(args, "agent_mode", False))
    approach_dist = float(getattr(args, "approach_distance", 1.5) or 1.5)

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
    layout_meta_path = Path(args.world).resolve().parent.parent / "layout_metadata.json"
    if layout_meta_path.is_file() and hasattr(planner.world_memory, "seed_layout_metadata"):
        try:
            planner.world_memory.seed_layout_metadata(json.loads(layout_meta_path.read_text(encoding="utf-8")))
        except Exception:
            logger.debug("seed_layout_metadata skipped", exc_info=True)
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
    error = ""
    goal_seq_idx = 0
    goal_submitted = False
    goal_settled_until = 0.0
    active_goal_meta: dict[str, Any] | None = None
    surplus_sim_bank_s = 0.0
    total_path_m = 0.0
    prev_motion_xy: tuple[float, float] | None = None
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
    done_marker_at: float | None = None
    done_marker_written = False
    single_goal_terminal = False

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
            if done_marker_written:
                time.sleep(0.1)
                continue
            if done_marker_at is not None and time.monotonic() >= done_marker_at:
                explore_diag, mem_diag = _snapshot_explore_diagnostics(planner, state)
                _write_explore_report(
                    root,
                    report_lock=report_lock,
                    state=state,
                    explore_diag=explore_diag,
                    mem_diag=mem_diag,
                    instruction=args.instruction,
                    agent_mode=agent_mode,
                    vlm_backend=args.vlm_backend,
                    depth_noise=depth_noise,
                    visual_fx=visual_fx,
                    error=error,
                )
                _write_done_marker(root, state)
                done_marker_written = True
                time.sleep(0.1)
                continue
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
                    row = json.loads(line)
                    latest_row = row
                    cur_xy = (float(row["x"]), float(row["y"]))
                    if prev_motion_xy is not None:
                        step_d = math.hypot(cur_xy[0] - prev_motion_xy[0], cur_xy[1] - prev_motion_xy[1])
                        if step_d <= 2.5:
                            total_path_m += step_d
                    prev_motion_xy = cur_xy
            if latest_row is None:
                time.sleep(0.05)
                continue

            rx = float(latest_row["x"])
            ry = float(latest_row["y"])
            rz = float(latest_row["z"])
            ryaw = float(latest_row["yaw"])
            latest_pose_xyyaw = (rx, ry, ryaw)
            restore_snapshot(engine, latest_row)
            cam = engine._cameras.get("front_camera")
            glass_mask = None
            if depth_noise != "none" and cam is not None and hasattr(cam, "render_with_glass_mask"):
                with engine._data_lock:
                    frame, glass_mask = cam.render_with_glass_mask(engine._data)
            else:
                frame = engine.get_camera_data()
                if depth_noise != "none" and cam is not None and hasattr(cam, "extract_glass_mask"):
                    with engine._data_lock:
                        glass_mask = cam.extract_glass_mask(engine._data)
            with report_lock:
                samples = int(state["samples"]) + 1
                state["samples"] = samples
                state["latest_sim_time_s"] = float(latest_row.get("sim_time_s", 0.0) or 0.0)
            if depth_noise != "none":
                depth_used, dstats = apply_depth_degradation(
                    frame.depth, frame.rgb, depth_noise, seed=samples, glass_mask=glass_mask,
                )
            else:
                depth_used = frame.depth
                valid_px = depth_used > 0.0
                dstats = {
                    "valid_fraction": float(np.mean(valid_px)),
                    "hole_fraction": float(np.mean(~valid_px)),
                    "edge_fraction": 0.0,
                }
            with report_lock:
                dsum: dict = state["depth_stats_sum"]  # type: ignore[assignment]
                for key in ("valid_fraction", "hole_fraction", "edge_fraction"):
                    dsum[key] = float(dsum[key]) + float(dstats.get(key, 0.0))
                if "glass_fraction" in dstats:
                    dsum["glass_fraction"] = float(dsum["glass_fraction"]) + float(dstats["glass_fraction"])
                    state["depth_stats_glass_n"] = int(state["depth_stats_glass_n"]) + 1

            raw_bgr = cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR)
            panel_bgr = _apply_panel_visual_fx(frame.rgb, frame.depth) if visual_fx else raw_bgr
            depth_color = colorize_depth_with_holes(depth_used, max_range=12.0)

            fx, fy, cx, cy = frame.intrinsics
            h, w = depth_used.shape
            intrinsics = CameraIntrinsics(fx=fx, fy=fy, cx=cx, cy=cy, width=w, height=h)
            map_from_camera = camera_optical_transform(engine._data, camera_id)
            now_ts = time.time()

            with report_lock:
                state["latest_depth_color"] = depth_color
                state["latest_fx_bgr"] = panel_bgr if visual_fx else None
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
                        video.write(np.ascontiguousarray(np.hstack([panel_bgr, panel])))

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
            if glass_mask is not None and hasattr(planner, "set_observation_glass_mask"):
                planner.set_observation_glass_mask(obs.sequence, glass_mask)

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

            planner_busy = (
                bool(getattr(planner, "_local_scout_pending", False))
                or bool(getattr(planner, "_fast_vision_pending", False))
                or (planner._verification is not None and not planner._verification.terminal)
            )
            if (
                fv_pool is not None
                and fv_client is not None
                and fv_future is None
                and not planner_busy
                and (now_mono - last_fv_probe_mono >= 2.0)
            ):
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

            if not goal_submitted and goal_seq_idx < len(instructions_list) and now_mono >= goal_settled_until:
                goal_submitted = True
                cur_instr = instructions_list[goal_seq_idx]
                cur_preset = presets_list[goal_seq_idx] if goal_seq_idx < len(presets_list) else ""
                owner_tag = "visual-explore" if len(instructions_list) == 1 else f"visual-explore-{goal_seq_idx}"
                cur_diag = planner.get_explore_diagnostics() if hasattr(planner, "get_explore_diagnostics") else {}
                cur_sim_t = float(latest_row.get("sim_time_s", 0.0) or 0.0)
                rem_goals = max(1, len(instructions_list) - goal_seq_idx)
                goal_sim_budget_s: float | None = None
                if len(instructions_list) > 1:
                    if explicit_per_goal_s is not None:
                        share = surplus_sim_bank_s / float(rem_goals) if rem_goals > 0 else 0.0
                        surplus_sim_bank_s = max(0.0, surplus_sim_bank_s - share)
                        goal_sim_budget_s = explicit_per_goal_s + share
                    elif total_sim_duration_s > 0.0:
                        avail_sim = max(15.0, total_sim_duration_s - cur_sim_t - 3.0)
                        goal_sim_budget_s = avail_sim / float(rem_goals)
                with report_lock:
                    state["target_3d"] = None
                    state["verification"] = None
                    if len(instructions_list) > 1:
                        state["found_verified"] = False
                    active_goal_meta = {
                        "index": goal_seq_idx,
                        "instruction": cur_instr,
                        "target_preset": cur_preset,
                        "owner_id": owner_tag,
                        "start_sim_time_s": cur_sim_t,
                        "goal_sim_budget_s": goal_sim_budget_s,
                        "goal_timeout_triggered": False,
                        "completed_recorded": False,
                        "start_wall_s": now_mono,
                        "start_xy": [round(rx, 3), round(ry, 3)],
                        "start_path_m": total_path_m,
                        "start_recollect": int(cur_diag.get("memory_recollection_hits") or 0),
                        "start_fv_calls": _read_fv_calls(planner),
                        "peak_fv_calls": _read_fv_calls(planner),
                        "start_vlm_calls": int(state["vlm_calls"]),
                        "start_steps": len(list(state["steps"])),  # type: ignore[arg-type]
                    }
                agent_terminal_captured = False
                if agent is not None:
                    logger.info(
                        "Submitting Agent instruction [%d/%d] %r with nav context (%s, %s)",
                        goal_seq_idx + 1,
                        len(instructions_list),
                        cur_instr,
                        obs_map_id,
                        obs_epoch,
                    )
                    agent.robot_pose._deliver(obs.robot_pose)
                    agent.scene_graph._deliver(obs.scene_graph)
                    agent.observation_image._deliver(obs.image)
                    agent.agent_instruction._deliver(cur_instr)
                    agent_run = agent._active_run
                else:
                    logger.info(
                        "Submitting instruction [%d/%d] %r with nav context (%s, %s)",
                        goal_seq_idx + 1,
                        len(instructions_list),
                        cur_instr,
                        obs_map_id,
                        obs_epoch,
                    )
                    planner.submit_owned_instruction(cur_instr, owner_tag)
                    cur_fv_now = _read_fv_calls(planner)
                    active_goal_meta["start_fv_calls"] = cur_fv_now
                    active_goal_meta["peak_fv_calls"] = cur_fv_now

            planner.observation._deliver(obs)
            if agent is not None:
                agent.robot_pose._deliver(obs.robot_pose)
                agent.scene_graph._deliver(obs.scene_graph)
                agent.observation_image._deliver(obs.image)

            if goal_submitted and active_goal_meta is not None:
                goal_done = False
                goal_ok = False
                if agent is not None and agent_run is not None:
                    _record_checkpoints(
                        completed_checkpoints,
                        agent_run.completed_targets,
                        {"x": rx, "y": ry, "z": rz, "yaw": ryaw, "sim_time_s": float(latest_row.get("sim_time_s", 0.0))},
                    )
                    recorded_completed = len(completed_checkpoints)
                    if agent_run.future is not None and agent_run.future.done() and not agent_terminal_captured:
                        agent_terminal_captured = True
                        goal_done = True
                        goal_ok = bool(agent_run.state == "done")
                        stats = _snapshot_agent_report(agent, agent_run, planner)
                        with report_lock:
                            state.update(stats)
                            state["completed_targets"] = list(completed_checkpoints)
                            state["found_verified"] = goal_ok
                        _save_world_outputs(root, planner, agent, latest_pose_xyyaw, list(completed_checkpoints))
                else:
                    owned = planner.owned_instruction_status(str(active_goal_meta["owner_id"]))
                    owned_state = str(owned.get("state") or "")
                    if owned.get("terminal") and owned.get("success"):
                        goal_done = True
                        goal_ok = True
                        if not active_goal_meta.get("completed_recorded"):
                            active_goal_meta["completed_recorded"] = True
                            with report_lock:
                                state["found_verified"] = True
                                if len(instructions_list) == 1 and state.get("completion_robot_xy") is None:
                                    state["completion_robot_xy"] = [round(rx, 3), round(ry, 3)]
                                    state["completion_sim_time_s"] = round(
                                        float(latest_row.get("sim_time_s", 0.0) or 0.0), 3
                                    )
                                confirmed = owned.get("confirmed_target")
                                if isinstance(confirmed, dict) and confirmed.get("position"):
                                    state["target_3d"] = [round(float(v), 3) for v in confirmed["position"]]
                    elif owned.get("terminal") and owned_state in {
                        "SEARCH_COVERAGE_EXHAUSTED",
                        "SEARCH_BUDGET_EXHAUSTED",
                        "SEARCH_NO_REACHABLE_VIEW",
                        "TARGET_SEARCH_EXHAUSTED",
                        "FAILED",
                        "ABORTED",
                    }:
                        if len(instructions_list) > 1:
                            goal_done = True
                            goal_ok = False
                        else:
                            single_goal_terminal = True
                cur_sim_now = float(latest_row.get("sim_time_s", 0.0) or 0.0)
                goal_sim_elapsed = max(0.0, cur_sim_now - float(active_goal_meta["start_sim_time_s"]))
                goal_budget = active_goal_meta.get("goal_sim_budget_s")
                timeout_phase = ""
                cur_fv_sample = _read_fv_calls(planner)
                active_goal_meta["peak_fv_calls"] = max(int(active_goal_meta.get("peak_fv_calls") or 0), cur_fv_sample)
                with report_lock:
                    state["peak_fv_calls"] = max(int(state.get("peak_fv_calls") or 0), cur_fv_sample)
                if (
                    not goal_done
                    and len(instructions_list) > 1
                    and goal_seq_idx + 1 < len(instructions_list)
                    and goal_budget is not None
                    and goal_sim_elapsed >= float(goal_budget)
                ):
                    active_goal_meta["goal_timeout_triggered"] = True
                    timeout_phase = "GOAL_TIMEOUT"
                    if agent is None:
                        planner.cancel_owned_instruction(
                            str(active_goal_meta["owner_id"]), reason="goat_per_goal_timeout",
                        )
                    goal_done = True
                    goal_ok = False
                    logger.warning(
                        "GOAT goal [%d/%d] exceeded sim budget (%.1fs >= %.1fs); advancing to next goal",
                        goal_seq_idx + 1,
                        len(instructions_list),
                        goal_sim_elapsed,
                        float(goal_budget),
                    )
                if not active_goal_meta.get("completed_recorded") or goal_done:
                    with report_lock:
                        ver = planner._verification
                        if ver is not None:
                            state["verification"] = ver.to_dict()
                        if planner._active_goal is not None and planner._active_goal.target is not None:
                            state["target_3d"] = [round(v, 3) for v in planner._active_goal.target.position]
                        try:
                            vs_snap = json.loads(planner.get_planner_status()).get("visual_search")
                            merged_vs = _merge_visual_search_snapshot(
                                state, vs_snap, int(state.get("peak_fv_calls") or 0),
                            )
                            if merged_vs is not None:
                                state["visual_search"] = merged_vs
                        except Exception:
                            pass
                if hasattr(planner, "get_explore_diagnostics"):
                    try:
                        _snapshot_explore_diagnostics(planner, state)
                    except Exception:
                        pass
                if goal_done and (len(instructions_list) > 1 or goal_seq_idx + 1 < len(instructions_list)):
                    if goal_budget is not None and not timeout_phase:
                        surplus_sim_bank_s += max(0.0, float(goal_budget) - goal_sim_elapsed)
                    end_diag = planner.get_explore_diagnostics() if hasattr(planner, "get_explore_diagnostics") else {}
                    with report_lock:
                        tpos = state.get("target_3d")
                        end_fv_calls = max(
                            _read_fv_calls(planner),
                            int(active_goal_meta.get("peak_fv_calls") or 0),
                        )
                        _record_goat_goal_outcome(
                            state,
                            active_goal_meta,
                            found_verified=goal_ok,
                            final_xy=(rx, ry),
                            total_path_m=total_path_m,
                            sim_time_s=cur_sim_now,
                            end_recollect=int(end_diag.get("memory_recollection_hits") or 0),
                            last_reason=str(getattr(planner, "_last_visual_search_reason", "") or ""),
                            target_pos=list(tpos) if isinstance(tpos, (list, tuple)) else None,  # type: ignore[arg-type]
                            end_fv_calls=end_fv_calls,
                            phase_override=timeout_phase,
                        )
                        if goal_seq_idx + 1 >= len(instructions_list):
                            all_goals = list(state.get("goat_goals") or [])  # type: ignore[arg-type]
                            state["found_verified"] = bool(all_goals) and all(bool(g.get("found_verified")) for g in all_goals)
                    active_goal_meta = None
                    goal_seq_idx += 1
                    goal_submitted = False
                    goal_settled_until = now_mono + 0.8
            if done_marker_at is None:
                all_done = (
                    (len(instructions_list) > 1 and goal_seq_idx >= len(instructions_list))
                    or (
                        len(instructions_list) == 1
                        and (bool(state.get("found_verified")) or single_goal_terminal or agent_terminal_captured)
                    )
                )
                if all_done:
                    done_marker_at = time.monotonic() + 0.4
            time.sleep(0.05)
        else:
            if ready_to_load or not (root / "rgbd-explore.stop").exists():
                error = "visual_explore_worker_timeout"
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        def _mark_io_closed() -> None:
            nonlocal io_closed
            io_closed = True

        _finalize_worker_teardown(
            root=root,
            report_lock=report_lock,
            io_lock=io_lock,
            state=state,
            planner=planner,
            agent=agent,
            agent_run=agent_run,
            latest_pose_xyyaw=latest_pose_xyyaw,
            completed_checkpoints=completed_checkpoints,
            fv_pool=fv_pool,
            reader=reader,
            system=system,
            engine=engine,
            video=video,
            trace_log=trace_log,
            mark_io_closed=_mark_io_closed,
            instruction=args.instruction,
            agent_mode=agent_mode,
            vlm_backend=args.vlm_backend,
            depth_noise=depth_noise,
            visual_fx=visual_fx,
            error=error,
            active_goal_meta=active_goal_meta if len(instructions_list) > 1 else None,
            total_path_m=total_path_m,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--phase-dir", required=True)
    parser.add_argument("--control-binary", default="")
    parser.add_argument("--domain-id", type=int, required=True)
    parser.add_argument("--instruction", default="找到橙色集装箱")
    parser.add_argument("--instructions", default="", help="Semicolon-separated GOAT multi-goal instructions.")
    parser.add_argument("--target-presets", default="", help="Comma-separated target presets.")
    parser.add_argument("--vlm-backend", default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--depth-noise", choices=DEPTH_NOISE_PROFILES, default=None)
    parser.add_argument("--visual-fx", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--timeout-s", type=float, default=480.0)
    parser.add_argument("--duration-s", type=float, default=0.0)
    parser.add_argument("--per-goal-timeout-s", type=float, default=None)
    parser.add_argument("--max-vlm-calls", type=int, default=28)
    parser.add_argument("--streaming", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--fast-vision-url", default="")
    parser.add_argument("--vla-policy-url", default="")
    parser.add_argument("--recheck-s", type=float, default=4.5)
    parser.add_argument("--agent-mode", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--agent-max-steps", type=int, default=14)
    parser.add_argument("--approach-distance", type=float, default=1.5)
    run(parser.parse_args())
