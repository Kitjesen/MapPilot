"""AI2-THOR / ProcTHOR-10K closed-loop ObjectNav benchmark runner for LingTu."""

from __future__ import annotations

import argparse
import json
import logging
import math
import random
import re
import threading
import time
from collections.abc import Mapping
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2
import numpy as np

from decision.llm.client import LLMClientBase, LLMConfig
from decision.modules.llm import LLMModule
from decision.modules.semantic_planner import SemanticPlannerModule
from decision.semantic_navigation.visual_grounding import (
    project_target_to_bbox,
    project_visual_point_to_target,
)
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
    ObjectNavEvaluator,
    OnlineDepthMap,
    ai2thor_intrinsics,
    ai2thor_map_from_camera,
    match_object_type,
    unity_to_map,
    unity_yaw_to_map,
)

logger = logging.getLogger("sim.evaluation.ai2thor.runner")

_DEFAULT_CATEGORIES = "Bed,Chair,Sofa,Toilet,Television,HousePlant"


class _FastVisionPlannerClient(LLMClientBase):
    """Zero-cloud-call local planner adapter backed by SigLIP2 frontier values and crop verify."""

    is_fast_vision_local = True

    def __init__(self) -> None:
        super().__init__(LLMConfig(backend="fast_vision", model="fast-vision:siglip2"))

    @property
    def supports_vision(self) -> bool:
        return True

    def is_available(self) -> bool:
        return True

    async def chat(self, messages: list[dict[str, Any]], temperature: float | None = None, **kwargs: Any) -> str:
        del temperature, kwargs
        text_parts: list[str] = []
        for msg in messages:
            content = msg.get("content", "")
            if isinstance(content, str):
                text_parts.append(content)
            elif isinstance(content, list):
                for part in content:
                    if isinstance(part, dict) and part.get("type") == "text":
                        text_parts.append(str(part.get("text", "")))
        joined = "\n".join(text_parts)
        if "verdict" in joined.lower() and "target_id" in joined.lower():
            m_tid = re.search(r'"target_id"\s*:\s*"([^"]+)"', joined)
            tid = m_tid.group(1) if m_tid else "fv-target"
            return json.dumps({
                "target_id": tid,
                "verdict": "uncertain",
                "reason": "fast_vision_crop_inconclusive",
            })
        labels = re.findall(r"^([A-F]):\s", joined, re.M)
        if not labels:
            labels = re.findall(r"\b([A-Z])\s*[:(]", joined)
        cand = labels[0] if labels else "A"
        return json.dumps({
            "scene": "fast_vision_local",
            "target_visible": False,
            "confidence": "low",
            "object_point": None,
            "candidate_id": cand,
            "candidate_scores": {cand: 8},
            "reason": f"fast_vision semantic+geometric frontier {cand}",
        })


class _MockVisionClient(LLMClientBase):
    """Deterministic vision stub exercising the full SoM visual search loop without network calls."""

    def __init__(self) -> None:
        super().__init__(LLMConfig(backend="mock", model="mock-vision"))
        self._pick_idx = 0

    @property
    def supports_vision(self) -> bool:
        return True

    def is_available(self) -> bool:
        return True

    async def chat(self, messages: list[dict[str, Any]], temperature: float | None = None, **kwargs: Any) -> str:
        del temperature, kwargs
        text_parts: list[str] = []
        for msg in messages:
            content = msg.get("content", "")
            if isinstance(content, str):
                text_parts.append(content)
            elif isinstance(content, list):
                for part in content:
                    if isinstance(part, dict) and part.get("type") == "text":
                        text_parts.append(str(part.get("text", "")))
        joined = "\n".join(text_parts)
        if "verdict" in joined.lower() and "target_id" in joined.lower():
            return json.dumps({"target_id": "mock-target", "verdict": "uncertain", "reason": "mock verification"})
        labels = re.findall(r"\b([A-Z])\s*[:(]", joined)
        cand = labels[self._pick_idx % len(labels)] if labels else "A"
        self._pick_idx += 1
        return json.dumps({
            "scene": "indoor room",
            "target_visible": False,
            "confidence": "low",
            "object_point": None,
            "candidate_id": cand,
            "candidate_scores": {cand: 8},
            "reason": f"mock explore {cand}",
        })


def _iter_house_objects(house: dict[str, Any]) -> list[dict[str, Any]]:
    found: list[dict[str, Any]] = []
    stack = list(house.get("objects", []))
    while stack:
        obj = stack.pop()
        if isinstance(obj, dict):
            found.append(obj)
            stack.extend(obj.get("children") or [])
    return found


def _find_target_room(house: Mapping[str, Any], category: str) -> str:
    """Return lowercase roomType containing a matching target object, or '' if unavailable."""
    rooms = house.get("rooms") or []
    objs = _iter_house_objects(dict(house))
    matches = [o for o in objs if match_object_type(str(o.get("id", "")).split("|")[0], category)]
    for obj in matches:
        pos = obj.get("position")
        if not isinstance(pos, dict):
            continue
        px, pz = float(pos["x"]), float(pos["z"])
        for room in rooms:
            poly = room.get("floorPolygon") or []
            if len(poly) < 3:
                continue
            inside = False
            j = len(poly) - 1
            for i, pt in enumerate(poly):
                xi, zi = float(pt["x"]), float(pt["z"])
                xj, zj = float(poly[j]["x"]), float(poly[j]["z"])
                if ((zi > pz) != (zj > pz)) and (px < (xj - xi) * (pz - zi) / ((zj - zi) or 1e-9) + xi):
                    inside = not inside
                j = i
            if inside:
                rtype = str(room.get("roomType") or "").strip()
                spaced = re.sub(r"([a-z0-9])([A-Z])", r"\1 \2", rtype)
                return spaced.lower()
    return ""


def _select_procthor_episodes(
    houses: Any,
    categories: list[str],
    num_episodes: int,
    seed: int,
    house_indices: list[int] | None,
    min_dist_m: float = 0.0,
) -> list[tuple[int, str, dict[str, Any]]]:
    total = len(houses)
    if house_indices:
        order = [idx for idx in house_indices if 0 <= idx < total]
    else:
        order = list(range(total))
        random.Random(seed).shuffle(order)

    req_dist = max(2.5, float(min_dist_m))
    selected: list[tuple[int, str, dict[str, Any]]] = []
    cat_offset = 0
    for idx in order:
        house = houses[idx]
        if len(house.get("rooms", [])) < 3:
            continue
        agent_pos = (house.get("metadata") or {}).get("agent", {}).get("position")
        if not isinstance(agent_pos, dict):
            continue
        objs = _iter_house_objects(house)
        chosen_cat = ""
        for shift in range(len(categories)):
            cat = categories[(cat_offset + shift) % len(categories)]
            matches = [o for o in objs if match_object_type(str(o.get("id", "")).split("|")[0], cat)]
            for o in matches:
                pos = o.get("position")
                if isinstance(pos, dict) and math.hypot(float(pos["x"]) - float(agent_pos["x"]), float(pos["z"]) - float(agent_pos["z"])) >= req_dist:
                    chosen_cat = cat
                    break
            if chosen_cat:
                break
        if chosen_cat:
            selected.append((idx, chosen_cat, house))
            cat_offset += 1
            if len(selected) >= max(num_episodes * 2, num_episodes + 2):
                break
    return selected


def _aabb_clamped_error(pt: tuple[float, float, float], aabb: dict[str, Any]) -> float:
    c = aabb.get("center") or {}
    s = aabb.get("size") or {}
    cx, cy, cz = unity_to_map(c)
    hx, hy, hz = 0.5 * float(s.get("z", 0.0)), 0.5 * float(s.get("x", 0.0)), 0.5 * float(s.get("y", 0.0))
    px = max(cx - hx, min(cx + hx, pt[0]))
    py = max(cy - hy, min(cy + hy, pt[1]))
    pz = max(cz - hz, min(cz + hz, pt[2]))
    return math.dist(pt, (px, py, pz))


def _run_projection_self_check(ev: Any, width: int, height: int, fov_deg: float) -> dict[str, Any]:
    intrinsics = ai2thor_intrinsics(width, height, fov_deg)
    agent = ev.metadata["agent"]
    mat = ai2thor_map_from_camera(ev.metadata["cameraPosition"], agent["rotation"]["y"], agent["cameraHorizon"])
    depth_f32 = np.asarray(ev.depth_frame, dtype=np.float32)
    det_2d = ev.instance_detections2D or {}
    errors: list[dict[str, Any]] = []
    for obj in ev.metadata.get("objects", []):
        oid = str(obj.get("objectId", ""))
        if oid not in det_2d:
            continue
        x1, y1, x2, y2 = [float(v) for v in det_2d[oid]]
        if (x2 - x1) < 20.0 or (y2 - y1) < 20.0:
            continue
        aabb = obj.get("axisAlignedBoundingBox") or {}
        center = aabb.get("center")
        if not isinstance(center, dict):
            continue
        map_center = unity_to_map(center)
        proj_bbox = project_target_to_bbox(map_center, mat, intrinsics, half_extent_m=0.35)
        u_norm = 0.5 * (x1 + x2) / max(1, width - 1) * 1000.0
        v_norm = 0.5 * (y1 + y2) / max(1, height - 1) * 1000.0
        grounded = project_visual_point_to_target(
            u_norm,
            v_norm,
            depth_f32,
            intrinsics,
            mat,
            object_id=oid,
            label=str(obj.get("objectType", "")),
            min_depth=0.25,
            max_depth=18.0,
            min_z=None,
            max_z=None,
        )
        if grounded is None or proj_bbox is None:
            continue
        surf_err = _aabb_clamped_error(grounded[0].position, aabb)
        errors.append({"object": obj.get("objectType"), "surface_err_m": round(surf_err, 4)})
        if len(errors) >= 8:
            break
    vals = [e["surface_err_m"] for e in errors]
    median_err = float(np.median(vals)) if vals else None
    return {"checked": len(errors), "median_surface_err_m": round(median_err, 4) if median_err is not None else None, "samples": errors}


def _make_storyboard(frame_paths: list[Path], out_path: Path, max_tiles: int = 8) -> None:
    if not frame_paths:
        return
    if len(frame_paths) > max_tiles:
        idxs = np.linspace(0, len(frame_paths) - 1, max_tiles, dtype=int)
        chosen = [frame_paths[i] for i in idxs]
    else:
        chosen = list(frame_paths)
    imgs = [cv2.imread(str(p)) for p in chosen]
    imgs = [im for im in imgs if im is not None]
    if not imgs:
        return
    cols = 2 if len(imgs) > 1 else 1
    rows = (len(imgs) + cols - 1) // cols
    th, tw = 300, 600
    blank = np.full((th, tw, 3), 18, dtype=np.uint8)
    grid_rows = []
    for r in range(rows):
        row_tiles = []
        for c in range(cols):
            idx = r * cols + c
            tile = cv2.resize(imgs[idx], (tw, th)) if idx < len(imgs) else blank
            row_tiles.append(tile)
        grid_rows.append(np.hstack(row_tiles))
    cv2.imwrite(str(out_path), np.vstack(grid_rows))


_PRETTY_OVERRIDES = {
    "HousePlant": "houseplant",
    "Television": "television",
    "Fridge": "refrigerator",
    "TVStand": "tv stand",
    "ArmChair": "armchair",
    "CounterTop": "countertop",
}


def _pretty_target_name(category: str) -> str:
    if category in _PRETTY_OVERRIDES:
        return _PRETTY_OVERRIDES[category]
    spaced = re.sub(r"([a-z0-9])([A-Z])", r"\1 \2", str(category or ""))
    spaced = re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1 \2", spaced)
    return " ".join(spaced.split()).lower()


def _render_step_panel(
    som_bgr: np.ndarray,
    depth_map: OnlineDepthMap,
    robot_xy: tuple[float, float],
    robot_yaw: float,
    path: list[tuple[float, float]],
    goal_xy: tuple[float, float] | None,
    lines: list[str],
) -> np.ndarray:
    h, _ = som_bgr.shape[:2]
    map_img = depth_map.render_map_bgr(robot_xy, robot_yaw, path=path, goal_xy=goal_xy, size=320)
    hdr_h = max(120, h - 320)
    hdr = np.full((hdr_h, 320, 3), 22, dtype=np.uint8)
    for idx, line in enumerate(lines[:7]):
        cv2.putText(hdr, line[:42], (8, 22 + idx * 20), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 236, 242), 1)
    side = np.vstack([hdr, map_img])
    if side.shape[0] != h:
        side = cv2.resize(side, (320, h))
    return np.hstack([som_bgr, side])


def _frame_is_valid(ev: Any) -> bool:
    """Return True only when rendered RGB has variance and depth is finite and positive."""
    if ev.frame is None:
        return False
    if float(np.asarray(ev.frame).std()) < 1.0:
        return False
    if ev.depth_frame is None:
        return False
    df = np.asarray(ev.depth_frame, dtype=np.float32)
    return bool(df.size > 0 and np.isfinite(df).all() and float(df.max()) > 0.05)


def _wait_planner_settle(planner: Any, *, timeout_s: float = 5.0) -> None:
    """Block until in-flight planner observation, search, or verification threads settle."""
    end = time.monotonic() + max(0.0, float(timeout_s))
    while time.monotonic() < end:
        search = getattr(planner, "_search", None)
        ver = getattr(planner, "_verification", None)
        busy = (
            getattr(planner, "_pending_observation", None) is not None
            or bool(getattr(planner, "_visual_search_preparing", False))
            or getattr(planner, "_visual_search_pending", None) is not None
            or (search is not None and bool(getattr(search, "pending", False)))
            or (ver is not None and not getattr(ver, "terminal", True) and bool(getattr(ver, "request_id", "")))
            or bool(getattr(planner, "_fast_vision_pending", False))
        )
        if not busy:
            return
        time.sleep(0.005)


def _finish_stationary_verify(
    planner: Any,
    owner_id: str,
    commands: Any,
    deliver_obs: Any,
    *,
    settle_timeout_s: float,
    deadline: float,
    max_ticks: int = 6,
) -> dict[str, Any]:
    """Finish an already-started stationary VERIFYING_TARGET check without moving."""
    owned = planner.owned_instruction_status(owner_id)
    for _ in range(max(0, int(max_ticks))):
        if owned.get("terminal") or owned.get("state") != "VERIFYING_TARGET" or time.monotonic() >= deadline:
            break
        with commands._lock:
            has_motion = commands.active_goal is not None
        if has_motion:
            break
        time.sleep(0.02)
        deliver_obs()
        _wait_planner_settle(planner, timeout_s=min(settle_timeout_s, max(0.0, deadline - time.monotonic())))
        owned = planner.owned_instruction_status(owner_id)
    return owned


def _run_episode(
    ctrl: Any,
    scene: Any,
    category: str,
    episode_dir: Path,
    args: argparse.Namespace,
    fov_deg: float = 79.0,
) -> dict[str, Any]:
    ev = ctrl.reset(scene=scene)
    if float(ev.metadata["agent"].get("cameraHorizon", 0.0)) > 15.0:
        up_ev = ctrl.step(action="LookUp")
        if up_ev.metadata.get("lastActionSuccess"):
            ev = up_ev
    if not _frame_is_valid(ev):
        return {"skipped": True, "corrupt_frame": True, "reason": "corrupt_unity_frame"}

    rp = ctrl.step(action="GetReachablePositions").metadata.get("actionReturn") or []
    start_unity = dict(ev.metadata["agent"]["position"])
    evaluator = ObjectNavEvaluator(rp, ev.metadata.get("objects") or [], category, start_unity)
    if evaluator.l_star_1_5 == float("inf"):
        return {"skipped": True, "reason": "unreachable_target"}
    if float(getattr(args, "min_geodesic_m", 0.0) or 0.0) > 0.0 and evaluator.l_star_1_5 < float(args.min_geodesic_m):
        return {"skipped": True, "reason": "below_min_geodesic"}
    episode_dir.mkdir(parents=True, exist_ok=True)

    proj_check = None
    if args.self_check_projection:
        proj_check = _run_projection_self_check(ev, 640, 480, fov_deg)
        logger.info("Projection self-check: %s", proj_check)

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
    if args.vlm_backend == "fast_vision":
        vlm_model = "fast-vision:siglip2"
    else:
        vlm_model = args.vlm_model.strip() or ("kimi-k3.1-pro-highspeed" if args.vlm_backend == "kimi" else "mock")
    session_id = f"ai2thor-{episode_dir.name}"
    owner_id = f"objnav-{episode_dir.name}"
    room_hint = _find_target_room(scene, category) if getattr(args, "room_conditioned", False) and isinstance(scene, Mapping) else ""
    base_name = _pretty_target_name(category)
    instruction = f"find the {base_name} in the {room_hint}" if room_hint else f"find the {base_name}"

    trace_path = episode_dir / "trace.jsonl"
    step_frames: list[Path] = []
    vlm_latencies: list[float] = []
    status_text = "INIT"
    vlm_calls = 0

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
                f"Target: {category} | Step {step_idx}",
                f"State: {status_text}",
                f"VLM: vis={decision.target_visible} conf={decision.confidence}",
                f"Cand: {decision.candidate_id or '-'} | {info['latency_ms']:.0f}ms",
                f"Reason: {decision.reason[:38]}",
                f"3D: {tuple(round(x, 2) for x in target.position) if target else '-'}",
            ],
        )
        out_img = episode_dir / f"step_{step_idx:02d}_som.png"
        cv2.imwrite(str(out_img), panel)
        step_frames.append(out_img)
        with trace_path.open("a", encoding="utf-8") as fh:
            fh.write(json.dumps({
                "step": step_idx,
                "midroute": bool(info["midroute"]),
                "target_visible": bool(decision.target_visible),
                "confidence": decision.confidence,
                "candidate_id": decision.candidate_id,
                "latency_ms": round(float(info["latency_ms"]), 1),
                "reason": decision.reason,
                "target_3d": [round(x, 3) for x in target.position] if target else None,
            }, ensure_ascii=False) + "\n")

    fv_client = (
        FastVisionClient(args.fast_vision_url, timeout_s=5.0, local_lan=True)
        if str(args.fast_vision_url or "").strip()
        else None
    )
    if args.vlm_backend == "fast_vision" and fv_client is None:
        raise RuntimeError("--fast-vision-url is required with --vlm-backend fast_vision")
    planner_llm_backend = "mock" if args.vlm_backend == "fast_vision" else args.vlm_backend
    recheck_s = 60.0 if args.vlm_backend == "fast_vision" else (12.0 if fv_client is not None else 4.0)
    system = (
        HostBuilder()
        .add(commands)
        .add(GoalService, command_module="nav.commands", product_session_id=session_id)
        .add(LLMModule, backend=planner_llm_backend, model=vlm_model, timeout_sec=60.0)
        .add(
            SemanticPlannerModule,
            map_query=SimpleNamespace(),
            product_session_id=session_id,
            approach_distance=float(args.approach_distance),
            verification_timeout_s=90.0,
            max_frontiers=25,
            llm_backend=planner_llm_backend,
            llm_model=vlm_model,
            llm_timeout_sec=60.0,
            visual_search=True,
            allow_live_mapless=True,
            visual_search_timeout_s=60.0,
            visual_search_recheck_s=recheck_s,
            visual_search_step_callback=on_visual_step,
            streaming_visual_search=bool(args.streaming),
            visual_search_prefetch_m=1.2,
            fast_vision_url=str(args.fast_vision_url or ""),
            fast_vision_verify_only=True,
            fast_vision_local=True,
            verification_min_interval_s=0.05,
            max_visual_candidates=10,
            scene_graph_max_age_s=5.0,
        )
        .wire("SemanticPlannerModule", "nav_command", "nav.goals", "goal_command")
        .wire("nav.goals", "goal_status", "SemanticPlannerModule", "goal_status")
        .wire("nav.goals", "task_status", "SemanticPlannerModule", "navigation_goal_status")
        .wire("SemanticPlannerModule", "llm_request", "LLMModule", "request")
        .wire("LLMModule", "response", "SemanticPlannerModule", "llm_response")
        .build()
    )

    planner: SemanticPlannerModule = system.get_module("SemanticPlannerModule")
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
    fv_latencies: list[float] = []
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

    def make_obs(cur_ev: Any, *, update_value: bool = False) -> tuple[SemanticObservation, Any]:
        nonlocal obs_seq
        obs_seq += 1
        rx, ry, rz, ryaw = update_pose_from_ev(cur_ev)
        ag = cur_ev.metadata["agent"]
        mat = ai2thor_map_from_camera(cur_ev.metadata["cameraPosition"], ag["rotation"]["y"], ag["cameraHorizon"])
        depth_f32 = np.asarray(cur_ev.depth_frame, dtype=np.float32)
        depth_map.integrate_depth(depth_f32, intrinsics, mat, (rx, ry), max_range=5.5)
        raw_bgr = cv2.cvtColor(cur_ev.frame, cv2.COLOR_RGB2BGR)
        fv_out = None
        if update_value and fv_client is not None:
            fv_out, values_lcr = fv_client.detect_and_value(raw_bgr, instruction)
            if fv_out is not None and fv_out.latency_ms > 0.0:
                fv_latencies.append(float(fv_out.latency_ms))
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
        if fv_out is not None and fv_out.target_visible:
            planner.ingest_fast_vision_hit(obs_msg, fv_out, allow_lock=True)

    t0 = time.monotonic()
    owned: dict[str, Any] = {}
    fv_verify_hits = 0
    try:
        system.start()
        if args.vlm_backend == "mock":
            llm_mod._client = _MockVisionClient()
        elif args.vlm_backend == "fast_vision":
            llm_mod._client = _FastVisionPlannerClient()
        if fv_client is not None:
            aff = fv_client.room_prior(instruction)
            if aff:
                planner.set_room_affinity(instruction, aff)
        nav_state = NavigationState(boot_id="ai2thor-nav", sequence=1, map_id="", map_content_epoch=0, frame_id="map", ts=time.time())
        goals.navigation_state._deliver(nav_state)
        planner.navigation_state._deliver(nav_state)

        scan_obs: list[tuple[SemanticObservation, Any]] = []
        scan_hits: list[tuple[SemanticObservation, Any]] = []
        if args.scan_360:
            for _scan_idx in range(12):
                obs_msg, fv_out = make_obs(ev, update_value=True)
                scan_obs.append((obs_msg, fv_out))
                if fv_out is not None and fv_out.target_visible:
                    scan_hits.append((obs_msg, fv_out))
                ev = ctrl.step(action="RotateRight", degrees=30.0)
                scan_steps += 1

        settle_timeout_s = 30.0 if args.vlm_backend == "kimi" else 5.0
        planner.submit_owned_instruction(instruction, owner_id)
        for obs_s, out_s in scan_obs:
            planner.record_view_snapshot(obs_s, landmarks=out_s.landmarks if out_s is not None else ())
        build_and_deliver_obs(ev, update_value=False)
        _wait_planner_settle(planner, timeout_s=settle_timeout_s)
        if scan_hits:
            for obs_h, out_h in scan_hits:
                if planner.ingest_fast_vision_hit(obs_h, out_h, allow_lock=True):
                    break
            _wait_planner_settle(planner, timeout_s=settle_timeout_s)

        deadline = t0 + float(args.timeout_s)
        while time.monotonic() < deadline and physical_steps < int(args.max_steps):
            owned = planner.owned_instruction_status(owner_id)
            if owned.get("terminal"):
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
                evaluator.track_pose(ev.metadata["agent"]["position"])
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
                time.sleep(0.02)
                build_and_deliver_obs(ev, update_value=False)
                _wait_planner_settle(planner, timeout_s=min(settle_timeout_s, max(0.0, deadline - time.monotonic())))

        owned = _finish_stationary_verify(
            planner,
            owner_id,
            commands,
            lambda: build_and_deliver_obs(ev, update_value=False),
            settle_timeout_s=settle_timeout_s,
            deadline=deadline,
        )
        fv_verify_hits = int(getattr(planner, "_fast_vision_verify_hits", 0))
    finally:
        try:
            system.stop()
        except Exception:
            pass

    _rx, _ry, _, _ryaw = update_pose_from_ev(ev)
    final_bgr = cv2.cvtColor(ev.frame, cv2.COLOR_RGB2BGR)
    final_panel = _render_step_panel(
        final_bgr,
        depth_map,
        (_rx, _ry),
        _ryaw,
        stepper.latest_path,
        (float(commands.active_goal["x"]), float(commands.active_goal["y"])) if commands.active_goal else None,
        [
            f"Target: {category} | Final ({physical_steps} steps)",
            f"State: {owned.get('state', status_text)}",
            f"Found: {bool(owned.get('terminal') and owned.get('success'))}",
            f"Path: {path_length_m:.2f}m | Collisions: {collisions}",
            f"VLM calls: {vlm_calls}",
        ],
    )
    final_img = episode_dir / "step_99_final.png"
    cv2.imwrite(str(final_img), final_panel)
    if not step_frames or len(step_frames) == 1:
        step_frames.append(final_img)
    _make_storyboard(step_frames, episode_dir / "storyboard.png")
    found_verified = bool(owned.get("terminal") and owned.get("success"))
    scored = evaluator.score_episode(
        found_verified=found_verified,
        final_pos_unity=ev.metadata["agent"]["position"],
        path_length_m=path_length_m,
        instance_detections_2d=ev.instance_detections2D,
    )
    return {
        "skipped": False,
        "episode": episode_dir.name,
        "category": category,
        "instruction": instruction,
        "state": owned.get("state", status_text),
        "found_verified": found_verified,
        "scan_steps": scan_steps,
        "physical_steps": physical_steps,
        "collisions": collisions,
        "vlm_calls": vlm_calls,
        "avg_vlm_latency_ms": round(float(np.mean(vlm_latencies)), 1) if vlm_latencies else 0.0,
        "avg_fv_latency_ms": round(float(np.mean(fv_latencies)), 1) if fv_latencies else 0.0,
        "fast_vision_verify_hits": fv_verify_hits,
        "elapsed_s": round(time.monotonic() - t0, 2),
        "projection_self_check": proj_check,
        **scored,
    }


def _build_controller(scene: Any, platform_mode: str) -> Any:
    from ai2thor.controller import Controller

    kw: dict[str, Any] = {}
    if platform_mode == "cloud":
        from ai2thor.platform import CloudRendering
        kw["platform"] = CloudRendering
    for attempt in range(2):
        try:
            return Controller(
                scene=scene,
                agentMode="locobot",
                width=640,
                height=480,
                fieldOfView=79,
                gridSize=0.25,
                snapToGrid=False,
                rotateStepDegrees=30,
                visibilityDistance=1.5,
                renderDepthImage=True,
                renderInstanceSegmentation=True,
                **kw,
            )
        except TimeoutError:
            if attempt == 1:
                raise
            logger.warning("AI2-THOR Controller init timed out; retrying once")
            time.sleep(2.0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("procthor", "ithor"), default="procthor")
    parser.add_argument("--split", default="val")
    parser.add_argument("--num-episodes", type=int, default=5)
    parser.add_argument("--house-indices", default="")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--categories", default=_DEFAULT_CATEGORIES)
    parser.add_argument("--vlm-backend", choices=("kimi", "mock", "fast_vision"), default="kimi")
    parser.add_argument("--vlm-model", default="")
    parser.add_argument("--platform", choices=("auto", "linux64", "cloud"), default="auto")
    parser.add_argument("--max-steps", type=int, default=160)
    parser.add_argument("--timeout-s", type=float, default=360.0)
    parser.add_argument("--approach-distance", type=float, default=0.72)
    parser.add_argument("--min-geodesic-m", type=float, default=0.0)
    parser.add_argument("--room-conditioned", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--fast-vision-url", default="")
    parser.add_argument("--scan-360", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--streaming", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--self-check-projection", action="store_true")
    parser.add_argument("--recycle-every", type=int, default=8)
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
        pool = _select_procthor_episodes(
            houses, cats, args.num_episodes, args.seed, h_indices, min_dist_m=args.min_geodesic_m
        )
    else:
        pool = [(i, cats[i % len(cats)], f"FloorPlan{i + 1}") for i in range(max(args.num_episodes * 2, len(cats)))]

    if not pool:
        raise RuntimeError("No matching benchmark episodes found")

    ctrl = _build_controller(pool[0][2], args.platform)
    resets_on_ctrl = 0
    results: list[dict[str, Any]] = []
    try:
        for h_idx, cat, scene in pool:
            if len(results) >= args.num_episodes:
                break
            if args.recycle_every > 0 and resets_on_ctrl >= args.recycle_every:
                try:
                    ctrl.stop()
                except Exception:
                    pass
                ctrl = _build_controller(scene, args.platform)
                resets_on_ctrl = 0
            ep_name = f"ep_{len(results):02d}_house_{h_idx}_{cat}"
            res = _run_episode(ctrl, scene, cat, args.output_dir / ep_name, args)
            resets_on_ctrl += 1
            if res.get("corrupt_frame"):
                logger.warning("Corrupt Unity frame on %s; recycling Controller once", ep_name)
                try:
                    ctrl.stop()
                except Exception:
                    pass
                ctrl = _build_controller(scene, args.platform)
                res = _run_episode(ctrl, scene, cat, args.output_dir / ep_name, args)
                resets_on_ctrl = 1
            if not res.get("skipped"):
                results.append(res)
                logger.info("Finished %s: %s", ep_name, res)
                with (args.output_dir / "results.jsonl").open("a", encoding="utf-8") as rfh:
                    rfh.write(json.dumps(res, ensure_ascii=False) + "\n")
    finally:
        try:
            ctrl.stop()
        except Exception:
            pass

    n = len(results)
    final_dists = [float(r["final_dist_to_target_m"]) for r in results if r.get("final_dist_to_target_m") is not None]
    false_stops = sum(1 for r in results if r.get("found_verified") and not r.get("success_1_5m"))
    default_model = (
        "fast-vision:siglip2"
        if args.vlm_backend == "fast_vision"
        else ("kimi-k3.1-pro-highspeed" if args.vlm_backend == "kimi" else "mock")
    )
    summary = {
        "suite": args.suite,
        "split": args.split,
        "vlm_backend": args.vlm_backend,
        "vlm_model": args.vlm_model or default_model,
        "episodes": n,
        "sr_1_5m": round(sum(1 for r in results if r["success_1_5m"]) / max(1, n), 4),
        "sr_1_0m": round(sum(1 for r in results if r["success_1_0m"]) / max(1, n), 4),
        "osr_1_5m": round(sum(1 for r in results if r.get("oracle_success_1_5m")) / max(1, n), 4),
        "spl_1_5m": round(sum(r["spl_1_5m"] for r in results) / max(1, n), 4),
        "spl_1_0m": round(sum(r["spl_1_0m"] for r in results) / max(1, n), 4),
        "avg_ne_m": round(sum(final_dists) / len(final_dists), 3) if final_dists else None,
        "false_stop_rate": round(false_stops / max(1, n), 4),
        "avg_steps": round(sum(r["physical_steps"] for r in results) / max(1, n), 2),
        "avg_path_m": round(sum(r["path_length_m"] for r in results) / max(1, n), 2),
        "avg_vlm_calls": round(sum(r["vlm_calls"] for r in results) / max(1, n), 2),
        "avg_fv_latency_ms": round(sum(r.get("avg_fv_latency_ms", 0.0) for r in results) / max(1, n), 2),
        "fast_vision_verify_hits": sum(int(r.get("fast_vision_verify_hits", 0)) for r in results),
        "avg_elapsed_s": round(sum(r.get("elapsed_s", 0.0) for r in results) / max(1, n), 2),
        "avg_collisions": round(sum(r["collisions"] for r in results) / max(1, n), 2),
        "results": results,
    }
    (args.output_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
