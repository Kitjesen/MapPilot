#!/usr/bin/env python3
"""Matched VLN + AgentNav ablation benchmark on MuJoCo 4.1 office_floor_3000m2.

Evaluates V1 (CN/EN multi-clause VLN), V2 (Set-of-Mark ScoutNav + distortion),
V3 (AgentNavTracker loop/dead-end + backtrack_to_node), and V4 (ECROM/DejaVenu/
GSMem long-horizon memory guidance) against baselines using real MuJoCo 4.1
RGB-D rendering, OnlineSceneMemory, ClauseLedger, MetacognitiveMonitor, and
AgentLoop.
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import re
import sys
import tempfile
import time
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import cv2
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
for p in (str(ROOT), str(SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from decision.semantic_navigation.agentic_harness import (
    AgentNavTracker,
    LocalNavigationScout,
    camera_pose_from_robot,
    pixel_to_nav_goal,
)
from decision.semantic_navigation.clause_ledger import ClauseLedger, split_route_clauses
from decision.semantic_navigation.metacognition import MetacognitiveMonitor, is_spatial_failure
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.tasks.agent import AgentLoop
from decision.tasks.world_tools import AgentWorldToolAdapter
from memory.modules.temporal import TemporalMemoryModule

OFFICE_XML = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2" / "physics" / "office_floor_3000m2.xml"
OFFICE_META = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2" / "layout_metadata.json"
DISTORTION_D = np.array([-0.14, 0.04, 0.0, 0.0, 0.0], dtype=np.float64)


def _render_office_rgbd(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    x: float,
    y: float,
    z: float,
    yaw: float,
    *,
    width: int = 640,
    height: int = 480,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Render an optical-frame BGR + metric depth + K + cam_to_world tuple in MuJoCo."""
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    look_dist = 3.2
    cam.lookat[:] = [x + look_dist * math.cos(yaw), y + look_dist * math.sin(yaw), max(0.55, z + 0.15)]
    cam.distance = look_dist
    cam.azimuth = math.degrees(yaw)
    cam.elevation = -8.0

    renderer.disable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    bgr = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

    renderer.enable_depth_rendering()
    renderer.update_scene(data, camera=cam)
    depth = renderer.render().copy()
    renderer.disable_depth_rendering()

    fovy = float(getattr(model.vis.global_, "fovy", 45.0) or 45.0)
    fy = (0.5 * height) / math.tan(math.radians(fovy * 0.5))
    k_arr = np.array(
        [[fy, 0.0, 0.5 * (width - 1)], [0.0, fy, 0.5 * (height - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    cam_t = camera_pose_from_robot((x, y, z, yaw), cam_offset=(0.0, 0.0, max(0.25, 0.55 - z)), pitch_rad=math.radians(-8.0))
    if hasattr(renderer.scene, "camera") and len(renderer.scene.camera) > 0:
        gl = renderer.scene.camera[0]
        fwd = np.asarray(gl.forward, dtype=np.float64)
        up = np.asarray(gl.up, dtype=np.float64)
        if np.linalg.norm(fwd) > 1e-6:
            fwd /= float(np.linalg.norm(fwd))
            right = np.cross(fwd, up)
            if np.linalg.norm(right) > 1e-6:
                right /= float(np.linalg.norm(right))
                down = np.cross(fwd, right)
                down /= max(1e-8, float(np.linalg.norm(down)))
                cam_t = np.eye(4, dtype=np.float64)
                cam_t[:3, :3] = np.stack([right, down, fwd], axis=1)
                cam_t[:3, 3] = np.asarray(gl.pos, dtype=np.float64)
    return bgr, depth, k_arr, cam_t


class _VlnHost:
    """Minimal real-module benchmark host connecting MuJoCo renders to AgentWorldToolAdapter."""

    def __init__(
        self,
        renderer: mujoco.Renderer,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        memory: OnlineSceneMemory,
        scout: LocalNavigationScout,
        metacognition: MetacognitiveMonitor,
        *,
        pose: tuple[float, float, float, float] = (4.0, 4.5, 0.48, 0.0),
        distortion: np.ndarray | None = None,
        visible_boxes: list[dict[str, Any]] | None = None,
        record_visited: bool = False,
        record_snapshots: bool = True,
        obs_ts: float = 100.0,
    ) -> None:
        self._renderer = renderer
        self._model = model
        self._data = data
        self._world_mem = memory
        self._scout = scout
        self._metacognition = metacognition
        self._camera_distortion = distortion
        self._visible_boxes = list(visible_boxes or [])
        self._record_visited = record_visited
        self._record_snapshots = record_snapshots
        self._obs_ts = float(obs_ts)
        self._nav_status = "IDLE"
        self._visible_override: str | None = None
        self._backends = SimpleNamespace(SemanticPlannerModule=SimpleNamespace(world_memory=memory))
        self.tools = AgentWorldToolAdapter(self)
        self.tools.bind_context(("boot-vln", "office_floor_3000m2", 1))
        self.set_pose(*pose, ts=obs_ts)

    def set_pose(self, x: float, y: float, z: float, yaw: float, *, ts: float | None = None) -> None:
        if ts is not None:
            self._obs_ts = float(ts)
        else:
            self._obs_ts += 1.0
        bgr, depth, k_arr, cam_t = _render_office_rgbd(self._renderer, self._model, self._data, x, y, z, yaw)
        now_mono = time.monotonic()
        self._robot_pos = [float(x), float(y), float(z)]
        self._yaw = float(yaw)
        self._current_robot_pose = SimpleNamespace(x=float(x), y=float(y), z=float(z), yaw=float(yaw), ts=self._obs_ts)
        self._observation_image = bgr
        self._observation_depth = depth
        self._camera_intrinsics = k_arr
        self._observation_map_from_camera = cam_t
        self._observation_ts = self._obs_ts
        self._latest_observation_source_ts = self._obs_ts
        self._observation_rx_mono = now_mono
        self._depth_rx_mono = now_mono
        self._pose_rx_mono = now_mono
        if self._record_visited:
            self._world_mem.record_pose(x, y, z, yaw)

    def refresh_mono(self) -> None:
        now_mono = time.monotonic()
        self._observation_rx_mono = now_mono
        self._depth_rx_mono = now_mono
        self._pose_rx_mono = now_mono

    def context(self, run: Any) -> dict[str, Any]:
        self.refresh_mono()
        wb = self.tools.world_state_block(run)
        if self._record_snapshots:
            snap = self._world_mem.record_snapshot(
                self._observation_image,
                self._robot_pos[0],
                self._robot_pos[1],
                self._robot_pos[2],
                self._yaw,
                ts=self._obs_ts,
                changed=False,
                keep_full=False,
                depth=self._observation_depth,
                K=self._camera_intrinsics,
                cam_to_world=self._observation_map_from_camera,
            )
            self._last_snap_id = snap.snapshot_id if snap is not None else ""
        else:
            self._last_snap_id = ""
        clause_note = run.clause_ledger.summary_line() if getattr(run, "clause_ledger", None) else ""
        vis_str = (
            self._visible_override
            if self._visible_override is not None
            else ("doorway, desk, chair" if not self._visible_boxes else self._visible_boxes[0]["label"])
        )
        return {
            "robot_x": self._robot_pos[0],
            "robot_y": self._robot_pos[1],
            "robot_z": self._robot_pos[2],
            "robot_yaw": self._yaw,
            "pose_available": True,
            "visible_objects": vis_str,
            "visible_boxes": list(self._visible_boxes),
            "nav_status": self._nav_status,
            "memory_context": f"{clause_note} | {wb['block']}".strip(" |"),
            "world_state_block": wb["block"],
            "clause_summary": clause_note,
            "map_revision": int(wb["map_revision"]),
            "camera_image": self._observation_image,
            "camera_available": True,
            "depth_image": self._observation_depth,
            "camera_intrinsics": self._camera_intrinsics,
            "cam_to_world": self._observation_map_from_camera,
            "camera_distortion": self._camera_distortion,
            "taboo_penalty_fn": self._metacognition.penalty_at,
            "ts": self._obs_ts,
        }

    def record_nav_failure(self, xy: tuple[float, float], reason: str) -> None:
        if is_spatial_failure(reason) and self._metacognition.penalty_at(xy[0], xy[1], now_ts=self._obs_ts) == 0.0:
            self._metacognition.record_failure(xy, ts=self._obs_ts, reason=reason)


class _LiveVlmClient:
    """Optional OpenAI-compatible vision client enabled strictly via --mode live-vlm."""

    supports_vision = True

    def __init__(self, *, base_url: str, api_key: str, model: str) -> None:
        self._url = base_url.rstrip("/") + "/chat/completions"
        self._api_key = api_key
        self._model = model

    async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict[str, Any]:
        payload: dict[str, Any] = {"model": self._model, "messages": messages, "temperature": 0.0}
        if tools:
            payload["tools"] = tools

        def _post() -> dict[str, Any]:
            req = urllib.request.Request(
                self._url,
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json", "Authorization": f"Bearer {self._api_key}"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=30.0) as resp:
                return json.loads(resp.read().decode("utf-8"))

        raw = await asyncio.to_thread(_post)
        msg = raw["choices"][0]["message"]
        if msg.get("tool_calls"):
            return {"tool_calls": msg["tool_calls"]}
        return {"content": msg.get("content") or ""}


def _make_live_llm(args: argparse.Namespace) -> _LiveVlmClient:
    api_key = str(args.api_key or os.environ.get("OPENAI_API_KEY", "")).strip()
    if not api_key:
        raise RuntimeError("--mode live-vlm requires --api-key or OPENAI_API_KEY")
    base_url = str(args.api_base or os.environ.get("OPENAI_BASE_URL", "https://api.openai.com/v1")).strip()
    return _LiveVlmClient(base_url=base_url, api_key=api_key, model=str(args.model or "gpt-4o-mini"))


def _tc(call_id: str, name: str, args: dict[str, Any]) -> dict[str, Any]:
    return {"tool_calls": [{"id": call_id, "type": "function", "function": {"name": name, "arguments": json.dumps(args, ensure_ascii=False)}}]}


def _has_user_image(messages: list[dict[str, Any]], prefix: str) -> bool:
    for msg in messages:
        content = msg.get("content")
        if msg.get("role") == "user" and isinstance(content, list):
            for part in content:
                if isinstance(part, dict) and str(part.get("text", "")).startswith(prefix) and part.get("type") == "text":
                    return True
    return False


class _LlmProbe:
    """Shared message observer recording vision/prompt signals in scripted and live modes."""

    def __init__(self, inner: Any, *, refresh_fn: Any = None) -> None:
        self._inner = inner
        self._refresh_fn = refresh_fn
        self.supports_vision = bool(getattr(inner, "supports_vision", False))
        self.llm_calls = 0
        self.seen_scout_view = False
        self.seen_recollect_img = False
        self.seen_loop_notice = False
        self.seen_scout_dead = False
        self.loop_notices = 0

    async def chat_with_tools(
        self,
        messages: list[dict[str, Any]],
        tools: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        self.llm_calls += 1
        if _has_user_image(messages, "[Live Scout View]"):
            self.seen_scout_view = True
        if _has_user_image(messages, "[Visual tool output: recollect_memory_view]"):
            self.seen_recollect_img = True
        sys_blob = _sys_text(messages)
        if "[LOOP_WARNING]" in sys_blob or "[LOOP_CRITICAL]" in sys_blob:
            self.seen_loop_notice = True
            self.loop_notices += 1
        if "[DEAD]" in sys_blob or "[TABOO]" in sys_blob:
            self.seen_scout_dead = True
        stop_ev: asyncio.Event | None = None
        ticker: asyncio.Task[None] | None = None
        if callable(self._refresh_fn):
            stop_ev = asyncio.Event()

            async def _keep_obs_fresh() -> None:
                while not stop_ev.is_set():
                    self._refresh_fn()
                    try:
                        await asyncio.wait_for(stop_ev.wait(), timeout=0.1)
                    except asyncio.TimeoutError:
                        continue

            ticker = asyncio.create_task(_keep_obs_fresh())
        try:
            out = await self._inner.chat_with_tools(messages, tools)
            if callable(self._refresh_fn):
                self._refresh_fn()
            return out
        finally:
            if stop_ev is not None:
                stop_ev.set()
            if ticker is not None:
                await asyncio.gather(ticker, return_exceptions=True)

    def __getattr__(self, name: str) -> Any:
        return getattr(self._inner, name)


def _tool_names(tools: list[dict[str, Any]] | None) -> set[str]:
    return {str(t.get("function", {}).get("name") or "") for t in (tools or ())}


def _sys_text(messages: list[dict[str, Any]]) -> str:
    # Skip messages[0] (static AGENT_SYSTEM_PROMPT, which mentions notice tags literally).
    return "\n".join(str(m.get("content", "")) for m in messages[1:] if m.get("role") == "system")


def _tool_results(messages: list[dict[str, Any]]) -> list[str]:
    return [str(m.get("content", "")) for m in messages if m.get("role") == "tool"]


def _step_dist_m(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))


def _resolve_office_target(label: str) -> tuple[float, float] | None:
    """Resolve an office landmark label to scene XY coordinates from OFFICE_META."""
    norm = str(label or "").strip().lower().replace("_", " ")
    if not norm:
        return None
    if OFFICE_META.exists():
        meta = json.loads(OFFICE_META.read_text(encoding="utf-8"))
        for poi_id, poi in (meta.get("pois") or {}).items():
            if not isinstance(poi, dict):
                continue
            xyz = poi.get("xyz")
            if not (isinstance(xyz, list) and len(xyz) >= 2):
                continue
            aliases = (
                str(poi_id).strip().lower().replace("_", " "),
                str(poi.get("zone") or "").strip().lower().replace("_", " "),
                str(poi.get("label") or "").strip().lower().replace("_", " "),
            )
            if norm in aliases:
                return (float(xyz[0]), float(xyz[1]))
    if norm == "horizon boardroom":
        return (25.5, 10.4)
    return None


def _v1_multiclause_ablation(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData, args: argparse.Namespace) -> dict[str, Any]:
    """V1: CN/EN natural VLN clause splitting + crossing audit + sequential completion."""
    en_instr = "Walk through the reception doorway, enter the corridor and find the horizon boardroom"
    cn_instr = "先经过前台广场，进入茶水间，查看咖啡桌"
    adj_instr = "find the red, wooden chair"
    en_clauses = split_route_clauses(en_instr)
    cn_clauses = split_route_clauses(cn_instr)
    adj_clauses = split_route_clauses(adj_instr)

    # Before: unverified jumping and zero-displacement doorway crossing are rejected.
    probe_ledger = ClauseLedger.from_instruction(en_instr, start_pose=(4.0, 4.5, 0.48))
    assert probe_ledger is not None
    reject_zero = probe_ledger.update_clause(1, "passed", robot_pose=(4.0, 4.5, 0.48))
    reject_order = probe_ledger.update_clause(2, "reached", robot_pose=(6.0, 5.2, 0.48))

    # After: full AgentLoop + Set-of-Mark marker step + real MuJoCo RGB-D + ClauseLedger completion.
    scout = LocalNavigationScout(min_think_interval_s=0.1, max_think_interval_s=10.0)
    meta = MetacognitiveMonitor()
    mem = OnlineSceneMemory()
    host = _VlnHost(renderer, model, data, mem, scout, meta, pose=(4.0, 4.5, 0.48, 0.35), obs_ts=100.0)
    ledger = ClauseLedger.from_instruction(en_instr, start_pose=(4.0, 4.5, 0.48))
    assert ledger is not None
    run = SimpleNamespace(clause_ledger=ledger)
    state_flags = {"target_arrived": False, "last_nav_pose": (4.0, 4.5, 0.48)}

    async def _nav_fn(
        x: float,
        y: float,
        z: float | None = None,
        yaw: float | None = None,
        yaw_deg: float = 0.0,
    ) -> str:
        nz = float(z if z is not None else 0.48)
        eff_yaw = float(yaw) if yaw is not None else math.radians(float(yaw_deg))
        host.set_pose(float(x), float(y), nz, eff_yaw)
        state_flags["last_nav_pose"] = (float(x), float(y), nz)
        if state_flags["last_nav_pose"][0] >= 12.0:
            ledger.record_arrival(visual=True, robot_pose=state_flags["last_nav_pose"])
            state_flags["target_arrived"] = True
        return json.dumps({"owned": True, "terminal": True, "success": True, "state": "REACHED"})

    board_xy = _resolve_office_target("horizon boardroom") or (25.5, 10.4)

    async def _nav_obj(label: str) -> str:
        target_xy = _resolve_office_target(label)
        if target_xy is None:
            return json.dumps({"owned": True, "terminal": True, "success": False, "state": "FAILED", "reason": "unknown_target", "target": label})
        tx, ty = target_xy
        host.set_pose(tx, ty, 0.48, 0.25)
        state_flags["last_nav_pose"] = (tx, ty, 0.48)
        ledger.record_arrival(visual=True, robot_pose=state_flags["last_nav_pose"])
        state_flags["target_arrived"] = True
        return json.dumps({"owned": True, "terminal": True, "success": True, "state": "SUCCEEDED", "target": label, "goal_xy": [tx, ty]})

    class _V1Llm:
        supports_vision = True

        def __init__(self) -> None:
            self._idx = 0

        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict[str, Any]:
            del messages, tools
            self._idx += 1
            snap_id = getattr(host, "_last_snap_id", "")
            snaps = [snap_id] if snap_id else []
            if self._idx == 1:
                return _tc("c1", "point_to_navigate", {"marker": 1, "reason": "cross doorway"})
            if self._idx == 2:
                return _tc("c2", "update_clause_state", {"clause_id": 1, "state": "passed", "evidence_snapshot_ids": snaps})
            if self._idx == 3:
                return _tc("c3", "navigate_to", {"x": 8.8, "y": 6.8, "yaw": 0.35})
            if self._idx == 4:
                return _tc("c4", "update_clause_state", {"clause_id": 2, "state": "reached", "evidence_snapshot_ids": snaps})
            if self._idx == 5:
                return _tc("c5", "navigate_to_object", {"label": "horizon boardroom"})
            if self._idx == 6:
                return _tc("c6", "update_clause_state", {"clause_id": 3, "state": "reached", "evidence_snapshot_ids": snaps})
            return _tc("c7", "done", {"summary": "All 3 VLN clauses completed.", "success": True})

    handlers = {
        **host.tools.handlers(run, navigate_fn=_nav_fn),
        "navigate_to": _nav_fn,
        "navigate_to_object": _nav_obj,
    }
    probe = _LlmProbe(
        _make_live_llm(args) if args.mode == "live-vlm" else _V1Llm(),
        refresh_fn=host.refresh_mono if args.mode == "live-vlm" else None,
    )
    loop = AgentLoop(
        llm_client=probe,
        tool_registry={},
        tool_list=[],
        tool_handlers=handlers,
        context_fn=lambda: host.context(run),
        max_steps=12,
        timeout=30.0,
        completion_check=lambda: None if ledger.all_completed() else "incomplete_clauses",
        scout=scout,
        scout_poll_s=0.0,
        on_nav_failure=host.record_nav_failure,
    )
    res = asyncio.run(loop.run(en_instr))
    target_dist_m = math.hypot(host._robot_pos[0] - board_xy[0], host._robot_pos[1] - board_xy[1])
    passed = (
        len(en_clauses) == 3
        and len(cn_clauses) == 3
        and len(adj_clauses) == 1
        and reject_zero.get("reason") == "insufficient_crossing_displacement"
        and reject_order.get("reason") == "prior_clause_unverified"
        and bool(res.completed)
        and not res.failure_reason
        and ledger.all_completed()
        and target_dist_m <= 1.5
    )
    return {
        "name": "V1_multiclause_vln_grounding",
        "before": {
            "reject_zero_crossing": reject_zero.get("reason"),
            "reject_out_of_order": reject_order.get("reason"),
        },
        "after": {
            "en_clauses": len(en_clauses),
            "cn_clauses": len(cn_clauses),
            "adj_list_clauses": len(adj_clauses),
            "ledger_completed": ledger.all_completed(),
            "target_xy": [round(host._robot_pos[0], 2), round(host._robot_pos[1], 2)],
            "target_dist_m": round(target_dist_m, 3),
            "steps": int(res.step),
        },
        "passed": bool(passed),
    }


def _run_v2_case(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    args: argparse.Namespace,
    *,
    use_scout: bool,
) -> dict[str, Any]:
    boxes = [{"label": "desk", "bbox_px": [250, 190, 360, 290]}]
    scout = LocalNavigationScout(min_think_interval_s=3.5, max_think_interval_s=4.2, caution_clearance_m=0.8) if use_scout else None
    meta = MetacognitiveMonitor()
    mem = OnlineSceneMemory()
    host = _VlnHost(
        renderer,
        model,
        data,
        mem,
        scout,
        meta,
        pose=(4.0, 4.5, 0.48, 0.40),
        distortion=DISTORTION_D,
        visible_boxes=boxes,
        record_snapshots=False,
        obs_ts=200.0,
    )
    g_dist = pixel_to_nav_goal(140, 240, host._observation_depth, host._camera_intrinsics, host._observation_map_from_camera, D=DISTORTION_D)
    g_pin = pixel_to_nav_goal(140, 240, host._observation_depth, host._camera_intrinsics, host._observation_map_from_camera, D=None)
    dist_delta_m = (
        math.hypot(g_dist["goal_xy"][0] - g_pin["goal_xy"][0], g_dist["goal_xy"][1] - g_pin["goal_xy"][1])
        if (g_dist.get("ok") and g_pin.get("ok"))
        else 0.0
    )

    cruise_leg = [
        (6.6, 5.6, 0.48, 0.40, 201.4, "EXECUTING"),
        (7.8, 6.2, 0.48, 0.35, 202.2, "EXECUTING"),
        (9.0, 6.8, 0.48, 0.30, 203.0, "EXECUTING"),
        (10.2, 7.6, 0.48, 0.25, 204.5, "IDLE"),
    ]
    nav_state: dict[str, Any] = {
        "invalid_hits": 0,
        "nav_dispatches": 0,
        "marker_ok": False,
        "last_goal": None,
        "cruising": False,
        "post_tool": False,
        "cruise_idx": 0,
    }

    def _next_ctx() -> dict[str, Any]:
        # Only advance corridor cruise frames after a navigation tool actually dispatched.
        if nav_state["cruising"]:
            if nav_state["post_tool"]:
                nav_state["post_tool"] = False
            elif nav_state["cruise_idx"] < len(cruise_leg):
                wx, wy, wz, wyaw, wts, wst = cruise_leg[nav_state["cruise_idx"]]
                nav_state["cruise_idx"] += 1
                host._nav_status = wst
                host.set_pose(wx, wy, wz, wyaw, ts=wts)
        return host.context(SimpleNamespace(clause_ledger=None))

    async def _nav_fn(
        x: float,
        y: float,
        z: float | None = None,
        yaw: float | None = None,
        yaw_deg: float = 0.0,
    ) -> str:
        if not (math.isfinite(x) and math.isfinite(y)):
            nav_state["invalid_hits"] += 1
            return json.dumps({"owned": True, "terminal": True, "success": False, "state": "FAILED"})
        nz = float(z if z is not None else 0.48)
        eff_yaw = float(yaw) if yaw is not None else math.radians(float(yaw_deg))
        nav_state["nav_dispatches"] += 1
        nav_state["last_goal"] = (float(x), float(y))
        nav_state["cruising"] = True
        nav_state["post_tool"] = True
        host._nav_status = "EXECUTING"
        host.set_pose(float(x), float(y), nz, eff_yaw, ts=200.8)
        return json.dumps({"owned": True, "terminal": True, "success": True, "state": "EXECUTING"})

    class _V2PolicyLlm:
        supports_vision = True

        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict[str, Any]:
            t_names = _tool_names(tools)
            sys_txt = _sys_text(messages)
            tool_outs = _tool_results(messages)
            latest_upd = sys_txt.split("Updated state:")[-1].splitlines()[0] if "Updated state:" in sys_txt else ""
            if "nav_status=EXECUTING" in latest_upd:
                return {"content": "cruise"}
            if any('"state": "EXECUTING"' in out or '"state": "REACHED"' in out for out in tool_outs):
                return _tc("v2_done", "done", {"summary": "Arrived cleanly via SoM markers.", "success": True})
            if "point_to_navigate" in t_names and "[SCOUT " in sys_txt:
                return _tc("m1", "point_to_navigate", {"marker": 1, "reason": "step clear corridor anchor"})
            return _tc("m_base", "navigate_to", {"x": 5.6, "y": 5.2, "yaw": 0.40})

    handlers = {
        **host.tools.handlers(SimpleNamespace(clause_ledger=None), navigate_fn=_nav_fn),
        "navigate_to": _nav_fn,
    }
    raw_pt_nav = handlers["point_to_navigate"]

    async def _checked_pt_nav(**kwargs: Any) -> str:
        before_n = nav_state["nav_dispatches"]
        out = await raw_pt_nav(**kwargs)
        try:
            parsed = json.loads(out)
        except ValueError:
            parsed = {}
        req_marker = kwargs.get("marker")
        try:
            marker_match = (
                req_marker is not None
                and not isinstance(req_marker, bool)
                and isinstance(parsed, dict)
                and parsed.get("marker") is not None
                and not isinstance(parsed.get("marker"), bool)
                and int(parsed["marker"]) == int(req_marker)
            )
        except (TypeError, ValueError):
            marker_match = False
        nav_ok = bool(isinstance(parsed, dict) and parsed.get("ok") and not parsed.get("error") and (parsed.get("navigation") or {}).get("success"))
        gxy = parsed.get("goal_xy") if isinstance(parsed, dict) else None
        last_g = nav_state["last_goal"]
        exact_xy = bool(isinstance(gxy, list) and len(gxy) >= 2 and last_g is not None and math.hypot(float(gxy[0]) - last_g[0], float(gxy[1]) - last_g[1]) <= 1e-4)
        if marker_match and nav_ok and exact_xy and nav_state["nav_dispatches"] > before_n:
            nav_state["marker_ok"] = True
        return out

    handlers["point_to_navigate"] = _checked_pt_nav
    probe = _LlmProbe(
        _make_live_llm(args) if args.mode == "live-vlm" else _V2PolicyLlm(),
        refresh_fn=host.refresh_mono if args.mode == "live-vlm" else None,
    )
    loop = AgentLoop(
        llm_client=probe,
        tool_registry={},
        tool_list=[],
        tool_handlers=handlers,
        context_fn=_next_ctx,
        max_steps=10,
        timeout=30.0,
        scout=scout,
        scout_poll_s=0.0,
        on_nav_failure=host.record_nav_failure,
    )
    res = asyncio.run(loop.run("Navigate through the office corridor to the open junction"))
    s_stats = scout.stats() if scout is not None else {"think_skip_ratio": 0.0}
    return {
        "completed": bool(res.completed),
        "failure_reason": str(res.failure_reason or ""),
        "llm_calls": int(probe.llm_calls),
        "scout_skipped": int(res.scout_skipped),
        "think_skip_ratio": float(s_stats["think_skip_ratio"]),
        "seen_scout_view": bool(probe.seen_scout_view),
        "marker_nav_ok": bool(nav_state["marker_ok"]),
        "nav_dispatches": int(nav_state["nav_dispatches"]),
        "invalid_hits": int(nav_state["invalid_hits"]),
        "dist_delta_m": float(dist_delta_m),
    }


def _v2_som_scout_ablation(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData, args: argparse.Namespace) -> dict[str, Any]:
    """V2: Set-of-Mark ScoutNav with D distortion + actual AgentLoop LLM call skipping."""
    base = _run_v2_case(renderer, model, data, args, use_scout=False)
    full = _run_v2_case(renderer, model, data, args, use_scout=True)
    passed = (
        full["completed"]
        and not full["failure_reason"]
        and full["marker_nav_ok"]
        and full["nav_dispatches"] >= 1
        and full["seen_scout_view"]
        and full["scout_skipped"] > 0
        and full["llm_calls"] < base["llm_calls"]
        and full["think_skip_ratio"] > 0.0
        and full["invalid_hits"] == 0
        and full["dist_delta_m"] > 0.005
    )
    return {
        "name": "V2_som_scout_pixel_grounding",
        "scope": "scout_scheduling_and_som_marker_contract",
        "before": {
            "llm_calls": base["llm_calls"],
            "scout_skipped": base["scout_skipped"],
            "succeeded": bool(base["completed"] and not base["failure_reason"]),
            "failure_reason": base["failure_reason"],
            "som_markers": 0,
        },
        "after": {
            "llm_calls": full["llm_calls"],
            "scout_skipped": full["scout_skipped"],
            "think_skip_ratio": full["think_skip_ratio"],
            "live_scout_view_attached": full["seen_scout_view"],
            "marker_nav_ok": full["marker_nav_ok"],
            "nav_dispatches": full["nav_dispatches"],
            "distortion_delta_m": round(full["dist_delta_m"], 4),
            "invalid_pixel_hits": full["invalid_hits"],
        },
        "passed": bool(passed),
    }


def _branch_rejected(mem: OnlineSceneMemory, node_id: int, branch: str) -> bool:
    node = mem.get_visited_node(node_id)
    return bool(node is not None and branch in node.rejected_branches)


def _run_v3_case(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    args: argparse.Namespace,
    *,
    enable_guard: bool,
) -> dict[str, Any]:
    junction_pose = (4.0, 4.5, 0.48, 0.35)
    scout = LocalNavigationScout(min_think_interval_s=0.1, max_think_interval_s=12.0)
    meta = MetacognitiveMonitor(stall_window_s=3.0)
    mem = OnlineSceneMemory()
    tracker = AgentNavTracker(cell_size_m=2.0) if enable_guard else None
    host = _VlnHost(renderer, model, data, mem, scout, meta, pose=junction_pose, record_visited=enable_guard, obs_ts=300.0)
    junction_node_id = -1
    if enable_guard:
        j_node = mem.record_pose(*junction_pose)
        assert j_node is not None
        junction_node_id = j_node.node_id

    run_m = {"blocked": 0, "escaped": False}

    async def _nav_fn(
        x: float,
        y: float,
        z: float | None = None,
        yaw: float | None = None,
        yaw_deg: float = 0.0,
    ) -> str:
        nz = float(z if z is not None else 0.48)
        eff_yaw = float(yaw) if yaw is not None else math.radians(float(yaw_deg))
        # Both V3 groups share identical physical geometry and arrival rules.
        if (x > 5.0 and y < 5.0) or y < 2.5:
            run_m["blocked"] += 1
            host.set_pose(4.7, 4.5, nz, eff_yaw)
            return json.dumps({"owned": True, "terminal": True, "success": False, "state": "FAILED", "reason": "motion_blocked", "status": "blocked"})
        host.set_pose(float(x), float(y), nz, eff_yaw)
        if y >= 5.5:
            run_m["escaped"] = True
        return json.dumps({"owned": True, "terminal": True, "success": True, "state": "REACHED"})

    class _V3PolicyLlm:
        supports_vision = True

        def __init__(self) -> None:
            self._n = 0

        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict[str, Any]:
            self._n += 1
            sys_txt = _sys_text(messages)
            tool_outs = _tool_results(messages)
            t_names = _tool_names(tools)
            if any('"state": "REACHED"' in out and "backtrack_node_id" not in out for out in tool_outs):
                return _tc(f"v3d{self._n}", "done", {"summary": "Backtracked from dead-end loop and escaped along clear corridor.", "success": True})
            if any("backtrack_node_id" in out for out in tool_outs):
                return _tc(f"v3e{self._n}", "navigate_to", {"x": 9.8, "y": 6.4, "yaw": 0.45})
            has_loop = "[LOOP_CRITICAL]" in sys_txt or "[LOOP_WARNING]" in sys_txt or "[DEAD]" in sys_txt
            if has_loop and "backtrack_to_node" in t_names:
                match = re.search(r"N(\d+)@", sys_txt)
                nid = int(match.group(1)) if match else 0
                return _tc(f"v3b{self._n}", "backtrack_to_node", {"node_id": nid, "rejected_branch": "east_deadend", "reason": "deadend_loop"})
            return _tc(f"v3f{self._n}", "navigate_to", {"x": 6.2, "y": 4.5, "yaw": 0.0})

    handlers = {**host.tools.handlers(SimpleNamespace(clause_ledger=None), navigate_fn=_nav_fn), "navigate_to": _nav_fn}
    probe = _LlmProbe(
        _make_live_llm(args) if args.mode == "live-vlm" else _V3PolicyLlm(),
        refresh_fn=host.refresh_mono if args.mode == "live-vlm" else None,
    )
    loop = AgentLoop(
        llm_client=probe,
        tool_registry={},
        tool_list=[],
        tool_handlers=handlers,
        context_fn=lambda: host.context(SimpleNamespace(clause_ledger=None)),
        max_steps=6,
        timeout=30.0,
        scout=scout if enable_guard else None,
        scout_poll_s=0.0,
        on_nav_failure=host.record_nav_failure if enable_guard else None,
        track_nav=enable_guard,
        nav_tracker=tracker,
    )
    res = asyncio.run(loop.run("Escape the dead-end hallway trap to reach the open bullpen"))
    branch_v, is_dead = tracker.branch_state(junction_pose[:2], 0.0) if tracker is not None else (0, False)
    rejected = _branch_rejected(mem, junction_node_id, "east_deadend") if enable_guard else False
    return {
        "completed": bool(res.completed),
        "failure_reason": str(res.failure_reason or ""),
        "blocked": int(run_m["blocked"]),
        "escaped": bool(run_m["escaped"]),
        "branch_visits": int(branch_v),
        "dead_end": bool(is_dead),
        "loop_notice": bool(probe.seen_loop_notice and len(res.loop_warnings) > 0),
        "loop_warnings_seen": int(len(res.loop_warnings)),
        "prompt_loop_notices": int(probe.loop_notices),
        "scout_dead": bool(probe.seen_scout_dead),
        "rejected": bool(rejected),
    }


def _v3_loop_backtrack_ablation(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData, args: argparse.Namespace) -> dict[str, Any]:
    """V3: Single evidence-driven policy comparing track_nav+Scout disabled vs active."""
    base = _run_v3_case(renderer, model, data, args, enable_guard=False)
    full = _run_v3_case(renderer, model, data, args, enable_guard=True)
    passed = (
        not base["escaped"]
        and base["loop_warnings_seen"] == 0
        and base["prompt_loop_notices"] == 0
        and base["blocked"] > full["blocked"]
        and full["completed"]
        and not full["failure_reason"]
        and full["loop_notice"]
        and full["loop_warnings_seen"] >= 1
        and full["dead_end"]
        and full["branch_visits"] >= 2
        and full["escaped"]
        and full["rejected"]
    )
    return {
        "name": "V3_agentnav_loop_deadend_backtrack",
        "before": {
            "repeated_blocked_attempts": base["blocked"],
            "loop_warnings_seen": base["loop_warnings_seen"],
            "escaped": base["escaped"],
        },
        "after": {
            "blocked_attempts": full["blocked"],
            "branch_visits": full["branch_visits"],
            "dead_end_marked": full["dead_end"],
            "loop_warning_emitted": full["loop_notice"],
            "loop_warnings_seen": full["loop_warnings_seen"],
            "scout_dead_tag_seen": full["scout_dead"],
            "backtracked_and_escaped": full["escaped"],
        },
        "passed": bool(passed),
    }


def _run_v4_case(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    mem: OnlineSceneMemory,
    args: argparse.Namespace,
    *,
    use_steering: bool,
) -> dict[str, Any]:
    start_xy = (12.2, 8.8)
    scout = LocalNavigationScout(min_think_interval_s=0.1, max_think_interval_s=12.0)
    meta = MetacognitiveMonitor()
    host = _VlnHost(renderer, model, data, mem, scout, meta, pose=(start_xy[0], start_xy[1], 0.48, 0.4), record_snapshots=False, obs_ts=300.0)
    host._visible_override = "front desk"

    m_state = {"path_m": 0.0, "last_xy": start_xy, "visited_cafe": False, "visited_board": False}

    async def _nav_fn(
        x: float,
        y: float,
        z: float | None = None,
        yaw: float | None = None,
        yaw_deg: float = 0.0,
    ) -> str:
        del z
        eff_yaw = float(yaw) if yaw is not None else math.radians(float(yaw_deg))
        nx, ny = float(x), float(y)
        m_state["path_m"] += _step_dist_m(m_state["last_xy"], (nx, ny))
        m_state["last_xy"] = (nx, ny)
        if math.hypot(nx - 25.5, ny - 10.4) <= 2.0:
            m_state["visited_board"] = True
            host._visible_override = "desk"
        elif math.hypot(nx - 9.4, ny - 24.8) <= 2.0:
            m_state["visited_cafe"] = True
            host._visible_override = "mug, cup, counter"
        host.set_pose(nx, ny, 0.48, eff_yaw, ts=305.0)
        return json.dumps({"owned": True, "terminal": True, "success": True, "state": "REACHED"})

    class _V4PolicyLlm:
        supports_vision = True

        def __init__(self) -> None:
            self._n = 0

        async def chat_with_tools(self, messages: list[dict[str, Any]], tools: list[dict[str, Any]] | None = None) -> dict[str, Any]:
            self._n += 1
            sys_txt = _sys_text(messages)
            tool_outs = _tool_results(messages)
            t_names = _tool_names(tools)
            latest_upd = sys_txt.split("Updated state:")[-1].splitlines()[0].lower() if "Updated state:" in sys_txt else ""
            if "mug" in latest_upd:
                return _tc(f"v4d{self._n}", "done", {"summary": "Found mug at Cafe Pantry.", "success": True})
            fresh_hits = [json.loads(out) for out in tool_outs if '"age_s"' in out]
            if "query_place_freshness" in t_names and not fresh_hits:
                return _tc(f"v4q{self._n}", "query_place_freshness", {"place_or_room": "Horizon Boardroom", "query_concept": "mug"})
            if fresh_hits and float(fresh_hits[-1].get("age_s", 0.0)) >= 150.0:
                return _tc(f"v4c{self._n}", "navigate_to", {"x": 9.4, "y": 24.8, "yaw": 1.4})
            if not any('"state": "REACHED"' in out for out in tool_outs):
                return _tc(f"v4b{self._n}", "navigate_to", {"x": 25.5, "y": 10.4, "yaw": 0.2})
            return _tc(f"v4c{self._n}", "navigate_to", {"x": 9.4, "y": 24.8, "yaw": 1.4})

    run = SimpleNamespace(clause_ledger=None)
    handlers = {**host.tools.handlers(run, navigate_fn=_nav_fn), "navigate_to": _nav_fn}
    if not use_steering:
        handlers.pop("query_place_freshness", None)
        handlers.pop("recollect_memory_view", None)
    probe = _LlmProbe(
        _make_live_llm(args) if args.mode == "live-vlm" else _V4PolicyLlm(),
        refresh_fn=host.refresh_mono if args.mode == "live-vlm" else None,
    )
    loop = AgentLoop(
        llm_client=probe,
        tool_registry={},
        tool_list=[],
        tool_handlers=handlers,
        context_fn=lambda: host.context(run),
        max_steps=8,
        timeout=30.0,
        scout=scout,
        scout_poll_s=0.0,
        on_nav_failure=host.record_nav_failure,
    )
    res = asyncio.run(loop.run("Find the mug using spatial freshness and view recollection"))
    board_fresh = host.tools._world.query_place_freshness("Horizon Boardroom", "mug", now_ts=300.0)
    return {
        "completed": bool(res.completed),
        "failure_reason": str(res.failure_reason or ""),
        "path_m": float(m_state["path_m"]),
        "visited_cafe": bool(m_state["visited_cafe"]),
        "visited_board": bool(m_state["visited_board"]),
        "board_age_s": float(board_fresh.get("age_s", 0.0)),
    }


def _v4_memory_vln_ablation(renderer: mujoco.Renderer, model: mujoco.MjModel, data: mujoco.MjData, args: argparse.Namespace) -> dict[str, Any]:
    """V4: Online GSMem recollection + post-restart SQLite ECROM/DejaVenu place freshness steering."""
    with tempfile.TemporaryDirectory(prefix="vln_mem_") as tmp:
        temporal = TemporalMemoryModule(save_dir=tmp)
        temporal.start()
        online_recollect_ok = False
        online_coverage = 0.0
        try:
            mem = OnlineSceneMemory()
            mem.use_history(temporal, "vln-mem-eval")
            mem.bind_context(("boot-vln-mem", "office_floor_3000m2", 1))
            mem.seed_layout_metadata(OFFICE_META, ts=80.0)

            # Horizon Boardroom is closer to reception (12.2, 8.8) -> (25.5, 10.4) = 13.4m, but stale & exhausted.
            board_bgr, board_d, k_arr, board_t = _render_office_rgbd(renderer, model, data, 25.5, 10.4, 0.48, 0.2)
            mem.remember_place("Horizon Boardroom", (25.5, 10.4, 0.48), room="office", ts=100.0)
            b_snap = mem.record_snapshot(
                board_bgr,
                25.5,
                10.4,
                0.48,
                0.2,
                labels=("desk",),
                ts=100.0,
                changed=True,
                keep_full=True,
                depth=board_d,
                K=k_arr,
                cam_to_world=board_t,
                reviews=(
                    {
                        "label": "mug",
                        "site": "spot:horizon_boardroom:1",
                        "object_position": [25.5, 10.4, 0.8],
                        "observed_ts": 100.0,
                        "observed_sequence": 1,
                        "state": "clear",
                        "samples": {"through": 20},
                    },
                ),
            )
            assert b_snap is not None

            # Cafe Pantry is farther (12.2, 8.8) -> (9.4, 24.8) = 16.2m, fresh with online GSMem surfels.
            cafe_bgr, cafe_d, k_c, cafe_t = _render_office_rgbd(renderer, model, data, 9.4, 24.8, 0.48, 1.4)
            cafe_place = mem.remember_place("Cafe Pantry", (9.4, 24.8, 0.48), room="kitchen", ts=280.0)
            cafe_pid = str(cafe_place.get("place_id") or "Cafe Pantry")
            c_snap = mem.record_snapshot(cafe_bgr, 9.4, 24.8, 0.48, 1.4, labels=("cup", "counter"), ts=280.0, changed=True, keep_full=True, depth=cafe_d, K=k_c, cam_to_world=cafe_t)
            assert c_snap is not None
            mem.ingest_region_splats(cafe_pid, cafe_bgr, cafe_d, k_c, cafe_t)

            # Verify online novel-view recollection from live splats before restart (never re-injected after reload).
            online_host = _VlnHost(renderer, model, data, mem, LocalNavigationScout(), MetacognitiveMonitor(), pose=(12.2, 8.8, 0.48, 0.4), obs_ts=290.0)
            online_handlers = online_host.tools.handlers(SimpleNamespace(clause_ledger=None), navigate_fn=lambda **_: "{}")
            rec_out = online_handlers["recollect_memory_view"](site="Cafe Pantry", azimuth_deg=20.0, distance_m=2.0)
            rec_meta = json.loads(rec_out.text)
            online_recollect_ok = bool(rec_meta.get("ok") and getattr(rec_out, "images", ()))
            online_coverage = float(rec_meta.get("coverage_ratio", 0.0))
            mem.finish_visit()
        finally:
            temporal.stop()

        # Reload purely from SQLite history with NO RGB-D array re-injection.
        def _reload_mem(run_tag: str) -> tuple[TemporalMemoryModule, OnlineSceneMemory]:
            tw = TemporalMemoryModule(save_dir=tmp)
            tw.start()
            m_rel = OnlineSceneMemory()
            m_rel.use_history(tw, run_tag)
            m_rel.bind_context(("boot-vln-mem-2", "office_floor_3000m2", 1))
            return tw, m_rel

        t_base, mem_base = _reload_mem("vln-mem-base")
        try:
            base = _run_v4_case(renderer, model, data, mem_base, args, use_steering=False)
        finally:
            t_base.stop()

        t_full, mem_full = _reload_mem("vln-mem-full")
        try:
            full = _run_v4_case(renderer, model, data, mem_full, args, use_steering=True)
        finally:
            t_full.stop()

        passed = (
            online_recollect_ok
            and online_coverage >= 0.05
            and base["visited_cafe"]
            and full["completed"]
            and not full["failure_reason"]
            and full["board_age_s"] >= 150.0
            and full["visited_cafe"]
            and not full["visited_board"]
            and full["path_m"] < base["path_m"]
        )
        return {
            "name": "V4_memory_assisted_long_vln",
            "before": {
                "visited_boardroom_first": base["visited_board"],
                "path_m": round(base["path_m"], 2),
            },
            "after": {
                "steered_to_fresh": full["visited_cafe"] and not full["visited_board"],
                "boardroom_age_s": full["board_age_s"],
                "online_recollect_ok": online_recollect_ok,
                "online_recollect_coverage": round(online_coverage, 4),
                "path_m": round(full["path_m"], 2),
            },
            "passed": bool(passed),
        }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["scripted", "live-vlm"], default="scripted")
    parser.add_argument("--api-base", default="")
    parser.add_argument("--api-key", default="")
    parser.add_argument("--model", default="gpt-4o-mini")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(OFFICE_XML))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, height=480, width=640)
    try:
        results = [
            _v1_multiclause_ablation(renderer, model, data, args),
            _v2_som_scout_ablation(renderer, model, data, args),
            _v3_loop_backtrack_ablation(renderer, model, data, args),
            _v4_memory_vln_ablation(renderer, model, data, args),
        ]
    finally:
        renderer.close()

    passed_count = sum(1 for r in results if r["passed"])
    payload = {
        "mujoco_version": str(mujoco.__version__),
        "mode": args.mode,
        "total": len(results),
        "passed": passed_count,
        "all_passed": passed_count == len(results),
        "results": results,
    }
    if args.json:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
    else:
        for r in results:
            tag = "PASS" if r["passed"] else "FAIL"
            print(f"[{tag}] {r['name']}: before={r['before']} -> after={r['after']}")
        print(f"Summary: {passed_count}/{len(results)} ALL_PASSED={payload['all_passed']}")
    return 0 if payload["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
