"""Agent-facing world interface tools (3DWorld-Nav + HarnessNav-0 adapter)."""

from __future__ import annotations

import inspect
import json as _json
import logging
import math
from collections.abc import Callable, Sequence
from contextlib import nullcontext
from dataclasses import dataclass
from typing import Any

from decision.semantic_navigation.agentic_harness import (
    bbox_to_map_coords,
    camera_pose_from_robot,
    pixel_to_nav_goal,
)
from decision.semantic_navigation.agentic_harness import (
    query_pixel_depth as _query_pixel_depth,
)
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.world_interface import WorldInterface
from decision.vision.vlm_scene import encode_image_b64
from runtime.msgs.numpy_compat import np

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class ToolVisualOutput:
    """Structured text + optional diagnostic/rendered images returned by a world tool."""

    text: str
    images: tuple[tuple[str, np.ndarray], ...] = ()


WORLD_INTERFACE_TOOLS: list[dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "query_world_map",
            "description": (
                "Query the persistent 3D spatial memory built across this session: "
                "inferred rooms, observed 3D landmark coordinates, and pose-anchored view snapshots. "
                "Do not repeat with identical arguments while map_revision in [WORLD_MEMORY] is unchanged."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "query": {
                        "type": "string",
                        "description": "Optional object/landmark filter (e.g. 'chair', 'sofa', 'toilet')",
                    },
                    "room": {
                        "type": "string",
                        "description": "Optional inferred room filter (e.g. 'living_room', 'bedroom', 'bathroom')",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "render_topdown_map",
            "description": (
                "Render a metric north-up (+X up, +Y left) semantic top-down map with 0..1000 ticks, "
                "explored snapshot breadcrumbs, room clusters, and landmarks. Returns landmark map_uv_norm "
                "coordinates and attaches the rendered map image so you can pick a point with select_topdown_point."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "focus_room": {
                        "type": "string",
                        "description": "Optional room name to center the top-down viewport around",
                    },
                    "range_m": {
                        "type": "number",
                        "description": "Half-width range in meters (default 12.0)",
                        "default": 12.0,
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "inspect_view",
            "description": (
                "Inspect and zoom into either the 'live' camera view or a retained snapshot ID "
                "(e.g. 'snap_03' from query_world_map). Optionally zoom a normalized [x0, y0, x1, y1] "
                "0..1000 bounding box and ask a targeted visual verification question."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "source": {
                        "type": "string",
                        "description": "'live' or snapshot ID such as 'snap_03'",
                        "default": "live",
                    },
                    "bbox_norm": {
                        "type": "array",
                        "items": {"type": "number"},
                        "description": "Optional normalized crop box [x0, y0, x1, y1] in 0..1000",
                    },
                    "question": {
                        "type": "string",
                        "description": "Optional focused question to answer on the zoomed crop",
                    },
                },
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "select_topdown_point",
            "description": (
                "Unproject normalized [u_norm, v_norm] coordinates (0..1000) from the most recent "
                "render_topdown_map image to world coordinates and navigate there via owned native navigation."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u_norm": {"type": "number", "description": "Horizontal pixel coordinate in 0..1000"},
                    "v_norm": {"type": "number", "description": "Vertical pixel coordinate in 0..1000"},
                    "yaw_deg": {
                        "type": "number",
                        "description": "Optional target heading in degrees",
                        "default": 0.0,
                    },
                },
                "required": ["u_norm", "v_norm"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "backtrack_to_node",
            "description": (
                "Return to an earlier visited junction node_id from query_world_map when the current "
                "branch hits a dead end or wrong room; optionally marks a rejected branch label."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "node_id": {
                        "type": "integer",
                        "description": "Target visited junction ID returned by query_world_map",
                    },
                    "rejected_branch": {
                        "type": "string",
                        "description": "Optional description of the dead-end branch leaving that node",
                    },
                    "reason": {
                        "type": "string",
                        "description": "Optional reason for backtracking",
                    },
                },
                "required": ["node_id"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "update_clause_state",
            "description": (
                "Update verification state of a multi-step route clause (1-based clause_id) "
                "using visual snapshot citations and live pose evidence."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "clause_id": {
                        "type": "integer",
                        "description": "1-based index of the instruction clause",
                    },
                    "state": {
                        "type": "string",
                        "enum": ["pending", "seen", "reached", "passed", "contradicted"],
                        "description": "Verified progress state for the clause",
                    },
                    "evidence_snapshot_ids": {
                        "type": "array",
                        "items": {"type": "string"},
                        "description": "Optional snapshot IDs (e.g. ['snap_02']) supporting this update",
                    },
                    "note": {
                        "type": "string",
                        "description": "Optional concise observation note",
                    },
                },
                "required": ["clause_id", "state"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_pixel_depth",
            "description": (
                "Query calibrated metric depth and world 3D coordinates at image pixel (u, v) "
                "from the latest live RGB-D frame."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Horizontal pixel coordinate in live image."},
                    "v": {"type": "number", "description": "Vertical pixel coordinate in live image."},
                },
                "required": ["u", "v"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "point_to_navigate",
            "description": (
                "Unproject live RGB-D pixel (u, v) into a collision-buffered 3D waypoint and "
                "dispatch it to the owned navd navigator."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "u": {"type": "number", "description": "Target horizontal pixel coordinate."},
                    "v": {"type": "number", "description": "Target vertical pixel coordinate."},
                    "standoff_m": {
                        "type": "number",
                        "description": "Stop standoff distance in meters before the pointed surface (default 0.85).",
                    },
                    "reason": {"type": "string", "description": "Optional short reason for choosing this anchor."},
                },
                "required": ["u", "v"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "localize_object_to_map",
            "description": (
                "Localize a 2D bounding box [x0, y0, x1, y1] or image pixel (u, v) from the latest "
                "calibrated RGB-D frame into LingTu map coordinates (x, y, z) and return a "
                "collision-buffered approach pose (goal_xy, goal_yaw)."
            ),
            "parameters": {
                "type": "object",
                "properties": {
                    "bbox_px": {
                        "type": "array",
                        "items": {"type": "number"},
                        "description": "Optional 2D bounding box [x0, y0, x1, y1] in image pixels.",
                    },
                    "u": {"type": "number", "description": "Optional horizontal pixel coordinate when bbox_px is omitted."},
                    "v": {"type": "number", "description": "Optional vertical pixel coordinate when bbox_px is omitted."},
                    "label": {"type": "string", "description": "Optional object label for context."},
                    "standoff_m": {
                        "type": "number",
                        "description": "Approach standoff distance in meters before the object (default 0.85).",
                    },
                },
                "required": [],
            },
        },
    },
]


class AgentWorldToolAdapter:
    """Binds WorldInterface tools safely to AgentPlannerModule and SemanticPlannerModule."""

    def __init__(self, agent_module: Any) -> None:
        self._agent = agent_module
        self._fallback_memory = OnlineSceneMemory()
        self._world = WorldInterface(
            self.get_memory,
            occupancy_getter=self._get_occupancy_overlay,
            frontier_getter=self._get_frontier_overlay,
            rejected_getter=self._get_rejected_overlay,
        )
        self._visual_artifacts: list[dict[str, Any]] = []

    def _get_occupancy_overlay(self) -> tuple[np.ndarray, float, float, float] | None:
        backends = getattr(self._agent, "_backends", None)
        commands = backends.get("nav.commands") if backends is not None else None
        if commands is None and backends is not None:
            planner = backends.get("SemanticPlannerModule")
            planner_backends = getattr(planner, "_backends", None) if planner is not None else None
            commands = planner_backends.get("nav.commands") if planner_backends is not None else None
        dmap = getattr(commands, "depth_map", None) if commands is not None else None
        if dmap is None or not hasattr(dmap, "grid"):
            return None
        lock = getattr(dmap, "_lock", None)
        with lock if lock is not None else nullcontext():
            grid = np.asarray(dmap.grid).copy()
            origin = float(getattr(dmap, "origin", 0.0))
            res = float(getattr(dmap, "res", 0.20))
        return grid, origin, origin, res

    def _get_frontier_overlay(self) -> list[tuple[float, float]] | None:
        backends = getattr(self._agent, "_backends", None)
        planner = backends.get("SemanticPlannerModule") if backends is not None else None
        if planner is None:
            return None
        pending = getattr(planner, "_visual_search_pending", None)
        if isinstance(pending, dict):
            projected = pending.get("projected") or ()
            pts = [(float(c.x), float(c.y)) for c in projected if hasattr(c, "x") and hasattr(c, "y")]
            if pts:
                return pts
        scorer = getattr(planner, "_frontier_scorer", None)
        frontiers = getattr(scorer, "_frontiers", None) if scorer is not None else None
        if frontiers:
            return [(float(f.center_world[0]), float(f.center_world[1])) for f in frontiers]
        return None

    def _get_rejected_overlay(self) -> list[tuple[float, float, float]] | None:
        backends = getattr(self._agent, "_backends", None)
        planner = backends.get("SemanticPlannerModule") if backends is not None else None
        rejected = getattr(planner, "_visual_rejected_positions", None) if planner is not None else None
        return list(rejected) if rejected else None

    def get_memory(self) -> OnlineSceneMemory:
        backends = getattr(self._agent, "_backends", None)
        planner = backends.get("SemanticPlannerModule") if backends is not None else None
        mem = getattr(planner, "world_memory", None) if planner is not None else None
        if isinstance(mem, OnlineSceneMemory):
            return mem
        return self._fallback_memory

    def bind_context(self, context: tuple[str, str, int] | None) -> None:
        self._fallback_memory.bind_context(context)
        self._world.clear_viewport()

    def world_summary(self) -> str:
        pos = getattr(self._agent, "_robot_pos", (0.0, 0.0, 0.0))
        mem = self.get_memory()
        summary = mem.summarize_for_prompt((float(pos[0]), float(pos[1])))
        snap_count = len(mem.snapshots)
        node_count = len(mem.nodes)
        visited_count = len(mem.visited_nodes)
        if not summary and snap_count == 0 and node_count == 0 and visited_count == 0:
            return ""
        counts = f"landmarks={node_count}, snapshots={snap_count}"
        if visited_count > 0:
            counts += f", visited_nodes={visited_count}"
        parts = [p for p in (summary, counts) if p]
        return " | ".join(parts)[:240]

    def world_state_block(self, run: Any = None) -> dict[str, Any]:
        """Build a compact state-preserving spatial + clause ledger block with map_revision."""
        pos = getattr(self._agent, "_robot_pos", (0.0, 0.0, 0.0))
        rx, ry = float(pos[0]), float(pos[1])
        mem = self.get_memory()
        summary = mem.summarize_for_prompt((rx, ry))
        lines: list[str] = [
            f"[WORLD_MEMORY rev={mem.revision}] landmarks={len(mem.nodes)} snapshots={len(mem.snapshots)}"
            + (f" | {summary}" if summary else " (empty)")
        ]
        if mem.visited_nodes:
            v_parts: list[str] = []
            for vn in mem.visited_nodes[-4:]:
                rej = f" rej={','.join(vn.rejected_branches[-2:])}" if vn.rejected_branches else ""
                v_parts.append(f"N{vn.node_id}@{vn.room}({vn.x:.1f},{vn.y:.1f})v{vn.visits}{rej}")
            lines.append("[VISITED_NODES] " + "; ".join(v_parts))
        events = mem.query_events(limit=2) if hasattr(mem, "query_events") else []
        if events:
            ev_s = "; ".join(f"{e['kind']}@{e['place_id']}({e['surprise_score']:.1f})" for e in events)
            lines.append(f"[SURPRISE_EVENTS] {ev_s}")
        meta = getattr(self._agent, "_metacognition", None)
        if meta is not None and callable(getattr(meta, "active_taboo_zones", None)):
            taboos = meta.active_taboo_zones()
            if taboos:
                t_s = "; ".join(f"{t.kind}@({t.center_xy[0]:.1f},{t.center_xy[1]:.1f})" for t in taboos[:3])
                lines.append(f"[TABOO_ZONES] {t_s}")
        ledger = getattr(run, "clause_ledger", None)
        if ledger is not None:
            lines.append("[CLAUSE_LEDGER] " + ledger.compact_block(max_chars=200))
        return {
            "map_revision": mem.revision,
            "block": "\n".join(lines)[:680],
        }

    def drain_visual_artifacts(self) -> list[dict[str, Any]]:
        out = list(self._visual_artifacts)
        self._visual_artifacts.clear()
        return out

    def _record_visual(self, tool_name: str, caption: str, bgr: np.ndarray) -> None:
        self._visual_artifacts.append({"tool": tool_name, "caption": caption, "bgr": bgr.copy()})
        del self._visual_artifacts[:-16]

    def _current_pose(self) -> Any:
        pose = getattr(self._agent, "_current_robot_pose", None)
        if pose is not None:
            return pose
        return tuple(float(v) for v in getattr(self._agent, "_robot_pos", (0.0, 0.0, 0.0)))

    def _current_live_bgr(self) -> np.ndarray | None:
        img = getattr(self._agent, "_observation_image", None)
        if img is None:
            backends = getattr(self._agent, "_backends", None)
            planner = backends.get("SemanticPlannerModule") if backends is not None else None
            img = getattr(planner, "_observation_image", None) if planner is not None else None
        if img is None:
            return None
        try:
            return img.to_bgr().data.copy()
        except Exception:
            return None

    async def _answer_crop_question(self, panel_bgr: np.ndarray, question: str) -> str:
        client = getattr(self._agent, "_llm_client", None)
        if client is None or getattr(client, "supports_vision", False) is not True:
            return ""
        b64 = encode_image_b64(panel_bgr)
        if not b64:
            return ""
        messages = [
            {
                "role": "system",
                "content": (
                    "Answer concisely in 1-2 sentences using ONLY visual evidence in this "
                    "context + zoomed crop panel."
                ),
            },
            {
                "role": "user",
                "content": [
                    {"type": "text", "text": question},
                    {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "high"}},
                ],
            },
        ]
        try:
            reply = await client.chat(messages, temperature=0.0)
            return str(reply or "").strip()[:400]
        except Exception as exc:
            logger.debug("inspect_view vision sub-query failed: %s", exc)
            return ""

    def _backend_get(self, name: str) -> Any:
        backends = getattr(self._agent, "_backends", None)
        if backends is None:
            return None
        getter = getattr(backends, "get", None)
        if callable(getter):
            try:
                return getter(name)
            except Exception:
                return None
        return getattr(backends, name, None)

    def _latest_obs(self) -> Any:
        planner = self._backend_get("SemanticPlannerModule")
        return getattr(planner, "_latest_observation", None) if planner is not None else None

    @staticmethod
    def _first_valid_obj(*candidates: Any) -> Any:
        for cand in candidates:
            if cand is not None:
                return cand
        return None

    def _raw_intrinsics_obj(self) -> Any:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_obs()
        return self._first_valid_obj(
            getattr(self._agent, "_camera_intrinsics", None),
            getattr(self._agent, "_K", None),
            getattr(backends, "camera_intrinsics", None) if backends is not None else None,
            getattr(backends, "K", None) if backends is not None else None,
            getattr(obs, "camera_info", None) if obs is not None else None,
        )

    def _current_depth_and_k(self) -> tuple[np.ndarray | None, np.ndarray | None]:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_obs()
        depth = self._first_valid_obj(
            getattr(self._agent, "_observation_depth", None),
            getattr(backends, "depth", None) if backends is not None else None,
            getattr(backends, "latest_depth", None) if backends is not None else None,
            getattr(obs, "depth", None) if obs is not None else None,
        )
        if depth is None:
            return None, None
        raw = getattr(depth, "data", depth)
        d_raw = np.asarray(raw)
        if d_raw.ndim < 2 or d_raw.size == 0:
            return None, None

        k_obj = self._raw_intrinsics_obj()
        if d_raw.dtype.kind in "ui":
            scale_cand = self._first_valid_obj(
                getattr(obs, "depth_scale_m", None) if obs is not None else None,
                getattr(k_obj, "depth_scale", None) if k_obj is not None else None,
            )
            scale = float(scale_cand) if scale_cand is not None else 1.0
            if not math.isfinite(scale) or scale <= 0.0:
                return None, None
            d_arr = d_raw.astype(np.float32) * scale
        else:
            d_arr = np.asarray(d_raw, dtype=np.float32)

        if k_obj is not None:
            k_mat = getattr(k_obj, "K_matrix", k_obj)
            k_arr = np.asarray(k_mat, dtype=np.float64)
            if k_arr.shape == (3, 3) and np.isfinite(k_arr).all() and k_arr[0, 0] > 1e-6 and k_arr[1, 1] > 1e-6:
                return d_arr, k_arr

        h, w = d_arr.shape[:2]
        f = (0.5 * float(w)) / math.tan(math.radians(30.0))
        k_default = np.array(
            [[f, 0.0, 0.5 * float(w - 1)], [0.0, f, 0.5 * float(h - 1)], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        return d_arr, k_default

    def _current_camera_pose(self) -> np.ndarray:
        backends = getattr(self._agent, "_backends", None)
        obs = self._latest_obs()
        for cand in (
            getattr(self._agent, "_observation_map_from_camera", None),
            getattr(self._agent, "_map_from_camera", None),
            getattr(backends, "map_from_camera", None) if backends is not None else None,
            getattr(obs, "map_from_camera", None) if obs is not None else None,
        ):
            if cand is None:
                continue
            mat = np.asarray(cand, dtype=np.float64)
            if mat.shape == (4, 4) and np.isfinite(mat).all():
                return mat.copy()
        return camera_pose_from_robot(self._current_pose())

    def _current_distortion(self) -> np.ndarray | None:
        backends = getattr(self._agent, "_backends", None)
        for cand in (
            getattr(self._agent, "_camera_distortion", None),
            getattr(self._agent, "_D", None),
            getattr(backends, "camera_distortion", None) if backends is not None else None,
            getattr(backends, "D", None) if backends is not None else None,
        ):
            if cand is None:
                continue
            arr = np.asarray(cand, dtype=np.float64).reshape(-1)
            if arr.size > 0 and np.isfinite(arr).all():
                return arr if float(np.max(np.abs(arr))) > 1e-12 else None
        k_obj = self._raw_intrinsics_obj()
        d_vec = getattr(k_obj, "D_vector", None) if k_obj is not None else None
        if d_vec is not None:
            arr = np.asarray(d_vec, dtype=np.float64).reshape(-1)
            if arr.size > 0 and np.isfinite(arr).all() and float(np.max(np.abs(arr))) > 1e-12:
                return arr
        return None

    def _current_robot_xy(self) -> tuple[float, float] | None:
        pose = getattr(self._agent, "_current_robot_pose", None)
        if pose is not None and hasattr(pose, "x") and hasattr(pose, "y"):
            return (float(pose.x), float(pose.y))
        pos = getattr(self._agent, "_robot_pos", None)
        if pos is not None and len(pos) >= 2:
            return (float(pos[0]), float(pos[1]))
        return None

    def handlers(
        self,
        run: Any,
        *,
        navigate_fn: Callable[..., Any],
    ) -> dict[str, Callable[..., Any]]:
        """Return tool handlers bound to one AgentRun."""

        last_query: dict[str, Any] = {}

        def query_world_map(query: str = "", room: str = "") -> str:
            mem = self.get_memory()
            key = (str(query or "").strip().lower(), str(room or "").strip().lower(), mem.revision)
            if last_query.get("key") == key:
                return _json.dumps({
                    "map_revision": mem.revision,
                    "unchanged": True,
                    "landmarks_count": len(mem.nodes),
                    "note": "Map state unchanged since last query; check [WORLD_MEMORY] or take next navigation/search action.",
                }, ensure_ascii=False)
            last_query["key"] = key
            data = self._world.query_world(self._current_pose(), query=query, room=room)
            if not mem.nodes and not mem.snapshots:
                data["note"] = "World memory is empty; proceed with find_object or physical navigation instead of repeating query_world_map."
            return _json.dumps(data, ensure_ascii=False)

        def render_topdown_map(focus_room: str = "", range_m: float = 12.0) -> ToolVisualOutput:
            bgr, payload = self._world.render_topdown(
                self._current_pose(),
                focus_room=focus_room,
                range_m=float(range_m or 12.0),
            )
            caption = "Semantic top-down map (+X North up, +Y West left, 0..1000 ticks)"
            self._record_visual("render_topdown_map", caption, bgr)
            return ToolVisualOutput(
                text=_json.dumps(payload, ensure_ascii=False),
                images=((caption, bgr),),
            )

        async def inspect_view(
            source: str = "live",
            bbox_norm: Sequence[float] | None = None,
            question: str = "",
        ) -> ToolVisualOutput:
            panel_bgr, meta = self._world.inspect_view(
                self._current_live_bgr(),
                source=source,
                bbox_norm=bbox_norm,
            )
            if panel_bgr is None:
                return ToolVisualOutput(text=_json.dumps(meta, ensure_ascii=False))
            caption = f"Zoomed inspection panel ({meta.get('source', source)})"
            self._record_visual("inspect_view", caption, panel_bgr)
            q_text = str(question or "").strip()
            if q_text:
                answer = await self._answer_crop_question(panel_bgr, q_text)
                if answer:
                    meta["vlm_answer"] = answer
            return ToolVisualOutput(
                text=_json.dumps(meta, ensure_ascii=False),
                images=((caption, panel_bgr),),
            )

        async def select_topdown_point(
            u_norm: float,
            v_norm: float,
            yaw_deg: float = 0.0,
        ) -> str:
            try:
                wx, wy = self._world.resolve_topdown_point(float(u_norm), float(v_norm))
            except ValueError as exc:
                return _json.dumps({"accepted": False, "reason": str(exc)}, ensure_ascii=False)
            nav_res = await navigate_fn(x=wx, y=wy, yaw_deg=float(yaw_deg))
            if isinstance(nav_res, str):
                try:
                    parsed = _json.loads(nav_res)
                    if isinstance(parsed, dict):
                        parsed["selected_world_xy"] = [round(wx, 3), round(wy, 3)]
                        return _json.dumps(parsed, ensure_ascii=False)
                except ValueError:
                    pass
            return f"{nav_res} (world_xy=({wx:.2f}, {wy:.2f}))"

        async def backtrack_to_node(
            node_id: int,
            rejected_branch: str = "",
            reason: str = "",
        ) -> str:
            if isinstance(node_id, bool):
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": node_id})
            try:
                idx = int(node_id)
            except (TypeError, ValueError):
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": node_id})
            mem = self.get_memory()
            node = mem.get_visited_node(idx)
            if node is None:
                return _json.dumps({"accepted": False, "reason": "visited_node_not_found", "node_id": idx})
            branch = str(rejected_branch or "").strip()
            if branch:
                mem.mark_branch_rejected(node.node_id, branch)
            nav_res = await navigate_fn(
                x=node.x,
                y=node.y,
                z=node.z,
                yaw_deg=math.degrees(node.yaw),
            )
            if isinstance(nav_res, str):
                try:
                    parsed = _json.loads(nav_res)
                    if isinstance(parsed, dict):
                        parsed["backtrack_node_id"] = node.node_id
                        if reason.strip():
                            parsed["reason"] = reason.strip()
                        return _json.dumps(parsed, ensure_ascii=False)
                except ValueError:
                    pass
            return f"{nav_res} (backtrack_node_id={node.node_id})"

        async def update_clause_state(
            clause_id: int,
            state: str,
            evidence_snapshot_ids: Sequence[str] | None = None,
            note: str = "",
        ) -> str:
            ledger = getattr(run, "clause_ledger", None)
            if ledger is None:
                return _json.dumps({"accepted": False, "reason": "no_multi_clause_ledger"})
            pose_msg = getattr(self._agent, "_current_robot_pose", None)
            robot_xyz: tuple[float, float, float] | None = None
            if pose_msg is not None:
                try:
                    vals = (float(pose_msg.x), float(pose_msg.y), float(pose_msg.z))
                    if all(math.isfinite(v) for v in vals):
                        robot_xyz = vals
                except (TypeError, ValueError, AttributeError):
                    robot_xyz = None
            avail = {s.snapshot_id for s in self.get_memory().snapshots}
            res = ledger.update_clause(
                clause_id,
                state,
                robot_pose=robot_xyz,
                snapshot_ids=evidence_snapshot_ids or (),
                available_snapshot_ids=avail,
                note=note,
            )
            return _json.dumps(res, ensure_ascii=False)

        async def query_pixel_depth(u: float, v: float) -> str:
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            cam_T = self._current_camera_pose()
            dist = self._current_distortion()
            res = _query_pixel_depth(u, v, depth_arr, k_arr, cam_T, D=dist)
            return _json.dumps(res, ensure_ascii=False)

        async def point_to_navigate(
            u: float,
            v: float,
            standoff_m: float = 0.85,
            reason: str = "",
        ) -> str:
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            pose = self._current_pose()
            if hasattr(pose, "x") and hasattr(pose, "y"):
                rz = float(getattr(pose, "z", 0.0) or 0.0)
            else:
                rz = float(pose[2]) if len(pose) > 2 else 0.0
            cam_T = self._current_camera_pose()
            dist = self._current_distortion()
            robot_xy = self._current_robot_xy()
            res = pixel_to_nav_goal(
                u,
                v,
                depth_arr,
                k_arr,
                cam_T,
                robot_xy=robot_xy,
                standoff_m=float(standoff_m or 0.85),
                D=dist,
            )
            if not res.get("ok"):
                return _json.dumps(res, ensure_ascii=False)
            gx, gy = float(res["goal_xy"][0]), float(res["goal_xy"][1])
            gz = float(res.get("goal_z", rz))
            maybe = navigate_fn(
                x=gx,
                y=gy,
                z=gz,
                yaw_deg=math.degrees(float(res.get("goal_yaw", 0.0))),
            )
            nav_res = await maybe if inspect.isawaitable(maybe) else maybe
            if isinstance(nav_res, str):
                try:
                    nav_res = _json.loads(nav_res)
                except ValueError:
                    pass
            res["navigation"] = nav_res
            if reason.strip():
                res["reason"] = reason.strip()
            return _json.dumps(res, ensure_ascii=False)

        async def localize_object_to_map(
            bbox_px: Sequence[float] | None = None,
            u: float | None = None,
            v: float | None = None,
            label: str = "",
            standoff_m: float = 0.85,
        ) -> str:
            depth_arr, k_arr = self._current_depth_and_k()
            if depth_arr is None or k_arr is None:
                return _json.dumps({"ok": False, "error": "depth_unavailable"}, ensure_ascii=False)
            cam_T = self._current_camera_pose()
            dist = self._current_distortion()
            robot_xy = self._current_robot_xy()
            eff_standoff = 0.85 if standoff_m is None else float(standoff_m)
            if bbox_px is not None:
                res = bbox_to_map_coords(
                    bbox_px,
                    depth_arr,
                    k_arr,
                    cam_T,
                    label=str(label or ""),
                    standoff_m=eff_standoff,
                    robot_xy=robot_xy,
                    D=dist,
                )
                return _json.dumps(res, ensure_ascii=False)
            if u is not None and v is not None:
                res = pixel_to_nav_goal(
                    u,
                    v,
                    depth_arr,
                    k_arr,
                    cam_T,
                    robot_xy=robot_xy,
                    standoff_m=eff_standoff,
                    D=dist,
                )
                if res.get("ok"):
                    hx, hy, hz = (float(val) for val in res["hit_xyz"])
                    res = {
                        **res,
                        "frame_id": "map",
                        "label": str(label or ""),
                        "x": round(hx, 3),
                        "y": round(hy, 3),
                        "z": round(hz, 3),
                        "map_xyz": [round(hx, 3), round(hy, 3), round(hz, 3)],
                    }
                return _json.dumps(res, ensure_ascii=False)
            return _json.dumps({"ok": False, "error": "missing_bbox_or_pixel"}, ensure_ascii=False)

        return {
            "query_world_map": query_world_map,
            "render_topdown_map": render_topdown_map,
            "inspect_view": inspect_view,
            "select_topdown_point": select_topdown_point,
            "backtrack_to_node": backtrack_to_node,
            "update_clause_state": update_clause_state,
            "query_pixel_depth": query_pixel_depth,
            "point_to_navigate": point_to_navigate,
            "localize_object_to_map": localize_object_to_map,
        }
