"""Stateless visual Set-of-Mark candidate projection and RGB-D target grounding.

This helper never builds occupancy grids or authorizes robot motion. Native C++
navigation owns 3D map geometry, safe candidate viewpoints (`/nav/semantic/views/request`),
and path feasibility (`preview_plan`); this module only formats visual prompts for the
VLM and projects confirmed image detections into ``ObjectTarget`` hypotheses.
"""

from __future__ import annotations

import json
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np

from decision.semantic_navigation import _rust_kernels as _rk
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.route_review import select_uniform_history
from decision.vision.vlm_scene import encode_image_b64
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.sensor import CameraIntrinsics

_COMPASS_DIRS = ("E", "NE", "N", "NW", "W", "SW", "S", "SE")


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _compass_dir(dx: float, dy: float) -> str:
    ang = math.degrees(math.atan2(dy, dx))
    return _COMPASS_DIRS[int(math.floor((ang + 22.5) / 45.0)) % 8]


def _pose_tuple(robot_pose: PoseStamped | Sequence[float]) -> tuple[float, float, float, float]:
    if isinstance(robot_pose, PoseStamped):
        return float(robot_pose.x), float(robot_pose.y), float(robot_pose.z), float(robot_pose.yaw)
    if len(robot_pose) >= 4:
        return float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), float(robot_pose[3])
    if len(robot_pose) == 3:
        return float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), 0.0
    raise ValueError("robot_pose must carry at least (x, y, z)")


@dataclass(frozen=True)
class VisualSearchCandidate:
    """Labeled native 3D viewpoint candidate with optional camera-frame pixel projection."""

    label: str
    x: float
    y: float
    z: float
    yaw: float
    route_cost_m: float
    visible_cells: int
    score: float
    rel_bearing_deg: float
    compass_dir: str
    pixel_uv: tuple[int, int] | None = None
    semantic_value: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "label": self.label,
            "world_xy": [round(self.x, 3), round(self.y, 3)],
            "world_xyz": [round(self.x, 3), round(self.y, 3), round(self.z, 3)],
            "yaw": round(self.yaw, 4),
            "route_cost_m": round(self.route_cost_m, 2),
            "visible_cells": self.visible_cells,
            "score": round(self.score, 3),
            "semantic_value": round(self.semantic_value, 4),
            "rel_bearing_deg": round(self.rel_bearing_deg, 1),
            "dir": self.compass_dir,
            "pixel_uv": list(self.pixel_uv) if self.pixel_uv is not None else None,
        }


@dataclass(frozen=True)
class VisualSearchDecision:
    """Structured semantic choice parsed from VLM visual-search output."""

    target_visible: bool
    object_point: tuple[float, float] | None
    candidate_id: str | None
    reason: str
    raw_text: str = ""
    affordance_point: tuple[float, float] | None = None
    scene: str = ""
    confidence: str = "high"
    candidate_scores: dict[str, float] = field(default_factory=dict)


def map_affordance_to_candidate(
    affordance_point: tuple[float, float] | None,
    candidates: Sequence[VisualSearchCandidate],
    image_size: tuple[int, int] = (640, 480),
) -> VisualSearchCandidate | None:
    """Snap a 0..1000 affordance point onto the nearest native 3D viewpoint candidate."""
    if affordance_point is None or not candidates:
        return None
    u_norm, v_norm = affordance_point
    w, h = max(1, int(image_size[0])), max(1, int(image_size[1]))
    in_view = [(cand, cand.pixel_uv) for cand in candidates if cand.pixel_uv is not None]
    if in_view:
        px_u = u_norm * 0.001 * w
        px_v = v_norm * 0.001 * h
        return min(in_view, key=lambda pair: math.hypot(pair[1][0] - px_u, pair[1][1] - px_v))[0]
    target_bearing_deg = (500.0 - u_norm) * 0.06
    return min(
        candidates,
        key=lambda cand: abs(_wrap_angle(math.radians(cand.rel_bearing_deg - target_bearing_deg))),
    )


def project_native_view_candidates(
    candidates: Sequence[Mapping[str, Any]],
    robot_pose: PoseStamped | Sequence[float],
    map_from_camera: np.ndarray | None,
    intrinsics: CameraIntrinsics | None,
    *,
    max_candidates: int = 6,
) -> list[VisualSearchCandidate]:
    """Label top native 3D semantic view candidates and project visible ones onto camera pixels."""
    rx, ry, rz, ryaw = _pose_tuple(robot_pose)
    cands = list(candidates)[: max(1, int(max_candidates))]
    if not cands:
        return []
    rust_fn = _rk.get_vision_fn("project_view_candidates")
    if rust_fn is not None:
        raw_vals = np.asarray(
            [
                (
                    float(raw["x"]),
                    float(raw["y"]),
                    float(raw.get("z", rz)),
                    float(raw.get("yaw", 0.0)),
                    float(raw.get("route_cost_m", math.hypot(float(raw["x"]) - rx, float(raw["y"]) - ry))),
                    float(raw.get("score", 0.0)),
                    float(raw.get("semantic_value", 0.0) or 0.0),
                )
                for raw in cands
            ],
            dtype=np.float64,
        )
        cell_counts = [int(raw.get("visible_cells", 0)) for raw in cands]
        mat = np.asarray(map_from_camera, dtype=np.float64) if map_from_camera is not None else None
        intr_tuple = (
            (
                float(intrinsics.fx),
                float(intrinsics.fy),
                float(intrinsics.cx),
                float(intrinsics.cy),
                float(intrinsics.width),
                float(intrinsics.height),
            )
            if intrinsics is not None
            else None
        )
        rows = rust_fn(
            raw_vals,
            cell_counts,
            rx,
            ry,
            rz,
            ryaw,
            mat,
            intr_tuple,
            max(1, int(max_candidates)),
        )
        return [VisualSearchCandidate(*row) for row in rows]

    cam_from_map: np.ndarray | None = None
    if map_from_camera is not None:
        mat = np.asarray(map_from_camera, dtype=np.float64)
        if mat.shape == (4, 4) and np.isfinite(mat).all():
            try:
                cam_from_map = np.linalg.inv(mat)
            except np.linalg.LinAlgError:
                cam_from_map = None

    raw_items: list[tuple[float, float, float, float, float, int, float, float, str, tuple[int, int] | None, float]] = []
    for raw in cands:
        cx = float(raw["x"])
        cy = float(raw["y"])
        cz = float(raw.get("z", rz))
        cyaw = float(raw.get("yaw", 0.0))
        route_cost_m = float(raw.get("route_cost_m", math.hypot(cx - rx, cy - ry)))
        visible_cells = int(raw.get("visible_cells", 0))
        score = float(raw.get("score", 0.0))
        sem_val = float(raw.get("semantic_value", 0.0) or 0.0)
        dx, dy = cx - rx, cy - ry
        bearing_deg = math.degrees(_wrap_angle(math.atan2(dy, dx) - ryaw))
        compass = _compass_dir(dx, dy)

        pixel_uv: tuple[int, int] | None = None
        if cam_from_map is not None and intrinsics is not None and intrinsics.fx > 0.0 and intrinsics.fy > 0.0:
            pt_cam = (cam_from_map @ np.array([cx, cy, cz, 1.0], dtype=np.float64))[:3]
            if pt_cam[2] > 0.5:
                u = int(round(intrinsics.fx * pt_cam[0] / pt_cam[2] + intrinsics.cx))
                v = int(round(intrinsics.fy * pt_cam[1] / pt_cam[2] + intrinsics.cy))
                if 20 <= u <= (intrinsics.width - 20) and 20 <= v <= (intrinsics.height - 20):
                    pixel_uv = (u, v)

        raw_items.append((cx, cy, cz, cyaw, route_cost_m, visible_cells, score, bearing_deg, compass, pixel_uv, sem_val))

    # Visible views run left to right, followed by off-screen views in bearing order.
    ordered = sorted(raw_items, key=lambda item: (0, item[9][0]) if item[9] is not None else (1, abs(item[7])))

    return [
        VisualSearchCandidate(
            label=chr(ord("A") + idx),
            x=cx,
            y=cy,
            z=cz,
            yaw=cyaw,
            route_cost_m=route_cost,
            visible_cells=vis,
            score=score,
            rel_bearing_deg=bearing,
            compass_dir=compass,
            pixel_uv=uv,
            semantic_value=sem_val,
        )
        for idx, (cx, cy, cz, cyaw, route_cost, vis, score, bearing, compass, uv, sem_val) in enumerate(ordered)
    ]


def annotate_view_candidates_som(
    bgr: np.ndarray,
    candidates: Sequence[VisualSearchCandidate],
    *,
    step_idx: int,
    instruction: str,
    status_text: str = "",
) -> np.ndarray:
    """Overlay Set-of-Mark viewpoint badges and 0..1000 pointing ticks onto a BGR frame."""
    ascii_inst = "".join(ch if 32 <= ord(ch) < 127 else "" for ch in instruction).strip()
    ascii_status = "".join(ch if 32 <= ord(ch) < 127 else "" for ch in status_text).strip() if status_text else ""
    header = (
        f"Step {step_idx}"
        + (f" | {ascii_inst}" if ascii_inst else "")
        + (f" | {ascii_status}" if ascii_status else "")
    )[:72]
    rust_fn = _rk.get_vision_fn("annotate_som_bgr")
    if rust_fn is not None:
        in_uv = [
            (int(c.pixel_uv[0]), int(c.pixel_uv[1]), c.label, float(c.route_cost_m))
            for c in candidates
            if c.pixel_uv is not None
        ]
        off_screen = [
            (float(c.rel_bearing_deg), c.label, float(c.route_cost_m))
            for c in candidates
            if c.pixel_uv is None
        ]
        annotated: np.ndarray = rust_fn(np.ascontiguousarray(bgr, dtype=np.uint8), in_uv, off_screen, header)
        return annotated

    canvas = bgr.copy()
    h, w = canvas.shape[:2]

    for norm_v in (250, 500, 750):
        px = int(round(norm_v * 0.001 * w))
        py = int(round(norm_v * 0.001 * h))
        cv2.line(canvas, (px, h - 8), (px, h), (180, 190, 200), 1)
        cv2.line(canvas, (0, py), (8, py), (180, 190, 200), 1)
        cv2.putText(canvas, str(norm_v), (px - 10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (200, 210, 220), 1)

    off_left: list[str] = []
    off_right: list[str] = []
    for cand in candidates:
        if cand.pixel_uv is not None:
            u, v = cand.pixel_uv
            cv2.circle(canvas, (u, v), 16, (18, 18, 18), -1)
            cv2.circle(canvas, (u, v), 14, (0, 215, 255), -1)
            cv2.circle(canvas, (u, v), 16, (255, 255, 255), 2)
            cv2.putText(canvas, cand.label, (u - 7, v + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (12, 12, 12), 2)
            pill = f"{cand.route_cost_m:.1f}m"
            cv2.rectangle(canvas, (u - 22, v + 17), (u + 24, v + 32), (20, 24, 28), -1)
            cv2.putText(canvas, pill, (u - 19, v + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (240, 240, 240), 1)
        else:
            tag = f"{cand.label} ({cand.route_cost_m:.1f}m, {cand.rel_bearing_deg:+.0f}deg)"
            if cand.rel_bearing_deg >= 0.0:
                off_left.append(f"<- {tag}")
            else:
                off_right.append(f"{tag} ->")

    for row, txt in enumerate(off_left[:4]):
        y = 46 + row * 19
        cv2.rectangle(canvas, (6, y - 13), (188, y + 4), (20, 24, 30), -1)
        cv2.putText(canvas, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (130, 230, 255), 1)
    for row, txt in enumerate(off_right[:4]):
        y = 46 + row * 19
        cv2.rectangle(canvas, (max(8, w - 194), y - 13), (w - 6, y + 4), (20, 24, 30), -1)
        cv2.putText(canvas, txt, (max(10, w - 190), y), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (130, 230, 255), 1)

    cv2.rectangle(canvas, (0, 0), (w, 28), (18, 22, 26), -1)
    cv2.putText(canvas, header, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 244, 248), 1)
    return canvas


_VISUAL_SEARCH_SYSTEM_PROMPT = (
    "You are the high-level semantic navigation planner for a mobile robot in an unseen environment.\n"
    "Native 3D planning already guarantees every candidate viewpoint A..F is reachable and collision-checked.\n"
    "Your goal may be a specific object, an attribute/relational description, a room/landmark, or a functional location.\n"
    "Output ONLY valid JSON with these keys:\n"
    '{"scene": "5-12 words: current space type and visible landmarks", '
    '"target_visible": bool, "confidence": "high"|"medium"|"low", '
    '"object_point": [u, v] or null, "affordance_point": [u, v] or null, '
    '"candidate_scores": {"A": 0..10}, '
    '"candidate_id": "A".."F" or null, "reason": "15-25 words comparing cues, target attributes, or frontiers"}\n'
    "Rules:\n"
    "1. Coordinates [u, v] are normalized 0..1000 on the first-person camera view (u=0 left..1000 right, v=0 top..1000 bottom). "
    "When target_visible=true, place object_point cleanly inside the target's visible solid surface "
    "(above the ground-contact edge unless the requested target itself lies on the floor).\n"
    "2. Set target_visible=true and confidence='high' ONLY when the observed object or landmark clearly satisfies ALL requested category, "
    "scale/tier, attribute, and spatial-relation constraints at reliable proximity (<=12 m) with unambiguous 3D physical identity—not a flat background wall/panel, "
    "shadow, or lookalike distractor (e.g., do NOT confuse a waist-high rolling drawer cart or cabinet with a tall multi-tier storage rack, "
    "a single-seat armchair with a multi-seat sofa, or a framed painting/window/laptop with a television). If a plausible cue is distant (>12 m), heavily occluded, "
    "or seen from an ambiguous single-surface angle where category/scale cannot yet be verified, use confidence='medium' (not 'high') and pick a frontier to inspect closer.\n"
    "3. When candidates A..F are provided (along with any heading-up minimap, frontier snapshot collage showing historical views toward A..F, "
    "and room/landmark topology summary), inspect all views to identify room types and openings. Score every listed candidate A..F in "
    "candidate_scores from 0 to 10 by semantic likelihood of leading to the target "
    "(8-10: doorway or room context strongly consistent with the goal; 5: neutral unexplored area; "
    "0-2: closed dead end, already-covered region, or mismatched room). "
    "Balance room-object commonsense with unexplored coverage and set candidate_id to your best choice."
)


def _xy_tail_array(items: Sequence[Sequence[float]], tail: int) -> np.ndarray:
    pts = [(float(p[0]), float(p[1])) for p in list(items)[-tail:] if len(p) >= 2]
    return np.asarray(pts, dtype=np.float64) if pts else np.empty((0, 2), dtype=np.float64)


def render_topdown_minimap(
    robot_pose: PoseStamped | Sequence[float],
    candidates: Sequence[VisualSearchCandidate],
    *,
    views: Sequence[Mapping[str, Any]] = (),
    visited_goals: Sequence[Sequence[float]] = (),
    rejected_targets: Sequence[Sequence[float]] = (),
    demoted_targets: Sequence[Sequence[float]] = (),
    size: int = 320,
    range_m: float = 18.0,
) -> np.ndarray:
    """Render a compact heading-up exploration minimap to aid VLM semantic ranking (advisory only)."""
    rx, ry, _rz, ryaw = _pose_tuple(robot_pose)
    cand_xy = (
        np.asarray([(float(c.x), float(c.y)) for c in candidates], dtype=np.float64)
        if candidates
        else np.empty((0, 2), dtype=np.float64)
    )
    cand_labels = [str(c.label) for c in candidates]
    view_rows: list[tuple[float, float, float, float, float]] = []
    for view in list(views)[-48:]:
        try:
            vx, vy = float(view["x"]), float(view["y"])
            vyaw = float(view["yaw"])
            vrng = max(1.5, min(14.0, float(view.get("range_m", 8.0))))
            vfov = max(0.3, min(math.pi, float(view.get("horizontal_fov_rad", 1.1))))
        except (KeyError, TypeError, ValueError):
            continue
        view_rows.append((vx, vy, vyaw, vrng, vfov))
    views_arr = (
        np.asarray(view_rows, dtype=np.float64)
        if view_rows
        else np.empty((0, 5), dtype=np.float64)
    )
    return _rk.render_topdown_minimap(
        rx,
        ry,
        ryaw,
        cand_xy,
        cand_labels,
        views_arr,
        _xy_tail_array(visited_goals, 12),
        _xy_tail_array(rejected_targets, 8),
        _xy_tail_array(demoted_targets, 8),
        size=int(size),
        range_m=float(range_m),
    )


def rank_search_candidates(
    candidates: Sequence[VisualSearchCandidate],
    decision: VisualSearchDecision,
    *,
    image_size: tuple[int, int] = (640, 480),
) -> list[VisualSearchCandidate]:
    """Combine VLM semantic scores and native geometric efficiency to rank frontier viewpoints."""
    cands = list(candidates)
    if not cands:
        return []
    if decision.target_visible and decision.confidence != "high" and decision.object_point is not None:
        aligned = map_affordance_to_candidate(decision.object_point, cands, image_size)
        if aligned is not None:
            return [aligned, *(c for c in cands if c.label != aligned.label)]

    effs = [
        c.score / ((max(0.0, c.route_cost_m) + 3.0) * (1.0 + abs(c.rel_bearing_deg) / 90.0))
        for c in cands
    ]
    max_eff = max(effs) if effs and max(effs) > 0.0 else 1.0
    scored = [decision.candidate_scores[c.label] for c in cands if c.label in decision.candidate_scores]
    if len(scored) >= 2:
        spread = max(scored) - min(scored)
        has_viable = any(v >= 4.0 for v in scored)
        w_sem = 0.70 if spread >= 2.0 else 0.25
        w_geo = 1.0 - w_sem
        ranked = sorted(
            zip(cands, effs, strict=True),
            key=lambda pair: (
                0 if (has_viable and decision.candidate_scores.get(pair[0].label, 5.0) <= 2.0) else 1,
                w_sem * (decision.candidate_scores.get(pair[0].label, 5.0) / 10.0)
                + w_geo * (pair[1] / max_eff)
                + (0.02 if pair[0].label == decision.candidate_id else 0.0),
                pair[1],
            ),
            reverse=True,
        )
        return [cand for cand, _ in ranked]

    chosen_id = decision.candidate_id
    if chosen_id is None and decision.affordance_point is not None:
        mapped = map_affordance_to_candidate(decision.affordance_point, cands, image_size)
        if mapped is not None:
            chosen_id = mapped.label
    if chosen_id:
        for cand in cands:
            if cand.label == chosen_id:
                return [cand, *(other for other in cands if other.label != chosen_id)]
    sem_vals = [float(c.semantic_value) for c in cands]
    if len(cands) >= 2 and (max(sem_vals) - min(sem_vals)) >= 0.04:
        ranked = sorted(
            zip(cands, effs, strict=True),
            key=lambda pair: (float(pair[0].semantic_value), pair[1]),
            reverse=True,
        )
        return [cand for cand, _ in ranked]
    return cands


def _snap_attr(snap: Any, key: str, default: Any = None) -> Any:
    if isinstance(snap, Mapping):
        return snap.get(key, default)
    return getattr(snap, key, default)


def render_frontier_snapshots(
    candidates: Sequence[VisualSearchCandidate],
    snapshots: Sequence[Any],
    *,
    fov_deg: float = 79.0,
    max_tiles: int = 6,
) -> np.ndarray | None:
    """Build a labeled collage of the best historical frames looking toward frontier candidates."""
    if not candidates or not snapshots:
        return None
    rust_fn = _rk.get_vision_fn("render_frontier_collage")
    if rust_fn is not None:
        cand_slice = list(candidates)[: max(1, int(max_tiles))]
        valid_snaps = [
            (
                bgr,
                float(_snap_attr(s, "x")),
                float(_snap_attr(s, "y")),
                float(_snap_attr(s, "yaw")),
                str(_snap_attr(s, "note", "") or "").strip(),
            )
            for s in snapshots
            if (bgr := _snap_attr(s, "bgr")) is not None and getattr(bgr, "size", 0) > 0
        ]
        if not valid_snaps:
            return None
        cand_xy = np.asarray([(float(c.x), float(c.y)) for c in cand_slice], dtype=np.float64)
        cand_labels = [c.label for c in cand_slice]
        cand_costs = [float(c.route_cost_m) for c in cand_slice]
        cand_sems = [float(c.semantic_value) for c in cand_slice]
        snap_xyyaw = np.asarray([(x, y, yaw) for _, x, y, yaw, _ in valid_snaps], dtype=np.float64)
        snap_bgrs = [b for b, _, _, _, _ in valid_snaps]
        snap_notes = [n for _, _, _, _, n in valid_snaps]
        collage: np.ndarray | None = rust_fn(
            cand_xy,
            cand_labels,
            cand_costs,
            cand_sems,
            snap_xyyaw,
            snap_bgrs,
            snap_notes,
            float(fov_deg),
            max(1, int(max_tiles)),
        )
        return collage
    half_fov_rad = math.radians(max(20.0, float(fov_deg)) * 0.48)
    tan_half = max(0.1, math.tan(math.radians(max(20.0, float(fov_deg)) * 0.5)))
    tw, th = 240, 180
    hdr_h = 24
    tiles: list[np.ndarray] = []

    for cand in list(candidates)[: max(1, int(max_tiles))]:
        best_snap: Any = None
        best_ang = 0.0
        best_score = -1.0
        for snap in snapshots:
            bgr = _snap_attr(snap, "bgr")
            if bgr is None or getattr(bgr, "size", 0) == 0:
                continue
            sx = float(_snap_attr(snap, "x"))
            sy = float(_snap_attr(snap, "y"))
            syaw = float(_snap_attr(snap, "yaw"))
            dx = float(cand.x) - sx
            dy = float(cand.y) - sy
            dist = math.hypot(dx, dy)
            if dist < 0.6 or dist > 8.5:
                continue
            ang_err = _wrap_angle(math.atan2(dy, dx) - syaw)
            if abs(ang_err) > half_fov_rad:
                continue
            view_score = (math.cos(ang_err) ** 2) / (1.0 + 0.25 * abs(dist - 2.5))
            if view_score > best_score:
                best_score = view_score
                best_snap = snap
                best_ang = ang_err
        if best_snap is None:
            continue

        snap_bgr = _snap_attr(best_snap, "bgr")
        tile = cv2.resize(snap_bgr, (tw, th), interpolation=cv2.INTER_LINEAR)
        u_px = int(np.clip(tw * 0.5 - tw * 0.5 * math.tan(best_ang) / tan_half, 14.0, tw - 14.0))
        y_mark = int(round(th * 0.56))
        cv2.circle(tile, (u_px, y_mark), 13, (20, 20, 20), -1, cv2.LINE_AA)
        cv2.circle(tile, (u_px, y_mark), 11, (0, 220, 255), -1, cv2.LINE_AA)
        cv2.putText(tile, cand.label[:2], (u_px - 6, y_mark + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (12, 12, 12), 2)

        cv2.rectangle(tile, (0, 0), (tw, hdr_h), (18, 22, 26), -1)
        hdr = f"{cand.label} | {cand.route_cost_m:.1f}m | sem={cand.semantic_value:.2f}"
        cv2.putText(tile, hdr[:28], (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 240, 246), 1)
        note = str(_snap_attr(best_snap, "note", "") or "").strip()
        if note:
            cv2.rectangle(tile, (0, th - 18), (tw, th), (18, 22, 26), -1)
            cv2.putText(tile, note[:30], (6, th - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 220, 240), 1)
        tiles.append(tile)

    if not tiles:
        return None
    cols = 2 if len(tiles) <= 4 else 3
    rows = (len(tiles) + cols - 1) // cols
    blank = np.full((th, tw, 3), (22, 24, 28), dtype=np.uint8)
    grid_rows = []
    for r in range(rows):
        row_tiles = [tiles[r * cols + c] if (r * cols + c) < len(tiles) else blank for c in range(cols)]
        grid_rows.append(np.hstack(row_tiles))
    return np.vstack(grid_rows)


def visual_search_messages(
    instruction: str,
    som_bgr: np.ndarray,
    candidates: Sequence[VisualSearchCandidate],
    robot_pose: PoseStamped | Sequence[float],
    *,
    recent_actions: Sequence[str] = (),
    history_frames: Sequence[tuple[int, str, str]] = (),
    rejected_targets: Sequence[tuple[float, float, float]] = (),
    demoted_targets: Sequence[tuple[float, float, float]] = (),
    scene_memory: Sequence[str] = (),
    topo_summary: str = "",
    critic_notes: Sequence[str] = (),
    topdown_bgr: np.ndarray | None = None,
    frontier_collage_bgr: np.ndarray | None = None,
    som_b64: str | None = None,
    reference_url: str = "",
) -> list[dict[str, Any]]:
    """Build multimodal VLM messages for open-vocabulary semantic navigation and candidate ranking."""
    som_b64 = som_b64 if som_b64 else encode_image_b64(som_bgr)
    if not som_b64:
        raise ValueError("visual search SoM image encoding failed")
    rx, ry, _rz, ryaw = _pose_tuple(robot_pose)
    effs = [
        c.score / ((c.route_cost_m + 3.0) * (1.0 + abs(c.rel_bearing_deg) / 90.0))
        for c in candidates
    ]
    best_eff = max(effs, default=0.0)
    c_lines = [
        f"{c.label}: score={c.score:.0f} eff={eff:.0f}"
        f"{f' sem={c.semantic_value:.2f}' if c.semantic_value > 0.0 else ''}"
        f"{' [BEST eff]' if len(candidates) > 1 and eff == best_eff > 0.0 else ''} "
        f"visible_cells={c.visible_cells} route_cost={c.route_cost_m:.1f}m "
        f"bearing={c.rel_bearing_deg:+.0f}deg dir={c.compass_dir} "
        f"xy=({c.x:.1f},{c.y:.1f}) ({'in-view' if c.pixel_uv is not None else 'off-screen'})"
        for c, eff in zip(candidates, effs, strict=True)
    ]
    rejected_line = (
        "Confirmed non-target areas (exclude nearby hits): "
        + ", ".join(f"({p[0]:.1f}, {p[1]:.1f})" for p in list(rejected_targets)[-6:])
        + "\n"
        if rejected_targets
        else ""
    )
    demoted_line = (
        "Previously inconclusive areas (re-inspect only from a clearer new angle): "
        + ", ".join(f"({p[0]:.1f}, {p[1]:.1f})" for p in list(demoted_targets)[-6:])
        + "\n"
        if demoted_targets
        else ""
    )
    memory_line = f"Observed landmarks: {'; '.join(scene_memory[-6:])}.\n" if scene_memory else ""
    topo_text = topo_summary.strip()
    topo_line = f"Topology context: {topo_text[:280]}\n" if topo_text else ""
    critic_line = (
        "Execution alerts: " + "; ".join(str(note).strip() for note in list(critic_notes)[-3:] if str(note).strip()) + "\n"
        if critic_notes
        else ""
    )
    summary = (
        f"Task: '{instruction}'.\n"
        f"Robot pose: x={rx:.2f}m, y={ry:.2f}m, yaw={math.degrees(ryaw):.0f}deg.\n"
        f"Recent steps: {', '.join(recent_actions[-4:]) or 'none'}.\n"
        f"{memory_line}"
        f"{topo_line}"
        f"{rejected_line}"
        f"{demoted_line}"
        f"{critic_line}"
        "Native 3D viewpoint candidates (reachable from current pose):\n" + ("\n".join(c_lines) if c_lines else "none")
    )
    content: list[dict[str, Any]] = []
    for old_step, old_b64, old_note in select_uniform_history(history_frames, max_frames=4):
        content.append({"type": "text", "text": f"Previous step {old_step} ({old_note}):"})
        content.append(
            {
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{old_b64}", "detail": "low"},
            }
        )
    if topdown_bgr is not None:
        td_b64 = encode_image_b64(topdown_bgr)
        if td_b64:
            content.append({
                "type": "text",
                "text": "Heading-up exploration minimap (robot=green triangle, light cones=explored FOV, A..F=candidates, red X=rejected):",
            })
            content.append({
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{td_b64}", "detail": "low"},
            })
    if frontier_collage_bgr is not None:
        fc_b64 = encode_image_b64(frontier_collage_bgr)
        if fc_b64:
            content.append({
                "type": "text",
                "text": "Frontier snapshots (HISTORICAL views toward candidates A..F — use ONLY to choose candidate_id; NEVER set target_visible=true or object_point from these historical tiles):",
            })
            content.append({
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{fc_b64}", "detail": "high"},
            })
    if reference_url:
        content.extend([
            {"type": "text", "text": (
                "Selected object (HISTORICAL crop). Look for this specific item using its visible details. "
                "Its side in the old photo may have changed. Only point in the next LIVE image. "
                "Do not choose arbitrarily between indistinguishable objects."
            )},
            {"type": "image_url", "image_url": {"url": reference_url, "detail": "high"}},
        ])
    content.append({"type": "text", "text": summary + "\nCurrent Set-of-Mark camera view (set target_visible=true and object_point ONLY if the target is clearly visible in THIS live view):"})
    content.append(
        {
            "type": "image_url",
            "image_url": {
                "url": f"data:image/jpeg;base64,{som_b64}",
                "detail": "high",
            },
        }
    )
    return [
        {"role": "system", "content": _VISUAL_SEARCH_SYSTEM_PROMPT},
        {"role": "user", "content": content},
    ]


def _clamp_norm_point(raw: Any) -> tuple[float, float] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) < 2:
        return None
    try:
        u = float(raw[0])
        v = float(raw[1])
    except (TypeError, ValueError):
        return None
    if not (math.isfinite(u) and math.isfinite(v)):
        return None
    if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0 and (u > 0.0 or v > 0.0):
        u *= 1000.0
        v *= 1000.0
    return float(max(0.0, min(1000.0, u))), float(max(0.0, min(1000.0, v)))


def parse_visual_search_decision(text: str) -> VisualSearchDecision:
    """Parse JSON visual-search response defensively."""
    raw = str(text or "").strip()
    cleaned = re.sub(r"^```(?:json)?\s*|\s*```$", "", raw, flags=re.IGNORECASE | re.DOTALL).strip()
    data: dict[str, Any] = {}
    match = re.search(r"\{[\s\S]*\}", cleaned)
    if match:
        try:
            parsed = json.loads(match.group(0))
            if isinstance(parsed, dict):
                data = parsed
        except json.JSONDecodeError:
            data = {}

    cid = data.get("candidate_id") or data.get("frontier_id")
    cid_norm: str | None = None
    if isinstance(cid, str):
        token = cid.strip().upper()
        if len(token) == 1 and "A" <= token <= "Z":
            cid_norm = token

    target_vis = bool(data.get("target_visible", False))
    raw_conf = str(data.get("confidence") or "").strip().lower()
    confidence = raw_conf if raw_conf in {"high", "medium", "low"} else ("high" if target_vis else "low")
    scores: dict[str, float] = {}
    raw_scores = data.get("candidate_scores")
    if isinstance(raw_scores, Mapping):
        for k, v in raw_scores.items():
            tok = str(k).strip().upper()
            if len(tok) == 1 and "A" <= tok <= "Z":
                try:
                    val = float(v)
                except (TypeError, ValueError):
                    continue
                if math.isfinite(val):
                    scores[tok] = float(max(0.0, min(10.0, val)))

    return VisualSearchDecision(
        target_visible=target_vis,
        object_point=_clamp_norm_point(data.get("object_point")),
        candidate_id=cid_norm,
        reason=str(data.get("reason") or ("parse_fallback" if not data else ""))[:180],
        raw_text=raw,
        affordance_point=_clamp_norm_point(data.get("affordance_point")),
        scene=str(data.get("scene") or "").strip()[:120],
        confidence=confidence,
        candidate_scores=scores,
    )


def _project_patch_world_points(
    iu_c: int,
    iv_c: int,
    rad: int,
    depth_f32: np.ndarray,
    intrinsics: CameraIntrinsics,
    mat: np.ndarray,
    min_depth: float,
    max_depth: float,
    depth_scale: float = 1.0,
) -> np.ndarray:
    if (
        depth_f32 is None
        or getattr(depth_f32, "ndim", 0) != 2
        or intrinsics is None
        or intrinsics.fx <= 0.0
        or intrinsics.fy <= 0.0
        or mat is None
    ):
        return np.empty((0, 3), dtype=np.float64)
    return _rk.project_patch_world_points(
        int(iu_c),
        int(iv_c),
        int(rad),
        depth_f32,
        float(intrinsics.fx),
        float(intrinsics.fy),
        float(intrinsics.cx),
        float(intrinsics.cy),
        mat,
        float(min_depth),
        float(max_depth),
        depth_scale=float(depth_scale),
    )


def project_visual_point_to_target(
    u_norm: float,
    v_norm: float,
    depth_f32: np.ndarray,
    intrinsics: CameraIntrinsics,
    map_from_camera: np.ndarray,
    *,
    object_id: str,
    label: str,
    min_depth: float = 0.35,
    max_depth: float = 20.0,
    min_z: float | None = None,
    max_z: float | None = None,
    max_depth_iqr_m: float | None = 0.85,
    depth_scale: float = 1.0,
) -> tuple[ObjectTarget, tuple[int, int, int, int]] | None:
    """Back-project normalized [0, 1000] image coords to a map-frame ObjectTarget and image bbox."""
    if (
        depth_f32 is None
        or getattr(depth_f32, "ndim", 0) != 2
        or intrinsics is None
        or intrinsics.fx <= 0.0
        or intrinsics.fy <= 0.0
        or map_from_camera is None
    ):
        return None
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return None
    res = _rk.project_visual_point(
        float(u_norm),
        float(v_norm),
        depth_f32,
        float(intrinsics.fx),
        float(intrinsics.fy),
        float(intrinsics.cx),
        float(intrinsics.cy),
        mat,
        min_depth=float(min_depth),
        max_depth=float(max_depth),
        min_z=None if min_z is None else float(min_z),
        max_z=None if max_z is None else float(max_z),
        max_depth_iqr_m=None if max_depth_iqr_m is None else float(max_depth_iqr_m),
        depth_scale=float(depth_scale),
    )
    if res is None:
        return None
    world_pt, bbox = res
    target = ObjectTarget(
        object_id=str(object_id),
        label=str(label),
        position=(float(world_pt[0]), float(world_pt[1]), float(world_pt[2])),
    )
    return target, (int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3]))


def project_bbox_to_target(
    bbox: Sequence[int],
    depth_f32: np.ndarray,
    intrinsics: CameraIntrinsics,
    map_from_camera: np.ndarray,
    *,
    object_id: str,
    label: str,
    min_depth: float = 0.35,
    max_depth: float = 20.0,
    min_z: float | None = None,
    max_z: float | None = None,
    depth_scale: float = 1.0,
) -> tuple[ObjectTarget, tuple[int, int, int, int]] | None:
    """Back-project foreground depth cluster inside a 2D bbox into a map-frame ObjectTarget."""
    if (
        depth_f32 is None
        or getattr(depth_f32, "ndim", 0) != 2
        or intrinsics is None
        or intrinsics.fx <= 0.0
        or intrinsics.fy <= 0.0
        or map_from_camera is None
        or len(bbox) < 4
    ):
        return None
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return None
    res = _rk.project_bbox_target(
        float(bbox[0]),
        float(bbox[1]),
        float(bbox[2]),
        float(bbox[3]),
        depth_f32,
        float(intrinsics.fx),
        float(intrinsics.fy),
        float(intrinsics.cx),
        float(intrinsics.cy),
        mat,
        min_depth=float(min_depth),
        max_depth=float(max_depth),
        min_z=None if min_z is None else float(min_z),
        max_z=None if max_z is None else float(max_z),
        depth_scale=float(depth_scale),
    )
    if res is None:
        return None
    world_pt, clamped = res
    target = ObjectTarget(
        object_id=str(object_id),
        label=str(label),
        position=(float(world_pt[0]), float(world_pt[1]), float(world_pt[2])),
    )
    return target, (int(clamped[0]), int(clamped[1]), int(clamped[2]), int(clamped[3]))


def project_target_to_bbox(
    target_xyz: Sequence[float],
    map_from_camera: np.ndarray,
    intrinsics: CameraIntrinsics | None,
    *,
    half_extent_m: float = 0.8,
    detections: Sequence[tuple[int, int, int, int]] = (),
) -> tuple[int, int, int, int] | None:
    """Re-project a 3D map-frame hypothesis into current camera pixels for fresh verification."""
    if intrinsics is None or intrinsics.fx <= 0.0 or intrinsics.fy <= 0.0:
        return None
    if intrinsics.width <= 4 or intrinsics.height <= 4:
        return None
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return None
    try:
        cam_from_map = np.linalg.inv(mat)
    except np.linalg.LinAlgError:
        return None

    tx, ty, tz = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])
    if not all(math.isfinite(v) for v in (tx, ty, tz)):
        return None
    pt_cam = (cam_from_map @ np.array([tx, ty, tz, 1.0], dtype=np.float64))[:3]
    if not np.isfinite(pt_cam).all() or pt_cam[2] <= 0.25:
        return None

    cu = int(round(intrinsics.fx * pt_cam[0] / pt_cam[2] + intrinsics.cx))
    cv = int(round(intrinsics.fy * pt_cam[1] / pt_cam[2] + intrinsics.cy))
    if detections:
        # A projected window can cover several nearby instances, or the entire frame.
        covering = [box for box in detections if box[0] <= cu < box[2] and box[1] <= cv < box[3]]
        return covering[0] if len(covering) == 1 else None
    hw = max(36, int(round(intrinsics.fx * float(half_extent_m) / pt_cam[2])))
    hh = max(36, int(round(intrinsics.fy * float(half_extent_m) / pt_cam[2])))
    x0 = max(0, cu - hw)
    y0 = max(0, cv - hh)
    x1 = min(int(intrinsics.width), cu + hw)
    y1 = min(int(intrinsics.height), cv + hh)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None
    return x0, y0, x1, y1
