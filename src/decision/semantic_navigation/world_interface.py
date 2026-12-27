"""Lightweight 3DWorld-Nav interface over OnlineSceneMemory.

Provides world-aligned semantic top-down rendering, pixel-to-world [u, v]
unprojection, side-by-side live/historical view crop inspection, and query
summaries without building a separate geometry engine or bypassing native
navigation ownership.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Any

import cv2

from decision.semantic_navigation import _rust_kernels as _rk
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.numpy_compat import np

_LANDMARK_COLORS: dict[str, tuple[int, int, int]] = {
    "doorway": (255, 220, 40),
    "sofa": (80, 175, 255),
    "couch": (80, 175, 255),
    "bed": (210, 140, 255),
    "toilet": (245, 245, 160),
    "sink": (235, 210, 120),
    "television": (120, 140, 255),
    "chair": (140, 220, 140),
    "armchair": (140, 220, 140),
    "dining table": (110, 195, 235),
    "desk": (135, 185, 235),
    "refrigerator": (220, 220, 220),
    "houseplant": (90, 225, 110),
    "laptop": (240, 190, 110),
    "coffee cart": (100, 185, 250),
    "tool chest": (95, 210, 255),
    "tool cart": (95, 210, 255),
    "workbench": (140, 195, 230),
    "server rack": (225, 150, 120),
    "fire extinguisher": (70, 90, 245),
    "first aid kit": (90, 235, 175),
    "hard hat": (80, 220, 250),
    "cable reel": (160, 195, 235),
    "hand truck": (180, 200, 210),
}
_LANDMARK_COLORS_LIST: list[tuple[str, tuple[int, int, int]]] = list(_LANDMARK_COLORS.items())


def _pose_xy_z_yaw(robot_pose: PoseStamped | Sequence[float] | None) -> tuple[float, float, float, float]:
    if robot_pose is None:
        return 0.0, 0.0, 0.0, 0.0
    if isinstance(robot_pose, PoseStamped):
        return float(robot_pose.x), float(robot_pose.y), float(robot_pose.z), float(robot_pose.yaw)
    if len(robot_pose) >= 4:
        return float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), float(robot_pose[3])
    if len(robot_pose) == 3:
        return float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2]), 0.0
    if len(robot_pose) >= 2:
        return float(robot_pose[0]), float(robot_pose[1]), 0.0, 0.0
    return 0.0, 0.0, 0.0, 0.0


@dataclass(frozen=True)
class WorldTopdownMeta:
    """Metric calibration between a rendered semantic top-down map and world XY."""

    center_x: float
    center_y: float
    range_m: float
    size_px: int = 512
    orientation: str = "north_up"

    @property
    def scale_px_per_m(self) -> float:
        return (float(self.size_px) * 0.44) / max(1e-6, float(self.range_m))

    def world_to_px_float(self, x: float, y: float) -> tuple[float, float]:
        half = 0.5 * float(self.size_px)
        scale = self.scale_px_per_m
        # LingTu map frame: +X North (up), +Y West (left).
        px = half - (float(y) - self.center_y) * scale
        py = half - (float(x) - self.center_x) * scale
        return px, py

    def world_to_px(self, x: float, y: float) -> tuple[int, int]:
        px, py = self.world_to_px_float(x, y)
        return int(round(px)), int(round(py))

    def world_to_norm(self, x: float, y: float) -> tuple[float, float]:
        px, py = self.world_to_px_float(x, y)
        denom = max(1.0, float(self.size_px))
        return (px / denom) * 1000.0, (py / denom) * 1000.0

    def unproject_norm(self, u_norm: float, v_norm: float) -> tuple[float, float]:
        u = float(u_norm)
        v = float(v_norm)
        if not (math.isfinite(u) and math.isfinite(v)):
            raise ValueError("top-down coordinates must be finite")
        if not (0.0 <= u <= 1000.0 and 0.0 <= v <= 1000.0):
            raise ValueError("top-down coordinates must lie within [0, 1000]")
        half = 0.5 * float(self.size_px)
        scale = self.scale_px_per_m
        px = u * 0.001 * float(self.size_px)
        py = v * 0.001 * float(self.size_px)
        world_x = self.center_x - (py - half) / scale
        world_y = self.center_y - (px - half) / scale
        return world_x, world_y


def _choose_topdown_viewport(
    memory: OnlineSceneMemory,
    rx: float,
    ry: float,
    focus_xy: tuple[float, float] | None,
    range_m: float,
) -> tuple[float, float, float]:
    pts: list[tuple[float, float]] = [(rx, ry)]
    for node in memory.nodes:
        pts.append((node.x, node.y))
    for snap in memory.snapshots:
        pts.append((snap.x, snap.y))
    for vnode in memory.visited_nodes:
        pts.append((vnode.x, vnode.y))

    if focus_xy is not None:
        cx, cy = float(focus_xy[0]), float(focus_xy[1])
    else:
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))

    span = max(abs(px - cx) for px, _ in pts)
    span = max(span, max(abs(py - cy) for _, py in pts))
    eff_range = max(float(range_m), min(24.0, span * 1.18 + 1.5))
    eff_range = float(max(6.0, min(24.0, eff_range)))
    return cx, cy, eff_range


def _to_xy2_array(pts: Sequence[Any] | np.ndarray | None) -> np.ndarray | None:
    if pts is None:
        return None
    if isinstance(pts, np.ndarray):
        if pts.size == 0:
            return None
        if pts.ndim == 2 and pts.shape[1] >= 2:
            return np.ascontiguousarray(pts[:, :2], dtype=np.float64)
        return np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    rows: list[tuple[float, float]] = []
    for item in pts:
        if isinstance(item, Mapping):
            if "x" in item and "y" in item:
                rows.append((float(item["x"]), float(item["y"])))
        elif len(item) >= 2:
            rows.append((float(item[0]), float(item[1])))
    return np.asarray(rows, dtype=np.float64) if rows else None


def _unpack_occupancy_overlay(
    raw: Any,
    origin_x: float,
    origin_y: float,
    res_m: float,
) -> tuple[np.ndarray | None, float, float, float]:
    if raw is None:
        return None, origin_x, origin_y, res_m
    if isinstance(raw, Mapping):
        grid = raw.get("grid", raw.get("occ_grid"))
        ox = float(raw.get("origin_x", raw.get("occ_origin_x", origin_x)))
        oy = float(raw.get("origin_y", raw.get("occ_origin_y", origin_y)))
        res = float(raw.get("res_m", raw.get("occ_res_m", res_m)))
        return grid, ox, oy, res
    if isinstance(raw, (tuple, list)) and len(raw) >= 4:
        return raw[0], float(raw[1]), float(raw[2]), float(raw[3])
    return raw, origin_x, origin_y, res_m


def _boxes_overlap(
    a: tuple[int, int, int, int],
    b: tuple[int, int, int, int],
    margin: int = 5,
) -> bool:
    return not (
        a[2] + margin <= b[0]
        or a[0] >= b[2] + margin
        or a[3] + margin <= b[1]
        or a[1] >= b[3] + margin
    )


def plan_topdown_label_boxes(
    requests: Sequence[tuple[int, int, str, tuple[int, int, int], float, int]],
    size_px: int,
    *,
    reserved_boxes: Sequence[tuple[int, int, int, int]] = (),
    avoid_mask: np.ndarray | None = None,
) -> list[dict[str, Any]]:
    """Place top-down labels without 2D bounding-box overlaps using radial offset search.

    Each request is ``(anchor_x, anchor_y, text, color_bgr, font_scale, priority)`` where
    smaller ``priority`` values are placed first. When ``avoid_mask`` is given (e.g.
    occupied wall geometry), placements that stay off ``avoid_mask`` are preferred first.
    """
    occupied: list[tuple[int, int, int, int]] = [tuple(int(v) for v in b) for b in reserved_boxes]
    font = cv2.FONT_HERSHEY_SIMPLEX
    pad_x, pad_y = 4, 3
    base_offsets: tuple[tuple[int, int], ...] = (
        (8, -6),
        (8, 14),
        (-1, -6),   # sentinel: left of anchor (-w - 8)
        (-1, 14),   # sentinel: left-below
        (-2, -14),  # sentinel: centered above
        (-2, 18),   # sentinel: centered below
    )
    ring_radii = (24, 38, 54, 72)
    ring_angles = (0.0, 0.785, -0.785, 1.571, -1.571, 2.356, -2.356, math.pi)
    has_mask = avoid_mask is not None and getattr(avoid_mask, "shape", ())[:2] == (size_px, size_px)
    placed: list[dict[str, Any]] = []

    ordered = sorted(enumerate(requests), key=lambda item: (item[1][5], item[0]))
    for _, (ax, ay, raw_text, color, font_scale, priority) in ordered:
        text = "".join(ch if 32 <= ord(ch) < 127 else "" for ch in str(raw_text or "")).strip()
        if not text:
            continue
        if ax < -16 or ay < -16 or ax >= size_px + 16 or ay >= size_px + 16:
            continue
        (tw, th), baseline = cv2.getTextSize(text, font, float(font_scale), 1)
        bw = tw + 2 * pad_x
        bh = th + baseline + 2 * pad_y

        candidates: list[tuple[int, int]] = []
        for ox, oy in base_offsets:
            if ox == -1:
                candidates.append((ax - bw - 10, ay + oy - bh // 2))
            elif ox == -2:
                candidates.append((ax - bw // 2, ay + oy - bh // 2))
            else:
                candidates.append((ax + ox + 2, ay + oy - bh // 2))
        for rad in ring_radii:
            for ang in ring_angles:
                cx_t = int(round(ax + rad * math.cos(ang))) - bw // 2
                cy_t = int(round(ay + rad * math.sin(ang))) - bh // 2
                candidates.append((cx_t, cy_t))

        chosen_box: tuple[int, int, int, int] | None = None
        fallback_box: tuple[int, int, int, int] | None = None
        fallback_hits = 10**9
        for bx0, by0 in candidates:
            bx1 = bx0 + bw
            by1 = by0 + bh
            if bx0 < 4 or by0 < 4 or bx1 > size_px - 4 or by1 > size_px - 4:
                continue
            # Include 1px pill border in collision check so adjacent pill borders never touch.
            padded = (bx0 - 1, by0 - 1, bx1 + 1, by1 + 1)
            if any(_boxes_overlap(padded, occ) for occ in occupied):
                continue
            cand = (bx0, by0, bx1, by1)
            if has_mask:
                hits = int(np.count_nonzero(avoid_mask[by0:by1, bx0:bx1]))
                if hits == 0:
                    chosen_box = cand
                    break
                if hits < fallback_hits:
                    fallback_hits = hits
                    fallback_box = cand
            else:
                chosen_box = cand
                break
        if chosen_box is None:
            chosen_box = fallback_box
        if chosen_box is None:
            continue
        occupied.append((chosen_box[0] - 1, chosen_box[1] - 1, chosen_box[2] + 1, chosen_box[3] + 1))
        placed.append({
            "anchor": (ax, ay),
            "box": chosen_box,
            "text": text,
            "color": tuple(int(c) for c in color),
            "font_scale": float(font_scale),
            "baseline": int(baseline),
            "pad_x": pad_x,
            "pad_y": pad_y,
            "priority": int(priority),
        })
    return placed


def _draw_topdown_labels(
    canvas: np.ndarray,
    placed: Sequence[Mapping[str, Any]],
) -> None:
    """Render collision-free backing pills, subtle leader lines, and crisp labels."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    # Draw leader lines behind all label boxes first so lines never slice across another label pill.
    for item in placed:
        ax, ay = item["anchor"]
        bx0, by0, bx1, by1 = item["box"]
        nearest_x = max(bx0, min(bx1, ax))
        nearest_y = max(by0, min(by1, ay))
        if math.hypot(ax - nearest_x, ay - nearest_y) > 10.0:
            cv2.line(canvas, (ax, ay), (nearest_x, nearest_y), (110, 120, 132), 1, cv2.LINE_AA)
    for item in placed:
        bx0, by0, bx1, by1 = item["box"]
        col = item["color"]
        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (20, 24, 30), -1)
        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (68, 76, 88), 1)
        tx = bx0 + int(item["pad_x"])
        ty = by1 - int(item["pad_y"]) - int(item["baseline"])
        cv2.putText(
            canvas,
            item["text"],
            (tx, ty),
            font,
            float(item["font_scale"]),
            col,
            1,
            cv2.LINE_AA,
        )


def render_semantic_topdown(
    memory: OnlineSceneMemory,
    robot_pose: PoseStamped | Sequence[float] | None,
    *,
    focus_xy: tuple[float, float] | None = None,
    range_m: float = 12.0,
    size_px: int = 512,
    occ_grid: np.ndarray | None = None,
    occ_origin_x: float = 0.0,
    occ_origin_y: float = 0.0,
    occ_res_m: float = 0.20,
    frontier_xy: Sequence[Any] | np.ndarray | None = None,
    rejected_xy: Sequence[Any] | np.ndarray | None = None,
) -> tuple[np.ndarray, WorldTopdownMeta]:
    """Render a north-up (+X up, +Y left) metric top-down map with non-overlapping labels."""
    sz = max(256, int(size_px))
    rx, ry, _rz, ryaw = _pose_xy_z_yaw(robot_pose)

    if occ_grid is None:
        occ_hook = getattr(memory, "occupancy_overlay", None)
        if occ_hook is not None:
            raw_occ = occ_hook() if callable(occ_hook) else occ_hook
            occ_grid, occ_origin_x, occ_origin_y, occ_res_m = _unpack_occupancy_overlay(
                raw_occ, occ_origin_x, occ_origin_y, occ_res_m,
            )
    if frontier_xy is None:
        f_hook = getattr(memory, "frontier_overlay", None)
        if f_hook is not None:
            frontier_xy = f_hook() if callable(f_hook) else f_hook
    if rejected_xy is None:
        r_hook = getattr(memory, "rejected_overlay", None)
        if r_hook is not None:
            rejected_xy = r_hook() if callable(r_hook) else r_hook

    snapshots = memory.snapshots
    snap_xyyaw = (
        np.asarray([(s.x, s.y, s.yaw) for s in snapshots], dtype=np.float64)
        if snapshots
        else np.empty((0, 3), dtype=np.float64)
    )
    snap_tags = [s.snapshot_id.replace("snap_", "S") for s in snapshots]

    occ_arr: np.ndarray | None = None
    if occ_grid is not None and float(occ_res_m) > 0.0:
        cand_occ = np.asarray(occ_grid)
        if cand_occ.ndim == 2 and cand_occ.shape[0] > 0 and cand_occ.shape[1] > 0:
            occ_arr = cand_occ

    frontier_arr = _to_xy2_array(frontier_xy)
    rejected_arr = _to_xy2_array(rejected_xy)

    cx, cy, eff_range = _choose_topdown_viewport(memory, rx, ry, focus_xy, range_m)
    meta = WorldTopdownMeta(center_x=cx, center_y=cy, range_m=eff_range, size_px=sz)

    clusters = memory.room_clusters(anchor_xy=(rx, ry))[:8]
    cluster_xy = (
        np.asarray([(float(c["x"]), float(c["y"])) for c in clusters], dtype=np.float64)
        if clusters
        else np.empty((0, 2), dtype=np.float64)
    )
    cluster_tags = [
        str(c["room"]).upper() if c["room"] != "unknown" else "AREA"
        for c in clusters
    ]

    nodes = sorted(memory.nodes, key=lambda n: (n.label == "doorway", n.hits, n.conf), reverse=True)[:32]
    lm_xy = (
        np.asarray([(n.x, n.y) for n in nodes], dtype=np.float64)
        if nodes
        else np.empty((0, 2), dtype=np.float64)
    )
    lm_is_doorway = (
        np.asarray([1 if n.label == "doorway" else 0 for n in nodes], dtype=np.uint8)
        if nodes
        else np.empty((0,), dtype=np.uint8)
    )
    lm_bgr = (
        np.asarray([_LANDMARK_COLORS.get(n.label, (200, 185, 135)) for n in nodes], dtype=np.uint8)
        if nodes
        else np.empty((0, 3), dtype=np.uint8)
    )

    vnodes = memory.visited_nodes[:32]
    empty_tags_snap = [""] * len(snapshots)
    empty_tags_cluster = [""] * len(clusters)
    empty_tags_lm = [""] * len(nodes)

    # Render base metric map, occupancy, camera cones, and markers via fast Rust/Python kernel without stacked text.
    canvas = _rk.render_semantic_topdown(
        rx,
        ry,
        ryaw,
        cx,
        cy,
        eff_range,
        sz,
        snap_xyyaw,
        empty_tags_snap,
        cluster_xy,
        empty_tags_cluster,
        lm_xy,
        lm_is_doorway,
        lm_bgr,
        empty_tags_lm,
        np.empty((0, 2), dtype=np.float64),
        np.empty((0,), dtype=np.int64),
        occ_grid=occ_arr,
        occ_origin_x=float(occ_origin_x),
        occ_origin_y=float(occ_origin_y),
        occ_res_m=float(occ_res_m),
        frontier_xy=None,
        rejected_xy=rejected_arr,
    )

    # Draw topological breadcrumb trail and node markers before placing text.
    if len(vnodes) >= 2:
        pts_px = [meta.world_to_px(v.x, v.y) for v in vnodes]
        for p0, p1 in pairwise(pts_px):
            cv2.line(canvas, p0, p1, (165, 145, 70), 1, cv2.LINE_AA)
    cur_nid = getattr(memory, "current_node_id", None)
    for v in vnodes:
        vx, vy = meta.world_to_px(v.x, v.y)
        if 0 <= vx < sz and 0 <= vy < sz:
            vcol = (240, 225, 120) if v.node_id == cur_nid else (195, 175, 95)
            cv2.circle(canvas, (vx, vy), 4, vcol, -1, cv2.LINE_AA)
            cv2.circle(canvas, (vx, vy), 4, (30, 35, 42), 1, cv2.LINE_AA)

    if frontier_arr is not None and len(frontier_arr) > 0:
        for fxy in frontier_arr[:24]:
            fx, fy = meta.world_to_px(float(fxy[0]), float(fxy[1]))
            if 0 <= fx < sz and 0 <= fy < sz:
                diamond = np.array([[fx, fy - 5], [fx + 5, fy], [fx, fy + 5], [fx - 5, fy]], dtype=np.int32)
                cv2.fillPoly(canvas, [diamond], (0, 210, 255))
                cv2.polylines(canvas, [diamond], True, (25, 30, 36), 1, cv2.LINE_AA)

    # Reserve robot marker, top-left north header, and metric axis gutters.
    rpx, rpy = meta.world_to_px(rx, ry)
    reserved: list[tuple[int, int, int, int]] = [
        (rpx - 12, rpy - 12, rpx + 12, rpy + 12),
        (0, 0, min(sz, 165), 24),
        (0, 0, 44, sz),
        (0, max(0, sz - 22), sz, sz),
    ]
    requests: list[tuple[int, int, str, tuple[int, int, int], float, int]] = []

    kept_room_px: list[tuple[str, int, int]] = []
    for c, tag in zip(clusters, cluster_tags):
        px, py = meta.world_to_px(float(c["x"]), float(c["y"]))
        rkey = str(tag).upper()
        # Deduplicate tightly clustered identical room badges while keeping distinct rooms.
        if any(rt == rkey and math.hypot(px - rx_p, py - ry_p) < 55.0 for rt, rx_p, ry_p in kept_room_px):
            continue
        kept_room_px.append((rkey, px, py))
        requests.append((px, py, tag, (175, 225, 255), 0.42, 0))

    places_store = getattr(memory, "_places", None)
    if places_store is not None and len(clusters) < 6:
        seen_rooms = {str(c.get("room", "")).lower() for c in clusters}
        for pnode in getattr(places_store, "_nodes", {}).values():
            if getattr(pnode, "level", 1) != 1 or pnode.room_label.lower() in seen_rooms:
                continue
            px, py = meta.world_to_px(pnode.center_xy[0], pnode.center_xy[1])
            if 10 <= px <= sz - 10 and 10 <= py <= sz - 10:
                requests.append((px, py, pnode.room_label.upper(), (175, 225, 255), 0.40, 1))
                seen_rooms.add(pnode.room_label.lower())

    for n in nodes:
        px, py = meta.world_to_px(n.x, n.y)
        reserved.append((px - 4, py - 4, px + 4, py + 4))
        col = _LANDMARK_COLORS.get(n.label, (200, 185, 135))
        prio = 2 if n.label == "doorway" else (3 if n.confirmed else 6)
        requests.append((px, py, f"{n.label[:12]}({n.x:.1f},{n.y:.1f})", col, 0.35, prio))

    for v in vnodes:
        px, py = meta.world_to_px(v.x, v.y)
        prio = 2 if v.node_id == cur_nid else 4
        requests.append((px, py, f"N{int(v.node_id)}", (240, 225, 120), 0.36, prio))

    for s, tag in zip(snapshots, snap_tags):
        px, py = meta.world_to_px(s.x, s.y)
        requests.append((px, py, tag, (170, 235, 200), 0.35, 5))

    if frontier_arr is not None:
        for fi, fxy in enumerate(frontier_arr[:12]):
            px, py = meta.world_to_px(float(fxy[0]), float(fxy[1]))
            reserved.append((px - 6, py - 6, px + 6, py + 6))
            requests.append((px, py, f"F{fi}", (0, 215, 255), 0.35, 4))

    wall_mask = np.all(canvas == (195, 205, 215), axis=2) if occ_arr is not None else None
    placed = plan_topdown_label_boxes(requests, sz, reserved_boxes=reserved, avoid_mask=wall_mask)
    _draw_topdown_labels(canvas, placed)
    return canvas, meta


def _normalize_bbox_norm(bbox_norm: Sequence[float] | None) -> list[float]:
    if bbox_norm is None or len(bbox_norm) < 4:
        return [250.0, 200.0, 750.0, 800.0]
    vals = [float(v) for v in bbox_norm[:4]]
    if not all(math.isfinite(v) for v in vals):
        return [250.0, 200.0, 750.0, 800.0]
    if 0.0 < max(vals) <= 1.0 and min(vals) >= 0.0:
        vals = [v * 1000.0 for v in vals]
    x0, x1 = min(vals[0], vals[2]), max(vals[0], vals[2])
    y0, y1 = min(vals[1], vals[3]), max(vals[1], vals[3])
    pad_x = max(10.0, 0.05 * (x1 - x0))
    pad_y = max(10.0, 0.05 * (y1 - y0))
    x0, x1 = x0 - pad_x, x1 + pad_x
    y0, y1 = y0 - pad_y, y1 + pad_y
    if (x1 - x0) < 40.0:
        mid_x = 0.5 * (x0 + x1)
        x0, x1 = mid_x - 20.0, mid_x + 20.0
    if (y1 - y0) < 40.0:
        mid_y = 0.5 * (y0 + y1)
        y0, y1 = mid_y - 20.0, mid_y + 20.0
    x0 = max(0.0, min(960.0, x0))
    y0 = max(0.0, min(960.0, y0))
    x1 = max(x0 + 40.0, min(1000.0, x1))
    y1 = max(y0 + 40.0, min(1000.0, y1))
    return [round(x0, 1), round(y0, 1), round(x1, 1), round(y1, 1)]


def render_snapshot_crop(
    bgr: np.ndarray,
    bbox_norm: Sequence[float] | None = None,
    *,
    title: str = "",
    crop_override: np.ndarray | None = None,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Render a 640x240 side-by-side context + zoomed crop inspection panel."""
    if bgr is None or getattr(bgr, "size", 0) == 0:
        raise ValueError("image cannot be empty for crop inspection")
    h, w = bgr.shape[:2]
    norm_box = _normalize_bbox_norm(bbox_norm)
    px0 = max(0, min(w - 16, int(round(norm_box[0] * 0.001 * w))))
    py0 = max(0, min(h - 16, int(round(norm_box[1] * 0.001 * h))))
    px1 = max(px0 + 16, min(w, int(round(norm_box[2] * 0.001 * w))))
    py1 = max(py0 + 16, min(h, int(round(norm_box[3] * 0.001 * h))))

    tile_w, tile_h = 320, 240
    hdr_h = 22
    body_h = tile_h - hdr_h

    # Left tile: full view with bbox overlay and 0..1000 edge ticks.
    left = np.full((tile_h, tile_w, 3), 22, dtype=np.uint8)
    left_body = cv2.resize(bgr, (tile_w, body_h), interpolation=cv2.INTER_AREA)
    lx0 = int(round(px0 / max(1, w) * tile_w))
    ly0 = int(round(py0 / max(1, h) * body_h))
    lx1 = int(round(px1 / max(1, w) * tile_w))
    ly1 = int(round(py1 / max(1, h) * body_h))
    cv2.rectangle(left_body, (lx0, ly0), (min(tile_w - 1, lx1), min(body_h - 1, ly1)), (0, 220, 255), 2)
    for tick in (250, 500, 750):
        tx = int(round(tick * 0.001 * tile_w))
        ty = int(round(tick * 0.001 * body_h))
        cv2.line(left_body, (tx, body_h - 6), (tx, body_h), (185, 195, 210), 1)
        cv2.line(left_body, (0, ty), (6, ty), (185, 195, 210), 1)
    left[hdr_h:, :] = left_body
    left_hdr = "".join(ch if 32 <= ord(ch) < 127 else "" for ch in (title or "context"))[:38]
    cv2.putText(left, left_hdr, (8, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 240, 246), 1)

    # Right tile: zoomed aspect-preserving crop.
    right = np.full((tile_h, tile_w, 3), 22, dtype=np.uint8)
    has_override = crop_override is not None and getattr(crop_override, "size", 0) > 0
    crop = crop_override if has_override else bgr[py0:py1, px0:px1]
    ch, cw = crop.shape[:2]
    scale = min(float(tile_w - 8) / max(1, cw), float(body_h - 8) / max(1, ch))
    zw = max(8, min(tile_w - 4, int(round(cw * scale))))
    zh = max(8, min(body_h - 4, int(round(ch * scale))))
    interp = cv2.INTER_AREA if scale < 1.0 else cv2.INTER_CUBIC
    zoomed = cv2.resize(crop, (zw, zh), interpolation=interp)
    ox = (tile_w - zw) // 2
    oy = hdr_h + (body_h - zh) // 2
    right[oy : oy + zh, ox : ox + zw] = zoomed
    cv2.rectangle(right, (ox, oy), (ox + zw - 1, oy + zh - 1), (0, 220, 255), 1)
    right_lbl = "zoom crop (hi-res)" if has_override else "zoom crop"
    cv2.putText(right, right_lbl, (8, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 220, 255), 1)

    panel = np.hstack([left, right])
    return panel, {"bbox_norm": norm_box, "crop_px": [px0, py0, px1, py1]}


class WorldInterface:
    """Stateful helper exposing spatial queries, top-down pointing, and crop zoom."""

    def __init__(
        self,
        memory_getter: Callable[[], OnlineSceneMemory],
        *,
        occupancy_getter: Callable[[], Any] | None = None,
        frontier_getter: Callable[[], Any] | None = None,
        rejected_getter: Callable[[], Any] | None = None,
    ) -> None:
        self._memory_getter = memory_getter
        self._occupancy_getter = occupancy_getter
        self._frontier_getter = frontier_getter
        self._rejected_getter = rejected_getter
        self._last_topdown_meta: WorldTopdownMeta | None = None

    def recollect_view(
        self,
        site: str,
        *,
        azimuth_rad: float = 0.0,
        elevation_rad: float = 0.32,
        distance_m: float = 1.4,
        size: tuple[int, int] = (320, 240),
    ) -> tuple[np.ndarray | None, dict[str, Any]]:
        """Render a novel-view spatial recollection for a remembered site."""
        mem = self._memory_getter()
        recollect_fn = getattr(mem, "recollect_site_view", None)
        if not callable(recollect_fn):
            return None, {"ok": False, "error": "splat_recollection_unavailable", "site": site}
        key = str(site or "").strip()
        bgr, meta = recollect_fn(
            key,
            azimuth_rad=azimuth_rad,
            elevation_rad=elevation_rad,
            distance_m=distance_m,
            size=size,
        )
        if bgr is not None or not key:
            return bgr, meta
        # Allow landmark label or room queries to resolve their stored splat site/zone key.
        candidates: list[str] = []
        if callable(getattr(mem, "query_landmarks", None)):
            for lm in mem.query_landmarks(key, limit=4):
                cand = str(lm.get("site") or "").strip()
                if cand and cand not in candidates:
                    candidates.append(cand)
        if callable(getattr(mem, "query_places", None)):
            for pl in mem.query_places(key, limit=4):
                pid = str(pl.get("place_id") or "").strip()
                if pid and pid not in candidates:
                    candidates.append(pid)
        for cand in candidates:
            bgr_c, meta_c = recollect_fn(
                cand,
                azimuth_rad=azimuth_rad,
                elevation_rad=elevation_rad,
                distance_m=distance_m,
                size=size,
            )
            if bgr_c is not None:
                return bgr_c, meta_c
        return bgr, meta

    def query_place_freshness(
        self,
        place_or_room: str = "",
        query_concept: str = "",
        *,
        now_ts: float | None = None,
    ) -> dict[str, Any]:
        """Inspect DejaVenu freshness, ECROM prevalence, and surprise events for a zone."""
        mem = self._memory_getter()
        places = getattr(mem, "_places", None)
        if places is None or not getattr(places, "_nodes", None):
            return {"ok": False, "error": "no_recorded_places"}
        target = str(place_or_room or "").strip()
        node = places._nodes.get(target) if target else None
        if node is None and target and callable(getattr(mem, "query_places", None)):
            matches = mem.query_places(target, limit=1)
            if matches:
                node = places._nodes.get(str(matches[0].get("place_id") or ""))
        if node is None and target:
            low = target.lower()
            node = next(
                (n for n in places._nodes.values() if n.room_label.lower() == low or n.name.lower() == low),
                None,
            )
        if node is None and not target:
            node = max(places._nodes.values(), key=lambda n: float(getattr(n, "updated_ts", 0.0)))
        if node is None:
            return {"ok": False, "error": f"place_not_found:{target}"}

        snaps = getattr(mem, "_snapshots", ()) or ()
        archive = getattr(mem, "_archive", ()) or ()
        meta = getattr(mem, "metacognition", None)
        clock_cands: list[float] = []
        for s in snaps:
            clock_cands.append(float(getattr(s, "ts", 0.0) or 0.0))
        for a in archive:
            raw_a = a.get("ts", a.get("timestamp", 0.0)) if isinstance(a, dict) else getattr(a, "ts", getattr(a, "timestamp", 0.0))
            clock_cands.append(float(raw_a or 0.0))
        for n in places._nodes.values():
            clock_cands.append(float(getattr(n, "updated_ts", 0.0) or 0.0))
        if meta is not None and getattr(meta, "_last_ts", None) is not None:
            clock_cands.append(float(getattr(meta, "_last_ts", 0.0) or 0.0))
        max_mem_ts = max((v for v in clock_cands if math.isfinite(v) and v > 0.0), default=0.0)
        if now_ts is not None:
            eff_ts = float(now_ts)
        elif max_mem_ts > 1e9:
            eff_ts = time.time()
        elif max_mem_ts > 0.0:
            eff_ts = max_mem_ts
        else:
            eff_ts = time.time()

        freshness = float(places.freshness_at(node.place_id, eff_ts))
        age_s = max(0.0, eff_ts - float(node.updated_ts)) if float(node.updated_ts) > 0.0 else 0.0
        out: dict[str, Any] = {
            "ok": True,
            "place_id": node.place_id,
            "room": node.room_label,
            "name": node.name,
            "visits": int(node.visits),
            "freshness": round(freshness, 3),
            "staleness": round(1.0 - freshness, 3),
            "age_s": round(age_s, 1),
            "objects": list(node.labels[:12]),
        }
        concept = str(query_concept or "").strip()
        if concept and callable(getattr(mem, "zone_prevalence", None)):
            out["prevalence"] = mem.zone_prevalence(node.place_id, concept, now_ts=eff_ts)
        if callable(getattr(mem, "query_events", None)):
            out["events"] = mem.query_events(place_id=node.place_id, limit=5)
        return out

    def clear_viewport(self) -> None:
        self._last_topdown_meta = None

    def query_world(
        self,
        robot_pose: PoseStamped | Sequence[float] | None,
        *,
        query: str = "",
        room: str = "",
    ) -> dict[str, Any]:
        mem = self._memory_getter()
        rx, ry, rz, ryaw = _pose_xy_z_yaw(robot_pose)
        return {
            "map_revision": mem.revision,
            "robot": {
                "x": round(rx, 3),
                "y": round(ry, 3),
                "z": round(rz, 3),
                "yaw_deg": round(math.degrees(ryaw), 1),
            },
            "rooms": mem.room_clusters(anchor_xy=(rx, ry))[:8],
            "landmarks": mem.query_landmarks(query, room=room, limit=12),
            "snapshots": mem.list_snapshots(room=room, label=query, limit=10),
            "visited_nodes": mem.visited_node_table((rx, ry, rz, ryaw), limit=10),
            "summary": mem.summarize_for_prompt((rx, ry)),
        }

    def render_topdown(
        self,
        robot_pose: PoseStamped | Sequence[float] | None,
        *,
        focus_room: str = "",
        range_m: float = 12.0,
        size_px: int = 512,
        occ_grid: np.ndarray | None = None,
        occ_origin_x: float = 0.0,
        occ_origin_y: float = 0.0,
        occ_res_m: float = 0.20,
        frontier_xy: Sequence[Any] | np.ndarray | None = None,
        rejected_xy: Sequence[Any] | np.ndarray | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        mem = self._memory_getter()
        rx, ry, _rz, _ryaw = _pose_xy_z_yaw(robot_pose)
        focus_xy: tuple[float, float] | None = None
        room_f = str(focus_room or "").strip().lower()
        clusters = mem.room_clusters(anchor_xy=(rx, ry))
        if room_f:
            for cluster in clusters:
                if cluster["room"].lower() == room_f:
                    focus_xy = (float(cluster["x"]), float(cluster["y"]))
                    break
        if occ_grid is None and self._occupancy_getter is not None:
            occ_grid, occ_origin_x, occ_origin_y, occ_res_m = _unpack_occupancy_overlay(
                self._occupancy_getter(), occ_origin_x, occ_origin_y, occ_res_m,
            )
        if frontier_xy is None and self._frontier_getter is not None:
            frontier_xy = self._frontier_getter()
        if rejected_xy is None and self._rejected_getter is not None:
            rejected_xy = self._rejected_getter()
        bgr, meta = render_semantic_topdown(
            mem,
            robot_pose,
            focus_xy=focus_xy,
            range_m=range_m,
            size_px=size_px,
            occ_grid=occ_grid,
            occ_origin_x=occ_origin_x,
            occ_origin_y=occ_origin_y,
            occ_res_m=occ_res_m,
            frontier_xy=frontier_xy,
            rejected_xy=rejected_xy,
        )
        self._last_topdown_meta = meta

        visible_landmarks: list[dict[str, Any]] = []
        for lm in mem.query_landmarks(room=focus_room, limit=12):
            u, v = meta.world_to_norm(lm["x"], lm["y"])
            visible_landmarks.append({
                "label": lm["label"],
                "room": lm["room"],
                "world_xy": [lm["x"], lm["y"]],
                "map_uv_norm": [round(u, 1), round(v, 1)],
                "hits": lm["hits"],
            })
        ru, rv = meta.world_to_norm(rx, ry)
        payload = {
            "orientation": meta.orientation,
            "center_xy": [round(meta.center_x, 3), round(meta.center_y, 3)],
            "range_m": round(meta.range_m, 2),
            "robot_uv_norm": [round(ru, 1), round(rv, 1)],
            "rooms": clusters[:6],
            "landmarks": visible_landmarks,
        }
        return bgr, payload

    def resolve_topdown_point(self, u_norm: float, v_norm: float) -> tuple[float, float]:
        if self._last_topdown_meta is None:
            raise ValueError("render_topdown_map must be called before selecting a top-down point")
        return self._last_topdown_meta.unproject_norm(u_norm, v_norm)

    def inspect_view(
        self,
        live_bgr: np.ndarray | None,
        *,
        source: str = "live",
        bbox_norm: Sequence[float] | None = None,
    ) -> tuple[np.ndarray | None, dict[str, Any]]:
        mem = self._memory_getter()
        src_key = str(source or "live").strip() or "live"
        target_bgr: np.ndarray | None = None
        crop_override: np.ndarray | None = None
        crop_source = "live"
        source_crop_size: list[int] | None = None
        sub_crop_size: list[int] | None = None
        meta_out: dict[str, Any] = {"source": src_key}
        if src_key.lower() == "live":
            target_bgr = live_bgr
            title = "live"
        else:
            snap = mem.get_snapshot(src_key)
            if snap is None:
                return None, {"ok": False, "error": f"snapshot '{src_key}' not found"}
            target_bgr = snap.full_bgr if snap.full_bgr is not None else snap.bgr
            crop_source = "full_frame" if snap.full_bgr is not None else "thumbnail"
            meta_out.update(snap.to_meta())
            title = f"{snap.snapshot_id} ({snap.room})"
            if snap.full_bgr is None and snap.regions and snap.frame_size and callable(getattr(mem, "_region_photo", None)):
                norm_box = _normalize_bbox_norm(bbox_norm)
                fw, fh = snap.frame_size
                fx0, fy0 = norm_box[0] * 0.001 * fw, norm_box[1] * 0.001 * fh
                fx1, fy1 = norm_box[2] * 0.001 * fw, norm_box[3] * 0.001 * fh
                f_area = max(1.0, (fx1 - fx0) * (fy1 - fy0))
                best_rank: tuple[bool, float, float] | None = None
                best_reg = None
                for reg in snap.regions:
                    if not reg.site or reg.box is None:
                        continue
                    rx0, ry0, rx1, ry1 = reg.box
                    ix = max(0.0, min(fx1, float(rx1)) - max(fx0, float(rx0)))
                    iy = max(0.0, min(fy1, float(ry1)) - max(fy0, float(ry0)))
                    inter = ix * iy
                    if inter <= 0.0:
                        continue
                    r_area = max(1.0, float((rx1 - rx0) * (ry1 - ry0)))
                    iou = inter / (f_area + r_area - inter)
                    containment = inter / f_area
                    if iou >= 0.25 or containment >= 0.85:
                        rank = (iou >= 0.25, iou, -r_area)
                        if best_rank is None or rank > best_rank:
                            best_rank = rank
                            best_reg = reg
                if best_reg is not None and best_reg.box is not None:
                    photo = mem._region_photo(snap, best_reg.site)
                    if photo is not None:
                        p_meta, p_bytes = photo
                        if p_meta.get("match", {}).get("source") == "capture" and p_bytes:
                            decoded = cv2.imdecode(np.frombuffer(p_bytes, np.uint8), cv2.IMREAD_COLOR)
                            if decoded is not None and decoded.size:
                                ch, cw = decoded.shape[:2]
                                tw_box = max(1.0, (fx1 - fx0) * (target_bgr.shape[1] / max(1.0, float(fw))))
                                th_box = max(1.0, (fy1 - fy0) * (target_bgr.shape[0] / max(1.0, float(fh))))
                                rx0, ry0, rx1, ry1 = best_reg.box
                                rw, rh = max(1.0, float(rx1 - rx0)), max(1.0, float(ry1 - ry0))
                                sx0 = max(0, min(cw - 4, int(round((fx0 - rx0) / rw * cw))))
                                sy0 = max(0, min(ch - 4, int(round((fy0 - ry0) / rh * ch))))
                                sx1 = max(sx0 + 4, min(cw, int(round((fx1 - rx0) / rw * cw))))
                                sy1 = max(sy0 + 4, min(ch, int(round((fy1 - ry0) / rh * ch))))
                                sub = decoded[sy0:sy1, sx0:sx1]
                                if sub.size > 0 and max(sub.shape[1], sub.shape[0]) > max(tw_box, th_box):
                                    crop_override = sub
                                    crop_source = "stored_capture"
                                    source_crop_size = [int(cw), int(ch)]
                                    sub_crop_size = [int(sub.shape[1]), int(sub.shape[0])]
        if target_bgr is None or getattr(target_bgr, "size", 0) == 0:
            return None, {"ok": False, "error": f"camera frame unavailable for '{src_key}'"}
        panel, crop_meta = render_snapshot_crop(target_bgr, bbox_norm, title=title, crop_override=crop_override)
        meta_out.update({"ok": True, **crop_meta, "crop_source": crop_source})
        if source_crop_size is not None:
            meta_out["source_crop_size"] = source_crop_size
        if sub_crop_size is not None:
            meta_out["sub_crop_size"] = sub_crop_size
        return panel, meta_out
