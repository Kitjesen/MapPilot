"""Zero-oracle AI2-THOR bridge, online RGB-D occupancy map, discrete stepper, and ObjectNav evaluator."""

from __future__ import annotations

import heapq
import math
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping, Sequence
from typing import Any

import cv2
import numpy as np
from scipy.ndimage import label as cc_label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from runtime.module import Module
from runtime.msgs import NavigationCommandKind, NavigationCommandReceipt, NavigationGoalState
from runtime.msgs.sensor import CameraIntrinsics

_rust_grid_integrate = load_vision_fn("online_grid_integrate", None)
_rust_grid_semantic = load_vision_fn("online_grid_update_semantic", None)
_rust_grid_frontiers = load_vision_fn("online_grid_extract_frontiers", None)
_rust_grid_plan = load_vision_fn("online_grid_plan_path", None)
_rust_grid_render = load_vision_fn("online_grid_render_map_bgr", None)

_UNKNOWN = 0
_FREE = 1
_OCCUPIED = 2

_OBJECT_ALIASES: dict[str, tuple[str, ...]] = {
    "bed": ("bed",),
    "chair": ("chair", "armchair", "deskchair", "diningchair", "officechair", "stool"),
    "armchair": ("armchair",),
    "sofa": ("sofa", "couch"),
    "toilet": ("toilet",),
    "television": ("television", "tv", "monitor"),
    "tvstand": ("tvstand",),
    "houseplant": ("houseplant", "plant", "pottedplant"),
    "diningtable": ("diningtable",),
    "sidetable": ("sidetable", "coffeetable"),
    "table": ("diningtable", "table", "coffeetable", "sidetable"),
    "refrigerator": ("refrigerator", "fridge"),
    "sink": ("sink", "sinkbasin"),
    "garbagecan": ("garbagecan", "trashcan"),
    "desklamp": ("desklamp", "floorlamp", "lamp"),
    "floorlamp": ("floorlamp", "desklamp", "lamp"),
    "shelvingunit": ("shelvingunit", "shelf"),
    "coffeemachine": ("coffeemachine",),
    "microwave": ("microwave",),
    "toaster": ("toaster",),
    "bathtub": ("bathtub", "bathtubbasin"),
    "dresser": ("dresser",),
    "laptop": ("laptop",),
    "painting": ("painting",),
    "vase": ("vase",),
    "countertop": ("countertop",),
}


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def unity_to_map(pos: Mapping[str, float]) -> tuple[float, float, float]:
    """Convert Unity (+X right, +Y up, +Z forward) to LingTu map (+X North, +Y West, +Z Up)."""
    return (float(pos["z"]), -float(pos["x"]), float(pos["y"]))


def map_to_unity(x: float, y: float, z: float) -> tuple[float, float, float]:
    """Convert LingTu map coordinates back to Unity (+X right, +Y up, +Z forward)."""
    return (-float(y), float(z), float(x))


def unity_yaw_to_map(rot_y_deg: float) -> float:
    """Convert Unity clockwise yaw (deg around +Y) to LingTu CCW yaw (rad around +Z)."""
    return wrap_angle(-math.radians(float(rot_y_deg)))


def ai2thor_intrinsics(width: int, height: int, fov_v_deg: float) -> CameraIntrinsics:
    """Build pinhole intrinsics matching Unity's vertical field of view."""
    fy = (float(height) / 2.0) / math.tan(math.radians(float(fov_v_deg)) / 2.0)
    return CameraIntrinsics(
        fx=fy,
        fy=fy,
        cx=(float(width) - 1.0) / 2.0,
        cy=(float(height) - 1.0) / 2.0,
        width=int(width),
        height=int(height),
    )


def ai2thor_map_from_camera(camera_pos: Mapping[str, float], rot_y_deg: float, horizon_deg: float) -> np.ndarray:
    """Compute 4x4 transform mapping OpenCV camera optical frame (+Z fwd, +X right, +Y down) to map."""
    yaw = -math.radians(float(rot_y_deg))
    pitch = math.radians(float(horizon_deg))
    f0 = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=np.float64)
    r0 = np.array([math.sin(yaw), -math.cos(yaw), 0.0], dtype=np.float64)
    u0 = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    x_cam = r0
    z_cam = math.cos(pitch) * f0 - math.sin(pitch) * u0
    y_cam = np.cross(z_cam, x_cam)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = np.column_stack([x_cam, y_cam, z_cam])
    mat[:3, 3] = np.asarray(unity_to_map(camera_pos), dtype=np.float64)
    return mat


def compute_spl(success: bool, shortest_path_m: float, actual_path_m: float) -> float:
    """Compute standard ObjectNav Success weighted by Path Length (SPL)."""
    if not success or not math.isfinite(shortest_path_m) or shortest_path_m <= 0.0:
        return 0.0
    denom = max(float(shortest_path_m), float(actual_path_m), 1e-6)
    return float(shortest_path_m) / denom


def _normalize_type(name: str) -> str:
    return "".join(ch for ch in str(name or "").lower() if ch.isalnum())


def match_object_type(obj_type: str, target_category: str) -> bool:
    norm_obj = _normalize_type(obj_type)
    norm_tgt = _normalize_type(target_category)
    if not norm_obj or not norm_tgt:
        return False
    if norm_obj == norm_tgt:
        return True
    if norm_tgt in _OBJECT_ALIASES:
        return norm_obj in _OBJECT_ALIASES[norm_tgt]
    for aliases in _OBJECT_ALIASES.values():
        if norm_tgt in aliases and norm_obj in aliases:
            return True
    return False


class OnlineDepthMap:
    """Online 2D occupancy grid updated solely from RGB-D rays and collision feedback."""

    def __init__(self, resolution: float = 0.20, half_extent_m: float = 40.0) -> None:
        self.res = float(resolution)
        self.origin = -float(half_extent_m)
        self.dim = int(round((2.0 * float(half_extent_m)) / self.res))
        self.grid = np.zeros((self.dim, self.dim), dtype=np.uint8)
        self.value_sum = np.zeros((self.dim, self.dim), dtype=np.float32)
        self.weight_sum = np.zeros((self.dim, self.dim), dtype=np.float32)
        self._blocked: set[tuple[int, int]] = set()
        self._blocked_arr: np.ndarray | None = None
        self._blocked_dirty: bool = False
        self._ray_t = np.linspace(0.05, 0.92, 24, dtype=np.float64)
        self._lock = threading.Lock()

    def world_to_cell(self, x: float, y: float) -> tuple[int, int]:
        ix = int(math.floor((float(x) - self.origin) / self.res))
        iy = int(math.floor((float(y) - self.origin) / self.res))
        return max(0, min(self.dim - 1, ix)), max(0, min(self.dim - 1, iy))

    def cell_to_world(self, ix: int, iy: int) -> tuple[float, float]:
        return self.origin + (float(ix) + 0.5) * self.res, self.origin + (float(iy) + 0.5) * self.res

    def integrate_depth(
        self,
        depth_f32: np.ndarray,
        intrinsics: CameraIntrinsics,
        map_from_camera: np.ndarray,
        robot_xy: tuple[float, float],
        max_range: float = 4.5,
    ) -> None:
        """Back-project stride-8 depth rays into free and occupied grid cells."""
        if depth_f32 is None or depth_f32.ndim != 2 or intrinsics.fx <= 0.0 or intrinsics.fy <= 0.0:
            return
        if depth_f32.shape[0] == 0 or depth_f32.shape[1] == 0:
            return
        if not is_vision_core_disabled() and _rust_grid_integrate is not None:
            with self._lock:
                if self._blocked_dirty:
                    self._blocked_arr = (
                        np.asarray(list(self._blocked), dtype=np.int32).ravel()
                        if self._blocked
                        else None
                    )
                    self._blocked_dirty = False
                blocked_arr = self._blocked_arr
                _rust_grid_integrate(
                    self.grid,
                    self.dim,
                    self.origin,
                    self.res,
                    depth_f32,
                    float(intrinsics.fx),
                    float(intrinsics.fy),
                    float(intrinsics.cx),
                    float(intrinsics.cy),
                    map_from_camera,
                    float(robot_xy[0]),
                    float(robot_xy[1]),
                    float(max_range),
                    blocked_arr,
                )
            return
        self._py_integrate_depth(depth_f32, intrinsics, map_from_camera, robot_xy, max_range)

    def _py_integrate_depth(
        self,
        depth_f32: np.ndarray,
        intrinsics: CameraIntrinsics,
        map_from_camera: np.ndarray,
        robot_xy: tuple[float, float],
        max_range: float = 4.5,
    ) -> None:
        stride = 8
        sub_d = np.asarray(depth_f32[::stride, ::stride], dtype=np.float64)
        h_sub, w_sub = sub_d.shape
        if h_sub == 0 or w_sub == 0:
            return
        vs = np.arange(0, depth_f32.shape[0], stride, dtype=np.float64)[:, None]
        us = np.arange(0, depth_f32.shape[1], stride, dtype=np.float64)[None, :]
        valid = np.isfinite(sub_d) & (sub_d > 0.15)
        if not np.any(valid):
            return

        d_raw = sub_d[valid]
        u_vec = np.broadcast_to(us, sub_d.shape)[valid]
        v_vec = np.broadcast_to(vs, sub_d.shape)[valid]
        is_hit = d_raw <= float(max_range)
        d_ray = np.where(is_hit, d_raw, float(max_range) - 0.15)

        x_cam = (u_vec - float(intrinsics.cx)) / float(intrinsics.fx) * d_ray
        y_cam = (v_vec - float(intrinsics.cy)) / float(intrinsics.fy) * d_ray
        z_cam = d_ray
        cam_pts = np.stack([x_cam, y_cam, z_cam, np.ones_like(z_cam)], axis=1)
        world_pts = (cam_pts @ np.asarray(map_from_camera, dtype=np.float64).T)[:, :3]

        sx, sy = float(robot_xy[0]), float(robot_xy[1])
        free_mask = world_pts[:, 2] <= 0.85
        has_free = bool(np.any(free_mask))
        if has_free:
            free_pts = world_pts[free_mask]
            ray_x = sx + (free_pts[:, 0:1] - sx) * self._ray_t[None, :]
            ray_y = sy + (free_pts[:, 1:2] - sy) * self._ray_t[None, :]
            f_ix = np.clip(np.floor((ray_x - self.origin) / self.res).astype(np.int32), 0, self.dim - 1).ravel()
            f_iy = np.clip(np.floor((ray_y - self.origin) / self.res).astype(np.int32), 0, self.dim - 1).ravel()

        obs_mask = is_hit & (world_pts[:, 2] >= 0.22) & (world_pts[:, 2] <= 1.75)
        o_pts = world_pts[obs_mask]
        o_ix = np.clip(np.floor((o_pts[:, 0] - self.origin) / self.res).astype(np.int32), 0, self.dim - 1)
        o_iy = np.clip(np.floor((o_pts[:, 1] - self.origin) / self.res).astype(np.int32), 0, self.dim - 1)

        rix, riy = self.world_to_cell(sx, sy)
        disk_rad = max(1, int(round(0.22 / self.res)))

        with self._lock:
            if has_free:
                free_targets = self.grid[f_iy, f_ix] == _UNKNOWN
                if np.any(free_targets):
                    self.grid[f_iy[free_targets], f_ix[free_targets]] = _FREE
            if len(o_ix) > 0:
                self.grid[o_iy, o_ix] = _OCCUPIED
            for dy in range(-disk_rad, disk_rad + 1):
                for dx in range(-disk_rad, disk_rad + 1):
                    if dx * dx + dy * dy <= disk_rad * disk_rad:
                        cx, cy = rix + dx, riy + dy
                        if 0 <= cx < self.dim and 0 <= cy < self.dim and (cx, cy) not in self._blocked:
                            self.grid[cy, cx] = _FREE
            for bx, by in self._blocked:
                self.grid[by, bx] = _OCCUPIED

    def mark_blocked(self, x: float, y: float) -> None:
        ix, iy = self.world_to_cell(x, y)
        with self._lock:
            self._blocked.add((ix, iy))
            self._blocked_dirty = True
            self.grid[iy, ix] = _OCCUPIED

    def update_semantic_value(
        self,
        values_lcr: tuple[float, float, float],
        intrinsics: CameraIntrinsics,
        map_from_camera: np.ndarray,
        depth_f32: np.ndarray,
        robot_xy: tuple[float, float],
        max_range: float = 5.5,
    ) -> None:
        """Project directional L/C/R CLIP semantic values with cos^2 FOV confidence into 2D map."""
        if depth_f32 is None or depth_f32.ndim != 2 or intrinsics.fx <= 0.0 or intrinsics.fy <= 0.0:
            return
        if depth_f32.size == 0:
            return
        if not is_vision_core_disabled() and _rust_grid_semantic is not None:
            with self._lock:
                _rust_grid_semantic(
                    self.value_sum,
                    self.weight_sum,
                    self.dim,
                    self.origin,
                    self.res,
                    [float(v) for v in values_lcr],
                    depth_f32,
                    int(max(1, intrinsics.width)),
                    float(intrinsics.fx),
                    float(intrinsics.fy),
                    float(intrinsics.cx),
                    float(intrinsics.cy),
                    map_from_camera,
                    float(robot_xy[0]),
                    float(robot_xy[1]),
                    float(max_range),
                )
            return
        self._py_update_semantic_value(values_lcr, intrinsics, map_from_camera, depth_f32, robot_xy, max_range)

    def _py_update_semantic_value(
        self,
        values_lcr: tuple[float, float, float],
        intrinsics: CameraIntrinsics,
        map_from_camera: np.ndarray,
        depth_f32: np.ndarray,
        robot_xy: tuple[float, float],
        max_range: float = 5.5,
    ) -> None:
        stride = 16
        sub_d = np.asarray(depth_f32[::stride, ::stride], dtype=np.float64)
        if sub_d.size == 0:
            return
        vs = np.arange(0, depth_f32.shape[0], stride, dtype=np.float64)[:, None]
        us = np.arange(0, depth_f32.shape[1], stride, dtype=np.float64)[None, :]
        valid = np.isfinite(sub_d) & (sub_d > 0.15)
        if not np.any(valid):
            return

        d_raw = np.minimum(sub_d[valid], float(max_range))
        u_vec = np.broadcast_to(us, sub_d.shape)[valid]
        v_vec = np.broadcast_to(vs, sub_d.shape)[valid]
        w_img = float(max(1, intrinsics.width))
        v_l, v_c, v_r = (float(np.clip(v, 0.0, 1.0)) for v in values_lcr)
        sec_vals = np.where(u_vec < 0.35 * w_img, v_l, np.where(u_vec <= 0.65 * w_img, v_c, v_r))
        theta = np.arctan((u_vec - float(intrinsics.cx)) / float(intrinsics.fx))
        weights = np.square(np.cos(theta)) * np.square(np.clip(1.0 - (d_raw - 0.5) / (2.0 * float(max_range)), 0.25, 1.0))

        x_cam = (u_vec - float(intrinsics.cx)) / float(intrinsics.fx) * d_raw
        y_cam = (v_vec - float(intrinsics.cy)) / float(intrinsics.fy) * d_raw
        cam_pts = np.stack([x_cam, y_cam, d_raw, np.ones_like(d_raw)], axis=1)
        world_pts = (cam_pts @ np.asarray(map_from_camera, dtype=np.float64).T)[:, :3]

        sx, sy = float(robot_xy[0]), float(robot_xy[1])
        t_samples = np.array([0.45, 0.85], dtype=np.float64)[None, :]
        px = sx + (world_pts[:, 0:1] - sx) * t_samples
        py = sy + (world_pts[:, 1:2] - sy) * t_samples
        ix = np.clip(np.floor((px - self.origin) / self.res).astype(np.int32), 0, self.dim - 1).ravel()
        iy = np.clip(np.floor((py - self.origin) / self.res).astype(np.int32), 0, self.dim - 1).ravel()
        w_rep = np.repeat(weights, 2).astype(np.float32)
        vw_rep = np.repeat(sec_vals * weights, 2).astype(np.float32)

        with self._lock:
            np.add.at(self.value_sum, (iy, ix), vw_rep)
            np.add.at(self.weight_sum, (iy, ix), w_rep)

    def _query_value_from_arrays(
        self,
        value_sum: np.ndarray,
        weight_sum: np.ndarray,
        x: float,
        y: float,
        radius_m: float = 1.0,
    ) -> float:
        ix, iy = self.world_to_cell(x, y)
        rad = max(1, int(round(float(radius_m) / self.res)))
        x0, x1 = max(0, ix - rad), min(self.dim, ix + rad + 1)
        y0, y1 = max(0, iy - rad), min(self.dim, iy + rad + 1)
        w_tot = float(weight_sum[y0:y1, x0:x1].sum())
        if w_tot <= 1e-6:
            return 0.5
        v_tot = float(value_sum[y0:y1, x0:x1].sum())
        return float(np.clip(v_tot / w_tot, 0.0, 1.0))

    def query_semantic_value(self, x: float, y: float, radius_m: float = 1.0) -> float:
        with self._lock:
            return self._query_value_from_arrays(self.value_sum, self.weight_sum, x, y, radius_m)

    def clear_semantic_values(self) -> None:
        """Reset directional CLIP value projections between distinct target subgoals."""
        with self._lock:
            self.value_sum.fill(0.0)
            self.weight_sum.fill(0.0)

    def _snap_free(self, grid: np.ndarray, start_cell: tuple[int, int], max_rad: int = 4) -> tuple[int, int] | None:
        sx, sy = start_cell
        if grid[sy, sx] == _FREE:
            return sx, sy
        for rad in range(1, max_rad + 1):
            for dy in range(-rad, rad + 1):
                for dx in range(-rad, rad + 1):
                    nx_c, ny_c = sx + dx, sy + dy
                    if 0 <= nx_c < self.dim and 0 <= ny_c < self.dim and grid[ny_c, nx_c] == _FREE:
                        return nx_c, ny_c
        return None

    def _bfs_free_distances(self, grid: np.ndarray, start: tuple[int, int]) -> np.ndarray:
        dists = np.full(grid.shape, -1, dtype=np.int32)
        dists[start[1], start[0]] = 0
        queue: deque[tuple[int, int]] = deque([start])
        while queue:
            cx, cy = queue.popleft()
            base = int(dists[cy, cx]) + 1
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nx_c, ny_c = cx + dx, cy + dy
                if 0 <= nx_c < self.dim and 0 <= ny_c < self.dim and grid[ny_c, nx_c] == _FREE and dists[ny_c, nx_c] < 0:
                    dists[ny_c, nx_c] = base
                    queue.append((nx_c, ny_c))
        return dists

    def _finalize_frontiers(
        self,
        raw_cands: list[tuple[float, float, float, float, int, float]],
        robot_z: float,
        max_candidates: int,
        room_prior_fn: Callable[[float, float], float] | None,
    ) -> list[dict[str, Any]]:
        candidates: list[dict[str, Any]] = []
        for wx, wy, yaw, route_cost_m, vis_cells, sem_val in raw_cands:
            if float(route_cost_m) < 0.35:
                continue
            geom_raw = float(vis_cells) / (1.0 + 0.35 * route_cost_m)
            if room_prior_fn is not None:
                try:
                    sem_val = float(np.clip(sem_val + float(room_prior_fn(wx, wy)), 0.0, 1.0))
                except Exception:
                    pass
            candidates.append({
                "x": round(wx, 3),
                "y": round(wy, 3),
                "z": round(float(robot_z), 3),
                "yaw": round(yaw, 4),
                "route_cost_m": round(route_cost_m, 2),
                "visible_cells": int(vis_cells),
                "semantic_value": round(sem_val, 4),
                "_geom": geom_raw,
                "score": round(geom_raw, 2),
            })

        if len(candidates) >= 2:
            tour_pool = sorted(candidates, key=lambda item: float(item["_geom"]), reverse=True)[:8]
            val_thresh = max(float(c["semantic_value"]) for c in tour_pool) - 0.06
            for item in candidates:
                hops = [
                    math.hypot(float(other["x"]) - float(item["x"]), float(other["y"]) - float(item["y"]))
                    for other in tour_pool
                    if other is not item and float(other["semantic_value"]) >= val_thresh
                ]
                min_next = min((h for h in hops if h <= 3.8), default=float(item["route_cost_m"]))
                eff_cost = float(item["route_cost_m"]) + 0.45 * min(3.8, min_next)
                item["_geom"] = float(item["visible_cells"]) / (1.0 + 0.35 * eff_cost)

            sem_vals = [float(item["semantic_value"]) for item in candidates]
            sem_min, sem_max = min(sem_vals), max(sem_vals)
            spread = sem_max - sem_min
            max_geom = max((float(item["_geom"]) for item in candidates), default=1.0) or 1.0
            w_sem = 0.75 if spread >= 0.05 else 0.25
            w_geo = 1.0 - w_sem
            for item in candidates:
                norm_sem = (float(item["semantic_value"]) - sem_min) / spread if spread > 1e-6 else 0.5
                norm_geo = float(item["_geom"]) / max_geom
                item["score"] = round(100.0 * (w_sem * norm_sem + w_geo * norm_geo), 2)
        for item in candidates:
            item.pop("_geom", None)

        candidates.sort(key=lambda item: item["score"], reverse=True)
        return candidates[:max_candidates]

    def extract_frontiers(
        self,
        robot_xy: tuple[float, float],
        robot_yaw: float,
        robot_z: float,
        max_candidates: int = 12,
        room_prior_fn: Callable[[float, float], float] | None = None,
    ) -> list[dict[str, Any]]:
        """Cluster reachable free-unknown boundary cells and score exploration views."""
        if not is_vision_core_disabled() and _rust_grid_frontiers is not None:
            with self._lock:
                raw_cands = _rust_grid_frontiers(
                    self.grid,
                    self.value_sum,
                    self.weight_sum,
                    self.dim,
                    self.origin,
                    self.res,
                    float(robot_xy[0]),
                    float(robot_xy[1]),
                )
            if raw_cands is not None:
                candidates = self._finalize_frontiers(raw_cands, robot_z, max_candidates, room_prior_fn)
                if candidates:
                    return candidates
            return self._fallback_candidates(robot_xy, robot_yaw, robot_z, max_candidates)
        return self._py_extract_frontiers(robot_xy, robot_yaw, robot_z, max_candidates, room_prior_fn)

    def _py_extract_frontiers(
        self,
        robot_xy: tuple[float, float],
        robot_yaw: float,
        robot_z: float,
        max_candidates: int = 12,
        room_prior_fn: Callable[[float, float], float] | None = None,
    ) -> list[dict[str, Any]]:
        with self._lock:
            grid = self.grid.copy()
            value_sum = self.value_sum.copy()
            weight_sum = self.weight_sum.copy()
        start = self._snap_free(grid, self.world_to_cell(robot_xy[0], robot_xy[1]))
        if start is None:
            return self._fallback_candidates(
                robot_xy, robot_yaw, robot_z, max_candidates, grid=grid, value_sum=value_sum, weight_sum=weight_sum
            )

        dists = self._bfs_free_distances(grid, start)
        reachable_free = dists >= 0
        unknown = grid == _UNKNOWN
        occupied = grid == _OCCUPIED

        adj_unknown = np.zeros_like(reachable_free)
        adj_unknown[1:, :] |= unknown[:-1, :]
        adj_unknown[:-1, :] |= unknown[1:, :]
        adj_unknown[:, 1:] |= unknown[:, :-1]
        adj_unknown[:, :-1] |= unknown[:, 1:]

        adj_occ = np.zeros_like(reachable_free)
        adj_occ[1:, :] |= occupied[:-1, :]
        adj_occ[:-1, :] |= occupied[1:, :]
        adj_occ[:, 1:] |= occupied[:, :-1]
        adj_occ[:, :-1] |= occupied[:, 1:]

        frontier_mask = reachable_free & adj_unknown
        labeled, count = cc_label(frontier_mask, structure=np.ones((3, 3), dtype=np.int8))
        raw_cands: list[tuple[float, float, float, float, int, float]] = []
        min_cluster = 3 if int(np.count_nonzero(frontier_mask)) >= 6 else 1

        for comp_id in range(1, count + 1):
            ys, xs = np.where(labeled == comp_id)
            if len(xs) < min_cluster:
                continue
            clear = ~adj_occ[ys, xs]
            cxs, cys = (xs[clear], ys[clear]) if np.any(clear) else (xs, ys)
            mean_x, mean_y = float(np.mean(cxs)), float(np.mean(cys))
            best_idx = int(np.argmin((cxs - mean_x) ** 2 + (cys - mean_y) ** 2))
            fx, fy = int(cxs[best_idx]), int(cys[best_idx])
            wx, wy = self.cell_to_world(fx, fy)
            route_cost_m = float(dists[fy, fx]) * self.res

            unk_vecs = []
            for ox, oy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ux, uy = fx + ox, fy + oy
                if 0 <= ux < self.dim and 0 <= uy < self.dim and unknown[uy, ux]:
                    unk_vecs.append((float(ox), float(oy)))
            if unk_vecs:
                yaw = math.atan2(sum(v[1] for v in unk_vecs), sum(v[0] for v in unk_vecs))
            else:
                yaw = math.atan2(wy - robot_xy[1], wx - robot_xy[0])

            vis_cells = int(len(xs))
            sem_val = self._query_value_from_arrays(value_sum, weight_sum, wx, wy, radius_m=1.2)
            raw_cands.append((wx, wy, yaw, route_cost_m, vis_cells, sem_val))

        candidates = self._finalize_frontiers(raw_cands, robot_z, max_candidates, room_prior_fn)
        if not candidates:
            return self._fallback_candidates(
                robot_xy, robot_yaw, robot_z, max_candidates, grid=grid, value_sum=value_sum, weight_sum=weight_sum
            )
        return candidates

    def _fallback_candidates(
        self,
        robot_xy: tuple[float, float],
        robot_yaw: float,
        robot_z: float,
        max_candidates: int,
        *,
        grid: np.ndarray | None = None,
        value_sum: np.ndarray | None = None,
        weight_sum: np.ndarray | None = None,
    ) -> list[dict[str, Any]]:
        """Generate reachable mapped viewpoints or initial look-around candidates."""
        if grid is None or value_sum is None or weight_sum is None:
            with self._lock:
                grid = self.grid.copy()
                value_sum = self.value_sum.copy()
                weight_sum = self.weight_sum.copy()

        start = self._snap_free(grid, self.world_to_cell(robot_xy[0], robot_xy[1]))
        if start is not None:
            dists = self._bfs_free_distances(grid, start)
            ys, xs = np.where(dists >= 3)
            if len(xs) == 0:
                ys, xs = np.where(dists >= 2)
            if len(xs) > 0:
                occupied = grid == _OCCUPIED
                adj_occ = np.zeros_like(occupied)
                adj_occ[1:, :] |= occupied[:-1, :]
                adj_occ[:-1, :] |= occupied[1:, :]
                adj_occ[:, 1:] |= occupied[:, :-1]
                adj_occ[:, :-1] |= occupied[:, 1:]
                clear = ~adj_occ[ys, xs]
                if np.any(clear):
                    xs, ys = xs[clear], ys[clear]

                occ_ys, occ_xs = np.where(occupied)
                scored_cells: list[tuple[float, int, int, float, float, float, float]] = []
                for fx_u, fy_u in zip(xs.tolist(), ys.tolist()):
                    fx, fy = int(fx_u), int(fy_u)
                    wx, wy = self.cell_to_world(fx, fy)
                    route_cost_m = float(dists[fy, fx]) * self.res
                    sem_val = self._query_value_from_arrays(value_sum, weight_sum, wx, wy, radius_m=1.0)
                    rank = sem_val + 0.15 * min(route_cost_m, 3.0) / 3.0
                    scored_cells.append((rank, fx, fy, wx, wy, route_cost_m, sem_val))
                scored_cells.sort(key=lambda item: item[0], reverse=True)

                out: list[dict[str, Any]] = []
                for _rank, fx, fy, wx, wy, route_cost_m, sem_val in scored_cells:
                    if any(math.hypot(wx - item["x"], wy - item["y"]) < 0.75 for item in out):
                        continue
                    yaw = math.atan2(wy - float(robot_xy[1]), wx - float(robot_xy[0]))
                    if len(occ_xs) > 0:
                        d2 = (occ_xs - fx) ** 2 + (occ_ys - fy) ** 2
                        idx_min = int(np.argmin(d2))
                        if 0 < int(d2[idx_min]) <= 36:
                            yaw = math.atan2(float(occ_ys[idx_min] - fy), float(occ_xs[idx_min] - fx))
                    out.append({
                        "x": round(wx, 3),
                        "y": round(wy, 3),
                        "z": round(float(robot_z), 3),
                        "yaw": round(wrap_angle(yaw), 4),
                        "route_cost_m": round(route_cost_m, 2),
                        "visible_cells": 6,
                        "semantic_value": round(sem_val, 4),
                        "score": round(50.0 * sem_val + 10.0 * min(route_cost_m, 3.0), 2),
                    })
                    if len(out) >= max_candidates:
                        return out

                target_min = min(max_candidates, 8)
                for base in list(out):
                    if len(out) >= target_min:
                        break
                    rev = dict(base)
                    rev["yaw"] = round(wrap_angle(float(base["yaw"]) + math.pi), 4)
                    rev["score"] = round(float(base["score"]) - 5.0, 2)
                    out.append(rev)
                if out:
                    return out[:max_candidates]

        out_init: list[dict[str, Any]] = []
        for idx, offset in enumerate((0.0, math.pi / 3.0, -math.pi / 3.0, 2.0 * math.pi / 3.0)):
            yaw = wrap_angle(float(robot_yaw) + offset)
            gx = float(robot_xy[0]) + 1.5 * math.cos(yaw)
            gy = float(robot_xy[1]) + 1.5 * math.sin(yaw)
            ix, iy = self.world_to_cell(gx, gy)
            if grid[iy, ix] != _OCCUPIED:
                sem_val = self._query_value_from_arrays(value_sum, weight_sum, gx, gy)
                out_init.append({
                    "x": round(gx, 3),
                    "y": round(gy, 3),
                    "z": round(float(robot_z), 3),
                    "yaw": round(yaw, 4),
                    "route_cost_m": 1.5,
                    "visible_cells": max(4, 12 - idx * 2),
                    "semantic_value": round(sem_val, 4),
                    "score": round(6.0 - idx * 0.8, 2),
                })
        return out_init[:max_candidates]

    def plan_path(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        allow_unknown: bool = True,
    ) -> list[tuple[float, float]] | None:
        """Plan an A* path from start_xy to goal_xy avoiding occupied cells."""
        if not is_vision_core_disabled() and _rust_grid_plan is not None:
            with self._lock:
                return _rust_grid_plan(
                    self.grid,
                    self.dim,
                    self.origin,
                    self.res,
                    float(start_xy[0]),
                    float(start_xy[1]),
                    float(goal_xy[0]),
                    float(goal_xy[1]),
                    bool(allow_unknown),
                )
        return self._py_plan_path(start_xy, goal_xy, allow_unknown=allow_unknown)

    def _py_plan_path(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        allow_unknown: bool = True,
    ) -> list[tuple[float, float]] | None:
        with self._lock:
            grid = self.grid.copy()
        s_cell = self._snap_free(grid, self.world_to_cell(start_xy[0], start_xy[1]), max_rad=4)
        if s_cell is None:
            s_cell = self.world_to_cell(start_xy[0], start_xy[1])
        g_cell = self.world_to_cell(goal_xy[0], goal_xy[1])
        if grid[g_cell[1], g_cell[0]] == _OCCUPIED:
            return None

        occupied = grid == _OCCUPIED
        adj_occ = np.zeros_like(occupied)
        adj_occ[1:, :] |= occupied[:-1, :]
        adj_occ[:-1, :] |= occupied[1:, :]
        adj_occ[:, 1:] |= occupied[:, :-1]
        adj_occ[:, :-1] |= occupied[:, 1:]

        gx, gy = g_cell
        open_heap: list[tuple[float, float, tuple[int, int]]] = [(0.0, 0.0, s_cell)]
        best_g: dict[tuple[int, int], float] = {s_cell: 0.0}
        came_from: dict[tuple[int, int], tuple[int, int]] = {}
        neighbors = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                     (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))

        while open_heap:
            _, cur_g, cur = heapq.heappop(open_heap)
            if cur == g_cell:
                raw_cells: list[tuple[int, int]] = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    raw_cells.append(cur)
                raw_cells.reverse()
                world_pts = [self.cell_to_world(ix, iy) for ix, iy in raw_cells[::2]]
                if not world_pts or world_pts[-1] != (float(goal_xy[0]), float(goal_xy[1])):
                    world_pts.append((float(goal_xy[0]), float(goal_xy[1])))
                return world_pts
            if cur_g > best_g.get(cur, float("inf")):
                continue
            cx, cy = cur
            for dx, dy, step_len in neighbors:
                nx_c, ny_c = cx + dx, cy + dy
                if not (0 <= nx_c < self.dim and 0 <= ny_c < self.dim):
                    continue
                val = int(grid[ny_c, nx_c])
                if val == _OCCUPIED or (val == _UNKNOWN and not allow_unknown):
                    continue
                if dx != 0 and dy != 0 and (grid[cy, nx_c] == _OCCUPIED or grid[ny_c, cx] == _OCCUPIED):
                    continue
                step_cost = step_len * (2.5 if val == _UNKNOWN else 1.0)
                if adj_occ[ny_c, nx_c]:
                    step_cost += 2.0
                cand_g = cur_g + step_cost
                nxt = (nx_c, ny_c)
                if cand_g < best_g.get(nxt, float("inf")):
                    best_g[nxt] = cand_g
                    came_from[nxt] = cur
                    h = math.hypot(gx - nx_c, gy - ny_c)
                    heapq.heappush(open_heap, (cand_g + h, cand_g, nxt))
        return None

    def render_map_bgr(
        self,
        robot_xy: tuple[float, float],
        robot_yaw: float,
        path: Sequence[tuple[float, float]] | None = None,
        goal_xy: tuple[float, float] | None = None,
        size: int = 320,
    ) -> np.ndarray:
        """Render top-down BGR preview centered on explored space."""
        if not is_vision_core_disabled() and _rust_grid_render is not None:
            sz = max(1, int(size))
            path_arr = (
                np.asarray(path, dtype=np.float64).reshape(-1, 2)
                if path and len(path) >= 2
                else None
            )
            gx, gy = (float(goal_xy[0]), float(goal_xy[1])) if goal_xy is not None else (None, None)
            with self._lock:
                return _rust_grid_render(
                    self.grid,
                    self.value_sum,
                    self.weight_sum,
                    self.dim,
                    self.origin,
                    self.res,
                    float(robot_xy[0]),
                    float(robot_xy[1]),
                    float(robot_yaw),
                    path_arr,
                    gx,
                    gy,
                    sz,
                )
        return self._py_render_map_bgr(robot_xy, robot_yaw, path=path, goal_xy=goal_xy, size=size)

    def _py_render_map_bgr(
        self,
        robot_xy: tuple[float, float],
        robot_yaw: float,
        path: Sequence[tuple[float, float]] | None = None,
        goal_xy: tuple[float, float] | None = None,
        size: int = 320,
    ) -> np.ndarray:
        with self._lock:
            grid = self.grid.copy()
            value_sum = self.value_sum.copy()
            weight_sum = self.weight_sum.copy()
        known_y, known_x = np.where(grid != _UNKNOWN)
        if len(known_x) == 0:
            rix, riy = self.world_to_cell(robot_xy[0], robot_xy[1])
            min_x, max_x = max(0, rix - 15), min(self.dim - 1, rix + 15)
            min_y, max_y = max(0, riy - 15), min(self.dim - 1, riy + 15)
        else:
            pad = 8
            min_x = max(0, int(known_x.min()) - pad)
            max_x = min(self.dim - 1, int(known_x.max()) + pad)
            min_y = max(0, int(known_y.min()) - pad)
            max_y = min(self.dim - 1, int(known_y.max()) + pad)

        side = max(24, max_x - min_x + 1, max_y - min_y + 1)
        crop = grid[min_y : min_y + side, min_x : min_x + side]
        v_crop = value_sum[min_y : min_y + side, min_x : min_x + side]
        w_crop = weight_sum[min_y : min_y + side, min_x : min_x + side]
        canvas = np.full((crop.shape[0], crop.shape[1], 3), (38, 42, 48), dtype=np.uint8)
        canvas[crop == _FREE] = (176, 182, 188)
        val_mask = (crop == _FREE) & (w_crop > 1e-4)
        if np.any(val_mask):
            sem = np.zeros(crop.shape, dtype=np.float32)
            sem[val_mask] = np.clip(v_crop[val_mask] / w_crop[val_mask], 0.0, 1.0)
            canvas[val_mask, 0] = np.clip(210.0 - 170.0 * sem[val_mask], 35, 220).astype(np.uint8)
            canvas[val_mask, 1] = np.clip(145.0 + 60.0 * sem[val_mask], 120, 215).astype(np.uint8)
            canvas[val_mask, 2] = np.clip(105.0 + 150.0 * sem[val_mask], 80, 255).astype(np.uint8)
        canvas[crop == _OCCUPIED] = (32, 34, 150)
        canvas = np.flipud(canvas)
        resized = cv2.resize(canvas, (size, size), interpolation=cv2.INTER_NEAREST)

        def to_px(wx: float, wy: float) -> tuple[int, int]:
            cix = (wx - self.origin) / self.res - min_x
            ciy = (wy - self.origin) / self.res - min_y
            px = int(np.clip(cix / side * size, 0, size - 1))
            py = int(np.clip((crop.shape[0] - 1 - ciy) / max(1, crop.shape[0]) * size, 0, size - 1))
            return px, py

        if path and len(path) >= 2:
            pts = np.array([to_px(px, py) for px, py in path], dtype=np.int32)
            cv2.polylines(resized, [pts], False, (255, 220, 40), 2)
        if goal_xy is not None:
            cv2.circle(resized, to_px(goal_xy[0], goal_xy[1]), 6, (0, 220, 255), -1)
        rx_px, ry_px = to_px(robot_xy[0], robot_xy[1])
        hx_px, hy_px = to_px(robot_xy[0] + 0.6 * math.cos(robot_yaw), robot_xy[1] + 0.6 * math.sin(robot_yaw))
        cv2.circle(resized, (rx_px, ry_px), 6, (60, 230, 80), -1)
        cv2.arrowedLine(resized, (rx_px, ry_px), (hx_px, hy_px), (20, 255, 20), 2, tipLength=0.35)
        return resized


class AI2ThorNavCommands(Module, layer=3):
    """Runtime nav.commands provider backed strictly by OnlineDepthMap."""

    runtime_id = "nav.commands"

    def __init__(
        self,
        depth_map: OnlineDepthMap | None = None,
        pose_provider: Callable[[], tuple[float, float, float, float]] | None = None,
        room_prior_fn: Callable[[float, float], float] | None = None,
        **config: Any,
    ) -> None:
        super().__init__(**config)
        self.depth_map = depth_map or OnlineDepthMap()
        self._pose_provider = pose_provider or (lambda: (0.0, 0.0, 0.87, 0.0))
        self._room_prior_fn = room_prior_fn
        self._lock = threading.Lock()
        self._view_seq = 0
        self.active_goal: dict[str, Any] | None = None
        self.cancelled_goals: list[tuple[str, str, str]] = []

    def reset(self, depth_map: OnlineDepthMap) -> None:
        with self._lock:
            self.depth_map = depth_map
            self.active_goal = None
            self.cancelled_goals.clear()

    def set_pose_provider(self, pose_provider: Callable[[], tuple[float, float, float, float]]) -> None:
        self._pose_provider = pose_provider

    def set_room_prior(self, room_prior_fn: Callable[[float, float], float] | None) -> None:
        self._room_prior_fn = room_prior_fn

    def query_semantic_views(
        self,
        *,
        boot_id: str = "",
        map_id: str = "",
        map_content_epoch: int = 0,
        frame_id: str = "map",
        frame_epoch: int = 0,
        **kwargs: Any,
    ) -> dict[str, Any]:
        del kwargs
        rx, ry, rz, ryaw = self._pose_provider()
        candidates = self.depth_map.extract_frontiers((rx, ry), ryaw, rz, room_prior_fn=self._room_prior_fn)
        with self._lock:
            self._view_seq += 1
            req_id = f"ai2thor-views-{self._view_seq}"
        return {
            "request_id": req_id,
            "available": True,
            "geometry_exhausted": False,
            "reason": "",
            "boot_id": boot_id,
            "map_id": map_id,
            "map_content_epoch": map_content_epoch,
            "frame_id": frame_id,
            "frame_epoch": int(frame_epoch) if int(frame_epoch) > 0 else 1,
            "reference_z": float(rz),
            "candidates": candidates,
        }

    def preview_plan(self, x: float, y: float, z: float, **kwargs: Any) -> dict[str, Any]:
        del kwargs
        rx, ry, _, _ = self._pose_provider()
        path = self.depth_map.plan_path((rx, ry), (float(x), float(y)), allow_unknown=True)
        if path is None:
            return {"feasible": False, "start_valid": True, "frame_id": "map", "path": []}
        return {
            "feasible": True,
            "start_valid": True,
            "frame_id": "map",
            "path": [{"x": round(px, 3), "y": round(py, 3), "z": float(z)} for px, py in path],
        }

    def send_goal(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        task_id: str,
        request_id: str,
        max_speed_mps: float | None = None,
        acceptance_radius_m: float | None = None,
        continue_motion: bool = False,
        **kwargs: Any,
    ) -> NavigationCommandReceipt:
        del max_speed_mps, kwargs
        with self._lock:
            self.active_goal = {
                "task_id": task_id,
                "request_id": request_id,
                "x": float(x),
                "y": float(y),
                "z": float(z),
                "yaw": float(yaw),
                "acceptance_radius_m": acceptance_radius_m,
                "continue_motion": bool(continue_motion),
                "dispatched_executing": False,
            }
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.GOAL,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=time.time(),
        )

    def cancel_task(self, task_id: str, reason: str, *, request_id: str) -> NavigationCommandReceipt:
        with self._lock:
            if self.active_goal and self.active_goal["task_id"] == task_id:
                self.cancelled_goals.append((task_id, self.active_goal["request_id"], reason))
                self.active_goal = None
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.TASK_CANCEL,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=time.time(),
        )

    def pause_task(self, task_id: str, reason: str, *, request_id: str) -> NavigationCommandReceipt:
        del reason
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.PAUSE_TASK,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=time.time(),
        )

    def resume_task(self, task_id: str, reason: str, *, request_id: str) -> NavigationCommandReceipt:
        del reason
        return NavigationCommandReceipt(
            accepted=True,
            kind=NavigationCommandKind.RESUME_TASK,
            task_id=task_id,
            request_id=request_id,
            reason="",
            endpoint_timestamp_s=time.time(),
        )


class MotionStepper:
    """Discrete AI2-THOR local motion controller using only MoveAhead and RotateLeft/Right."""

    def __init__(self, rotate_deg: float = 30.0) -> None:
        self.rotate_deg = float(rotate_deg)
        self._blocked_streak = 0
        self._goal_blocked_total = 0
        self._goal_id = ""
        self.latest_path: list[tuple[float, float]] = []

    def _finish_near_obstacle(
        self,
        ctrl: Any,
        cur_ev: Any,
        ryaw: float,
        gyaw: float,
    ) -> tuple[Any, int | None, str, str]:
        dyaw = wrap_angle(gyaw - ryaw)
        if abs(dyaw) > math.radians(22.0):
            action = "RotateLeft" if dyaw > 0.0 else "RotateRight"
            return ctrl.step(action=action, degrees=self.rotate_deg), None, "", action
        self.latest_path = []
        return cur_ev, int(NavigationGoalState.REACHED), "goal_reached_near_obstacle", "Arrive"

    def step(
        self,
        ctrl: Any,
        ev: Any,
        depth_map: OnlineDepthMap,
        goal: dict[str, Any],
    ) -> tuple[Any, int | None, str, str]:
        task_key = f"{goal['task_id']}:{goal['request_id']}"
        if task_key != self._goal_id:
            self._goal_id = task_key
            self._blocked_streak = 0
            self._goal_blocked_total = 0

        agent = ev.metadata["agent"]
        rx, ry, _ = unity_to_map(agent["position"])
        ryaw = unity_yaw_to_map(agent["rotation"]["y"])
        gx, gy, gyaw = float(goal["x"]), float(goal["y"]), float(goal["yaw"])
        reach_r = max(0.22, float(goal.get("acceptance_radius_m") or 0.28))
        dist_to_goal = math.hypot(gx - rx, gy - ry)

        if dist_to_goal <= reach_r:
            dyaw = wrap_angle(gyaw - ryaw)
            if abs(dyaw) <= math.radians(20.0):
                self.latest_path = []
                return ev, int(NavigationGoalState.REACHED), "goal_reached", "Arrive"
            action = "RotateLeft" if dyaw > 0.0 else "RotateRight"
            return ctrl.step(action=action, degrees=self.rotate_deg), None, "", action

        path = depth_map.plan_path((rx, ry), (gx, gy), allow_unknown=True)
        if not path:
            if dist_to_goal <= 0.55:
                return self._finish_near_obstacle(ctrl, ev, ryaw, gyaw)
            self.latest_path = []
            return ev, int(NavigationGoalState.FAILED), "no_path", "Stop"
        self.latest_path = path

        wx, wy = path[-1]
        for px, py in path:
            if math.hypot(px - rx, py - ry) >= 0.30:
                wx, wy = px, py
                break

        dyaw = wrap_angle(math.atan2(wy - ry, wx - rx) - ryaw)
        if abs(dyaw) > math.radians(22.0):
            action = "RotateLeft" if dyaw > 0.0 else "RotateRight"
            return ctrl.step(action=action, degrees=self.rotate_deg), None, "", action

        new_ev = ctrl.step(action="MoveAhead")
        if new_ev.metadata.get("lastActionSuccess", False):
            self._blocked_streak = 0
            return new_ev, None, "", "MoveAhead"

        self._blocked_streak += 1
        self._goal_blocked_total += 1
        bx = rx + 0.28 * math.cos(ryaw)
        by = ry + 0.28 * math.sin(ryaw)
        depth_map.mark_blocked(bx, by)
        if self._blocked_streak >= 2 or self._goal_blocked_total >= 3:
            lat_x, lat_y = -0.22 * math.sin(ryaw), 0.22 * math.cos(ryaw)
            depth_map.mark_blocked(bx + lat_x, by + lat_y)
            depth_map.mark_blocked(bx - lat_x, by - lat_y)
        if (self._blocked_streak >= 2 or self._goal_blocked_total >= 4) and dist_to_goal <= 0.65:
            return self._finish_near_obstacle(ctrl, new_ev, ryaw, gyaw)
        if self._blocked_streak >= 4 or self._goal_blocked_total >= 5:
            return new_ev, int(NavigationGoalState.FAILED), "motion_blocked", "MoveAhead(blocked)"
        return new_ev, None, "", "MoveAhead(blocked)"


def _aabb_surface_dist(robot_xyz: tuple[float, float, float], obj: Mapping[str, Any]) -> float:
    aabb = obj.get("axisAlignedBoundingBox") or {}
    center = aabb.get("center") or obj.get("position")
    size = aabb.get("size")
    if center is None:
        return float("inf")
    ox, oy, _ = unity_to_map(center)
    if size:
        half_x = 0.5 * float(size.get("z", 0.0))
        half_y = 0.5 * float(size.get("x", 0.0))
        dx = max(0.0, abs(robot_xyz[0] - ox) - half_x)
        dy = max(0.0, abs(robot_xyz[1] - oy) - half_y)
        return math.hypot(dx, dy)
    return math.hypot(robot_xyz[0] - ox, robot_xyz[1] - oy)


class ObjectNavEvaluator:
    """Evaluator-only geodesic distance, SR, and SPL scorer isolated from online planning."""

    def __init__(
        self,
        reachable_positions: Sequence[Mapping[str, float]],
        objects: Sequence[Mapping[str, Any]],
        target_category: str,
        start_pos_unity: Mapping[str, float],
    ) -> None:
        self.target_category = target_category
        self.nodes: list[tuple[float, float, float]] = [unity_to_map(p) for p in reachable_positions]
        self.targets = [obj for obj in objects if match_object_type(str(obj.get("objectType", "")), target_category)]
        n_nodes = len(self.nodes)
        rows: list[int] = []
        cols: list[int] = []
        weights: list[float] = []
        if n_nodes > 1:
            coords = np.array(self.nodes, dtype=np.float64)
            for i in range(n_nodes - 1):
                dxy = np.hypot(coords[i + 1 :, 0] - coords[i, 0], coords[i + 1 :, 1] - coords[i, 1])
                dz = np.abs(coords[i + 1 :, 2] - coords[i, 2])
                for rel_j in np.where((dxy <= 0.36) & (dz < 0.5))[0]:
                    j = i + 1 + int(rel_j)
                    w = max(float(dxy[rel_j]), 1e-4)
                    rows.extend((i, j))
                    cols.extend((j, i))
                    weights.extend((w, w))
        adj = csr_matrix((weights, (rows, cols)), shape=(n_nodes, n_nodes)) if n_nodes else csr_matrix((0, 0))
        start_map = unity_to_map(start_pos_unity)
        self.start_idx = self._nearest_node(start_map)
        self._distances = (
            dijkstra(adj, directed=False, indices=self.start_idx) if n_nodes else np.empty(0, dtype=np.float64)
        )
        self.l_star_1_5 = self._shortest_to_threshold(1.5)
        self.l_star_1_0 = self._shortest_to_threshold(1.0)
        self.min_seen_dist = self.min_distance(start_pos_unity)

    def track_pose(self, agent_pos_unity: Mapping[str, float]) -> float:
        d = self.min_distance(agent_pos_unity)
        if d < self.min_seen_dist:
            self.min_seen_dist = d
        return d

    def _nearest_node(self, pt: tuple[float, float, float]) -> int:
        if not self.nodes:
            return 0
        return min(
            range(len(self.nodes)),
            key=lambda i: math.hypot(self.nodes[i][0] - pt[0], self.nodes[i][1] - pt[1]) + abs(self.nodes[i][2] - pt[2]),
        )

    def _shortest_to_threshold(self, threshold_m: float) -> float:
        if not self.nodes or not self.targets:
            return float("inf")
        goal_nodes = [
            idx
            for idx, node in enumerate(self.nodes)
            if min(_aabb_surface_dist(node, obj) for obj in self.targets) <= threshold_m
        ]
        if not goal_nodes:
            return float("inf")
        reachable = [
            float(self._distances[idx])
            for idx in goal_nodes
            if idx < len(self._distances) and math.isfinite(self._distances[idx])
        ]
        return min(reachable) if reachable else float("inf")

    def min_distance(self, agent_pos_unity: Mapping[str, float]) -> float:
        if not self.targets:
            return float("inf")
        robot_map = unity_to_map(agent_pos_unity)
        return min(_aabb_surface_dist(robot_map, obj) for obj in self.targets)

    def score_episode(
        self,
        *,
        found_verified: bool,
        final_pos_unity: Mapping[str, float],
        path_length_m: float,
        instance_detections_2d: Mapping[str, Any] | None = None,
    ) -> dict[str, Any]:
        final_dist = self.min_distance(final_pos_unity)
        min_dist = min(self.min_seen_dist, final_dist)
        det_ids = set(instance_detections_2d or ())
        visible_at_stop = any(
            str(obj.get("objectId", "")) in det_ids or bool(obj.get("visible"))
            for obj in self.targets
        )
        ok_1_5 = bool(found_verified and final_dist <= 1.5)
        ok_1_0 = bool(found_verified and final_dist <= 1.0)
        return {
            "final_dist_to_target_m": round(final_dist, 3) if math.isfinite(final_dist) else None,
            "min_dist_to_target_m": round(min_dist, 3) if math.isfinite(min_dist) else None,
            "oracle_success_1_5m": bool(min_dist <= 1.5),
            "oracle_success_1_0m": bool(min_dist <= 1.0),
            "target_visible_at_stop": visible_at_stop,
            "l_star_1_5m": round(self.l_star_1_5, 3) if math.isfinite(self.l_star_1_5) else None,
            "l_star_1_0m": round(self.l_star_1_0, 3) if math.isfinite(self.l_star_1_0) else None,
            "path_length_m": round(float(path_length_m), 3),
            "success_1_5m": ok_1_5,
            "success_1_0m": ok_1_0,
            "spl_1_5m": round(compute_spl(ok_1_5, self.l_star_1_5, path_length_m), 4),
            "spl_1_0m": round(compute_spl(ok_1_0, self.l_star_1_0, path_length_m), 4),
        }


def _build_nav_adjacency(nodes: Sequence[tuple[float, float, float]]) -> csr_matrix:
    n_nodes = len(nodes)
    rows: list[int] = []
    cols: list[int] = []
    weights: list[float] = []
    if n_nodes > 1:
        coords = np.array(nodes, dtype=np.float64)
        for i in range(n_nodes - 1):
            dxy = np.hypot(coords[i + 1 :, 0] - coords[i, 0], coords[i + 1 :, 1] - coords[i, 1])
            dz = np.abs(coords[i + 1 :, 2] - coords[i, 2])
            for rel_j in np.where((dxy <= 0.36) & (dz < 0.5))[0]:
                j = i + 1 + int(rel_j)
                w = max(float(dxy[rel_j]), 1e-4)
                rows.extend((i, j))
                cols.extend((j, i))
                weights.extend((w, w))
    return csr_matrix((weights, (rows, cols)), shape=(n_nodes, n_nodes)) if n_nodes else csr_matrix((0, 0))


class MultiGoalEvaluator:
    """Evaluator-only sequential multi-goal SR and chained-geodesic SPL scorer."""

    def __init__(
        self,
        reachable_positions: Sequence[Mapping[str, float]],
        objects: Sequence[Mapping[str, Any]],
        categories: Sequence[str],
        start_pos_unity: Mapping[str, float],
    ) -> None:
        self.categories = [str(cat) for cat in categories]
        self.nodes: list[tuple[float, float, float]] = [unity_to_map(p) for p in reachable_positions]
        self.adj = _build_nav_adjacency(self.nodes)
        self.targets_by_cat: list[list[Mapping[str, Any]]] = [
            [obj for obj in objects if match_object_type(str(obj.get("objectType", "")), cat)]
            for cat in self.categories
        ]
        self.segment_l_star_1_5: list[float] = []
        self.segment_l_star_1_0: list[float] = []
        self.l_star_1_5 = self._chained_shortest(start_pos_unity, 1.5, self.segment_l_star_1_5)
        self.l_star_1_0 = self._chained_shortest(start_pos_unity, 1.0, self.segment_l_star_1_0)

    def _nearest_node(self, pt: tuple[float, float, float]) -> int:
        if not self.nodes:
            return 0
        return min(
            range(len(self.nodes)),
            key=lambda i: math.hypot(self.nodes[i][0] - pt[0], self.nodes[i][1] - pt[1]) + abs(self.nodes[i][2] - pt[2]),
        )

    def _chained_shortest(
        self,
        start_pos_unity: Mapping[str, float],
        threshold_m: float,
        out_segments: list[float],
    ) -> float:
        out_segments.clear()
        if not self.nodes or not self.targets_by_cat:
            return float("inf")
        cur_idx = self._nearest_node(unity_to_map(start_pos_unity))
        total = 0.0
        for targets in self.targets_by_cat:
            if not targets:
                return float("inf")
            dists = dijkstra(self.adj, directed=False, indices=cur_idx)
            goal_nodes = [
                idx
                for idx, node in enumerate(self.nodes)
                if min(_aabb_surface_dist(node, obj) for obj in targets) <= threshold_m
            ]
            reachable = [
                (float(dists[idx]), idx)
                for idx in goal_nodes
                if idx < len(dists) and math.isfinite(dists[idx])
            ]
            if not reachable:
                return float("inf")
            best_d, cur_idx = min(reachable, key=lambda pair: pair[0])
            out_segments.append(best_d)
            total += best_d
        return total

    def score_episode(
        self,
        *,
        run_succeeded: bool,
        subgoal_checkpoints: Sequence[Mapping[str, Any]],
        total_path_length_m: float,
    ) -> dict[str, Any]:
        subgoal_results: list[dict[str, Any]] = []
        for idx, cat in enumerate(self.categories):
            targets = self.targets_by_cat[idx]
            cp = subgoal_checkpoints[idx] if idx < len(subgoal_checkpoints) else None
            pos_unity = cp.get("pos_unity") if isinstance(cp, Mapping) else None
            verified = bool(cp.get("verified")) if isinstance(cp, Mapping) else False
            if targets and isinstance(pos_unity, Mapping):
                dist_m = min(_aabb_surface_dist(unity_to_map(pos_unity), obj) for obj in targets)
            else:
                dist_m = float("inf")
            ok_1_5 = bool(verified and dist_m <= 1.5)
            ok_1_0 = bool(verified and dist_m <= 1.0)
            subgoal_results.append({
                "index": idx,
                "category": cat,
                "verified": verified,
                "final_dist_m": round(dist_m, 3) if math.isfinite(dist_m) else None,
                "success_1_5m": ok_1_5,
                "success_1_0m": ok_1_0,
            })

        all_1_5 = bool(run_succeeded and subgoal_results and all(r["success_1_5m"] for r in subgoal_results))
        all_1_0 = bool(run_succeeded and subgoal_results and all(r["success_1_0m"] for r in subgoal_results))
        sub_sr_1_5 = sum(1 for r in subgoal_results if r["success_1_5m"]) / max(1, len(subgoal_results))
        sub_sr_1_0 = sum(1 for r in subgoal_results if r["success_1_0m"]) / max(1, len(subgoal_results))
        return {
            "subgoals": subgoal_results,
            "subgoal_sr_1_5m": round(sub_sr_1_5, 4),
            "subgoal_sr_1_0m": round(sub_sr_1_0, 4),
            "all_success_1_5m": all_1_5,
            "all_success_1_0m": all_1_0,
            "l_star_1_5m": round(self.l_star_1_5, 3) if math.isfinite(self.l_star_1_5) else None,
            "l_star_1_0m": round(self.l_star_1_0, 3) if math.isfinite(self.l_star_1_0) else None,
            "path_length_m": round(float(total_path_length_m), 3),
            "spl_1_5m": round(compute_spl(all_1_5, self.l_star_1_5, total_path_length_m), 4),
            "spl_1_0m": round(compute_spl(all_1_0, self.l_star_1_0, total_path_length_m), 4),
        }
