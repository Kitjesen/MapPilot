"""Zero-prior online perception, dynamic occupancy mapping, and autonomous push synthesis.

Inputs are strictly causal: a static empty building-shell wall mask (walls only, zero movable
objects or door leaves/states) plus live onboard RGB-D depth and robot pose. Uses compiled Rust
`lingtu_vision_core` kernels (`online_grid_integrate`, `online_grid_plan_path`, `dbscan_regions_3d`)
with pure-Python fallbacks when disabled.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np

from decision.semantic_navigation.agentic_harness import _unproject_pixels
from decision.semantic_navigation.proprio_impedance import BetaResistanceBelief
from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from memory.spatial.interaction_graph import InteractionGraph

CELL_UNKNOWN = 0
CELL_FREE = 1
CELL_OCCUPIED = 2

_rust_integrate = load_vision_fn("online_grid_integrate", None)
_rust_plan = load_vision_fn("online_grid_plan_path", None)
_rust_dbscan = load_vision_fn("dbscan_regions_3d", None)


@dataclass(frozen=True, slots=True)
class ShellDoorway:
    """Architectural doorway opening extracted strictly from static structural walls."""

    doorway_id: int
    axis: str  # "h" (wall runs along X) or "v" (wall runs along Y)
    wall_coord: float
    gap_min: float
    gap_max: float
    center_xy: tuple[float, float]
    width_m: float
    jamb_a_xy: tuple[float, float]
    jamb_b_xy: tuple[float, float]


@dataclass(frozen=True, slots=True)
class BlockerObservation:
    """One live depth-perceived residual obstacle cluster not explained by static walls."""

    centroid_xy: tuple[float, float]
    size_xy: tuple[float, float]
    z_max: float
    pca_axis: tuple[float, float]
    end_a_xy: tuple[float, float]
    end_b_xy: tuple[float, float]
    point_count: int
    is_door_like: bool
    doorway_id: int | None
    bbox_px: tuple[int, int, int, int] | None


@dataclass(frozen=True, slots=True)
class PushPlan:
    """Autonomous contact-point approach and follow-through synthesized from live depth."""

    pre_xy: tuple[float, float]
    contact_xy: tuple[float, float]
    follow_xy: tuple[float, float]
    hinge_xy: tuple[float, float] | None
    is_door: bool
    lateral_dir: float


def detect_shell_doorways(
    shell_occ: np.ndarray,
    origin: float,
    res: float,
    *,
    min_width_m: float = 0.85,
    max_width_m: float = 2.70,
    min_wall_run_m: float = 1.20,
) -> list[ShellDoorway]:
    """Extract structural doorway gaps from a static wall-only binary grid (zero object priors)."""
    occ = np.asarray(shell_occ, dtype=bool)
    h, w = occ.shape
    min_gap = max(2, int(round(min_width_m / res)))
    max_gap = max(min_gap + 1, int(round(max_width_m / res)))
    min_wall = max(3, int(round(min_wall_run_m / res)))
    found: list[ShellDoorway] = []
    seen_cells: set[tuple[str, int, int]] = set()

    def _scan(axis: str) -> None:
        n_outer = h if axis == "h" else w
        n_inner = w if axis == "h" else h
        for idx in range(1, n_outer - 1):
            line = occ[idx, :] if axis == "h" else occ[:, idx]
            j = 0
            while j < n_inner:
                if not line[j]:
                    j += 1
                    continue
                w0 = j
                while j < n_inner and line[j]:
                    j += 1
                w1 = j
                if (w1 - w0) < min_wall or j >= n_inner:
                    continue
                g0 = j
                while j < n_inner and not line[j]:
                    j += 1
                g1 = j
                if j >= n_inner:
                    continue
                w2_0 = j
                k = j
                while k < n_inner and line[k]:
                    k += 1
                w2_1 = k
                gap_len = g1 - g0
                if (w2_1 - w2_0) < min_wall or not (min_gap <= gap_len <= max_gap):
                    continue
                # Verify gap is actually open perpendicular to the wall (not a solid pillar face).
                mid = (g0 + g1) // 2
                side_ok = True
                for off in (-2, 2):
                    if axis == "h":
                        yy = idx + off
                        if 0 <= yy < h and occ[yy, mid]:
                            side_ok = False
                    else:
                        xx = idx + off
                        if 0 <= xx < w and occ[mid, xx]:
                            side_ok = False
                if not side_ok:
                    continue
                # Deduplicate multi-pixel thick wall bands within 0.6 m.
                key = (axis, idx // 3, mid // 3)
                if key in seen_cells:
                    continue
                seen_cells.add(key)
                wall_c = origin + (idx + 0.5) * res
                a_c = origin + g0 * res
                b_c = origin + g1 * res
                c_c = 0.5 * (a_c + b_c)
                if axis == "h":
                    cxy = (c_c, wall_c)
                    ja, jb = (a_c, wall_c), (b_c, wall_c)
                else:
                    cxy = (wall_c, c_c)
                    ja, jb = (wall_c, a_c), (wall_c, b_c)
                found.append(
                    ShellDoorway(
                        doorway_id=len(found),
                        axis=axis,
                        wall_coord=wall_c,
                        gap_min=a_c,
                        gap_max=b_c,
                        center_xy=cxy,
                        width_m=(g1 - g0) * res,
                        jamb_a_xy=ja,
                        jamb_b_xy=jb,
                    )
                )

    _scan("h")
    _scan("v")
    # Merge close duplicates along the same wall thickness.
    merged: list[ShellDoorway] = []
    for dw in found:
        if any(
            m.axis == dw.axis
            and abs(m.wall_coord - dw.wall_coord) <= 0.45
            and abs(0.5 * (m.gap_min + m.gap_max) - 0.5 * (dw.gap_min + dw.gap_max)) <= 0.65
            for m in merged
        ):
            continue
        merged.append(
            ShellDoorway(
                doorway_id=len(merged),
                axis=dw.axis,
                wall_coord=dw.wall_coord,
                gap_min=dw.gap_min,
                gap_max=dw.gap_max,
                center_xy=dw.center_xy,
                width_m=dw.width_m,
                jamb_a_xy=dw.jamb_a_xy,
                jamb_b_xy=dw.jamb_b_xy,
            )
        )
    return merged


class OnlineInteractiveMap:
    """Dynamic occupancy map seeded with static structural walls only, updated from live depth."""

    def __init__(
        self,
        shell_occ: np.ndarray,
        origin: float = -2.0,
        res: float = 0.20,
        inflate_m: float = 0.32,
    ) -> None:
        self.dim = int(shell_occ.shape[0])
        assert shell_occ.shape == (self.dim, self.dim), "online_grid expects square dim x dim array"
        self.origin = float(origin)
        self.res = float(res)
        self.inflate_m = float(inflate_m)
        self.shell_bool = np.asarray(shell_occ, dtype=bool).copy()
        k3 = np.ones((3, 3), dtype=np.uint8)
        self.shell_dil = cv2.dilate(self.shell_bool.astype(np.uint8), k3) > 0
        # Dynamic grid: 0=unknown, 1=free, 2=occupied (permanent walls pre-marked occupied).
        self.grid = np.where(self.shell_bool, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)
        self.dynamic_grid = np.full((self.dim, self.dim), CELL_UNKNOWN, dtype=np.uint8)
        self.dynamic_grid[self.shell_bool] = CELL_OCCUPIED
        # Keep permanent immovable memory stamps separate from live depth clearing.
        self.taboo_masks: list[tuple[float, float, float]] = []
        rad = max(1, int(math.ceil(inflate_m / res)))
        yy, xx = np.ogrid[-rad : rad + 1, -rad : rad + 1]
        self._disk_u8 = ((xx * xx + yy * yy) * (res * res) <= inflate_m * inflate_m + 1e-6).astype(np.uint8)
        self.shell_inflated = cv2.dilate(self.shell_bool.astype(np.uint8), self._disk_u8) > 0
        self.doorways = detect_shell_doorways(self.shell_bool, origin, res)

    def reset_dynamic(self) -> None:
        self.grid[:] = np.where(self.shell_bool, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)
        self.dynamic_grid[:] = np.where(self.shell_bool, CELL_OCCUPIED, CELL_UNKNOWN).astype(np.uint8)
        self.taboo_masks.clear()

    def set_taboo_circle(self, cx: float, cy: float, radius_m: float) -> None:
        if any(math.hypot(cx - x, cy - y) <= 0.45 for x, y, _ in self.taboo_masks):
            return
        self.taboo_masks.append((float(cx), float(cy), float(radius_m)))

    def integrate_depth(
        self,
        depth: np.ndarray,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
        rx: float,
        ry: float,
        *,
        max_range: float = 5.5,
    ) -> None:
        """Integrate live RGB-D frame via Rust Bresenham ray clearing while preserving static shell."""
        if not is_vision_core_disabled() and _rust_integrate is not None:
            _rust_integrate(
                self.dynamic_grid,
                self.dim,
                self.origin,
                self.res,
                np.ascontiguousarray(depth, dtype=np.float32),
                float(k_mat[0, 0]),
                float(k_mat[1, 1]),
                float(k_mat[0, 2]),
                float(k_mat[1, 2]),
                np.ascontiguousarray(cam_t, dtype=np.float64),
                float(rx),
                float(ry),
                float(max_range),
                None,
            )
            self.dynamic_grid[self.shell_bool] = CELL_OCCUPIED
        else:
            self._py_integrate(depth, k_mat, cam_t, max_range)
        # Keep merged navigation grid synchronized with live depth observations + static shell.
        self.grid[:] = np.where(self.shell_bool, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)
        dyn_occ = self.dynamic_grid == CELL_OCCUPIED
        self.grid[dyn_occ] = CELL_OCCUPIED

    def _py_integrate(self, depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray, max_range: float) -> None:
        sub = depth[::4, ::4]
        vs, us = np.nonzero(np.isfinite(sub) & (sub >= 0.15) & (sub <= max_range))
        if us.size == 0:
            return
        pts = _unproject_pixels(
            (us * 4).astype(np.float64), (vs * 4).astype(np.float64), sub[vs, us].astype(np.float64), k_mat, cam_t
        )
        obs = pts[(pts[:, 2] >= 0.14) & (pts[:, 2] <= 1.25)]
        for p in obs:
            ix = int(math.floor((float(p[0]) - self.origin) / self.res))
            iy = int(math.floor((float(p[1]) - self.origin) / self.res))
            if 0 <= ix < self.dim and 0 <= iy < self.dim:
                self.dynamic_grid[iy, ix] = CELL_OCCUPIED

    def plan_path(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        use_dynamic: bool = False,
        extra_block_circle: tuple[float, float, float] | None = None,
    ) -> tuple[list[tuple[float, float]], float] | None:
        """Plan collision-inflated global path via Rust A* (fast, <2 ms on 320x320 grid)."""
        base = self.grid if use_dynamic else np.where(self.shell_bool, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)
        if use_dynamic or self.taboo_masks or extra_block_circle is not None:
            work_u8 = (base == CELL_OCCUPIED).astype(np.uint8)
            work_bool = work_u8.view(bool)
            for cx, cy, rad in self.taboo_masks:
                self._mark_circle(work_bool, cx, cy, rad)
            if extra_block_circle is not None:
                self._mark_circle(work_bool, *extra_block_circle)
            inflated = cv2.dilate(work_u8, self._disk_u8) > 0
        else:
            inflated = self.shell_inflated
        plan_grid = np.where(inflated, CELL_OCCUPIED, CELL_FREE).astype(np.uint8)

        # Ensure start/goal are free if slightly grazing an inflation margin.
        pts: list[tuple[float, float]] | None = None
        if not is_vision_core_disabled() and _rust_plan is not None:
            pts = _rust_plan(
                plan_grid,
                self.dim,
                self.origin,
                self.res,
                float(start_xy[0]),
                float(start_xy[1]),
                float(goal_xy[0]),
                float(goal_xy[1]),
                True,
            )
        else:
            pts = self._py_astar(plan_grid, start_xy, goal_xy)
        if not pts:
            return None
        path_len = sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts)))
        return [(float(x), float(y)) for x, y in pts], float(path_len)

    def plan_dual_around(
        self,
        start_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        blocker_xy: tuple[float, float],
        block_radius_m: float = 0.65,
    ) -> tuple[list[tuple[float, float]] | None, float | None, list[tuple[float, float]] | None, float | None]:
        """Compute direct path (through blocker) and bypass path (blocker marked occupied)."""
        p_res = self.plan_path(start_xy, goal_xy, use_dynamic=False)
        d_res = self.plan_path(
            start_xy, goal_xy, use_dynamic=False, extra_block_circle=(blocker_xy[0], blocker_xy[1], block_radius_m)
        )
        p_wps, p_len = p_res if p_res is not None else (None, None)
        d_wps, d_len = d_res if d_res is not None else (None, None)
        return p_wps, p_len, d_wps, d_len

    def _mark_circle(self, mask: np.ndarray, cx: float, cy: float, radius_m: float) -> None:
        r_c = max(1, int(math.ceil(radius_m / self.res)))
        ix = int(math.floor((cx - self.origin) / self.res))
        iy = int(math.floor((cy - self.origin) / self.res))
        x0, x1 = max(0, ix - r_c), min(self.dim, ix + r_c + 1)
        y0, y1 = max(0, iy - r_c), min(self.dim, iy + r_c + 1)
        if x1 <= x0 or y1 <= y0:
            return
        ys, xs = np.ogrid[y0:y1, x0:x1]
        wx = self.origin + (xs + 0.5) * self.res
        wy = self.origin + (ys + 0.5) * self.res
        mask[y0:y1, x0:x1] |= ((wx - cx) ** 2 + (wy - cy) ** 2) <= radius_m * radius_m

    def is_static_wall(self, x: float, y: float) -> bool:
        ix = int(math.floor((x - self.origin) / self.res))
        iy = int(math.floor((y - self.origin) / self.res))
        if 0 <= ix < self.dim and 0 <= iy < self.dim:
            return bool(self.shell_dil[iy, ix])
        return True

    def _py_astar(
        self, grid: np.ndarray, start_xy: tuple[float, float], goal_xy: tuple[float, float]
    ) -> list[tuple[float, float]] | None:
        import heapq

        def _cell(xy: tuple[float, float]) -> tuple[int, int]:
            return (
                max(0, min(self.dim - 1, int(math.floor((xy[0] - self.origin) / self.res)))),
                max(0, min(self.dim - 1, int(math.floor((xy[1] - self.origin) / self.res)))),
            )

        s, g = _cell(start_xy), _cell(goal_xy)
        pq: list[tuple[float, float, int, int]] = [(0.0, 0.0, s[0], s[1])]
        dist = {s: 0.0}
        prev: dict[tuple[int, int], tuple[int, int]] = {}
        while pq:
            _, d, x, y = heapq.heappop(pq)
            if (x, y) == g:
                out = []
                cur = g
                while cur != s:
                    out.append((self.origin + (cur[0] + 0.5) * self.res, self.origin + (cur[1] + 0.5) * self.res))
                    cur = prev[cur]
                out.append(start_xy)
                out.reverse()
                return out
            if d > dist.get((x, y), 1e12):
                continue
            for dx, dy, step in ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0), (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414)):
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.dim and 0 <= ny < self.dim and grid[ny, nx] != CELL_OCCUPIED:
                    nd = d + step
                    if nd < dist.get((nx, ny), 1e12):
                        dist[(nx, ny)] = nd
                        prev[(nx, ny)] = (x, y)
                        heapq.heappush(pq, (nd + math.hypot(g[0] - nx, g[1] - ny), nd, nx, ny))
        return None


def detect_corridor_blockers(
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    omap: OnlineInteractiveMap,
    *,
    stride: int = 3,
    z_min: float = 0.12,
    z_max: float = 1.20,
    d_max: float = 4.6,
    eps_m: float = 0.26,
    min_pts: int = 8,
) -> list[BlockerObservation]:
    """Detect residual 3D obstacle clusters from live depth not explained by permanent walls."""
    h, w = depth.shape[:2]
    sub = depth[::stride, ::stride]
    vs, us = np.nonzero(np.isfinite(sub) & (sub >= 0.18) & (sub <= d_max))
    if us.size < min_pts:
        return []
    full_u = (us * stride).astype(np.float64)
    full_v = (vs * stride).astype(np.float64)
    pts_w = _unproject_pixels(full_u, full_v, sub[vs, us].astype(np.float64), k_mat, cam_t)
    keep_z = (pts_w[:, 2] >= z_min) & (pts_w[:, 2] <= z_max)
    pts_w = pts_w[keep_z]
    full_u = full_u[keep_z]
    full_v = full_v[keep_z]
    if pts_w.shape[0] < min_pts:
        return []

    # Filter out permanent static structural walls (doorways remain open so doors & clutter survive!).
    is_res = np.array([not omap.is_static_wall(float(p[0]), float(p[1])) for p in pts_w], dtype=bool)
    pts_w = pts_w[is_res]
    full_u = full_u[is_res]
    full_v = full_v[is_res]
    if pts_w.shape[0] < min_pts:
        return []
    # Cap cloud size deterministically for real-time speed (< 0.8 ms DBSCAN).
    if pts_w.shape[0] > 420:
        idx = np.linspace(0, pts_w.shape[0] - 1, 420, dtype=int)
        pts_w, full_u, full_v = pts_w[idx], full_u[idx], full_v[idx]

    xy = np.ascontiguousarray(pts_w[:, :2], dtype=np.float64)
    if not is_vision_core_disabled() and _rust_dbscan is not None:
        labels = np.asarray(_rust_dbscan(xy, float(eps_m), int(min_pts)), dtype=np.int64)
    else:
        labels = _py_dbscan_2d(xy, eps_m, min_pts)

    out: list[BlockerObservation] = []
    for cid in sorted(set(int(v) for v in labels if v >= 0)):
        m = labels == cid
        if int(np.count_nonzero(m)) < min_pts:
            continue
        c_pts = pts_w[m]
        c_xy = c_pts[:, :2]
        c_u = full_u[m]
        c_v = full_v[m]
        mean = np.mean(c_xy, axis=0)
        centered = c_xy - mean
        cov = (centered.T @ centered) / max(1, c_xy.shape[0] - 1)
        eigvals, eigvecs = np.linalg.eigh(cov)
        major = eigvecs[:, 1]
        mn = float(np.linalg.norm(major))
        if mn < 1e-6:
            major = np.array([1.0, 0.0])
        else:
            major = major / mn
        proj_maj = centered @ major
        minor = np.array([-major[1], major[0]])
        proj_min = centered @ minor
        length = float(np.max(proj_maj) - np.min(proj_maj))
        width = float(np.max(proj_min) - np.min(proj_min))
        end_a = mean + float(np.min(proj_maj)) * major
        end_b = mean + float(np.max(proj_maj)) * major
        cx, cy = float(mean[0]), float(mean[1])
        z_max_c = float(np.max(c_pts[:, 2]))

        dw_id: int | None = None
        for dw in omap.doorways:
            if math.hypot(cx - dw.center_xy[0], cy - dw.center_xy[1]) <= 1.25:
                dw_id = dw.doorway_id
                break
        is_door = bool(dw_id is not None and z_max_c >= 0.88)
        bbox_px = (
            max(0, int(np.min(c_u)) - 8),
            max(0, int(np.min(c_v)) - 8),
            min(w, int(np.max(c_u)) + 8),
            min(h, int(np.max(c_v)) + 8),
        )
        out.append(
            BlockerObservation(
                centroid_xy=(cx, cy),
                size_xy=(width, length),
                z_max=z_max_c,
                pca_axis=(float(major[0]), float(major[1])),
                end_a_xy=(float(end_a[0]), float(end_a[1])),
                end_b_xy=(float(end_b[0]), float(end_b[1])),
                point_count=int(c_xy.shape[0]),
                is_door_like=is_door,
                doorway_id=dw_id,
                bbox_px=bbox_px,
            )
        )
    return out


def synthesize_push_plan(
    blocker: BlockerObservation,
    robot_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    omap: OnlineInteractiveMap,
    *,
    lateral_clearance_dir: float = 1.0,
) -> PushPlan:
    """Synthesize approach, outer-edge/box contact, and follow-through from live PCA geometry."""
    cx, cy = blocker.centroid_xy
    if blocker.is_door_like and blocker.doorway_id is not None:
        dw = omap.doorways[blocker.doorway_id]
        # Estimate hinge side as whichever PCA endpoint is closer to a structural doorway jamb.
        da = min(math.hypot(blocker.end_a_xy[0] - dw.jamb_a_xy[0], blocker.end_a_xy[1] - dw.jamb_a_xy[1]),
                 math.hypot(blocker.end_a_xy[0] - dw.jamb_b_xy[0], blocker.end_a_xy[1] - dw.jamb_b_xy[1]))
        db = min(math.hypot(blocker.end_b_xy[0] - dw.jamb_a_xy[0], blocker.end_b_xy[1] - dw.jamb_a_xy[1]),
                 math.hypot(blocker.end_b_xy[0] - dw.jamb_b_xy[0], blocker.end_b_xy[1] - dw.jamb_b_xy[1]))
        hinge, free_end = (blocker.end_a_xy, blocker.end_b_xy) if da <= db else (blocker.end_b_xy, blocker.end_a_xy)
        # Push near outer edge (72% from hinge toward free edge) for maximum lever torque.
        tx = 0.72 * free_end[0] + 0.28 * hinge[0]
        ty = 0.72 * free_end[1] + 0.28 * hinge[1]
        if dw.axis == "h":
            sgn = 1.0 if goal_xy[1] >= dw.wall_coord else -1.0
            pre = (tx, dw.wall_coord - 0.90 * sgn)
            follow = (dw.center_xy[0], dw.wall_coord + 1.25 * sgn)
        else:
            sgn = 1.0 if goal_xy[0] >= dw.wall_coord else -1.0
            pre = (dw.wall_coord - 0.90 * sgn, ty)
            follow = (dw.wall_coord + 1.25 * sgn, dw.center_xy[1])
        return PushPlan(pre_xy=pre, contact_xy=(tx, ty), follow_xy=follow, hinge_xy=hinge, is_door=True, lateral_dir=0.0)

    # Movable box/crate: push along robot->cluster direction with slight bias toward open lateral side.
    dx, dy = cx - robot_xy[0], cy - robot_xy[1]
    nrm = max(1e-6, math.hypot(dx, dy))
    ux, uy = dx / nrm, dy / nrm
    px, py = -uy, ux  # left unit normal
    sgn_lat = 1.0 if lateral_clearance_dir >= 0.0 else -1.0
    pre = (cx - 0.85 * ux, cy - 0.85 * uy)
    contact = (cx, cy)
    follow = (cx + 1.05 * ux + 0.55 * sgn_lat * px, cy + 1.05 * uy + 0.55 * sgn_lat * py)
    return PushPlan(pre_xy=pre, contact_xy=contact, follow_xy=follow, hinge_xy=None, is_door=False, lateral_dir=sgn_lat)


def path_crosses_blocker(
    wps: list[tuple[float, float]] | None,
    blocker_xy: tuple[float, float],
    hit_radius_m: float = 0.62,
) -> bool:
    if not wps or len(wps) < 2:
        return False
    bx, by = blocker_xy
    for i in range(len(wps) - 1):
        x0, y0 = wps[i]
        x1, y1 = wps[i + 1]
        dx, dy = x1 - x0, y1 - y0
        denom = dx * dx + dy * dy
        t = 0.0 if denom <= 1e-12 else max(0.0, min(1.0, ((bx - x0) * dx + (by - y0) * dy) / denom))
        if math.hypot(bx - (x0 + t * dx), by - (y0 + t * dy)) <= hit_radius_m:
            return True
    return False


@dataclass
class SpatialAffordanceEntry:
    """Spatially indexed interactive node coupling graph state with Beta impedance belief."""

    node_id: str
    kind: str
    xy: tuple[float, float]
    belief: BetaResistanceBelief = field(default_factory=BetaResistanceBelief)
    known_swing_mode: str = ""
    known_hinge_side: str = ""
    known_spring: bool | None = None


class SpatialAffordanceIndex:
    """Nearest-spatial lookup binding zero-prior depth clusters to persistent SQLite nodes."""

    def __init__(self, graph: InteractionGraph | None = None, match_radius_m: float = 0.90) -> None:
        self.graph = graph if graph is not None else InteractionGraph()
        self.match_radius_m = float(match_radius_m)
        self.entries: dict[str, SpatialAffordanceEntry] = {}
        self._store: Any | None = None
        self._map_id: str = ""
        self._epoch: int = 0

    def bind_store(self, store: Any, map_id: str, epoch: int) -> None:
        """Bind a TemporalStore or TemporalMemoryModule for SQLite affordance persistence."""
        self._store = store
        self._map_id = str(map_id or "")
        self._epoch = int(epoch)

    def _entry_extra(self, entry: SpatialAffordanceEntry) -> dict[str, Any]:
        return {
            "belief": entry.belief.to_dict(),
            "known_swing_mode": entry.known_swing_mode,
            "known_hinge_side": entry.known_hinge_side,
            "known_spring": entry.known_spring,
        }

    def _persist_entry(self, entry: SpatialAffordanceEntry) -> None:
        if self._store is None or not self._map_id or self._epoch <= 0:
            return
        node = self.graph.get_node(entry.node_id)
        if node is None:
            state = "immovable" if entry.belief.is_immovable else "uncertain"
            node = self.graph.upsert_node(
                entry.node_id,
                "door" if entry.kind == "channel" else "box",
                entry.kind,
                entry.xy,
                state=state,
                radius_m=0.65,
                confidence=0.60,
                ts=float(entry.belief.updated_ts),
                source="contact",
            )
        row = node.to_dict()
        row["extra"] = self._entry_extra(entry)
        self._store.save_affordance_node(self._map_id, self._epoch, row)

    def load_from_store(self) -> int:
        """Restore both InteractionGraph rows and SpatialAffordanceEntry beliefs from SQLite."""
        if self._store is None or not self._map_id or self._epoch <= 0:
            return 0
        raw_store = self._store.store if (hasattr(self._store, "store") and self._store.store is not None) else self._store
        rows = raw_store.load_affordance_nodes(self._map_id, self._epoch)
        self.graph.load_rows(rows)
        for row in rows:
            nid = str(row["node_id"])
            pos = row.get("position_xy") or (row.get("x", 0.0), row.get("y", 0.0))
            extra = row.get("extra") or {}
            raw_spring = extra.get("known_spring")
            self.entries[nid] = SpatialAffordanceEntry(
                node_id=nid,
                kind=str(row.get("kind", "movable_clutter")),
                xy=(float(pos[0]), float(pos[1])),
                belief=BetaResistanceBelief.from_dict(extra.get("belief") or {}),
                known_swing_mode=str(extra.get("known_swing_mode", "")),
                known_hinge_side=str(extra.get("known_hinge_side", "")),
                known_spring=(None if raw_spring is None else bool(raw_spring)),
            )
        return len(rows)

    def lookup_or_create(
        self,
        xy: tuple[float, float],
        *,
        is_door: bool,
        now_ts: float,
    ) -> SpatialAffordanceEntry:
        best: SpatialAffordanceEntry | None = None
        best_d = self.match_radius_m
        for entry in self.entries.values():
            d = math.hypot(xy[0] - entry.xy[0], xy[1] - entry.xy[1])
            if d <= best_d:
                best = entry
                best_d = d
        if best is not None:
            return best
        nid = f"obj_{int(round(xy[0] * 10))}_{int(round(xy[1] * 10))}_{len(self.entries)}"
        kind = "channel" if is_door else "movable_clutter"
        entry = SpatialAffordanceEntry(node_id=nid, kind=kind, xy=(float(xy[0]), float(xy[1])))
        entry.belief.updated_ts = float(now_ts)
        self.entries[nid] = entry
        self.graph.upsert_node(
            nid,
            "door" if is_door else "box",
            kind,
            entry.xy,
            state="uncertain",
            radius_m=0.65,
            confidence=0.60,
            ts=float(now_ts),
            source="visual",
        )
        return entry

    def record_outcome(
        self,
        entry: SpatialAffordanceEntry,
        *,
        succeeded: bool,
        peak_resistance: float,
        now_ts: float,
    ) -> None:
        entry.belief.update(succeeded=succeeded, peak_resistance=peak_resistance, now_ts=now_ts)
        state = "open" if (succeeded and entry.kind == "channel") else ("moved" if succeeded else "immovable")
        self.graph.update_state(
            entry.node_id,
            state,
            ts=float(now_ts),
            confidence=(0.95 if not succeeded else 0.90),
            source="contact",
        )
        self._persist_entry(entry)

    def record_door_kinematics(
        self,
        entry: SpatialAffordanceEntry,
        *,
        swing_mode: str = "",
        hinge_side: str = "",
        spring_detected: bool | None = None,
    ) -> None:
        if swing_mode in ("push", "pull"):
            entry.known_swing_mode = swing_mode
        if hinge_side in ("left", "right"):
            entry.known_hinge_side = hinge_side
        if spring_detected is not None:
            entry.known_spring = bool(spring_detected)
        self._persist_entry(entry)

    def serialize(self) -> list[dict[str, Any]]:
        return [
            {
                "node_id": e.node_id,
                "kind": e.kind,
                "xy": [e.xy[0], e.xy[1]],
                "belief": e.belief.to_dict(),
                "known_swing_mode": e.known_swing_mode,
                "known_hinge_side": e.known_hinge_side,
                "known_spring": e.known_spring,
            }
            for e in self.entries.values()
        ]

    def restore(self, rows: list[dict[str, Any]]) -> None:
        for row in rows:
            nid = str(row["node_id"])
            xy = (float(row["xy"][0]), float(row["xy"][1]))
            raw_spring = row.get("known_spring")
            entry = SpatialAffordanceEntry(
                node_id=nid,
                kind=str(row.get("kind", "movable_clutter")),
                xy=xy,
                belief=BetaResistanceBelief.from_dict(row.get("belief", {})),
                known_swing_mode=str(row.get("known_swing_mode", "")),
                known_hinge_side=str(row.get("known_hinge_side", "")),
                known_spring=(None if raw_spring is None else bool(raw_spring)),
            )
            self.entries[nid] = entry
            if entry.belief.is_immovable:
                state = "immovable"
            elif entry.belief.observations > 0:
                state = "open" if entry.kind == "channel" else "moved"
            else:
                state = "uncertain"
            self.graph.upsert_node(
                nid,
                "door" if entry.kind == "channel" else "box",
                entry.kind,
                xy,
                state=state,
                radius_m=0.65,
                confidence=(0.95 if state == "immovable" else (0.90 if state in ("open", "moved") else 0.60)),
                ts=float(entry.belief.updated_ts),
                source=("contact" if entry.belief.observations > 0 else "visual"),
            )


def _py_dbscan_2d(xy: np.ndarray, eps: float, min_pts: int) -> np.ndarray:
    n = xy.shape[0]
    labels = np.full(n, -1, dtype=np.int64)
    cid = 0
    visited = np.zeros(n, dtype=bool)
    eps2 = eps * eps
    for i in range(n):
        if visited[i]:
            continue
        visited[i] = True
        d2 = np.sum((xy - xy[i]) ** 2, axis=1)
        nbrs = list(np.nonzero(d2 <= eps2)[0])
        if len(nbrs) < min_pts:
            continue
        labels[i] = cid
        k = 0
        while k < len(nbrs):
            j = int(nbrs[k])
            if not visited[j]:
                visited[j] = True
                jd2 = np.sum((xy - xy[j]) ** 2, axis=1)
                jnbrs = np.nonzero(jd2 <= eps2)[0]
                if jnbrs.size >= min_pts:
                    nbrs.extend(int(v) for v in jnbrs if int(v) not in nbrs)
            if labels[j] < 0:
                labels[j] = cid
            k += 1
        cid += 1
    return labels
