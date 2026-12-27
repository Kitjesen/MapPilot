"""Faithful MuJoCo 4.1 adaptations of published external interactive-navigation baselines.

Every baseline is adapted transparently to the 16-DoF armless quadruped RL controller
without strawman handicaps. Upstream differences (e.g., VLM API replaced by deterministic
goal-bearing oracle; Isaac Gym GPU Halton-MPPI replaced by CPU rolling-depth MPPI;
arm pushing replaced by forward chassis contact) are documented in docstrings and the paper.
"""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from decision.semantic_navigation.agentic_harness import _path_to_poses, _unproject_pixels
from sim.compat.engine.core.engine import VelocityCommand

EXT_DWA = "Ext_DWA"
EXT_HYBRIDA = "Ext_HybridA_Push"
EXT_SVG_MPPI = "Ext_SVG_MPPI"
EXT_NAMOUNC = "Ext_NAMOUnc"
EXT_VLMNAV = "Ext_VLMnav_Geom"
EXT_MULTINAV = "Ext_MultINav"

# Local quadruped calibration parameters inspired by Bi et al. (IROS 2025, arXiv:2503.01474),
# not upstream planner defaults (in Bi et al., 10 s is the RL episode duration).
HYBRIDA_VNOM_MPS = 0.45
HYBRIDA_T_PUSH_S = 10.0

# Zhang et al. (2025, arXiv:2509.12723): Laplace criterion over uncertainty interval -> p_eff = 0.50.
NAMOUNC_P_LAPLACE = 0.50

# Goetting et al. (NeuS 2025, arXiv:2411.05755): polar action proposer & 2D voxel navigability mask.
VLMNAV_VOXEL_M = 0.10
VLMNAV_R_MAX_M = 3.0
VLMNAV_CLIP_FRAC = 0.66
VLMNAV_EXPLORE_R_M = 2.0
VLMNAV_HEIGHT_MIN_M = 0.20
VLMNAV_HEIGHT_MAX_M = 0.72
VLMNAV_RAYS_DEG = tuple(range(-40, 41, 8))  # 11 rays, step 8 deg


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def depth_to_obs_xy(
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    *,
    stride: int = 4,
    z_min: float = 0.08,
    z_max: float = 0.72,
    d_max: float = 4.0,
    max_pts: int = 400,
) -> np.ndarray:
    """Unproject depth image to 2D world obstacle points within height band [z_min, z_max]."""
    sub_d = depth[::stride, ::stride]
    vs, us = np.nonzero(np.isfinite(sub_d) & (sub_d >= 0.06) & (sub_d <= d_max))
    if us.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    pts_w = _unproject_pixels(
        (us * stride).astype(np.float64),
        (vs * stride).astype(np.float64),
        sub_d[vs, us].astype(np.float64),
        k_mat,
        cam_t,
    )
    mask = (pts_w[:, 2] >= z_min) & (pts_w[:, 2] <= z_max)
    obs = pts_w[mask, :2]
    if obs.shape[0] > max_pts:
        obs = obs[np.linspace(0, obs.shape[0] - 1, max_pts, dtype=int)]
    return obs


def depth_open_side(depth: np.ndarray) -> float:
    """Pick lateral bypass direction (+1 left / -1 right) from live median depth."""
    h, w = depth.shape[:2]
    band = depth[h // 3 : (2 * h) // 3, :]
    lv = band[:, : w // 2]
    rv = band[:, w // 2 :]
    l_ok = lv[np.isfinite(lv) & (lv >= 0.15) & (lv <= 15.0)]
    r_ok = rv[np.isfinite(rv) & (rv >= 0.15) & (rv <= 15.0)]
    l_med = float(np.median(l_ok)) if l_ok.size > 0 else 0.0
    r_med = float(np.median(r_ok)) if r_ok.size > 0 else 0.0
    return 1.0 if l_med >= r_med else -1.0


def hybrida_should_push(free_len_m: float | None, direct_len_m: float) -> bool:
    """Bi et al. (IROS 2025) fixed pushing time-cost comparison against free detour."""
    if free_len_m is None or not math.isfinite(free_len_m):
        return True
    c_nav_free = free_len_m / HYBRIDA_VNOM_MPS
    c_push = (direct_len_m / HYBRIDA_VNOM_MPS) + HYBRIDA_T_PUSH_S
    return c_push < c_nav_free


def namounc_should_push(
    free_len_m: float | None,
    direct_len_m: float,
    fail_len_m: float | None = None,
    *,
    probe_m: float = 0.8,
    push_m: float = 1.2,
    abort_m: float = 1.5,
    fall_m: float = 0.4,
) -> bool:
    """Zhang et al. (2025) Laplace interval midpoint (p = 0.50) remove-vs-bypass rule."""
    if free_len_m is None or not math.isfinite(free_len_m):
        return True
    c_best = probe_m + direct_len_m + push_m + fall_m
    eff_fail = fail_len_m if (fail_len_m is not None and math.isfinite(fail_len_m)) else (free_len_m + 0.6)
    c_worst = probe_m + eff_fail + abort_m + fall_m
    # Laplace criterion: equal weights on interval endpoints min([C]) and max([C]).
    u_remove = NAMOUNC_P_LAPLACE * c_best + (1.0 - NAMOUNC_P_LAPLACE) * c_worst
    return u_remove < free_len_m


def svg_node_prior_cost(label: str) -> float:
    """Visual-prior movability penalty (equivalent m) matching SVG-MPPI's continuous node effort."""
    tag = str(label).lower()
    if "door" in tag:
        return 0.35
    if "box" in tag:
        return 0.45
    return 0.60


def svg_choose_route(
    direct_wps: list[tuple[float, float]],
    detour_wps: list[tuple[float, float]] | None,
    label: str,
) -> tuple[bool, list[tuple[float, float]]]:
    """Global SVG shortest-cost edge+movability selection (distance + scaled movability effort).

    Upstream SVG-MPPI (Weeda et al., ICRA 2025) assigns passage node cost proportional to mass
    below mass_threshold. Without mass oracle, visual-prior movability scales by 6.0 m/unit.
    """
    if detour_wps is None:
        return True, direct_wps
    d_len = sum(math.hypot(direct_wps[i][0] - direct_wps[i - 1][0], direct_wps[i][1] - direct_wps[i - 1][1]) for i in range(1, len(direct_wps)))
    f_len = sum(math.hypot(detour_wps[i][0] - detour_wps[i - 1][0], detour_wps[i][1] - detour_wps[i - 1][1]) for i in range(1, len(detour_wps)))
    prior = svg_node_prior_cost(label)
    c_push = d_len + 6.0 * prior
    if c_push < f_len:
        return True, direct_wps
    return False, detour_wps


class SvgMppiController:
    """CPU adaptation of Weeda et al. (ICRA 2025) MPPI tracker over rolling depth obstacles.

    Removing a zone from `push_zones` upon sustained resistance immediately reverts its depth
    returns to `static_obs` with `w_obs_static = 28.0` for online bypass replanning (Sec. III-C).
    """

    def __init__(self, *, k_samples: int = 64, horizon: int = 16, dt_s: float = 0.15, lam: float = 1.0, seed: int = 0) -> None:
        self.k_samples = k_samples
        self.horizon = horizon
        self.dt_s = dt_s
        self.lam = lam
        self.w_obs_static = 28.0
        self.rng = np.random.default_rng(seed)
        self.u_mean = np.zeros((horizon, 2), dtype=np.float64)
        self.u_mean[:, 0] = 0.34
        self.obs_buf: list[np.ndarray] = []

    def reset(self) -> None:
        self.u_mean[:] = 0.0
        self.u_mean[:, 0] = 0.34
        self.obs_buf.clear()

    def plan(
        self,
        depth: np.ndarray,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
        rx: float,
        ry: float,
        yaw: float,
        goal_xy: tuple[float, float],
        *,
        push_zones: list[tuple[float, float, float, float]] | None = None,
    ) -> VelocityCommand:
        """Sample K control rollouts, score goal/progress/static-obstacle/movability costs, return u_0.

        Each item in `push_zones` is (cx, cy, radius_m, movability_prior). Obstacles inside a
        push zone incur the softer visual-prior effort cost instead of the static wall penalty.
        """
        new_obs = depth_to_obs_xy(depth, k_mat, cam_t, z_min=0.08, z_max=0.72, d_max=4.0, max_pts=320)
        if new_obs.shape[0] > 0:
            self.obs_buf.append(new_obs)
            if len(self.obs_buf) > 8:
                del self.obs_buf[:-8]
        obs_xy = np.vstack(self.obs_buf) if self.obs_buf else np.zeros((0, 2), dtype=np.float64)
        if obs_xy.shape[0] > 600:
            obs_xy = obs_xy[np.linspace(0, obs_xy.shape[0] - 1, 600, dtype=int)]

        k = self.k_samples
        h = self.horizon
        noise_v = self.rng.normal(0.0, 0.14, size=(k, h))
        noise_w = self.rng.normal(0.0, 0.58, size=(k, h))
        u_v = np.clip(self.u_mean[None, :, 0] + noise_v, 0.0, 0.48)
        u_w = np.clip(self.u_mean[None, :, 1] + noise_w, -0.85, 0.85)
        u_seq = np.stack([u_v, u_w], axis=-1)

        xs = np.full(k, rx, dtype=np.float64)
        ys = np.full(k, ry, dtype=np.float64)
        ths = np.full(k, yaw, dtype=np.float64)
        costs = np.zeros(k, dtype=np.float64)

        static_obs = obs_xy
        zone_arr = push_zones or []
        if obs_xy.shape[0] > 0 and zone_arr:
            is_static = np.ones(obs_xy.shape[0], dtype=bool)
            for cx, cy, rad, _ in zone_arr:
                d_z = np.hypot(obs_xy[:, 0] - cx, obs_xy[:, 1] - cy)
                is_static &= d_z > rad
            static_obs = obs_xy[is_static]

        gx, gy = goal_xy
        robot_r = 0.28
        for t in range(h):
            xs = xs + u_v[:, t] * np.cos(ths) * self.dt_s
            ys = ys + u_v[:, t] * np.sin(ths) * self.dt_s
            ths = np.arctan2(np.sin(ths + u_w[:, t] * self.dt_s), np.cos(ths + u_w[:, t] * self.dt_s))

            if static_obs.shape[0] > 0:
                dx = xs[:, None] - static_obs[None, :, 0]
                dy = ys[:, None] - static_obs[None, :, 1]
                d_min = np.sqrt(np.min(dx * dx + dy * dy, axis=1))
                hit = d_min < robot_r
                near = (d_min >= robot_r) & (d_min < robot_r + 0.14)
                costs += self.w_obs_static * hit.astype(np.float64)
                costs += 3.0 * near.astype(np.float64) * (robot_r + 0.14 - d_min)

            for cx, cy, rad, prior in zone_arr:
                in_zone = np.hypot(xs - cx, ys - cy) < (rad + 0.10)
                costs += (0.8 * prior) * in_zone.astype(np.float64)

            d_g = np.hypot(gx - xs, gy - ys)
            costs += 0.35 * d_g + 0.06 * (u_w[:, t] ** 2) + 0.18 * np.maximum(0.0, 0.28 - u_v[:, t])

        d_term = np.hypot(gx - xs, gy - ys)
        h_err = np.abs(np.arctan2(np.sin(np.arctan2(gy - ys, gx - xs) - ths), np.cos(np.arctan2(gy - ys, gx - xs) - ths)))
        costs += 5.5 * d_term + 1.0 * (h_err / math.pi)

        min_c = float(np.min(costs))
        weights = np.exp(-(costs - min_c) / max(1e-4, self.lam))
        w_sum = float(np.sum(weights))
        if w_sum <= 1e-12 or not math.isfinite(w_sum):
            open_s = depth_open_side(depth)
            return VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.55 * open_s)
        weights /= w_sum

        u_opt = np.tensordot(weights, u_seq, axes=([0], [0]))
        self.u_mean[:-1] = u_opt[1:]
        self.u_mean[-1] = u_opt[-1]
        vx, wz = float(u_opt[0, 0]), float(u_opt[0, 1])
        if vx < 0.08 and abs(wz) < 0.20:
            wz = 0.58 * depth_open_side(depth)
        return VelocityCommand(linear_x=vx, linear_y=0.0, angular_z=wz)


def vlmnav_ray_blocked(
    path_xy: list[tuple[float, float]],
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    *,
    h_min: float = VLMNAV_HEIGHT_MIN_M,
    h_max: float = VLMNAV_HEIGHT_MAX_M,
    voxel_m: float = VLMNAV_VOXEL_M,
    body_r_m: float = 0.24,
) -> bool:
    """Binary 2D voxel navigability check inspired by VLMnav (Goetting et al., NeuS 2025).

    Marks any 2D voxel occupied if unprojected depth returns fall inside [h_min, h_max], evaluated
    along the identical 3.0 m rollout horizon used by the 1-way, 2-state, and 4-state comparators.
    """
    poses, _ = _path_to_poses(path_xy, 3.0, 0.02, 0.20)
    check_pts = [(float(p[0]), float(p[1])) for p in poses if p[3] >= 0.45]
    if len(check_pts) < 2:
        return False
    obs_xy = depth_to_obs_xy(depth, k_mat, cam_t, stride=3, z_min=h_min, z_max=h_max, d_max=4.2, max_pts=900)
    if obs_xy.shape[0] == 0:
        return False
    occ_cells = {(int(math.floor(p[0] / voxel_m)), int(math.floor(p[1] / voxel_m))) for p in obs_xy}
    pad = max(1, int(round(body_r_m / voxel_m)))
    for i in range(len(check_pts) - 1):
        x0, y0 = check_pts[i]
        x1, y1 = check_pts[i + 1]
        seg_l = math.hypot(x1 - x0, y1 - y0)
        n_sub = max(2, int(math.ceil(seg_l / voxel_m)))
        for k in range(n_sub + 1):
            t = k / n_sub
            px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            cx, cy = int(math.floor(px / voxel_m)), int(math.floor(py / voxel_m))
            for dx in range(-pad, pad + 1):
                for dy in range(-pad, pad + 1):
                    if (dx * dx + dy * dy) * (voxel_m * voxel_m) <= body_r_m * body_r_m + 1e-6:
                        if (cx + dx, cy + dy) in occ_cells:
                            return True
    return False


class VlmnavGeomAgent:
    """Geometry-only adaptation of VLMnav (NeuS 2025) with deterministic goal-bearing oracle head.

    Uses a 0.10 m 2D voxel navigability/explored map and 11 polar rays in [-40, +40] deg.
    Replaces the VLM API with a zero-latency deterministic oracle-goal-bearing heuristic.
    """

    def __init__(self, *, voxel_m: float = VLMNAV_VOXEL_M, r_max: float = VLMNAV_R_MAX_M) -> None:
        self.voxel_m = voxel_m
        self.r_max = r_max
        self.occ: set[tuple[int, int]] = set()
        self.explored: set[tuple[int, int]] = set()
        rad_c = int(math.floor(VLMNAV_EXPLORE_R_M / self.voxel_m))
        r2 = VLMNAV_EXPLORE_R_M * VLMNAV_EXPLORE_R_M
        m2 = self.voxel_m * self.voxel_m
        self._exp_off = [(dx, dy) for dx in range(-rad_c, rad_c + 1) for dy in range(-rad_c, rad_c + 1) if (dx * dx + dy * dy) * m2 <= r2]
        pad_c = max(1, int(round(0.24 / self.voxel_m)))
        self._pad_off = [(dx, dy) for dx in range(-pad_c, pad_c + 1) for dy in range(-pad_c, pad_c + 1) if (dx * dx + dy * dy) * m2 <= 0.24 * 0.24 + 1e-6]

    def reset(self) -> None:
        self.occ.clear()
        self.explored.clear()

    def _cell(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor(x / self.voxel_m)), int(math.floor(y / self.voxel_m)))

    def _update_maps(self, rx: float, ry: float, depth: np.ndarray, k_mat: np.ndarray, cam_t: np.ndarray) -> None:
        obs_xy = depth_to_obs_xy(depth, k_mat, cam_t, stride=3, z_min=VLMNAV_HEIGHT_MIN_M, z_max=VLMNAV_HEIGHT_MAX_M, d_max=4.2, max_pts=700)
        for p in obs_xy:
            self.occ.add(self._cell(float(p[0]), float(p[1])))
        cx, cy = self._cell(rx, ry)
        for dx, dy in self._exp_off:
            self.explored.add((cx + dx, cy + dy))

    def propose_target(
        self,
        rx: float,
        ry: float,
        yaw: float,
        goal_xy: tuple[float, float],
        depth: np.ndarray,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
    ) -> tuple[float, float] | None:
        """Project 11 polar rays, clip by binary voxel map, pick best goal-bearing unexplored ray."""
        self._update_maps(rx, ry, depth, k_mat, cam_t)
        gx, gy = goal_xy
        d_goal = math.hypot(gx - rx, gy - ry)
        cands: list[tuple[float, float, float]] = []
        occ = self.occ
        pad_off = self._pad_off

        for deg in VLMNAV_RAYS_DEG:
            theta = _wrap(yaw + math.radians(float(deg)))
            ct, st = math.cos(theta), math.sin(theta)
            r_free = 0.0
            r = 0.20
            blocked = False
            while r <= self.r_max:
                px, py = rx + r * ct, ry + r * st
                cx, cy = self._cell(px, py)
                for dx, dy in pad_off:
                    if (cx + dx, cy + dy) in occ:
                        blocked = True
                        break
                if blocked:
                    break
                r_free = r
                r += self.voxel_m
            r_act = min(self.r_max, VLMNAV_CLIP_FRAC * r_free if blocked else r_free)
            if r_act < 0.45:
                continue
            tx, ty = rx + r_act * ct, ry + r_act * st
            prog = d_goal - math.hypot(gx - tx, gy - ty)
            unexp = 0.0 if self._cell(tx, ty) in self.explored else 0.45
            heading = (math.pi - abs(_wrap(math.atan2(gy - ry, gx - rx) - theta))) / math.pi
            score = 1.6 * prog + 0.5 * heading + unexp
            cands.append((score, tx, ty))

        if not cands:
            return None
        cands.sort(key=lambda item: item[0], reverse=True)
        return (cands[0][1], cands[0][2])
