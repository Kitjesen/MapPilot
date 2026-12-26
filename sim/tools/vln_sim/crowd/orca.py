"""Deterministic 2D ORCA + social-force crowd trajectory generator."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence

import numpy as np
from sim.tools.vln_sim.contracts import ActorTrajectory, CrowdSchedule, read_json, write_json

DEFAULT_ACTOR_RADIUS = 0.28
_EPS = 1e-9

Vec2 = tuple[float, float]
OrcaLine = tuple[float, float, float, float]  # (px, py, dx, dy)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _aabb_closest(
    px: float, py: float, ox0: float, oy0: float, ox1: float, oy1: float
) -> tuple[float, float, float, float, float]:
    """Return (cx, cy, signed_dist, nx, ny) from point to AABB."""
    cx = ox0 if px < ox0 else (ox1 if px > ox1 else px)
    cy = oy0 if py < oy0 else (oy1 if py > oy1 else py)
    dx = px - cx
    dy = py - cy
    dist = math.hypot(dx, dy)
    if dist > _EPS:
        inv = 1.0 / dist
        return cx, cy, dist, dx * inv, dy * inv

    # Inside AABB: push toward the nearest face.
    m0, m1, m2, m3 = px - ox0, ox1 - px, py - oy0, oy1 - py
    m_min = min(m0, m1, m2, m3)
    if m_min == m0:
        return ox0, py, -m0, -1.0, 0.0
    if m_min == m1:
        return ox1, py, -m1, 1.0, 0.0
    if m_min == m2:
        return px, oy0, -m2, 0.0, -1.0
    return px, oy1, -m3, 0.0, 1.0


def _min_obstacle_clearance(
    px: float, py: float, obstacles: tuple[tuple[float, float, float, float], ...]
) -> float:
    best = float("inf")
    for ox0, oy0, ox1, oy1 in obstacles:
        _, _, dist, _, _ = _aabb_closest(px, py, ox0, oy0, ox1, oy1)
        if dist < best:
            best = dist
    return best


def _segment_hits_aabb(
    p0: Vec2, p1: Vec2, obs: tuple[float, float, float, float], pad: float
) -> bool:
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    tmin, tmax = 0.0, 1.0
    for p_start, d_axis, lo, hi in (
        (p0[0], dx, obs[0] - pad, obs[2] + pad),
        (p0[1], dy, obs[1] - pad, obs[3] + pad),
    ):
        if abs(d_axis) < _EPS:
            if p_start < lo or p_start > hi:
                return False
        else:
            t1 = (lo - p_start) / d_axis
            t2 = (hi - p_start) / d_axis
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def _segment_clear(
    p0: Vec2,
    p1: Vec2,
    obstacles: tuple[tuple[float, float, float, float], ...],
    pad: float,
) -> bool:
    return all(not _segment_hits_aabb(p0, p1, obs, pad) for obs in obstacles)


def _lp1(
    lines: list[OrcaLine],
    idx: int,
    radius: float,
    ox: float,
    oy: float,
    dir_opt: bool,
) -> tuple[bool, float, float]:
    px, py, dx, dy = lines[idx]
    dot_pd = px * dx + py * dy
    disc = dot_pd * dot_pd + radius * radius - (px * px + py * py)
    if disc < 0.0:
        return False, 0.0, 0.0
    sq = math.sqrt(disc)
    t_left, t_right = -dot_pd - sq, -dot_pd + sq
    for k in range(idx):
        pkx, pky, dkx, dky = lines[k]
        denom = dx * dky - dy * dkx
        num = dkx * (py - pky) - dky * (px - pkx)
        if abs(denom) <= _EPS:
            if num < 0.0:
                return False, 0.0, 0.0
            continue
        t = num / denom
        if denom > 0.0:
            if t < t_right:
                t_right = t
        else:
            if t > t_left:
                t_left = t
        if t_left > t_right:
            return False, 0.0, 0.0
    if dir_opt:
        t = t_right if (ox * dx + oy * dy) > 0.0 else t_left
    else:
        t = dx * (ox - px) + dy * (oy - py)
        if t < t_left:
            t = t_left
        elif t > t_right:
            t = t_right
    return True, px + t * dx, py + t * dy


def _lp2(
    lines: list[OrcaLine],
    radius: float,
    ox: float,
    oy: float,
    dir_opt: bool,
) -> tuple[int, float, float]:
    if dir_opt:
        rx, ry = ox * radius, oy * radius
    else:
        norm = math.hypot(ox, oy)
        if norm > radius:
            s = radius / norm
            rx, ry = ox * s, oy * s
        else:
            rx, ry = ox, oy
    for i, (px, py, dx, dy) in enumerate(lines):
        if dx * (ry - py) - dy * (rx - px) < 0.0:
            ok, cx, cy = _lp1(lines, i, radius, ox, oy, dir_opt)
            if not ok:
                return i, rx, ry
            rx, ry = cx, cy
    return len(lines), rx, ry


def _lp3(
    lines: list[OrcaLine],
    num_fixed: int,
    begin_idx: int,
    radius: float,
    rx: float,
    ry: float,
) -> tuple[float, float]:
    distance = 0.0
    for i in range(begin_idx, len(lines)):
        pix, piy, dix, diy = lines[i]
        if dix * (piy - ry) - diy * (pix - rx) > distance:
            proj = lines[:num_fixed]
            for j in range(num_fixed, i):
                pjx, pjy, djx, djy = lines[j]
                denom = dix * djy - diy * djx
                if abs(denom) <= _EPS:
                    if dix * djx + diy * djy > 0.0:
                        continue
                    ptx, pty = 0.5 * (pix + pjx), 0.5 * (piy + pjy)
                else:
                    scale = (djx * (piy - pjy) - djy * (pix - pjx)) / denom
                    ptx, pty = pix + scale * dix, piy + scale * diy
                bdx, bdy = djx - dix, djy - diy
                bnorm = math.hypot(bdx, bdy)
                if bnorm <= _EPS:
                    continue
                proj.append((ptx, pty, bdx / bnorm, bdy / bnorm))
            fail_idx, cx, cy = _lp2(proj, radius, -diy, dix, True)
            if fail_idx == len(proj):
                rx, ry = cx, cy
            distance = dix * (piy - ry) - diy * (pix - rx)
    return rx, ry


def _orca_agent_line(
    rpx: float,
    rpy: float,
    rvx: float,
    rvy: float,
    vix: float,
    viy: float,
    comb_r: float,
    tau: float,
    dt_sub: float,
    resp: float,
) -> OrcaLine:
    dist_sq = rpx * rpx + rpy * rpy
    comb_r_sq = comb_r * comb_r
    if dist_sq > comb_r_sq:
        inv_tau = 1.0 / tau
        wx, wy = rvx - rpx * inv_tau, rvy - rpy * inv_tau
        w_len_sq = wx * wx + wy * wy
        dot_prod = wx * rpx + wy * rpy
        if dot_prod < 0.0 and dot_prod * dot_prod > comb_r_sq * w_len_sq:
            w_len = math.sqrt(w_len_sq)
            if w_len > _EPS:
                nx, ny = wx / w_len, wy / w_len
            else:
                inv_d = 1.0 / math.sqrt(dist_sq)
                nx, ny = -rpx * inv_d, -rpy * inv_d
            scale = comb_r * inv_tau - w_len
            ux, uy = scale * nx, scale * ny
        else:
            leg = math.sqrt(dist_sq - comb_r_sq)
            inv_dsq = 1.0 / dist_sq
            if rpx * wy - rpy * wx > 0.0:
                ldx = (rpx * leg - rpy * comb_r) * inv_dsq
                ldy = (rpx * comb_r + rpy * leg) * inv_dsq
                nx, ny = -ldy, ldx
            else:
                ldx = (rpx * leg + rpy * comb_r) * inv_dsq
                ldy = (-rpx * comb_r + rpy * leg) * inv_dsq
                nx, ny = ldy, -ldx
            proj = rvx * ldx + rvy * ldy
            ux, uy = proj * ldx - rvx, proj * ldy - rvy
    else:
        inv_h = 1.0 / dt_sub
        wx, wy = rvx - rpx * inv_h, rvy - rpy * inv_h
        w_len = math.hypot(wx, wy)
        if w_len > _EPS:
            nx, ny = wx / w_len, wy / w_len
        elif dist_sq > _EPS:
            inv_d = 1.0 / math.sqrt(dist_sq)
            nx, ny = -rpx * inv_d, -rpy * inv_d
        else:
            nx, ny = 1.0, 0.0
        scale = comb_r * inv_h - w_len
        ux, uy = scale * nx, scale * ny

    return vix + resp * ux, viy + resp * uy, ny, -nx


def _sample_free_point(
    rng: np.random.Generator,
    inner_bounds: tuple[float, float, float, float],
    obstacles: tuple[tuple[float, float, float, float], ...],
    clearance: float,
    existing: list[Vec2] | None = None,
    min_peer_dist: float = 0.0,
    max_tries: int = 500,
) -> Vec2:
    ix0, ix1, iy0, iy1 = inner_bounds
    for _ in range(max_tries):
        px = float(rng.uniform(ix0, ix1))
        py = float(rng.uniform(iy0, iy1))
        if _min_obstacle_clearance(px, py, obstacles) < clearance:
            continue
        if existing and any(math.hypot(px - ex, py - ey) < min_peer_dist for ex, ey in existing):
            continue
        return px, py

    # Deterministic grid fallback when random sampling hits dense layouts.
    step = max(0.15, min(clearance, (ix1 - ix0) / 12.0, (iy1 - iy0) / 12.0))
    xs = np.arange(ix0, ix1 + 1e-6, step)
    ys = np.arange(iy0, iy1 + 1e-6, step)
    for x in xs:
        fx = float(x)
        for y in ys:
            fy = float(y)
            if _min_obstacle_clearance(fx, fy, obstacles) < clearance:
                continue
            if existing and any(math.hypot(fx - ex, fy - ey) < min_peer_dist for ex, ey in existing):
                continue
            return fx, fy
    raise ValueError("Unable to find valid free-space position inside bounds_xy avoiding obstacles_xy")


def _build_actor_plan(
    rng: np.random.Generator,
    spawn: Vec2,
    inner_bounds: tuple[float, float, float, float],
    obstacles: tuple[tuple[float, float, float, float], ...],
    actor_radius: float,
    duration_s: float,
    emergent: bool,
) -> tuple[list[Vec2], float, float, float]:
    """Return (waypoints, base_speed, trigger_time_s, burst_speed)."""
    wp_clearance = actor_radius + 0.14
    base_speed = float(rng.uniform(0.75, 1.20))
    waypoints: list[Vec2] = [spawn]
    n_extra = int(rng.integers(2, 5))

    if emergent:
        best_target: Vec2 | None = None
        for _ in range(80):
            cand = _sample_free_point(rng, inner_bounds, obstacles, wp_clearance)
            dist = math.hypot(cand[0] - spawn[0], cand[1] - spawn[1])
            if 2.0 <= dist <= 7.0 and _segment_clear(spawn, cand, obstacles, actor_radius + 0.05):
                best_target = cand
                break
        if best_target is None:
            best_target = _sample_free_point(rng, inner_bounds, obstacles, wp_clearance)
        waypoints.append(best_target)
        for _ in range(max(1, n_extra - 1)):
            waypoints.append(_sample_free_point(rng, inner_bounds, obstacles, wp_clearance))
        trigger_time = float(rng.uniform(0.15 * duration_s, 0.70 * duration_s))
        burst_speed = float(rng.uniform(1.50, 1.85))
        return waypoints, base_speed, trigger_time, burst_speed

    prev = spawn
    for _ in range(n_extra):
        chosen: Vec2 | None = None
        for _ in range(20):
            cand = _sample_free_point(rng, inner_bounds, obstacles, wp_clearance)
            if math.hypot(cand[0] - prev[0], cand[1] - prev[1]) >= 1.5 and _segment_clear(
                prev, cand, obstacles, actor_radius + 0.04
            ):
                chosen = cand
                break
        if chosen is None:
            chosen = _sample_free_point(rng, inner_bounds, obstacles, wp_clearance)
        waypoints.append(chosen)
        prev = chosen
    return waypoints, base_speed, -1.0, base_speed


def _project_constraints(
    px: list[float],
    py: list[float],
    vx: list[float],
    vy: list[float],
    inner_bounds: tuple[float, float, float, float],
    obstacles: tuple[tuple[float, float, float, float], ...],
    actor_radius: float,
) -> None:
    """Enforce hard wall, static AABB, and pairwise separation invariants in-place."""
    ix0, ix1, iy0, iy1 = inner_bounds
    min_pair = 2.0 * actor_radius + 1e-3
    obs_clear = actor_radius + 1e-3
    n = len(px)

    for _ in range(8):
        moved = False
        for i in range(n):
            for ox0, oy0, ox1, oy1 in obstacles:
                cx, cy, dist, nx, ny = _aabb_closest(px[i], py[i], ox0, oy0, ox1, oy1)
                if dist < obs_clear:
                    px[i] = cx + nx * obs_clear
                    py[i] = cy + ny * obs_clear
                    vn = vx[i] * nx + vy[i] * ny
                    if vn < 0.0:
                        vx[i] -= vn * nx
                        vy[i] -= vn * ny
                    moved = True

        for i in range(n):
            for j in range(i + 1, n):
                dx = px[j] - px[i]
                dy = py[j] - py[i]
                dist = math.hypot(dx, dy)
                if dist < min_pair:
                    if dist > _EPS:
                        nx, ny = dx / dist, dy / dist
                    else:
                        angle = 0.73 * (i + 1) + 1.31 * (j + 1)
                        nx, ny = math.cos(angle), math.sin(angle)
                    push = 0.5 * (min_pair - dist)
                    px[i] -= nx * push
                    py[i] -= ny * push
                    px[j] += nx * push
                    py[j] += ny * push
                    rel_vn = (vx[j] - vx[i]) * nx + (vy[j] - vy[i]) * ny
                    if rel_vn < 0.0:
                        imp = 0.5 * rel_vn
                        vx[i] += imp * nx
                        vy[i] += imp * ny
                        vx[j] -= imp * nx
                        vy[j] -= imp * ny
                    moved = True

        # Re-clamp walls and obstacles so pair separation never pushes into solid geometry.
        for i in range(n):
            if px[i] < ix0:
                px[i], vx[i], moved = ix0, 0.0, True
            elif px[i] > ix1:
                px[i], vx[i], moved = ix1, 0.0, True
            if py[i] < iy0:
                py[i], vy[i], moved = iy0, 0.0, True
            elif py[i] > iy1:
                py[i], vy[i], moved = iy1, 0.0, True
            for ox0, oy0, ox1, oy1 in obstacles:
                cx, cy, dist, nx, ny = _aabb_closest(px[i], py[i], ox0, oy0, ox1, oy1)
                if dist < obs_clear:
                    px[i] = cx + nx * obs_clear
                    py[i] = cy + ny * obs_clear
                    vn = vx[i] * nx + vy[i] * ny
                    if vn < 0.0:
                        vx[i] -= vn * nx
                        vy[i] -= vn * ny
                    moved = True
        if not moved:
            break


def _preferred_velocity(
    px: float,
    py: float,
    gx: float,
    gy: float,
    speed: float,
    obstacles: tuple[tuple[float, float, float, float], ...],
    actor_radius: float,
) -> Vec2:
    tx, ty = gx - px, gy - py
    dist = math.hypot(tx, ty)
    if speed <= _EPS or dist <= _EPS:
        return 0.0, 0.0
    dx, dy = tx / dist, ty / dist
    sx, sy = dx, dy

    # Tangential obstacle-bypass steering avoids AABB head-on deadlocks.
    detect_r = actor_radius + 0.75
    for ox0, oy0, ox1, oy1 in obstacles:
        _, _, obs_dist, nx, ny = _aabb_closest(px, py, ox0, oy0, ox1, oy1)
        if obs_dist < detect_r:
            inward = -(dx * nx + dy * ny)
            if inward > 0.0:
                if tx * (-ny) + ty * nx >= tx * ny + ty * (-nx):
                    tang_x, tang_y = -ny, nx
                else:
                    tang_x, tang_y = ny, -nx
                weight = ((detect_r - obs_dist) / detect_r) * (0.6 + 0.8 * inward)
                sx += weight * (tang_x + 0.35 * nx)
                sy += weight * (tang_y + 0.35 * ny)
    snorm = math.hypot(sx, sy)
    if snorm > _EPS:
        sx /= snorm
        sy /= snorm
    mag = min(speed, dist * 4.0)
    return sx * mag, sy * mag


def _validate_inputs(
    *,
    num_actors: int,
    duration_s: float,
    dt_s: float,
    bounds_xy: tuple[float, float, float, float],
    obstacles_xy: Sequence[tuple[float, float, float, float]],
    floor_z_m: float,
    actor_radius: float,
) -> tuple[tuple[float, float, float, float], tuple[tuple[float, float, float, float], ...]]:
    if num_actors < 0:
        raise ValueError(f"num_actors must be >= 0, got {num_actors}")
    if not (math.isfinite(duration_s) and duration_s > 0.0):
        raise ValueError(f"duration_s must be finite and > 0, got {duration_s}")
    if not (math.isfinite(dt_s) and dt_s > 0.0):
        raise ValueError(f"dt_s must be finite and > 0, got {dt_s}")
    if not (math.isfinite(actor_radius) and actor_radius > 0.0):
        raise ValueError(f"actor_radius must be finite and > 0, got {actor_radius}")
    if not math.isfinite(floor_z_m):
        raise ValueError(f"floor_z_m must be finite, got {floor_z_m}")

    if len(bounds_xy) != 4 or not all(math.isfinite(float(v)) for v in bounds_xy):
        raise ValueError(f"bounds_xy must be 4 finite floats (xmin, xmax, ymin, ymax), got {bounds_xy}")
    xmin, xmax, ymin, ymax = (float(v) for v in bounds_xy)
    ix0, ix1 = xmin + actor_radius, xmax - actor_radius
    iy0, iy1 = ymin + actor_radius, ymax - actor_radius
    if ix0 >= ix1 or iy0 >= iy1:
        raise ValueError(f"bounds_xy {bounds_xy} is too small for actor_radius={actor_radius}")

    obs_rows: list[tuple[float, float, float, float]] = []
    for obs in obstacles_xy:
        if len(obs) != 4 or not all(math.isfinite(float(v)) for v in obs):
            raise ValueError(f"invalid obstacle AABB {obs}; expected (xmin, ymin, xmax, ymax)")
        ox0, oy0, ox1, oy1 = (float(v) for v in obs)
        if ox0 >= ox1 or oy0 >= oy1:
            raise ValueError(f"invalid obstacle AABB {obs}; require xmin < xmax and ymin < ymax")
        obs_rows.append((ox0, oy0, ox1, oy1))
    return (ix0, ix1, iy0, iy1), tuple(obs_rows)


def generate_crowd_schedule(
    *,
    seed: int,
    num_actors: int,
    duration_s: float = 30.0,
    dt_s: float = 0.1,
    bounds_xy: tuple[float, float, float, float],
    obstacles_xy: Sequence[tuple[float, float, float, float]] = (),
    floor_z_m: float = 0.0,
    actor_radius: float = DEFAULT_ACTOR_RADIUS,
    mocap_prefix: str = "crowd_actor",
) -> CrowdSchedule:
    """Simulate a deterministic 2D pedestrian crowd with ORCA + social forces."""
    inner_bounds, obstacles = _validate_inputs(
        num_actors=num_actors,
        duration_s=duration_s,
        dt_s=dt_s,
        bounds_xy=bounds_xy,
        obstacles_xy=obstacles_xy,
        floor_z_m=floor_z_m,
        actor_radius=actor_radius,
    )
    num_steps = max(1, int(round(duration_s / dt_s)))
    if num_actors == 0:
        return CrowdSchedule(seed=int(seed), dt_s=float(dt_s), num_steps=num_steps, actors=())

    rng = np.random.default_rng(int(seed))
    ix0, ix1, iy0, iy1 = inner_bounds
    n_emergent = max(1, num_actors // 4) if num_actors >= 2 else 0
    emergent_set = (
        set(rng.choice(num_actors, size=n_emergent, replace=False).tolist()) if n_emergent > 0 else set()
    )

    # Spawn all actors cleanly separated from obstacles and each other.
    spawns: list[Vec2] = []
    for i in range(num_actors):
        placed: Vec2 | None = None
        if i in emergent_set and obstacles:
            obs = obstacles[int(rng.integers(0, len(obstacles)))]
            corners = (
                (obs[0], obs[1], -1.0, -1.0),
                (obs[2], obs[1], 1.0, -1.0),
                (obs[0], obs[3], -1.0, 1.0),
                (obs[2], obs[3], 1.0, 1.0),
            )
            cx, cy, sx, sy = corners[int(rng.integers(0, 4))]
            pad = actor_radius + 0.22
            cand = (cx + sx * pad, cy + sy * pad)
            if (
                ix0 <= cand[0] <= ix1
                and iy0 <= cand[1] <= iy1
                and _min_obstacle_clearance(cand[0], cand[1], obstacles) >= actor_radius + 0.08
                and all(math.hypot(cand[0] - ex, cand[1] - ey) >= 2.0 * actor_radius + 0.15 for ex, ey in spawns)
            ):
                placed = cand
        if placed is None:
            try:
                placed = _sample_free_point(
                    rng,
                    inner_bounds,
                    obstacles,
                    actor_radius + 0.12,
                    spawns,
                    2.0 * actor_radius + 0.18,
                )
            except ValueError:
                placed = _sample_free_point(
                    rng,
                    inner_bounds,
                    obstacles,
                    actor_radius + 0.02,
                    spawns,
                    2.0 * actor_radius + 0.03,
                )
        spawns.append(placed)

    px = [p[0] for p in spawns]
    py = [p[1] for p in spawns]
    vx = [0.0] * num_actors
    vy = [0.0] * num_actors
    vfx = [0.0] * num_actors
    vfy = [0.0] * num_actors
    waypoints: list[list[Vec2]] = []
    wp_idx = [0] * num_actors
    base_speeds = [0.0] * num_actors
    trigger_times = [-1.0] * num_actors
    burst_speeds = [0.0] * num_actors
    burst_done = [False] * num_actors
    yaw = [0.0] * num_actors

    for i in range(num_actors):
        wps, spd, trig, bspd = _build_actor_plan(
            rng, spawns[i], inner_bounds, obstacles, actor_radius, duration_s, i in emergent_set
        )
        waypoints.append(wps)
        base_speeds[i] = spd
        trigger_times[i] = trig
        burst_speeds[i] = bspd
        wp_idx[i] = 1 % len(wps)
        gx, gy = wps[wp_idx[i]]
        dx0, dy0 = gx - px[i], gy - py[i]
        yaw[i] = math.atan2(dy0, dx0) if math.hypot(dx0, dy0) > _EPS else 0.0

    substeps = 4
    dt_sub = dt_s / substeps
    inv_dt_sub = 1.0 / dt_sub
    orca_tau = 2.0
    comb_r = 2.0 * actor_radius + 0.05
    neighbor_dist = 4.5
    neighbor_dist_sq = neighbor_dist * neighbor_dist
    reach_radius = max(0.35, 1.5 * actor_radius)
    max_yaw_rate = 3.0
    yaw_speed_thresh = 0.15
    fz = float(floor_z_m)

    recorded: list[list[tuple[float, float, float, float]]] = [[] for _ in range(num_actors)]
    for step in range(num_steps):
        for i in range(num_actors):
            recorded[i].append((px[i], py[i], fz, yaw[i]))
        if step == num_steps - 1:
            break

        for sub in range(substeps):
            t_now = step * dt_s + sub * dt_sub
            waiting = [False] * num_actors
            active_speeds = [0.0] * num_actors
            for i in range(num_actors):
                gx, gy = waypoints[i][wp_idx[i]]
                if trigger_times[i] >= 0.0 and not burst_done[i]:
                    if t_now < trigger_times[i]:
                        waiting[i] = True
                        active_speeds[i] = 0.0
                    elif math.hypot(gx - px[i], gy - py[i]) < reach_radius or t_now > trigger_times[i] + 4.5:
                        burst_done[i] = True
                        wp_idx[i] = (wp_idx[i] + 1) % len(waypoints[i])
                        active_speeds[i] = base_speeds[i]
                    else:
                        active_speeds[i] = burst_speeds[i]
                else:
                    if math.hypot(gx - px[i], gy - py[i]) < reach_radius:
                        wp_idx[i] = (wp_idx[i] + 1) % len(waypoints[i])
                    active_speeds[i] = base_speeds[i]

            vnx = [0.0] * num_actors
            vny = [0.0] * num_actors
            for i in range(num_actors):
                pix, piy = px[i], py[i]
                vix, viy = vx[i], vy[i]
                gx, gy = waypoints[i][wp_idx[i]]
                vpx, vpy = _preferred_velocity(pix, piy, gx, gy, active_speeds[i], obstacles, actor_radius)

                # Social-force repulsion biases v_pref smoothly before tight ORCA bounds engage.
                sfx, sfy = 0.0, 0.0
                for j in range(num_actors):
                    if i == j:
                        continue
                    dx, dy = pix - px[j], piy - py[j]
                    dist = math.hypot(dx, dy)
                    if _EPS < dist < neighbor_dist:
                        mag = 1.1 * math.exp((2.0 * actor_radius + 0.12 - dist) / 0.35) / dist
                        sfx += mag * dx
                        sfy += mag * dy
                for ox0, oy0, ox1, oy1 in obstacles:
                    _, _, obs_dist, nx, ny = _aabb_closest(pix, piy, ox0, oy0, ox1, oy1)
                    if obs_dist < actor_radius + 0.8:
                        mag = 1.4 * math.exp((actor_radius + 0.08 - obs_dist) / 0.25)
                        sfx += mag * nx
                        sfy += mag * ny

                v_max = max(active_speeds[i] * 1.15, 0.35 if waiting[i] else 1.25)
                if waiting[i]:
                    ox, oy = sfx * 0.15, sfy * 0.15
                else:
                    ox, oy = vpx + sfx * 0.22, vpy + sfy * 0.22
                onorm = math.hypot(ox, oy)
                if onorm > v_max:
                    scale = v_max / onorm
                    ox *= scale
                    oy *= scale

                # Fixed half-planes: arena walls + static AABB obstacles.
                lines: list[OrcaLine] = []
                for d_wall, nx, ny in (
                    (pix - ix0, 1.0, 0.0),
                    (ix1 - pix, -1.0, 0.0),
                    (piy - iy0, 0.0, 1.0),
                    (iy1 - piy, 0.0, -1.0),
                ):
                    if d_wall < 0.50:
                        min_vn = max(0.0, (0.04 - d_wall) * inv_dt_sub) if d_wall < 0.04 else -d_wall / 0.6
                        lines.append((nx * min_vn, ny * min_vn, ny, -nx))
                for ox0, oy0, ox1, oy1 in obstacles:
                    _, _, obs_dist, nx, ny = _aabb_closest(pix, piy, ox0, oy0, ox1, oy1)
                    gap = obs_dist - actor_radius
                    if gap < 0.65:
                        min_vn = max(0.0, (0.04 - gap) * inv_dt_sub) if gap < 0.04 else -gap / 0.6
                        lines.append((nx * min_vn, ny * min_vn, ny, -nx))
                num_fixed = len(lines)

                for j in range(num_actors):
                    if i == j:
                        continue
                    rpx, rpy = px[j] - pix, py[j] - piy
                    if rpx * rpx + rpy * rpy > neighbor_dist_sq:
                        continue
                    resp = 1.0 if (waiting[j] and not waiting[i]) else 0.5
                    lines.append(
                        _orca_agent_line(
                            rpx, rpy, vix - vx[j], viy - vy[j], vix, viy, comb_r, orca_tau, dt_sub, resp
                        )
                    )

                fail_idx, vox, voy = _lp2(lines, v_max, ox, oy, False)
                if fail_idx < len(lines):
                    vox, voy = _lp3(lines, num_fixed, fail_idx, v_max, vox, voy)

                a_max = 5.5 if (trigger_times[i] >= 0.0 and t_now >= trigger_times[i] and not burst_done[i]) else 3.2
                dvx, dvy = vox - vix, voy - viy
                dv_norm = math.hypot(dvx, dvy)
                max_dv = a_max * dt_sub
                if dv_norm > max_dv:
                    s = max_dv / dv_norm
                    vox, voy = vix + dvx * s, viy + dvy * s
                vnx[i], vny[i] = vox, voy

            prev_px, prev_py = px.copy(), py.copy()
            for i in range(num_actors):
                vx[i], vy[i] = vnx[i], vny[i]
                px[i] += vx[i] * dt_sub
                py[i] += vy[i] * dt_sub
            _project_constraints(px, py, vx, vy, inner_bounds, obstacles, actor_radius)

            # Smooth velocity-aligned yaw with stationary deadzone (no 180-deg flip).
            for i in range(num_actors):
                vfx[i] = 0.72 * vfx[i] + 0.28 * ((px[i] - prev_px[i]) * inv_dt_sub)
                vfy[i] = 0.72 * vfy[i] + 0.28 * ((py[i] - prev_py[i]) * inv_dt_sub)
                spd = math.hypot(vfx[i], vfy[i])
                if spd > yaw_speed_thresh:
                    target_yaw = math.atan2(vfy[i], vfx[i])
                    diff = _wrap_angle(target_yaw - yaw[i])
                    gain = min(1.0, (spd - yaw_speed_thresh) / 0.25)
                    max_step = max_yaw_rate * gain * dt_sub
                    if diff > max_step:
                        diff = max_step
                    elif diff < -max_step:
                        diff = -max_step
                    yaw[i] = _wrap_angle(yaw[i] + diff)

    actors = tuple(
        ActorTrajectory(
            actor_id=f"ped_{i:02d}",
            mocap_body=f"{mocap_prefix}_{i:02d}",
            dt_s=float(dt_s),
            poses_xyzyaw=tuple(recorded[i]),
        )
        for i in range(num_actors)
    )
    return CrowdSchedule(
        seed=int(seed),
        dt_s=float(dt_s),
        num_steps=num_steps,
        actors=actors,
    )


def save_crowd_schedule(schedule: CrowdSchedule, path: Path | str) -> Path:
    """Serialize a CrowdSchedule to UTF-8 JSON."""
    return write_json(Path(path), schedule.to_dict())


def load_crowd_schedule(path: Path | str) -> CrowdSchedule:
    """Load a CrowdSchedule from UTF-8 JSON."""
    return CrowdSchedule.from_dict(read_json(Path(path)))
