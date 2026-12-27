"""Advisory occlusion-escape viewpoint selection and memory-guided frontier ranking."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

_rust_score_nbv = load_vision_fn("score_nbv_ring", None)
_rust_score_frontiers_memory = load_vision_fn("score_frontiers_memory", None)

_CELL_FREE = 1
_CELL_OCCUPIED = 2
_HINT_STATE_CODE = {"clear": 0, "blocked": 1, "partial": 2, "stale": 3, "unknown": 4}
_FRONTIER_REASON_LABELS = (
    "refuted_clear_site",
    "relocation_near_support",
    "relocation_halo",
    "blocked_view_direction",
    "occlusion_escape_frontier",
    "uncertain_blocked_site",
    "uncertain_partial_site",
    "uncertain_stale_site",
    "uncertain_unknown_site",
    "anchor_proximity",
    "checked_absent_support",
    "room_semantic_prior",
    "low_prior_room",
    "taboo_zone",
    "stale_zone_revisit",
    "unvisited_room_curiosity",
    "cross_room_doorway_exit",
)


@dataclass(frozen=True, slots=True)
class InspectionCandidate:
    """Advisory close-range viewpoint proposed for user-authorized verification."""

    x: float
    y: float
    z: float
    yaw: float
    score: float
    gain: float
    occlusion_escape: float
    mark_vis: float
    travel_m: float
    site: str
    reason: str
    requires_authorization: bool = True


@dataclass(frozen=True, slots=True)
class MemorySiteHint:
    """Memory state and prior observation geometry attached to a stored site."""

    site: str
    label: str
    position: tuple[float, float, float]
    state: str
    age_s: float
    blocked_observer_poses: tuple[tuple[float, float], ...] = ()
    mark_normal_xy: tuple[float, float] | None = None


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def estimate_mark_normal(
    points_3d: np.ndarray,
    observer_xyz: np.ndarray,
) -> tuple[float, float, float] | None:
    """Fit an oriented surface normal from a distinguishing 3D patch toward `observer_xyz`."""
    pts = np.asarray(points_3d, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or pts.shape[0] < 3:
        return None
    pts = pts[np.isfinite(pts).all(axis=1)]
    if pts.shape[0] < 3:
        return None
    center = np.median(pts, axis=0)
    centered = pts - center
    if float(np.max(np.linalg.norm(centered, axis=1))) < 1e-4:
        return None
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    obs = np.asarray(observer_xyz, dtype=np.float64)
    if obs.shape != (3,) or not np.isfinite(obs).all():
        return None
    if float(np.dot(normal, obs - center)) < 0.0:
        normal = -normal
    nrm = float(np.linalg.norm(normal))
    if nrm <= 1e-9 or not np.isfinite(nrm):
        return None
    normal = normal / nrm
    return (float(normal[0]), float(normal[1]), float(normal[2]))


def _line_of_sight_clear(
    grid: np.ndarray,
    rows: int,
    cols: int,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
) -> bool:
    x, y = x0, y0
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy

    while True:
        if (x != x0 or y != y0) and (x != x1 or y != y1):
            if x < 0 or x >= cols or y < 0 or y >= rows:
                return False
            if int(grid[y, x]) == _CELL_OCCUPIED:
                return False
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy
    return True


def _py_score_nbv_ring(
    grid: np.ndarray,
    origin: float,
    res: float,
    target_xy: tuple[float, float],
    robot_xy: tuple[float, float],
    blocked_azimuths: Sequence[float],
    mark_normal_xy: tuple[float, float] | None,
    radii: Sequence[float],
    n_angles: int,
    dist_weight: float,
) -> list[tuple[float, float, float, float, float, float, float, float]]:
    arr = np.asarray(grid, dtype=np.uint8)
    if arr.ndim != 2 or arr.size == 0 or res <= 0.0 or n_angles <= 0 or not radii:
        return []
    rows, cols = arr.shape
    unit_normal: tuple[float, float] | None = None
    if mark_normal_xy is not None:
        nx, ny = float(mark_normal_xy[0]), float(mark_normal_xy[1])
        nrm = math.hypot(nx, ny)
        if math.isfinite(nrm) and nrm > 1e-9:
            unit_normal = (nx / nrm, ny / nrm)

    tix = max(0, min(cols - 1, int(math.floor((target_xy[0] - origin) / res))))
    tiy = max(0, min(rows - 1, int(math.floor((target_xy[1] - origin) / res))))
    dw = max(0.0, float(dist_weight)) if math.isfinite(dist_weight) else 0.0
    valid_blocked = [float(b) for b in blocked_azimuths if math.isfinite(b)]

    out: list[tuple[float, float, float, float, float, float, float, float]] = []
    for radius in radii:
        rad = float(radius)
        if not math.isfinite(rad) or rad <= 0.0:
            continue
        for k in range(n_angles):
            angle = (math.tau * float(k)) / float(n_angles)
            ca, sa = math.cos(angle), math.sin(angle)
            cx = target_xy[0] + rad * ca
            cy = target_xy[1] + rad * sa
            cix = int(math.floor((cx - origin) / res))
            ciy = int(math.floor((cy - origin) / res))
            if not (0 <= cix < cols and 0 <= ciy < rows):
                continue
            if int(arr[ciy, cix]) != _CELL_FREE:
                continue

            y0, y1 = max(0, ciy - 1), min(rows, ciy + 2)
            x0, x1 = max(0, cix - 1), min(cols, cix + 2)
            if int(np.count_nonzero(arr[y0:y1, x0:x1] == _CELL_OCCUPIED)) > 0:
                continue

            if not _line_of_sight_clear(arr, rows, cols, cix, ciy, tix, tiy):
                continue

            if valid_blocked:
                occ_esc = min(0.5 * (1.0 - math.cos(angle - b)) for b in valid_blocked)
            else:
                occ_esc = 1.0

            mark_vis = max(0.0, unit_normal[0] * ca + unit_normal[1] * sa) if unit_normal else 1.0
            gain = (0.55 * occ_esc + 0.45 * mark_vis) if unit_normal else occ_esc
            travel_m = math.hypot(cx - robot_xy[0], cy - robot_xy[1])
            score = gain / (1.0 + dw * travel_m)
            yaw = math.atan2(target_xy[1] - cy, target_xy[0] - cx)
            out.append((cx, cy, yaw, score, gain, occ_esc, mark_vis, travel_m))

    out.sort(key=lambda r: (-r[3], -r[4], r[7]))
    return out


def propose_inspection_views(
    grid: np.ndarray,
    origin: float,
    res: float,
    site_hint: MemorySiteHint,
    robot_xy: tuple[float, float],
    robot_z: float = 0.0,
    radii: Sequence[float] = (1.0, 1.5, 2.0),
    n_angles: int = 16,
    dist_weight: float = 0.25,
    max_views: int = 4,
) -> list[InspectionCandidate]:
    """Propose collision-free, occlusion-escaping viewpoints around an ambiguous site."""
    arr = np.asarray(grid, dtype=np.uint8)
    tx, ty, _ = site_hint.position
    blocked_az = [
        math.atan2(float(oy) - ty, float(ox) - tx)
        for ox, oy in site_hint.blocked_observer_poses
    ]
    normal_xy = (
        (float(site_hint.mark_normal_xy[0]), float(site_hint.mark_normal_xy[1]))
        if site_hint.mark_normal_xy is not None
        else None
    )
    if not is_vision_core_disabled() and _rust_score_nbv is not None:
        raw = _rust_score_nbv(
            arr,
            float(origin),
            float(res),
            [float(tx), float(ty)],
            [float(robot_xy[0]), float(robot_xy[1])],
            blocked_az,
            list(normal_xy) if normal_xy is not None else None,
            [float(r) for r in radii],
            int(n_angles),
            float(dist_weight),
        )
    else:
        raw = _py_score_nbv_ring(
            arr,
            float(origin),
            float(res),
            (float(tx), float(ty)),
            (float(robot_xy[0]), float(robot_xy[1])),
            blocked_az,
            normal_xy,
            radii,
            n_angles,
            dist_weight,
        )

    min_sep = math.radians(30.0)
    selected: list[InspectionCandidate] = []
    kept_az: list[float] = []
    for cx, cy, yaw, score, gain, occ_esc, mark_vis, travel_m in raw:
        az = math.atan2(cy - ty, cx - tx)
        if any(abs(_wrap_angle(az - prev)) < min_sep for prev in kept_az):
            continue
        if normal_xy is not None and mark_vis >= 0.70 and blocked_az:
            reason = "opposite_occlusion_mark_aligned"
        elif blocked_az and occ_esc >= 0.70:
            reason = "occlusion_escape"
        elif normal_xy is not None and mark_vis >= 0.70:
            reason = "mark_aligned"
        else:
            reason = "clear_line_of_sight"
        kept_az.append(az)
        selected.append(
            InspectionCandidate(
                x=round(float(cx), 4),
                y=round(float(cy), 4),
                z=round(float(robot_z), 4),
                yaw=round(float(yaw), 4),
                score=round(float(score), 5),
                gain=round(float(gain), 5),
                occlusion_escape=round(float(occ_esc), 5),
                mark_vis=round(float(mark_vis), 5),
                travel_m=round(float(travel_m), 4),
                site=site_hint.site,
                reason=reason,
                requires_authorization=True,
            )
        )
        if len(selected) >= max(1, int(max_views)):
            break
    return selected


def _segment_point_dist(
    ax: float, ay: float, bx: float, by: float, px: float, py: float,
) -> float:
    vx, vy = bx - ax, by - ay
    denom = vx * vx + vy * vy
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / denom))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def propose_nbv_verification_pose(
    target_xyz: Sequence[float],
    failed_observer_xy: Sequence[float],
    *,
    standoff_m: float = 1.45,
    obstacles_xy: Sequence[Sequence[float]] = (),
    angle_offsets_deg: Sequence[float] = (45.0, -45.0, 90.0, -90.0, 135.0),
) -> InspectionCandidate | None:
    """Propose an unobstructed offset inspection pose after occluded/glass close-up verification fails."""
    if len(target_xyz) < 2 or len(failed_observer_xy) < 2:
        return None
    tx, ty = float(target_xyz[0]), float(target_xyz[1])
    tz = float(target_xyz[2]) if len(target_xyz) >= 3 else 0.0
    ox, oy = float(failed_observer_xy[0]), float(failed_observer_xy[1])
    if not all(math.isfinite(v) for v in (tx, ty, tz, ox, oy)):
        return None

    rad = max(0.55, float(standoff_m))
    res = 0.20
    half_extent = max(3.6, rad + 1.8)
    n_cells = int(math.ceil((2.0 * half_extent) / res))
    origin = -0.5 * n_cells * res
    # Build target-centered occupancy so scalar grid origin works at arbitrary world coordinates.
    grid = np.full((n_cells, n_cells), _CELL_FREE, dtype=np.uint8)

    local_obs: list[tuple[float, float]] = []
    infl_cells = max(1, int(round(0.40 / res)))
    tix = int(math.floor((0.0 - origin) / res))
    tiy = int(math.floor((0.0 - origin) / res))
    for obs in obstacles_xy:
        if len(obs) < 2:
            continue
        lx, ly = float(obs[0]) - tx, float(obs[1]) - ty
        if not (math.isfinite(lx) and math.isfinite(ly)):
            continue
        local_obs.append((lx, ly))
        cix = int(math.floor((lx - origin) / res))
        ciy = int(math.floor((ly - origin) / res))
        for dy in range(-infl_cells, infl_cells + 1):
            for dx in range(-infl_cells, infl_cells + 1):
                gx, gy = cix + dx, ciy + dy
                if 0 <= gx < n_cells and 0 <= gy < n_cells and math.hypot(dx * res, dy * res) <= 0.42:
                    if math.hypot((gx + 0.5) * res + origin, (gy + 0.5) * res + origin) > 0.30:
                        grid[gy, gx] = _CELL_OCCUPIED
    if 0 <= tix < n_cells and 0 <= tiy < n_cells:
        grid[tiy, tix] = _CELL_FREE

    local_failed = (ox - tx, oy - ty)
    base_az = math.atan2(local_failed[1], local_failed[0]) if math.hypot(*local_failed) > 1e-4 else 0.0
    hint = MemorySiteHint(
        site="nbv_verify",
        label="",
        position=(0.0, 0.0, tz),
        state="blocked",
        age_s=0.0,
        blocked_observer_poses=(local_failed,),
    )
    local_cands = propose_inspection_views(
        grid,
        origin,
        res,
        hint,
        local_failed,
        robot_z=tz,
        radii=(rad,),
        n_angles=24,
        dist_weight=0.15,
        max_views=12,
    )
    if not local_cands:
        return None

    min_escape_rad = math.radians(20.0)
    clear_cands: list[tuple[InspectionCandidate, float]] = []
    for cand in local_cands:
        az = math.atan2(cand.y, cand.x)
        if abs(_wrap_angle(az - base_az)) < min_escape_rad:
            continue
        if any(
            math.hypot(cand.x - lx, cand.y - ly) < 0.42
            or (math.hypot(lx, ly) > 0.30 and _segment_point_dist(cand.x, cand.y, 0.0, 0.0, lx, ly) < 0.32)
            for lx, ly in local_obs
        ):
            continue
        clear_cands.append((cand, az))
    if not clear_cands:
        return None

    chosen: InspectionCandidate | None = None
    tol = math.radians(26.0)
    for deg in angle_offsets_deg:
        desired_az = _wrap_angle(base_az + math.radians(float(deg)))
        matching = [
            (abs(_wrap_angle(az - desired_az)), cand)
            for cand, az in clear_cands
            if abs(_wrap_angle(az - desired_az)) <= tol
        ]
        if matching:
            matching.sort(key=lambda pair: (pair[0], -pair[1].score))
            chosen = matching[0][1]
            break
    if chosen is None:
        chosen = max(clear_cands, key=lambda pair: pair[0].score)[0]

    wx = round(tx + chosen.x, 4)
    wy = round(ty + chosen.y, 4)
    yaw = round(math.atan2(ty - wy, tx - wx), 4)
    return InspectionCandidate(
        x=wx,
        y=wy,
        z=round(tz, 4),
        yaw=yaw,
        score=chosen.score,
        gain=chosen.gain,
        occlusion_escape=chosen.occlusion_escape,
        mark_vis=chosen.mark_vis,
        travel_m=round(math.hypot(wx - ox, wy - oy), 4),
        site=chosen.site,
        reason="occlusion_escape",
        requires_authorization=False,
    )


def _label_matches(hint_label: str, target_label: str) -> bool:
    q = target_label.strip().lower()
    if not q:
        return True
    hl = hint_label.strip().lower()
    if not hl:
        return False
    return hl == q or q in hl or hl in q


def _norm_taboo(val: Any) -> float:
    try:
        v = float(val)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(v) or abs(v) <= 1e-6:
        return 0.0
    # MetacognitiveMonitor.penalty_at returns [-0.60, 0.0]; positive magnitudes also suppress.
    return -min(0.60, abs(v))


def _norm_freshness(val: Any) -> float:
    try:
        v = float(val)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(v) or v <= 1e-6:
        return 0.0
    # Scale DejaVenu staleness (1 - freshness_at in [0, 1]) to [0.0, 0.25] so taboo dominates.
    return 0.25 * min(1.0, v)


_HARD_SUPPRESS_REASONS = frozenset(
    {"refuted_clear_site", "blocked_view_direction", "checked_absent_support"}
)


def _apply_frontier_modifiers(
    ranked: list[dict[str, Any]],
    taboo_penalties: Sequence[float] | None = None,
    freshness_bonuses: Sequence[float] | None = None,
    *,
    doorway_exit_bonuses: Sequence[float] | None = None,
    unvisited_bonuses: Sequence[float] | None = None,
) -> None:
    n_taboo = len(taboo_penalties) if taboo_penalties is not None else 0
    n_fresh = len(freshness_bonuses) if freshness_bonuses is not None else 0
    n_door = len(doorway_exit_bonuses) if doorway_exit_bonuses is not None else 0
    n_unvis = len(unvisited_bonuses) if unvisited_bonuses is not None else 0
    for idx, item in enumerate(ranked):
        taboo_adj = _norm_taboo(taboo_penalties[idx]) if idx < n_taboo else 0.0
        raw_fresh = _norm_freshness(freshness_bonuses[idx]) if idx < n_fresh else 0.0
        fresh_adj = raw_fresh if raw_fresh >= 0.005 else 0.0
        door_adj = 0.0
        if idx < n_door:
            d_val = float(doorway_exit_bonuses[idx])
            if math.isfinite(d_val) and d_val > 1e-6:
                door_adj = min(0.35, d_val)
        unvis_adj = 0.0
        if idx < n_unvis:
            u_val = float(unvisited_bonuses[idx])
            if math.isfinite(u_val) and u_val > 1e-6:
                unvis_adj = min(0.30, u_val)
        reasons = [r for r in str(item.get("memory_reason", "")).split(",") if r]
        hard_suppressed = any(r in _HARD_SUPPRESS_REASONS for r in reasons)
        if taboo_adj == 0.0 and fresh_adj == 0.0 and door_adj == 0.0 and unvis_adj == 0.0 and not hard_suppressed:
            continue

        prev_score = float(item.get("score", 0.0))
        prev_delta = float(item.get("memory_delta", 0.0))
        base_score = prev_score - prev_delta

        if taboo_adj < -1e-6 or hard_suppressed:
            # Keep hard blockages and active taboo strictly dominant over stale/prior/curiosity bonuses.
            fresh_adj = 0.0
            door_adj = 0.0
            unvis_adj = 0.0
            capped_prev = min(prev_delta, -0.10) if hard_suppressed else min(prev_delta, 0.0)
            new_delta = capped_prev + taboo_adj
        else:
            new_delta = prev_delta + fresh_adj + door_adj + unvis_adj

        if new_delta == prev_delta and taboo_adj >= -1e-6 and fresh_adj <= 1e-6 and door_adj <= 1e-6 and unvis_adj <= 1e-6:
            continue

        item["score"] = round(base_score + new_delta, 5)
        item["memory_delta"] = round(new_delta, 5)
        if taboo_adj < -1e-6:
            reasons.append("taboo_zone")
        if fresh_adj > 1e-6:
            reasons.append("stale_zone_revisit")
        if door_adj > 1e-6:
            reasons.append("cross_room_doorway_exit")
        if unvis_adj > 1e-6:
            reasons.append("unvisited_room_curiosity")
        if reasons:
            item["memory_reason"] = ",".join(dict.fromkeys(reasons))


def score_frontiers_with_memory(
    frontiers: Sequence[dict[str, Any]],
    hints: Sequence[MemorySiteHint],
    target_label: str,
    *,
    clear_suppress_r: float = 1.0,
    relocation_r: float = 3.5,
    relocation_bonus: float = 0.35,
    stale_bonus: float = 0.25,
    support_positions: Sequence[tuple[float, float]] = (),
    anchor_positions: Sequence[tuple[float, float]] = (),
    absent_support_positions: Sequence[tuple[float, float]] = (),
    room_priors: Sequence[float] = (),
    anchor_r: float = 3.0,
    anchor_bonus: float = 0.32,
    absent_suppress_r: float = 1.35,
    absent_penalty: float = 0.25,
    taboo_penalties: Sequence[float] = (),
    freshness_bonuses: Sequence[float] = (),
    doorway_exit_bonuses: Sequence[float] = (),
    unvisited_bonuses: Sequence[float] = (),
) -> list[dict[str, Any]]:
    """Re-rank frontier candidates using site refutation, relocation halos, anchors, ECROM priors, taboo, freshness, and cross-room curiosity."""
    if not frontiers:
        return []
    has_taboo = taboo_penalties is not None and len(taboo_penalties) > 0
    has_fresh = freshness_bonuses is not None and len(freshness_bonuses) > 0
    has_door = doorway_exit_bonuses is not None and len(doorway_exit_bonuses) > 0
    has_unvis = unvisited_bonuses is not None and len(unvisited_bonuses) > 0
    matching_hints = [h for h in hints if _label_matches(h.label, target_label)]
    anchor_xy = [(float(ax), float(ay)) for ax, ay in anchor_positions]
    absent_xy = [(float(ex), float(ey)) for ex, ey in absent_support_positions]
    r_priors = [max(-0.25, min(0.35, float(p))) if math.isfinite(float(p)) else 0.0 for p in room_priors]
    if not is_vision_core_disabled() and _rust_score_frontiers_memory is not None:
        f_arr = np.array(
            [[float(f.get("x", 0.0)), float(f.get("y", 0.0)), float(f.get("score", 0.0))] for f in frontiers],
            dtype=np.float64,
        )
        if matching_hints:
            h_arr = np.array(
                [[float(h.position[0]), float(h.position[1])] for h in matching_hints],
                dtype=np.float64,
            )
            h_states: list[int] = []
            blocked_az_flat: list[float] = []
            blocked_offsets: list[int] = [0]
            for h in matching_hints:
                st = h.state.strip().lower()
                h_states.append(_HINT_STATE_CODE.get(st, 5))
                if st in {"blocked", "partial"} and h.blocked_observer_poses:
                    for ox, oy in h.blocked_observer_poses:
                        dx, dy = float(ox) - float(h.position[0]), float(oy) - float(h.position[1])
                        if math.hypot(dx, dy) > 1e-4:
                            blocked_az_flat.append(math.atan2(dy, dx))
                blocked_offsets.append(len(blocked_az_flat))
        else:
            h_arr = np.empty((0, 2), dtype=np.float64)
            h_states = []
            blocked_az_flat = []
            blocked_offsets = [0]
        s_arr = (
            np.array([[float(sx), float(sy)] for sx, sy in support_positions], dtype=np.float64)
            if support_positions
            else np.empty((0, 2), dtype=np.float64)
        )
        a_arr = np.array(anchor_xy, dtype=np.float64) if anchor_xy else None
        e_arr = np.array(absent_xy, dtype=np.float64) if absent_xy else None
        scored = _rust_score_frontiers_memory(
            f_arr,
            h_arr,
            h_states,
            blocked_az_flat,
            blocked_offsets,
            s_arr,
            float(clear_suppress_r),
            float(relocation_r),
            float(relocation_bonus),
            float(stale_bonus),
            a_arr,
            e_arr,
            r_priors or None,
            float(anchor_r),
            float(anchor_bonus),
            float(absent_suppress_r),
            float(absent_penalty),
        )
        ranked: list[dict[str, Any]] = []
        for frontier, (score_val, delta_val, codes) in zip(frontiers, scored):
            item = dict(frontier)
            item["score"] = score_val
            item["memory_delta"] = delta_val
            if codes:
                item["memory_reason"] = ",".join(_FRONTIER_REASON_LABELS[c] for c in codes)
            ranked.append(item)
        _apply_frontier_modifiers(
            ranked,
            taboo_penalties if has_taboo else None,
            freshness_bonuses if has_fresh else None,
            doorway_exit_bonuses=doorway_exit_bonuses if has_door else None,
            unvisited_bonuses=unvisited_bonuses if has_unvis else None,
        )
        ranked.sort(key=lambda row: float(row.get("score", 0.0)), reverse=True)
        return ranked

    ranked = []
    has_anchors = bool(anchor_xy) and anchor_r > 1e-6 and anchor_bonus > 0.0
    has_absent = bool(absent_xy) and absent_suppress_r > 1e-6 and absent_penalty > 0.0
    ar_den = max(1e-6, float(anchor_r))

    for idx_f, frontier in enumerate(frontiers):
        item = dict(frontier)
        base = float(item.get("score", 0.0))
        fx = float(item.get("x", 0.0))
        fy = float(item.get("y", 0.0))

        suppress_pen = 0.0
        reloc_boost = 0.0
        stale_boost = 0.0
        anchor_boost = 0.0
        reasons: list[str] = []

        near_support = any(math.hypot(fx - sx, fy - sy) <= 1.5 for sx, sy in support_positions)

        for hint in matching_hints:
            dist = math.hypot(fx - hint.position[0], fy - hint.position[1])
            state = hint.state.strip().lower()
            if state == "clear":
                if dist <= clear_suppress_r:
                    suppress_pen = max(suppress_pen, 0.45)
                    reasons.append("refuted_clear_site")
                elif dist <= relocation_r:
                    span = max(1e-6, relocation_r - clear_suppress_r)
                    decay = max(0.0, 1.0 - (dist - clear_suppress_r) / span)
                    if support_positions:
                        if near_support:
                            cand_boost = relocation_bonus * (0.45 + 0.55 * decay) * 1.35
                            reasons.append("relocation_near_support")
                        else:
                            cand_boost = relocation_bonus * decay * 0.45
                            reasons.append("relocation_halo")
                    else:
                        cand_boost = relocation_bonus * decay
                        reasons.append("relocation_halo")
                    reloc_boost = max(reloc_boost, cand_boost)
            elif state in {"blocked", "stale", "partial", "unknown"}:
                max_u = relocation_r + 1.5
                if dist <= max_u:
                    decay = max(0.25, 1.0 - dist / max(1e-6, max_u))
                    blocked_az = (
                        [
                            math.atan2(float(oy) - hint.position[1], float(ox) - hint.position[0])
                            for ox, oy in hint.blocked_observer_poses
                            if math.hypot(float(ox) - hint.position[0], float(oy) - hint.position[1]) > 1e-4
                        ]
                        if state in {"blocked", "partial"} and hint.blocked_observer_poses
                        else []
                    )
                    if blocked_az and dist > 1e-4:
                        f_az = math.atan2(fy - hint.position[1], fx - hint.position[0])
                        occ_esc = min(0.5 * (1.0 - math.cos(f_az - b_az)) for b_az in blocked_az)
                        if occ_esc < 0.15:
                            suppress_pen = max(suppress_pen, 0.25)
                            reasons.append("blocked_view_direction")
                        elif occ_esc >= 0.45:
                            stale_boost = max(stale_boost, stale_bonus * decay * (0.65 + 0.70 * occ_esc))
                            reasons.append("occlusion_escape_frontier")
                        else:
                            stale_boost = max(stale_boost, stale_bonus * decay * 0.50)
                            reasons.append(f"uncertain_{state}_site")
                    else:
                        stale_boost = max(stale_boost, stale_bonus * decay)
                        reasons.append(f"uncertain_{state}_site")

        if has_anchors:
            for ax, ay in anchor_xy:
                dist = math.hypot(fx - ax, fy - ay)
                if dist <= anchor_r:
                    decay = max(0.0, 1.0 - dist / ar_den)
                    anchor_boost = max(anchor_boost, float(anchor_bonus) * (0.40 + 0.60 * decay))
                    reasons.append("anchor_proximity")
        if has_absent:
            for ex, ey in absent_xy:
                if math.hypot(fx - ex, fy - ey) <= absent_suppress_r:
                    suppress_pen = max(suppress_pen, float(absent_penalty))
                    reasons.append("checked_absent_support")
        room_prior = r_priors[idx_f] if idx_f < len(r_priors) else 0.0
        if room_prior > 1e-6:
            reasons.append("room_semantic_prior")
        elif room_prior < -1e-6:
            reasons.append("low_prior_room")

        # Keep refuted-site penalty dominant if a frontier sits directly on an invalidated clear site.
        base_delta = (-suppress_pen + stale_boost + anchor_boost) if suppress_pen > 0.0 else (reloc_boost + stale_boost + anchor_boost)
        delta = base_delta + room_prior
        item["score"] = round(base + delta, 5)
        item["memory_delta"] = round(delta, 5)
        if reasons:
            item["memory_reason"] = ",".join(dict.fromkeys(reasons))
        ranked.append(item)

    _apply_frontier_modifiers(
        ranked,
        taboo_penalties if has_taboo else None,
        freshness_bonuses if has_fresh else None,
        doorway_exit_bonuses=doorway_exit_bonuses if has_door else None,
        unvisited_bonuses=unvisited_bonuses if has_unvis else None,
    )
    ranked.sort(key=lambda row: float(row.get("score", 0.0)), reverse=True)
    return ranked
