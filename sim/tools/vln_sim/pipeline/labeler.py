"""Z-buffered apos/opos auto-labeler, SE(2) horizon extractor, and bilingual instructions."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np
from sim.tools.vln_sim.contracts import (
    DEFAULT_HORIZON,
    CameraModelSpec,
    PointingLabel,
    SemanticObject,
)
from sim.tools.vln_sim.renderer.camera_proj import (
    pixel_to_norm1000,
    pose_to_camera_axes,
    world_to_pixel,
)

_STOP_DIST_M = 0.15
_STOP_YAW_RAD = 0.10
_DEFAULT_OCCLUSION_TOL_M = 0.35


def _wrap_angle(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped + 2.0 * math.pi if wrapped <= -math.pi else wrapped


def _as_poses(poses_xyzyaw: np.ndarray | Sequence[Sequence[float]]) -> np.ndarray:
    arr = np.asarray(poses_xyzyaw, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 4 or len(arr) == 0:
        raise ValueError(f"poses_xyzyaw must have shape (T, 4) with T >= 1, got {arr.shape}")
    if not np.isfinite(arr).all():
        raise ValueError("poses_xyzyaw must contain only finite values")
    return arr


def extract_se2_horizon(
    poses_xyzyaw: np.ndarray,
    idx: int,
    horizon: int = DEFAULT_HORIZON,
) -> tuple[tuple[tuple[float, float, float], ...], tuple[float, ...], bool]:
    """Compute H cumulative robot-local SE(2) waypoints, Z deltas, and stop flag."""
    poses = _as_poses(poses_xyzyaw)
    t_count = len(poses)
    if not (0 <= idx < t_count):
        raise ValueError(f"idx {idx} out of bounds for trajectory length {t_count}")
    if horizon <= 0:
        raise ValueError(f"horizon must be positive, got {horizon}")

    yaw_u = np.unwrap(poses[:, 3])
    x0, y0, z0 = float(poses[idx, 0]), float(poses[idx, 1]), float(poses[idx, 2])
    yaw0 = float(poses[idx, 3])
    c, s = math.cos(yaw0), math.sin(yaw0)

    waypoints: list[tuple[float, float, float]] = []
    z_deltas: list[float] = []
    for k in range(1, horizon + 1):
        j = min(idx + k, t_count - 1)
        dx_w = float(poses[j, 0]) - x0
        dy_w = float(poses[j, 1]) - y0
        fwd = c * dx_w + s * dy_w
        lat = -s * dx_w + c * dy_w
        dyaw = float(yaw_u[j] - yaw_u[idx])
        waypoints.append((fwd, lat, dyaw))
        z_deltas.append(float(poses[j, 2]) - z0)

    if idx >= t_count - 1:
        is_stop = True
    else:
        tail = poses[idx:, :2]
        rem_dist = float(np.linalg.norm(np.diff(tail, axis=0), axis=1).sum())
        rem_yaw = float(np.max(np.abs(yaw_u[idx:] - yaw_u[idx])))
        is_stop = rem_dist < _STOP_DIST_M and rem_yaw < _STOP_YAW_RAD

    return tuple(waypoints), tuple(z_deltas), is_stop


def pick_lookahead_xyz(
    poses_xyzyaw: np.ndarray,
    idx: int,
    lookahead_m: float = 1.35,
    z_offset_m: float = 0.0,
) -> tuple[float, float, float]:
    """Interpolate a world 3D point ~lookahead_m ahead along the expert trajectory."""
    poses = _as_poses(poses_xyzyaw)
    t_count = len(poses)
    if not (0 <= idx < t_count):
        raise ValueError(f"idx {idx} out of bounds for trajectory length {t_count}")
    if idx >= t_count - 1 or lookahead_m <= 0.0:
        p = poses[min(idx, t_count - 1)]
        return (float(p[0]), float(p[1]), float(p[2]) + float(z_offset_m))

    accum = 0.0
    for j in range(idx, t_count - 1):
        p0 = poses[j, :3]
        p1 = poses[j + 1, :3]
        seg = float(np.linalg.norm(p1 - p0))
        if accum + seg >= lookahead_m and seg > 1e-9:
            frac = (lookahead_m - accum) / seg
            pt = p0 + frac * (p1 - p0)
            return (float(pt[0]), float(pt[1]), float(pt[2]) + float(z_offset_m))
        accum += seg

    last = poses[-1]
    return (float(last[0]), float(last[1]), float(last[2]) + float(z_offset_m))


def _is_depth_unoccluded(
    depth_m_img: np.ndarray,
    u: float,
    v: float,
    expected_depth: float,
    camera: CameraModelSpec,
    tol_m: float,
) -> bool:
    if depth_m_img.ndim != 2 or depth_m_img.size == 0:
        raise ValueError(f"depth_m_img must be 2D non-empty, got shape {depth_m_img.shape}")
    h, w = int(depth_m_img.shape[0]), int(depth_m_img.shape[1])
    u_img = u * (float(w) / float(camera.width)) if w != camera.width else u
    v_img = v * (float(h) / float(camera.height)) if h != camera.height else v

    px = min(w - 1, max(0, int(u_img)))
    py = min(h - 1, max(0, int(v_img)))
    patch = depth_m_img[max(0, py - 1) : min(h, py + 2), max(0, px - 1) : min(w, px + 2)]
    valid = np.isfinite(patch) & (patch > 0.0)
    if not np.any(valid):
        return False
    # Unoccluded when at least one ray in the 3x3 patch reaches the target depth tolerance.
    return float(np.max(patch[valid])) >= (expected_depth - tol_m)


def compute_pointing_label(
    cam_pose_6dof: Sequence[float],
    lookahead_xyz: Sequence[float],
    target_xyz: Sequence[float] | None,
    depth_m_img: np.ndarray | None,
    camera: CameraModelSpec,
    *,
    is_stop: bool,
    is_wait: bool = False,
    yaw_cmd_radps: float = 0.0,
    occlusion_tol_m: float = _DEFAULT_OCCLUSION_TOL_M,
) -> PointingLabel:
    """Compute dual-channel apos/opos pointing labels with Z-buffered occlusion check."""
    apos_xy: tuple[int, int] | None = None
    apos_state: str | None = None

    if is_stop:
        apos_state = "pstop"
    elif is_wait:
        apos_state = "pwait"
    else:
        la_proj = world_to_pixel(lookahead_xyz, cam_pose_6dof, camera)
        if la_proj is not None:
            apos_xy = pixel_to_norm1000(la_proj[0], la_proj[1], camera.width, camera.height)
        else:
            cam_pos, _fwd, cam_left, _up = pose_to_camera_axes(cam_pose_6dof)
            delta = np.asarray(lookahead_xyz[:3], dtype=np.float64) - cam_pos
            y_left = float(np.dot(delta, cam_left))
            if abs(y_left) > 1e-4:
                apos_state = "rotl" if y_left > 0.0 else "rotr"
            else:
                apos_state = "rotl" if float(yaw_cmd_radps) >= 0.0 else "rotr"

    opos_xy: tuple[int, int] | None = None
    opos_visible = False
    if target_xyz is not None:
        t_proj = world_to_pixel(target_xyz, cam_pose_6dof, camera)
        if t_proj is not None:
            u, v, expected_depth = t_proj
            unoccluded = (
                True
                if depth_m_img is None
                else _is_depth_unoccluded(
                    depth_m_img, u, v, expected_depth, camera, float(occlusion_tol_m)
                )
            )
            if unoccluded:
                opos_visible = True
                opos_xy = pixel_to_norm1000(u, v, camera.width, camera.height)

    return PointingLabel(
        apos_xy=apos_xy,
        apos_state=apos_state,
        opos_xy=opos_xy,
        opos_visible=opos_visible,
    )


def _rdp_indices(pts_xy: np.ndarray, eps: float) -> list[int]:
    n = len(pts_xy)
    if n <= 2:
        return list(range(n))
    keep = [False] * n
    keep[0] = True
    keep[-1] = True
    stack: list[tuple[int, int]] = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        seg = pts_xy[b] - pts_xy[a]
        seg_len = float(np.hypot(seg[0], seg[1]))
        sub = pts_xy[a + 1 : b] - pts_xy[a]
        if seg_len < 1e-9:
            dists = np.hypot(sub[:, 0], sub[:, 1])
        else:
            dists = np.abs(sub[:, 0] * seg[1] - sub[:, 1] * seg[0]) / seg_len
        rel_idx = int(np.argmax(dists))
        if float(dists[rel_idx]) > eps:
            split = a + 1 + rel_idx
            keep[split] = True
            stack.append((a, split))
            stack.append((split, b))
    return [i for i, flag in enumerate(keep) if flag]


def _extract_route_legs(poses: np.ndarray) -> tuple[float, list[tuple[str, float]]]:
    pts = poses[:, :2]
    total_dist = float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()) if len(pts) > 1 else 0.0
    if len(pts) < 2 or total_dist < 0.25:
        return total_dist, [("straight", max(total_dist, 0.5))]

    idxs = _rdp_indices(pts, eps=0.65)
    simp = pts[idxs]
    raw_vecs = np.diff(simp, axis=0)
    raw_lens = np.hypot(raw_vecs[:, 0], raw_vecs[:, 1])

    # Drop tiny degenerate segments before classifying turn directions.
    segs: list[tuple[np.ndarray, float]] = [
        (vec, float(length)) for vec, length in zip(raw_vecs, raw_lens) if float(length) >= 0.40
    ]
    if not segs:
        return total_dist, [("straight", max(total_dist, 1.0))]

    legs: list[tuple[str, float]] = [("straight", segs[0][1])]
    prev_vec = segs[0][0]
    for vec, length in segs[1:]:
        dot = float(prev_vec[0] * vec[0] + prev_vec[1] * vec[1])
        cross = float(prev_vec[0] * vec[1] - prev_vec[1] * vec[0])
        turn = math.atan2(cross, dot)
        if abs(turn) < 0.52:  # < ~30 deg -> merge into previous straight leg
            action, prev_len = legs[-1]
            legs[-1] = (action, prev_len + length)
        elif abs(turn) >= 2.35:
            legs.append(("uturn", length))
        elif turn > 0.0:
            legs.append(("left", length))
        else:
            legs.append(("right", length))
        prev_vec = vec

    # Keep instructions readable by folding excess minor legs into the final leg.
    while len(legs) > 4:
        action, last_len = legs.pop()
        prev_action, prev_len = legs[-1]
        legs[-1] = (prev_action if prev_len >= last_len else action, prev_len + last_len)
    return total_dist, legs


def _humanize_class(semantic_class: str) -> str:
    return semantic_class.replace("_", " ").strip() or "target object"


def synthesize_instruction(
    target: SemanticObject,
    poses_xyzyaw: np.ndarray,
    *,
    detour_applied: bool,
    seed: int,
) -> tuple[str, str]:
    """Generate natural, route-faithful bilingual (EN, ZH) navigation instructions."""
    poses = _as_poses(poses_xyzyaw)
    rng = np.random.default_rng(int(seed))
    total_dist, legs = _extract_route_legs(poses)

    obj_en = _humanize_class(target.semantic_class)
    obj_zh = target.label_zh.strip() or obj_en
    total_m = max(1, int(round(total_dist)))

    detour_en_opts = (
        "The main passage is blocked, so take a detour around the barrier.",
        "Bypass the obstruction blocking the corridor ahead.",
        "Since the direct path is blocked, detour around the obstacle.",
    )
    detour_zh_opts = (
        "前方通道受阻，请绕过路障后继续前进。",
        "注意避开前方施工障碍物绕道通行。",
        "由于主路径被封堵，请绕行障碍物。",
    )

    turn_en_map = {"left": "turn left", "right": "turn right", "uturn": "turn around"}
    turn_zh_map = {"left": "左转", "right": "右转", "uturn": "掉头"}

    if len(legs) == 1:
        en_templates = (
            f"Head straight for about {total_m} meters to reach the {obj_en}.",
            f"Walk forward roughly {total_m} m and stop in front of the {obj_en}.",
            f"Go directly ahead for approximately {total_m} meters toward the {obj_en}.",
        )
        zh_templates = (
            f"直行约{total_m}米，前往{obj_zh}。",
            f"向前直走大约{total_m}米，在{obj_zh}前停止。",
            f"沿当前方向直行约{total_m}米，到达{obj_zh}附近。",
        )
        en_body = str(en_templates[int(rng.integers(0, len(en_templates)))])
        zh_body = str(zh_templates[int(rng.integers(0, len(zh_templates)))])
    else:
        first_m = max(1, int(round(legs[0][1])))
        en_openings = (
            f"Go straight for about {first_m} m",
            f"Head forward roughly {first_m} meters",
            f"Move ahead for {first_m} m",
        )
        zh_openings = (
            f"先直行约{first_m}米",
            f"向前走大约{first_m}米",
            f"沿当前方向前行约{first_m}米",
        )
        en_parts = [str(en_openings[int(rng.integers(0, len(en_openings)))])]
        zh_parts = [str(zh_openings[int(rng.integers(0, len(zh_openings)))])]

        for idx, (action, dist_m) in enumerate(legs[1:]):
            d_m = max(1, int(round(dist_m)))
            t_en = turn_en_map.get(action, "continue straight")
            t_zh = turn_zh_map.get(action, "直行")
            if idx == len(legs) - 2:
                en_parts.append(f", then {t_en} and continue {d_m} m")
                zh_parts.append(f"，再{t_zh}前行约{d_m}米")
            else:
                en_parts.append(f", {t_en} for about {d_m} m")
                zh_parts.append(f"，{t_zh}走约{d_m}米")

        en_closings = (
            f" to reach the {obj_en}.",
            f" until you arrive at the {obj_en}.",
            f" and stop near the {obj_en}.",
        )
        zh_closings = (
            f"，到达{obj_zh}。",
            f"，最终在{obj_zh}前停下。",
            f"，前往{obj_zh}处。",
        )
        en_body = "".join(en_parts) + str(en_closings[int(rng.integers(0, len(en_closings)))])
        zh_body = "".join(zh_parts) + str(zh_closings[int(rng.integers(0, len(zh_closings)))])

    if detour_applied:
        prefix_en = str(detour_en_opts[int(rng.integers(0, len(detour_en_opts)))])
        prefix_zh = str(detour_zh_opts[int(rng.integers(0, len(detour_zh_opts)))])
        return f"{prefix_en} {en_body}", f"{prefix_zh}{zh_body}"
    return en_body, zh_body
