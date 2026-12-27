"""Agentic navigation visual-grounding harness and Look/Act decoupling scout.

Implements geometry-grounded pixel-to-3D action helpers (Embodied-Navigator /
AgenticNav pattern) and adaptive Look/Act scheduling (ScoutNav pattern) so high-rate
execution stays fast while planning invokes expensive thinking only on junctions,
critic alerts, or progress stalls.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import cv2

from runtime.msgs.numpy_compat import np


def _load_rust_sweep():
    try:
        from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

        if is_vision_core_disabled():
            return None
        return load_vision_fn("sweep_rollouts_4state", None)
    except Exception:
        return None


def camera_pose_from_robot(
    robot_pose: Any,
    *,
    cam_offset: tuple[float, float, float] = (0.30, 0.0, 0.38),
    pitch_rad: float = 0.0,
) -> np.ndarray:
    """Build a 4x4 OpenCV-basis cam_to_world matrix (+X right, +Y down, +Z fwd)."""
    if hasattr(robot_pose, "x") and hasattr(robot_pose, "y"):
        x = float(robot_pose.x)
        y = float(robot_pose.y)
        z = float(getattr(robot_pose, "z", 0.0) or 0.0)
        yaw = float(getattr(robot_pose, "yaw", 0.0) or 0.0)
    else:
        arr = np.asarray(robot_pose, dtype=np.float64)
        if arr.shape == (4, 4):
            return arr.copy()
        if arr.size >= 4:
            x, y, z, yaw = float(arr[0]), float(arr[1]), float(arr[2]), float(arr[3])
        elif arr.size == 3:
            x, y, z, yaw = float(arr[0]), float(arr[1]), 0.0, float(arr[2])
        else:
            raise ValueError(f"Unsupported robot_pose shape: {arr.shape}")

    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(float(pitch_rad)), math.sin(float(pitch_rad))

    fwd = np.array([cp * cy, cp * sy, sp], dtype=np.float64)
    fwd /= max(1e-8, float(np.linalg.norm(fwd)))
    right = np.array([sy, -cy, 0.0], dtype=np.float64)
    right /= max(1e-8, float(np.linalg.norm(right)))
    cam_down = np.cross(fwd, right)
    cam_down /= max(1e-8, float(np.linalg.norm(cam_down)))

    ox, oy, oz = (float(cam_offset[0]), float(cam_offset[1]), float(cam_offset[2]))
    cam_pos = np.array(
        [
            x + ox * cy - oy * sy,
            y + ox * sy + oy * cy,
            z + oz,
        ],
        dtype=np.float64,
    )
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.stack([right, cam_down, fwd], axis=1)
    T[:3, 3] = cam_pos
    return T


def _parse_distortion(D: Sequence[float] | np.ndarray | None) -> np.ndarray | None:
    if D is None:
        return None
    arr = np.asarray(D, dtype=np.float64).reshape(-1)
    if arr.size == 0:
        return None
    if not np.isfinite(arr).all():
        raise ValueError("non_finite_distortion")
    if float(np.max(np.abs(arr))) <= 1e-12:
        return None
    return arr


def _unproject_pixels(
    us: np.ndarray,
    vs: np.ndarray,
    ds: np.ndarray,
    k_arr: np.ndarray,
    T: np.ndarray,
    d_arr: np.ndarray | None = None,
) -> np.ndarray:
    """Unproject image pixels (us, vs) at depths ds into Nx3 map-frame points."""
    if d_arr is not None:
        pts = np.stack([us, vs], axis=1).reshape(-1, 1, 2).astype(np.float64)
        rays = cv2.undistortPoints(pts, k_arr, d_arr).reshape(-1, 2)
        xn, yn = rays[:, 0], rays[:, 1]
    else:
        fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
        cx, cy = float(k_arr[0, 2]), float(k_arr[1, 2])
        xn = (us - cx) / fx
        yn = (vs - cy) / fy
    pts_c = np.column_stack((xn * ds, yn * ds, ds))
    return pts_c @ T[:3, :3].T + T[:3, 3]


def _foreground_cluster_mask(ds: np.ndarray) -> np.ndarray:
    """Select the foreground depth cluster while rejecting far rear wall pixels."""
    if ds.size < 5:
        return np.ones(ds.size, dtype=bool)
    q12, q25, q75 = (float(v) for v in np.percentile(ds, [12.0, 25.0, 75.0]))
    iqr = q75 - q25
    fg_anchor: float | None = None
    band_q25 = min(1.2, max(0.35, 0.22 * q25))
    if iqr > band_q25:
        fg_anchor = q12 if (q25 - q12) > band_q25 else q25
    else:
        band_q12 = min(1.2, max(0.55, 0.35 * q12))
        if (q75 - q12) > band_q12:
            fg_anchor = q12

    if fg_anchor is not None:
        anchor_band = min(1.2, max(0.35, 0.22 * fg_anchor))
        lo = min(fg_anchor - anchor_band, q12 - 0.25)
        fg_mask = (ds >= lo) & (ds <= fg_anchor + anchor_band)
        min_fg = max(5, int(math.ceil(0.10 * ds.size)))
        if int(np.count_nonzero(fg_mask)) >= min_fg:
            fg_ds = ds[fg_mask]
            fq25, fq75 = (float(v) for v in np.percentile(fg_ds, [25.0, 75.0]))
            fiqr = max(0.05, fq75 - fq25)
            refined = fg_mask & (ds >= fq25 - 1.5 * fiqr) & (ds <= fq75 + 1.5 * fiqr)
            if int(np.count_nonzero(refined)) >= 5:
                return refined
            return fg_mask

    step = 1.5 * max(iqr, 0.08)
    inliers = (ds >= q25 - step) & (ds <= q75 + step)
    return inliers if int(np.count_nonzero(inliers)) >= 5 else np.ones(ds.size, dtype=bool)


def query_pixel_depth(
    u: int | float,
    v: int | float,
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    patch_radius: int = 3,
    min_depth_m: float = 0.12,
    max_depth_m: float = 12.0,
    D: Sequence[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    """Query robust patch depth at pixel (u, v) and unproject to world XYZ."""
    if depth is None or getattr(depth, "ndim", 0) < 2:
        return {"ok": False, "error": "depth_unavailable"}
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4) or not np.isfinite(k_arr).all() or not np.isfinite(T).all():
        return {"ok": False, "error": "invalid_camera_calibration"}
    fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
    if fx <= 1e-6 or fy <= 1e-6:
        return {"ok": False, "error": "invalid_intrinsics"}
    try:
        d_arr = _parse_distortion(D)
    except (ValueError, TypeError):
        return {"ok": False, "error": "invalid_distortion"}

    h, w = depth.shape[:2]
    px = max(0, min(w - 1, int(round(float(u)))))
    py = max(0, min(h - 1, int(round(float(v)))))
    rad = max(0, int(patch_radius))
    patch = np.asarray(
        depth[max(0, py - rad) : min(h, py + rad + 1), max(0, px - rad) : min(w, px + rad + 1)],
        dtype=np.float64,
    )
    valid = patch[np.isfinite(patch) & (patch >= float(min_depth_m)) & (patch <= float(max_depth_m))]
    if valid.size == 0:
        return {"ok": False, "u": px, "v": py, "error": "no_valid_depth_at_pixel"}

    d_m = float(np.median(valid))
    try:
        pt_w = _unproject_pixels(
            np.array([float(px)]),
            np.array([float(py)]),
            np.array([d_m]),
            k_arr,
            T,
            d_arr,
        )[0]
    except cv2.error:
        return {"ok": False, "error": "invalid_distortion"}
    dx = float(pt_w[0] - T[0, 3])
    dy = float(pt_w[1] - T[1, 3])
    return {
        "ok": True,
        "u": px,
        "v": py,
        "depth_m": round(d_m, 3),
        "world_xyz": [round(float(val), 3) for val in pt_w],
        "bearing_rad": round(math.atan2(dy, dx), 4),
    }


def bbox_to_map_coords(
    bbox_px: Sequence[int | float] | None,
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    mask: np.ndarray | None = None,
    label: str = "",
    standoff_m: float = 0.85,
    robot_xy: tuple[float, float] | None = None,
    D: Sequence[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    """Convert a 2D object box or mask into LingTu map (x, y, z) and approach pose."""
    if depth is None or getattr(depth, "ndim", 0) < 2 or getattr(depth, "size", 0) == 0:
        return {"ok": False, "error": "depth_unavailable"}
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4) or not np.isfinite(k_arr).all() or not np.isfinite(T).all():
        return {"ok": False, "error": "invalid_camera_calibration"}
    fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
    if fx <= 1e-6 or fy <= 1e-6:
        return {"ok": False, "error": "invalid_intrinsics"}
    try:
        d_arr = _parse_distortion(D)
    except (ValueError, TypeError):
        return {"ok": False, "error": "invalid_distortion"}

    h, w = depth.shape[:2]
    mask_arr = np.asarray(mask, dtype=bool) if mask is not None else None
    if bbox_px is None:
        if mask_arr is None or mask_arr.shape[:2] != (h, w):
            return {"ok": False, "error": "invalid_bbox"}
        mys, mxs = np.nonzero(mask_arr)
        if mys.size == 0:
            return {"ok": False, "error": "empty_mask"}
        x0, y0, x1, y1 = int(mxs.min()), int(mys.min()), int(mxs.max()) + 1, int(mys.max()) + 1
    else:
        if not isinstance(bbox_px, Sequence) or len(bbox_px) != 4:
            return {"ok": False, "error": "invalid_bbox"}
        coords = [float(v) for v in bbox_px]
        if not all(math.isfinite(v) for v in coords):
            return {"ok": False, "error": "invalid_bbox"}
        x0 = max(0, min(w, int(round(coords[0]))))
        y0 = max(0, min(h, int(round(coords[1]))))
        x1 = max(0, min(w, int(round(coords[2]))))
        y1 = max(0, min(h, int(round(coords[3]))))
        if x1 <= x0 or y1 <= y0:
            return {"ok": False, "error": "invalid_bbox"}

    roi_d = np.asarray(depth[y0:y1, x0:x1], dtype=np.float64)
    valid_mask = np.isfinite(roi_d) & (roi_d >= 0.12) & (roi_d <= 20.0)
    if mask_arr is not None:
        if mask_arr.shape[:2] == (h, w):
            roi_m = mask_arr[y0:y1, x0:x1]
        elif mask_arr.shape[:2] == (y1 - y0, x1 - x0):
            roi_m = mask_arr
        else:
            return {"ok": False, "error": "invalid_mask_shape"}
        valid_mask &= roi_m

    ys_rel, xs_rel = np.nonzero(valid_mask)
    valid_count = int(ys_rel.size)
    if valid_count == 0:
        return {"ok": False, "error": "no_valid_depth_in_bbox", "bbox_px": [x0, y0, x1, y1]}

    ds = roi_d[ys_rel, xs_rel]
    if mask_arr is None:
        inlier_mask = _foreground_cluster_mask(ds)
    elif ds.size >= 5:
        q25, q75 = (float(v) for v in np.percentile(ds, [25.0, 75.0]))
        step = 1.5 * max(q75 - q25, 0.10)
        cand = (ds >= q25 - step) & (ds <= q75 + step)
        inlier_mask = cand if int(np.count_nonzero(cand)) >= max(3, ds.size // 2) else np.ones(ds.size, dtype=bool)
    else:
        inlier_mask = np.ones(ds.size, dtype=bool)

    fg_us = xs_rel[inlier_mask].astype(np.float64) + float(x0)
    fg_vs = ys_rel[inlier_mask].astype(np.float64) + float(y0)
    fg_ds = ds[inlier_mask]
    try:
        fg_pts_w = _unproject_pixels(fg_us, fg_vs, fg_ds, k_arr, T, d_arr)
    except cv2.error:
        return {"ok": False, "error": "invalid_distortion"}

    center_w = np.median(fg_pts_w, axis=0)
    cx_w, cy_w, cz_w = (float(center_w[0]), float(center_w[1]), float(center_w[2]))
    fg_depth_m = float(np.median(fg_ds))
    extent_w = (np.max(fg_pts_w, axis=0) - np.min(fg_pts_w, axis=0)) if fg_pts_w.shape[0] >= 2 else np.zeros(3)

    inlier_n = int(fg_pts_w.shape[0])
    fg_iqr = float(np.percentile(fg_ds, 75.0) - np.percentile(fg_ds, 25.0)) if inlier_n >= 4 else 0.0
    support = min(1.0, inlier_n / 25.0)
    tightness = math.exp(-max(0.0, fg_iqr))
    valid_frac = min(1.0, (inlier_n / max(1, valid_count)) * 2.0)
    confidence = max(0.0, min(1.0, 0.55 * support + 0.30 * tightness + 0.15 * valid_frac))

    ox, oy = (float(robot_xy[0]), float(robot_xy[1])) if robot_xy is not None else (float(T[0, 3]), float(T[1, 3]))
    dx, dy = cx_w - ox, cy_w - oy
    planar = math.hypot(dx, dy)
    eff_standoff = max(0.0, float(standoff_m))
    if planar <= 1e-6:
        gx, gy = ox, oy
        goal_yaw = math.atan2(float(T[1, 2]), float(T[0, 2]))
    else:
        ux, uy = dx / planar, dy / planar
        travel = max(0.0, planar - eff_standoff)
        gx = ox + ux * travel
        gy = oy + uy * travel
        goal_yaw = math.atan2(dy, dx)

    return {
        "ok": True,
        "label": str(label or ""),
        "frame_id": "map",
        "bbox_px": [x0, y0, x1, y1],
        "x": round(cx_w, 3),
        "y": round(cy_w, 3),
        "z": round(cz_w, 3),
        "map_xyz": [round(cx_w, 3), round(cy_w, 3), round(cz_w, 3)],
        "depth_m": round(fg_depth_m, 3),
        "extent_m": [round(float(v), 3) for v in extent_w],
        "confidence": round(confidence, 3),
        "foreground_pixels": inlier_n,
        "valid_pixels": valid_count,
        "goal_xy": [round(gx, 3), round(gy, 3)],
        "goal_z": round(cz_w, 3),
        "goal_yaw": round(goal_yaw, 4),
        "standoff_m": round(eff_standoff, 3),
    }


def pixel_to_nav_goal(
    u: int | float,
    v: int | float,
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    robot_xy: tuple[float, float] | None = None,
    standoff_m: float = 0.85,
    max_range_m: float = 8.0,
    min_range_m: float = 0.35,
    D: Sequence[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    """Convert an image pixel target into a collision-buffered 3D waypoint for navd."""
    q = query_pixel_depth(
        u,
        v,
        depth,
        K,
        cam_to_world,
        max_depth_m=max(12.0, float(max_range_m) + 2.0),
        D=D,
    )
    if not q.get("ok"):
        return q
    T = np.asarray(cam_to_world, dtype=np.float64)
    ox, oy = (float(robot_xy[0]), float(robot_xy[1])) if robot_xy is not None else (float(T[0, 3]), float(T[1, 3]))
    hx, hy, hz = (float(x) for x in q["world_xyz"])
    dx, dy = hx - ox, hy - oy
    planar = math.hypot(dx, dy)
    if planar <= 1e-6:
        return {"ok": False, "error": "degenerate_planar_ray"}

    ux, uy = dx / planar, dy / planar
    travel = max(float(min_range_m), min(float(max_range_m), planar - float(standoff_m)))
    if planar < float(standoff_m) + float(min_range_m):
        travel = max(float(min_range_m), planar * 0.5)
    gx = ox + ux * travel
    gy = oy + uy * travel
    return {
        "ok": True,
        "u": int(q["u"]),
        "v": int(q["v"]),
        "depth_m": float(q["depth_m"]),
        "hit_xyz": q["world_xyz"],
        "goal_xy": [round(gx, 3), round(gy, 3)],
        "goal_z": round(hz, 3),
        "goal_yaw": round(math.atan2(dy, dx), 4),
        "standoff_m": round(float(standoff_m), 3),
    }


def extract_navigable_points(
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    robot_z: float = 0.0,
    num_rays: int = 5,
    max_range_m: float = 5.5,
    D: Sequence[float] | np.ndarray | None = None,
    taboo_penalty_fn: Callable[[float, float], float] | None = None,
    branch_visit_fn: Callable[[float], tuple[int, bool]] | None = None,
) -> list[dict[str, Any]]:
    """Propose numbered pixel-grounded navigable waypoint markers across the camera FOV."""
    if depth is None or getattr(depth, "ndim", 0) < 2:
        return []
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4):
        return []

    h, w = depth.shape[:2]
    n_rays = max(1, int(num_rays))
    xs = [int(round(w * (0.14 + 0.72 * i / max(1, n_rays - 1)))) for i in range(n_rays)]
    if n_rays == 1:
        xs = [w // 2]
    v_torso = int(round(h * 0.50))
    v_low = int(round(h * 0.64))

    candidates: list[dict[str, Any]] = []
    for u in xs:
        torso = query_pixel_depth(u, v_torso, depth, k_arr, T, patch_radius=4, max_depth_m=max_range_m + 3.0, D=D)
        low = query_pixel_depth(u, v_low, depth, k_arr, T, patch_radius=4, max_depth_m=max_range_m + 3.0, D=D)
        chosen = torso if torso.get("ok") else low
        if not chosen.get("ok"):
            continue
        clearance = float(torso["depth_m"]) if torso.get("ok") else float(low["depth_m"])
        if low.get("ok"):
            clearance = min(clearance, float(low["depth_m"]) + 0.45)
        if clearance < 0.75:
            continue
        # Reject points well above ceiling or well below current floor.
        target_z = float(chosen["world_xyz"][2])
        if abs(target_z - float(robot_z)) > 1.35:
            continue

        goal = pixel_to_nav_goal(
            u,
            v_torso,
            depth,
            k_arr,
            T,
            standoff_m=0.80,
            max_range_m=float(max_range_m),
            D=D,
        )
        if not goal.get("ok"):
            continue
        bearing_rad = float(chosen["bearing_rad"])
        robot_fwd = math.atan2(float(T[1, 2]), float(T[0, 2]))
        rel_deg = math.degrees(math.atan2(math.sin(bearing_rad - robot_fwd), math.cos(bearing_rad - robot_fwd)))
        gx, gy = float(goal["goal_xy"][0]), float(goal["goal_xy"][1])
        goal_yaw = float(goal["goal_yaw"])
        taboo_pen = float(taboo_penalty_fn(gx, gy)) if callable(taboo_penalty_fn) else 0.0
        if callable(branch_visit_fn):
            raw_v, raw_dead = branch_visit_fn(goal_yaw)
            visits, dead_end = int(raw_v), bool(raw_dead)
        else:
            visits, dead_end = 0, False
        candidates.append({
            "u": int(chosen["u"]),
            "v": int(chosen["v"]),
            "clearance_m": round(clearance, 2),
            "goal_xy": goal["goal_xy"],
            "goal_z": round(float(robot_z), 3),
            "goal_yaw": goal_yaw,
            "bearing_deg": round(rel_deg, 1),
            "hit_xyz": goal["hit_xyz"],
            "origin_xy": [round(float(T[0, 3]), 3), round(float(T[1, 3]), 3)],
            "standoff_m": 0.80,
            "max_range_m": float(max_range_m),
            "taboo_penalty": round(taboo_pen, 3),
            "branch_visits": visits,
            "dead_end": dead_end,
        })

    # Rank by open clearance, low yaw turn, spatial taboo avoidance, and fresh branch exploration.
    candidates.sort(
        key=lambda c: (
            float(c["clearance_m"])
            - 0.015 * abs(float(c["bearing_deg"]))
            + 2.5 * float(c["taboo_penalty"])
            - 0.65 * min(int(c["branch_visits"]), 4)
            - (3.0 if c["dead_end"] else 0.0)
        ),
        reverse=True,
    )
    for idx, cand in enumerate(candidates, start=1):
        cand["marker"] = idx
    return candidates


def _front_min_clearance(
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    robot_z: float = 0.0,
    num_rays: int = 3,
    max_range_m: float = 5.5,
    D: Sequence[float] | np.ndarray | None = None,
) -> float | None:
    """Measure raw minimum forward-center clearance (including <0.75m acute obstacles)."""
    if depth is None or getattr(depth, "ndim", 0) < 2:
        return None
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4):
        return None
    h, w = depth.shape[:2]
    n_rays = max(1, int(num_rays))
    xs = [w // 2] if n_rays == 1 else [int(round(w * (0.35 + 0.30 * i / max(1, n_rays - 1)))) for i in range(n_rays)]
    v_torso = int(round(h * 0.50))
    v_low = int(round(h * 0.64))
    min_c: float | None = None
    for u in xs:
        torso = query_pixel_depth(u, v_torso, depth, k_arr, T, patch_radius=4, max_depth_m=max_range_m + 3.0, D=D)
        low = query_pixel_depth(u, v_low, depth, k_arr, T, patch_radius=4, max_depth_m=max_range_m + 3.0, D=D)
        chosen = torso if torso.get("ok") else low
        if not chosen.get("ok"):
            continue
        if abs(float(chosen["world_xyz"][2]) - float(robot_z)) > 1.35:
            continue
        clearance = float(torso["depth_m"]) if torso.get("ok") else float(low["depth_m"])
        if low.get("ok"):
            clearance = min(clearance, float(low["depth_m"]))
        if min_c is None or clearance < min_c:
            min_c = clearance
    return round(min_c, 2) if min_c is not None else None


def _clip_segment_near(
    p0_c: np.ndarray,
    p1_c: np.ndarray,
    z_near: float = 0.18,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Clip a 3D camera-frame segment (+Z forward) against plane z = z_near."""
    z0, z1 = float(p0_c[2]), float(p1_c[2])
    if z0 <= z_near and z1 <= z_near:
        return None
    if z0 > z_near and z1 > z_near:
        return p0_c, p1_c
    denom = z1 - z0
    if abs(denom) < 1e-9:
        return None
    t = max(0.0, min(1.0, (z_near - z0) / denom))
    mid = p0_c + t * (p1_c - p0_c)
    mid[2] = z_near
    if z0 <= z_near:
        return mid, p1_c
    return p0_c, mid


def _project_cam_pts(
    pts_c: np.ndarray,
    k_arr: np.ndarray,
    d_arr: np.ndarray | None,
    img_shape: tuple[int, int] | None,
) -> list[tuple[int, int]]:
    if pts_c.shape[0] == 0:
        return []
    if d_arr is not None:
        proj, _ = cv2.projectPoints(pts_c.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), k_arr, d_arr)
        uv_f = proj.reshape(-1, 2)
    else:
        fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
        cx, cy = float(k_arr[0, 2]), float(k_arr[1, 2])
        zs = np.maximum(1e-6, pts_c[:, 2])
        uv_f = np.column_stack((fx * (pts_c[:, 0] / zs) + cx, fy * (pts_c[:, 1] / zs) + cy))
    if img_shape is not None:
        h, w = int(img_shape[0]), int(img_shape[1])
        lo_x, hi_x = -2 * w, 3 * w
        lo_y, hi_y = -2 * h, 3 * h
    else:
        lo_x, hi_x = -10000, 10000
        lo_y, hi_y = -10000, 10000
    out: list[tuple[int, int]] = []
    for x_f, y_f in uv_f:
        if not (math.isfinite(float(x_f)) and math.isfinite(float(y_f))):
            continue
        px = max(lo_x, min(hi_x, int(round(float(x_f)))))
        py = max(lo_y, min(hi_y, int(round(float(y_f)))))
        if not out or out[-1] != (px, py):
            out.append((px, py))
    return out


def project_world_points(
    points_xyz: Sequence[Sequence[float]] | np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    D: Sequence[float] | np.ndarray | None = None,
    z_near: float = 0.18,
    img_shape: tuple[int, int] | None = None,
) -> list[tuple[int, int]]:
    """Project a 3D world polyline into near-plane-clipped integer pixel points."""
    pts = np.asarray(points_xyz, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 3:
        return []
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4) or not np.isfinite(k_arr).all() or not np.isfinite(T).all():
        return []
    if float(k_arr[0, 0]) <= 1e-6 or float(k_arr[1, 1]) <= 1e-6:
        return []
    try:
        d_arr = _parse_distortion(D)
    except (ValueError, TypeError):
        return []

    pts_c = (pts[:, :3] - T[:3, 3]) @ T[:3, :3]
    if pts_c.shape[0] == 1:
        if float(pts_c[0, 2]) <= z_near or not np.isfinite(pts_c[0]).all():
            return []
        return _project_cam_pts(pts_c, k_arr, d_arr, img_shape)

    clipped: list[np.ndarray] = []
    for i in range(pts_c.shape[0] - 1):
        p0, p1 = pts_c[i], pts_c[i + 1]
        if not (np.isfinite(p0).all() and np.isfinite(p1).all()):
            continue
        seg = _clip_segment_near(p0, p1, z_near=float(z_near))
        if seg is None:
            if clipped:
                break
            continue
        s0, s1 = seg
        if not clipped:
            clipped.append(s0)
        elif float(np.linalg.norm(clipped[-1] - s0)) > 1e-6:
            clipped.append(s0)
        clipped.append(s1)
        if float(p1[2]) <= z_near:
            break
    if not clipped:
        return []
    return _project_cam_pts(np.stack(clipped, axis=0), k_arr, d_arr, img_shape)


@dataclass(slots=True)
class CandidateTrajectory:
    """Unified ground-projected candidate trajectory ready for Rust SCAN rollouts."""

    marker: int
    mode: str
    curvature: float
    arc_length_m: float
    clearance_m: float | None
    goal_xy: list[float]
    goal_z: float
    goal_yaw: float
    bearing_deg: float
    u: int
    v: int
    polyline_xyz: list[list[float]]
    polyline_uv: list[list[int]]
    interact_uv: list[list[int]]
    taboo_penalty: float = 0.0
    branch_visits: int = 0
    dead_end: bool = False
    interactable: bool = False
    blocked_by_obstacle: bool = False
    shape: str = "arc"
    interact_goal_xy: list[float] | None = None
    turn_cost: float = 0.0
    unknown_ratio: float = 0.0
    occluded_ratio: float = 0.0
    out_of_fov_ratio: float = 0.0
    verified_free_m: float = 0.0
    executable: bool = True

    def to_dict(self) -> dict[str, Any]:
        return {
            "marker": int(self.marker),
            "mode": self.mode,
            "shape": self.shape,
            "curvature": round(float(self.curvature), 4),
            "arc_length_m": round(float(self.arc_length_m), 2),
            "clearance_m": round(float(self.clearance_m), 2) if self.clearance_m is not None else None,
            "goal_xy": [round(float(self.goal_xy[0]), 3), round(float(self.goal_xy[1]), 3)],
            "interact_goal_xy": (
                [round(float(self.interact_goal_xy[0]), 3), round(float(self.interact_goal_xy[1]), 3)]
                if self.interact_goal_xy is not None
                else None
            ),
            "goal_z": round(float(self.goal_z), 3),
            "goal_yaw": round(float(self.goal_yaw), 4),
            "bearing_deg": round(float(self.bearing_deg), 1),
            "u": int(self.u),
            "v": int(self.v),
            "polyline_xyz": [[round(float(c), 3) for c in pt] for pt in self.polyline_xyz],
            "polyline_uv": [[int(uv[0]), int(uv[1])] for uv in self.polyline_uv],
            "interact_uv": [[int(uv[0]), int(uv[1])] for uv in self.interact_uv],
            "taboo_penalty": round(float(self.taboo_penalty), 3),
            "branch_visits": int(self.branch_visits),
            "dead_end": bool(self.dead_end),
            "interactable": bool(self.interactable),
            "blocked_by_obstacle": bool(self.blocked_by_obstacle),
            "turn_cost": round(float(self.turn_cost), 3),
            "unknown_ratio": round(float(self.unknown_ratio), 3),
            "occluded_ratio": round(float(self.occluded_ratio), 3),
            "out_of_fov_ratio": round(float(self.out_of_fov_ratio), 3),
            "verified_free_m": round(float(self.verified_free_m), 2),
            "executable": bool(self.executable),
        }


def _sample_arc_points(
    rx: float,
    ry: float,
    yaw: float,
    kappa: float,
    max_range_m: float,
    step_m: float,
) -> list[tuple[float, float, float, float]]:
    """Sample constant-curvature poses `(x, y, theta, s)` from 0 to `max_range_m`."""
    step = max(0.05, float(step_m))
    limit = max(step, float(max_range_m))
    count = max(2, int(round(limit / step)) + 1)
    poses: list[tuple[float, float, float, float]] = []
    cy, sy = math.cos(yaw), math.sin(yaw)
    for i in range(count):
        s = min(limit, i * step)
        if abs(kappa) < 1e-4:
            x, y, theta = rx + s * cy, ry + s * sy, yaw
        else:
            theta = yaw + kappa * s
            x = rx + (math.sin(theta) - sy) / kappa
            y = ry - (math.cos(theta) - cy) / kappa
        poses.append((x, y, theta, s))
        if s >= limit - 1e-6:
            break
    return poses


def _probe_rollout_evidence(
    poses: Sequence[tuple[float, float, float, float]],
    pose_zs: Sequence[float],
    check_indices: Sequence[int],
    depth: np.ndarray,
    k_arr: np.ndarray,
    d_arr: np.ndarray | None,
    T: np.ndarray,
    half_w: float,
    occ_grid: np.ndarray | None,
    occ_origin_xy: tuple[float, float],
    occ_res_m: float,
) -> list[tuple[str, tuple[float, float] | None, float]]:
    """Vectorized 3D swept-body evidence probe returning occupied/occluded/out_of_fov/free per pose."""
    k_cnt = len(check_indices)
    if k_cnt == 0:
        return []
    h, w = depth.shape[:2]
    fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
    cx_k, cy_k = float(k_arr[0, 2]), float(k_arr[1, 2])
    rot, trans = T[:3, :3], T[:3, 3]
    ox, oy = float(occ_origin_xy[0]), float(occ_origin_xy[1])
    res = max(1e-4, float(occ_res_m))
    # Tight per-sample lateral tolerance avoids inflating a 0.52 m body to > 1.0 m.
    hit_tol = 0.08

    arr = np.array(
        [[poses[i][0], poses[i][1], poses[i][2], pose_zs[i]] for i in check_indices],
        dtype=np.float64,
    )
    nxs, nys = -np.sin(arr[:, 2]), np.cos(arr[:, 2])
    lats = np.array([-half_w, 0.0, half_w], dtype=np.float64)
    # Ankle, knee, and torso heights catch chair seats and overhangs cleanly.
    z_offs = np.array([0.18, 0.36, 0.52], dtype=np.float64)

    # Shape (K, 3) lateral XY samples for occupancy grid lookup.
    px = arr[:, 0:1] + nxs[:, None] * lats[None, :]
    py = arr[:, 1:2] + nys[:, None] * lats[None, :]
    occ_hit = np.zeros((k_cnt, 3), dtype=bool)
    if occ_grid is not None and occ_grid.ndim == 2:
        gxs = np.floor((px - ox) / res).astype(np.int64)
        gys = np.floor((py - oy) / res).astype(np.int64)
        in_g = (gys >= 0) & (gys < occ_grid.shape[0]) & (gxs >= 0) & (gxs < occ_grid.shape[1])
        if np.any(in_g):
            vals = np.zeros((k_cnt, 3), dtype=np.float64)
            vals[in_g] = occ_grid[gys[in_g], gxs[in_g]]
            occ_hit = in_g & (vals >= 50.0)

    # Expand to (K, 3, 3, 3) probe points honoring per-pose 3D elevation pose_zs[idx].
    base_z = arr[:, 3]
    pts_w = np.empty((k_cnt, 3, 3, 3), dtype=np.float64)
    pts_w[:, :, :, 0] = px[:, :, None]
    pts_w[:, :, :, 1] = py[:, :, None]
    pts_w[:, :, :, 2] = base_z[:, None, None] + z_offs[None, None, :]
    flat_w = pts_w.reshape(-1, 3)
    flat_c = (flat_w - trans) @ rot
    zc = flat_c[:, 2]

    n_all = flat_c.shape[0]
    us = np.full(n_all, -1, dtype=np.int64)
    vs = np.full(n_all, -1, dtype=np.int64)
    pos_z = zc > 0.25
    if np.any(pos_z):
        if d_arr is not None:
            uv_pts, _ = cv2.projectPoints(flat_c[pos_z], np.zeros(3), np.zeros(3), k_arr, d_arr)
            uv_r = np.rint(uv_pts.reshape(-1, 2)).astype(np.int64)
            us[pos_z] = uv_r[:, 0]
            vs[pos_z] = uv_r[:, 1]
        else:
            us[pos_z] = np.rint(fx * (flat_c[pos_z, 0] / zc[pos_z]) + cx_k).astype(np.int64)
            vs[pos_z] = np.rint(fy * (flat_c[pos_z, 1] / zc[pos_z]) + cy_k).astype(np.int64)

    in_fov = pos_z & (us >= 0) & (us < w) & (vs >= 0) & (vs < h)
    # States: 0=free, 1=out_of_fov, 2=occluded, 3=occupied
    p_state = np.ones((k_cnt, 3, 3), dtype=np.int8)
    p_clear = np.full((k_cnt, 3, 3), np.inf, dtype=np.float64)
    p_hit_xy = np.zeros((k_cnt, 3, 3, 2), dtype=np.float64)

    fov_idx = np.nonzero(in_fov)[0]
    if fov_idx.size > 0:
        padded = np.pad(np.asarray(depth, dtype=np.float32), 1, mode="constant", constant_values=np.nan)
        u_f = us[fov_idx]
        v_f = vs[fov_idx]
        patches = np.stack(
            [padded[v_f + dv, u_f + du] for dv in (0, 1, 2) for du in (0, 1, 2)],
            axis=1,
        )
        valid_p = np.isfinite(patches) & (patches >= 0.12) & (patches <= 20.0)
        patches = np.where(valid_p, patches, np.nan)
        has_d = np.any(valid_p, axis=1)
        d_med = np.full(fov_idx.size, np.nan, dtype=np.float64)
        if np.any(has_d):
            d_med[has_d] = np.nanmedian(patches[has_d], axis=1)
        flat_state = p_state.reshape(-1)
        flat_clear = p_clear.reshape(-1)
        flat_hit = p_hit_xy.reshape(-1, 2)
        flat_state[fov_idx[~has_d]] = 2

        if np.any(has_d):
            vi = fov_idx[has_d]
            dv = d_med[has_d]
            surf_w = _unproject_pixels(
                us[vi].astype(np.float64),
                vs[vi].astype(np.float64),
                dv,
                k_arr,
                T,
                d_arr,
            )
            lat_d = np.hypot(surf_w[:, 0] - flat_w[vi, 0], surf_w[:, 1] - flat_w[vi, 1])
            pose_z_v = np.repeat(base_z, 9)[vi]
            is_occ = (surf_w[:, 2] >= pose_z_v + 0.06) & (surf_w[:, 2] <= pose_z_v + 0.70) & (lat_d <= hit_tol)
            zc_v = zc[vi]
            is_free = (~is_occ) & (dv >= zc_v + 0.05)
            # Foreground occlusion (< zc - 0.18) or ambiguous band -> occluded (unknown).
            flat_state[vi] = 2
            flat_state[vi[is_free]] = 0
            flat_clear[vi[is_free]] = dv[is_free] - zc_v[is_free]
            flat_state[vi[is_occ]] = 3
            flat_hit[vi[is_occ]] = surf_w[is_occ, :2]

    results: list[tuple[str, tuple[float, float] | None, float]] = []
    for k in range(k_cnt):
        if np.any(occ_hit[k]):
            li = int(np.nonzero(occ_hit[k])[0][0])
            results.append(("occupied", (float(px[k, li]), float(py[k, li])), 0.0))
            continue
        st_k = p_state[k]
        if np.any(st_k == 3):
            li, zi = np.argwhere(st_k == 3)[0]
            hx, hy = p_hit_xy[k, int(li), int(zi)]
            results.append(("occupied", (float(hx), float(hy)), 0.0))
            continue
        free_vals = p_clear[k][st_k == 0]
        clear_k = float(np.min(free_vals)) if free_vals.size > 0 else math.inf
        if np.any(st_k == 2):
            results.append(("occluded", None, clear_k))
        elif np.any(st_k == 1):
            results.append(("out_of_fov", None, clear_k))
        else:
            results.append(("free", None, clear_k))
    return results


def _integrated_turn(poses: Sequence[tuple[float, float, float, float]]) -> float:
    total = 0.0
    for i in range(1, len(poses)):
        diff = poses[i][2] - poses[i - 1][2]
        total += abs(math.atan2(math.sin(diff), math.cos(diff)))
    return total


def _sample_scurve_points(
    rx: float,
    ry: float,
    yaw: float,
    k1: float,
    k2: float,
    max_range_m: float,
    step_m: float,
    *,
    split_m: float | None = None,
) -> list[tuple[float, float, float, float]]:
    """Sample a two-segment S-curve keeping inflection at `split_m` (default half horizon)."""
    s1 = max(0.10, float(split_m) if split_m is not None else 0.5 * float(max_range_m))
    limit = max(step_m, float(max_range_m))
    first = _sample_arc_points(rx, ry, yaw, k1, min(limit, s1), step_m)
    if not first or limit <= s1 + 1e-6:
        return first
    mx, my, myaw, ms = first[-1]
    second = _sample_arc_points(mx, my, myaw, k2, limit - s1, step_m)
    return first + [(x, y, th, ms + s) for x, y, th, s in second[1:]]


def _path_to_poses(
    raw_path: Sequence[Sequence[float]],
    max_range_m: float,
    ground_z: float,
    step_m: float,
) -> tuple[list[tuple[float, float, float, float]], list[float]]:
    sampled = _resample_path(raw_path, max_range_m, ground_z, step_m=step_m)
    if len(sampled) < 2:
        return [], []
    poses: list[tuple[float, float, float, float]] = []
    zs: list[float] = []
    acc = 0.0
    for i, pt in enumerate(sampled):
        if i > 0:
            acc += float(np.linalg.norm(pt[:2] - sampled[i - 1][:2]))
        if i < len(sampled) - 1:
            dx = float(sampled[i + 1][0] - pt[0])
            dy = float(sampled[i + 1][1] - pt[1])
        else:
            dx = float(pt[0] - sampled[i - 1][0])
            dy = float(pt[1] - sampled[i - 1][1])
        theta = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else 0.0
        poses.append((float(pt[0]), float(pt[1]), theta, acc))
        zs.append(float(pt[2]))
    return poses, zs


def extract_navigable_trajectories(
    depth: np.ndarray,
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    robot_xy: tuple[float, float] | None = None,
    robot_yaw: float | None = None,
    robot_z: float = 0.0,
    ground_z: float = 0.02,
    curvatures: Sequence[float] = (-0.48, -0.22, 0.0, 0.22, 0.48),
    s_curves: Sequence[tuple[float, float]] = (),
    external_paths: Sequence[Sequence[Sequence[float]]] | None = None,
    max_candidates: int | None = None,
    max_range_m: float = 3.0,
    step_m: float = 0.20,
    body_half_width_m: float = 0.26,
    D: Sequence[float] | np.ndarray | None = None,
    occ_grid: np.ndarray | None = None,
    occ_origin_xy: tuple[float, float] = (0.0, 0.0),
    occ_res_m: float = 0.20,
    goal_xy: tuple[float, float] | None = None,
    include_blocked: bool = True,
    taboo_penalty_fn: Callable[[float, float], float] | None = None,
    branch_visit_fn: Callable[[float], tuple[int, bool]] | None = None,
    interactable_fn: Callable[[float, float], bool] | None = None,
) -> list[dict[str, Any]]:
    """Roll out curved, S-curve, or external SCAN trajectories with 3-way depth evidence."""
    if depth is None or getattr(depth, "ndim", 0) < 2:
        return []
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4) or not np.isfinite(k_arr).all() or not np.isfinite(T).all():
        return []
    try:
        d_arr = _parse_distortion(D)
    except (ValueError, TypeError):
        return []

    h, w = depth.shape[:2]
    rx, ry = (float(robot_xy[0]), float(robot_xy[1])) if robot_xy is not None else (float(T[0, 3]), float(T[1, 3]))
    yaw = float(robot_yaw) if robot_yaw is not None else math.atan2(float(T[1, 2]), float(T[0, 2]))
    half_w = max(0.05, float(body_half_width_m))
    split_m = 0.5 * float(max_range_m)
    d_start_goal = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry) if goal_xy is not None else 0.0

    rollouts: list[tuple[list[tuple[float, float, float, float]], list[float], float, str, tuple[float, float] | None]] = []
    for raw_k in curvatures:
        kappa = float(raw_k)
        pts = _sample_arc_points(rx, ry, yaw, kappa, max_range_m, step_m)
        rollouts.append((pts, [float(ground_z)] * len(pts), kappa, "arc", None))
    for k1, k2 in s_curves:
        fk1, fk2 = float(k1), float(k2)
        pts = _sample_scurve_points(rx, ry, yaw, fk1, fk2, max_range_m, step_m, split_m=split_m)
        rollouts.append((pts, [float(ground_z)] * len(pts), fk1, "s_curve", (fk1, fk2)))
    if external_paths:
        for ext in external_paths:
            ext_poses, ext_zs = _path_to_poses(ext, max_range_m, ground_z, step_m)
            if len(ext_poses) >= 2:
                rollouts.append((ext_poses, ext_zs, 0.0, "external", None))

    raw_cands: list[tuple[CandidateTrajectory, float]] = []
    rust_sweep = _load_rust_sweep() if d_arr is None else None
    if rust_sweep is not None:
        ext_list = [[[float(p[0]), float(p[1]), float(p[2]) if len(p) >= 3 else float(ground_z)] for p in ep] for ep in (external_paths or ())]
        r_res = rust_sweep(
            np.ascontiguousarray(depth, dtype=np.float32),
            np.ascontiguousarray(k_arr, dtype=np.float64),
            np.ascontiguousarray(T, dtype=np.float64),
            (rx, ry),
            yaw,
            float(ground_z),
            [float(k) for k in curvatures],
            [(float(a), float(b)) for a, b in s_curves],
            ext_list if ext_list else None,
            float(max_range_m),
            float(step_m),
            half_w,
            0.08,
            np.ascontiguousarray(occ_grid, dtype=np.uint8) if (occ_grid is not None and occ_grid.ndim == 2) else None,
            (float(occ_origin_xy[0]), float(occ_origin_xy[1])),
            float(occ_res_m),
        )
        for rc in r_res:
            shape = "arc" if rc["shape"] == 0 else ("s_curve" if rc["shape"] == 1 else "external")
            kappa = float(rc["k1"])
            s_pair = (float(rc["k1"]), float(rc["k2"])) if shape == "s_curve" else None
            arc_len = float(rc["arc_len"])
            occ_ratio = float(rc["occ_ratio"])
            oof_ratio = float(rc["oof_ratio"])
            unknown_ratio = occ_ratio + oof_ratio
            verified_free_m = float(rc["verified_free_m"])
            blocked = bool(rc["blocked"])
            hit_xy = tuple(rc["hit_xy"]) if rc["hit_xy"] is not None else None
            interactable = bool(blocked and hit_xy is not None and callable(interactable_fn) and interactable_fn(hit_xy[0], hit_xy[1]))
            if arc_len < 0.30 and not interactable:
                continue
            free_xy = rc["polyline_xy"]
            free_z = rc["polyline_z"]
            poly_xyz = [[float(xy[0]), float(xy[1]), float(z)] for xy, z in zip(free_xy, free_z)]
            poly_uv = project_world_points(poly_xyz, k_arr, T, D=None, z_near=0.18, img_shape=(h, w))
            interact_uv: list[list[int]] = []
            interact_goal: list[float] | None = None
            hit_s = float(rc["hit_s"]) if rc["hit_s"] is not None else None
            if interactable and hit_s is not None:
                ext_limit = min(max_range_m + 0.85, hit_s + 0.85)
                if shape == "s_curve" and s_pair is not None:
                    ext_poses = _sample_scurve_points(rx, ry, yaw, s_pair[0], s_pair[1], ext_limit, step_m, split_m=split_m)
                else:
                    ext_poses = _sample_arc_points(rx, ry, yaw, kappa, ext_limit, step_m)
                cont_xyz = [[float(p[0]), float(p[1]), float(ground_z)] for p in ext_poses if p[3] >= max(0.0, hit_s - step_m)]
                if len(cont_xyz) >= 2:
                    interact_uv = [[u, v] for u, v in project_world_points(cont_xyz, k_arr, T, D=None, z_near=0.18, img_shape=(h, w))]
                for p in ext_poses:
                    if p[3] >= hit_s + 0.55:
                        interact_goal = [float(p[0]), float(p[1])]
                        break
            if not poly_uv and not interact_uv:
                continue
            anchor_pool = poly_uv if poly_uv else [(uv[0], uv[1]) for uv in interact_uv]
            in_frame = [uv for uv in anchor_pool if 16 <= uv[0] <= w - 16 and 28 <= uv[1] <= h - 16]
            au, av = in_frame[-1] if in_frame else (max(16, min(w - 16, int(anchor_pool[-1][0]))), max(28, min(h - 16, int(anchor_pool[-1][1]))))
            gx, gy = float(rc["goal_xy"][0]), float(rc["goal_xy"][1])
            goal_yaw = float(rc["goal_yaw"])
            rel_deg = math.degrees(math.atan2(math.sin(goal_yaw - yaw), math.cos(goal_yaw - yaw)))
            taboo_pen = float(taboo_penalty_fn(gx, gy)) if callable(taboo_penalty_fn) else 0.0
            visits, dead_end = branch_visit_fn(goal_yaw) if callable(branch_visit_fn) else (0, False)
            visits, dead_end = int(visits), bool(dead_end)
            mode = "blocked" if (dead_end or taboo_pen < -0.05) else ("interact" if interactable else ("visited" if visits > 0 else "free"))
            approach_ok = (verified_free_m >= 0.30) or (hit_s is not None and hit_s <= 0.90)
            executable = (
                mode != "blocked"
                and (not blocked or interactable or arc_len >= 0.55)
                and (occ_ratio < 0.65 or (interactable and approach_ok))
                and (verified_free_m >= 0.45 or (interactable and approach_ok))
            )
            turn_cost = float(rc["turn_cost"])
            delta_goal = (d_start_goal - math.hypot(goal_xy[0] - gx, goal_xy[1] - gy)) if goal_xy is not None else 0.0
            int_cost = 0.45 if interactable else 0.0
            eff_clear = float(rc["min_clear"]) if rc["min_clear"] is not None else None
            score = 0.5 * delta_goal + arc_len - 0.25 * turn_cost + 2.5 * taboo_pen - 0.65 * min(visits, 4) - (3.0 if dead_end else 0.0) - 0.60 * unknown_ratio - int_cost
            cand = CandidateTrajectory(
                marker=0, mode=mode, curvature=kappa, arc_length_m=arc_len, clearance_m=eff_clear,
                goal_xy=[gx, gy], goal_z=float(robot_z), goal_yaw=goal_yaw, bearing_deg=rel_deg,
                u=int(au), v=int(av), polyline_xyz=poly_xyz, polyline_uv=[[u, v] for u, v in poly_uv],
                interact_uv=interact_uv, taboo_penalty=taboo_pen, branch_visits=visits, dead_end=dead_end,
                interactable=interactable, blocked_by_obstacle=blocked, shape=shape,
                interact_goal_xy=interact_goal, turn_cost=turn_cost, unknown_ratio=unknown_ratio,
                occluded_ratio=occ_ratio, out_of_fov_ratio=oof_ratio, verified_free_m=verified_free_m,
                executable=executable,
            )
            raw_cands.append((cand, score))
        rollouts = []
    for poses, pose_zs, kappa, shape, s_pair in rollouts:
        if not poses:
            continue
        safe_idx = len(poses) - 1
        hit_xy: tuple[float, float] | None = None
        hit_idx: int | None = None
        occluded_cnt = 0
        oof_cnt = 0
        check_indices = [idx for idx, p in enumerate(poses) if p[3] >= 0.45]
        checked_cnt = len(check_indices)
        min_clear = math.inf
        verified_free_m = 0.0
        prefix_open = True
        fov_entered = False
        evs = _probe_rollout_evidence(
            poses,
            pose_zs,
            check_indices,
            depth,
            k_arr,
            d_arr,
            T,
            half_w,
            occ_grid,
            occ_origin_xy,
            occ_res_m,
        )
        for idx, (ev, ev_xy, clear_s) in zip(check_indices, evs):
            s = poses[idx][3]
            if ev == "occupied":
                hit_xy = ev_xy
                hit_idx = idx
                min_clear = min(min_clear, 0.0)
                s_limit = max(0.0, s - 0.35)
                safe_idx = 0
                for j in range(idx):
                    if poses[j][3] <= s_limit + 1e-6:
                        safe_idx = j
                break
            if math.isfinite(clear_s):
                min_clear = min(min_clear, clear_s)
            if ev == "occluded":
                fov_entered = True
                prefix_open = False
                occluded_cnt += 1
            elif ev == "out_of_fov":
                # Only close prefix on exiting FOV; nose-mounted cameras miss s < ~0.75 m directly ahead.
                if fov_entered:
                    prefix_open = False
                oof_cnt += 1
            elif prefix_open:
                fov_entered = True
                verified_free_m = max(verified_free_m, float(s))

        free_poses = poses[: safe_idx + 1]
        free_zs = pose_zs[: safe_idx + 1]
        arc_len = float(free_poses[-1][3]) if free_poses else 0.0
        occ_ratio = (occluded_cnt / checked_cnt) if checked_cnt > 0 else 0.0
        oof_ratio = (oof_cnt / checked_cnt) if checked_cnt > 0 else 0.0
        unknown_ratio = occ_ratio + oof_ratio
        blocked = hit_xy is not None
        interactable = bool(blocked and callable(interactable_fn) and interactable_fn(hit_xy[0], hit_xy[1]))
        if arc_len < 0.30 and not interactable:
            continue

        poly_xyz = [[float(p[0]), float(p[1]), float(z)] for p, z in zip(free_poses, free_zs)]
        poly_uv = project_world_points(poly_xyz, k_arr, T, D=d_arr, z_near=0.18, img_shape=(h, w))

        interact_uv: list[list[int]] = []
        interact_goal: list[float] | None = None
        if interactable and hit_idx is not None:
            s_hit = poses[hit_idx][3]
            ext_limit = min(max_range_m + 0.85, s_hit + 0.85)
            if shape == "s_curve" and s_pair is not None:
                ext_poses = _sample_scurve_points(rx, ry, yaw, s_pair[0], s_pair[1], ext_limit, step_m, split_m=split_m)
                ext_zs = [float(ground_z)] * len(ext_poses)
            elif shape == "external":
                ext_poses, ext_zs = poses, pose_zs
            else:
                ext_poses = _sample_arc_points(rx, ry, yaw, kappa, ext_limit, step_m)
                ext_zs = [float(ground_z)] * len(ext_poses)
            cont_xyz = [
                [float(p[0]), float(p[1]), float(z)]
                for p, z in zip(ext_poses, ext_zs)
                if p[3] >= max(0.0, s_hit - step_m)
            ]
            if len(cont_xyz) >= 2:
                cont_uv = project_world_points(cont_xyz, k_arr, T, D=d_arr, z_near=0.18, img_shape=(h, w))
                interact_uv = [[u, v] for u, v in cont_uv]
            for p in ext_poses:
                if p[3] >= s_hit + 0.55:
                    interact_goal = [float(p[0]), float(p[1])]
                    break
            if interact_goal is None and ext_poses:
                interact_goal = [float(ext_poses[-1][0]), float(ext_poses[-1][1])]

        if not poly_uv and not interact_uv:
            continue

        anchor_pool = poly_uv if poly_uv else [(uv[0], uv[1]) for uv in interact_uv]
        in_frame = [uv for uv in anchor_pool if 16 <= uv[0] <= w - 16 and 28 <= uv[1] <= h - 16]
        if in_frame:
            au, av = in_frame[-1]
        else:
            lu, lv = anchor_pool[-1]
            au = max(16, min(w - 16, int(lu)))
            av = max(28, min(h - 16, int(lv)))

        # Never place an unobstructed goal past a detected obstacle; keep push target separate.
        gx, gy, goal_yaw, _ = free_poses[-1]
        rel_deg = math.degrees(math.atan2(math.sin(goal_yaw - yaw), math.cos(goal_yaw - yaw)))
        taboo_pen = float(taboo_penalty_fn(gx, gy)) if callable(taboo_penalty_fn) else 0.0
        if callable(branch_visit_fn):
            raw_v, raw_dead = branch_visit_fn(goal_yaw)
            visits, dead_end = int(raw_v), bool(raw_dead)
        else:
            visits, dead_end = 0, False

        if dead_end or taboo_pen < -0.05:
            mode = "blocked"
        elif interactable:
            mode = "interact"
        elif visits > 0:
            mode = "visited"
        else:
            mode = "free"

        # Gate execution on occlusion and contiguous verified-free prefix without waiving distant occluded approaches.
        approach_ok = (verified_free_m >= 0.30) or (hit_idx is not None and poses[hit_idx][3] <= 0.90)
        executable = (
            mode != "blocked"
            and (not blocked or interactable or arc_len >= 0.55)
            and (occ_ratio < 0.65 or (interactable and approach_ok))
            and (verified_free_m >= 0.45 or (interactable and approach_ok))
        )
        turn_cost = _integrated_turn(free_poses)
        delta_goal = (d_start_goal - math.hypot(goal_xy[0] - gx, goal_xy[1] - gy)) if goal_xy is not None else 0.0
        int_cost = 0.45 if interactable else 0.0
        eff_clear: float | None = float(min_clear) if math.isfinite(min_clear) else None
        score = (
            0.5 * delta_goal
            + arc_len
            - 0.25 * turn_cost
            + 2.5 * taboo_pen
            - 0.65 * min(visits, 4)
            - (3.0 if dead_end else 0.0)
            - 0.60 * unknown_ratio
            - int_cost
        )
        cand = CandidateTrajectory(
            marker=0,
            mode=mode,
            curvature=kappa,
            arc_length_m=arc_len,
            clearance_m=eff_clear,
            goal_xy=[gx, gy],
            goal_z=float(robot_z),
            goal_yaw=goal_yaw,
            bearing_deg=rel_deg,
            u=int(au),
            v=int(av),
            polyline_xyz=poly_xyz,
            polyline_uv=[[u, v] for u, v in poly_uv],
            interact_uv=interact_uv,
            taboo_penalty=taboo_pen,
            branch_visits=visits,
            dead_end=dead_end,
            interactable=interactable,
            blocked_by_obstacle=blocked,
            shape=shape,
            interact_goal_xy=interact_goal,
            turn_cost=turn_cost,
            unknown_ratio=unknown_ratio,
            occluded_ratio=occ_ratio,
            out_of_fov_ratio=oof_ratio,
            verified_free_m=verified_free_m,
            executable=executable,
        )
        raw_cands.append((cand, score))

    kept = [(c, sc) for c, sc in raw_cands if c.arc_length_m >= 0.55 or c.interactable]
    if not kept:
        kept = raw_cands
    if not include_blocked:
        kept = [(c, sc) for c, sc in kept if c.mode != "blocked"]
    kept.sort(key=lambda item: (item[0].mode != "blocked", item[1]), reverse=True)
    if max_candidates is not None and int(max_candidates) > 0:
        kept = kept[: int(max_candidates)]
    out: list[dict[str, Any]] = []
    for idx, (cand, _) in enumerate(kept, start=1):
        cand.marker = idx
        out.append(cand.to_dict())
    return out


def _resample_path(
    path_xyz: Sequence[Sequence[float]],
    max_dist_m: float,
    ground_z: float,
    step_m: float = 0.20,
) -> list[np.ndarray]:
    pts: list[np.ndarray] = []
    for raw in path_xyz:
        if len(raw) < 2:
            continue
        x = float(raw[0])
        y = float(raw[1])
        z = float(raw[2]) if len(raw) >= 3 else float(ground_z)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        p = np.array([x, y, z], dtype=np.float64)
        if not pts or float(np.linalg.norm(p[:2] - pts[-1][:2])) > 1e-4:
            pts.append(p)
    if len(pts) < 2:
        return []

    sampled: list[np.ndarray] = [pts[0]]
    acc = 0.0
    max_d = max(step_m, float(max_dist_m))
    for i in range(len(pts) - 1):
        p0, p1 = pts[i], pts[i + 1]
        seg_len = float(np.linalg.norm(p1[:2] - p0[:2]))
        if seg_len < 1e-5:
            continue
        remain = max_d - acc
        if remain <= 1e-6:
            break
        n_sub = max(1, int(math.ceil(min(seg_len, remain) / step_m)))
        for k in range(1, n_sub + 1):
            d_sub = min(seg_len, remain) * (k / n_sub)
            sampled.append(p0 + (p1 - p0) * (d_sub / seg_len))
        acc += min(seg_len, remain)
        if acc >= max_d - 1e-6:
            break
    return sampled


def _draw_dashed_line(
    canvas: np.ndarray,
    uvs: Sequence[Sequence[int]],
    color_bgr: tuple[int, int, int],
    thickness: int = 3,
) -> None:
    for i in range(0, len(uvs) - 1, 2):
        p0 = (int(uvs[i][0]), int(uvs[i][1]))
        p1 = (int(uvs[i + 1][0]), int(uvs[i + 1][1]))
        cv2.line(canvas, p0, p1, color_bgr, thickness, cv2.LINE_AA)


def draw_execution_corridor(
    bgr: np.ndarray,
    path_xyz: Sequence[Sequence[float]],
    K: np.ndarray,
    cam_to_world: np.ndarray,
    *,
    D: Sequence[float] | np.ndarray | None = None,
    ground_z: float = 0.02,
    half_width_m: float = 0.28,
    max_dist_m: float = 4.2,
    color_bgr: tuple[int, int, int] = (235, 195, 45),
) -> np.ndarray:
    """Project a ground-hugging future execution corridor onto a BGR frame."""
    canvas = bgr.copy()
    if canvas.size == 0 or not path_xyz:
        return canvas
    k_arr = np.asarray(K, dtype=np.float64)
    T = np.asarray(cam_to_world, dtype=np.float64)
    if k_arr.shape != (3, 3) or T.shape != (4, 4) or not np.isfinite(k_arr).all() or not np.isfinite(T).all():
        return canvas
    try:
        d_arr = _parse_distortion(D)
    except (ValueError, TypeError):
        return canvas

    sampled = _resample_path(path_xyz, max_dist_m, ground_z, step_m=0.20)
    if len(sampled) < 2:
        return canvas

    hw = max(0.05, float(half_width_m))
    left_w: list[np.ndarray] = []
    right_w: list[np.ndarray] = []
    for i, pt in enumerate(sampled):
        if i == 0:
            tan = sampled[1][:2] - pt[:2]
        elif i == len(sampled) - 1:
            tan = pt[:2] - sampled[i - 1][:2]
        else:
            tan = sampled[i + 1][:2] - sampled[i - 1][:2]
        norm = max(1e-6, float(np.linalg.norm(tan)))
        normal = np.array([-tan[1] / norm, tan[0] / norm, 0.0], dtype=np.float64)
        left_w.append(pt + normal * hw)
        right_w.append(pt - normal * hw)

    # Clip left/right edges together in camera frame so the corridor ribbon never twists near z_near.
    z_near = 0.20
    rot, trans = T[:3, :3], T[:3, 3]
    vis_l: list[np.ndarray] = []
    vis_r: list[np.ndarray] = []
    vis_c: list[np.ndarray] = []
    for i in range(len(sampled) - 1):
        lc0, lc1 = (left_w[i] - trans) @ rot, (left_w[i + 1] - trans) @ rot
        rc0, rc1 = (right_w[i] - trans) @ rot, (right_w[i + 1] - trans) @ rot
        cc0, cc1 = (sampled[i] - trans) @ rot, (sampled[i + 1] - trans) @ rot
        m0 = min(float(lc0[2]), float(rc0[2]))
        m1 = min(float(lc1[2]), float(rc1[2]))
        if m0 <= z_near and m1 <= z_near:
            if vis_c:
                break
            continue
        if m0 <= z_near and m1 > z_near:
            t = max(0.0, min(1.0, (z_near - m0) / max(1e-9, m1 - m0)))
            vis_l.append(lc0 + t * (lc1 - lc0))
            vis_r.append(rc0 + t * (rc1 - rc0))
            vis_c.append(cc0 + t * (cc1 - cc0))
            vis_l.append(lc1)
            vis_r.append(rc1)
            vis_c.append(cc1)
        elif m0 > z_near and m1 <= z_near:
            t = max(0.0, min(1.0, (z_near - m0) / max(1e-9, m1 - m0)))
            if not vis_c:
                vis_l.append(lc0)
                vis_r.append(rc0)
                vis_c.append(cc0)
            vis_l.append(lc0 + t * (lc1 - lc0))
            vis_r.append(rc0 + t * (rc1 - rc0))
            vis_c.append(cc0 + t * (cc1 - cc0))
            break
        else:
            if not vis_c:
                vis_l.append(lc0)
                vis_r.append(rc0)
                vis_c.append(cc0)
            vis_l.append(lc1)
            vis_r.append(rc1)
            vis_c.append(cc1)

    if len(vis_c) < 2:
        return canvas

    h, w = canvas.shape[:2]
    left_uv = _project_cam_pts(np.stack(vis_l, axis=0), k_arr, d_arr, (h, w))
    right_uv = _project_cam_pts(np.stack(vis_r, axis=0), k_arr, d_arr, (h, w))
    center_uv = _project_cam_pts(np.stack(vis_c, axis=0), k_arr, d_arr, (h, w))

    if len(left_uv) >= 2 and len(right_uv) >= 2:
        poly = np.array(left_uv + list(reversed(right_uv)), dtype=np.int32)
        overlay = canvas.copy()
        cv2.fillPoly(overlay, [poly], color_bgr)
        cv2.addWeighted(overlay, 0.26, canvas, 0.74, 0.0, canvas)
        edge_col = (min(255, color_bgr[0] + 20), min(255, color_bgr[1] + 40), min(255, color_bgr[2] + 40))
        cv2.polylines(canvas, [np.array(left_uv, dtype=np.int32)], False, edge_col, 2, cv2.LINE_AA)
        cv2.polylines(canvas, [np.array(right_uv, dtype=np.int32)], False, edge_col, 2, cv2.LINE_AA)

    if len(center_uv) >= 2:
        cv2.polylines(canvas, [np.array(center_uv, dtype=np.int32)], False, (255, 245, 210), 2, cv2.LINE_AA)
        step = max(1, len(center_uv) // 3)
        for idx in range(step, len(center_uv), step):
            p0 = center_uv[max(0, idx - 1)]
            p1 = center_uv[idx]
            if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) >= 8.0:
                cv2.arrowedLine(canvas, p0, p1, (255, 250, 225), 2, cv2.LINE_AA, tipLength=0.45)
    return canvas


def annotate_scout_frame(
    bgr: np.ndarray,
    points: Sequence[Mapping[str, Any]],
    *,
    extra_boxes: Sequence[Mapping[str, Any]] = (),
    corridor_xyz: Sequence[Sequence[float]] | None = None,
    K: np.ndarray | None = None,
    cam_to_world: np.ndarray | None = None,
    D: Sequence[float] | np.ndarray | None = None,
    ground_z: float = 0.02,
    corridor_half_width_m: float = 0.28,
    show_trajectories: bool = True,
) -> np.ndarray:
    """Draw ground trajectories, optional execution corridor, boxes, and numbered badges."""
    if corridor_xyz and K is not None and cam_to_world is not None:
        canvas = draw_execution_corridor(
            bgr,
            corridor_xyz,
            K,
            cam_to_world,
            D=D,
            ground_z=ground_z,
            half_width_m=corridor_half_width_m,
        )
    else:
        canvas = bgr.copy()

    for box in extra_boxes:
        bbox = box.get("bbox_px") or box.get("bbox")
        if not (isinstance(bbox, Sequence) and len(bbox) == 4):
            continue
        x0, y0, x1, y1 = (int(v) for v in bbox)
        cv2.rectangle(canvas, (x0, y0), (x1, y1), (40, 200, 255), 2)
        lbl = str(box.get("label") or "")
        if lbl:
            cv2.putText(canvas, lbl[:24], (x0, max(14, y0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 200, 255), 1, cv2.LINE_AA)

    img_shape = canvas.shape[:2]
    # Draw ground ribbons first so numbered badges stay legible on top.
    styled: list[tuple[Mapping[str, Any], tuple[int, int, int], str]] = []
    for pt in points:
        dead_end = bool(pt.get("dead_end", False))
        taboo_pen = float(pt.get("taboo_penalty", 0.0) or 0.0)
        visits = int(pt.get("branch_visits", 0) or 0)
        interact = pt.get("mode") == "interact" or bool(pt.get("interactable", False))
        if dead_end or taboo_pen < -0.05:
            fill_bgr = (45, 55, 225)
            status = " DEAD" if dead_end else " TABOO"
        elif interact:
            fill_bgr = (25, 145, 250)
            status = " PUSH"
        elif visits > 0:
            fill_bgr = (30, 175, 245)
            status = f" v{visits}"
        else:
            fill_bgr = (24, 185, 68)
            status = ""
        styled.append((pt, fill_bgr, status))

        if not show_trajectories:
            continue
        uv = pt.get("polyline_uv")
        if (not uv or len(uv) < 2) and pt.get("polyline_xyz") and K is not None and cam_to_world is not None:
            uv = project_world_points(pt["polyline_xyz"], K, cam_to_world, D=D, img_shape=img_shape)
        if uv and len(uv) >= 2:
            arr = np.array([[int(p[0]), int(p[1])] for p in uv], dtype=np.int32)
            overlay = canvas.copy()
            cv2.polylines(overlay, [arr], False, fill_bgr, 10, cv2.LINE_AA)
            cv2.addWeighted(overlay, 0.32, canvas, 0.68, 0.0, canvas)
            cv2.polylines(canvas, [arr], False, fill_bgr, 3, cv2.LINE_AA)
            p_prev = (int(arr[-2, 0]), int(arr[-2, 1]))
            p_end = (int(arr[-1, 0]), int(arr[-1, 1]))
            if math.hypot(p_end[0] - p_prev[0], p_end[1] - p_prev[1]) >= 8.0:
                cv2.arrowedLine(canvas, p_prev, p_end, fill_bgr, 2, cv2.LINE_AA, tipLength=0.35)
        interact_uv = pt.get("interact_uv")
        if interact_uv and len(interact_uv) >= 2:
            _draw_dashed_line(canvas, interact_uv, (25, 145, 250), thickness=3)

    placed_tags: list[tuple[int, int]] = []
    for pt, fill_bgr, status in styled:
        px, py = int(pt.get("u", 0)), int(pt.get("v", 0))
        marker = str(pt.get("marker", "?"))
        arc_m = pt.get("arc_length_m")
        base_tag = f"#{marker}" if arc_m is None else f"#{marker} {float(arc_m):.1f}m"
        tag = f"{base_tag}{status}"
        cv2.circle(canvas, (px, py), 10, fill_bgr, -1)
        cv2.circle(canvas, (px, py), 11, (255, 255, 255), 1)
        cv2.putText(canvas, marker, (px - 4, py + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        if all(math.hypot(px - tx, py - ty) >= 26.0 for tx, ty in placed_tags):
            cv2.putText(canvas, tag, (max(4, px - 20), max(15, py - 14)), cv2.FONT_HERSHEY_SIMPLEX, 0.36, fill_bgr, 1, cv2.LINE_AA)
            placed_tags.append((px, py))
    return canvas


@dataclass(slots=True)
class ScoutPacket:
    """Output of one Look/Act decoupling step."""

    should_think: bool
    reason: str
    step_count: int
    markers: list[dict[str, Any]]
    annotated_bgr: np.ndarray | None
    elapsed_since_think_s: float
    min_clearance_m: float | None = None
    ts: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "should_think": bool(self.should_think),
            "reason": self.reason,
            "step_count": int(self.step_count),
            "marker_count": len(self.markers),
            "markers": list(self.markers),
            "elapsed_since_think_s": round(float(self.elapsed_since_think_s), 2),
            "min_clearance_m": self.min_clearance_m,
        }


class LocalNavigationScout:
    """ScoutNav-style Look/Act controller separating cheap execution from VLM thinking."""

    def __init__(
        self,
        *,
        min_think_interval_s: float = 2.0,
        max_think_interval_s: float = 12.0,
        caution_clearance_m: float = 1.05,
        progress_thresh_m: float = 0.25,
        stall_steps: int = 4,
    ) -> None:
        self._min_think_s = max(0.2, float(min_think_interval_s))
        self._max_think_s = max(self._min_think_s, float(max_think_interval_s))
        self._caution_m = max(0.4, float(caution_clearance_m))
        self._progress_m = max(0.05, float(progress_thresh_m))
        self._stall_steps = max(2, int(stall_steps))
        self.reset()

    def reset(self, *, clear_markers: bool = True) -> None:
        self._steps = 0
        self._think_calls = 0
        self._last_think_ts = -1e18
        self._anchor_xy: tuple[float, float] | None = None
        self._stall_count = 0
        if clear_markers or not hasattr(self, "last_markers"):
            self.last_markers: list[dict[str, Any]] = []
            self.last_marker_ts: float = 0.0

    def commit_markers(self, markers: Sequence[Mapping[str, Any]], *, ts: float | None = None) -> None:
        """Bind resolve_marker() and last_marker_ts to the exact markers shown to the model."""
        self.last_markers = [dict(m) for m in markers]
        if ts is not None and math.isfinite(float(ts)):
            self.last_marker_ts = float(ts)

    def resolve_marker(self, marker_id: int) -> dict[str, Any] | None:
        """Resolve a numbered navigable anchor (#1..#N) from the latest Scout observation."""
        if isinstance(marker_id, bool):
            return None
        try:
            mid = int(marker_id)
        except (TypeError, ValueError):
            return None
        for m in self.last_markers:
            if m.get("marker") == mid:
                return dict(m)
        return None

    def observe(
        self,
        bgr: np.ndarray | None,
        depth: np.ndarray | None,
        K: np.ndarray | None,
        cam_to_world: np.ndarray | None,
        *,
        robot_xy: tuple[float, float],
        robot_z: float = 0.0,
        ts: float,
        critic_alerts: Sequence[Any] = (),
        annotate: bool = True,
        commit_markers: bool = True,
        D: Sequence[float] | np.ndarray | None = None,
        extra_boxes: Sequence[Mapping[str, Any]] = (),
        taboo_penalty_fn: Callable[[float, float], float] | None = None,
        branch_visit_fn: Callable[[float], tuple[int, bool]] | None = None,
        use_trajectories: bool = False,
        robot_yaw: float | None = None,
        ground_z: float = 0.02,
        occ_grid: np.ndarray | None = None,
        occ_origin_xy: tuple[float, float] = (0.0, 0.0),
        occ_res_m: float = 0.20,
        corridor_xyz: Sequence[Sequence[float]] | None = None,
        interactable_fn: Callable[[float, float], bool] | None = None,
    ) -> ScoutPacket:
        """Evaluate whether heavy planning/VLM reasoning is warranted on this frame."""
        now_ts = float(ts)
        self._steps += 1
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        if self._anchor_xy is None:
            self._anchor_xy = (rx, ry)
            self._stall_count = 0
        else:
            if math.hypot(rx - self._anchor_xy[0], ry - self._anchor_xy[1]) >= self._progress_m:
                self._anchor_xy = (rx, ry)
                self._stall_count = 0
            else:
                self._stall_count += 1

        markers: list[dict[str, Any]] = []
        raw_clear: float | None = None
        if depth is not None and K is not None and cam_to_world is not None:
            if use_trajectories:
                markers = extract_navigable_trajectories(
                    depth,
                    K,
                    cam_to_world,
                    robot_xy=(rx, ry),
                    robot_yaw=robot_yaw,
                    robot_z=robot_z,
                    ground_z=ground_z,
                    D=D,
                    occ_grid=occ_grid,
                    occ_origin_xy=occ_origin_xy,
                    occ_res_m=occ_res_m,
                    taboo_penalty_fn=taboo_penalty_fn,
                    branch_visit_fn=branch_visit_fn,
                    interactable_fn=interactable_fn,
                )
            else:
                markers = extract_navigable_points(
                    depth,
                    K,
                    cam_to_world,
                    robot_z=robot_z,
                    D=D,
                    taboo_penalty_fn=taboo_penalty_fn,
                    branch_visit_fn=branch_visit_fn,
                )
            raw_clear = _front_min_clearance(depth, K, cam_to_world, robot_z=robot_z, D=D)

        marker_clear = min((float(m["clearance_m"]) for m in markers), default=None) if markers else None
        if raw_clear is not None and marker_clear is not None:
            min_clear: float | None = min(raw_clear, marker_clear)
        else:
            min_clear = raw_clear if raw_clear is not None else marker_clear
        elapsed = now_ts - self._last_think_ts if self._last_think_ts > -1e17 else 999.0

        all_revisited = len(markers) >= 2 and all(
            int(m.get("branch_visits", 0)) >= 2 or bool(m.get("dead_end")) for m in markers
        )
        reason = "cruise_follow_plan"
        should_think = False
        if self._steps == 1:
            should_think, reason = True, "initial_orientation"
        elif critic_alerts:
            should_think, reason = True, "critic_alert"
        elif all_revisited and elapsed >= self._min_think_s:
            should_think, reason = True, "loop_detected"
        elif self._stall_count >= self._stall_steps and elapsed >= self._min_think_s:
            should_think, reason = True, "progress_stall"
        elif min_clear is not None and min_clear < self._caution_m and elapsed >= self._min_think_s:
            should_think, reason = True, "tight_clearance"
        elif len(markers) >= 3 and elapsed >= max(self._min_think_s, 3.0):
            bearings = [float(m["bearing_deg"]) for m in markers]
            if max(bearings) - min(bearings) >= 42.0:
                should_think, reason = True, "junction_branch"
        elif elapsed >= self._max_think_s:
            should_think, reason = True, "periodic_heartbeat"

        annotated = None
        if should_think:
            self._think_calls += 1
            self._last_think_ts = now_ts
            if commit_markers:
                self.commit_markers(markers, ts=now_ts)
            if annotate and bgr is not None and getattr(bgr, "size", 0) > 0:
                annotated = annotate_scout_frame(
                    bgr,
                    markers,
                    extra_boxes=extra_boxes,
                    K=K,
                    cam_to_world=cam_to_world,
                    D=D,
                    ground_z=ground_z,
                )
        elif (
            annotate
            and corridor_xyz
            and bgr is not None
            and getattr(bgr, "size", 0) > 0
            and K is not None
            and cam_to_world is not None
        ):
            annotated = draw_execution_corridor(
                bgr,
                corridor_xyz,
                K,
                cam_to_world,
                D=D,
                ground_z=ground_z,
            )

        return ScoutPacket(
            should_think=should_think,
            reason=reason,
            step_count=self._steps,
            markers=markers,
            annotated_bgr=annotated,
            elapsed_since_think_s=elapsed,
            min_clearance_m=min_clear,
            ts=now_ts,
        )

    def stats(self) -> dict[str, Any]:
        act = max(0, self._steps - self._think_calls)
        ratio = (act / self._steps) if self._steps > 0 else 0.0
        return {
            "steps": int(self._steps),
            "think_calls": int(self._think_calls),
            "act_ticks": int(act),
            "think_skip_ratio": round(ratio, 3),
        }


class AgentNavTracker:
    """Compact AgentNav loop/dead-end tracker and bounded decision-history ledger."""

    def __init__(self, *, cell_size_m: float = 2.0, max_history: int = 8) -> None:
        self._cell_m = max(0.5, float(cell_size_m))
        self._max_history = max(2, int(max_history))
        self.reset()

    def reset(self) -> None:
        self._branch_visits: dict[tuple[tuple[int, int], int], int] = {}
        self._dead_ends: set[tuple[tuple[int, int], int]] = set()
        self._recent_moves: deque[tuple[tuple[int, int], tuple[int, int], tuple[tuple[int, int], int]]] = deque(maxlen=6)
        self._history: deque[str] = deque(maxlen=self._max_history)
        self._cell_warnings: dict[tuple[int, int], str] = {}

    def _cell(self, xy: tuple[float, float]) -> tuple[int, int]:
        return (int(round(float(xy[0]) / self._cell_m)), int(round(float(xy[1]) / self._cell_m)))

    @staticmethod
    def _octant(yaw_rad: float) -> int:
        return int(round((float(yaw_rad) % (2.0 * math.pi)) / (math.pi / 4.0))) % 8

    @staticmethod
    def _fmt_warning(cell: tuple[int, int], visits: int, dead_end: bool, loop_level: int) -> str:
        if loop_level >= 2:
            why = "dead-end" if dead_end else f"repeated branch x{visits}"
            return (
                f"[LOOP_CRITICAL] Cell {cell} hit {why}; "
                "use backtrack_to_node or choose an unvisited green #marker."
            )
        if loop_level == 1:
            return f"[LOOP_WARNING] Branch at cell {cell} visited {visits}x; prefer an alternative #marker."
        return ""

    def branch_state(self, robot_xy: tuple[float, float], goal_yaw_rad: float) -> tuple[int, bool]:
        """Return `(visits, dead_end)` for the discretized `(cell, 45deg octant)` heading."""
        key = (self._cell(robot_xy), self._octant(goal_yaw_rad))
        return int(self._branch_visits.get(key, 0)), (key in self._dead_ends)

    def record_step(
        self,
        from_xy: tuple[float, float],
        to_xy: tuple[float, float] | None,
        *,
        tool: str,
        label: str = "",
        yaw_rad: float | None = None,
        ok: bool = True,
        blocked: bool = False,
        step: int = 0,
    ) -> dict[str, Any]:
        """Record one navigation decision, detecting dead ends, reversals, and branch loops."""
        from_cell = self._cell(from_xy)
        to_cell = self._cell(to_xy) if to_xy is not None else None
        if yaw_rad is not None and math.isfinite(float(yaw_rad)):
            eff_yaw = float(yaw_rad)
        elif to_xy is not None and math.hypot(to_xy[0] - from_xy[0], to_xy[1] - from_xy[1]) > 1e-6:
            eff_yaw = math.atan2(to_xy[1] - from_xy[1], to_xy[0] - from_xy[0])
        else:
            eff_yaw = 0.0
        octant = self._octant(eff_yaw)
        key = (from_cell, octant)
        visits = self._branch_visits.get(key, 0) + 1
        self._branch_visits[key] = visits

        reversal = False
        if self._recent_moves and to_cell is not None:
            pf, pt, prev_key = self._recent_moves[-1]
            if to_cell == pf and from_cell == pt and pf != pt:
                reversal = True
                self._dead_ends.add(prev_key)
                if tool != "backtrack_to_node":
                    self._dead_ends.add(key)
        if blocked:
            self._dead_ends.add(key)
        if to_cell is not None and to_cell != from_cell:
            self._recent_moves.append((from_cell, to_cell, key))

        dead_end = key in self._dead_ends
        loop_level = 2 if (dead_end or visits >= 3 or reversal) else (1 if visits >= 2 else 0)
        warning = self._fmt_warning(from_cell, visits, dead_end, loop_level)
        if warning:
            self._cell_warnings[from_cell] = warning
            if to_cell is not None and reversal:
                self._cell_warnings[to_cell] = warning

        tag = "DEAD" if blocked else ("OK" if ok else "FAIL")
        desc = str(label or "").strip()[:16] or (f"({to_xy[0]:.1f},{to_xy[1]:.1f})" if to_xy is not None else f"o{octant}")
        self._history.append(f"s{int(step)}:{tool}({desc})[{tag}]")
        return {"visits": visits, "dead_end": dead_end, "loop_level": loop_level, "warning": warning}

    def history_block(self, max_items: int = 5) -> str:
        """Render a compact `[DECISION_HISTORY]` prompt line (<= 260 chars)."""
        if not self._history:
            return ""
        items = list(self._history)[-max(1, int(max_items)) :]
        return ("[DECISION_HISTORY] " + "; ".join(items))[:260]

    def loop_warning(self, robot_xy: tuple[float, float]) -> str:
        """Return any active `[LOOP_WARNING]` / `[LOOP_CRITICAL]` notice for `robot_xy`'s cell."""
        cell = self._cell(robot_xy)
        max_visits = max((v for (c, _), v in self._branch_visits.items() if c == cell), default=0)
        has_dead = any(c == cell for c, _ in self._dead_ends)
        if has_dead or max_visits >= 3:
            return self._fmt_warning(cell, max_visits, has_dead, 2)
        if cell in self._cell_warnings:
            return self._cell_warnings[cell]
        if max_visits >= 2:
            return self._fmt_warning(cell, max_visits, False, 1)
        return ""
