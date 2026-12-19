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


def annotate_scout_frame(
    bgr: np.ndarray,
    points: Sequence[Mapping[str, Any]],
    *,
    extra_boxes: Sequence[Mapping[str, Any]] = (),
) -> np.ndarray:
    """Draw color-coded numbered navigable anchors and detection overlays onto a BGR frame."""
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

    for pt in points:
        px, py = int(pt.get("u", 0)), int(pt.get("v", 0))
        marker = str(pt.get("marker", "?"))
        clear_m = pt.get("clearance_m")
        dead_end = bool(pt.get("dead_end", False))
        taboo_pen = float(pt.get("taboo_penalty", 0.0) or 0.0)
        visits = int(pt.get("branch_visits", 0) or 0)
        if dead_end or taboo_pen < -0.05:
            fill_bgr = (45, 55, 225)
            status = " DEAD" if dead_end else " TABOO"
        elif visits > 0:
            fill_bgr = (30, 175, 245)
            status = f" v{visits}"
        else:
            fill_bgr = (24, 185, 68)
            status = ""
        base_tag = f"#{marker}" if clear_m is None else f"#{marker} {float(clear_m):.1f}m"
        tag = f"{base_tag}{status}"
        cv2.circle(canvas, (px, py), 12, fill_bgr, -1)
        cv2.circle(canvas, (px, py), 13, (255, 255, 255), 2)
        cv2.putText(canvas, marker, (px - 5, py + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(canvas, tag, (max(4, px - 22), max(16, py - 18)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, fill_bgr, 1, cv2.LINE_AA)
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
                annotated = annotate_scout_frame(bgr, markers, extra_boxes=extra_boxes)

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
