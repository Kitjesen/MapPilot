"""Thin loader and pure-Python fallback shims for semantic navigation Rust kernels."""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_core, load_vision_fn


def _py_project_patch_world_points(
    iu_c: int,
    iv_c: int,
    rad: int,
    depth_f32: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    map_from_camera: np.ndarray,
    min_depth: float = 0.35,
    max_depth: float = 20.0,
    depth_scale: float = 1.0,
) -> np.ndarray:
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return np.empty((0, 3), dtype=np.float64)
    h, w = depth_f32.shape[:2]
    x0_p, x1_p = max(0, iu_c - rad), min(w, iu_c + rad + 1)
    y0_p, y1_p = max(0, iv_c - rad), min(h, iv_c + rad + 1)
    patch = np.asarray(depth_f32[y0_p:y1_p, x0_p:x1_p], dtype=np.float64)
    if depth_scale != 1.0:
        patch = patch * float(depth_scale)
    ys, xs = np.nonzero(np.isfinite(patch) & (patch >= min_depth) & (patch <= max_depth))
    if ys.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    ds = patch[ys, xs]
    px = (xs.astype(np.float64) + float(x0_p) - float(cx)) * ds / float(fx)
    py = (ys.astype(np.float64) + float(y0_p) - float(cy)) * ds / float(fy)
    cam_pts = np.column_stack((px, py, ds, np.ones_like(ds)))
    return (cam_pts @ mat.T)[:, :3]


def _py_project_visual_point_coords(
    u_norm: float,
    v_norm: float,
    depth_f32: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    map_from_camera: np.ndarray,
    min_depth: float = 0.35,
    max_depth: float = 20.0,
    min_z: float | None = None,
    max_z: float | None = None,
    max_depth_iqr_m: float | None = 0.85,
    depth_scale: float = 1.0,
) -> tuple[tuple[float, float, float], tuple[int, int, int, int]] | None:
    if depth_f32 is None or depth_f32.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return None
    h, w = depth_f32.shape[:2]
    u = float(np.clip(u_norm, 0.0, 1000.0)) * 0.001 * (w - 1)
    v = float(np.clip(v_norm, 0.0, 1000.0)) * 0.001 * (h - 1)
    iu, iv = int(round(u)), int(round(v))

    world_pts = np.empty((0, 3), dtype=np.float64)
    for rad in (8, 18):
        patch_area = max(
            1,
            (min(w, iu + rad + 1) - max(0, iu - rad))
            * (min(h, iv + rad + 1) - max(0, iv - rad)),
        )
        pts = _py_project_patch_world_points(iu, iv, rad, depth_f32, fx, fy, cx, cy, mat, min_depth, max_depth, depth_scale)
        if pts.shape[0] >= 5 and (pts.shape[0] / patch_area) >= 0.05:
            world_pts = pts
            break
    if world_pts.shape[0] == 0:
        return None

    elevated = world_pts[(world_pts[:, 2] >= 0.22) & (world_pts[:, 2] <= 2.5)]
    need_up = elevated.shape[0] < 3 or (min_z is not None and float(np.median(elevated[:, 2])) < 0.45)
    if need_up and iv > 12:
        base_dist = float(np.median(np.linalg.norm(world_pts - mat[:3, 3], axis=1)))
        for dy in (16, 36):
            if iv <= dy // 2:
                continue
            up_pts = _py_project_patch_world_points(
                iu, max(0, iv - dy), 12, depth_f32, fx, fy, cx, cy, mat, min_depth, max_depth, depth_scale
            )
            if up_pts.shape[0] == 0:
                continue
            up_dists = np.linalg.norm(up_pts - mat[:3, 3], axis=1)
            up_elevated = up_pts[
                (up_pts[:, 2] >= 0.22) & (up_pts[:, 2] <= 2.5) & (np.abs(up_dists - base_dist) <= 4.0)
            ]
            if up_elevated.shape[0] >= 5 and (elevated.shape[0] < 3 or float(np.median(up_elevated[:, 2])) >= 0.45):
                elevated = up_elevated
                if float(np.median(elevated[:, 2])) >= 0.45:
                    break
    selected = elevated if elevated.shape[0] >= 3 else world_pts
    if max_depth_iqr_m is not None and selected.shape[0] >= 5:
        iqr_limit = max(0.05, float(max_depth_iqr_m))
        dists = np.linalg.norm(selected - mat[:3, 3], axis=1)
        p15, p25, p75 = np.percentile(dists, [15.0, 25.0, 75.0])
        if (p75 - p25) > iqr_limit:
            fg = dists <= (p15 + iqr_limit)
            if int(np.count_nonzero(fg)) < 5:
                return None
            fg_p25, fg_p75 = np.percentile(dists[fg], [25.0, 75.0])
            if (fg_p75 - fg_p25) > iqr_limit:
                return None
            selected = selected[fg]
    world_pt = np.median(selected, axis=0)
    if not np.isfinite(world_pt).all():
        return None
    if min_z is not None and float(world_pt[2]) < float(min_z):
        return None
    if max_z is not None and float(world_pt[2]) > float(max_z):
        return None
    half_w, half_h = max(48, w // 6), max(48, h // 5)
    bbox = (max(0, iu - half_w), max(0, iv - half_h), min(w, iu + half_w), min(h, iv + half_h))
    if bbox[2] - bbox[0] < 4 or bbox[3] - bbox[1] < 4:
        return None
    return (float(world_pt[0]), float(world_pt[1]), float(world_pt[2])), bbox


def _py_project_bbox_target_coords(
    x0_in: float,
    y0_in: float,
    x1_in: float,
    y1_in: float,
    depth_f32: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    map_from_camera: np.ndarray,
    min_depth: float = 0.35,
    max_depth: float = 20.0,
    min_z: float | None = None,
    max_z: float | None = None,
    depth_scale: float = 1.0,
) -> tuple[tuple[float, float, float], tuple[int, int, int, int]] | None:
    if depth_f32 is None or depth_f32.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None
    mat = np.asarray(map_from_camera, dtype=np.float64)
    if mat.shape != (4, 4) or not np.isfinite(mat).all():
        return None
    h, w = depth_f32.shape[:2]
    x0 = max(0, int(round(float(x0_in))))
    y0 = max(0, int(round(float(y0_in))))
    x1 = min(w, int(round(float(x1_in))))
    y1 = min(h, int(round(float(y1_in))))
    bw, bh = x1 - x0, y1 - y0
    if bw < 4 or bh < 4:
        return None
    ix0 = max(x0, int(round(x0 + 0.15 * bw))) if bw >= 8 else x0
    ix1 = min(x1, int(round(x1 - 0.15 * bw))) if bw >= 8 else x1
    iy0 = max(y0, int(round(y0 + 0.15 * bh))) if bh >= 8 else y0
    iy1 = min(y1, int(round(y1 - 0.15 * bh))) if bh >= 8 else y1
    patch = np.asarray(depth_f32[iy0:iy1, ix0:ix1], dtype=np.float64)
    if depth_scale != 1.0:
        patch = patch * float(depth_scale)
    ys, xs = np.nonzero(np.isfinite(patch) & (patch >= min_depth) & (patch <= max_depth))
    if ys.size == 0:
        return None
    ds = patch[ys, xs]
    px = (xs.astype(np.float64) + float(ix0) - float(cx)) * ds / float(fx)
    py = (ys.astype(np.float64) + float(iy0) - float(cy)) * ds / float(fy)
    cam_pts = np.column_stack((px, py, ds, np.ones_like(ds)))
    world_pts = (cam_pts @ mat.T)[:, :3]
    z_mask = np.ones(world_pts.shape[0], dtype=bool)
    if min_z is not None:
        z_mask &= world_pts[:, 2] >= float(min_z)
    if max_z is not None:
        z_mask &= world_pts[:, 2] <= float(max_z)
    if not np.any(z_mask):
        return None
    world_pts = world_pts[z_mask]
    ds = ds[z_mask]
    selected = world_pts
    if ds.size >= 5:
        p10, p15, p20, p75 = np.percentile(ds, [10.0, 15.0, 20.0, 75.0])
        if (p75 - p20) > 0.70:
            fg_mask = ds <= (p15 + 0.60)
            if int(np.count_nonzero(fg_mask)) >= 5:
                selected = world_pts[fg_mask]
        elif (p75 - p10) > 0.70:
            fg_mask = ds <= (p10 + 0.60)
            min_fg = max(5, (int(ds.size) * 8 + 99) // 100)
            if int(np.count_nonzero(fg_mask)) >= min_fg:
                selected = world_pts[fg_mask]
    world_pt = np.median(selected, axis=0)
    if not np.isfinite(world_pt).all():
        return None
    return (float(world_pt[0]), float(world_pt[1]), float(world_pt[2])), (x0, y0, x1, y1)


def _py_render_topdown_minimap(
    rx: float,
    ry: float,
    ryaw: float,
    cand_xy: np.ndarray,
    cand_labels: list[str],
    views_xyyrf: np.ndarray,
    visited_xy: np.ndarray,
    rejected_xy: np.ndarray,
    demoted_xy: np.ndarray,
    size: int = 320,
    range_m: float = 18.0,
) -> np.ndarray:
    sz = max(160, int(size))
    rng = max(4.0, float(range_m))
    canvas = np.full((sz, sz, 3), 24, dtype=np.uint8)
    cos_y, sin_y = math.cos(ryaw), math.sin(ryaw)
    cx, cy = sz // 2, int(round(sz * 0.58))
    scale = (sz * 0.44) / rng

    def to_px(wx: float, wy: float) -> tuple[int, int]:
        dx, dy = float(wx) - rx, float(wy) - ry
        fwd = dx * cos_y + dy * sin_y
        right = dx * sin_y - dy * cos_y
        return int(round(cx + right * scale)), int(round(cy - fwd * scale))

    v_arr = np.asarray(views_xyyrf, dtype=np.float64).reshape(-1, 5) if len(views_xyyrf) else np.empty((0, 5))
    if len(v_arr) > 0:
        overlay = canvas.copy()
        for vx, vy, vyaw, vrng, vfov in v_arr[-48:]:
            vr = max(1.5, min(14.0, float(vrng)))
            vf = max(0.3, min(math.pi, float(vfov)))
            pts = [to_px(vx, vy)]
            for k in range(5):
                ang = float(vyaw) - 0.5 * vf + vf * (k / 4.0)
                pts.append(to_px(float(vx) + vr * math.cos(ang), float(vy) + vr * math.sin(ang)))
            cv2.fillPoly(overlay, [np.array(pts, dtype=np.int32)], (75, 88, 92))
        cv2.addWeighted(overlay, 0.28, canvas, 0.72, 0.0, dst=canvas)

    for r_m in (5.0, 10.0, 15.0):
        rad = int(round(r_m * scale))
        if 8 < rad < sz:
            cv2.circle(canvas, (cx, cy), rad, (48, 54, 62), 1)
            if cy - rad > 14:
                cv2.putText(canvas, f"{int(r_m)}m", (cx + 4, cy - rad - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (120, 130, 140), 1)

    if len(v_arr) >= 2:
        traj_pts = [to_px(float(r[0]), float(r[1])) for r in v_arr[-48:]]
        cv2.polylines(canvas, [np.array(traj_pts, dtype=np.int32)], False, (190, 140, 60), 1, cv2.LINE_AA)

    for arr_in, mode in ((visited_xy, "v"), (demoted_xy, "d"), (rejected_xy, "r")):
        pts_2d = np.asarray(arr_in, dtype=np.float64).reshape(-1, 2) if len(arr_in) else np.empty((0, 2))
        tail = -12 if mode == "v" else -8
        for gx, gy in pts_2d[tail:]:
            px, py = to_px(gx, gy)
            if mode == "v":
                cv2.circle(canvas, (px, py), 3, (160, 130, 70), -1)
            elif mode == "d":
                cv2.circle(canvas, (px, py), 6, (90, 170, 200), 1, cv2.LINE_AA)
            else:
                cv2.line(canvas, (px - 5, py - 5), (px + 5, py + 5), (60, 60, 235), 2)
                cv2.line(canvas, (px - 5, py + 5), (px + 5, py - 5), (60, 60, 235), 2)

    c_arr = np.asarray(cand_xy, dtype=np.float64).reshape(-1, 2) if len(cand_xy) else np.empty((0, 2))
    for (kx, ky), lbl in zip(c_arr, cand_labels):
        ux, uy = to_px(kx, ky)
        px, py = max(18, min(sz - 18, ux)), max(24, min(sz - 18, uy))
        cv2.circle(canvas, (px, py), 10, (25, 215, 255), -1, cv2.LINE_AA)
        cv2.circle(canvas, (px, py), 11, (20, 20, 20), 1, cv2.LINE_AA)
        cv2.putText(canvas, lbl[:2], (px - 5, py + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (15, 15, 15), 2)

    tri = np.array([[cx, cy - 9], [cx - 6, cy + 6], [cx + 6, cy + 6]], dtype=np.int32)
    cv2.fillConvexPoly(canvas, tri, (80, 235, 110))
    cv2.putText(canvas, "TOP-DOWN (FWD UP)", (6, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (210, 220, 230), 1)
    return canvas


def _py_render_semantic_topdown_map(
    rx: float,
    ry: float,
    ryaw: float,
    cx: float,
    cy: float,
    eff_range: float,
    size_px: int,
    snap_xyyaw: np.ndarray,
    snap_tags: list[str],
    cluster_xy: np.ndarray,
    cluster_tags: list[str],
    lm_xy: np.ndarray,
    lm_is_doorway: np.ndarray,
    lm_bgr: np.ndarray,
    lm_tags: list[str],
    visited_xy: np.ndarray,
    visited_ids: np.ndarray,
    occ_grid: np.ndarray | None = None,
    occ_origin_x: float = 0.0,
    occ_origin_y: float = 0.0,
    occ_res_m: float = 0.20,
    frontier_xy: np.ndarray | None = None,
    rejected_xy: np.ndarray | None = None,
) -> np.ndarray:
    sz = max(256, int(size_px))
    canvas = np.full((sz, sz, 3), 24, dtype=np.uint8)
    half = 0.5 * float(sz)
    scale = (float(sz) * 0.44) / max(1e-6, float(eff_range))

    has_occ = False
    occ_wall_mask = None
    if occ_grid is not None:
        occ = np.asarray(occ_grid)
        if occ.ndim == 2 and occ.shape[0] > 0 and occ.shape[1] > 0 and float(occ_res_m) > 0.0:
            has_occ = True
            inv_res = 1.0 / float(occ_res_m)
            inv_scale = 1.0 / scale
            py_idx = np.arange(sz, dtype=np.float64)[:, None]
            px_idx = np.arange(sz, dtype=np.float64)[None, :]
            ix = np.floor((cx - (py_idx - half) * inv_scale - float(occ_origin_x)) * inv_res).astype(np.int64)
            iy = np.floor((cy - (px_idx - half) * inv_scale - float(occ_origin_y)) * inv_res).astype(np.int64)
            inside = (ix >= 0) & (ix < occ.shape[1]) & (iy >= 0) & (iy < occ.shape[0])
            ix_c = np.clip(ix, 0, occ.shape[1] - 1)
            iy_c = np.clip(iy, 0, occ.shape[0] - 1)
            cells = occ[iy_c, ix_c]
            if np.issubdtype(occ.dtype, np.signedinteger):
                free_m = inside & (cells == 0)
                occ_wall_mask = inside & (cells > 0)
            else:
                free_m = inside & (cells == 1)
                occ_wall_mask = inside & (cells >= 2)
            canvas[free_m] = (50, 58, 68)

    def to_px(wx: float, wy: float) -> tuple[int, int]:
        return int(round(half - (float(wy) - cy) * scale)), int(round(half - (float(wx) - cx) * scale))

    grid_col = (62, 68, 78) if has_occ else (42, 46, 54)
    gx_min = math.floor((cx - eff_range * 1.05) / 2.0) * 2
    gx_max = math.ceil((cx + eff_range * 1.05) / 2.0) * 2
    gy_min = math.floor((cy - eff_range * 1.05) / 2.0) * 2
    gy_max = math.ceil((cy + eff_range * 1.05) / 2.0) * 2
    for wx in range(gx_min, gx_max + 1, 2):
        _, py = to_px(float(wx), cy)
        if 18 <= py <= sz - 18:
            cv2.line(canvas, (0, py), (sz, py), grid_col, 1)
            cv2.putText(canvas, f"x={wx}", (6, py - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (115, 125, 140), 1)
    for wy in range(gy_min, gy_max + 1, 2):
        px, _ = to_px(cx, float(wy))
        if 18 <= px <= sz - 18:
            cv2.line(canvas, (px, 0), (px, sz), grid_col, 1)
            cv2.putText(canvas, f"y={wy}", (px + 3, sz - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (115, 125, 140), 1)

    for tick in (250, 500, 750):
        t = int(round(tick * 0.001 * sz))
        cv2.line(canvas, (t, 0), (t, 10), (150, 165, 185), 1)
        cv2.line(canvas, (sz - 10, t), (sz, t), (150, 165, 185), 1)

    s_arr = np.asarray(snap_xyyaw, dtype=np.float64).reshape(-1, 3) if len(snap_xyyaw) else np.empty((0, 3))
    if len(s_arr) > 0:
        overlay = canvas.copy()
        fov = math.radians(65.0)
        for sx, sy, syaw in s_arr:
            pts = [to_px(sx, sy)]
            for k in range(5):
                ang = float(syaw) - 0.5 * fov + fov * (k / 4.0)
                pts.append(to_px(float(sx) + 3.2 * math.cos(ang), float(sy) + 3.2 * math.sin(ang)))
            cv2.fillPoly(overlay, [np.array(pts, dtype=np.int32)], (78, 92, 98))
        cv2.addWeighted(overlay, 0.25, canvas, 0.75, 0.0, dst=canvas)
        if len(s_arr) >= 2:
            traj = [to_px(r[0], r[1]) for r in s_arr]
            cv2.polylines(canvas, [np.array(traj, dtype=np.int32)], False, (170, 130, 60), 1, cv2.LINE_AA)
        stride = max(1, len(s_arr) // 6)
        for idx, (sx, sy, _) in enumerate(s_arr):
            if idx % stride == 0 or idx == len(s_arr) - 1:
                px, py = to_px(sx, sy)
                if 20 <= px <= sz - 48 and 24 <= py <= sz - 20:
                    cv2.circle(canvas, (px, py), 3, (190, 215, 240), -1)
                    if idx < len(snap_tags):
                        cv2.putText(canvas, snap_tags[idx], (px + 5, py - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (180, 205, 230), 1)

    c_arr = np.asarray(cluster_xy, dtype=np.float64).reshape(-1, 2) if len(cluster_xy) else np.empty((0, 2))
    if len(c_arr) > 0:
        r_over = canvas.copy()
        rad_px = max(24, int(round(2.4 * scale)))
        for (rcx_w, rcy_w), tag in zip(c_arr[:6], cluster_tags[:6]):
            if tag.upper() != "AREA":
                cv2.circle(r_over, to_px(rcx_w, rcy_w), rad_px, (65, 85, 65), -1)
        cv2.addWeighted(r_over, 0.24, canvas, 0.76, 0.0, dst=canvas)
        for (rcx_w, rcy_w), tag in zip(c_arr[:6], cluster_tags[:6]):
            rcx, rcy = to_px(rcx_w, rcy_w)
            if 10 <= rcx <= sz - 60 and 30 <= rcy <= sz - 20:
                cv2.putText(canvas, tag[:12], (rcx - 24, rcy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (165, 240, 175), 1)

    if occ_wall_mask is not None:
        canvas[occ_wall_mask] = (195, 205, 215)

    if frontier_xy is not None and len(frontier_xy):
        f_arr = np.asarray(frontier_xy, dtype=np.float64).reshape(-1, 2)
        for fi, (fx_w, fy_w) in enumerate(f_arr[:24]):
            fx_p, fy_p = to_px(fx_w, fy_w)
            if 12 <= fx_p <= sz - 12 and 24 <= fy_p <= sz - 14:
                cv2.circle(canvas, (fx_p, fy_p), 5, (25, 215, 255), -1, cv2.LINE_AA)
                cv2.circle(canvas, (fx_p, fy_p), 6, (18, 18, 18), 1, cv2.LINE_AA)
                cv2.putText(canvas, f"F{fi}", (fx_p + 7, fy_p + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (25, 215, 255), 1)

    if rejected_xy is not None and len(rejected_xy):
        r_arr = np.asarray(rejected_xy, dtype=np.float64).reshape(-1, 2)
        for rx_w, ry_w in r_arr[:24]:
            rx_p, ry_p = to_px(rx_w, ry_w)
            if 10 <= rx_p <= sz - 10 and 22 <= ry_p <= sz - 10:
                cv2.line(canvas, (rx_p - 5, ry_p - 5), (rx_p + 5, ry_p + 5), (60, 60, 235), 2)
                cv2.line(canvas, (rx_p - 5, ry_p + 5), (rx_p + 5, ry_p - 5), (60, 60, 235), 2)

    l_arr = np.asarray(lm_xy, dtype=np.float64).reshape(-1, 2) if len(lm_xy) else np.empty((0, 2))
    l_cols = np.asarray(lm_bgr, dtype=np.uint8).reshape(-1, 3) if len(lm_bgr) else np.empty((0, 3), dtype=np.uint8)
    for idx in range(min(32, len(l_arr), len(lm_is_doorway), len(l_cols), len(lm_tags))):
        nx, ny = to_px(l_arr[idx, 0], l_arr[idx, 1])
        if not (12 <= nx <= sz - 12 and 24 <= ny <= sz - 14):
            continue
        col = tuple(int(v) for v in l_cols[idx])
        if int(lm_is_doorway[idx]) != 0:
            cv2.drawMarker(canvas, (nx, ny), col, cv2.MARKER_DIAMOND, 10, 2)
        else:
            cv2.circle(canvas, (nx, ny), 5, col, -1, cv2.LINE_AA)
            cv2.circle(canvas, (nx, ny), 6, (18, 18, 18), 1, cv2.LINE_AA)
        cv2.putText(canvas, lm_tags[idx], (nx + 7, ny + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34, col, 1)

    v_arr = np.asarray(visited_xy, dtype=np.float64).reshape(-1, 2) if len(visited_xy) else np.empty((0, 2))
    for idx in range(min(32, len(v_arr), len(visited_ids))):
        vx, vy = to_px(v_arr[idx, 0], v_arr[idx, 1])
        if 12 <= vx <= sz - 28 and 24 <= vy <= sz - 12:
            cv2.circle(canvas, (vx, vy), 4, (255, 195, 95), 1, cv2.LINE_AA)
            cv2.putText(canvas, f"N{int(visited_ids[idx])}", (vx + 5, vy - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (255, 195, 95), 1)

    rpx, rpy = to_px(rx, ry)
    hx, hy = to_px(rx + 0.85 * math.cos(ryaw), ry + 0.85 * math.sin(ryaw))
    cv2.circle(canvas, (rpx, rpy), 7, (60, 235, 90), -1, cv2.LINE_AA)
    cv2.circle(canvas, (rpx, rpy), 8, (18, 22, 18), 1, cv2.LINE_AA)
    cv2.arrowedLine(canvas, (rpx, rpy), (hx, hy), (40, 255, 80), 2, tipLength=0.38)
    cv2.rectangle(canvas, (0, 0), (146, 20), (18, 22, 28), -1)
    cv2.putText(canvas, "N(+X) up | W(+Y) left", (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (230, 238, 245), 1)
    return canvas


def _py_match_landmark_2d(
    node_xy: np.ndarray,
    node_match: np.ndarray,
    qx: float,
    qy: float,
    max_dist: float = 1.2,
) -> int | None:
    xy = np.asarray(node_xy, dtype=np.float64).reshape(-1, 2)
    mask = np.asarray(node_match, dtype=np.uint8).ravel()
    best_idx: int | None = None
    best_d = float(max_dist)
    for i in range(min(len(xy), len(mask))):
        if mask[i] == 0:
            continue
        d = math.hypot(float(xy[i, 0]) - qx, float(xy[i, 1]) - qy)
        if d <= best_d:
            best_d = d
            best_idx = i
    return best_idx


def _py_cluster_room_nodes(
    node_xy: np.ndarray,
    node_confs: np.ndarray,
    node_hits: np.ndarray,
    node_is_doorway: np.ndarray,
    node_room_weights: np.ndarray,
    n_rooms: int,
    anchor_x: float,
    anchor_y: float,
    radius_m: float = 3.5,
) -> list[tuple[int | None, float, float, int, list[int]]]:
    xy = np.asarray(node_xy, dtype=np.float64).reshape(-1, 2)
    confs = np.asarray(node_confs, dtype=np.float64).ravel()
    hits = np.asarray(node_hits, dtype=np.int64).ravel()
    doors = np.asarray(node_is_doorway, dtype=np.uint8).ravel()
    weights = np.asarray(node_room_weights, dtype=np.float64).reshape(-1, max(1, int(n_rooms)))
    n = min(len(xy), len(confs), len(hits), len(doors))
    non_door = [i for i in range(n) if doors[i] == 0]
    ordered = sorted(non_door, key=lambda i: math.hypot(float(xy[i, 0]) - anchor_x, float(xy[i, 1]) - anchor_y))
    groups: list[list[int]] = []
    for idx in ordered:
        nx, ny = float(xy[idx, 0]), float(xy[idx, 1])
        placed = False
        for g in groups:
            gx = sum(float(xy[m, 0]) for m in g) / len(g)
            gy = sum(float(xy[m, 1]) for m in g) / len(g)
            if math.hypot(nx - gx, ny - gy) <= radius_m:
                g.append(idx)
                placed = True
                break
        if not placed:
            groups.append([idx])
    out: list[tuple[int | None, float, float, int, list[int]]] = []
    for g in groups:
        gx = sum(float(xy[m, 0]) for m in g) / len(g)
        gy = sum(float(xy[m, 1]) for m in g) / len(g)
        nearby = [i for i in non_door if math.hypot(float(xy[i, 0]) - gx, float(xy[i, 1]) - gy) <= radius_m]
        nearby.sort(key=lambda i: (int(hits[i]), float(confs[i])), reverse=True)
        best_room: int | None = None
        if n_rooms > 0 and nearby and len(weights) >= n:
            scores = [sum(float(weights[i, r]) * max(0.2, float(confs[i])) for i in nearby) for r in range(n_rooms)]
            r_best = max(range(n_rooms), key=lambda r: scores[r])
            if scores[r_best] > 0.0:
                best_room = r_best
        out.append((best_room, gx, gy, len(g), nearby))
    return out


def _py_nearest_visited_node(
    node_xyz: np.ndarray,
    rx: float,
    ry: float,
    rz: float,
    max_floor_dz: float = 0.6,
) -> tuple[int, float] | None:
    xyz = np.asarray(node_xyz, dtype=np.float64).reshape(-1, 3) if len(node_xyz) else np.empty((0, 3))
    best_idx: int | None = None
    best_d = float("inf")
    for i in range(len(xyz)):
        if abs(rz - float(xyz[i, 2])) > max_floor_dz:
            continue
        d = math.hypot(rx - float(xyz[i, 0]), ry - float(xyz[i, 1]))
        if d < best_d:
            best_d = d
            best_idx = i
    return None if best_idx is None else (best_idx, best_d)


def _py_visited_node_metrics(
    node_xyz: np.ndarray,
    node_path_idx: np.ndarray,
    traj_xy: np.ndarray,
    rx: float,
    ry: float,
    ryaw: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    xyz = np.asarray(node_xyz, dtype=np.float64).reshape(-1, 3) if len(node_xyz) else np.empty((0, 3))
    p_idx = np.asarray(node_path_idx, dtype=np.int64).ravel()
    traj = np.asarray(traj_xy, dtype=np.float64).reshape(-1, 2) if len(traj_xy) else np.empty((0, 2))
    n = min(len(xyz), len(p_idx))
    dists = np.empty(n, dtype=np.float64)
    bearings = np.empty(n, dtype=np.float64)
    walked = np.empty(n, dtype=np.float64)
    m = len(traj)
    for i in range(n):
        dx = float(xyz[i, 0]) - rx
        dy = float(xyz[i, 1]) - ry
        dists[i] = math.hypot(dx, dy)
        bearings[i] = (math.degrees(math.atan2(dy, dx) - ryaw) + 180.0) % 360.0 - 180.0
        start = max(0, min(int(p_idx[i]), m))
        walked[i] = sum(
            math.hypot(float(traj[k + 1, 0] - traj[k, 0]), float(traj[k + 1, 1] - traj[k, 1]))
            for k in range(start, max(start, m - 1))
        )
    return dists, bearings, walked


def _py_cosine_top_k(
    embeddings: Any,
    query: np.ndarray,
    k: int = 5,
    min_score: float = 0.1,
    normalize: bool = False,
    positions_xy: np.ndarray | None = None,
    center_xy: tuple[float, float] | None = None,
    max_radius: float | None = None,
) -> list[tuple[int, float]]:
    if k <= 0:
        return []
    q = np.asarray(query, dtype=np.float32).ravel()
    if q.size == 0:
        return []
    if isinstance(embeddings, np.ndarray) and embeddings.ndim == 2:
        mat = np.asarray(embeddings, dtype=np.float32)
    else:
        rows = [np.asarray(r, dtype=np.float32).ravel() for r in embeddings]
        if not rows:
            return []
        mat = np.stack(rows)
    if mat.shape[0] == 0 or mat.shape[1] != q.size:
        return []
    if normalize:
        qn = float(np.linalg.norm(q))
        if qn <= 1e-8:
            return []
        rn = np.linalg.norm(mat, axis=1, keepdims=True)
        valid = (rn[:, 0] > 1e-8)
        sims = np.full(mat.shape[0], -1.0, dtype=np.float32)
        sims[valid] = (mat[valid] @ q) / (rn[valid, 0] * qn)
    else:
        sims = mat @ q
    if positions_xy is not None and center_xy is not None and max_radius is not None:
        pos = np.asarray(positions_xy, dtype=np.float64).reshape(-1, 2)
        dxy = np.hypot(pos[: len(sims), 0] - center_xy[0], pos[: len(sims), 1] - center_xy[1])
        sims = np.where(dxy <= float(max_radius), sims, -1.0)
    top_idx = np.argsort(sims)[::-1][:k]
    return [(int(i), float(sims[i])) for i in top_idx if float(sims[i]) > min_score]


_fn_project_patch = load_vision_fn("project_patch_world_points", _py_project_patch_world_points)
_fn_project_point = load_vision_fn("project_visual_point_coords", _py_project_visual_point_coords)
_fn_project_bbox = load_vision_fn("project_bbox_target_coords", _py_project_bbox_target_coords)
_fn_render_minimap = load_vision_fn("render_topdown_minimap", _py_render_topdown_minimap)
_fn_render_semantic = load_vision_fn("render_semantic_topdown_map", _py_render_semantic_topdown_map)
_fn_match_landmark = load_vision_fn("match_landmark_2d", _py_match_landmark_2d)
_fn_cluster_rooms = load_vision_fn("cluster_room_nodes", _py_cluster_room_nodes)
_fn_nearest_visited = load_vision_fn("nearest_visited_node", _py_nearest_visited_node)
_fn_visited_metrics = load_vision_fn("visited_node_metrics", _py_visited_node_metrics)
_fn_cosine_top_k = load_vision_fn("cosine_top_k", _py_cosine_top_k)
_cls_scene_memory_core = load_vision_fn("SceneMemoryCore", None)
_NATIVE_FNS: dict[str, Any] = {
    "project_view_candidates": load_vision_fn("project_view_candidates", None),
    "annotate_som_bgr": load_vision_fn("annotate_som_bgr", None),
    "render_frontier_collage": load_vision_fn("render_frontier_collage", None),
    "extract_hue_proposals": load_vision_fn("extract_hue_proposals", None),
}


def project_patch_world_points(*args: Any, **kwargs: Any) -> np.ndarray:
    """Back-project depth patch pixels to 3D world coordinates."""
    fn = _py_project_patch_world_points if is_vision_core_disabled() else _fn_project_patch
    return fn(*args, **kwargs)


def project_visual_point(*args: Any, **kwargs: Any):
    """Project normalized [0, 1000] coordinates to 3D world point and pixel bbox."""
    fn = _py_project_visual_point_coords if is_vision_core_disabled() else _fn_project_point
    return fn(*args, **kwargs)


def project_bbox_target(*args: Any, **kwargs: Any):
    """Project 2D bbox foreground depth cluster to 3D world point and clamped bbox."""
    fn = _py_project_bbox_target_coords if is_vision_core_disabled() else _fn_project_bbox
    return fn(*args, **kwargs)


def render_topdown_minimap(*args: Any, **kwargs: Any) -> np.ndarray:
    """Render heading-up exploration minimap BGR image."""
    fn = _py_render_topdown_minimap if is_vision_core_disabled() else _fn_render_minimap
    return fn(*args, **kwargs)


def render_semantic_topdown(*args: Any, **kwargs: Any) -> np.ndarray:
    """Render north-up metric semantic top-down BGR map."""
    fn = _py_render_semantic_topdown_map if is_vision_core_disabled() else _fn_render_semantic
    return fn(*args, **kwargs)


def match_landmark_2d(*args: Any, **kwargs: Any) -> int | None:
    """Find nearest matching 2D landmark index within radius."""
    fn = _py_match_landmark_2d if is_vision_core_disabled() else _fn_match_landmark
    return fn(*args, **kwargs)


def cluster_room_nodes(*args: Any, **kwargs: Any):
    """Cluster landmarks into spatial zones and vote room categories."""
    fn = _py_cluster_room_nodes if is_vision_core_disabled() else _fn_cluster_rooms
    return fn(*args, **kwargs)


def nearest_visited_node(*args: Any, **kwargs: Any):
    """Find nearest same-floor visited junction index and XY distance."""
    fn = _py_nearest_visited_node if is_vision_core_disabled() else _fn_nearest_visited
    return fn(*args, **kwargs)


def visited_node_metrics(*args: Any, **kwargs: Any):
    """Compute distance, relative bearing, and remaining return walk length."""
    fn = _py_visited_node_metrics if is_vision_core_disabled() else _fn_visited_metrics
    return fn(*args, **kwargs)


def cosine_top_k(*args: Any, **kwargs: Any) -> list[tuple[int, float]]:
    """Return top-K cosine similarity indices and scores."""
    fn = _py_cosine_top_k if is_vision_core_disabled() else _fn_cosine_top_k
    return fn(*args, **kwargs)


def get_vision_fn(name: str) -> Any | None:
    """Return native PyO3 function ``name`` when ``lingtu_vision_core`` is enabled."""
    if is_vision_core_disabled():
        return None
    fn = _NATIVE_FNS.get(name)
    if fn is not None:
        return fn
    mod = load_vision_core()
    return getattr(mod, name, None) if mod is not None else None


def create_scene_memory_core(
    room_names: list[str],
    room_weight_entries: list[tuple[str, list[tuple[str, float]]]],
    target_affinities: list[tuple[str, list[tuple[str, float]]]],
    target_synonyms: list[tuple[str, str]],
    max_nodes: int = 96,
) -> Any | None:
    """Create a Rust SceneMemoryCore instance when enabled, or None for Python fallback."""
    if is_vision_core_disabled() or _cls_scene_memory_core is None:
        return None
    return _cls_scene_memory_core(
        room_names,
        room_weight_entries,
        target_affinities,
        target_synonyms,
        int(max_nodes),
    )
