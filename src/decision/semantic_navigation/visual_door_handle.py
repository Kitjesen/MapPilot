"""Zero-GT deterministic onboard RGB-D lever handle detector for door manipulation.

Renders live metric depth and RGB from the robot's onboard camera (zero reads of door_1,
door_lever, door_hinge, or simulator door_meta), fits the dominant vertical door leaf plane
via seeded 3-point RANSAC, and localizes the protruding horizontal brass lever bar.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class PerceivedDoorTarget:
    """Strictly perceived 3D doorway/lever frame (zero GT hinge or swing priors)."""

    handle_xyz: tuple[float, float, float]
    door_normal: tuple[float, float]
    doorway_center_xy: tuple[float, float]
    door_width_m: float = 1.40
    confidence: float = 1.0


def _vis_opt() -> mujoco.MjvOption:
    ov = mujoco.MjvOption()
    ov.geomgroup[2] = 1
    ov.geomgroup[3] = 0
    ov.geomgroup[4] = 0
    ov.geomgroup[5] = 1
    return ov


def _fit_vertical_plane_ransac(
    pts: np.ndarray,
    cam_pos: np.ndarray,
    *,
    iters: int = 120,
    inlier_thresh: float = 0.018,
    seed: int = 7,
) -> tuple[np.ndarray, float, np.ndarray] | None:
    """Deterministic seeded RANSAC for a vertical door plane oriented away from camera."""
    n_pts = pts.shape[0]
    if n_pts < 20:
        return None
    rng = np.random.default_rng(seed)
    best_inliers: np.ndarray | None = None
    best_count = 0
    for _ in range(iters):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = pts[idx[0]], pts[idx[1]], pts[idx[2]]
        n = np.cross(p1 - p0, p2 - p0)
        norm = float(np.linalg.norm(n))
        if norm < 1e-5:
            continue
        n /= norm
        if abs(float(n[2])) > 0.25:
            continue
        d = -float(np.dot(n, p0))
        dist = np.abs(pts @ n + d)
        mask = dist <= inlier_thresh
        cnt = int(mask.sum())
        if cnt > best_count:
            best_count = cnt
            best_inliers = mask
    if best_inliers is None or best_count < 20:
        return None
    inlier_pts = pts[best_inliers]
    center = inlier_pts.mean(axis=0)
    _, _, vt = np.linalg.svd(inlier_pts - center, full_matrices=False)
    n = vt[-1].copy()
    n[2] = 0.0
    n_len = float(np.linalg.norm(n))
    if n_len < 1e-6:
        return None
    n /= n_len
    # Orient normal inward into doorway (away from camera).
    if float(np.dot(n, center - cam_pos)) < 0.0:
        n = -n
    d = -float(np.dot(n, center))
    return n, d, center


def _cluster_lever_points(
    pts: np.ndarray,
    *,
    radius: float = 0.055,
    min_pts: int = 4,
) -> list[np.ndarray]:
    """Simple deterministic BFS clustering in 3D without external dependencies."""
    n = pts.shape[0]
    visited = np.zeros(n, dtype=bool)
    clusters: list[np.ndarray] = []
    r2 = radius * radius
    for i in range(n):
        if visited[i]:
            continue
        queue = [i]
        visited[i] = True
        comp: list[int] = []
        while queue:
            cur = queue.pop()
            comp.append(cur)
            diff = pts - pts[cur]
            d2 = np.sum(diff * diff, axis=1)
            nbrs = np.nonzero((~visited) & (d2 <= r2))[0]
            for j in nbrs:
                visited[int(j)] = True
                queue.append(int(j))
        if len(comp) >= min_pts:
            clusters.append(np.array(comp, dtype=np.intp))
    return clusters


def detect_door_handle_rgbd(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    *,
    camera_name: str = "front_camera",
    width: int = 320,
    height: int = 240,
    doorway_hint_xy: tuple[float, float] | None = None,
) -> PerceivedDoorTarget | None:
    """Detect protruding horizontal lever handle strictly from live RGB-D pixels."""
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
    if cam_id < 0:
        return None
    ren = mujoco.Renderer(model, width=width, height=height)
    try:
        opt_v = _vis_opt()
        ren.disable_depth_rendering()
        ren.update_scene(data, camera=camera_name, scene_option=opt_v)
        rgb = ren.render().copy()
        ren.enable_depth_rendering()
        ren.update_scene(data, camera=camera_name, scene_option=opt_v)
        depth = ren.render().astype(np.float64)
        ren.disable_depth_rendering()
    finally:
        ren.close()

    fovy = float(model.cam_fovy[cam_id])
    fy = 0.5 * height / math.tan(math.radians(fovy) * 0.5)
    fx = fy
    cx = 0.5 * (width - 1)
    cy = 0.5 * (height - 1)
    cam_pos = data.cam_xpos[cam_id].copy()
    r_wc_mj = data.cam_xmat[cam_id].reshape(3, 3)
    # Convert MuJoCo camera axes (+X right, +Y up, -Z forward) to OpenCV (+X right, +Y down, +Z forward).
    r_wc_cv = r_wc_mj @ np.diag([1.0, -1.0, -1.0])

    # Unproject every valid foreground pixel into world frame.
    us_grid, vs_grid = np.meshgrid(np.arange(0, width, 2), np.arange(0, height, 2))
    d_sub = depth[::2, ::2]
    rgb_sub = rgb[::2, ::2]
    valid = np.isfinite(d_sub) & (d_sub >= 0.25) & (d_sub <= 3.0)
    if int(valid.sum()) < 40:
        return None
    u = us_grid[valid].astype(np.float64)
    v = vs_grid[valid].astype(np.float64)
    d = d_sub[valid]
    c_rgb = rgb_sub[valid].astype(np.float64)
    x_cv = (u - cx) * d / fx
    y_cv = (v - cy) * d / fy
    pts_cv = np.stack([x_cv, y_cv, d], axis=1)
    pts_w = cam_pos[None, :] + (pts_cv @ r_wc_cv.T)

    # Restrict to plausible door-panel band (excluding floor & ceiling).
    band = (pts_w[:, 2] >= 0.25) & (pts_w[:, 2] <= 1.35)
    pts_band = pts_w[band]
    rgb_band = c_rgb[band]
    if pts_band.shape[0] < 30:
        return None

    # Use coarse plane fit over doorway-local region when a static doorway hint is known.
    plane_pts = pts_band
    if doorway_hint_xy is not None:
        hx, hy = doorway_hint_xy
        near = (np.hypot(pts_band[:, 0] - hx, pts_band[:, 1] - hy) <= 1.35)
        if int(near.sum()) >= 30:
            plane_pts = pts_band[near]

    fit = _fit_vertical_plane_ransac(plane_pts, cam_pos)
    if fit is None:
        return None
    n_in, d_plane, plane_center = fit
    n_in_2d = n_in[:2] / max(1e-8, float(np.linalg.norm(n_in[:2])))

    # Protrusion distance strictly in front of the door panel (toward camera).
    signed_front = -(pts_band @ n_in + d_plane)
    protrude_mask = (signed_front >= 0.025) & (signed_front <= 0.17) & (pts_band[:, 2] >= 0.45) & (pts_band[:, 2] <= 1.10)
    if doorway_hint_xy is not None:
        hx, hy = doorway_hint_xy
        protrude_mask &= (np.hypot(pts_band[:, 0] - hx, pts_band[:, 1] - hy) <= 1.0)
    if int(protrude_mask.sum()) < 4:
        return None

    p_cand = pts_band[protrude_mask]
    c_cand = rgb_band[protrude_mask]
    # Prefer warm metallic/brass lever pixels, falling back to pure geometric protrusion if needed.
    warm_mask = (c_cand[:, 0] - c_cand[:, 2] > 15.0) & (c_cand[:, 0] > 70.0)
    best_cluster: np.ndarray | None = None
    best_score = -1.0
    for use_pts, bonus in ((p_cand[warm_mask], 2.0), (p_cand, 1.0)):
        if use_pts.shape[0] < 4:
            continue
        for comp in _cluster_lever_points(use_pts, radius=0.06, min_pts=4):
            c_pts = use_pts[comp]
            spans = c_pts.max(axis=0) - c_pts.min(axis=0)
            span_xy = float(math.hypot(float(spans[0]), float(spans[1])))
            span_z = float(spans[2])
            if not (0.04 <= span_xy <= 0.28 and span_z <= 0.12):
                continue
            score = bonus * float(c_pts.shape[0]) * (1.0 - min(0.6, span_z / 0.20))
            if score > best_score:
                best_score = score
                best_cluster = c_pts
        if best_cluster is not None and bonus > 1.5:
            break

    if best_cluster is None:
        return None

    handle_xyz = best_cluster.mean(axis=0)
    # Shift slightly inward from front face of lever cylinder toward centerline (~15 mm).
    handle_xyz = handle_xyz + 0.015 * n_in
    center_xy = (
        (float(doorway_hint_xy[0]), float(doorway_hint_xy[1]))
        if doorway_hint_xy is not None
        else (float(plane_center[0]), float(plane_center[1]))
    )
    return PerceivedDoorTarget(
        handle_xyz=(float(handle_xyz[0]), float(handle_xyz[1]), float(handle_xyz[2])),
        door_normal=(float(n_in_2d[0]), float(n_in_2d[1])),
        doorway_center_xy=center_xy,
        door_width_m=1.40,
        confidence=min(1.0, float(best_cluster.shape[0]) / 20.0),
    )
