"""Lightweight CPU colored 3D surfel/splat memory for novel-view spatial recollection (GSMem)."""

from __future__ import annotations

import math
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any

import cv2

from runtime.msgs.numpy_compat import np


@dataclass(slots=True)
class _SplatCloud:
    xyz: np.ndarray  # (N, 3) float32
    bgr: np.ndarray  # (N, 3) uint8
    weights: np.ndarray  # (N,) float32


class LocalSplatMemory:
    """Bounded per-site colored 3D surfel cache supporting fast CPU novel-view rendering."""

    def __init__(self, *, voxel_m: float = 0.025, max_surfels: int = 6000, max_sites: int = 128) -> None:
        self._voxel_m = max(0.005, float(voxel_m))
        self._max_surfels = max(256, int(max_surfels))
        self._max_sites = max(1, int(max_sites))
        self._sites: OrderedDict[str, _SplatCloud] = OrderedDict()
        self._site_observers: dict[str, tuple[float, float, float]] = {}

    def clear(self) -> None:
        self._sites.clear()
        self._site_observers.clear()

    def has_site(self, site: str) -> bool:
        key = str(site or "").strip()
        cloud = self._sites.get(key)
        return cloud is not None and cloud.xyz.shape[0] > 0

    def sites(self) -> list[str]:
        return [key for key, cloud in self._sites.items() if cloud.xyz.shape[0] > 0]

    def all_site_summaries(self) -> list[dict[str, Any]]:
        """Return centroid, observer pose, and surfel counts across all stored sites."""
        out: list[dict[str, Any]] = []
        for key, cloud in self._sites.items():
            if cloud.xyz.shape[0] == 0:
                continue
            center = cloud.xyz.mean(axis=0)
            out.append({
                "site": key,
                "surfels": int(cloud.xyz.shape[0]),
                "centroid": (float(center[0]), float(center[1]), float(center[2])),
                "observer_xyz": self._site_observers.get(key),
            })
        return out

    def site_count(self) -> int:
        """Return number of sites/zones with stored colored surfels."""
        return sum(1 for cloud in self._sites.values() if cloud.xyz.shape[0] > 0)

    def site_centroid(self, site: str) -> tuple[float, float, float] | None:
        cloud = self._sites.get(str(site or "").strip())
        if cloud is None or cloud.xyz.shape[0] == 0:
            return None
        c = cloud.xyz.mean(axis=0)
        return (float(c[0]), float(c[1]), float(c[2]))

    def site_observer(self, site: str) -> tuple[float, float, float] | None:
        return self._site_observers.get(str(site or "").strip())

    def nearest_sites(
        self,
        xy: tuple[float, float],
        *,
        max_dist_m: float = 4.0,
        limit: int = 3,
    ) -> list[dict[str, Any]]:
        """Return stored surfel sites ordered by planar centroid distance to ``xy``."""
        px, py = float(xy[0]), float(xy[1])
        hits: list[tuple[float, dict[str, Any]]] = []
        for key, cloud in self._sites.items():
            if cloud.xyz.shape[0] == 0:
                continue
            center = cloud.xyz.mean(axis=0)
            dist = math.hypot(float(center[0]) - px, float(center[1]) - py)
            if dist <= float(max_dist_m):
                hits.append((
                    dist,
                    {
                        "site": key,
                        "dist_m": round(dist, 3),
                        "surfels": int(cloud.xyz.shape[0]),
                        "centroid": [round(float(v), 3) for v in center],
                        "observer_xyz": self._site_observers.get(key),
                    },
                ))
        hits.sort(key=lambda pair: pair[0])
        return [row for _, row in hits[: max(1, int(limit))]]

    def site_stats(self, site: str) -> dict[str, Any]:
        key = str(site or "").strip()
        cloud = self._sites.get(key)
        if cloud is None or cloud.xyz.shape[0] == 0:
            return {"site": key, "surfels": 0}
        center = cloud.xyz.mean(axis=0)
        return {
            "site": key,
            "surfels": int(cloud.xyz.shape[0]),
            "centroid": [round(float(v), 3) for v in center],
        }

    def ingest_rgbd(
        self,
        site: str,
        bgr: np.ndarray,
        depth: np.ndarray,
        K: np.ndarray,
        cam_to_world: np.ndarray,
        *,
        bbox_px: tuple[int, int, int, int] | None = None,
        stride: int = 3,
        max_depth_m: float = 6.0,
        D: np.ndarray | Any | None = None,
    ) -> int:
        """Unproject RGB-D pixels into world colored surfels and voxel-fuse into ``site``."""
        key = str(site or "").strip()
        if not key or bgr is None or depth is None:
            return 0
        h, w = bgr.shape[:2]
        dh, dw = depth.shape[:2]
        if h == 0 or w == 0 or (dh, dw) != (h, w):
            return 0

        k_arr = np.asarray(K, dtype=np.float64)
        T = np.asarray(cam_to_world, dtype=np.float64)
        if k_arr.shape != (3, 3) or T.shape != (4, 4) or not (np.isfinite(k_arr).all() and np.isfinite(T).all()):
            return 0
        fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
        cx, cy = float(k_arr[0, 2]), float(k_arr[1, 2])
        if fx <= 1e-6 or fy <= 1e-6:
            return 0

        step = max(1, int(stride))
        if bbox_px is not None:
            x0 = max(0, min(w - 1, int(bbox_px[0])))
            y0 = max(0, min(h - 1, int(bbox_px[1])))
            x1 = max(x0 + 1, min(w, int(bbox_px[2])))
            y1 = max(y0 + 1, min(h, int(bbox_px[3])))
        else:
            x0, y0, x1, y1 = 0, 0, w, h

        vs = np.arange(y0, y1, step, dtype=np.int32)
        us = np.arange(x0, x1, step, dtype=np.int32)
        if vs.size == 0 or us.size == 0:
            return 0
        uu, vv = np.meshgrid(us, vs)
        z_vals = np.asarray(depth[vv, uu], dtype=np.float64)
        valid = np.isfinite(z_vals) & (z_vals > 0.08) & (z_vals <= float(max_depth_m))
        if not np.any(valid):
            return 0

        u_v = uu[valid].astype(np.float64)
        v_v = vv[valid].astype(np.float64)
        z_v = z_vals[valid]
        if D is not None:
            d_arr = np.asarray(D, dtype=np.float64).ravel()
            if d_arr.size in (4, 5, 8, 12, 14) and np.isfinite(d_arr).all() and np.any(np.abs(d_arr) > 1e-8):
                pts_2d = np.stack([u_v, v_v], axis=1).reshape(-1, 1, 2)
                norm_xy = cv2.undistortPoints(pts_2d, k_arr, d_arr).reshape(-1, 2)
                x_c = norm_xy[:, 0] * z_v
                y_c = norm_xy[:, 1] * z_v
            else:
                x_c = ((u_v - cx) / fx) * z_v
                y_c = ((v_v - cy) / fy) * z_v
        else:
            x_c = ((u_v - cx) / fx) * z_v
            y_c = ((v_v - cy) / fy) * z_v
        pts_c = np.stack([x_c, y_c, z_v], axis=1)
        pts_w = (pts_c @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        cols = np.asarray(bgr[vv[valid], uu[valid]], dtype=np.uint8)
        wts = np.ones(pts_w.shape[0], dtype=np.float32)

        prev = self._sites.get(key)
        if prev is not None and prev.xyz.shape[0] > 0:
            pts_w = np.concatenate([prev.xyz, pts_w], axis=0)
            cols = np.concatenate([prev.bgr, cols], axis=0)
            wts = np.concatenate([prev.weights, wts], axis=0)

        merged_xyz, merged_bgr, merged_w = self._voxel_merge(pts_w, cols, wts)
        self._sites[key] = _SplatCloud(merged_xyz, merged_bgr, merged_w)
        if np.isfinite(T[:3, 3]).all():
            self._site_observers[key] = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        self._sites.move_to_end(key)
        while len(self._sites) > self._max_sites:
            evicted_key, _ = self._sites.popitem(last=False)
            self._site_observers.pop(evicted_key, None)
        return int(merged_xyz.shape[0])

    def _voxel_merge(
        self,
        xyz: np.ndarray,
        bgr: np.ndarray,
        weights: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        q = np.floor(xyz / self._voxel_m).astype(np.int64)
        # Pack quantized voxel coords into structured 1D view to avoid Python loops.
        dtype_v = np.dtype([("x", np.int64), ("y", np.int64), ("z", np.int64)])
        q_c = np.ascontiguousarray(q).view(dtype_v).ravel()
        _, inv, counts = np.unique(q_c, return_inverse=True, return_counts=True)
        n_vox = int(counts.shape[0])
        out_xyz = np.zeros((n_vox, 3), dtype=np.float32)
        out_bgr = np.zeros((n_vox, 3), dtype=np.float32)
        out_w = np.zeros(n_vox, dtype=np.float32)
        np.add.at(out_w, inv, weights)
        for d in range(3):
            np.add.at(out_xyz[:, d], inv, xyz[:, d] * weights)
            np.add.at(out_bgr[:, d], inv, bgr[:, d].astype(np.float32) * weights)
        denom = np.maximum(out_w[:, None], 1e-6)
        out_xyz = out_xyz / denom
        out_bgr_u8 = np.clip(np.round(out_bgr / denom), 0, 255).astype(np.uint8)
        if n_vox > self._max_surfels:
            keep = np.argpartition(-out_w, self._max_surfels - 1)[: self._max_surfels]
            return out_xyz[keep], out_bgr_u8[keep], out_w[keep]
        return out_xyz, out_bgr_u8, out_w

    def render_novel_view(
        self,
        site: str,
        *,
        target_xyz: tuple[float, float, float] | None = None,
        azimuth_rad: float = 0.0,
        elevation_rad: float = 0.32,
        distance_m: float = 1.4,
        size: tuple[int, int] = (320, 240),
        fov_deg: float = 60.0,
    ) -> tuple[np.ndarray | None, dict[str, Any]]:
        """Render an arbitrary unseen viewpoint of ``site`` from accumulated colored 3D surfels."""
        key = str(site or "").strip()
        cloud = self._sites.get(key)
        if cloud is None or cloud.xyz.shape[0] == 0:
            return None, {"ok": False, "error": "site_splats_unavailable", "site": key}
        self._sites.move_to_end(key)

        w, h = max(64, int(size[0])), max(64, int(size[1]))
        center = (
            np.asarray(target_xyz, dtype=np.float64)
            if target_xyz is not None
            else cloud.xyz.mean(axis=0).astype(np.float64)
        )
        dist = max(0.35, float(distance_m))
        el = max(-0.4, min(1.3, float(elevation_rad)))
        az = float(azimuth_rad)
        cam_pos = center + np.array(
            [
                dist * math.cos(el) * math.cos(az),
                dist * math.cos(el) * math.sin(az),
                dist * math.sin(el),
            ],
            dtype=np.float64,
        )
        fwd = center - cam_pos
        fwd /= max(1e-8, float(np.linalg.norm(fwd)))
        up_world = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        right = np.cross(fwd, up_world)
        if float(np.linalg.norm(right)) < 1e-6:
            right = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        right /= float(np.linalg.norm(right))
        cam_down = np.cross(fwd, right)
        cam_down /= max(1e-8, float(np.linalg.norm(cam_down)))
        # OpenCV camera basis: +X right, +Y down, +Z forward.
        R_wc = np.stack([right, cam_down, fwd], axis=1)

        pts_c = (cloud.xyz.astype(np.float64) - cam_pos) @ R_wc
        z_c = pts_c[:, 2]
        in_front = z_c > 0.15
        if not np.any(in_front):
            return None, {"ok": False, "error": "no_surfels_in_front", "site": key}

        pts_c = pts_c[in_front]
        z_c = pts_c[:, 2]
        bgr = cloud.bgr[in_front]
        f_px = (0.5 * w) / math.tan(math.radians(float(fov_deg)) * 0.5)
        u = np.round((pts_c[:, 0] / z_c) * f_px + 0.5 * (w - 1)).astype(np.int32)
        v = np.round((pts_c[:, 1] / z_c) * f_px + 0.5 * (h - 1)).astype(np.int32)
        in_img = (u >= -8) & (u < w + 8) & (v >= -8) & (v < h + 8)
        if not np.any(in_img):
            return None, {"ok": False, "error": "surfels_outside_fov", "site": key}

        u, v, z_c, bgr = u[in_img], v[in_img], z_c[in_img], bgr[in_img]
        order = np.argsort(-z_c)  # Back-to-front painter's splat order.
        canvas = np.full((h, w, 3), 26, dtype=np.uint8)
        radii = np.clip(np.round((self._voxel_m * 0.9 * f_px) / z_c).astype(np.int32), 1, 7)

        for idx in order:
            px, py, rad = int(u[idx]), int(v[idx]), int(radii[idx])
            col = (int(bgr[idx, 0]), int(bgr[idx, 1]), int(bgr[idx, 2]))
            cv2.circle(canvas, (px, py), rad, col, -1)

        vis_mask = np.any(canvas != 26, axis=2)
        cov = float(np.mean(vis_mask))
        return canvas, {
            "ok": True,
            "site": key,
            "method": "local_surfel_recollection",
            "surfel_count": int(cloud.xyz.shape[0]),
            "visible_surfels": int(u.shape[0]),
            "coverage_ratio": round(cov, 4),
            "virtual_cam_xyz": [round(float(x), 3) for x in cam_pos],
            "azimuth_rad": round(az, 4),
        }

    def render_best_view(
        self,
        site: str,
        *,
        target_xyz: tuple[float, float, float] | None = None,
        preferred_observer_xy: tuple[float, float] | None = None,
        elevation_rad: float = 0.25,
        distance_m: float = 1.45,
        size: tuple[int, int] = (192, 144),
        min_coverage: float = 0.08,
    ) -> tuple[np.ndarray | None, dict[str, Any]]:
        """Render the highest-coverage surfel view toward ``target_xyz`` starting from its observed side."""
        key = str(site or "").strip()
        cloud = self._sites.get(key)
        if cloud is None or cloud.xyz.shape[0] == 0:
            return None, {"ok": False, "error": "site_splats_unavailable", "site": key}
        center = (
            tuple(float(v) for v in target_xyz[:3])
            if target_xyz is not None
            else tuple(float(v) for v in cloud.xyz.mean(axis=0))
        )
        obs = preferred_observer_xy or self._site_observers.get(key)
        base_az = 0.0
        if obs is not None:
            dx, dy = float(obs[0]) - center[0], float(obs[1]) - center[1]
            if math.hypot(dx, dy) > 1e-3:
                base_az = math.atan2(dy, dx)

        raw_azs = [base_az, base_az + 0.45, base_az - 0.45, 0.0, math.pi * 0.5, math.pi, -math.pi * 0.5]
        azs: list[float] = []
        for az in raw_azs:
            wrapped = math.atan2(math.sin(az), math.cos(az))
            if not any(abs(math.atan2(math.sin(wrapped - prev), math.cos(wrapped - prev))) < 0.18 for prev in azs):
                azs.append(wrapped)

        best_img: np.ndarray | None = None
        best_meta: dict[str, Any] = {"ok": False, "error": "render_unavailable", "site": key}
        best_cov = -1.0
        for az in azs[:4]:
            img, meta = self.render_novel_view(
                key,
                target_xyz=center,
                azimuth_rad=az,
                elevation_rad=elevation_rad,
                distance_m=distance_m,
                size=size,
            )
            if img is None or not meta.get("ok"):
                continue
            cov = float(meta.get("coverage_ratio", 0.0))
            if cov > best_cov:
                best_cov = cov
                best_img = img
                best_meta = {**meta, "target_xyz": [round(float(v), 3) for v in center]}
            if cov >= float(min_coverage):
                break
        return best_img, best_meta
