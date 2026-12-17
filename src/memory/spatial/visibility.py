"""Relate a stored surface to the measured depths of another calibrated view."""

from __future__ import annotations

from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from runtime.msgs.scene import BELIEF_SIGMA_BASE, BELIEF_SIGMA_DEPTH_COEFF

_measure_surfaces = load_vision_fn("measure_surfaces", None)
_sample_surface_patches = load_vision_fn("sample_surface_patches", None)


def _status(counts: dict[str, int]) -> str:
    # One ray through a gap cannot clear the entire sampled patch.
    return next(iter(counts), "unknown") if len(counts) <= 1 else "partial"


def _unique_grid_axis(start: int, stop: int, side: int) -> list[int]:
    """Return sorted unique rounded integer grid coordinates matching linspace(start, stop, side)."""
    if side <= 1 or start == stop:
        return [int(start)]
    step = (stop - start) / (side - 1)
    out: list[int] = []
    prev = -1
    for i in range(side):
        val = int(round(start + i * step))
        if val != prev:
            out.append(val)
            prev = val
    return out


def reference_points(
    depth_m: np.ndarray,
    intrinsics: np.ndarray,
    map_from_camera: np.ndarray,
    patch: tuple[int, int, int, int],
    side: int = 5,
    *,
    scale: float = 1.0,
) -> np.ndarray:
    """Back-project a grid on a known surface patch, excluding holes in the first depth image."""
    x0, y0, x1, y1 = patch
    height, width = depth_m.shape
    if not (0 <= x0 <= x1 < width and 0 <= y0 <= y1 < height):
        raise ValueError("reference patch must lie inside the depth image")

    u_uniq = _unique_grid_axis(x0, x1, side)
    v_uniq = _unique_grid_axis(y0, y1, side)
    nu = len(u_uniq)
    nv = len(v_uniq)
    z_grid = depth_m[np.ix_(v_uniq, u_uniq)]
    if scale != 1.0:
        z_flat = np.asarray(z_grid, dtype=np.float64).ravel() * scale
    else:
        z_flat = np.asarray(z_grid, dtype=np.float64).ravel()
    valid = np.isfinite(z_flat) & (z_flat > 0.0)
    if not np.any(valid):
        return np.empty((0, 3), dtype=np.float64)

    u_arr = np.tile(np.asarray(u_uniq, dtype=np.float64), nv)[valid]
    v_arr = np.repeat(np.asarray(v_uniq, dtype=np.float64), nu)[valid]
    zz = z_flat[valid]

    # Analytical pinhole inverse avoids np.linalg.inv(K) per patch.
    if (
        intrinsics[0, 1] == 0.0
        and intrinsics[1, 0] == 0.0
        and intrinsics[2, 0] == 0.0
        and intrinsics[2, 1] == 0.0
        and intrinsics[2, 2] == 1.0
    ):
        fx = float(intrinsics[0, 0])
        fy = float(intrinsics[1, 1])
        cx = float(intrinsics[0, 2])
        cy = float(intrinsics[1, 2])
        cam = np.empty((zz.shape[0], 3), dtype=np.float64)
        cam[:, 0] = (u_arr - cx) * (zz / fx)
        cam[:, 1] = (v_arr - cy) * (zz / fy)
        cam[:, 2] = zz
    else:
        rays = np.column_stack((u_arr, v_arr, np.ones(zz.shape[0]))) @ np.linalg.inv(intrinsics).T
        cam = rays * zz[:, None]

    world: np.ndarray = cam @ map_from_camera[:3, :3].T + map_from_camera[:3, 3]
    return world


def review_surface(
    points: np.ndarray,
    depth_m: np.ndarray,
    intrinsics: np.ndarray,
    map_from_camera: np.ndarray,
    *,
    margin_m: float,
    range_m: float,
    scale: float = 1.0,
    min_depth: float = 0.0,
) -> dict[str, Any]:
    """Classify each old surface sample against the new camera's axial depth in metres."""
    camera = (points - map_from_camera[:3, 3]) @ map_from_camera[:3, :3]
    z = camera[:, 2]
    front = z > 0
    uv = np.full((len(z), 2), -1, dtype=int)
    projected = camera[front] @ intrinsics.T
    uv[front] = np.rint(projected[:, :2] / z[front, None]).astype(int)
    u, v = uv.T
    height, width = depth_m.shape
    inside = front & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    observed = np.zeros_like(z)
    observed[inside] = depth_m[v[inside], u[inside]] * scale
    valid = inside & (z <= range_m) & (observed > min_depth) & (observed <= range_m)
    delta = observed - z
    samples = np.full(len(z), "unknown", dtype=object)
    samples[~inside] = "outside"
    samples[valid & (delta < -margin_m)] = "blocked"
    through_mask = valid & (delta > margin_m)
    surf_mask = valid & (np.abs(delta) <= margin_m)
    samples[through_mask] = "through"
    samples[surf_mask] = "surface"

    delta_lo = float(delta[valid].min()) if valid.any() else None
    # Reclassify trailing bottom-band grazing hits on horizontal support planes when pitched down.
    if float(map_from_camera[2, 2]) < -0.05 and len(points) > 0 and valid.all():
        n_surf = int(surf_mask.sum())
        n_through = int(through_mask.sum())
        if n_surf > 0 and n_through > 0 and n_through * 4 >= (n_surf + n_through) * 3:
            z_vals = points[:, 2]
            z_min = float(z_vals.min())
            z_span = float(z_vals.max()) - z_min
            if (
                z_span >= 0.015
                and float(delta[surf_mask].min()) > 0.015
                and float(z_vals[surf_mask].max()) <= z_min + 0.35 * z_span
            ):
                samples[surf_mask] = "through"
                delta_lo = float(delta[through_mask].min())

    counts = dict(Counter(samples.tolist()))
    rect = None
    if inside.any():
        visible = uv[inside]
        rect = visible.min(axis=0).tolist() + (visible.max(axis=0) + 1).tolist()
    return {
        "box": rect,
        "status": _status(counts),
        "counts": counts,
        "samples": samples.tolist(),
        "uv": uv.tolist(),
        "delta_m": [delta_lo, float(delta[valid].max())] if valid.any() else None,
    }


def review_change(target: dict[str, Any], nearby: dict[str, Any], *, margin_m: float) -> str:
    """Distinguish a local clearance from a shared projection error on the reference surface."""
    if target["status"] != "through":
        return str(target["status"])
    if not nearby["counts"] or set(nearby["counts"]) - {"surface", "through"}:
        return "unresolved"
    # A common pose bias can shift both depth patches in the same direction.
    shift = max(abs(x) for x in nearby["delta_m"])
    return "clear_patch" if target["delta_m"][0] > shift + margin_m else "unresolved"


@dataclass
class Surface:
    points: np.ndarray
    nearby: np.ndarray
    margin_m: float
    observer: tuple[float, float, float] | None = None


@dataclass
class DepthView:
    depth: np.ndarray
    scale: float
    intrinsics: np.ndarray
    map_from_camera: np.ndarray
    bounds: tuple[float, float]

    def sample_many(self, boxes: Sequence[tuple[int, int, int, int]]) -> list[Surface | None]:
        """Batch-sample surface patches and nearby reference patches across boxes in one pass."""
        if not boxes:
            return []
        if not is_vision_core_disabled() and _sample_surface_patches is not None:
            k = self.intrinsics
            raw = _sample_surface_patches(
                self.depth,
                float(self.scale),
                [float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2])],
                self.map_from_camera,
                (float(self.bounds[0]), float(self.bounds[1])),
                [[int(b[0]), int(b[1]), int(b[2]), int(b[3])] for b in boxes],
            )
            observer = tuple(float(v) for v in self.map_from_camera[:3, 3])
            return [
                None
                if item is None
                else Surface(item[0], item[1], float(item[2]), observer=observer)
                for item in raw
            ]
        return [self.sample(box) for box in boxes]

    def sample(self, box: tuple[int, int, int, int]) -> Surface | None:
        """Sample a visible surface and one complete reference patch outside its box."""
        x, y, right, bottom = box
        width, height = right - x, bottom - y
        left, right = round(x + width / 3), round(x + 2 * width / 3)
        lo, hi = self.bounds

        top, end = round(y + height / 3), round(y + 2 * height / 3)
        img_h, img_w = self.depth.shape[:2]
        if not (0 <= left <= right < img_w and 0 <= top <= end < img_h):
            raise ValueError("reference patch must lie inside the depth image")
        if not is_vision_core_disabled() and _sample_surface_patches is not None:
            return self.sample_many([box])[0]
        points = reference_points(
            self.depth, self.intrinsics, self.map_from_camera, (left, top, right, end), scale=self.scale
        )
        raw_len = len(points)
        if not raw_len:
            return None
        z = (points - self.map_from_camera[:3, 3]) @ self.map_from_camera[:3, 2]
        z_sorted = np.sort(z)
        z_fg = float(z_sorted[raw_len // 4])
        bg_cutoff = z_fg + max(0.10, 2.0 * (BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * z_fg))
        fg_mask = z <= bg_cutoff
        fg_count = int(fg_mask.sum())
        if 12 <= fg_count < raw_len:
            points = points[fg_mask]
            z = z[fg_mask]
        if z.min() < lo or z.max() > hi:
            return None
        # The registered depth often ends above the bottom of the RGB image.
        # Never infer clearance from a few surviving pixels at that edge.
        nearby = np.empty((0, 3))
        if raw_len == 25:
            for rect in (
                (left, round(bottom + height * 0.15), right, round(bottom + height * 0.45)),
                (left - width, top, right - width, end),
                (left + width, top, right + width, end),
            ):
                if rect[0] < 0 or rect[2] >= self.depth.shape[1] or rect[3] >= self.depth.shape[0]:
                    continue
                patch = reference_points(self.depth, self.intrinsics, self.map_from_camera, rect, scale=self.scale)
                if len(patch) == 25:
                    nearby = patch
                    break
        margin = BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * float(np.median(z))
        observer = tuple(float(v) for v in self.map_from_camera[:3, 3])
        return Surface(points, nearby, margin, observer=observer)

    def review_many(self, surfaces: list[Surface]) -> list[tuple[str, dict[str, int], list[int] | None]]:
        """Measure the whole frame once and apply the same site decisions on either backend."""
        if not surfaces:
            return []
        readings = []
        if not is_vision_core_disabled() and _measure_surfaces is not None:
            k = self.intrinsics
            patches = [(p, s.margin_m) for s in surfaces for p in (s.points, s.nearby)]
            batch = _measure_surfaces(
                self.depth,
                self.map_from_camera,
                [k[0, 0], k[1, 1], k[0, 2], k[1, 2]],
                self.bounds,
                self.scale,
                patches,
            )
            names = ("surface", "blocked", "through", "unknown", "outside")
            for raw, delta, box in batch:
                counts = {name: n for name, n in zip(names, raw) if n}
                readings.append({"status": _status(counts), "counts": counts, "delta_m": delta, "box": box})
        else:
            for s in surfaces:
                for p in (s.points, s.nearby):
                    readings.append(
                        review_surface(
                            p,
                            self.depth,
                            self.intrinsics,
                            self.map_from_camera,
                            margin_m=s.margin_m,
                            range_m=self.bounds[1],
                            scale=self.scale,
                            min_depth=self.bounds[0],
                        )
                    )

        results = []
        for s, target, nearby in zip(surfaces, readings[::2], readings[1::2]):
            state = review_change(target, nearby, margin_m=s.margin_m)
            results.append(("clear" if state == "clear_patch" else state, target["counts"], target["box"]))
        return results
