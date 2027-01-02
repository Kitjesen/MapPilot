"""Thread-safe capture-time pixel back-projection and 3D LiDAR DDA raycasting."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass

from decision.pilot.observation import CameraIntrinsics, ObservationTicket
from decision.pilot.pose_buffer import Pose3D
from runtime.msgs.numpy_compat import np


@dataclass(frozen=True, slots=True)
class RaycastGoal:
    """3D world/map-frame movement target grounded from a normalized pixel (u, v)."""

    ok: bool
    goal_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    hit_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    goal_yaw_rad: float = 0.0
    distance_m: float = 0.0
    source: str = "none"  # "lidar_voxel" | "rgbd_depth" | "ground_plane"
    reason: str = ""
    obs_id: str = ""
    view_idx: int = 0
    u: float = 0.5
    v: float = 0.5


class RollingLidarVoxelMap:
    """Thread-safe rolling 3D LiDAR occupancy voxel set in world/map frame."""

    def __init__(
        self,
        *,
        voxel_size_m: float = 0.12,
        max_radius_m: float = 22.0,
        max_voxels: int = 120_000,
    ) -> None:
        self.voxel_size_m = max(0.05, float(voxel_size_m))
        self.max_radius_m = max(5.0, float(max_radius_m))
        self.max_voxels = max(1000, int(max_voxels))
        self._voxels: dict[tuple[int, int, int], tuple[float, float]] = {}
        self._last_center_xy: tuple[float, float] = (0.0, 0.0)
        self._lock = threading.RLock()

    def __len__(self) -> int:
        with self._lock:
            return len(self._voxels)

    def clear(self) -> None:
        with self._lock:
            self._voxels.clear()

    def ingest_world_points(
        self,
        points_xyz: np.ndarray,
        *,
        robot_xyz: tuple[float, float, float],
        stamp_s: float,
        min_range_m: float = 0.35,
    ) -> int:
        """Insert Nx3 world-frame LiDAR points and prune stale far voxels."""
        pts = np.asarray(points_xyz, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[1] < 3 or pts.shape[0] == 0:
            return 0
        pts = pts[:, :3]
        finite = np.isfinite(pts).all(axis=1)
        pts = pts[finite]
        if pts.shape[0] == 0:
            return 0

        rx, ry = float(robot_xyz[0]), float(robot_xyz[1])
        dx = pts[:, 0] - rx
        dy = pts[:, 1] - ry
        r2 = dx * dx + dy * dy
        keep = (r2 >= min_range_m * min_range_m) & (r2 <= self.max_radius_m * self.max_radius_m)
        pts = pts[keep]
        if pts.shape[0] == 0:
            return 0

        inv = 1.0 / self.voxel_size_m
        keys = np.floor(pts * inv).astype(np.int64)
        unique_keys, first_idx = np.unique(keys, axis=0, return_index=True)
        with self._lock:
            voxels = self._voxels
            for row, idx in zip(unique_keys, first_idx):
                voxels[(int(row[0]), int(row[1]), int(row[2]))] = (stamp_s, float(pts[int(idx), 2]))
            if math.hypot(rx - self._last_center_xy[0], ry - self._last_center_xy[1]) >= 2.0 or len(voxels) > self.max_voxels:
                self._prune(rx, ry)
                self._last_center_xy = (rx, ry)
        return int(unique_keys.shape[0])

    def ingest_body_points(
        self,
        points_body_xyz: np.ndarray,
        *,
        body_pose: Pose3D,
        min_range_m: float = 0.35,
    ) -> int:
        pts = np.asarray(points_body_xyz, dtype=np.float64)
        if pts.ndim != 2 or pts.shape[1] < 3 or pts.shape[0] == 0:
            return 0
        R = body_pose.rotation_matrix()
        t = np.array([body_pose.x, body_pose.y, body_pose.z], dtype=np.float64)
        world = pts[:, :3] @ R.T + t
        return self.ingest_world_points(
            world,
            robot_xyz=(body_pose.x, body_pose.y, body_pose.z),
            stamp_s=body_pose.stamp_s,
            min_range_m=min_range_m,
        )

    def _prune(self, rx: float, ry: float) -> None:
        inv = 1.0 / self.voxel_size_m
        cx, cy = rx * inv, ry * inv
        max_cells2 = (self.max_radius_m * inv) ** 2
        self._voxels = {
            k: ts
            for k, ts in self._voxels.items()
            if (k[0] - cx) ** 2 + (k[1] - cy) ** 2 <= max_cells2
        }
        if len(self._voxels) > self.max_voxels:
            ordered = sorted(self._voxels.items(), key=lambda kv: kv[1][0], reverse=True)
            self._voxels = dict(ordered[: self.max_voxels])

    def has_occupied_near_xy(self, ix: int, iy: int, iz: int, radius_xy: int = 0) -> tuple[int, int, int] | None:
        if (ix, iy, iz) in self._voxels:
            return (ix, iy, iz)
        if radius_xy <= 0:
            return None
        for dy in range(-radius_xy, radius_xy + 1):
            for dx in range(-radius_xy, radius_xy + 1):
                key = (ix + dx, iy + dy, iz)
                if key in self._voxels:
                    return key
        return None

    def is_walkable_surface(
        self,
        hit_xyz: tuple[float, float, float],
        *,
        ground_z: float,
        planar_dist_m: float,
        robot_xy: tuple[float, float] | None = None,
        hit_voxel: tuple[int, int, int] | None = None,
        ground_band_m: float = 0.45,
        max_climb_slope: float = 0.85,
        max_step_height_m: float = 0.38,
    ) -> bool:
        """Distinguish walkable floors, ramps, and stair treads from walls, counters, and overhangs (D-02)."""
        vs = self.voxel_size_m
        inv = 1.0 / vs
        if hit_voxel is not None:
            hx, hy, hz = hit_voxel
        else:
            hx = math.floor(hit_xyz[0] * inv)
            hy = math.floor(hit_xyz[1] * inv)
            hz = math.floor(hit_xyz[2] * inv)
        with self._lock:
            # Snap hz to the occupied surface cell so float hits on a voxel boundary
            # (e.g. z=-1e-16 -> hz=-1 when floor sits in hz=0) never mistake the surface for a wall above.
            if (hx, hy, hz) not in self._voxels:
                if (hx, hy, hz + 1) in self._voxels:
                    hz += 1
                elif (hx, hy, hz - 1) in self._voxels:
                    hz -= 1
            # Require clear robot headroom (~28..56 cm above surface); a single-voxel step at hz+1 (<=14 cm)
            # may be a climbable stair riser seam, whereas any voxel in hz+2..hz+4 indicates a wall/pillar/desk.
            if any((hx, hy, hz + k) in self._voxels for k in (2, 3, 4)):
                return False

            dz = hit_xyz[2] - ground_z
            if abs(dz) <= ground_band_m:
                return True

            if abs(dz) / max(planar_dist_m, 0.5) > max_climb_slope:
                return False

            # Elevated/lowered target: verify stepped tread continuity between higher and lower endpoints
            # so sheer vertical drops (overhanging tabletops, counters, pylons) are rejected as obstacles.
            if robot_xy is not None and planar_dist_m > 0.35:
                if dz > 0.0:
                    sx, sy, cur_z = hit_xyz[0], hit_xyz[1], hit_xyz[2]
                    tx, ty, target_low_z = robot_xy[0], robot_xy[1], ground_z
                else:
                    sx, sy, cur_z = robot_xy[0], robot_xy[1], ground_z
                    tx, ty, target_low_z = hit_xyz[0], hit_xyz[1], hit_xyz[2]
                vx, vy = (tx - sx) / planar_dist_m, (ty - sy) / planar_dist_m
                step_m = 0.35
                n_steps = int((planar_dist_m - 0.25) / step_m)
                stepped_down = 0
                for i in range(1, max(1, n_steps) + 1):
                    px = sx + vx * (i * step_m)
                    py = sy + vy * (i * step_m)
                    pix, piy = math.floor(px * inv), math.floor(py * inv)
                    z_lo = math.floor((cur_z - max_step_height_m) * inv)
                    z_hi = math.floor((cur_z + 0.15) * inv)
                    next_z: float | None = None
                    any_below = False
                    for ox in (-1, 0, 1):
                        for oy in (-1, 0, 1):
                            for oz in range(z_lo, z_hi + 1):
                                rec = self._voxels.get((pix + ox, piy + oy, oz))
                                if rec is not None:
                                    cand_z = rec[1]
                                    if cur_z - max_step_height_m <= cand_z <= cur_z + 0.15:
                                        # Follow the descending tread surface rather than staying on an upper riser edge.
                                        if next_z is None or cand_z < next_z:
                                            next_z = cand_z
                            if next_z is None:
                                low_z_idx = math.floor((target_low_z - 0.15) * inv)
                                for oz in range(low_z_idx, z_lo):
                                    if (pix + ox, piy + oy, oz) in self._voxels:
                                        any_below = True
                                        break
                    if next_z is None:
                        # Sheer vertical drop to floor below -> wall/counter/tabletop edge, never a staircase.
                        if any_below:
                            return False
                        # Near-field LiDAR blind cone after verified stepped staircase descent.
                        return stepped_down >= 1 and cur_z <= target_low_z + ground_band_m + 0.20
                    if next_z < cur_z - 0.05:
                        stepped_down += 1
                    cur_z = min(cur_z, next_z)
                    if cur_z <= target_low_z + ground_band_m:
                        return True
                return cur_z <= target_low_z + ground_band_m

            # Fallback without robot_xy: reject solid vertical columns and require adjacent tread support.
            if (hx, hy, hz - 1) in self._voxels and (hx, hy, hz - 2) in self._voxels:
                return False
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    if ox == 0 and oy == 0:
                        continue
                    for oz in (-1, 0, 1):
                        if (hx + ox, hy + oy, hz + oz) in self._voxels:
                            return True
        return False

    def _raycast_with_voxel(
        self,
        origin_xyz: np.ndarray,
        dir_unit: np.ndarray,
        *,
        min_range_m: float = 0.45,
        max_range_m: float = 16.0,
    ) -> tuple[tuple[float, float, float], tuple[int, int, int]] | None:
        """3D Amanatides-Woo DDA traversal returning ``(hit_xyz, occupied_voxel_key)``."""
        vs = self.voxel_size_m
        inv_vs = 1.0 / vs
        ox, oy, oz = float(origin_xyz[0]), float(origin_xyz[1]), float(origin_xyz[2])
        dx, dy, dz = float(dir_unit[0]), float(dir_unit[1]), float(dir_unit[2])

        t = min_range_m
        px = ox + dx * t
        py = oy + dy * t
        pz = oz + dz * t
        ix = math.floor(px * inv_vs)
        iy = math.floor(py * inv_vs)
        iz = math.floor(pz * inv_vs)

        step_x = 1 if dx > 0.0 else (-1 if dx < 0.0 else 0)
        step_y = 1 if dy > 0.0 else (-1 if dy < 0.0 else 0)
        step_z = 1 if dz > 0.0 else (-1 if dz < 0.0 else 0)

        def _t_max(p: float, i: int, d: float, step: int) -> float:
            if step == 0 or abs(d) < 1e-12:
                return float("inf")
            next_boundary = (i + (1 if step > 0 else 0)) * vs
            return t + (next_boundary - p) / d

        tx = _t_max(px, ix, dx, step_x)
        ty = _t_max(py, iy, dy, step_y)
        tz = _t_max(pz, iz, dz, step_z)
        tdx = vs / abs(dx) if abs(dx) > 1e-12 else float("inf")
        tdy = vs / abs(dy) if abs(dy) > 1e-12 else float("inf")
        tdz = vs / abs(dz) if abs(dz) > 1e-12 else float("inf")

        max_steps = int(math.ceil((max_range_m - min_range_m) / vs * 3.0)) + 8
        with self._lock:
            if not self._voxels:
                return None
            for _ in range(max_steps):
                if t > max_range_m:
                    break
                t_next = min(tx, ty, tz)
                nbr_xy = 1 if t >= 6.0 else 0
                hit = self.has_occupied_near_xy(ix, iy, iz, radius_xy=nbr_xy)
                if hit is None and t >= 7.5 and dz >= -0.06:
                    hit = self.has_occupied_near_xy(ix, iy, iz + 1, radius_xy=nbr_xy) or self.has_occupied_near_xy(
                        ix, iy, iz - 1, radius_xy=nbr_xy
                    )
                if hit is not None:
                    hx, hy, hz = hit
                    _, z_actual = self._voxels[hit]
                    t_hit = t
                    if dz < -0.02 and (hx, hy, hz + 1) not in self._voxels:
                        t_z = (z_actual - oz) / dz
                        if t <= t_z <= t_next + 1e-6:
                            t_hit = t_z
                        elif t_z > t_next:
                            # Defer only across continuous flat floors; never tunnel through a stair tread
                            # whose next cell along the ray is empty (under the next higher step).
                            if tx <= ty and tx <= tz:
                                next_key = (ix + step_x, iy, iz)
                            elif ty <= tz:
                                next_key = (ix, iy + step_y, iz)
                            else:
                                next_key = (ix, iy, iz + step_z)
                            if next_key in self._voxels:
                                if tx <= ty and tx <= tz:
                                    t = tx
                                    ix += step_x
                                    tx += tdx
                                elif ty <= tz:
                                    t = ty
                                    iy += step_y
                                    ty += tdy
                                else:
                                    t = tz
                                    iz += step_z
                                    tz += tdz
                                continue
                    return (ox + dx * t_hit, oy + dy * t_hit, oz + dz * t_hit), hit
                if tx <= ty and tx <= tz:
                    t = tx
                    ix += step_x
                    tx += tdx
                elif ty <= tz:
                    t = ty
                    iy += step_y
                    ty += tdy
                else:
                    t = tz
                    iz += step_z
                    tz += tdz
        return None

    def raycast(
        self,
        origin_xyz: np.ndarray,
        dir_unit: np.ndarray,
        *,
        min_range_m: float = 0.45,
        max_range_m: float = 16.0,
    ) -> tuple[float, float, float] | None:
        """3D Amanatides-Woo DDA traversal with range-adaptive sparse-beam neighborhood."""
        res = self._raycast_with_voxel(origin_xyz, dir_unit, min_range_m=min_range_m, max_range_m=max_range_m)
        return res[0] if res is not None else None


class LidarPixelRaycaster:
    """Projects ``Move(i, u, v)`` into a world-fixed 3D target ``g_t``."""

    def __init__(
        self,
        voxel_map: RollingLidarVoxelMap,
        *,
        support_height_m: float = 0.35,
        min_goal_range_m: float = 0.45,
        max_goal_range_m: float = 12.0,
        wall_standoff_m: float = 0.65,
        ground_hit_band_m: float = 0.45,
    ) -> None:
        self.voxel_map = voxel_map
        self.support_height_m = float(support_height_m)
        self.min_goal_range_m = float(min_goal_range_m)
        self.max_goal_range_m = float(max_goal_range_m)
        self.wall_standoff_m = float(wall_standoff_m)
        self.ground_hit_band_m = float(ground_hit_band_m)

    def project_pixel_to_3d(
        self,
        ticket: ObservationTicket,
        view_idx: int,
        u_norm: float,
        v_norm: float,
        *,
        standoff_m: float | None = None,
    ) -> RaycastGoal:
        if not (math.isfinite(u_norm) and math.isfinite(v_norm)):
            return RaycastGoal(ok=False, reason="non_finite_pixel", obs_id=ticket.obs_id, view_idx=view_idx)
        if not (0.0 <= u_norm <= 1.0 and 0.0 <= v_norm <= 1.0):
            return RaycastGoal(ok=False, reason="pixel_out_of_bounds", obs_id=ticket.obs_id, view_idx=view_idx)

        view = ticket.get_view(view_idx)
        if view is None:
            return RaycastGoal(ok=False, reason="unknown_view_idx", obs_id=ticket.obs_id, view_idx=view_idx)

        intr = view.intrinsics
        px = (intr.width - 1) * float(u_norm)
        py = (intr.height - 1) * float(v_norm)
        ray_cam = np.array(
            [(px - intr.cx) / intr.fx, (py - intr.cy) / intr.fy, 1.0],
            dtype=np.float64,
        )
        ray_cam /= max(1e-12, float(np.linalg.norm(ray_cam)))

        T = view.T_world_cam
        origin = T[:3, 3].astype(np.float64)
        ray_world = T[:3, :3] @ ray_cam
        ray_world /= max(1e-12, float(np.linalg.norm(ray_world)))

        ray_res = self.voxel_map._raycast_with_voxel(
            origin,
            ray_world,
            min_range_m=self.min_goal_range_m,
            max_range_m=self.max_goal_range_m + 4.0,
        )
        hit_xyz: tuple[float, float, float] | None = ray_res[0] if ray_res is not None else None
        hit_voxel: tuple[int, int, int] | None = ray_res[1] if ray_res is not None else None
        source = "lidar_voxel"

        if hit_xyz is None and view.depth_m is not None:
            hit_xyz = self._sample_rgbd_hit(view.depth_m, px, py, intr, T)
            if hit_xyz is not None:
                source = "rgbd_depth"

        body = ticket.body_pose
        ground_z = body.z - self.support_height_m
        if hit_xyz is None and ray_world[2] < -0.025:
            lam = (ground_z - float(origin[2])) / float(ray_world[2])
            if self.min_goal_range_m <= lam <= 35.0:
                eff_lam = min(lam, self.max_goal_range_m)
                pt = origin + eff_lam * ray_world
                hit_xyz = (float(pt[0]), float(pt[1]), ground_z)
                source = "ground_plane"

        if hit_xyz is None:
            return RaycastGoal(
                ok=False,
                reason="ray_missed_geometry_and_ground",
                obs_id=ticket.obs_id,
                view_idx=view_idx,
                u=u_norm,
                v=v_norm,
            )

        dx = hit_xyz[0] - body.x
        dy = hit_xyz[1] - body.y
        planar = math.hypot(dx, dy)
        if planar < 1e-4:
            return RaycastGoal(
                ok=False,
                reason="degenerate_planar_ray",
                obs_id=ticket.obs_id,
                view_idx=view_idx,
                u=u_norm,
                v=v_norm,
            )

        if source == "ground_plane":
            is_walkable = True
        else:
            is_walkable = self.voxel_map.is_walkable_surface(
                hit_xyz,
                ground_z=ground_z,
                planar_dist_m=planar,
                robot_xy=(body.x, body.y),
                hit_voxel=hit_voxel,
                ground_band_m=self.ground_hit_band_m,
            )
        eff_standoff = (
            float(standoff_m)
            if standoff_m is not None
            else (0.0 if is_walkable else self.wall_standoff_m)
        )
        if not is_walkable and eff_standoff > 0.0 and planar < 0.25:
            return RaycastGoal(
                ok=False,
                reason="wall_too_close",
                obs_id=ticket.obs_id,
                view_idx=view_idx,
                u=u_norm,
                v=v_norm,
                hit_xyz=(round(hit_xyz[0], 3), round(hit_xyz[1], 3), round(hit_xyz[2], 3)),
                source=source,
            )
        travel = max(self.min_goal_range_m, min(self.max_goal_range_m, planar - max(0.0, eff_standoff)))
        if planar < eff_standoff + self.min_goal_range_m and eff_standoff > 0.0:
            travel = max(0.0, min(planar - 0.15, planar * 0.5))

        ux, uy = dx / planar, dy / planar
        gx = body.x + ux * travel
        gy = body.y + uy * travel
        if is_walkable:
            target_z = hit_xyz[2] + self.support_height_m
            gz = body.z + (target_z - body.z) * (travel / planar) if travel < planar else target_z
        else:
            gz = body.z
        goal_yaw = math.atan2(uy, ux)

        return RaycastGoal(
            ok=True,
            goal_xyz=(round(gx, 3), round(gy, 3), round(gz, 3)),
            hit_xyz=(round(hit_xyz[0], 3), round(hit_xyz[1], 3), round(hit_xyz[2], 3)),
            goal_yaw_rad=goal_yaw,
            distance_m=round(travel, 3),
            source=source,
            obs_id=ticket.obs_id,
            view_idx=view_idx,
            u=u_norm,
            v=v_norm,
        )

    @staticmethod
    def _sample_rgbd_hit(
        depth_m: np.ndarray,
        px: float,
        py: float,
        intr: CameraIntrinsics,
        T_world_cam: np.ndarray,
    ) -> tuple[float, float, float] | None:
        h, w = depth_m.shape[:2]
        cx_i = int(round(px))
        cy_i = int(round(py))
        x0, x1 = max(0, cx_i - 2), min(w, cx_i + 3)
        y0, y1 = max(0, cy_i - 2), min(h, cy_i + 3)
        patch = np.asarray(depth_m[y0:y1, x0:x1], dtype=np.float64).reshape(-1)
        valid = patch[np.isfinite(patch) & (patch >= 0.35) & (patch <= 6.0)]
        if valid.size == 0:
            return None
        z_cam = float(np.median(valid))
        pt_cam = np.array(
            [((px - intr.cx) / intr.fx) * z_cam, ((py - intr.cy) / intr.fy) * z_cam, z_cam],
            dtype=np.float64,
        )
        pt_w = T_world_cam[:3, :3] @ pt_cam + T_world_cam[:3, 3]
        return (float(pt_w[0]), float(pt_w[1]), float(pt_w[2]))
