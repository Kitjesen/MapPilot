"""Capture-time pixel back-projection and 3D LiDAR DDA raycasting for Move(i, u, v)."""

from __future__ import annotations

import math
from dataclasses import dataclass

from decision.openxnav.observation import CameraIntrinsics, ObservationTicket
from decision.openxnav.pose_buffer import Pose3D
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
    """Lightweight rolling 3D LiDAR occupancy voxel set in world/map frame.

    Ingests registered LiDAR clouds (body or world frame) at 10 Hz into a bounded
    spatial hash around the robot so pixel rays resolve metric 3D targets outdoors
    in bright sunlight and at 10-20 m range where RGB-D depth fails.
    """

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

    def __len__(self) -> int:
        return len(self._voxels)

    def clear(self) -> None:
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
        voxels = self._voxels
        for row, idx in zip(unique_keys, first_idx):
            voxels[(int(row[0]), int(row[1]), int(row[2]))] = (stamp_s, float(pts[int(idx), 2]))

        # Prune distant voxels when robot moves > 2 m or cap exceeded.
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

    def raycast(
        self,
        origin_xyz: np.ndarray,
        dir_unit: np.ndarray,
        *,
        min_range_m: float = 0.45,
        max_range_m: float = 16.0,
    ) -> tuple[float, float, float] | None:
        """3D Amanatides-Woo DDA traversal with range-adaptive sparse-beam neighborhood."""
        if not self._voxels:
            return None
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
        for _ in range(max_steps):
            if t > max_range_m:
                break
            t_next = min(tx, ty, tz)
            # Keep Z exact so shallow grazing floor rays never snag a voxel above the ground;
            # allow 1-cell horizontal XY tolerance beyond 6 m for sparse distant Mid-360 beams.
            nbr_xy = 1 if t >= 6.0 else 0
            hit = self.has_occupied_near_xy(ix, iy, iz, radius_xy=nbr_xy)
            if hit is not None:
                _, z_actual = self._voxels[hit]
                t_hit = t
                # Sub-voxel refinement: when a downward ray hits a floor voxel whose surface sits
                # below the voxel's top face, intersect at z_actual within [t, t_next].
                if dz < -0.02:
                    t_z = (z_actual - oz) / dz
                    if t <= t_z <= t_next + 1e-6:
                        t_hit = t_z
                    elif t_z > t_next:
                        # Ray exits sideways above the actual floor height inside this voxel; continue!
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
                return (ox + dx * t_hit, oy + dy * t_hit, oz + dz * t_hit)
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


class LidarPixelRaycaster:
    """Projects OpenXNav ``Move(i, u, v)`` into a world-fixed 3D target ``g_t``.

    Uses exact capture-time camera extrinsics ``ticket.views[i].T_world_cam`` so
    the target point remains anchored in 3D space even when the robot moves or
    turns during VLM inference.
    """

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

        # 1. Primary: 3D LiDAR occupancy voxel DDA raycast (works outdoors & up to 16 m).
        hit_xyz: tuple[float, float, float] | None = self.voxel_map.raycast(
            origin,
            ray_world,
            min_range_m=self.min_goal_range_m,
            max_range_m=self.max_goal_range_m + 4.0,
        )
        source = "lidar_voxel"

        # 2. Secondary: close-range RGB-D depth fallback if LiDAR missed (e.g. glass/indoor).
        if hit_xyz is None and view.depth_m is not None:
            hit_xyz = self._sample_rgbd_hit(view.depth_m, px, py, intr, T)
            if hit_xyz is not None:
                source = "rgbd_depth"

        # 3. Tertiary: local ground plane intersection for smooth downward ground clicks.
        # Clamp distant outdoor road clicks (up to 35 m) to max_goal_range_m along the ray.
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

        # Pull back standoff if the clicked surface is an elevated obstacle/wall rather than floor.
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

        is_floor_hit = abs(hit_xyz[2] - ground_z) <= self.ground_hit_band_m
        eff_standoff = (
            float(standoff_m)
            if standoff_m is not None
            else (0.0 if is_floor_hit else self.wall_standoff_m)
        )
        travel = max(self.min_goal_range_m, min(self.max_goal_range_m, planar - max(0.0, eff_standoff)))
        if planar < eff_standoff + self.min_goal_range_m and eff_standoff > 0.0:
            travel = max(0.35, planar * 0.5)

        ux, uy = dx / planar, dy / planar
        gx = body.x + ux * travel
        gy = body.y + uy * travel
        # Keep goal Z smoothly tied to floor elevation when hitting ground/ramp/stairs.
        gz = hit_xyz[2] + self.support_height_m if is_floor_hit else body.z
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
