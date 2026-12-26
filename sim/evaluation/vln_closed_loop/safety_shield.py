"""3D MuJoCo geometry safety shield and capture-time pose alignment for VLN eval.

Mirrors LingTu's production motion-safety split: the visual policy proposes a
robot-local SE(2) trajectory chunk, capture-time odometry aligns it to the
current robot pose, and 3D MuJoCo collision geometry authorizes, deflects, or
halts motion.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import mujoco
import numpy as np

from sim.tools.vln_sim.contracts import EmbodimentSpec, resolve_thunder_embodiment

_PROBE_BODY_NAME = "__shield_probe__"
_PROBE_GEOM_NAME = "__shield_probe_geom__"
_DEFAULT_ROBOT_PREFIXES = ("robot__", "robot_placeholder", "base_link")
_DEFLECT_ANGLES_DEG: tuple[float, ...] = (
    10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 40.0, -40.0, 50.0, -50.0, 60.0, -60.0
)
_FLOOR_CLEAR_M = 0.08
_STEP_CLEAR_M = 0.12
_HEAD_MARGIN_M = 0.05
_OVERHEAD_IGNORE_M = 0.45


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _clip_cmd_vel(
    cmd: tuple[float, float, float],
    embodiment: EmbodimentSpec,
    *,
    dt_s: float = 0.1,
    prev_cmd: tuple[float, float, float] | None = None,
    max_lin_acc: float = 2.5,
    max_ang_acc: float = 4.0,
) -> tuple[float, float, float]:
    vx, vy, wz = float(cmd[0]), float(cmd[1]), float(cmd[2])
    if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
        return (0.0, 0.0, 0.0)

    if prev_cmd is not None and dt_s > 0.0:
        dvx = vx - float(prev_cmd[0])
        dvy = vy - float(prev_cmd[1])
        dv_norm = math.hypot(dvx, dvy)
        dv_lim = max_lin_acc * dt_s
        if dv_norm > dv_lim and dv_norm > 1e-9:
            scale = dv_lim / dv_norm
            vx = float(prev_cmd[0]) + dvx * scale
            vy = float(prev_cmd[1]) + dvy * scale
        dw_lim = max_ang_acc * dt_s
        dw = max(-dw_lim, min(dw_lim, wz - float(prev_cmd[2])))
        wz = float(prev_cmd[2]) + dw

    lin_speed = math.hypot(vx, vy)
    if lin_speed > embodiment.max_lin_vel_mps:
        scale = embodiment.max_lin_vel_mps / lin_speed
        vx *= scale
        vy *= scale
    wz = max(-embodiment.max_ang_vel_radps, min(embodiment.max_ang_vel_radps, wz))
    return (vx, vy, wz)


def project_body_to_world(
    waypoints_se2: Sequence[Sequence[float]] | np.ndarray,
    capture_pose_xyzyaw: Sequence[float],
) -> np.ndarray:
    """Anchor robot-local SE(2) waypoints [fwd, lat, dyaw] to capture-time world pose.

    Returns an ``(H, 4)`` float64 array of ``[world_x, world_y, world_z, world_yaw]``.
    """
    if len(capture_pose_xyzyaw) < 4:
        raise ValueError("capture_pose_xyzyaw must have 4 elements (x, y, z, yaw)")
    cx, cy, cz, cyaw = (float(capture_pose_xyzyaw[i]) for i in range(4))
    if not all(math.isfinite(v) for v in (cx, cy, cz, cyaw)):
        raise ValueError("capture_pose_xyzyaw must contain finite numbers")

    if len(waypoints_se2) == 0:
        return np.empty((0, 4), dtype=np.float64)

    wp = np.asarray(waypoints_se2, dtype=np.float64)
    if wp.ndim != 2 or wp.shape[1] < 3:
        raise ValueError(f"waypoints_se2 must have shape (H, 3), got {wp.shape}")
    if not np.isfinite(wp[:, :3]).all():
        raise ValueError("waypoints_se2 must contain only finite values")

    c, s = math.cos(cyaw), math.sin(cyaw)
    fwd = wp[:, 0]
    lat = wp[:, 1]
    dyaw = wp[:, 2]

    wx = cx + c * fwd - s * lat
    wy = cy + s * fwd + c * lat
    wz = np.full(len(wp), cz, dtype=np.float64)
    wyaw = (cyaw + dyaw + math.pi) % (2.0 * math.pi) - math.pi
    return np.column_stack((wx, wy, wz, wyaw))


def select_aligned_target(
    world_traj: Sequence[Sequence[float]] | np.ndarray,
    current_pose_xyzyaw: Sequence[float],
    lookahead_steps: int = 3,
    *,
    embodiment: EmbodimentSpec | None = None,
    dt_s: float = 0.1,
    prev_cmd: tuple[float, float, float] | None = None,
    max_lin_acc: float = 2.5,
    max_ang_acc: float = 4.0,
) -> tuple[float, float, float]:
    """Compute velocity command ``(vx, vy, wz)`` tracking a capture-anchored world path."""
    if len(current_pose_xyzyaw) < 4:
        raise ValueError("current_pose_xyzyaw must have 4 elements (x, y, z, yaw)")
    cur_x, cur_y, _cur_z, cur_yaw = (float(current_pose_xyzyaw[i]) for i in range(4))
    if not all(math.isfinite(v) for v in (cur_x, cur_y, cur_yaw)):
        raise ValueError("current_pose_xyzyaw must contain finite numbers")
    if dt_s <= 0.0 or not math.isfinite(dt_s):
        raise ValueError(f"dt_s must be positive and finite, got {dt_s}")

    if len(world_traj) == 0:
        return (0.0, 0.0, 0.0)

    traj = np.asarray(world_traj, dtype=np.float64)
    if traj.ndim != 2 or traj.shape[1] < 3:
        raise ValueError(f"world_traj must have shape (H, 4) or (H, 3), got {traj.shape}")
    if not np.isfinite(traj).all():
        raise ValueError("world_traj must contain only finite values")

    spec = embodiment or resolve_thunder_embodiment()
    yaw_col = 3 if traj.shape[1] >= 4 else 2

    dists = np.hypot(traj[:, 0] - cur_x, traj[:, 1] - cur_y)
    i_near = int(np.argmin(dists))
    dist_near = float(dists[i_near])
    la = max(0, int(lookahead_steps))
    i_tgt = min(len(traj) - 1, i_near + la)

    # Cumulative chunks usually start at t + dt_s; account for the first step gap at i_near == 0.
    step_span = i_tgt - i_near
    if i_near == 0 and dist_near > 0.03:
        step_span += 1
    tau = max(dt_s, max(1, step_span) * dt_s)

    dx_w = float(traj[i_tgt, 0]) - cur_x
    dy_w = float(traj[i_tgt, 1]) - cur_y
    c, s = math.cos(cur_yaw), math.sin(cur_yaw)
    dx_b = c * dx_w + s * dy_w
    dy_b = -s * dx_w + c * dy_w

    yaw_err = _wrap_angle(float(traj[i_tgt, yaw_col]) - cur_yaw)
    if math.hypot(dx_b, dy_b) < 0.015 and abs(yaw_err) < 0.015:
        return _clip_cmd_vel(
            (0.0, 0.0, 0.0),
            spec,
            dt_s=dt_s,
            prev_cmd=prev_cmd,
            max_lin_acc=max_lin_acc,
            max_ang_acc=max_ang_acc,
        )

    raw_cmd = (dx_b / tau, dy_b / tau, yaw_err / tau)
    return _clip_cmd_vel(
        raw_cmd,
        spec,
        dt_s=dt_s,
        prev_cmd=prev_cmd,
        max_lin_acc=max_lin_acc,
        max_ang_acc=max_ang_acc,
    )


@dataclass(frozen=True)
class ShieldDecision:
    """Authorized motion command and 3D safety clearance telemetry."""

    cmd_vel: tuple[float, float, float]
    intervened: bool
    stopped: bool
    min_clearance_m: float
    deflection_rad: float
    reason: str


def _geom_z_bounds(model: mujoco.MjModel, data: mujoco.MjData, gid: int) -> tuple[float, float]:
    cz = float(data.geom_xpos[gid, 2])
    rot = data.geom_xmat[gid].reshape(3, 3)
    sz = model.geom_size[gid]
    gtype = int(model.geom_type[gid])
    if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
        hz = abs(float(rot[2, 0])) * float(sz[0]) + abs(float(rot[2, 1])) * float(sz[1]) + abs(float(rot[2, 2])) * float(sz[2])
    elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        hz = float(sz[0])
    elif gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
        r22 = float(rot[2, 2])
        hz = float(sz[0]) * math.sqrt(max(0.0, 1.0 - r22 * r22)) + abs(r22) * float(sz[1])
    elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
        hz = float(sz[0]) + abs(float(rot[2, 2])) * float(sz[1])
    elif gtype == int(mujoco.mjtGeom.mjGEOM_ELLIPSOID):
        hz = math.sqrt(
            (float(rot[2, 0]) * float(sz[0])) ** 2
            + (float(rot[2, 1]) * float(sz[1])) ** 2
            + (float(rot[2, 2]) * float(sz[2])) ** 2
        )
    else:
        hz = float(model.geom_rbound[gid])
    return cz - hz, cz + hz


def _cylinder_to_geom_clearance(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    gid: int,
    px: float,
    py: float,
    pz: float,
    radius_m: float,
    half_h: float,
) -> float:
    """Analytic fallback distance between a vertical cylinder probe and a MuJoCo geom."""
    cx, cy, cz = (float(v) for v in data.geom_xpos[gid])
    gtype = int(model.geom_type[gid])
    sz = model.geom_size[gid]
    zmin, zmax = _geom_z_bounds(model, data, gid)
    dz = max(0.0, zmin - (pz + half_h), (pz - half_h) - zmax)

    if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
        rot = data.geom_xmat[gid].reshape(3, 3)
        rel = np.array([px - cx, py - cy, pz - cz], dtype=np.float64)
        local = rot.T @ rel
        # Approximate cylinder-vs-OBB distance conservatively along XY + Z.
        clamped = np.clip(local, -sz[:3], sz[:3])
        diff_w = rot @ (local - clamped)
        d_xy = math.hypot(float(diff_w[0]), float(diff_w[1])) - radius_m
        d_z = abs(float(diff_w[2])) - half_h
        if d_xy > 0.0 and d_z > 0.0:
            return math.hypot(d_xy, d_z)
        if np.all(np.abs(local) <= sz[:3]):
            pen = -float(np.min(sz[:3] - np.abs(local)))
            return pen - radius_m
        return max(d_xy, d_z)

    if gtype in (int(mujoco.mjtGeom.mjGEOM_CYLINDER), int(mujoco.mjtGeom.mjGEOM_CAPSULE), int(mujoco.mjtGeom.mjGEOM_SPHERE)):
        d_xy = math.hypot(px - cx, py - cy) - (radius_m + float(sz[0]))
        if d_xy > 0.0 and dz > 0.0:
            return math.hypot(d_xy, dz)
        return max(d_xy, dz) if dz > 0.0 else d_xy

    return math.hypot(px - cx, py - cy) - (radius_m + float(model.geom_rbound[gid]))


def _attach_probe_to_spec(spec: mujoco.MjSpec, radius_m: float, half_h: float) -> mujoco.MjModel:
    probe_body = spec.worldbody.add_body(
        name=_PROBE_BODY_NAME,
        mocap=True,
        pos=[0.0, 0.0, _STEP_CLEAR_M + half_h],
    )
    probe_body.add_geom(
        name=_PROBE_GEOM_NAME,
        type=mujoco.mjtGeom.mjGEOM_CYLINDER,
        size=[float(radius_m), float(half_h), 0.0],
        contype=0,
        conaffinity=0,
        group=5,
        rgba=[0.0, 0.0, 0.0, 0.0],
    )
    return spec.compile()


class SafetyShield3D:
    """Swept 3D MuJoCo body-envelope clearance guard and heading deflector."""

    def __init__(
        self,
        model: mujoco.MjModel,
        *,
        embodiment: EmbodimentSpec | None = None,
        min_clearance_m: float = 0.08,
        floor_z_m: float = 0.0,
        horizon_s: float = 1.0,
        sweep_steps: int = 10,
        dt_s: float = 0.1,
        robot_body_prefixes: tuple[str, ...] = _DEFAULT_ROBOT_PREFIXES,
        max_lin_acc: float = 2.5,
        max_ang_acc: float = 4.0,
        _private_model: bool = False,
    ) -> None:
        if min_clearance_m < 0.0 or horizon_s <= 0.0 or sweep_steps < 1 or dt_s <= 0.0:
            raise ValueError("invalid SafetyShield3D timing or clearance parameters")

        self.embodiment = embodiment or resolve_thunder_embodiment()
        self.min_clearance_m = float(min_clearance_m)
        self.floor_z_m = float(floor_z_m)
        self.horizon_s = float(horizon_s)
        self.sweep_steps = int(sweep_steps)
        self.dt_s = float(dt_s)
        self.max_lin_acc = float(max_lin_acc)
        self.max_ang_acc = float(max_ang_acc)
        self._private_model = bool(_private_model)

        self._model = model
        self._data = mujoco.MjData(model)
        mujoco.mj_forward(self._model, self._data)

        self._half_h = max(0.08, 0.5 * (self.embodiment.height_m + _HEAD_MARGIN_M - _STEP_CLEAR_M))
        self._probe_rbound = math.hypot(self.embodiment.radius_m, self._half_h)

        self._probe_gid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, _PROBE_GEOM_NAME))
        self._probe_mocap_id = (
            int(model.body_mocapid[model.geom_bodyid[self._probe_gid]])
            if self._probe_gid >= 0
            else -1
        )

        self._obstacle_gids: np.ndarray = np.empty(0, dtype=np.int32)
        self._obstacle_gid_set: frozenset[int] = frozenset()
        self._obs_xpos: np.ndarray = np.empty((0, 3), dtype=np.float64)
        self._obs_rbound: np.ndarray = np.empty(0, dtype=np.float64)
        self._mocap_name_to_id: dict[str, int] = {}
        self._collect_obstacle_geoms(robot_body_prefixes)

        # On a shield-owned model, place only obstacle collision geoms in group 0 for clean mj_ray queries.
        if self._private_model:
            self._model.geom_group[:] = 5
            if len(self._obstacle_gids) > 0:
                self._model.geom_group[self._obstacle_gids] = 0
            self._ray_group = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        else:
            self._ray_group = np.array([1, 1, 0, 1, 1, 0], dtype=np.uint8)

        self.interventions: int = 0
        self.intervention_log: list[str] = []
        self._prev_cmd: tuple[float, float, float] | None = None

    @classmethod
    def from_mjcf(
        cls,
        mjcf_path: Path | str,
        *,
        embodiment: EmbodimentSpec | None = None,
        **kwargs,
    ) -> SafetyShield3D:
        """Load a world MJCF and attach an invisible mocap 3D body-envelope probe."""
        path = Path(mjcf_path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f"MJCF file not found: {path}")
        spec_emb = embodiment or resolve_thunder_embodiment()
        half_h = max(0.08, 0.5 * (spec_emb.height_m + _HEAD_MARGIN_M - _STEP_CLEAR_M))
        mj_spec = mujoco.MjSpec.from_file(str(path))
        model = _attach_probe_to_spec(mj_spec, spec_emb.radius_m, half_h)
        return cls(model, embodiment=spec_emb, _private_model=True, **kwargs)

    @classmethod
    def from_xml_string(
        cls,
        xml: str,
        *,
        embodiment: EmbodimentSpec | None = None,
        **kwargs,
    ) -> SafetyShield3D:
        """Load a synthetic MJCF XML string and attach an invisible mocap probe."""
        spec_emb = embodiment or resolve_thunder_embodiment()
        half_h = max(0.08, 0.5 * (spec_emb.height_m + _HEAD_MARGIN_M - _STEP_CLEAR_M))
        mj_spec = mujoco.MjSpec.from_string(xml)
        model = _attach_probe_to_spec(mj_spec, spec_emb.radius_m, half_h)
        return cls(model, embodiment=spec_emb, _private_model=True, **kwargs)

    @property
    def obstacle_geom_ids(self) -> tuple[int, ...]:
        return tuple(int(g) for g in self._obstacle_gids)

    def reset(self) -> None:
        self.interventions = 0
        self.intervention_log.clear()
        self._prev_cmd = None

    def _is_robot_body(self, body_id: int, prefixes: tuple[str, ...]) -> bool:
        b = int(body_id)
        while b > 0:
            name = mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_BODY, b) or ""
            if any(name.startswith(p) for p in prefixes):
                return True
            b = int(self._model.body_parentid[b])
        return False

    def _collect_obstacle_geoms(self, robot_body_prefixes: tuple[str, ...]) -> None:
        m, d = self._model, self._data
        ceiling_cut = self.floor_z_m + self.embodiment.height_m + _OVERHEAD_IGNORE_M
        floor_cut = self.floor_z_m + _FLOOR_CLEAR_M

        for bid in range(1, m.nbody):
            mid = int(m.body_mocapid[bid])
            if mid >= 0 and mid != self._probe_mocap_id:
                bname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, bid)
                if bname:
                    self._mocap_name_to_id[bname] = mid

        obs: list[int] = []
        for gid in range(m.ngeom):
            if gid == self._probe_gid:
                continue
            if int(m.geom_contype[gid]) == 0:
                continue
            if int(m.geom_group[gid]) == 2:
                continue
            gtype = int(m.geom_type[gid])
            if gtype in (int(mujoco.mjtGeom.mjGEOM_PLANE), int(mujoco.mjtGeom.mjGEOM_HFIELD)):
                continue
            if self._is_robot_body(int(m.geom_bodyid[gid]), robot_body_prefixes):
                continue

            zmin, zmax = _geom_z_bounds(m, d, gid)
            if zmax <= floor_cut or zmin >= ceiling_cut:
                continue
            obs.append(gid)

        self._obstacle_gids = np.asarray(obs, dtype=np.int32)
        self._obstacle_gid_set = frozenset(obs)
        self._refresh_obstacle_cache()

    def _refresh_obstacle_cache(self) -> None:
        if len(self._obstacle_gids) == 0:
            self._obs_xpos = np.empty((0, 3), dtype=np.float64)
            self._obs_rbound = np.empty(0, dtype=np.float64)
            return
        self._obs_xpos = self._data.geom_xpos[self._obstacle_gids].copy()
        self._obs_rbound = self._model.geom_rbound[self._obstacle_gids].copy()

    def sync_dynamic_bodies(
        self,
        sim_data: mujoco.MjData,
        sim_model: mujoco.MjModel | None = None,
    ) -> None:
        """Mirror moving mocap actors (e.g., pedestrians) into the shield query state."""
        if not self._mocap_name_to_id:
            return
        src_model = sim_model or self._model
        updated = False
        for bname, dst_mid in self._mocap_name_to_id.items():
            src_bid = int(mujoco.mj_name2id(src_model, mujoco.mjtObj.mjOBJ_BODY, bname))
            if src_bid < 0:
                continue
            src_mid = int(src_model.body_mocapid[src_bid])
            if src_mid < 0:
                continue
            self._data.mocap_pos[dst_mid] = sim_data.mocap_pos[src_mid]
            self._data.mocap_quat[dst_mid] = sim_data.mocap_quat[src_mid]
            updated = True
        if updated:
            mujoco.mj_kinematics(self._model, self._data)
            self._refresh_obstacle_cache()

    def _probe_center_z(self, pose_z: float) -> float:
        # Support both floor-referenced z (~0.0) and quadruped torso-referenced z (~0.46-0.55).
        ground_z = pose_z - 0.46 if pose_z >= self.floor_z_m + 0.25 else pose_z
        ground_z = max(self.floor_z_m, ground_z)
        return ground_z + _STEP_CLEAR_M + self._half_h

    def check_pose_clearance(self, x: float, y: float, z: float, *, max_dist: float = 2.5) -> float:
        """Signed 3D distance (m) from the robot body envelope to the nearest obstacle."""
        if len(self._obstacle_gids) == 0:
            return float(max_dist)

        pz = self._probe_center_z(z)
        dx = self._obs_xpos[:, 0] - x
        dy = self._obs_xpos[:, 1] - y
        dz = self._obs_xpos[:, 2] - pz
        center_dist = np.sqrt(dx * dx + dy * dy + dz * dz)
        cand_idx = np.flatnonzero(center_dist - self._obs_rbound - self._probe_rbound < max_dist)
        if len(cand_idx) == 0:
            return float(max_dist)

        min_dist = float(max_dist)
        if self._probe_gid >= 0 and self._probe_mocap_id >= 0:
            self._data.mocap_pos[self._probe_mocap_id] = (x, y, pz)
            self._data.mocap_quat[self._probe_mocap_id] = (1.0, 0.0, 0.0, 0.0)
            mujoco.mj_kinematics(self._model, self._data)
            for idx in cand_idx:
                gid = int(self._obstacle_gids[idx])
                dist = float(
                    mujoco.mj_geomDistance(self._model, self._data, self._probe_gid, gid, min_dist, None)
                )
                if dist < min_dist:
                    min_dist = dist
            return min_dist

        for idx in cand_idx:
            gid = int(self._obstacle_gids[idx])
            dist = _cylinder_to_geom_clearance(
                self._model,
                self._data,
                gid,
                x,
                y,
                pz,
                self.embodiment.radius_m,
                self._half_h,
            )
            if dist < min_dist:
                min_dist = dist
        return min_dist

    def forward_ray_clearance(
        self,
        x: float,
        y: float,
        z: float,
        heading_rad: float,
        *,
        travel_dist_m: float = 0.0,
        max_range: float = 3.0,
    ) -> float:
        """Local 3-ray horizontal forward check via ``mj_ray`` against collision geoms."""
        if len(self._obstacle_gids) == 0:
            return float(max_range)

        pz = self._probe_center_z(z)
        origin = np.array([x, y, pz], dtype=np.float64)
        geomid = np.empty(1, dtype=np.int32)
        fan_angle = math.atan2(0.45 * self.embodiment.radius_m, max(travel_dist_m, 0.6))
        min_clr = float(max_range)

        for offset in (0.0, -fan_angle, fan_angle):
            ang = heading_rad + offset
            direction = np.array([math.cos(ang), math.sin(ang), 0.0], dtype=np.float64)
            hit = float(
                mujoco.mj_ray(
                    self._model,
                    self._data,
                    origin,
                    direction,
                    self._ray_group,
                    True,
                    -1,
                    geomid,
                )
            )
            if hit >= 0.0 and hit <= max_range:
                gid = int(geomid[0])
                if self._private_model or gid in self._obstacle_gid_set:
                    proj_hit = hit * math.cos(offset)
                    clr = proj_hit - travel_dist_m - self.embodiment.radius_m
                    if clr < min_clr:
                        min_clr = clr
        return min_clr

    def swept_clearance(
        self,
        cmd_vel: tuple[float, float, float],
        current_pose_xyzyaw: Sequence[float],
    ) -> float:
        """Minimum 3D body-envelope + raycast clearance over the 1 s candidate rollout."""
        min_clr, _end_clr = self._rollout_clearance(cmd_vel, current_pose_xyzyaw)
        return min_clr

    def _rollout_clearance(
        self,
        cmd_vel: tuple[float, float, float],
        current_pose_xyzyaw: Sequence[float],
    ) -> tuple[float, float]:
        x, y, z, yaw = (float(current_pose_xyzyaw[i]) for i in range(4))
        vx, vy, wz = cmd_vel
        dt = self.horizon_s / float(self.sweep_steps)
        min_clr = float("inf")
        end_clr = self.check_pose_clearance(x, y, z)

        px, py, pyaw = x, y, yaw
        mid_idx = max(1, self.sweep_steps // 2)
        mid_xy = (x, y)
        for step in range(1, self.sweep_steps + 1):
            c, s = math.cos(pyaw), math.sin(pyaw)
            px += (vx * c - vy * s) * dt
            py += (vx * s + vy * c) * dt
            pyaw += wz * dt
            clr = self.check_pose_clearance(px, py, z)
            if clr < min_clr:
                min_clr = clr
            end_clr = clr
            if step == mid_idx:
                mid_xy = (px, py)

        # Two chord raycasts prevent tunneling through thin partitions along curved arcs.
        for (sx, sy), (ex, ey) in (((x, y), mid_xy), (mid_xy, (px, py))):
            seg_len = math.hypot(ex - sx, ey - sy)
            if seg_len > 0.02:
                seg_yaw = math.atan2(ey - sy, ex - sx)
                ray_clr = self.forward_ray_clearance(
                    sx,
                    sy,
                    z,
                    seg_yaw,
                    travel_dist_m=seg_len,
                    max_range=seg_len + self.embodiment.radius_m + self.min_clearance_m + 0.5,
                )
                if ray_clr < min_clr:
                    min_clr = ray_clr
        return min_clr, end_clr

    def is_colliding(self, pose_xyzyaw: Sequence[float], *, margin_m: float = 0.0) -> bool:
        """Return True when the robot body envelope penetrates any obstacle geom."""
        x, y, z = float(pose_xyzyaw[0]), float(pose_xyzyaw[1]), float(pose_xyzyaw[2])
        return self.check_pose_clearance(x, y, z, max_dist=1.0) < margin_m

    def authorize(
        self,
        cmd_vel: Sequence[float],
        current_pose_xyzyaw: Sequence[float],
        *,
        is_stop: bool = False,
        is_wait: bool = False,
    ) -> ShieldDecision:
        """Authorize, deflect within [-60, +60] deg, or safely stop a velocity command."""
        x, y, z, _yaw = (float(current_pose_xyzyaw[i]) for i in range(4))
        if is_stop or is_wait:
            cur_clr = self.check_pose_clearance(x, y, z)
            self._prev_cmd = (0.0, 0.0, 0.0)
            return ShieldDecision(
                cmd_vel=(0.0, 0.0, 0.0),
                intervened=False,
                stopped=True,
                min_clearance_m=cur_clr,
                deflection_rad=0.0,
                reason="policy_stop" if is_stop else "policy_wait",
            )

        clipped = _clip_cmd_vel(
            (float(cmd_vel[0]), float(cmd_vel[1]), float(cmd_vel[2])),
            self.embodiment,
            dt_s=self.dt_s,
            prev_cmd=self._prev_cmd,
            max_lin_acc=self.max_lin_acc,
            max_ang_acc=self.max_ang_acc,
        )
        speed = math.hypot(clipped[0], clipped[1])
        if speed < 1e-3:
            cur_clr = self.check_pose_clearance(x, y, z)
            self._prev_cmd = clipped
            return ShieldDecision(
                cmd_vel=clipped,
                intervened=False,
                stopped=abs(clipped[2]) < 1e-3,
                min_clearance_m=cur_clr,
                deflection_rad=0.0,
                reason="ok_rotate",
            )

        cur_clr = self.check_pose_clearance(x, y, z)
        cand_clr, _ = self._rollout_clearance(clipped, current_pose_xyzyaw)
        if cand_clr >= self.min_clearance_m:
            self._prev_cmd = clipped
            return ShieldDecision(
                cmd_vel=clipped,
                intervened=False,
                stopped=False,
                min_clearance_m=cand_clr,
                deflection_rad=0.0,
                reason="ok",
            )

        # Trajectory violates clearance: search smooth deflections in [-60 deg, +60 deg].
        self.interventions += 1
        best_cmd: tuple[float, float, float] | None = None
        best_clr = -float("inf")
        best_score = -float("inf")
        best_delta = 0.0
        in_buffer = cur_clr < self.min_clearance_m

        for speed_scale in (0.85, 0.50):
            for deg in _DEFLECT_ANGLES_DEG:
                delta = math.radians(deg)
                cd, sd = math.cos(delta), math.sin(delta)
                dvx = speed_scale * (cd * clipped[0] - sd * clipped[1])
                dvy = 0.5 * speed_scale * (sd * clipped[0] + cd * clipped[1])
                dwz = max(
                    -self.embodiment.max_ang_vel_radps,
                    min(self.embodiment.max_ang_vel_radps, 1.6 * delta),
                )
                trial = (dvx, dvy, dwz)
                clr, end_clr = self._rollout_clearance(trial, current_pose_xyzyaw)
                feasible = clr >= self.min_clearance_m or (
                    in_buffer and clr >= max(0.0, cur_clr) and end_clr >= self.min_clearance_m
                )
                if feasible:
                    score = clr - 0.12 * abs(delta) + 0.08 * speed_scale
                    if score > best_score:
                        best_score = score
                        best_clr = clr
                        best_cmd = trial
                        best_delta = delta
            if best_cmd is not None:
                break

        if best_cmd is not None:
            reason = (
                f"deflect_{math.degrees(best_delta):+.0f}deg"
                f"_clr={cand_clr:.2f}m->{best_clr:.2f}m"
            )
            self.intervention_log.append(reason)
            self._prev_cmd = best_cmd
            return ShieldDecision(
                cmd_vel=best_cmd,
                intervened=True,
                stopped=False,
                min_clearance_m=best_clr,
                deflection_rad=best_delta,
                reason=reason,
            )

        reason = f"emergency_stop_clr={cand_clr:.2f}m"
        self.intervention_log.append(reason)
        self._prev_cmd = (0.0, 0.0, 0.0)
        return ShieldDecision(
            cmd_vel=(0.0, 0.0, 0.0),
            intervened=True,
            stopped=True,
            min_clearance_m=cand_clr,
            deflection_rad=0.0,
            reason=reason,
        )

    def authorize_waypoints(
        self,
        waypoints_se2: Sequence[Sequence[float]] | np.ndarray,
        capture_pose_xyzyaw: Sequence[float],
        current_pose_xyzyaw: Sequence[float],
        *,
        lookahead_steps: int = 3,
        is_stop: bool = False,
        is_wait: bool = False,
    ) -> ShieldDecision:
        """Align a capture-time SE(2) chunk to current pose and enforce 3D clearance."""
        if is_stop or is_wait:
            return self.authorize(
                (0.0, 0.0, 0.0),
                current_pose_xyzyaw,
                is_stop=is_stop,
                is_wait=is_wait,
            )
        world_traj = project_body_to_world(waypoints_se2, capture_pose_xyzyaw)
        raw_cmd = select_aligned_target(
            world_traj,
            current_pose_xyzyaw,
            lookahead_steps=lookahead_steps,
            embodiment=self.embodiment,
            dt_s=self.dt_s,
            prev_cmd=self._prev_cmd,
            max_lin_acc=self.max_lin_acc,
            max_ang_acc=self.max_ang_acc,
        )
        return self.authorize(raw_cmd, current_pose_xyzyaw)
