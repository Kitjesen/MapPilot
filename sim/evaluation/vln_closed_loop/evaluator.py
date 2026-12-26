"""Closed-loop MuJoCo VLN evaluation harness (kinematic+gait and Thunder V4 physics).

Evaluates pluggable VLN policies (Oracle, HTTP VLA, PerturbedNoise) over mutated
or synthetic MJCF worlds with live RGB-D rendering, optional 3D safety shielding,
and deterministic SR / SPL / NE / collision JSON reporting.
"""

from __future__ import annotations

import math
import time
import warnings
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol, Sequence

import cv2
import mujoco
import numpy as np

from decision.semantic_navigation.visual_policy import HTTPVLAPolicyClient
from sim.evaluation.vln_closed_loop.safety_shield import (
    SafetyShield3D,
    _geom_z_bounds,
    _wrap_angle,
    project_body_to_world,
    select_aligned_target,
)
from sim.tools.vln_sim.contracts import (
    DEFAULT_HORIZON,
    SCHEMA_VERSION,
    CameraModelSpec,
    CrowdSchedule,
    EmbodimentSpec,
    GaitJitterBank,
    IspDegradationSpec,
    RenderEpisodeJob,
    resolve_thunder_embodiment,
    write_json,
)
from sim.tools.vln_sim.gait.thunder_bank import (
    _resolve_default_assets,
    _rot_zyx,
    _rpy_from_rot,
    _rpy_from_wxyz,
    _sample_bin_periodic,
    build_synthetic_quadruped_bank,
)
from sim.tools.vln_sim.renderer.batch_filament import render_world_batch
from sim.tools.vln_sim.renderer.camera_proj import pose_to_camera_axes

VALID_EVAL_MODES = frozenset({"kinematic_gait", "thunder_physics"})
_CLASSIC_FAR_FALLBACK_M = 80.0
_THUNDER_CAM_LOCAL_XYZ = (0.44, 0.0, 0.14)


def _polyline_length_xy(points: Sequence[Sequence[float]]) -> float:
    if len(points) < 2:
        return 0.0
    total = 0.0
    for i in range(len(points) - 1):
        total += math.hypot(
            float(points[i + 1][0]) - float(points[i][0]),
            float(points[i + 1][1]) - float(points[i][1]),
        )
    return total


def _resample_polyline(points: Sequence[Sequence[float]], spacing_m: float = 0.10) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 2 or len(pts) == 0:
        raise ValueError("polyline must have at least one 2D/3D point")
    if pts.shape[1] == 2:
        pts = np.column_stack((pts, np.zeros(len(pts), dtype=np.float64)))
    if len(pts) == 1:
        return pts[:, :3].copy()

    out = [pts[0, :3]]
    for i in range(len(pts) - 1):
        a = pts[i, :3]
        b = pts[i + 1, :3]
        seg = math.hypot(float(b[0] - a[0]), float(b[1] - a[1]))
        if seg < 1e-6:
            continue
        n_steps = max(1, int(math.ceil(seg / spacing_m)))
        for k in range(1, n_steps + 1):
            alpha = float(k) / float(n_steps)
            out.append((1.0 - alpha) * a + alpha * b)
    return np.asarray(out, dtype=np.float64)


# ── Contracts & Policy Interface ─────────────────────────────────────────────


@dataclass(frozen=True)
class EpisodeSpec:
    """Single closed-loop evaluation episode specification."""

    episode_id: str
    world_mjcf: str
    instruction: str
    start_xyzyaw: tuple[float, float, float, float]
    goal_xyz: tuple[float, float, float]
    expert_waypoints_xyz: tuple[tuple[float, float, float], ...] = ()
    geodesic_length_m: float | None = None
    floor_z_m: float = 0.0
    mocap_schedule: CrowdSchedule | None = None
    seed: int = 0

    def __post_init__(self) -> None:
        if not self.episode_id:
            raise ValueError("episode_id must be non-empty")
        if len(self.start_xyzyaw) != 4 or not all(math.isfinite(float(v)) for v in self.start_xyzyaw):
            raise ValueError(f"invalid start_xyzyaw: {self.start_xyzyaw}")
        if len(self.goal_xyz) != 3 or not all(math.isfinite(float(v)) for v in self.goal_xyz):
            raise ValueError(f"invalid goal_xyz: {self.goal_xyz}")
        object.__setattr__(self, "world_mjcf", Path(self.world_mjcf).as_posix())

    @property
    def resolved_geodesic_m(self) -> float:
        if self.geodesic_length_m is not None and math.isfinite(self.geodesic_length_m) and self.geodesic_length_m >= 0.0:
            return float(self.geodesic_length_m)
        if len(self.expert_waypoints_xyz) >= 2:
            return _polyline_length_xy(self.expert_waypoints_xyz)
        return math.hypot(
            float(self.goal_xyz[0]) - float(self.start_xyzyaw[0]),
            float(self.goal_xyz[1]) - float(self.start_xyzyaw[1]),
        )


@dataclass(frozen=True)
class PolicyObservation:
    """Per-step egocentric observation delivered to a VLNPolicy."""

    rgb: np.ndarray
    depth_m: np.ndarray | None
    pose_xyzyaw: tuple[float, float, float, float]
    pose_6dof: tuple[float, float, float, float, float, float]
    instruction: str
    step_idx: int
    timestamp_s: float


@dataclass(frozen=True)
class PolicyAction:
    """Robot-local SE(2) trajectory chunk and stop/wait flags emitted by a VLNPolicy."""

    waypoints_se2: tuple[tuple[float, float, float], ...] = ()
    is_stop: bool = False
    is_wait: bool = False
    reason: str = ""


class VLNPolicy(Protocol):
    """Pluggable visual-language navigation policy protocol."""

    def reset(self, episode: EpisodeSpec) -> None: ...

    def predict(self, obs: PolicyObservation) -> PolicyAction: ...


@dataclass(frozen=True)
class EvalConfig:
    """Configuration for ClosedLoopEvaluator runs."""

    mode: str = "kinematic_gait"
    shield_enabled: bool = True
    dt_s: float = 0.1
    max_steps: int = 200
    success_radius_m: float = 0.75
    min_clearance_m: float = 0.08
    lookahead_steps: int = 3
    require_policy_stop: bool = False
    render_obs: bool = True
    render_depth: bool = True
    camera: CameraModelSpec = field(
        default_factory=lambda: CameraModelSpec(model="pinhole", width=320, height=180, hfov_deg=110.0)
    )
    embodiment: EmbodimentSpec = field(default_factory=resolve_thunder_embodiment)
    gait_bank: GaitJitterBank | None = None
    robot_xml: Path | None = None
    thunder_policy_path: Path | None = None
    snapshot_dir: Path | None = None
    snapshot_count: int = 3

    def __post_init__(self) -> None:
        if self.mode not in VALID_EVAL_MODES:
            raise ValueError(f"invalid mode {self.mode!r}; expected one of {sorted(VALID_EVAL_MODES)}")
        if self.dt_s <= 0.0 or self.max_steps < 1 or self.success_radius_m <= 0.0:
            raise ValueError("dt_s, max_steps, and success_radius_m must be positive")


@dataclass(frozen=True)
class EpisodeResult:
    """Measured closed-loop evaluation metrics for a single episode."""

    episode_id: str
    world_mjcf: str
    mode: str
    shield_enabled: bool
    success: bool
    sr: float
    spl: float
    ne_m: float
    path_length_m: float
    geodesic_length_m: float
    collision_count: int
    shield_interventions: int
    steps: int
    mean_policy_latency_ms: float
    fell: bool
    termination_reason: str
    final_pose_xyzyaw: tuple[float, float, float, float]
    min_clearance_m: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "episode_id": self.episode_id,
            "world_mjcf": Path(self.world_mjcf).as_posix(),
            "mode": self.mode,
            "shield_enabled": bool(self.shield_enabled),
            "success": bool(self.success),
            "SR": float(self.sr),
            "SPL": float(self.spl),
            "NE": float(self.ne_m),
            "path_length_m": float(self.path_length_m),
            "geodesic_length_m": float(self.geodesic_length_m),
            "collision_count": int(self.collision_count),
            "shield_interventions": int(self.shield_interventions),
            "steps": int(self.steps),
            "mean_policy_latency_ms": float(self.mean_policy_latency_ms),
            "fell": bool(self.fell),
            "termination_reason": self.termination_reason,
            "final_pose_xyzyaw": [float(v) for v in self.final_pose_xyzyaw],
            "min_clearance_m": float(self.min_clearance_m),
        }


@dataclass(frozen=True)
class EvalSummary:
    """Aggregated closed-loop benchmark metrics and deterministic JSON writer."""

    mode: str
    shield_enabled: bool
    num_episodes: int
    sr: float
    spl: float
    ne_m: float
    total_collisions: int
    mean_collisions: float
    total_shield_interventions: int
    mean_policy_latency_ms: float
    fall_count: int
    episodes: tuple[EpisodeResult, ...]
    snapshot_paths: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_VERSION,
            "mode": self.mode,
            "shield_enabled": bool(self.shield_enabled),
            "num_episodes": int(self.num_episodes),
            "SR": float(self.sr),
            "SPL": float(self.spl),
            "NE": float(self.ne_m),
            "total_collisions": int(self.total_collisions),
            "mean_collisions": float(self.mean_collisions),
            "total_shield_interventions": int(self.total_shield_interventions),
            "mean_policy_latency_ms": float(self.mean_policy_latency_ms),
            "fall_count": int(self.fall_count),
            "snapshot_paths": [Path(p).as_posix() for p in self.snapshot_paths],
            "episodes": [ep.to_dict() for ep in self.episodes],
        }

    def save_report(self, path: Path | str) -> Path:
        """Write deterministic UTF-8 ``eval_report.json`` with POSIX paths."""
        return write_json(Path(path), self.to_dict())


# ── Built-In Policies ────────────────────────────────────────────────────────


class OracleWaypointPolicy:
    """Reference policy following a precomputed 3D expert trajectory."""

    def __init__(
        self,
        *,
        cruise_speed_mps: float = 0.80,
        horizon: int = DEFAULT_HORIZON,
        dt_s: float = 0.1,
        stop_radius_m: float = 0.45,
        max_turn_radps: float = 1.4,
    ) -> None:
        self.cruise_speed_mps = float(cruise_speed_mps)
        self.horizon = int(horizon)
        self.dt_s = float(dt_s)
        self.stop_radius_m = float(stop_radius_m)
        self.max_turn_radps = float(max_turn_radps)
        self._path: np.ndarray = np.empty((0, 3), dtype=np.float64)
        self._goal_xy: tuple[float, float] = (0.0, 0.0)
        self._cursor: int = 0

    def reset(self, episode: EpisodeSpec) -> None:
        raw_pts: Sequence[Sequence[float]] = (
            episode.expert_waypoints_xyz
            if len(episode.expert_waypoints_xyz) >= 2
            else (episode.start_xyzyaw[:3], episode.goal_xyz)
        )
        self._path = _resample_polyline(raw_pts, spacing_m=0.10)
        self._goal_xy = (float(episode.goal_xyz[0]), float(episode.goal_xyz[1]))
        self._cursor = 0

    def predict(self, obs: PolicyObservation) -> PolicyAction:
        rx, ry, _rz, ryaw = obs.pose_xyzyaw
        dist_goal = math.hypot(self._goal_xy[0] - rx, self._goal_xy[1] - ry)
        if dist_goal <= self.stop_radius_m:
            return PolicyAction(waypoints_se2=(), is_stop=True, reason="oracle_goal_reached")

        if len(self._path) == 0:
            return PolicyAction(waypoints_se2=(), is_stop=True, reason="empty_path")

        n = len(self._path)
        lo = max(0, self._cursor - 5)
        hi = min(n, self._cursor + 45)
        win_d = np.hypot(self._path[lo:hi, 0] - rx, self._path[lo:hi, 1] - ry)
        local_idx = lo + int(np.argmin(win_d))
        if float(win_d[local_idx - lo]) > 1.5:
            all_d = np.hypot(self._path[:, 0] - rx, self._path[:, 1] - ry)
            local_idx = int(np.argmin(all_d))
        self._cursor = max(self._cursor, local_idx)

        step_stride = max(1, int(round((self.cruise_speed_mps * self.dt_s) / 0.10)))
        aim_idx = min(n - 1, local_idx + max(4, 3 * step_stride))
        aim_dx = float(self._path[aim_idx, 0]) - rx
        aim_dy = float(self._path[aim_idx, 1]) - ry
        desired_yaw = math.atan2(aim_dy, aim_dx) if math.hypot(aim_dx, aim_dy) > 1e-4 else ryaw
        heading_err = _wrap_angle(desired_yaw - ryaw)

        # Slow forward progress when turning sharply so both kinematic and Thunder physics stay on track.
        if abs(heading_err) > 0.55:
            turn_rate = max(-self.max_turn_radps, min(self.max_turn_radps, 1.8 * heading_err))
            fwd_speed = self.cruise_speed_mps * max(0.20, math.cos(min(abs(heading_err), 1.35)))
            wps: list[tuple[float, float, float]] = []
            bx, by, byaw = 0.0, 0.0, 0.0
            for _ in range(self.horizon):
                bx += fwd_speed * math.cos(byaw) * self.dt_s
                by += fwd_speed * math.sin(byaw) * self.dt_s
                byaw = _wrap_angle(byaw + turn_rate * self.dt_s)
                wps.append((bx, by, byaw))
            return PolicyAction(waypoints_se2=tuple(wps), reason="oracle_turn")

        c, s = math.cos(ryaw), math.sin(ryaw)
        wps = []
        for k in range(1, self.horizon + 1):
            idx = min(n - 1, local_idx + k * step_stride)
            wx, wy = float(self._path[idx, 0]), float(self._path[idx, 1])
            dx_w, dy_w = wx - rx, wy - ry
            fwd = c * dx_w + s * dy_w
            lat = -s * dx_w + c * dy_w
            nxt = min(n - 1, idx + 2)
            prv = max(0, idx - 2)
            tx = float(self._path[nxt, 0] - self._path[prv, 0])
            ty = float(self._path[nxt, 1] - self._path[prv, 1])
            seg_yaw = math.atan2(ty, tx) if math.hypot(tx, ty) > 1e-4 else desired_yaw
            wps.append((fwd, lat, _wrap_angle(seg_yaw - ryaw)))
        return PolicyAction(waypoints_se2=tuple(wps), reason="oracle_track")


class HTTPVLAPolicyAdapter:
    """Adapter bridging ClosedLoopEvaluator to any HTTP LightNav/VLA policy server."""

    def __init__(
        self,
        client_or_url: str | HTTPVLAPolicyClient,
        *,
        timeout_s: float = 2.0,
        fallback_speed_mps: float = 0.60,
        horizon: int = DEFAULT_HORIZON,
        dt_s: float = 0.1,
    ) -> None:
        self._owns_client = isinstance(client_or_url, str)
        self._client = (
            HTTPVLAPolicyClient(client_or_url, timeout_s=timeout_s)
            if isinstance(client_or_url, str)
            else client_or_url
        )
        self.fallback_speed_mps = float(fallback_speed_mps)
        self.horizon = int(horizon)
        self.dt_s = float(dt_s)
        self._need_reset = True

    def reset(self, episode: EpisodeSpec) -> None:
        del episode
        self._need_reset = True

    def predict(self, obs: PolicyObservation) -> PolicyAction:
        bgr = cv2.cvtColor(obs.rgb, cv2.COLOR_RGB2BGR)
        reset_flag = self._need_reset
        self._need_reset = False
        out = self._client.predict(
            bgr,
            obs.instruction,
            robot_pose=obs.pose_xyzyaw,
            reset=reset_flag,
        )
        if out is None:
            return PolicyAction(waypoints_se2=(), is_wait=True, reason="http_unavailable")
        if out.is_stop or out.is_wait:
            return PolicyAction(
                waypoints_se2=out.waypoints,
                is_stop=out.is_stop,
                is_wait=out.is_wait,
                reason=out.reason,
            )
        if out.waypoints:
            return PolicyAction(waypoints_se2=out.waypoints, reason=out.reason)

        # Fallback for pointing-only VLA servers returning normalized 0..1000 affordance points.
        if out.affordance_point is not None:
            u_norm = float(out.affordance_point[0])
            bearing = max(-0.85, min(0.85, ((500.0 - u_norm) / 500.0) * 0.75))
            wz = bearing / max(self.horizon * self.dt_s, 0.5)
            wps: list[tuple[float, float, float]] = []
            bx, by, byaw = 0.0, 0.0, 0.0
            for _ in range(self.horizon):
                bx += self.fallback_speed_mps * math.cos(byaw) * self.dt_s
                by += self.fallback_speed_mps * math.sin(byaw) * self.dt_s
                byaw = _wrap_angle(byaw + wz * self.dt_s)
                wps.append((bx, by, byaw))
            return PolicyAction(waypoints_se2=tuple(wps), reason=out.reason or "affordance_servo")

        return PolicyAction(waypoints_se2=(), is_wait=True, reason="empty_vla_output")

    def close(self) -> None:
        if self._owns_client:
            self._client.close()


class PerturbedNoisePolicy:
    """Policy wrapper injecting heading/obstacle-directed perturbations to test shielding."""

    def __init__(
        self,
        base_policy: VLNPolicy | None = None,
        *,
        seed: int = 0,
        noise_std_rad: float = 0.30,
        bias_rad: float = 0.0,
        burst_prob: float = 0.0,
        burst_angle_rad: float = 0.85,
        ignore_stop: bool = False,
    ) -> None:
        self.base_policy: VLNPolicy = base_policy if base_policy is not None else OracleWaypointPolicy()
        self.seed = int(seed)
        self.noise_std_rad = float(noise_std_rad)
        self.bias_rad = float(bias_rad)
        self.burst_prob = float(burst_prob)
        self.burst_angle_rad = float(burst_angle_rad)
        self.ignore_stop = bool(ignore_stop)
        self._rng = np.random.default_rng(self.seed)

    def reset(self, episode: EpisodeSpec) -> None:
        self.base_policy.reset(episode)
        self._rng = np.random.default_rng(self.seed + int(episode.seed))

    def predict(self, obs: PolicyObservation) -> PolicyAction:
        base = self.base_policy.predict(obs)
        if base.is_wait or (base.is_stop and not self.ignore_stop) or not base.waypoints_se2:
            return base

        ang = self.bias_rad
        if self.noise_std_rad > 0.0:
            ang += float(self._rng.normal(0.0, self.noise_std_rad))
        if self.burst_prob > 0.0 and float(self._rng.random()) < self.burst_prob:
            ang += self.burst_angle_rad * float(self._rng.choice((-1.0, 1.0)))

        c, s = math.cos(ang), math.sin(ang)
        perturbed = tuple(
            (c * fwd - s * lat, s * fwd + c * lat, _wrap_angle(dyaw + ang))
            for fwd, lat, dyaw in base.waypoints_se2
        )
        return PolicyAction(
            waypoints_se2=perturbed,
            is_stop=False if self.ignore_stop else base.is_stop,
            is_wait=base.is_wait,
            reason=f"perturbed_{math.degrees(ang):+.0f}deg",
        )


# ── Internal Rendering, Gait Overlay & Mocap Helpers ─────────────────────────


class _LiveClassicRenderer:
    """In-process MuJoCo classic OpenGL RGB-D renderer for closed-loop stepping."""

    def __init__(self, model: mujoco.MjModel, camera: CameraModelSpec, *, render_depth: bool) -> None:
        self._camera = camera
        self._render_depth = bool(render_depth)
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), int(camera.width))
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), int(camera.height))
        self._rgb = mujoco.Renderer(model, height=camera.height, width=camera.width)
        self._dep: mujoco.Renderer | None = None
        if self._render_depth:
            self._dep = mujoco.Renderer(model, height=camera.height, width=camera.width)
            self._dep.enable_depth_rendering()

    def _apply_pose(self, renderer: mujoco.Renderer, data: mujoco.MjData, pose_6dof: Sequence[float]) -> float:
        pos, fwd, _left, up = pose_to_camera_axes(pose_6dof)
        renderer.update_scene(data)
        half_tan_w = math.tan(0.5 * math.radians(self._camera.hfov_deg))
        aspect_h = float(self._camera.height) / float(self._camera.width)
        far_limit = 0.0
        for idx in range(2):
            cam = renderer._scene.camera[idx]
            near = float(cam.frustum_near)
            far = float(cam.frustum_far)
            half_w = near * half_tan_w
            half_h = half_w * aspect_h
            cam.pos[:] = pos
            cam.forward[:] = fwd
            cam.up[:] = up
            cam.frustum_bottom = -half_h
            cam.frustum_top = half_h
            cam.frustum_center = 0.0
            cam.frustum_width = half_w
            cam.orthographic = False
            far_limit = far
        return far_limit

    def render(self, data: mujoco.MjData, pose_6dof: Sequence[float]) -> tuple[np.ndarray, np.ndarray | None]:
        self._apply_pose(self._rgb, data, pose_6dof)
        rgb = np.ascontiguousarray(self._rgb.render(), dtype=np.uint8)
        depth_m: np.ndarray | None = None
        if self._dep is not None:
            far = self._apply_pose(self._dep, data, pose_6dof)
            raw = self._dep.render()
            limit = 0.98 * far if far > 0.0 else _CLASSIC_FAR_FALLBACK_M
            valid = np.isfinite(raw) & (raw > 0.0) & (raw < limit)
            depth_m = np.where(valid, raw, 0.0).astype(np.float32)
        return rgb, depth_m

    def close(self) -> None:
        self._rgb.close()
        if self._dep is not None:
            self._dep.close()


class _GaitPoseOverlay:
    """Stateful per-step SE(3) gait jitter camera pose overlay using a GaitJitterBank."""

    def __init__(self, bank: GaitJitterBank, camera: CameraModelSpec, *, dt_s: float, seed: int) -> None:
        self._dt_s = float(dt_s)
        self._bin_arrays = [np.asarray(b.residuals_6dof, dtype=np.float64).reshape(-1, 6) for b in bank.bins]
        self._bin_dts = [float(b.dt_s) for b in bank.bins]
        self._bin_vx = np.array([b.vx_mps for b in bank.bins], dtype=np.float64)
        self._bin_wz = np.array([b.wz_radps for b in bank.bins], dtype=np.float64)

        rng = np.random.default_rng(int(seed))
        max_period = max((len(a) * dt for a, dt in zip(self._bin_arrays, self._bin_dts)), default=1.0)
        self._phase_s = float(rng.uniform(0.0, max(1.0, max_period)))
        self._p_mount = np.array(camera.mount_xyz, dtype=np.float64)
        self._r_mount = _rot_zyx(0.0, math.radians(camera.mount_pitch_deg), 0.0)

    def camera_pose(
        self,
        base_xyzyaw: tuple[float, float, float, float],
        vx_mps: float,
        wz_radps: float,
        step_idx: int,
    ) -> tuple[float, float, float, float, float, float]:
        t_q = np.array([self._phase_s + float(step_idx) * self._dt_s], dtype=np.float64)
        d2 = ((vx_mps - self._bin_vx) / 0.25) ** 2 + ((wz_radps - self._bin_wz) / 0.35) ** 2
        logits = -2.0 * d2
        logits -= float(np.max(logits))
        weights = np.exp(logits)
        weights /= float(np.sum(weights))

        res = np.zeros(6, dtype=np.float64)
        for w, arr, bdt in zip(weights, self._bin_arrays, self._bin_dts):
            res += float(w) * _sample_bin_periodic(arr, bdt, t_q)[0]

        p_base = np.array(base_xyzyaw[:3], dtype=np.float64)
        r_base = _rot_zyx(0.0, 0.0, float(base_xyzyaw[3]))
        r_jit = _rot_zyx(float(res[3]), float(res[4]), float(res[5]))
        r_world_jit = r_base @ r_jit
        p_cam = p_base + r_base @ res[:3] + r_world_jit @ self._p_mount
        roll, pitch, yaw = _rpy_from_rot(r_world_jit @ self._r_mount)
        return (float(p_cam[0]), float(p_cam[1]), float(p_cam[2]), roll, pitch, yaw)


def _bind_mocap(
    model: mujoco.MjModel, schedule: CrowdSchedule | None
) -> list[tuple[int, tuple[tuple[float, float, float, float], ...]]]:
    if schedule is None or not schedule.actors:
        return []
    bound: list[tuple[int, tuple[tuple[float, float, float, float], ...]]] = []
    for actor in schedule.actors:
        if not actor.poses_xyzyaw:
            continue
        bid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, actor.mocap_body))
        if bid < 0:
            continue
        mid = int(model.body_mocapid[bid])
        if mid >= 0:
            bound.append((mid, actor.poses_xyzyaw))
    return bound


def _step_mocap(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    bound: list[tuple[int, tuple[tuple[float, float, float, float], ...]]],
    step_idx: int,
) -> None:
    if not bound:
        return
    for mid, poses in bound:
        x, y, z, yaw = poses[min(step_idx, len(poses) - 1)]
        data.mocap_pos[mid] = (x, y, z)
        half = 0.5 * yaw
        data.mocap_quat[mid] = (math.cos(half), 0.0, 0.0, math.sin(half))
    mujoco.mj_forward(model, data)


def _export_snapshots(
    episode: EpisodeSpec,
    camera_poses: list[tuple[float, float, float, float, float, float]],
    wz_history: list[float],
    config: EvalConfig,
) -> list[str]:
    if config.snapshot_dir is None or not camera_poses:
        return []
    k = max(1, min(int(config.snapshot_count), len(camera_poses)))
    indices = sorted({int(round(i * (len(camera_poses) - 1) / max(1, k - 1))) for i in range(k)})
    job = RenderEpisodeJob(
        episode_id=episode.episode_id,
        camera_poses_6dof=tuple(camera_poses[i] for i in indices),
        wz_radps=tuple(wz_history[i] for i in indices),
        camera=config.camera,
        isp=IspDegradationSpec(seed=episode.seed, enabled=False),
        render_depth=False,
    )
    summary = render_world_batch(
        Path(episode.world_mjcf),
        [job],
        Path(config.snapshot_dir),
        mocap_schedule=episode.mocap_schedule,
        backend="auto",
    )
    ep_out = summary.get("episodes", {}).get(episode.episode_id, {})
    return [Path(p).as_posix() for p in ep_out.get("rgb_paths", ())]


# ── Closed-Loop Evaluator ────────────────────────────────────────────────────


class ClosedLoopEvaluator:
    """Closed-loop VLN evaluator supporting kinematic+gait and real Thunder V4 physics."""

    def __init__(self, config: EvalConfig | None = None) -> None:
        self.config = config or EvalConfig()
        self._default_bank: GaitJitterBank | None = None
        self._cached_policy: Any = None
        self._cached_policy_path: Path | None = None

    def _get_gait_bank(self) -> GaitJitterBank:
        if self.config.gait_bank is not None:
            return self.config.gait_bank
        if self._default_bank is None:
            self._default_bank = build_synthetic_quadruped_bank(duration_per_bin_s=4.0)
        return self._default_bank

    def _get_thunder_assets(self) -> tuple[Path, Any]:
        xml_path, pol_path = _resolve_default_assets(
            robot_xml=self.config.robot_xml,
            policy_path=self.config.thunder_policy_path,
        )
        if xml_path is None or pol_path is None:
            raise FileNotFoundError(
                "Thunder V4 MJCF or CTS ONNX policy artifact not available for mode='thunder_physics'"
            )
        if self._cached_policy is None or self._cached_policy_path != pol_path:
            from sim.runtime.control.policy_loader import load_policy

            self._cached_policy = load_policy(str(pol_path), cpu_threads=1)
            self._cached_policy_path = pol_path
        return xml_path, self._cached_policy

    def run_episode(self, episode: EpisodeSpec, policy: VLNPolicy) -> EpisodeResult:
        """Execute one closed-loop episode and return standardized metrics."""
        res, _snaps = self._run_episode_with_snapshots(episode, policy)
        return res

    def evaluate(
        self,
        episodes: Sequence[EpisodeSpec],
        policy: VLNPolicy,
        *,
        report_path: Path | str | None = None,
    ) -> EvalSummary:
        """Evaluate a batch of episodes and optionally write ``eval_report.json``."""
        results: list[EpisodeResult] = []
        snapshots: list[str] = []
        for ep in episodes:
            res, snaps = self._run_episode_with_snapshots(ep, policy)
            results.append(res)
            snapshots.extend(snaps)

        n = len(results)
        sr = float(sum(r.sr for r in results) / n) if n else 0.0
        spl = float(sum(r.spl for r in results) / n) if n else 0.0
        ne_m = float(sum(r.ne_m for r in results) / n) if n else 0.0
        total_coll = sum(r.collision_count for r in results)
        total_int = sum(r.shield_interventions for r in results)
        mean_lat = float(sum(r.mean_policy_latency_ms for r in results) / n) if n else 0.0
        falls = sum(1 for r in results if r.fell)

        summary = EvalSummary(
            mode=self.config.mode,
            shield_enabled=self.config.shield_enabled,
            num_episodes=n,
            sr=sr,
            spl=spl,
            ne_m=ne_m,
            total_collisions=total_coll,
            mean_collisions=float(total_coll / n) if n else 0.0,
            total_shield_interventions=total_int,
            mean_policy_latency_ms=mean_lat,
            fall_count=falls,
            episodes=tuple(results),
            snapshot_paths=tuple(snapshots),
        )
        if report_path is not None:
            summary.save_report(report_path)
        return summary

    def _run_episode_with_snapshots(
        self, episode: EpisodeSpec, policy: VLNPolicy
    ) -> tuple[EpisodeResult, list[str]]:
        shield = SafetyShield3D.from_mjcf(
            episode.world_mjcf,
            embodiment=self.config.embodiment,
            min_clearance_m=self.config.min_clearance_m,
            floor_z_m=episode.floor_z_m,
            dt_s=self.config.dt_s,
        )
        policy.reset(episode)
        if self.config.mode == "kinematic_gait":
            return self._run_kinematic_gait(episode, policy, shield)
        return self._run_thunder_physics(episode, policy, shield)

    def _finalize_result(
        self,
        episode: EpisodeSpec,
        *,
        final_pose: tuple[float, float, float, float],
        path_length_m: float,
        collision_count: int,
        shield_interventions: int,
        steps: int,
        latencies_ms: list[float],
        fell: bool,
        termination_reason: str,
        min_clearance_m: float,
    ) -> EpisodeResult:
        ne_m = math.hypot(
            float(episode.goal_xyz[0]) - final_pose[0],
            float(episode.goal_xyz[1]) - final_pose[1],
        )
        success = (not fell) and (ne_m <= self.config.success_radius_m)
        sr = 1.0 if success else 0.0
        l_star = episode.resolved_geodesic_m
        spl = (sr * l_star / max(l_star, path_length_m)) if l_star > 1e-6 else sr
        mean_lat = float(np.mean(latencies_ms)) if latencies_ms else 0.0
        return EpisodeResult(
            episode_id=episode.episode_id,
            world_mjcf=episode.world_mjcf,
            mode=self.config.mode,
            shield_enabled=self.config.shield_enabled,
            success=success,
            sr=sr,
            spl=spl,
            ne_m=ne_m,
            path_length_m=path_length_m,
            geodesic_length_m=l_star,
            collision_count=collision_count,
            shield_interventions=shield_interventions,
            steps=steps,
            mean_policy_latency_ms=mean_lat,
            fell=fell,
            termination_reason=termination_reason,
            final_pose_xyzyaw=final_pose,
            min_clearance_m=min_clearance_m,
        )

    def _run_kinematic_gait(
        self,
        episode: EpisodeSpec,
        policy: VLNPolicy,
        shield: SafetyShield3D,
    ) -> tuple[EpisodeResult, list[str]]:
        cfg = self.config
        model = mujoco.MjModel.from_xml_path(str(Path(episode.world_mjcf).resolve()))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        bound_mocap = _bind_mocap(model, episode.mocap_schedule)
        overlay = _GaitPoseOverlay(self._get_gait_bank(), cfg.camera, dt_s=cfg.dt_s, seed=episode.seed)
        renderer = _LiveClassicRenderer(model, cfg.camera, render_depth=cfg.render_depth) if cfg.render_obs else None
        blank_rgb = np.zeros((cfg.camera.height, cfg.camera.width, 3), dtype=np.uint8)

        x, y, z, yaw = (float(v) for v in episode.start_xyzyaw)
        vx_prev, wz_prev = 0.0, 0.0
        prev_cmd: tuple[float, float, float] | None = None
        path_length_m = 0.0
        collision_count = 0
        min_clr = shield.check_pose_clearance(x, y, z)
        latencies_ms: list[float] = []
        cam_poses_log: list[tuple[float, float, float, float, float, float]] = []
        wz_log: list[float] = []
        termination_reason = "max_steps"
        steps_run = 0

        try:
            for step in range(cfg.max_steps):
                _step_mocap(model, data, bound_mocap, step)
                if bound_mocap:
                    shield.sync_dynamic_bodies(data, model)

                capture_pose = (x, y, z, yaw)
                cam_pose = overlay.camera_pose(
                    (x, y, episode.floor_z_m, yaw), vx_prev, wz_prev, step
                )
                cam_poses_log.append(cam_pose)
                wz_log.append(wz_prev)

                if renderer is not None:
                    rgb, depth_m = renderer.render(data, cam_pose)
                else:
                    rgb, depth_m = blank_rgb, None

                obs = PolicyObservation(
                    rgb=rgb,
                    depth_m=depth_m,
                    pose_xyzyaw=capture_pose,
                    pose_6dof=cam_pose,
                    instruction=episode.instruction,
                    step_idx=step,
                    timestamp_s=step * cfg.dt_s,
                )

                t0 = time.perf_counter()
                action = policy.predict(obs)
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)
                steps_run = step + 1

                if action.is_stop:
                    termination_reason = "policy_stop"
                    break

                if action.is_wait or not action.waypoints_se2:
                    cmd = (0.0, 0.0, 0.0)
                elif cfg.shield_enabled:
                    decision = shield.authorize_waypoints(
                        action.waypoints_se2,
                        capture_pose,
                        capture_pose,
                        lookahead_steps=cfg.lookahead_steps,
                    )
                    cmd = decision.cmd_vel
                else:
                    world_traj = project_body_to_world(action.waypoints_se2, capture_pose)
                    cmd = select_aligned_target(
                        world_traj,
                        capture_pose,
                        lookahead_steps=cfg.lookahead_steps,
                        embodiment=cfg.embodiment,
                        dt_s=cfg.dt_s,
                        prev_cmd=prev_cmd,
                    )

                vx, vy, wz = cmd
                prev_cmd = cmd
                c, s = math.cos(yaw), math.sin(yaw)
                nx = x + (vx * c - vy * s) * cfg.dt_s
                ny = y + (vx * s + vy * c) * cfg.dt_s
                nyaw = _wrap_angle(yaw + wz * cfg.dt_s)

                clr_next = shield.check_pose_clearance(nx, ny, z)
                if clr_next < 0.0:
                    collision_count += 1
                    min_clr = min(min_clr, clr_next)
                    # Physical wall prevents tunneling; only heading may change on contact.
                    yaw = nyaw
                    vx_prev, wz_prev = 0.0, wz
                else:
                    path_length_m += math.hypot(nx - x, ny - y)
                    x, y, yaw = nx, ny, nyaw
                    vx_prev, wz_prev = vx, wz
                    min_clr = min(min_clr, clr_next)

                dist_goal = math.hypot(float(episode.goal_xyz[0]) - x, float(episode.goal_xyz[1]) - y)
                if not cfg.require_policy_stop and dist_goal <= cfg.success_radius_m:
                    termination_reason = "goal_reached"
                    break
        finally:
            if renderer is not None:
                renderer.close()

        snaps = _export_snapshots(episode, cam_poses_log, wz_log, cfg)
        res = self._finalize_result(
            episode,
            final_pose=(x, y, z, yaw),
            path_length_m=path_length_m,
            collision_count=collision_count,
            shield_interventions=shield.interventions if cfg.shield_enabled else 0,
            steps=steps_run,
            latencies_ms=latencies_ms,
            fell=False,
            termination_reason=termination_reason,
            min_clearance_m=min_clr,
        )
        return res, snaps

    def _run_thunder_physics(
        self,
        episode: EpisodeSpec,
        policy: VLNPolicy,
        shield: SafetyShield3D,
    ) -> tuple[EpisodeResult, list[str]]:
        from sim.runtime.control.thunder.joints import MJ_TO_DART
        from sim.runtime.control.thunder.legacy_controller import DART_ACTUATOR_ORDER, MUJOCO_ACTUATOR_ORDER

        cfg = self.config
        robot_xml, cts_policy = self._get_thunder_assets()
        physics_dt = float(cts_policy.contract["physics_dt"])
        control_dt = float(cts_policy.contract["dt"])

        world_spec = mujoco.MjSpec.from_file(str(Path(episode.world_mjcf).resolve()))
        placeholder = world_spec.body("robot_placeholder")
        if placeholder is not None:
            world_spec.delete(placeholder)
        robot_spec = mujoco.MjSpec.from_file(str(robot_xml))
        mount_frame = world_spec.worldbody.add_frame(pos=[0.0, 0.0, 0.0], quat=[1.0, 0.0, 0.0, 0.0])
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", UserWarning)
            mount_frame.attach_body(robot_spec.body("base_link"), "robot__", "")
            model = world_spec.compile()
        model.opt.timestep = physics_dt
        data = mujoco.MjData(model)

        # Resolve attached robot joint/actuator indices and standing keyframe.
        base_jid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "robot__floating_base_joint"))
        base_qadr = int(model.jnt_qposadr[base_jid])
        base_dadr = int(model.jnt_dofadr[base_jid])
        mj_jids = [int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"robot__{n}")) for n in MUJOCO_ACTUATOR_ORDER]
        dart_aids = np.array(
            [int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"robot__{n}")) for n in DART_ACTUATOR_ORDER],
            dtype=np.intp,
        )
        mj_qadrs = np.array([model.jnt_qposadr[j] for j in mj_jids], dtype=np.intp)
        mj_dadrs = np.array([model.jnt_dofadr[j] for j in mj_jids], dtype=np.intp)

        ref_robot = mujoco.MjModel.from_xml_path(str(robot_xml))
        ref_key = int(mujoco.mj_name2id(ref_robot, mujoco.mjtObj.mjOBJ_KEY, "v4_board_stand"))
        ref_jids = [int(mujoco.mj_name2id(ref_robot, mujoco.mjtObj.mjOBJ_JOINT, n)) for n in MUJOCO_ACTUATOR_ORDER]
        ref_qadrs = np.array([ref_robot.jnt_qposadr[j] for j in ref_jids], dtype=np.intp)
        stand_qpos = ref_robot.key_qpos[ref_key]
        stand_z = float(stand_qpos[2])

        sx, sy, _sz, syaw = (float(v) for v in episode.start_xyzyaw)
        data.qpos[base_qadr : base_qadr + 3] = (sx, sy, episode.floor_z_m + stand_z)
        data.qpos[base_qadr + 3 : base_qadr + 7] = (math.cos(0.5 * syaw), 0.0, 0.0, math.sin(0.5 * syaw))
        data.qpos[mj_qadrs] = stand_qpos[ref_qadrs]
        mujoco.mj_forward(model, data)

        # Partition geoms into robot vs non-floor world obstacles for physical contact detection.
        robot_gids: set[int] = set()
        obstacle_gids: set[int] = set()
        floor_cut = episode.floor_z_m + 0.08
        ceil_cut = episode.floor_z_m + cfg.embodiment.height_m + 0.45
        for gid in range(model.ngeom):
            b = int(model.geom_bodyid[gid])
            is_robot = False
            while b > 0:
                bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or ""
                if bname.startswith("robot__"):
                    is_robot = True
                    break
                b = int(model.body_parentid[b])
            if is_robot:
                robot_gids.add(gid)
                continue
            if int(model.geom_contype[gid]) == 0 or int(model.geom_group[gid]) == 2:
                continue
            gtype = int(model.geom_type[gid])
            if gtype in (int(mujoco.mjtGeom.mjGEOM_PLANE), int(mujoco.mjtGeom.mjGEOM_HFIELD)):
                continue
            zmin, zmax = _geom_z_bounds(model, data, gid)
            if zmax > floor_cut and zmin < ceil_cut:
                obstacle_gids.add(gid)

        pos_mask = cts_policy.kp > 0.0
        n_sub = max(1, round(control_dt / physics_dt))
        n_ctrl = max(1, round(cfg.dt_s / control_dt))
        zero_wheels_at_idle = bool(getattr(cts_policy, "zero_wheels_at_idle", False))
        rot_buf = np.empty(9, dtype=np.float64)
        gravity_world = np.array([0.0, 0.0, -1.0], dtype=np.float64)

        def read_imu() -> tuple[np.ndarray, np.ndarray]:
            mujoco.mju_quat2Mat(rot_buf, data.qpos[base_qadr + 3 : base_qadr + 7])
            return data.qvel[base_dadr + 3 : base_dadr + 6].copy(), rot_buf.reshape(3, 3).T @ gravity_world

        # Brief PD settle + CTS warm-up stand hold before closed-loop navigation begins.
        init_dart = data.qpos[mj_qadrs][MJ_TO_DART].copy()
        for _ in range(max(1, round(0.1 / physics_dt))):
            jp = data.qpos[mj_qadrs][MJ_TO_DART]
            jv = data.qvel[mj_dadrs][MJ_TO_DART]
            tau = np.where(pos_mask, cts_policy.kp * (init_dart - jp) - cts_policy.kd * jv, cts_policy.kd * (init_dart - jv))
            data.ctrl[dart_aids] = cts_policy.clip_torques(tau, jv)
            mujoco.mj_step(model, data)

        gyro, pg = read_imu()
        cts_policy.reset()
        cts_policy.warm_up(gyro, pg, data.qpos[mj_qadrs], data.qvel[mj_dadrs])
        zero_cmd = np.zeros(3, dtype=np.float64)
        for _ in range(max(1, round(0.25 / control_dt))):
            gyro, pg = read_imu()
            obs_cts = cts_policy.build_obs(gyro, pg, zero_cmd, data.qpos[mj_qadrs], data.qvel[mj_dadrs])
            tgt = cts_policy.infer(obs_cts)
            if zero_wheels_at_idle:
                tgt[12:] = 0.0
            for _ in range(n_sub):
                jp = data.qpos[mj_qadrs][MJ_TO_DART]
                jv = data.qvel[mj_dadrs][MJ_TO_DART]
                tau = np.where(pos_mask, cts_policy.kp * (tgt - jp) - cts_policy.kd * jv, cts_policy.kd * (tgt - jv))
                data.ctrl[dart_aids] = cts_policy.clip_torques(tau, jv)
                mujoco.mj_step(model, data)

        bound_mocap = _bind_mocap(model, episode.mocap_schedule)
        renderer = _LiveClassicRenderer(model, cfg.camera, render_depth=cfg.render_depth) if cfg.render_obs else None
        blank_rgb = np.zeros((cfg.camera.height, cfg.camera.width, 3), dtype=np.uint8)
        cam_local = np.array(
            (max(cfg.camera.mount_xyz[0], _THUNDER_CAM_LOCAL_XYZ[0]), cfg.camera.mount_xyz[1], _THUNDER_CAM_LOCAL_XYZ[2]),
            dtype=np.float64,
        )
        r_cam_mount = _rot_zyx(0.0, math.radians(cfg.camera.mount_pitch_deg), 0.0)

        def read_base_and_cam() -> tuple[tuple[float, float, float, float], tuple[float, float, float, float, float, float]]:
            pos = data.qpos[base_qadr : base_qadr + 3]
            quat = data.qpos[base_qadr + 3 : base_qadr + 7]
            _r, _p, yaw_val = _rpy_from_wxyz(quat)
            mujoco.mju_quat2Mat(rot_buf, quat)
            r_wb = rot_buf.reshape(3, 3)
            p_cam = pos + r_wb @ cam_local
            cr, cp, cy = _rpy_from_rot(r_wb @ r_cam_mount)
            return (
                (float(pos[0]), float(pos[1]), float(pos[2]), yaw_val),
                (float(p_cam[0]), float(p_cam[1]), float(p_cam[2]), cr, cp, cy),
            )

        pose_xyzyaw, _ = read_base_and_cam()
        prev_xy = (pose_xyzyaw[0], pose_xyzyaw[1])
        prev_cmd: tuple[float, float, float] | None = None
        path_length_m = 0.0
        collision_count = 0
        min_clr = shield.check_pose_clearance(pose_xyzyaw[0], pose_xyzyaw[1], pose_xyzyaw[2])
        latencies_ms: list[float] = []
        cam_poses_log: list[tuple[float, float, float, float, float, float]] = []
        wz_log: list[float] = []
        fell = False
        termination_reason = "max_steps"
        steps_run = 0

        try:
            for step in range(cfg.max_steps):
                _step_mocap(model, data, bound_mocap, step)
                if bound_mocap:
                    shield.sync_dynamic_bodies(data, model)

                capture_pose, cam_pose = read_base_and_cam()
                cam_poses_log.append(cam_pose)
                wz_log.append(float(data.qvel[base_dadr + 5]))

                if renderer is not None:
                    rgb, depth_m = renderer.render(data, cam_pose)
                else:
                    rgb, depth_m = blank_rgb, None

                obs = PolicyObservation(
                    rgb=rgb,
                    depth_m=depth_m,
                    pose_xyzyaw=capture_pose,
                    pose_6dof=cam_pose,
                    instruction=episode.instruction,
                    step_idx=step,
                    timestamp_s=step * cfg.dt_s,
                )

                t0 = time.perf_counter()
                action = policy.predict(obs)
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)
                steps_run = step + 1

                if action.is_stop:
                    termination_reason = "policy_stop"
                    break

                current_pose, _ = read_base_and_cam()
                if action.is_wait or not action.waypoints_se2:
                    cmd = (0.0, 0.0, 0.0)
                elif cfg.shield_enabled:
                    decision = shield.authorize_waypoints(
                        action.waypoints_se2,
                        capture_pose,
                        current_pose,
                        lookahead_steps=cfg.lookahead_steps,
                    )
                    cmd = decision.cmd_vel
                else:
                    world_traj = project_body_to_world(action.waypoints_se2, capture_pose)
                    cmd = select_aligned_target(
                        world_traj,
                        current_pose,
                        lookahead_steps=cfg.lookahead_steps,
                        embodiment=cfg.embodiment,
                        dt_s=cfg.dt_s,
                        prev_cmd=prev_cmd,
                    )

                prev_cmd = cmd
                cmd_vec = np.array(cmd, dtype=np.float64)
                step_collided = False

                for _ in range(n_ctrl):
                    gyro, pg = read_imu()
                    obs_cts = cts_policy.build_obs(gyro, pg, cmd_vec, data.qpos[mj_qadrs], data.qvel[mj_dadrs])
                    tgt = cts_policy.infer(obs_cts)
                    if float(np.linalg.norm(cmd_vec)) <= 1e-4 and zero_wheels_at_idle:
                        tgt[12:] = 0.0
                    for _ in range(n_sub):
                        jp = data.qpos[mj_qadrs][MJ_TO_DART]
                        jv = data.qvel[mj_dadrs][MJ_TO_DART]
                        tau = np.where(
                            pos_mask,
                            cts_policy.kp * (tgt - jp) - cts_policy.kd * jv,
                            cts_policy.kd * (tgt - jv),
                        )
                        data.ctrl[dart_aids] = cts_policy.clip_torques(tau, jv)
                        mujoco.mj_step(model, data)

                        if not step_collided and obstacle_gids:
                            for ci in range(int(data.ncon)):
                                con = data.contact[ci]
                                g1, g2 = int(con.geom1), int(con.geom2)
                                if (g1 in robot_gids and g2 in obstacle_gids) or (
                                    g2 in robot_gids and g1 in obstacle_gids
                                ):
                                    step_collided = True
                                    break

                    pos_now = data.qpos[base_qadr : base_qadr + 3]
                    quat_now = data.qpos[base_qadr + 3 : base_qadr + 7]
                    _g, pg_now = read_imu()
                    if (
                        not (np.isfinite(pos_now).all() and np.isfinite(quat_now).all())
                        or float(pos_now[2]) < episode.floor_z_m + 0.22
                        or float(pg_now[2]) > -0.50
                    ):
                        fell = True
                        termination_reason = "fell"
                        break

                if step_collided:
                    collision_count += 1

                pose_xyzyaw, _ = read_base_and_cam()
                path_length_m += math.hypot(pose_xyzyaw[0] - prev_xy[0], pose_xyzyaw[1] - prev_xy[1])
                prev_xy = (pose_xyzyaw[0], pose_xyzyaw[1])
                min_clr = min(min_clr, shield.check_pose_clearance(pose_xyzyaw[0], pose_xyzyaw[1], pose_xyzyaw[2]))

                if fell:
                    break
                dist_goal = math.hypot(
                    float(episode.goal_xyz[0]) - pose_xyzyaw[0],
                    float(episode.goal_xyz[1]) - pose_xyzyaw[1],
                )
                if not cfg.require_policy_stop and dist_goal <= cfg.success_radius_m:
                    termination_reason = "goal_reached"
                    break
        finally:
            if renderer is not None:
                renderer.close()

        snaps = _export_snapshots(episode, cam_poses_log, wz_log, cfg)
        res = self._finalize_result(
            episode,
            final_pose=pose_xyzyaw,
            path_length_m=path_length_m,
            collision_count=collision_count,
            shield_interventions=shield.interventions if cfg.shield_enabled else 0,
            steps=steps_run,
            latencies_ms=latencies_ms,
            fell=fell,
            termination_reason=termination_reason,
            min_clearance_m=min_clr,
        )
        return res, snaps
