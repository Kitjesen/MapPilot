"""Shared contracts for the LingTu pure-simulation VLN data engine.

All Wave 1-3 components (batch planner, scene mutator, crowd/gait generators,
Filament+ISP renderer, dataset pipeline, RVQ/trainer, closed-loop eval) exchange
data exclusively through the typed dataclasses and schemas defined here.
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

SCHEMA_VERSION = "lingtu.vln_sim.v1"
DEFAULT_VIDEO_FPS = 10.0
DEFAULT_HORIZON = 10
POS_AXIS_BINS = 1000
VALID_WORLD_KINDS = frozenset({"indoor", "outdoor", "mixed"})
VALID_CAMERA_MODELS = frozenset({"pinhole", "fisheye", "panorama"})
VALID_APOS_STATES = frozenset({"rotl", "rotr", "pstop", "pwait"})
VALID_TASK_TYPES = frozenset(
    {"route", "object_nav", "detour", "spatial_relation", "cross_floor"}
)


def _check_finite(values: tuple[float, ...] | list[float], name: str) -> None:
    if not all(math.isfinite(float(v)) for v in values):
        raise ValueError(f"{name} must contain only finite numbers")


def _to_posix(path: str | Path | None) -> str | None:
    if path is None:
        return None
    return Path(path).as_posix()


def write_json(path: Path, payload: dict[str, Any]) -> Path:
    """Write deterministic UTF-8 JSON (POSIX-safe, portable to Linux clusters)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return path


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


# ── World & Mutation Seams ───────────────────────────────────────────────────


@dataclass(frozen=True)
class BaseWorldSpec:
    world_id: str
    mjcf_path: str
    semantic_entities_path: str | None = None
    bounds_xy: tuple[float, float, float, float] = (-30.0, 30.0, -25.0, 25.0)
    floor_z_m: float = 0.0
    spawn_margin_m: float = 0.70
    kind: str = "indoor"

    def __post_init__(self) -> None:
        if not self.world_id:
            raise ValueError("world_id must be non-empty")
        if self.kind not in VALID_WORLD_KINDS:
            raise ValueError(f"invalid world kind: {self.kind!r}")
        if self.bounds_xy[0] >= self.bounds_xy[1] or self.bounds_xy[2] >= self.bounds_xy[3]:
            raise ValueError(f"invalid bounds_xy: {self.bounds_xy}")
        object.__setattr__(self, "mjcf_path", _to_posix(self.mjcf_path))
        object.__setattr__(self, "semantic_entities_path", _to_posix(self.semantic_entities_path))

    def to_dict(self) -> dict[str, Any]:
        return {
            "world_id": self.world_id,
            "mjcf_path": _to_posix(self.mjcf_path),
            "semantic_entities_path": _to_posix(self.semantic_entities_path),
            "bounds_xy": list(self.bounds_xy),
            "floor_z_m": float(self.floor_z_m),
            "spawn_margin_m": float(self.spawn_margin_m),
            "kind": self.kind,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> BaseWorldSpec:
        b = data["bounds_xy"]
        return cls(
            world_id=str(data["world_id"]),
            mjcf_path=str(data["mjcf_path"]),
            semantic_entities_path=data.get("semantic_entities_path"),
            bounds_xy=(float(b[0]), float(b[1]), float(b[2]), float(b[3])),
            floor_z_m=float(data.get("floor_z_m", 0.0)),
            spawn_margin_m=float(data.get("spawn_margin_m", 0.70)),
            kind=str(data.get("kind", "indoor")),
        )


@dataclass(frozen=True)
class MutationRecipe:
    seed: int = 20261225
    ground_preset: str = "auto"
    micro_terrain_enabled: bool = True
    obstacle_count: int = 12
    adversarial_block_enabled: bool = True
    door_randomize: bool = True
    glass_ratio: float = 0.25
    lighting_preset: str = "auto"
    crowd_count: int = 4

    def __post_init__(self) -> None:
        if self.obstacle_count < 0 or self.crowd_count < 0:
            raise ValueError("obstacle_count and crowd_count must be >= 0")
        if not (0.0 <= self.glass_ratio <= 1.0):
            raise ValueError("glass_ratio must be in [0, 1]")

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> MutationRecipe:
        return cls(
            seed=int(data.get("seed", 20261225)),
            ground_preset=str(data.get("ground_preset", "auto")),
            micro_terrain_enabled=bool(data.get("micro_terrain_enabled", True)),
            obstacle_count=int(data.get("obstacle_count", 12)),
            adversarial_block_enabled=bool(data.get("adversarial_block_enabled", True)),
            door_randomize=bool(data.get("door_randomize", True)),
            glass_ratio=float(data.get("glass_ratio", 0.25)),
            lighting_preset=str(data.get("lighting_preset", "auto")),
            crowd_count=int(data.get("crowd_count", 4)),
        )


@dataclass(frozen=True)
class SemanticObject:
    id: str
    semantic_class: str
    label_zh: str
    position_m: tuple[float, float, float]
    size_m: tuple[float, float, float]
    yaw_rad: float = 0.0
    collision: bool = True
    searchable: bool = True

    def __post_init__(self) -> None:
        _check_finite(self.position_m, "position_m")
        _check_finite(self.size_m, "size_m")
        if any(s <= 0.0 for s in self.size_m):
            raise ValueError(f"size_m must be positive, got {self.size_m}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "semantic_class": self.semantic_class,
            "label_zh": self.label_zh,
            "position_m": list(self.position_m),
            "size_m": list(self.size_m),
            "yaw_rad": float(self.yaw_rad),
            "collision": bool(self.collision),
            "searchable": bool(self.searchable),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> SemanticObject:
        p = data["position_m"]
        s = data["size_m"]
        return cls(
            id=str(data["id"]),
            semantic_class=str(data["semantic_class"]),
            label_zh=str(data.get("label_zh", data["semantic_class"])),
            position_m=(float(p[0]), float(p[1]), float(p[2])),
            size_m=(float(s[0]), float(s[1]), float(s[2])),
            yaw_rad=float(data.get("yaw_rad", 0.0)),
            collision=bool(data.get("collision", True)),
            searchable=bool(data.get("searchable", True)),
        )


@dataclass(frozen=True)
class MutatedWorldBundle:
    world_id: str
    seed: int
    mjcf_path: str
    semantic_entities_path: str
    recipe: MutationRecipe
    pcd_path: str | None = None
    mocap_table_path: str | None = None
    objects: tuple[SemanticObject, ...] = ()
    blocked_centers_xy: tuple[tuple[float, float], ...] = ()
    qa_passed: bool = True
    qa_notes: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_VERSION,
            "world_id": self.world_id,
            "seed": int(self.seed),
            "mjcf_path": _to_posix(self.mjcf_path),
            "semantic_entities_path": _to_posix(self.semantic_entities_path),
            "pcd_path": _to_posix(self.pcd_path),
            "mocap_table_path": _to_posix(self.mocap_table_path),
            "recipe": self.recipe.to_dict(),
            "objects": [o.to_dict() for o in self.objects],
            "blocked_centers_xy": [list(pt) for pt in self.blocked_centers_xy],
            "qa_passed": bool(self.qa_passed),
            "qa_notes": list(self.qa_notes),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> MutatedWorldBundle:
        return cls(
            world_id=str(data["world_id"]),
            seed=int(data["seed"]),
            mjcf_path=str(data["mjcf_path"]),
            semantic_entities_path=str(data["semantic_entities_path"]),
            pcd_path=data.get("pcd_path"),
            mocap_table_path=data.get("mocap_table_path"),
            recipe=MutationRecipe.from_dict(data["recipe"]),
            objects=tuple(SemanticObject.from_dict(o) for o in data.get("objects", ())),
            blocked_centers_xy=tuple(
                (float(pt[0]), float(pt[1])) for pt in data.get("blocked_centers_xy", ())
            ),
            qa_passed=bool(data.get("qa_passed", True)),
            qa_notes=tuple(str(n) for n in data.get("qa_notes", ())),
        )


# ── Batch 3D Planner Seams ───────────────────────────────────────────────────


@dataclass(frozen=True)
class PlannerOptions:
    """Subset of LtMlsPlannerConfig exposed to octoplanner3d_headless."""

    robot_radius: float = 0.30
    body_offset_m: float = 0.05
    support_height_m: float = 0.45
    support_height_tolerance_m: float = 0.15
    search_resolution_m: float = 0.20
    max_step_height: float = 0.22
    max_slope: float = 0.45
    body_collision: bool = True
    max_iterations: int = 80_000

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PlannerOptions:
        return cls(
            robot_radius=float(data.get("robot_radius", 0.30)),
            body_offset_m=float(data.get("body_offset_m", 0.05)),
            support_height_m=float(data.get("support_height_m", 0.45)),
            support_height_tolerance_m=float(data.get("support_height_tolerance_m", 0.15)),
            search_resolution_m=float(data.get("search_resolution_m", 0.20)),
            max_step_height=float(data.get("max_step_height", 0.22)),
            max_slope=float(data.get("max_slope", 0.45)),
            body_collision=bool(data.get("body_collision", True)),
            max_iterations=int(data.get("max_iterations", 80_000)),
        )


@dataclass(frozen=True)
class PlanQuery:
    query_id: str
    start_xyz: tuple[float, float, float]
    goal_xyz: tuple[float, float, float]
    start_yaw: float | None = None
    goal_yaw: float | None = None

    def __post_init__(self) -> None:
        _check_finite(self.start_xyz, "start_xyz")
        _check_finite(self.goal_xyz, "goal_xyz")

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "id": self.query_id,
            "start": list(self.start_xyz),
            "goal": list(self.goal_xyz),
        }
        if self.start_yaw is not None:
            out["start_yaw"] = float(self.start_yaw)
        if self.goal_yaw is not None:
            out["goal_yaw"] = float(self.goal_yaw)
        return out

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PlanQuery:
        s = data["start"]
        g = data["goal"]
        return cls(
            query_id=str(data.get("id", data.get("query_id", ""))),
            start_xyz=(float(s[0]), float(s[1]), float(s[2])),
            goal_xyz=(float(g[0]), float(g[1]), float(g[2])),
            start_yaw=None if data.get("start_yaw") is None else float(data["start_yaw"]),
            goal_yaw=None if data.get("goal_yaw") is None else float(data["goal_yaw"]),
        )


@dataclass(frozen=True)
class PlanTrajectory:
    query_id: str
    ok: bool
    reached_goal: bool
    waypoints_xyz: tuple[tuple[float, float, float], ...] = ()
    yaws_rad: tuple[float, ...] = ()
    elapsed_ms: float = 0.0
    goal_error_m: float = float("inf")
    verified: bool = False
    error: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "query_id": self.query_id,
            "ok": bool(self.ok),
            "reached_goal": bool(self.reached_goal),
            "waypoints_xyz": [list(p) for p in self.waypoints_xyz],
            "yaws_rad": [float(y) for y in self.yaws_rad],
            "elapsed_ms": float(self.elapsed_ms),
            "goal_error_m": float(self.goal_error_m) if math.isfinite(self.goal_error_m) else None,
            "verified": bool(self.verified),
            "error": self.error,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PlanTrajectory:
        err_m = data.get("goal_error_m")
        return cls(
            query_id=str(data["query_id"]),
            ok=bool(data["ok"]),
            reached_goal=bool(data["reached_goal"]),
            waypoints_xyz=tuple(
                (float(p[0]), float(p[1]), float(p[2])) for p in data.get("waypoints_xyz", ())
            ),
            yaws_rad=tuple(float(y) for y in data.get("yaws_rad", ())),
            elapsed_ms=float(data.get("elapsed_ms", 0.0)),
            goal_error_m=float("inf") if err_m is None else float(err_m),
            verified=bool(data.get("verified", False)),
            error=str(data.get("error", "")),
        )


# ── Dynamic Crowd & Gait Jitter Seams ────────────────────────────────────────


@dataclass(frozen=True)
class ActorTrajectory:
    actor_id: str
    mocap_body: str
    dt_s: float
    # Rows are (x_m, y_m, z_m, yaw_rad) at t = step * dt_s.
    poses_xyzyaw: tuple[tuple[float, float, float, float], ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "actor_id": self.actor_id,
            "mocap_body": self.mocap_body,
            "dt_s": float(self.dt_s),
            "poses_xyzyaw": [list(row) for row in self.poses_xyzyaw],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ActorTrajectory:
        return cls(
            actor_id=str(data["actor_id"]),
            mocap_body=str(data["mocap_body"]),
            dt_s=float(data["dt_s"]),
            poses_xyzyaw=tuple(
                (float(r[0]), float(r[1]), float(r[2]), float(r[3]))
                for r in data["poses_xyzyaw"]
            ),
        )


@dataclass(frozen=True)
class CrowdSchedule:
    seed: int
    dt_s: float
    num_steps: int
    actors: tuple[ActorTrajectory, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_VERSION,
            "seed": int(self.seed),
            "dt_s": float(self.dt_s),
            "num_steps": int(self.num_steps),
            "actors": [a.to_dict() for a in self.actors],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CrowdSchedule:
        return cls(
            seed=int(data["seed"]),
            dt_s=float(data["dt_s"]),
            num_steps=int(data["num_steps"]),
            actors=tuple(ActorTrajectory.from_dict(a) for a in data.get("actors", ())),
        )


@dataclass(frozen=True)
class GaitBin:
    name: str
    vx_mps: float
    wz_radps: float
    dt_s: float
    # Body-frame residual waveforms: (dx, dy, dz, droll, dpitch, dyaw) per tick.
    residuals_6dof: tuple[tuple[float, float, float, float, float, float], ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "vx_mps": float(self.vx_mps),
            "wz_radps": float(self.wz_radps),
            "dt_s": float(self.dt_s),
            "residuals_6dof": [list(r) for r in self.residuals_6dof],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> GaitBin:
        return cls(
            name=str(data["name"]),
            vx_mps=float(data["vx_mps"]),
            wz_radps=float(data["wz_radps"]),
            dt_s=float(data["dt_s"]),
            residuals_6dof=tuple(
                tuple(float(v) for v in r[:6]) for r in data["residuals_6dof"]
            ),
        )


@dataclass(frozen=True)
class GaitJitterBank:
    robot_id: str
    dt_s: float
    bins: tuple[GaitBin, ...]

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_VERSION,
            "robot_id": self.robot_id,
            "dt_s": float(self.dt_s),
            "bins": [b.to_dict() for b in self.bins],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> GaitJitterBank:
        return cls(
            robot_id=str(data["robot_id"]),
            dt_s=float(data["dt_s"]),
            bins=tuple(GaitBin.from_dict(b) for b in data["bins"]),
        )


# ── Render & ISP Degradation Seams ───────────────────────────────────────────


@dataclass(frozen=True)
class CameraModelSpec:
    model: str = "pinhole"
    width: int = 480
    height: int = 270
    hfov_deg: float = 110.0
    mount_xyz: tuple[float, float, float] = (0.32, 0.0, 0.48)
    mount_pitch_deg: float = -6.0

    def __post_init__(self) -> None:
        if self.model not in VALID_CAMERA_MODELS:
            raise ValueError(f"unsupported camera model: {self.model!r}")
        if self.width <= 0 or self.height <= 0 or not (10.0 <= self.hfov_deg <= 360.0):
            raise ValueError("invalid camera dimensions or hfov_deg")

    def to_dict(self) -> dict[str, Any]:
        return {
            "model": self.model,
            "width": int(self.width),
            "height": int(self.height),
            "hfov_deg": float(self.hfov_deg),
            "mount_xyz": list(self.mount_xyz),
            "mount_pitch_deg": float(self.mount_pitch_deg),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CameraModelSpec:
        m = data.get("mount_xyz", (0.32, 0.0, 0.48))
        return cls(
            model=str(data.get("model", "pinhole")),
            width=int(data.get("width", 480)),
            height=int(data.get("height", 270)),
            hfov_deg=float(data.get("hfov_deg", 110.0)),
            mount_xyz=(float(m[0]), float(m[1]), float(m[2])),
            mount_pitch_deg=float(data.get("mount_pitch_deg", -6.0)),
        )


@dataclass(frozen=True)
class IspDegradationSpec:
    seed: int = 0
    enabled: bool = True
    motion_blur_scale: float = 1.0
    ae_lag_frames: int = 3
    exposure_ev_range: tuple[float, float] = (-0.6, 0.6)
    fov_jitter_deg: float = 6.0
    radial_k1: float = -0.06
    noise_sigma: float = 4.0
    jpeg_quality: int = 82
    drop_prob: float = 0.02

    def __post_init__(self) -> None:
        if self.ae_lag_frames < 0 or not (0.0 <= self.drop_prob < 1.0):
            raise ValueError("invalid ae_lag_frames or drop_prob")
        if not (10 <= self.jpeg_quality <= 100):
            raise ValueError("jpeg_quality must be in [10, 100]")

    def to_dict(self) -> dict[str, Any]:
        return {
            "seed": int(self.seed),
            "enabled": bool(self.enabled),
            "motion_blur_scale": float(self.motion_blur_scale),
            "ae_lag_frames": int(self.ae_lag_frames),
            "exposure_ev_range": list(self.exposure_ev_range),
            "fov_jitter_deg": float(self.fov_jitter_deg),
            "radial_k1": float(self.radial_k1),
            "noise_sigma": float(self.noise_sigma),
            "jpeg_quality": int(self.jpeg_quality),
            "drop_prob": float(self.drop_prob),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> IspDegradationSpec:
        ev = data.get("exposure_ev_range", (-0.6, 0.6))
        return cls(
            seed=int(data.get("seed", 0)),
            enabled=bool(data.get("enabled", True)),
            motion_blur_scale=float(data.get("motion_blur_scale", 1.0)),
            ae_lag_frames=int(data.get("ae_lag_frames", 3)),
            exposure_ev_range=(float(ev[0]), float(ev[1])),
            fov_jitter_deg=float(data.get("fov_jitter_deg", 6.0)),
            radial_k1=float(data.get("radial_k1", -0.06)),
            noise_sigma=float(data.get("noise_sigma", 4.0)),
            jpeg_quality=int(data.get("jpeg_quality", 82)),
            drop_prob=float(data.get("drop_prob", 0.02)),
        )


@dataclass(frozen=True)
class RenderEpisodeJob:
    episode_id: str
    # World-frame camera poses (x, y, z, roll, pitch, yaw) at 10 Hz.
    camera_poses_6dof: tuple[tuple[float, float, float, float, float, float], ...]
    wz_radps: tuple[float, ...]
    camera: CameraModelSpec = field(default_factory=CameraModelSpec)
    isp: IspDegradationSpec = field(default_factory=IspDegradationSpec)
    render_depth: bool = True

    def __post_init__(self) -> None:
        if len(self.camera_poses_6dof) != len(self.wz_radps):
            raise ValueError("camera_poses_6dof and wz_radps must have equal length")

    def to_dict(self) -> dict[str, Any]:
        return {
            "episode_id": self.episode_id,
            "camera_poses_6dof": [list(p) for p in self.camera_poses_6dof],
            "wz_radps": [float(w) for w in self.wz_radps],
            "camera": self.camera.to_dict(),
            "isp": self.isp.to_dict(),
            "render_depth": bool(self.render_depth),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> RenderEpisodeJob:
        return cls(
            episode_id=str(data["episode_id"]),
            camera_poses_6dof=tuple(
                tuple(float(v) for v in p[:6]) for p in data["camera_poses_6dof"]
            ),
            wz_radps=tuple(float(w) for w in data["wz_radps"]),
            camera=CameraModelSpec.from_dict(data.get("camera", {})),
            isp=IspDegradationSpec.from_dict(data.get("isp", {})),
            render_depth=bool(data.get("render_depth", True)),
        )


# ── VLN Dataset & Action Seams (LightNav-0.5 Compatible) ────────────────────


@dataclass(frozen=True)
class EmbodimentSpec:
    base_type: str = "quadruped"
    radius_m: float = 0.35
    height_m: float = 0.55
    max_lin_vel_mps: float = 1.50
    max_ang_vel_radps: float = 2.00

    def __post_init__(self) -> None:
        if min(self.radius_m, self.height_m, self.max_lin_vel_mps, self.max_ang_vel_radps) <= 0.0:
            raise ValueError("embodiment dimensions and velocity limits must be positive")

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> EmbodimentSpec:
        return cls(
            base_type=str(data["base_type"]),
            radius_m=float(data["radius_m"]),
            height_m=float(data["height_m"]),
            max_lin_vel_mps=float(data["max_lin_vel_mps"]),
            max_ang_vel_radps=float(data["max_ang_vel_radps"]),
        )


def resolve_thunder_embodiment() -> EmbodimentSpec:
    """Default embodiment prior matching Thunder V4 nominal quadruped envelope."""
    return EmbodimentSpec(
        base_type="quadruped",
        radius_m=0.35,
        height_m=0.55,
        max_lin_vel_mps=1.50,
        max_ang_vel_radps=2.00,
    )


@dataclass(frozen=True)
class PointingLabel:
    """Dual-channel pointing prefix in normalized 0..999 image coordinates."""

    apos_xy: tuple[int, int] | None = None
    apos_state: str | None = None
    opos_xy: tuple[int, int] | None = None
    opos_visible: bool = False

    def __post_init__(self) -> None:
        if self.apos_state is not None and self.apos_state not in VALID_APOS_STATES:
            raise ValueError(f"invalid apos_state: {self.apos_state!r}")
        for name, pt in (("apos_xy", self.apos_xy), ("opos_xy", self.opos_xy)):
            if pt is not None and not (0 <= pt[0] < POS_AXIS_BINS and 0 <= pt[1] < POS_AXIS_BINS):
                raise ValueError(f"{name} out of [0, {POS_AXIS_BINS}): {pt}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "apos_xy": None if self.apos_xy is None else list(self.apos_xy),
            "apos_state": self.apos_state,
            "opos_xy": None if self.opos_xy is None else list(self.opos_xy),
            "opos_visible": bool(self.opos_visible),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> PointingLabel:
        a = data.get("apos_xy")
        o = data.get("opos_xy")
        return cls(
            apos_xy=None if a is None else (int(a[0]), int(a[1])),
            apos_state=data.get("apos_state"),
            opos_xy=None if o is None else (int(o[0]), int(o[1])),
            opos_visible=bool(data.get("opos_visible", False)),
        )


@dataclass(frozen=True)
class VLNFrameSample:
    frame_idx: int
    timestamp_s: float
    rgb_relpath: str
    pose_6dof: tuple[float, float, float, float, float, float]
    pointing: PointingLabel
    # H cumulative robot-local SE(2) waypoints: [forward_m, lateral_m (+left), yaw_rad (+ccw)].
    se2_waypoints: tuple[tuple[float, float, float], ...]
    depth_relpath: str | None = None
    # Optional 3D height delta per horizon step for future stair/slope extensions.
    z_deltas_m: tuple[float, ...] = ()
    is_stop: bool = False

    def __post_init__(self) -> None:
        if self.frame_idx < 0 or self.timestamp_s < 0.0:
            raise ValueError("frame_idx and timestamp_s must be non-negative")
        if len(self.se2_waypoints) == 0:
            raise ValueError("se2_waypoints must be non-empty")
        if self.z_deltas_m and len(self.z_deltas_m) != len(self.se2_waypoints):
            raise ValueError("z_deltas_m length must match se2_waypoints")
        object.__setattr__(self, "rgb_relpath", _to_posix(self.rgb_relpath))
        object.__setattr__(self, "depth_relpath", _to_posix(self.depth_relpath))

    def to_dict(self) -> dict[str, Any]:
        return {
            "frame_idx": int(self.frame_idx),
            "timestamp_s": float(self.timestamp_s),
            "rgb_relpath": _to_posix(self.rgb_relpath),
            "depth_relpath": _to_posix(self.depth_relpath),
            "pose_6dof": [float(v) for v in self.pose_6dof],
            "pointing": self.pointing.to_dict(),
            "se2_waypoints": [[float(x), float(y), float(th)] for x, y, th in self.se2_waypoints],
            "z_deltas_m": [float(z) for z in self.z_deltas_m],
            "is_stop": bool(self.is_stop),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> VLNFrameSample:
        return cls(
            frame_idx=int(data["frame_idx"]),
            timestamp_s=float(data["timestamp_s"]),
            rgb_relpath=str(data["rgb_relpath"]),
            depth_relpath=data.get("depth_relpath"),
            pose_6dof=tuple(float(v) for v in data["pose_6dof"][:6]),
            pointing=PointingLabel.from_dict(data["pointing"]),
            se2_waypoints=tuple(
                (float(w[0]), float(w[1]), float(w[2])) for w in data["se2_waypoints"]
            ),
            z_deltas_m=tuple(float(z) for z in data.get("z_deltas_m", ())),
            is_stop=bool(data.get("is_stop", False)),
        )


@dataclass(frozen=True)
class VLNEpisodeRecord:
    episode_id: str
    world_id: str
    seed: int
    task_type: str
    instruction: str
    instruction_zh: str
    target_object_id: str | None
    embodiment: EmbodimentSpec
    camera: CameraModelSpec
    frames: tuple[VLNFrameSample, ...]
    dt_s: float = 1.0 / DEFAULT_VIDEO_FPS
    horizon: int = DEFAULT_HORIZON
    detour_applied: bool = False

    def __post_init__(self) -> None:
        if self.task_type not in VALID_TASK_TYPES:
            raise ValueError(f"invalid task_type: {self.task_type!r}")
        if not self.frames:
            raise ValueError("episode must contain at least one frame")

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": SCHEMA_VERSION,
            "episode_id": self.episode_id,
            "world_id": self.world_id,
            "seed": int(self.seed),
            "task_type": self.task_type,
            "instruction": self.instruction,
            "instruction_zh": self.instruction_zh,
            "target_object_id": self.target_object_id,
            "embodiment": self.embodiment.to_dict(),
            "camera": self.camera.to_dict(),
            "dt_s": float(self.dt_s),
            "horizon": int(self.horizon),
            "detour_applied": bool(self.detour_applied),
            "frames": [f.to_dict() for f in self.frames],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> VLNEpisodeRecord:
        return cls(
            episode_id=str(data["episode_id"]),
            world_id=str(data["world_id"]),
            seed=int(data["seed"]),
            task_type=str(data["task_type"]),
            instruction=str(data["instruction"]),
            instruction_zh=str(data.get("instruction_zh", "")),
            target_object_id=data.get("target_object_id"),
            embodiment=EmbodimentSpec.from_dict(data["embodiment"]),
            camera=CameraModelSpec.from_dict(data["camera"]),
            dt_s=float(data.get("dt_s", 1.0 / DEFAULT_VIDEO_FPS)),
            horizon=int(data.get("horizon", DEFAULT_HORIZON)),
            detour_applied=bool(data.get("detour_applied", False)),
            frames=tuple(VLNFrameSample.from_dict(f) for f in data["frames"]),
        )


@dataclass(frozen=True)
class RVQManifest:
    """LightNav-0.5-compatible RVQ action tokenizer bundle manifest."""

    horizon: int = DEFAULT_HORIZON
    levels: tuple[int, ...] = (256, 256, 256)
    representation: str = "prior_se2_diff"
    dt_s: float = 1.0 / DEFAULT_VIDEO_FPS
    stop_codes: tuple[int, ...] = (0, 0, 0)
    v_max_mps: float = 1.50
    w_max_radps: float = 2.00

    def __post_init__(self) -> None:
        if len(self.levels) != len(self.stop_codes):
            raise ValueError("levels and stop_codes must have the same depth")
        if self.representation not in ("prior_se2_diff", "se2_diff", "ego_abs"):
            raise ValueError(f"unknown RVQ representation: {self.representation!r}")

    def to_dict(self) -> dict[str, Any]:
        return {
            "format_version": 2,
            "method": "rvq",
            "horizon": int(self.horizon),
            "representation": self.representation,
            "levels": [int(n) for n in self.levels],
            "feature_dim": int(self.horizon) * 3,
            "codebook_files": [f"codebook_l{i}.npy" for i in range(len(self.levels))],
            "jacobian_weights_file": "jacobian_weights.npy",
            "stop": {"l0": int(self.stop_codes[0]), "codes": [int(c) for c in self.stop_codes]},
            "prior": {
                "kind": "source_spec",
                "default": {"v_max_mps": float(self.v_max_mps), "w_max_radps": float(self.w_max_radps)},
                "dt_s": float(self.dt_s),
            },
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> RVQManifest:
        stop = data["stop"]
        prior_def = (data.get("prior") or {}).get("default") or {}
        return cls(
            horizon=int(data["horizon"]),
            levels=tuple(int(n) for n in data["levels"]),
            representation=str(data["representation"]),
            dt_s=float((data.get("prior") or {}).get("dt_s", 1.0 / DEFAULT_VIDEO_FPS)),
            stop_codes=tuple(int(c) for c in stop["codes"]),
            v_max_mps=float(prior_def.get("v_max_mps", 1.50)),
            w_max_radps=float(prior_def.get("w_max_radps", 2.00)),
        )
