"""Shared data contracts for the LingTu Real2Sim MuJoCo 4.1.0 Filament PBR pipeline."""

from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

DEFAULT_REFERENCE_INDICES: tuple[int, ...] = (0, 10, 21, 31)


def resolve_agentic_rsr_src() -> Path | None:
    """Resolve optional upstream Agentic RSR src path from AGENTIC_RSR_SRC env var."""
    env_val = os.environ.get("AGENTIC_RSR_SRC", "").strip()
    if not env_val:
        return None
    candidate = Path(env_val).expanduser().resolve()
    return candidate if candidate.is_dir() else None


def resolve_bench_path(*parts: str) -> Path | None:
    """Resolve an optional dataset path under LINGTU_BENCH_ROOT if configured and present."""
    root = os.environ.get("LINGTU_BENCH_ROOT", "").strip()
    if not root:
        return None
    candidate = Path(root).expanduser().resolve().joinpath(*parts)
    return candidate if candidate.exists() else None


@dataclass
class CameraSpec:
    name: str
    lookat: tuple[float, float, float]
    distance: float
    azimuth: float
    elevation: float
    fovy: float = 46.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "lookat": [float(v) for v in self.lookat],
            "distance": float(self.distance),
            "azimuth": float(self.azimuth),
            "elevation": float(self.elevation),
            "fovy": float(self.fovy),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CameraSpec:
        lk = data["lookat"]
        return cls(
            name=str(data.get("name", "camera")),
            lookat=(float(lk[0]), float(lk[1]), float(lk[2])),
            distance=float(data["distance"]),
            azimuth=float(data["azimuth"]),
            elevation=float(data["elevation"]),
            fovy=float(data.get("fovy", 46.0)),
        )


@dataclass
class BuildingSpec:
    pos: tuple[float, float, float]
    hx: float
    hy: float
    wall_h: float
    yaw: float = 0.0
    footprint_xy: list[tuple[float, float]] = field(default_factory=list)
    has_roof: bool = True
    roof_h: float = 1.2
    roof_type: str = "gabled"
    ridge_x: bool = True
    style: int = 0
    roof_style: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "hx": float(self.hx),
            "hy": float(self.hy),
            "wall_h": float(self.wall_h),
            "yaw": float(self.yaw),
            "footprint_xy": [[float(x), float(y)] for x, y in self.footprint_xy],
            "has_roof": bool(self.has_roof),
            "roof_h": float(self.roof_h),
            "roof_type": str(self.roof_type),
            "ridge_x": bool(self.ridge_x),
            "style": int(self.style),
            "roof_style": int(self.roof_style),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> BuildingSpec:
        p = data["pos"]
        fp = [(float(pt[0]), float(pt[1])) for pt in data.get("footprint_xy", [])]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            hx=float(data["hx"]),
            hy=float(data["hy"]),
            wall_h=float(data["wall_h"]),
            yaw=float(data.get("yaw", 0.0)),
            footprint_xy=fp,
            has_roof=bool(data.get("has_roof", True)),
            roof_h=float(data.get("roof_h", 1.2)),
            roof_type=str(data.get("roof_type", "gabled")),
            ridge_x=bool(data.get("ridge_x", True)),
            style=int(data.get("style", 0)),
            roof_style=int(data.get("roof_style", 0)),
        )


@dataclass
class FenceSpec:
    pos: tuple[float, float, float]
    hx: float
    hy: float
    h: float
    yaw: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "hx": float(self.hx),
            "hy": float(self.hy),
            "h": float(self.h),
            "yaw": float(self.yaw),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> FenceSpec:
        p = data["pos"]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            hx=float(data["hx"]),
            hy=float(data["hy"]),
            h=float(data["h"]),
            yaw=float(data.get("yaw", 0.0)),
        )


@dataclass
class CarSpec:
    pos: tuple[float, float, float]
    gz: float
    half: tuple[float, float, float]
    yaw: float
    quat: tuple[float, float, float, float]
    body_type: str = "sedan"
    paint: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "gz": float(self.gz),
            "half": [float(v) for v in self.half],
            "yaw": float(self.yaw),
            "quat": [float(v) for v in self.quat],
            "body_type": str(self.body_type),
            "paint": int(self.paint),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CarSpec:
        p = data["pos"]
        h = data["half"]
        q = data["quat"]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            gz=float(data["gz"]),
            half=(float(h[0]), float(h[1]), float(h[2])),
            yaw=float(data["yaw"]),
            quat=(float(q[0]), float(q[1]), float(q[2]), float(q[3])),
            body_type=str(data.get("body_type", "sedan")),
            paint=int(data.get("paint", 0)),
        )


@dataclass
class TreeSpec:
    pos: tuple[float, float, float]
    h: float
    crown_r: float
    trunk_r: float
    seed: int = 0
    species: str = "broadleaf"

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "h": float(self.h),
            "crown_r": float(self.crown_r),
            "trunk_r": float(self.trunk_r),
            "seed": int(self.seed),
            "species": str(self.species),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TreeSpec:
        p = data["pos"]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            h=float(data["h"]),
            crown_r=float(data["crown_r"]),
            trunk_r=float(data["trunk_r"]),
            seed=int(data.get("seed", 0)),
            species=str(data.get("species", "broadleaf")),
        )


@dataclass
class HedgeSpec:
    pos: tuple[float, float, float]
    rx: float
    ry: float
    h: float
    yaw: float = 0.0
    seed: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "rx": float(self.rx),
            "ry": float(self.ry),
            "h": float(self.h),
            "yaw": float(self.yaw),
            "seed": int(self.seed),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> HedgeSpec:
        p = data["pos"]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            rx=float(data["rx"]),
            ry=float(data["ry"]),
            h=float(data["h"]),
            yaw=float(data.get("yaw", 0.0)),
            seed=int(data.get("seed", 0)),
        )


@dataclass
class CylinderSpec:
    kind: str
    pos: tuple[float, float, float]
    gz: float
    rad: float
    half_h: float
    pts: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": str(self.kind),
            "pos": [float(v) for v in self.pos],
            "gz": float(self.gz),
            "rad": float(self.rad),
            "half_h": float(self.half_h),
            "pts": int(self.pts),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CylinderSpec:
        p = data["pos"]
        return cls(
            kind=str(data.get("kind", "pole")),
            pos=(float(p[0]), float(p[1]), float(p[2])),
            gz=float(data["gz"]),
            rad=float(data["rad"]),
            half_h=float(data["half_h"]),
            pts=int(data.get("pts", 0)),
        )


@dataclass
class CurbSpec:
    pos: tuple[float, float, float]
    hl: float
    yaw: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "hl": float(self.hl),
            "yaw": float(self.yaw),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> CurbSpec:
        p = data["pos"]
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            hl=float(data["hl"]),
            yaw=float(data["yaw"]),
        )


@dataclass
class OverhangBoxSpec:
    pos: tuple[float, float, float]
    half: tuple[float, float, float]
    quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    kind: str = "overhang"

    def to_dict(self) -> dict[str, Any]:
        return {
            "pos": [float(v) for v in self.pos],
            "half": [float(v) for v in self.half],
            "quat": [float(v) for v in self.quat],
            "kind": str(self.kind),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> OverhangBoxSpec:
        p = data["pos"]
        h = data["half"]
        q = data.get("quat", [1.0, 0.0, 0.0, 0.0])
        return cls(
            pos=(float(p[0]), float(p[1]), float(p[2])),
            half=(float(h[0]), float(h[1]), float(h[2])),
            quat=(float(q[0]), float(q[1]), float(q[2]), float(q[3])),
            kind=str(data.get("kind", "overhang")),
        )


@dataclass
class SceneBlueprint:
    scene_id: str
    bounds: tuple[float, float, float, float]
    z_apron: float
    robot: tuple[float, float, float, float]
    cameras: list[CameraSpec] = field(default_factory=list)
    buildings: list[BuildingSpec] = field(default_factory=list)
    fences: list[FenceSpec] = field(default_factory=list)
    cars: list[CarSpec] = field(default_factory=list)
    trees: list[TreeSpec] = field(default_factory=list)
    hedges: list[HedgeSpec] = field(default_factory=list)
    poles: list[CylinderSpec] = field(default_factory=list)
    trunks: list[CylinderSpec] = field(default_factory=list)
    curbs: list[CurbSpec] = field(default_factory=list)
    path: list[tuple[float, float, float]] = field(default_factory=list)
    overhangs: list[OverhangBoxSpec] = field(default_factory=list)
    stage1_dir: str = ""
    building_points_path: str = ""
    overhang_points_path: str = ""
    source_dataset: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "scene_id": self.scene_id,
            "bounds": [float(v) for v in self.bounds],
            "z_apron": float(self.z_apron),
            "robot": [float(v) for v in self.robot],
            "cameras": [c.to_dict() for c in self.cameras],
            "buildings": [b.to_dict() for b in self.buildings],
            "fences": [f.to_dict() for f in self.fences],
            "cars": [c.to_dict() for c in self.cars],
            "trees": [t.to_dict() for t in self.trees],
            "hedges": [h.to_dict() for h in self.hedges],
            "poles": [p.to_dict() for p in self.poles],
            "trunks": [t.to_dict() for t in self.trunks],
            "curbs": [c.to_dict() for c in self.curbs],
            "path": [[float(x), float(y), float(z)] for x, y, z in self.path],
            "overhangs": [o.to_dict() for o in self.overhangs],
            "stage1_dir": self.stage1_dir,
            "building_points_path": self.building_points_path,
            "overhang_points_path": self.overhang_points_path,
            "source_dataset": self.source_dataset,
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any], *, stage1_dir: str = "") -> SceneBlueprint:
        b = data["bounds"]
        r = data["robot"]
        return cls(
            scene_id=str(data.get("scene_id", "semantickitti_05")),
            bounds=(float(b[0]), float(b[1]), float(b[2]), float(b[3])),
            z_apron=float(data["z_apron"]),
            robot=(float(r[0]), float(r[1]), float(r[2]), float(r[3])),
            cameras=[CameraSpec.from_dict(c) for c in data.get("cameras", [])],
            buildings=[BuildingSpec.from_dict(item) for item in data.get("buildings", [])],
            fences=[FenceSpec.from_dict(item) for item in data.get("fences", [])],
            cars=[CarSpec.from_dict(item) for item in data.get("cars", [])],
            trees=[TreeSpec.from_dict(item) for item in data.get("trees", [])],
            hedges=[HedgeSpec.from_dict(item) for item in data.get("hedges", [])],
            poles=[CylinderSpec.from_dict(item) for item in data.get("poles", [])],
            trunks=[CylinderSpec.from_dict(item) for item in data.get("trunks", [])],
            curbs=[CurbSpec.from_dict(item) for item in data.get("curbs", [])],
            path=[(float(p[0]), float(p[1]), float(p[2])) for p in data.get("path", [])],
            overhangs=[OverhangBoxSpec.from_dict(item) for item in data.get("overhangs", [])],
            stage1_dir=str(data.get("stage1_dir") or stage1_dir),
            building_points_path=str(data.get("building_points_path", "")),
            overhang_points_path=str(data.get("overhang_points_path", "")),
            source_dataset=str(data.get("source_dataset", "")),
        )

    def save(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.to_dict(), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return path

    @classmethod
    def load(cls, path: Path) -> SceneBlueprint:
        data = json.loads(path.read_text(encoding="utf-8"))
        return cls.from_dict(data, stage1_dir=str(path.parent))


@dataclass
class AssetBundle:
    asset_dir: Path
    textures_dir: Path
    meshes_dir: Path
    texture_files: dict[str, Path] = field(default_factory=dict)
    mesh_files: dict[str, Path] = field(default_factory=dict)
    material_xml: list[str] = field(default_factory=list)
    lighting_xml: list[str] = field(default_factory=list)
    mesh_asset_xml: list[str] = field(default_factory=list)
    visual_body_xml: list[str] = field(default_factory=list)
    buildings: list[BuildingSpec] = field(default_factory=list)
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass
class HFieldSpec:
    name: str
    bin_path: Path
    cx: float
    cy: float
    rx: float
    ry: float
    z_min: float
    z_span: float
    base_thickness: float = 0.45
    nrow: int = 0
    ncol: int = 0


@dataclass
class ColliderBundle:
    hfield: HFieldSpec | None = None
    overhang_boxes: list[OverhangBoxSpec] = field(default_factory=list)
    asset_xml: list[str] = field(default_factory=list)
    body_xml: list[str] = field(default_factory=list)
    counts: dict[str, int] = field(default_factory=dict)


@dataclass
class RenderOptions:
    width: int = 640
    height: int = 360
    shadows: bool = True
    reflections: bool = True
    post_processing: bool = True
    skybox: bool = True
    haze: bool = True
    render_depth: bool = False
    far_clip_m: float = 450.0


@dataclass
class VideoFrameSpec:
    frame_index: int
    camera: CameraSpec
    body_poses: dict[str, tuple[list[float], list[float]]] = field(default_factory=dict)
    badge_title: str = ""
    badge_subtitle: str = ""
    badge_accent: tuple[int, int, int] = (56, 189, 248)
    reflections: bool = True


@dataclass
class ViewEvalMetrics:
    camera: str
    reference_index: int
    depth_mae_m: float
    lab_delta_e76: float
    ssim: float
    depth_coverage: float
    masked_depth_mae_m: float
    foreground_iou: float
    masked_valid_pixels: int = 0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class EvalSummary:
    round_name: str
    passed: bool
    depth_mae_mean_m: float
    lab_delta_e76_mean: float
    ssim_mean: float
    normalized_loss: float
    min_depth_coverage: float
    masked_depth_mae_mean_m: float
    foreground_iou_mean: float
    views: list[ViewEvalMetrics] = field(default_factory=list)
    upstream_report_path: str = ""
    raw_upstream_report: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "round_name": self.round_name,
            "passed": bool(self.passed),
            "depth_mae_mean_m": float(self.depth_mae_mean_m),
            "lab_delta_e76_mean": float(self.lab_delta_e76_mean),
            "ssim_mean": float(self.ssim_mean),
            "normalized_loss": float(self.normalized_loss),
            "min_depth_coverage": float(self.min_depth_coverage),
            "masked_depth_mae_mean_m": float(self.masked_depth_mae_mean_m),
            "foreground_iou_mean": float(self.foreground_iou_mean),
            "views": [v.to_dict() for v in self.views],
            "upstream_report_path": self.upstream_report_path,
        }


@dataclass
class Stage3Report:
    mujoco_version: str
    static_probe_passed: bool
    static_probe_drift_m: float
    static_probe_rotation_rad: float
    static_probe_wall_s: float
    corridor_min_clearance_m: dict[str, float] = field(default_factory=dict)
    hero_clearance_m: dict[str, float] = field(default_factory=dict)
    quadruped_stance_passed: bool = False
    quadruped_stance_details: dict[str, Any] = field(default_factory=dict)
    overhang_test_passed: bool = False
    overhang_test_details: dict[str, Any] = field(default_factory=dict)
    collision_geoms: dict[str, int] = field(default_factory=dict)
    final_mjcf_path: str = ""
    raw_static_report: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "mujoco_version": self.mujoco_version,
            "static_probe_passed": bool(self.static_probe_passed),
            "static_probe_drift_m": float(self.static_probe_drift_m),
            "static_probe_rotation_rad": float(self.static_probe_rotation_rad),
            "static_probe_wall_s": float(self.static_probe_wall_s),
            "corridor_min_clearance_m": dict(self.corridor_min_clearance_m),
            "hero_clearance_m": dict(self.hero_clearance_m),
            "quadruped_stance_passed": bool(self.quadruped_stance_passed),
            "quadruped_stance_details": dict(self.quadruped_stance_details),
            "overhang_test_passed": bool(self.overhang_test_passed),
            "overhang_test_details": dict(self.overhang_test_details),
            "collision_geoms": dict(self.collision_geoms),
            "final_mjcf_path": self.final_mjcf_path,
        }
