"""Point-cloud to structured glTF 2.0 (.glb) builder and scene manifest helper.

Converts a LiDAR or RGB-D ``map.pcd`` into a clean architectural 3D scene mesh
in glTF 2.0 Y-up coordinates ``(x, z, -y)``. Dispatches directly to the native
Rust ``lingtu_vision_core`` kernel (zero NumPy import on the ``from_pcd`` path)
and falls back lazily to ``_structural_mesh_py`` when ``LINGTU_VISION_CORE_DISABLE=1``
or when the native library is absent.
"""

from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from kernels.perception.vision_core.loader import load_vision_fn


@dataclass
class StructuralMeshConfig:
    """Parameters controlling point-cloud to structural mesh reconstruction."""

    cell_size_m: float = 0.16
    ground_cell_size_m: float = 0.50
    ground_band_m: float = 0.16
    min_obstacle_height_m: float = 0.14
    max_wall_height_m: float = 2.60
    height_quant_m: float = 0.25
    overhang_clearance_m: float = 0.65
    min_cell_points: int = 3
    floor_thickness_m: float = 0.04
    use_point_rgb: bool = True


@dataclass
class StructuralMeshStats:
    """Summary of one structural GLB build."""

    output_path: Path
    input_points: int
    filtered_points: int
    vertex_count: int
    triangle_count: int
    floor_blocks: int
    structure_blocks: int
    floor_z_m: float
    bounds_min: list[float]
    bounds_max: list[float]
    size_bytes: int
    elapsed_s: float

    def to_manifest_entry(self) -> dict[str, Any]:
        return {
            "file": self.output_path.name,
            "kind": "structural",
            "vertex_count": self.vertex_count,
            "triangle_count": self.triangle_count,
            "floor_blocks": self.floor_blocks,
            "structure_blocks": self.structure_blocks,
            "floor_z_m": round(self.floor_z_m, 4),
            "size_bytes": self.size_bytes,
            "elapsed_s": round(self.elapsed_s, 3),
        }


def _py_build_structural_glb(*args: Any) -> Any:
    from ._structural_mesh_py import py_build_structural_glb

    return py_build_structural_glb(*args)


def _py_build_structural_glb_from_pcd(*args: Any) -> Any:
    from ._structural_mesh_py import py_build_structural_glb_from_pcd

    return py_build_structural_glb_from_pcd(*args)


_build_structural_glb_kernel = load_vision_fn("build_structural_glb", _py_build_structural_glb)
_build_structural_glb_from_pcd_kernel = load_vision_fn(
    "build_structural_glb_from_pcd",
    _py_build_structural_glb_from_pcd,
)


def _stats_from_summary(
    out_path: Path,
    summary: tuple[int, int, int, int, int, int, float, list[float], list[float], int],
    elapsed_s: float,
) -> StructuralMeshStats:
    (
        input_points,
        filtered_points,
        vertex_count,
        triangle_count,
        floor_blocks,
        structure_blocks,
        floor_z_m,
        bounds_min,
        bounds_max,
        size_bytes,
    ) = summary
    return StructuralMeshStats(
        output_path=out_path,
        input_points=input_points,
        filtered_points=filtered_points,
        vertex_count=vertex_count,
        triangle_count=triangle_count,
        floor_blocks=floor_blocks,
        structure_blocks=structure_blocks,
        floor_z_m=floor_z_m,
        bounds_min=bounds_min,
        bounds_max=bounds_max,
        size_bytes=size_bytes,
        elapsed_s=elapsed_s,
    )


def build_structural_glb(
    points_xyz: Any,
    output_path: str | Path,
    *,
    points_rgb: Any | None = None,
    config: StructuralMeshConfig | None = None,
) -> StructuralMeshStats:
    """Reconstruct a clean architectural glTF 2.0 ``.glb`` from LingTu XYZ points."""
    t0 = time.perf_counter()
    cfg = config or StructuralMeshConfig()
    out_path = Path(output_path)
    summary = _build_structural_glb_kernel(
        points_xyz,
        points_rgb,
        str(out_path),
        float(cfg.cell_size_m),
        float(cfg.ground_cell_size_m),
        float(cfg.min_obstacle_height_m),
        float(cfg.max_wall_height_m),
        float(cfg.height_quant_m),
        float(cfg.overhang_clearance_m),
        int(cfg.min_cell_points),
        float(cfg.floor_thickness_m),
        bool(cfg.use_point_rgb),
    )
    return _stats_from_summary(out_path, summary, time.perf_counter() - t0)


def build_structural_glb_from_pcd(
    pcd_path: str | Path,
    output_dir: str | Path,
    *,
    config: StructuralMeshConfig | None = None,
    write_manifest: bool = True,
) -> StructuralMeshStats:
    """Load ``map.pcd``, build ``scene.glb``, and optionally update ``scene_manifest.json``."""
    t0 = time.perf_counter()
    cfg = config or StructuralMeshConfig()
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    glb_path = out_dir / "scene.glb"
    summary = _build_structural_glb_from_pcd_kernel(
        str(pcd_path),
        str(glb_path),
        float(cfg.cell_size_m),
        float(cfg.ground_cell_size_m),
        float(cfg.min_obstacle_height_m),
        float(cfg.max_wall_height_m),
        float(cfg.height_quant_m),
        float(cfg.overhang_clearance_m),
        int(cfg.min_cell_points),
        float(cfg.floor_thickness_m),
        bool(cfg.use_point_rgb),
    )
    stats = _stats_from_summary(glb_path, summary, time.perf_counter() - t0)
    if write_manifest:
        update_scene_manifest(
            out_dir,
            mesh=stats.to_manifest_entry(),
            bounds={"min": stats.bounds_min, "max": stats.bounds_max},
            source={"pcd": Path(pcd_path).name, "input_points": stats.input_points},
        )
    return stats


def load_pcd_xyz(path: str | Path) -> tuple[Any, Any | None]:
    """Read a PCD file (ascii, binary, or binary_compressed) into ``(xyz, rgb)``."""
    from ._structural_mesh_py import load_pcd_xyz as _load_pcd_xyz

    return _load_pcd_xyz(path)


def write_glb(
    output_path: str | Path,
    positions: Any,
    normals: Any,
    colors: Any,
    indices: Any,
    *,
    double_sided: bool = False,
) -> int:
    """Write a self-contained binary glTF 2.0 ``.glb`` file."""
    from ._structural_mesh_py import write_glb as _write_glb

    return _write_glb(output_path, positions, normals, colors, indices, double_sided=double_sided)


def update_scene_manifest(
    output_dir: str | Path,
    *,
    mesh: dict[str, Any] | None = None,
    splat: dict[str, Any] | None = None,
    alignment: dict[str, Any] | None = None,
    bounds: dict[str, Any] | None = None,
    source: dict[str, Any] | None = None,
    coordinate_frame: str = "gltf_yup",
) -> Path:
    """Atomically merge scene asset metadata into ``<output_dir>/scene_manifest.json``."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = out_dir / "scene_manifest.json"
    existing: dict[str, Any] = {}
    if manifest_path.is_file():
        try:
            parsed = json.loads(manifest_path.read_text(encoding="utf-8"))
            if isinstance(parsed, dict):
                existing = parsed
        except (OSError, ValueError):
            existing = {}

    existing["schema_version"] = 1
    existing["coordinate_frame"] = coordinate_frame
    existing["updated_at"] = time.time()
    if mesh is not None:
        existing["mesh"] = mesh
    if splat is not None:
        existing["splat"] = splat
    if alignment is not None:
        existing["alignment"] = alignment
    if bounds is not None:
        existing["bounds"] = bounds
    if source is not None:
        merged_source = dict(existing.get("source") or {}) if isinstance(existing.get("source"), dict) else {}
        merged_source.update(source)
        existing["source"] = merged_source

    tmp = manifest_path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(existing, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, manifest_path)
    return manifest_path
