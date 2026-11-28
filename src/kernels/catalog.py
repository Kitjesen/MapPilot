"""Portable compute-kernel migration catalog.

Metadata only. Runtime code should not branch on this file; it is for audits
and build scripts.

Only list materialized kernel directories here. Production C++ navigation
kernels that already live under ``src/nav/cpp`` stay with that owning
domain instead of getting speculative placeholder paths under ``src/kernels``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

BoundaryKind = Literal["c_abi", "process_abi"]
ImplementationLane = Literal[
    "cpp_portable",
    "rust_candidate",
]
MigrationStatus = Literal[
    "contract_first",
    "first_wave",
]


@dataclass(frozen=True)
class KernelTarget:
    """One compute surface that may move behind a portable boundary."""

    key: str
    layer: str
    responsibility: str
    current_paths: tuple[str, ...]
    target_path: str
    boundary: BoundaryKind
    lane: ImplementationLane
    status: MigrationStatus
    first_wave: bool
    notes: str = ""


def _target(
    key: str,
    layer: str,
    responsibility: str,
    current_paths: tuple[str, ...],
    target_path: str,
    boundary: BoundaryKind,
    lane: ImplementationLane,
    status: MigrationStatus,
    *,
    first_wave: bool = False,
    notes: str = "",
) -> KernelTarget:
    return KernelTarget(
        key=key,
        layer=layer,
        responsibility=responsibility,
        current_paths=current_paths,
        target_path=target_path,
        boundary=boundary,
        lane=lane,
        status=status,
        first_wave=first_wave,
        notes=notes,
    )


CALIBRATION_NOTES = (
    "Offline calibration path, not a robot runtime blocker. The Rust kernel covers "
    "fixed-correspondence CT-ICP plus CT-GICP Mahalanobis residual/Jacobian/"
    "Hessian math, Rust-owned correspondence search, and a CT-GICP two-pose "
    "optimizer behind a C ABI. The dynamic integrator calls the Rust optimizer "
    "ABI directly and can require Rust success instead of silently falling back "
    "to GTSAM LM. Visual calibration no longer uses GTSAM Pose3::Expmap, the "
    "dynamic integrator header stores Eigen poses instead of exposing GTSAM Pose3, "
    "and the default build is GTSAM-free."
)

POINTCLOUD_CODEC_NOTES = (
    "Gateway/browser live-cloud and scene-cache hot path. Materialized as a "
    "zero-dependency Rust cdylib (`lingtu_pointcloud_codec`) covering PCLD "
    "v1/v2 float32<->int16 wire encode/decode plus stateful `LtCloudSceneCache` "
    "63-bit voxel accumulation, hit promotion, and stale-grace eviction, with "
    "Python/NumPy fallback when the native library is absent."
)

VISION_CORE_NOTES = (
    "Safe (`#![forbid(unsafe_code)]`) Rust PyO3 (`abi3-py310`) extension "
    "(`lingtu_vision_core`) consolidating 22 hot perception, tracking, BPU/TRT "
    "post-processing, belief-propagation, scene-graph, structural-mesh, "
    "3DGS splat packing, semantic cloud labeling, goal-selection, and frontier "
    "compute kernels (`mask_to_pointcloud`, `person_depth_sample`, "
    "`project_rgbd_frame`, `unpack_colored_cloud`, `build_structural_glb`, "
    "`build_structural_glb_from_pcd`, `ply_to_splat`, `label_cloud_nearest`, "
    "`associate_boxes`, `nms_by_class`, `decode_yoloe_detections`, "
    "`decode_dfl_heads`, `decode_proto_masks`, `extract_frontier_clusters`, "
    "`tsp_sort_order`, `score_frontiers_numeric`, `select_next_target_index`, "
    "`propagate_beliefs_step`, `geometric_similarity`, `match_detections_3d`, "
    "`dbscan_regions_3d`, `compute_spatial_relations_3d`), discovered via "
    "`kernels.perception.vision_core.loader` with `LINGTU_VISION_CORE_DISABLE=1` "
    "pure-Python fallback."
)


KERNEL_TARGETS: tuple[KernelTarget, ...] = (
    _target(
        "camera_lidar_calibration_optimizer",
        "calibration tooling",
        "Estimate camera-LiDAR extrinsics with ICP/GICP and CT interpolation factors",
        ("tools/calibration/camera_lidar/direct_visual_lidar_calibration",),
        "src/kernels/calibration/camera_lidar_optimizer",
        "process_abi",
        "rust_candidate",
        "contract_first",
        notes=CALIBRATION_NOTES,
    ),
    _target(
        "gateway_pointcloud_codec",
        "L6 interface",
        "Encode/decode live PCLD v1/v2 websocket frames and accumulate/prune browser voxel scene cache",
        (
            "src/runtime/utils/binary_codec.py",
            "src/gateway/services/cloud_scene_cache.py",
            "src/gateway/gateway_module.py",
        ),
        "src/kernels/gateway/pointcloud_codec",
        "c_abi",
        "rust_candidate",
        "first_wave",
        first_wave=True,
        notes=POINTCLOUD_CODEC_NOTES,
    ),
    _target(
        "vision_core",
        "L4 capability modules",
        "Accelerate perception projection, RGB-D coloring, ByteTrack/3D Hungarian/DBSCAN/spatial-relations, BPU/TRT NMS+DFL+proto masks, belief propagation, goal selection, and frontier scoring/TSP",
        (
            "src/perception/tracking/projection.py",
            "src/perception/reconstruction/color_projector.py",
            "src/perception/reconstruction/semantic_labeler.py",
            "src/perception/reconstruction/splat_io.py",
            "src/perception/reconstruction/structural_mesh.py",
            "src/perception/tracking/native_byte_tracker.py",
            "src/perception/detection/bpu_detector.py",
            "src/perception/detection/yolo_trt.py",
            "src/perception/tracking/instance_tracker.py",
            "src/perception/tracking/scene_graph_builder.py",
            "src/memory/knowledge/belief/propagation.py",
            "src/decision/frontiers/scorer.py",
            "src/decision/goals/resolver.py",
        ),
        "src/kernels/perception/vision_core",
        "c_abi",
        "rust_candidate",
        "first_wave",
        first_wave=True,
        notes=VISION_CORE_NOTES,
    ),
)


def first_wave_targets() -> tuple[KernelTarget, ...]:
    """Kernels that materially improve deployment when isolated first."""

    return tuple(target for target in KERNEL_TARGETS if target.first_wave)


def target_by_key(key: str) -> KernelTarget:
    """Return a kernel target by stable key."""

    for target in KERNEL_TARGETS:
        if target.key == key:
            return target
    raise KeyError(key)


__all__ = [
    "KERNEL_TARGETS",
    "BoundaryKind",
    "ImplementationLane",
    "KernelTarget",
    "MigrationStatus",
    "first_wave_targets",
    "target_by_key",
]
