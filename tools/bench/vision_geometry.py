"""Time frame geometry through the selected Python or Rust caller bindings."""

from statistics import median
from time import perf_counter
from types import SimpleNamespace

import numpy as np

from kernels.perception.vision_core.loader import vision_core_backend
from perception.tracking import projection
from perception.tracking.instance_tracker import InstanceTracker
from perception.tracking.scene_graph_builder import SceneGraphBuilder
from perception.tracking.tracked_objects import TrackedObject
from runtime.msgs.sensor import CameraIntrinsics


def measure(name, operation):
    operation()
    times = []
    for _ in range(21):
        start = perf_counter()
        operation()
        times.append((perf_counter() - start) * 1000)
    print(f"{name:20} {median(times):8.3f} {np.percentile(times, 90):8.3f}")


def main():
    rng = np.random.default_rng(731)
    camera = CameraIntrinsics(fx=580, fy=585, cx=320, cy=240)
    depth = rng.integers(800, 3500, (480, 640), dtype=np.uint16)
    masks = []
    for i in range(8):
        mask = np.zeros_like(depth, dtype=bool)
        mask[40 + 28 * i : 120 + 28 * i, 60 * i : 60 * i + 90] = True
        masks.append(mask)
    transform = np.eye(4)
    clouds = [rng.normal(0, 0.1, (1536, 3)) for _ in masks]
    positions = rng.uniform([0, 0, 0], [5, 5, 2], (120, 3))
    objects = {i: TrackedObject(i, "crate", p, 0.9, extent=rng.uniform(0.12, 0.5, 3)) for i, p in enumerate(positions)}
    tracker = InstanceTracker(merge_distance=0.9)
    tracker._objects.update(objects)
    empty = np.array([])
    detections = [
        projection.Detection3D(
            position=p + 0.05,
            width_3d=0.55,
            height_3d=0.48,
            bbox_2d=empty,
            label="crate",
            score=0.9,
            depth=2.0,
            features=empty,
        )
        for p in positions[:16]
    ]
    scene = SceneGraphBuilder(objects)
    print(vision_core_backend(), "median_ms   p90_ms")
    measure("8 RGB-D masks", lambda: [projection.mask_to_pointcloud(m, depth, camera, transform) for m in masks])
    boxes = [
        SimpleNamespace(bbox=np.array([x, 45, x + 120, 135]), label="crate", score=0.9) for x in range(35, 515, 60)
    ]
    measure(
        "8 bbox-depth ROIs",
        lambda: [projection.bbox_median_depth_to_detection3d(box, depth, transform, camera) for box in boxes],
    )
    measure("16 pinhole rays", lambda: [projection.project_to_3d(i * 32.0, i * 22.0, 2.0, camera) for i in range(16)])
    measure("8 fused clouds", lambda: [projection._voxel_downsample(p, 0.02, 1024) for p in clouds])
    measure("16 x 120 matches", lambda: [tracker._find_match(d) for d in detections])
    measure("120-object scene", scene.compute_spatial_relations)


if __name__ == "__main__":
    np.random.seed(731)
    main()
