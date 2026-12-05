# LingTu Vision Core Kernel (`lingtu_vision_core`)

Safe (`#![forbid(unsafe_code)]`) Rust PyO3 zero-copy `PyBuffer` compute kernel consolidating LingTu's hot perception, tracking, BPU post-processing, and frontier extraction loops behind one compiled extension module.

## Exported Functions

| Module | Functions | Python Consumer |
| --- | --- | --- |
| `projection` | `mask_to_pointcloud`, `person_depth_sample`, `bbox_depth_stats`, `bbox_depth_project` | `src/perception/tracking/projection.py` |
| `geometry` | `pinhole_ray`, `voxel_first_indices`, `voxel_downsample_points`, `match_box_3d`, `match_box_objects` | `src/perception/tracking/projection.py`, `instance_tracker.py` |
| `splat_io` | `ply_to_splat` | `src/perception/reconstruction/splat_io.py` |
| `structural_mesh` | `build_structural_glb`, `build_structural_glb_from_pcd` | `src/perception/reconstruction/structural_mesh.py` |
| `byte_tracker` | `associate_boxes`, `byte_tracker_step` | `src/perception/tracking/native_byte_tracker.py` |
| `bpu_postprocess` | `nms_by_class`, `decode_yoloe_detections`, `decode_dfl_heads`, `decode_proto_masks` | `src/perception/detection/bpu_detector.py`, `src/perception/detection/yolo_trt.py` |
| `image_ops` | `laplacian_variance`, `letterbox_resize`, `letterbox_nv12`, `letterbox_bgr_to_nv12`, `letterbox_bgr_to_nchw_f32` | `src/perception/detection/laplacian_filter.py`, `src/perception/detection/bpu_detector.py`, `src/perception/detection/yolo_trt.py` |
| `tracking` | `geometric_similarity`, `match_detections_3d` | `src/perception/tracking/instance_tracker.py` |
| `scene_graph` | `dbscan_regions_3d`, `compute_spatial_relations_3d`, `compute_spatial_relations_objects`, `SpatialRelation` | `src/perception/tracking/scene_graph_builder.py`, `src/runtime/msgs/scene.py` |
| `frontiers` | `extract_frontier_clusters`, `tsp_sort_order`, `score_frontiers_numeric` | `src/decision/frontiers/scorer.py` |
| `goals` | `select_next_target_index` | `src/decision/goals/resolver.py` |
| `lib` | `vision_core_version` | Diagnostics / loader |

## Build & Install

### Windows (MSVC)

```powershell
$env:PYO3_PYTHON = (Resolve-Path .venv\Scripts\python.exe)
cargo build --offline --release -p lingtu_vision_core
Copy-Item build/cargo-target/release/lingtu_vision_core.dll build/kernels/lingtu_vision_core.pyd -Force
```

### Linux (x86_64 / aarch64)

```bash
PYO3_PYTHON="$(pwd)/.venv/bin/python" \
  cargo build --manifest-path src/kernels/perception/vision_core/Cargo.toml --release
cp src/kernels/perception/vision_core/target/release/liblingtu_vision_core.so \
   src/kernels/perception/vision_core/target/release/lingtu_vision_core.so
```

On macOS, pass `RUSTFLAGS="-C link-arg=-undefined -C link-arg=dynamic_lookup"` when building the `cdylib` and copy `liblingtu_vision_core.dylib` to `lingtu_vision_core.so`.

## Unit Tests

Pure-Rust unit tests run without linking Python on every platform:

```bash
cargo test --manifest-path src/kernels/perception/vision_core/Cargo.toml --release --no-default-features
```

## Runtime Discovery & Fallback

`kernels.perception.vision_core.loader` discovers the compiled extension automatically from:

1. `LINGTU_VISION_CORE_LIB` (explicit library path override)
2. Workspace `lib/` and `build/kernels/`
3. Crate `target/{release,debug}/` and workspace `target/release/`
4. Installed `lingtu_vision_core` module on `sys.path`

Set `LINGTU_VISION_CORE_DISABLE=1` to bypass the native extension and run the pure-Python/NumPy reference implementations.

## Frame geometry

The projection and scene-graph callers live in `src/perception/tracking/`.
The spatial memory package consumes tracker output. It does not run a second
object-pair classifier. Mask projection and DBSCAN already used native kernels.

* Point-cloud fusion keeps the first finite point in each occupied voxel in
  lexicographic cell order. NumPy still owns the final random cap, so seeding
  it reproduces the same sampled rows on both backends.
* Greedy association keeps the semantic and bidirectional point-cloud stages.
  The same-label fallback considers unclaimed tracks strictly within the
  existing merge radius. For a measured box it prefers candidates meeting
  the configured 3D IoU threshold and minimises squared Mahalanobis distance
  using scalar track and observation variances. Without a qualifying overlap
  it picks the nearest eligible track. Equal scores retain insertion order.
  The optional Hungarian assignment policy is unchanged.
* `inside` points from the enclosed box to its container and has zero surface
  gap. Contact with an interior face is allowed. Identical boxes do not
  enclose one another. The predicate describes axis-aligned geometry only.

### Local timings

Windows x64, CPython 3.10.12, NumPy 1.26.4, release extension. Each row is an
independent frame-sized operation on seeded synthetic inputs, timed through
its Python caller after one warm-up. Values are milliseconds over 21 samples.
The box-matching input deliberately has 120 tracks of the same class.

| Workload | Python median / P90 | Previous Rust median / P90 | Fused zero-copy Rust median / P90 |
| --- | ---: | ---: | ---: |
| 8 RGB-D masks in a 640 × 480 frame | 30.625 / 36.824 | 18.569 / 20.357 | 5.257 / 6.228 |
| 8 depth boxes of 120 × 90 pixels | 2.915 / 3.605 | 1.498 / 1.770 | 0.299 / 0.446 |
| 16 individual pinhole rays | 0.058 / 0.085 | 0.039 / 0.041 | 0.024 / 0.024 |
| 8 fused clouds of 1,536 points | 12.932 / 16.435 | 3.600 / 4.966 | 1.844 / 2.399 |
| 16 detections against 120 tracks | 4.866 / 5.737 | 2.620 / 4.171 | 0.487 / 0.799 |
| Scene relations for 120 objects | 95.106 / 120.508 | 13.579 / 30.524 | 2.424 / 3.142 |

The mask and scene baselines were timed with the original extension before
editing. The other four baseline rows replayed the original Python callers
on the final benchmark inputs. The previous matching policy used distance
and the previous scene classifier omitted containment. The updated Python
and Rust columns implement the same policy. Scene timings include building
Python relation objects. The wide P90 reflects variability on this host.

Run the two backends in separate processes from the repository root.

```powershell
$env:PYTHONPATH = "src;."
$env:LINGTU_VISION_CORE_DISABLE = "1"
.venv/Scripts/python.exe tools/bench/vision_geometry.py
Remove-Item Env:LINGTU_VISION_CORE_DISABLE
.venv/Scripts/python.exe tools/bench/vision_geometry.py
```
