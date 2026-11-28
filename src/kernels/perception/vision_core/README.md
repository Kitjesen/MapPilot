# LingTu Vision Core Kernel (`lingtu_vision_core`)

Safe (`#![forbid(unsafe_code)]`) Rust PyO3 (`abi3-py310`) compute kernel consolidating LingTu's hot perception, tracking, BPU post-processing, and frontier extraction loops behind one compiled extension module.

## Exported Functions

| Module | Functions | Python Consumer |
| --- | --- | --- |
| `projection` | `mask_to_pointcloud`, `person_depth_sample` | `src/perception/tracking/projection.py` |
| `color_projector` | `project_rgbd_frame`, `unpack_colored_cloud` | `src/perception/reconstruction/color_projector.py` |
| `semantic_labeler` | `label_cloud_nearest` | `src/perception/reconstruction/semantic_labeler.py` |
| `splat_io` | `ply_to_splat` | `src/perception/reconstruction/splat_io.py` |
| `structural_mesh` | `build_structural_glb`, `build_structural_glb_from_pcd` | `src/perception/reconstruction/structural_mesh.py` |
| `byte_tracker` | `associate_boxes` | `src/perception/tracking/native_byte_tracker.py` |
| `bpu_postprocess` | `nms_by_class`, `decode_yoloe_detections`, `decode_dfl_heads`, `decode_proto_masks` | `src/perception/detection/bpu_detector.py`, `src/perception/detection/yolo_trt.py` |
| `tracking` | `geometric_similarity`, `match_detections_3d` | `src/perception/tracking/instance_tracker.py` |
| `scene_graph` | `dbscan_regions_3d`, `compute_spatial_relations_3d` | `src/perception/tracking/scene_graph_builder.py` |
| `belief` | `propagate_beliefs_step` | `src/memory/knowledge/belief/propagation.py` |
| `frontiers` | `extract_frontier_clusters`, `tsp_sort_order`, `score_frontiers_numeric` | `src/decision/frontiers/scorer.py` |
| `goals` | `select_next_target_index` | `src/decision/goals/resolver.py` |
| `lib` | `vision_core_version` | Diagnostics / loader |

## Build & Install

### Windows (MSVC)

```powershell
$env:PYO3_PYTHON = (Resolve-Path .venv\Scripts\python.exe)
cargo build --manifest-path src/kernels/perception/vision_core/Cargo.toml --release
Copy-Item src\kernels\perception\vision_core\target\release\lingtu_vision_core.dll `
          src\kernels\perception\vision_core\target\release\lingtu_vision_core.pyd -Force
# Optional: also install into the active virtualenv site-packages
Copy-Item src\kernels\perception\vision_core\target\release\lingtu_vision_core.pyd `
          .venv\Lib\site-packages\lingtu_vision_core.pyd -Force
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
2. `src/kernels/perception/vision_core/target/{release,debug}/`
3. Installed `lingtu_vision_core` module on `sys.path`

Set `LINGTU_VISION_CORE_DISABLE=1` to bypass the native extension and run the pure-Python/NumPy reference implementations.
