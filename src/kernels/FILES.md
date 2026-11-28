# `src/kernels` File Map

Use this folder only for portable compute kernels and ABI contracts.

## Start Here

| Path | Role |
| --- | --- |
| `README.md` | Human overview: what kernels are and are not |
| `CONTRACT.md` | ABI rules for C/process boundaries |
| `catalog.py` | Ordered migration catalog for kernel targets |

## Materialized Rust Kernels

| Path | Role |
| --- | --- |
| `calibration/camera_lidar_optimizer/` | Camera-LiDAR calibration optimizer kernel |
| `gateway/pointcloud_codec/` | Gateway PCLD v1/v2 wire codec + `LtCloudSceneCache` voxel accumulation/eviction C ABI (`cdylib`) |
| `perception/vision_core/` | Safe (`#![forbid(unsafe_code)]`) Rust PyO3 (`abi3-py310`) perception, tracking, BPU/TRT postprocess, belief, scene-graph, goal & frontier kernel (`lingtu_vision_core`) |

The production navigation kernel lives with its owning domain at `src/nav/cpp/`.

## Do Not Commit

These are generated and should stay out of source review:

- `target/`
- `__pycache__/`
- compiled native outputs such as `*.pyd`, `*.so`, `*.dll`
