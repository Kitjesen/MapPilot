# `src/kernels` File Map

Complete index of the 24 Rust workspace crates under `src/kernels/` (kept in
sync with root [`Cargo.toml`](../../Cargo.toml)).

## Start Here

| Path | Role |
| --- | --- |
| [`README.md`](README.md) | Overview, domain layout, and build/test commands |
| [`CONTRACT.md`](CONTRACT.md) | ABI, lifecycle, and golden-fixture rules |
| [`catalog.py`](catalog.py) | Python-facing migration catalog (`KERNEL_TARGETS`) |

## Workspace Crates

| Path | Crate / Role |
| --- | --- |
| `calibration/camera_lidar_optimizer/` | Camera-LiDAR CT-ICP / CT-GICP calibration optimizer (`c_abi` / `process_abi`) |
| `drivers/gnss/` | Native GNSS DDS publisher (`lingtu_gnss_dds`) |
| `drivers/livox_lidar/` | Livox LiDAR SDK2 stream service (`livox_sdk2_stream`) |
| `drivers/motion_core/` | Native robot motion driver core & `lingtu_driver` (`lingtu_motion_core_rs`) |
| `explore/explore_core/` | Autonomous exploration frontier planner & `lingtu_explore_dds` |
| `gateway/gateway_rt/` | Native Rust HTTP/WS gateway (`lingtu_gateway`) and field CLI (`lingtu`) |
| `gateway/pointcloud_codec/` | Gateway PCLD v1/v2 wire codec + `LtCloudSceneCache` voxel accumulation/eviction C ABI (`cdylib`) |
| `maps/map_core/` | Native 3D map/octomap core (`lingtu_map_core_rs`) |
| `maps/maps_rt/` | Native map service runtime (`mapd`, `prune`) |
| `media/camera_rt/` | Native camera DDS runtime (`lingtu_camera_dds`) |
| `media/whep_server/` | Native WHEP/WebRTC video encoder & server (`lingtu_whep`, `lingtu_video_enc`, `lingtu_camera_webrtc`) |
| `nav/inspection_core/` | Native inspection logic (`lingtu_inspection_core_rs`) |
| `nav/mls_core/` | Multi-level surface (MLS) global route graph & planner (`lingtu_mls_core`) |
| `nav/nav_client/` | Navigation client C FFI library (`lingtu_nav_client`) |
| `nav/nav_core/` | Local map, traversability, SCAN planner & path follower (`lingtu_nav_core`) |
| `nav/nav_rt/` | Navigation runtime daemon (`navd`, `lingtu_traversability_dds`, `lingtu_nav_control`, `lingtu_operator_keyboard`) |
| `perception/follow_core/` | Pure-Rust (`#![forbid(unsafe_code)]`) VisualServo & Person-Following engine, ByteTrack2D, JPEG encoder, candidate review & depth projection (`lingtu_follow_core`) |
| `perception/follow_rt/` | Native Rust person-following daemon & runtime (`lingtu_follow_rt`, `lingtu_followd`, TensorRT FFI, HTTP vision/VLM, RGB-D intake) |
| `perception/vision_core/` | Safe (`#![forbid(unsafe_code)]`) Rust PyO3 zero-copy `PyBuffer` perception, tracking, BPU/TRT postprocess, scene-graph, goal & frontier kernel (`lingtu_vision_core`) |
| `recording/recording_core/` | Native DDS/camera recording engine |
| `recording/recording_cli/` | Native recording CLI & daemon (`lingtu_recorder`) |
| `sim/sim_adapters/` | Native simulation adapters |
| `slam/lidar_frontend/` | LiDAR SLAM odometry/frontend core |
| `slam/map_opt_core/` | Pose-graph optimization & loop verification (`lt_pgo`, `lt_loop_verify`) |
| `slam/slam_rt/` | SLAM runtime daemon & control CLI (`slamd`, `slamctl`) |
| `transport/zenoh_bus/` | Native Zenoh/DDS transport & probe (`lingtu_dds_probe`) |

## Do Not Commit

These are generated and should stay out of source review:

- `target/`
- `__pycache__/`
- compiled native outputs such as `*.pyd`, `*.so`, `*.dll`
