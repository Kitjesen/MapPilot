# `src/kernels` File Map

Complete index of the 34 Rust workspace crates under `src/kernels/` (kept in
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
| `decision/cloud_ai/` | Native cloud AI client (`lingtu_cloud_ai`) |
| `drivers/gnss/` | Native GNSS DDS publisher (`lingtu_gnss_dds`) |
| `drivers/livox_lidar/` | Livox LiDAR SDK2 stream service (`livox_sdk2_stream`) |
| `drivers/motion_core/` | Native robot motion driver core & `lingtu_driver` (`lingtu_motion_core_rs`) |
| `explore/explore_core/` | Pure-Rust autonomous exploration frontier & coverage core (`lingtu_explore_core_rs`) |
| `gateway/gateway_rt/` | Native Rust HTTP/WS gateway (`lingtu_gateway`) and field CLI (`lingtu`) |
| `gateway/pointcloud_codec/` | Gateway PCLD v1/v2 wire codec + `LtCloudSceneCache` voxel accumulation/eviction C ABI (`cdylib`) |
| `maps/map_io/` | Map/PCD/artifact serialization & I/O kernels |
| `maps/map_dufo/` | DUFOMap dynamic-object clearing kernel (`dufo.rs`) |
| `maps/map_occ/` | Occupancy & rolling-occupancy grid kernels |
| `maps/map_core/` | Native 3D map/octomap core (`lingtu_map_core_rs`) & standalone `prune` CLI |
| `maps/maps_rt/` | Native map service runtime (`mapd`, `lingtu-mapctl`) |
| `media/camera_rt/` | Native camera DDS runtime, video encoder & WebRTC (`lingtu_camera_dds`, `lingtu_video_enc`, `lingtu_camera_webrtc`) |
| `media/whep_server/` | Native WHEP signaling & HTTP server (`lingtu_whep`) |
| `nav/inspection_core/` | Native inspection logic (`lingtu_inspection_core_rs`) |
| `nav/mls_core/` | Multi-level surface (MLS) global route graph & planner (`lingtu_mls_core`) |
| `nav/nav_client/` | Navigation client C FFI library (`lingtu_nav_client`) |
| `nav/nav_geom/` | 3D collision body, voxel, and SCAN grid geometry kernels |
| `nav/nav_local/` | Rolling local map & traversability/obstacle fusion kernels |
| `nav/nav_ctrl/` | ESDF-MPPI local controller, navigation FSM, tracking & recovery |
| `nav/nav_core/` | Shared navigation core façade (`lingtu_nav_core`) |
| `nav/nav_rt/` | Navigation runtime daemons (`navd`, `lingtu_explore_dds`, `lingtu_traversability_dds`, `lingtu_nav_control`, `lingtu_operator_keyboard`, `lingtu_motion_mock_dds`) |
| `perception/follow_core/` | Person-following tracking core |
| `perception/follow_rt/` | Native follow runtime service |
| `perception/surface_rt/` | Native perception surface runtime service |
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
