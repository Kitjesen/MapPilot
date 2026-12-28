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

| Path | Crate | Role / Binaries |
| --- | --- | --- |
| `calibration/camera_lidar_optimizer/` | `lingtu_camera_lidar_optimizer` | Camera-LiDAR CT-ICP / CT-GICP calibration optimizer (`c_abi` / `process_abi`, `cdylib`/`staticlib`) |
| `decision/cloud_ai/` | `lingtu_cloud_ai` | Native DOSO Cloud AI Gateway client & ReAct navigation agent |
| `drivers/gnss/` | `lingtu_gnss_dds` | Native GNSS NMEA-0183 serial to Zenoh publisher (`lingtu_gnss_dds`) |
| `drivers/livox_lidar/` | `lingtu_livox_lidar` | Livox MID-360 / MID-360S SDK2 Zenoh/LTU1 streamer (`livox_sdk2_stream`) |
| `drivers/motion_core/` | `lingtu_motion_core_rs` | Native motion safety kernel, Brainstem gRPC & Go2 adapters (`lingtu_driver`) |
| `explore/explore_core/` | `lingtu_explore_core_rs` | Zero-dep autonomous exploration frontier, keypose graph & TARE policy core |
| `gateway/gateway_rt/` | `lingtu_gateway` | Native Rust HTTP/WS/SSE gateway & field CLI (`lingtu_gateway`, `lingtu`) |
| `gateway/pointcloud_codec/` | `lingtu_pointcloud_codec` | PCLD v1/v2 wire codec & `LtCloudSceneCache` voxel accumulation C ABI (`cdylib`) |
| `maps/map_io/` | `lingtu_map_io` | Zero-dep map I/O, PCD, spatial chunks, no-go, edit & grid primitives |
| `maps/map_dufo/` | `lingtu_map_dufo` | DUFOMap dynamic-object clearing, stairs, surface index & under-floor cleanup |
| `maps/map_occ/` | `lingtu_map_occ` | 3D rolling occupancy, voxel grid & exploration projection |
| `maps/map_core/` | `lingtu_map_core_rs` | Map core facade over `map_io`/`map_dufo`/`map_occ` & standalone `prune` CLI |
| `maps/maps_rt/` | `lingtu_maps_rt` | Native Zenoh map service daemon & activation CLI (`mapd`, `lingtu-mapctl`) |
| `media/camera_rt/` | `lingtu_camera_rt` | Camera SHM/Zenoh publisher, H.264 encoder & WebRTC supervisor (`lingtu_camera_dds`, `lingtu_video_enc`, `lingtu_camera_webrtc`) |
| `media/whep_server/` | `lingtu_whep` | Pure-Rust `str0m` + Zenoh WHEP live streaming server (`lingtu_whep`) |
| `nav/inspection_core/` | `lingtu_inspection_core_rs` | Zero-dep inspection mission state machine, outbox & store (`rlib`/`cdylib`) |
| `nav/mls_core/` | `lingtu_mls_core` | Multi-level surface (MLS) global route graph & planner (`octoplanner3d_headless`) |
| `nav/nav_client/` | `lingtu_nav_client` | Pure-Rust Zenoh navigation client & C ABI library (`rlib`/`cdylib`) |
| `nav/nav_geom/` | `lingtu_nav_geom` | 3D collision body, voxel, terrain & SCAN grid geometry primitives |
| `nav/nav_local/` | `lingtu_nav_local` | Rolling 3D local obstacle map, motion layer, dynamic clear & ESDF |
| `nav/nav_ctrl/` | `lingtu_nav_ctrl` | ESDF-MPPI 3D controller, safety gates, navigation FSM & recovery |
| `nav/nav_core/` | `lingtu_nav_core` | Compatibility facade re-exporting `nav_geom`, `nav_local` & `nav_ctrl` |
| `nav/nav_rt/` | `lingtu_nav_rt` | Navigation runtime daemons & CLIs (`navd`, `lingtu_explore_dds`, `lingtu_traversability_dds`, `lingtu_nav_control`, `lingtu_operator_keyboard`, `lingtu_motion_mock_dds`) |
| `perception/follow_core/` | `lingtu_follow_core` | Deterministic TriLock person-following core, JPEG codec & 2D/3D tracking |
| `perception/follow_rt/` | `lingtu_follow_rt` | Native person-following runtime & TensorRT/HTTP vision backends |
| `perception/surface_rt/` | `lingtu_surface_rt` | Surface semantics perception daemon (`surfaced`) |
| `perception/vision_core/` | `lingtu_vision_core` | Safe (`#![forbid(unsafe_code)]`) PyO3 zero-copy `PyBuffer` perception, tracking, BPU/TRT postprocess, scene-graph, goal & frontier kernel (`cdylib`) |
| `recording/recording_core/` | `lingtu_recording_core_rs` | Zero-dep native MCAP v0, catalog, timeline & camera index core |
| `recording/recording_cli/` | `lingtu_recording_cli` | Native recording daemon & CLIs (`lingtu_recorder`, `lingtu_dds_recorder`, `lingtu_dds_player`, `ltplay`, `lingtu_dds_observer`, `lingtu_camera_recorder`, `lingtu_camera_player`) |
| `sim/sim_adapters/` | `lingtu_sim_adapters` | Native Zenoh/MuJoCo simulation adapters & probes (`lingtu_mujoco_driver_bridge`, `lingtu_mujoco_sensor_publisher`, `lingtu_truth_odom_publisher`, `lingtu_imu_publisher`, `lingtu_gnss_publisher`, `lingtu_mujoco_cmd_vel_tap`, `sensor_topic_rate_probe`) |
| `slam/lidar_frontend/` | `lingtu_slam_core` | Zero-dep LiDAR SLAM front-end, ICP, ESEKF, VoxelMap & 3D-BBS kernel |
| `slam/map_opt_core/` | `lingtu_map_opt_core` | Zero-dep pose-graph optimization, loop-closure ICP & map assembly kernel (`rlib`) |
| `slam/slam_rt/` | `lingtu_slam_rt` | Pure-Rust Zenoh SLAM runtime daemon & control CLI (`slamd`, `slamctl`) |
| `transport/zenoh_bus/` | `lingtu_zenoh_bus` | Zenoh 1.x + SHM + OMG XCDR1 transport bus (`rlib`/`cdylib`) & probe (`lingtu_dds_probe`) |

## Do Not Commit

These are generated and should stay out of source review:

- `target/`
- `__pycache__/`
- compiled native outputs such as `*.pyd`, `*.so`, `*.dll`
