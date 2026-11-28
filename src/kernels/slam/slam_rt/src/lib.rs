#![forbid(unsafe_code)]

//! Pure-Rust SLAM runtime core modules and `slamctl` control client (`lingtu_slam_rt`).
//!
//! Zero-PCL, zero-`unsafe` port of the runtime contract modules from
//! `src/localization/slam/cpp/`, built on `lingtu_zenoh_bus`,
//! `lingtu_map_core_rs`, and `lingtu_slam_core`.

pub mod distance;
pub mod frames;
pub mod imu_frame_contract;
pub mod imu_process;
pub mod json_escape;
pub mod ltlio_backend;
pub mod ltlio_frontend;
pub mod ltlio_geometry_json;
pub mod manual_relocalization;
pub mod map_chunks;
pub mod map_icp;
pub mod map_tracking_health;
pub mod mode_switch;
pub mod native_relocalizer;
pub mod online_loop;
pub mod profile;
pub mod relocalization_gate;
pub mod semantic_map_client;
pub mod slam_session;
pub mod slamctl_cli;
pub mod slamd_runtime;
pub mod types;
