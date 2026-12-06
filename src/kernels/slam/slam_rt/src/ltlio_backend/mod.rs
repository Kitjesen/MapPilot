#![forbid(unsafe_code)]

//! Complete pure-Rust `LtlioBackend` implementing `crate::types::SlamBackend`.
//!
//! Ported from `src/localization/slam/cpp/ltlio.cpp`, composing:
//! - `profile` YAML profile loading & `defaults:` merging
//! - `LtlioFrontend` (IMU + LiDAR ESKF + IkdMap + elevator FSM + localizability)
//! - `OnlineLoopBackend` (pose graph + preview grid + keyframe archive)
//! - `NativeRelocalizer` (`SpatialChunkStore` + `MapIcp` + `GlobalLocalizer`)
//! - `RelocalizationGate` (initial & periodic alignment acceptance checks)

use std::collections::VecDeque;
use std::fs;
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

use lingtu_map_opt_core::se3::quat_from_rot;
use lingtu_slam_core::esekf::LtSlamEskfState;
use lingtu_slam_core::math::{cross3, mat3_vec, quat_wxyz_to_rot, sub3, transpose3};

use crate::ltlio_frontend::LtlioFrontend;
use crate::map_chunks::ChunkPoint;
use crate::map_icp::MapIcp;
use crate::native_relocalizer::{NativeRelocalizer, RelocalizationProgress, RelocalizeOutcome};
use crate::online_loop::OnlineLoopBackend;
use crate::relocalization_gate::RelocalizationGateConfig;
use crate::types::{
    BodyTwist, LidarFrame, Pose3d, SlamBackend, SlamConfig, SlamMode, SlamOutputs, SlamState,
    Status,
};

mod engine;
mod profile_config;
#[cfg(test)]
mod tests;
mod trait_impl;

const DEFAULT_MAP_BOUNDS_MARGIN_M: f64 = 2.0;
const DEFAULT_MAX_LIDAR_BUFFER: usize = 64;

#[derive(Clone, Debug)]
struct BackendRuntimeParams {
    r_bi: [[f64; 3]; 3],
    t_bi: [f64; 3],
    map_bounds_margin_m: f64,
    max_lidar_buffer: usize,
}

impl Default for BackendRuntimeParams {
    fn default() -> Self {
        Self {
            r_bi: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t_bi: [0.0; 3],
            map_bounds_margin_m: DEFAULT_MAP_BOUNDS_MARGIN_M,
            max_lidar_buffer: DEFAULT_MAX_LIDAR_BUFFER,
        }
    }
}

fn identity_mat3() -> [[f64; 3]; 3] {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
}

fn pose_from_rt(r: &[[f64; 3]; 3], t: [f64; 3]) -> Pose3d {
    let q = quat_from_rot(r);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn rot_from_pose(pose: &Pose3d) -> [[f64; 3]; 3] {
    quat_wxyz_to_rot([pose.qw, pose.qx, pose.qy, pose.qz]).unwrap_or_else(identity_mat3)
}

struct AsyncRelocalizeJob {
    done: Arc<AtomicBool>,
    outcome: Arc<Mutex<Option<RelocalizeOutcome>>>,
    global_cancel: Option<Arc<AtomicBool>>,
    handle: Option<JoinHandle<()>>,
    alignment_update: bool,
    started_at: Instant,
}

struct AsyncSaveJob {
    done: Arc<AtomicBool>,
    result: Arc<Mutex<Option<(Status, usize)>>>,
    handle: Option<JoinHandle<()>>,
}

struct AsyncLoadMapJob {
    done: Arc<AtomicBool>,
    result: Arc<Mutex<Option<Result<NativeRelocalizer, String>>>>,
    handle: Option<JoinHandle<()>>,
    started_at: Instant,
}

pub struct LtlioBackend {
    slam_config: SlamConfig,
    frontend: LtlioFrontend,
    online_loop: OnlineLoopBackend,
    relocalizer: Arc<Mutex<NativeRelocalizer>>,
    map_icp: Arc<MapIcp>,
    global_cancel: Option<Arc<AtomicBool>>,
    reloc_progress: Arc<RelocalizationProgress>,
    reloc_attempt: u32,
    localizing_since: Option<Instant>,
    reloc_gate_cfg: RelocalizationGateConfig,
    track_gate_cfg: RelocalizationGateConfig,
    chunk_size_m: f32,
    min_points_for_chunking: usize,
    configured: bool,
    mode: SlamMode,
    odometry_only: bool,
    mapping_paused: bool,
    pending_relocalized_link: bool,
    last_imu_stamp_s: f64,
    last_lidar_stamp_s: f64,
    imu_samples_since_lidar: i32,
    latest_registered_body: Vec<ChunkPoint>,
    last_map_geometry_revision: u64,
    r_bi: [[f64; 3]; 3],
    t_bi: [f64; 3],
    imu_from_body: Pose3d,
    r_bl: [[f64; 3]; 3],
    t_bl: [f64; 3],
    frontend_anchor: Pose3d,
    frontend_anchored: bool,
    map_bounds_margin_m: f64,
    max_lidar_buffer: usize,
    pending_lidar: VecDeque<LidarFrame>,
    outputs: SlamOutputs,
    async_relocalize: Option<AsyncRelocalizeJob>,
    async_save: Option<AsyncSaveJob>,
    async_load_map: Option<AsyncLoadMapJob>,
}

impl Default for LtlioBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for LtlioBackend {
    fn drop(&mut self) {
        self.cancel_relocalize_async();
        if let Some(mut job) = self.async_save.take() {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
        if let Some(mut job) = self.async_load_map.take() {
            if let Some(h) = job.handle.take() {
                let _ = h.join();
            }
        }
    }
}

fn state_to_pose(s: &LtSlamEskfState) -> Pose3d {
    Pose3d {
        x: s.p[0],
        y: s.p[1],
        z: s.p[2] + s.z,
        qx: s.q_wxyz[1],
        qy: s.q_wxyz[2],
        qz: s.q_wxyz[3],
        qw: s.q_wxyz[0],
    }
}

fn state_to_body_twist(
    s: &LtSlamEskfState,
    raw_gyro: [f64; 3],
    r_bi: &[[f64; 3]; 3],
    t_bi: [f64; 3],
    frontend_anchor: &Pose3d,
    odom_body: &Pose3d,
) -> BodyTwist {
    let omega_imu = [raw_gyro[0] - s.bw[0], raw_gyro[1] - s.bw[1], raw_gyro[2] - s.bw[2]];
    let angular = mat3_vec(r_bi, omega_imu);
    let r_anchor = rot_from_pose(frontend_anchor);
    let v_world = mat3_vec(&r_anchor, [s.v[0], s.v[1], s.v[2] + s.vz]);
    let r_body = rot_from_pose(odom_body);
    let v_body = sub3(mat3_vec(&transpose3(&r_body), v_world), cross3(angular, t_bi));
    BodyTwist {
        vx: v_body[0],
        vy: v_body[1],
        vz: v_body[2],
        wx: angular[0],
        wy: angular[1],
        wz: angular[2],
    }
}

fn commit_staged_directory(stage_dir: &Path, target_dir: &Path) -> Result<(), String> {
    fs::create_dir_all(target_dir)
        .map_err(|e| format!("failed to create target map dir {}: {e}", target_dir.display()))?;
    for entry in fs::read_dir(stage_dir)
        .map_err(|e| format!("failed to read staging dir: {e}"))?
        .flatten()
    {
        let src = entry.path();
        let dst = target_dir.join(entry.file_name());
        if dst.is_dir() {
            let _ = fs::remove_dir_all(&dst);
        } else if dst.exists() {
            let _ = fs::remove_file(&dst);
        }
        fs::rename(&src, &dst)
            .map_err(|e| format!("failed to commit {} -> {}: {e}", src.display(), dst.display()))?;
    }
    let _ = fs::remove_dir_all(stage_dir);
    Ok(())
}

// Schmitt-trigger hysteresis: 1-2 transient rejections while already tracking bridge on IMU;
// >=3 sustained rejections degrade and >=5 mark tracking lost.
fn rejected_scan_state(prev_state: SlamState, consecutive_rejections: u64) -> SlamState {
    if consecutive_rejections >= 5 {
        SlamState::Lost
    } else if consecutive_rejections >= 3 || prev_state != SlamState::Tracking {
        SlamState::Degraded
    } else {
        SlamState::Tracking
    }
}
