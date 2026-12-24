#![forbid(unsafe_code)]

//! Online loop-closure backend, adaptive preview grid, and keyframe patch archive.
//!
//! Wraps `lingtu_map_opt_core::{OnlineBackend, OnlinePreviewGrid, cloud_io, loop_icp, se3}`
//! directly in pure safe Rust (`#![forbid(unsafe_code)]`), replacing the C++ online
//! mapping worker/archive wrappers in `src/localization/online_mapping/`.

use std::fmt;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};

use lingtu_map_core_rs::dufo::{
    compute_poses_digest, DufoGridSnapshot, DufoMap, DufoPatchSpan, LtMapDufoConfig,
    LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform, DUFO_CACHE_FILENAME,
};

use lingtu_map_opt_core::cloud_io::{
    make_pcd_header, read_point_cloud, read_poses, write_pcd_binary, write_poses,
    write_transformed_clouds_pcd, Keyframe,
};
use lingtu_map_opt_core::loop_icp::voxel_downsample;
use lingtu_map_opt_core::online_backend::{
    online_reason_to_cstr_bytes, LtMapOptOnlineConfig, LtMapOptOnlineLoopResult, OnlineBackend,
    OnlinePreviewGrid,
};
use lingtu_map_opt_core::se3::{
    compose_pose, inverse_pose, pose_translation_distance, pose_yaw_difference, LtMapOptPoint,
    LtMapOptPose,
};
use serde_json::json;

use crate::types::{Cloud, PointXyzit, Pose3d};

pub fn pose_to_opt(p: &Pose3d) -> LtMapOptPose {
    LtMapOptPose {
        x: p.x,
        y: p.y,
        z: p.z,
        qw: p.qw,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
    }
}

pub fn opt_to_pose(p: LtMapOptPose) -> Pose3d {
    Pose3d {
        x: p.x,
        y: p.y,
        z: p.z,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
        qw: p.qw,
    }
}

fn reason_str(code: u32) -> &'static str {
    let bytes = online_reason_to_cstr_bytes(code);
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    std::str::from_utf8(&bytes[..len]).unwrap_or("unknown")
}

#[derive(Clone, Debug)]
pub struct OnlineMappingConfig {
    pub enabled: bool,
    pub keyframe_distance_m: f64,
    pub keyframe_angle_rad: f64,
    pub keyframe_min_interval_s: f64,
    pub keyframe_max_time_s: f64,
    pub preview_voxel_m: f64,
    pub preview_max_points: usize,
    pub patch_voxel_m: f64,
    pub patch_max_points: usize,
    pub max_patch_snapshots: usize,
    pub online_config: LtMapOptOnlineConfig,
    pub dufo_sensor_origin: [f32; 3],
    pub enable_online_dufo: bool,
}

impl Default for OnlineMappingConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            keyframe_distance_m: 0.20,
            keyframe_angle_rad: 0.087_266_462_6,
            keyframe_min_interval_s: 0.0,
            keyframe_max_time_s: 0.0,
            preview_voxel_m: 0.25,
            preview_max_points: 250_000,
            patch_voxel_m: 0.10,
            patch_max_points: 25_000,
            max_patch_snapshots: 3_000,
            online_config: LtMapOptOnlineConfig::default(),
            dufo_sensor_origin: [0.0; 3],
            enable_online_dufo: true,
        }
    }
}

#[inline]
fn opt_pose_to_dufo(p: LtMapOptPose) -> LtMapDufoPose {
    LtMapDufoPose {
        tx: p.x,
        ty: p.y,
        tz: p.z,
        qw: p.qw,
        qx: p.qx,
        qy: p.qy,
        qz: p.qz,
    }
}

#[inline]
fn opt_cloud_to_dufo(cloud: &[LtMapOptPoint]) -> Vec<LtMapDufoPointXyzi> {
    cloud
        .iter()
        .map(|p| LtMapDufoPointXyzi {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: p.intensity,
        })
        .collect()
}

#[derive(Clone)]
struct DufoCacheData {
    grid: DufoGridSnapshot,
    sensor_origin: [f32; 3],
    integrated_count: usize,
}

impl fmt::Debug for DufoCacheData {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DufoCacheData")
            .field("blocks", &self.grid.block_count())
            .field("sensor_origin", &self.sensor_origin)
            .field("integrated_count", &self.integrated_count)
            .finish()
    }
}

enum DufoCmd {
    Append {
        body_cloud: Arc<[LtMapOptPoint]>,
        pose: LtMapOptPose,
        sensor_origin: [f32; 3],
    },
    Rebuild {
        keyframes: Vec<Arc<[LtMapOptPoint]>>,
        poses: Vec<LtMapOptPose>,
        sensor_origin: [f32; 3],
    },
    Reset,
    Snapshot(mpsc::Sender<Option<DufoCacheData>>),
    Shutdown,
}

const DUFO_WORKER_QUEUE_CAP: usize = 8;

struct OnlineDufoWorker {
    tx: mpsc::SyncSender<DufoCmd>,
    handle: Option<JoinHandle<()>>,
}

impl OnlineDufoWorker {
    fn spawn() -> Self {
        let (tx, rx) = mpsc::sync_channel::<DufoCmd>(DUFO_WORKER_QUEUE_CAP);
        let handle = thread::Builder::new()
            .name("lt-online-dufo".to_owned())
            .spawn(move || {
                let mut inc_map = DufoMap::new(LtMapDufoConfig {
                    num_threads: 1,
                    ..LtMapDufoConfig::default()
                })
                .expect("default incremental DufoMap");
                let mut sensor_origin = [0.0_f32; 3];
                let mut integrated_count = 0usize;
                let mut valid = true;

                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        DufoCmd::Append {
                            body_cloud,
                            pose,
                            sensor_origin: req_origin,
                        } => {
                            if !valid {
                                continue;
                            }
                            if (sensor_origin[0] - req_origin[0]).abs() > 1e-6
                                || (sensor_origin[1] - req_origin[1]).abs() > 1e-6
                                || (sensor_origin[2] - req_origin[2]).abs() > 1e-6
                            {
                                sensor_origin = req_origin;
                                if integrated_count > 0 {
                                    valid = false;
                                    continue;
                                }
                            }
                            let pts = opt_cloud_to_dufo(&body_cloud);
                            let dufo_pose = opt_pose_to_dufo(pose);
                            if inc_map.observe(&pts, &dufo_pose, sensor_origin).is_ok() {
                                integrated_count += 1;
                            } else {
                                valid = false;
                            }
                        }
                        DufoCmd::Rebuild {
                            keyframes,
                            poses,
                            sensor_origin: req_origin,
                        } => {
                            sensor_origin = req_origin;
                            integrated_count = 0;
                            valid = false;
                            if keyframes.len() != poses.len() {
                                inc_map.reset();
                                continue;
                            }
                            // Drop the previous grid before batch rebuild to avoid 2x DUFO RAM.
                            inc_map = DufoMap::new(LtMapDufoConfig::default())
                                .expect("default batch DufoMap");
                            let converted: Vec<(Vec<LtMapDufoPointXyzi>, LtMapDufoPose)> =
                                keyframes
                                    .iter()
                                    .zip(poses.iter())
                                    .map(|(cloud, &p)| (opt_cloud_to_dufo(cloud), opt_pose_to_dufo(p)))
                                    .collect();
                            let refs: Vec<(&[LtMapDufoPointXyzi], LtMapDufoPose)> = converted
                                .iter()
                                .map(|(pts, p)| (pts.as_slice(), *p))
                                .collect();
                            if inc_map.integrate_batch(&refs, sensor_origin).is_ok() {
                                inc_map.set_num_threads(1);
                                integrated_count = keyframes.len();
                                valid = true;
                            } else {
                                inc_map.reset();
                                inc_map.set_num_threads(1);
                            }
                        }
                        DufoCmd::Reset => {
                            inc_map.reset();
                            integrated_count = 0;
                            valid = true;
                        }
                        DufoCmd::Snapshot(reply) => {
                            let data = (valid && integrated_count > 0).then(|| DufoCacheData {
                                grid: inc_map.snapshot_grid(),
                                sensor_origin,
                                integrated_count,
                            });
                            let _ = reply.send(data);
                        }
                        DufoCmd::Shutdown => break,
                    }
                }
            })
            .expect("spawn online dufo worker");
        Self {
            tx,
            handle: Some(handle),
        }
    }

    fn try_append(
        &self,
        body_cloud: Arc<[LtMapOptPoint]>,
        pose: LtMapOptPose,
        sensor_origin: [f32; 3],
    ) -> bool {
        self.tx
            .try_send(DufoCmd::Append {
                body_cloud,
                pose,
                sensor_origin,
            })
            .is_ok()
    }

    fn send(&self, cmd: DufoCmd) {
        let _ = self.tx.send(cmd);
    }

    fn snapshot(&self) -> Option<DufoCacheData> {
        let (tx, rx) = mpsc::channel();
        self.tx.send(DufoCmd::Snapshot(tx)).ok()?;
        rx.recv().ok().flatten()
    }
}

impl Drop for OnlineDufoWorker {
    fn drop(&mut self) {
        let _ = self.tx.send(DufoCmd::Shutdown);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

#[derive(Clone, Debug)]
struct KeyframeRecord {
    stamp_s: f64,
    patch_name: String,
    raw_odom: LtMapOptPose,
    body_cloud: Arc<[LtMapOptPoint]>,
}

/// Owned snapshot of keyframe archive state so background save workers can
/// write all map artifacts off the sensor thread without holding locks.
#[derive(Clone, Debug)]
pub struct SaveArchiveSnapshot {
    keyframes: Vec<KeyframeRecord>,
    opt_poses: Vec<LtMapOptPose>,
    loop_results: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)>,
    accepted_loops: usize,
    optimizations: usize,
    graph_error: f64,
    filtered_point_bytes: usize,
    dropped_frames: usize,
    patch_complete: bool,
    dufo_cache: Option<DufoCacheData>,
}

impl SaveArchiveSnapshot {
    pub fn write_to_dir(
        &self,
        map_dir: &Path,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
    ) -> Result<usize, String> {
        write_archive_parts(
            map_dir,
            &self.keyframes,
            &self.opt_poses,
            &self.loop_results,
            self.accepted_loops,
            self.optimizations,
            self.graph_error,
            self.filtered_point_bytes,
            self.dropped_frames,
            self.patch_complete,
            self.dufo_cache.as_ref(),
            fallback_cloud,
            lidar_origin_in_patch,
        )
    }
}

#[derive(Clone, Debug, Default)]
pub struct OnlineLoopSummary {
    pub revision: u64,
    pub keyframes: usize,
    pub registered_keyframes: usize,
    pub retained_patches: usize,
    pub max_patch_snapshots: usize,
    pub patch_point_bytes: usize,
    pub filtered_point_bytes: usize,
    pub rejected_keyframes: usize,
    pub dropped_frames: usize,
    pub loops: usize,
    pub optimizations: usize,
    pub optimization_failures: usize,
    pub busy: bool,
    pub state: String,
    pub latest_map_odom: Option<Pose3d>,
}

struct OnlineLoopCore {
    cfg: OnlineMappingConfig,
    backend: OnlineBackend,
    preview: OnlinePreviewGrid,
    keyframes: Vec<KeyframeRecord>,
    loop_results: Vec<(LtMapOptOnlineLoopResult, Vec<usize>)>,
    revision: u64,
    rejected_keyframes: usize,
    dropped_frames: usize,
    optimizations: usize,
    optimization_failures: usize,
    next_patch_idx: usize,
    patch_stride: usize,
    retained_patches: usize,
    stamp_offset_s: f64,
    needs_stamp_rebase: bool,
    dufo_complete: bool,
    dufo_worker: Option<OnlineDufoWorker>,
}

impl OnlineLoopCore {
    fn new(cfg: OnlineMappingConfig) -> Result<Self, String> {
        let backend = OnlineBackend::new(cfg.online_config).map_err(|e| e.to_owned())?;
        let preview = OnlinePreviewGrid::new(cfg.preview_voxel_m, cfg.preview_max_points)
            .map_err(|e| e.to_owned())?;
        Ok(Self {
            cfg,
            backend,
            preview,
            keyframes: Vec::new(),
            loop_results: Vec::new(),
            revision: 0,
            rejected_keyframes: 0,
            dropped_frames: 0,
            optimizations: 0,
            optimization_failures: 0,
            next_patch_idx: 0,
            patch_stride: 1,
            retained_patches: 0,
            stamp_offset_s: 0.0,
            needs_stamp_rebase: false,
            dufo_complete: true,
            dufo_worker: None,
        })
    }

    fn ensure_dufo_worker(&mut self) -> Option<&OnlineDufoWorker> {
        if !self.cfg.enable_online_dufo {
            return None;
        }
        Some(self.dufo_worker.get_or_insert_with(OnlineDufoWorker::spawn))
    }

    fn send_dufo_rebuild(&mut self) {
        if self.keyframes.is_empty() || !self.cfg.enable_online_dufo {
            return;
        }
        let mut kfs = Vec::with_capacity(self.retained_patches);
        let mut poses = Vec::with_capacity(self.retained_patches);
        for (kf, &pose) in self.keyframes.iter().zip(self.backend.poses().iter()) {
            if !kf.body_cloud.is_empty() {
                kfs.push(Arc::clone(&kf.body_cloud));
                poses.push(pose);
            }
        }
        if kfs.is_empty() {
            return;
        }
        let origin = self.cfg.dufo_sensor_origin;
        if let Some(worker) = self.ensure_dufo_worker() {
            worker.send(DufoCmd::Rebuild {
                keyframes: kfs,
                poses,
                sensor_origin: origin,
            });
            self.dufo_complete = true;
        }
    }

    // Dyadic stride eviction keeps anchor index 0 and <= max_patch_snapshots
    // full clouds spread evenly across the trajectory without shifting graph indices.
    fn store_patch_cloud(
        &mut self,
        index: usize,
        incoming: Arc<[LtMapOptPoint]>,
    ) -> Arc<[LtMapOptPoint]> {
        let limit = self.cfg.max_patch_snapshots;
        if limit == 0 {
            self.retained_patches += 1;
            return incoming;
        }
        if index % self.patch_stride != 0 {
            return Arc::from([]);
        }
        while self.retained_patches >= limit {
            self.patch_stride = self.patch_stride.saturating_mul(2).max(2);
            let empty: Arc<[LtMapOptPoint]> = Arc::from([]);
            for (i, kf) in self.keyframes.iter_mut().enumerate() {
                if !kf.body_cloud.is_empty() && i % self.patch_stride != 0 {
                    kf.body_cloud = Arc::clone(&empty);
                    self.retained_patches -= 1;
                }
            }
            self.dufo_complete = false;
            if index % self.patch_stride != 0 || self.retained_patches >= limit {
                return empty;
            }
        }
        self.retained_patches += 1;
        incoming
    }

    fn set_dufo_sensor_origin(&mut self, origin: [f32; 3]) {
        if !origin.iter().all(|v| v.is_finite()) {
            return;
        }
        let prev = self.cfg.dufo_sensor_origin;
        if (prev[0] - origin[0]).abs() <= 1e-6
            && (prev[1] - origin[1]).abs() <= 1e-6
            && (prev[2] - origin[2]).abs() <= 1e-6
        {
            return;
        }
        self.cfg.dufo_sensor_origin = origin;
        self.send_dufo_rebuild();
    }

    fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
        self.backend
            .configure(cfg.online_config)
            .map_err(|e| e.to_owned())?;
        self.preview
            .reset(cfg.preview_voxel_m, cfg.preview_max_points)
            .map_err(|e| e.to_owned())?;
        self.cfg = cfg;
        if !self.cfg.enable_online_dufo {
            self.dufo_worker = None;
        }
        self.clear_records();
        Ok(())
    }

    fn reset(&mut self) {
        self.backend.reset();
        let _ = self
            .preview
            .reset(self.cfg.preview_voxel_m, self.cfg.preview_max_points);
        self.clear_records();
    }

    fn clear_records(&mut self) {
        self.keyframes.clear();
        self.loop_results.clear();
        self.revision = 0;
        self.rejected_keyframes = 0;
        self.dropped_frames = 0;
        self.optimizations = 0;
        self.optimization_failures = 0;
        self.next_patch_idx = 0;
        self.patch_stride = 1;
        self.retained_patches = 0;
        self.stamp_offset_s = 0.0;
        self.needs_stamp_rebase = false;
        self.dufo_complete = true;
        if let Some(ref worker) = self.dufo_worker {
            worker.send(DufoCmd::Reset);
        }
    }

    fn effective_stamp_s(&self, raw_stamp_s: f64) -> f64 {
        if self.needs_stamp_rebase {
            if let Some(last) = self.keyframes.last() {
                if raw_stamp_s <= last.stamp_s {
                    return last.stamp_s + 0.1;
                }
            }
            return raw_stamp_s;
        }
        raw_stamp_s + self.stamp_offset_s
    }

    fn should_accept_keyframe(
        &self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        force: bool,
    ) -> bool {
        if !self.cfg.enabled {
            return false;
        }
        let Some(last) = self.keyframes.last() else {
            return true;
        };
        if !stamp_s.is_finite() {
            return false;
        }
        let eff_stamp = self.effective_stamp_s(stamp_s);
        if eff_stamp <= last.stamp_s {
            return false;
        }
        if force {
            return true;
        }
        let cur = pose_to_opt(odom_pose);
        let dist = pose_translation_distance(last.raw_odom, cur);
        let yaw = pose_yaw_difference(last.raw_odom, cur);
        let dt = eff_stamp - last.stamp_s;
        if self.cfg.keyframe_min_interval_s > 0.0 && dt < self.cfg.keyframe_min_interval_s {
            return false;
        }
        dist >= self.cfg.keyframe_distance_m
            || yaw >= self.cfg.keyframe_angle_rad
            || (self.cfg.keyframe_max_time_s > 0.0 && dt >= self.cfg.keyframe_max_time_s)
    }

    fn append_keyframe(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        body_points: &[PointXyzit],
        relocalized: bool,
    ) -> Result<LtMapOptOnlineLoopResult, String> {
        let raw_cloud: Vec<LtMapOptPoint> = body_points
            .iter()
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .map(|p| LtMapOptPoint {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
            })
            .collect();
        if raw_cloud.is_empty() {
            self.rejected_keyframes += 1;
            return Err("empty_keyframe_cloud".to_owned());
        }
        let body_cloud: Arc<[LtMapOptPoint]> = if self.cfg.patch_voxel_m > 0.0 {
            voxel_downsample(&raw_cloud, self.cfg.patch_voxel_m, self.cfg.patch_max_points).into()
        } else {
            raw_cloud.into()
        };
        let odom_opt = pose_to_opt(odom_pose);
        let initial_map_opt = initial_map_pose.map(pose_to_opt);
        if self.needs_stamp_rebase {
            if let Some(last) = self.keyframes.last() {
                self.stamp_offset_s = if stamp_s <= last.stamp_s {
                    (last.stamp_s - stamp_s) + 0.1
                } else {
                    0.0
                };
            } else {
                self.stamp_offset_s = 0.0;
            }
            self.needs_stamp_rebase = false;
        }
        let adj_stamp_s = stamp_s + self.stamp_offset_s;
        let loops_before = self.backend.loops();
        let loop_res = match self.backend.append_anchored(
            adj_stamp_s,
            odom_opt,
            initial_map_opt,
            &body_cloud,
            relocalized,
            None,
        ) {
            Ok(res) => res,
            Err(err) => {
                self.rejected_keyframes += 1;
                self.optimization_failures += 1;
                return Err(err.to_owned());
            }
        };

        let index = self.keyframes.len();
        let patch_num = self.next_patch_idx.max(index);
        self.next_patch_idx = patch_num + 1;
        let patch_name = format!("patch_{patch_num:06}.pcd");
        let stored_cloud = self.store_patch_cloud(index, Arc::clone(&body_cloud));
        self.keyframes.push(KeyframeRecord {
            stamp_s: adj_stamp_s,
            patch_name,
            raw_odom: odom_opt,
            body_cloud: stored_cloud,
        });

        let target_frames = self
            .backend
            .record_target_frames(index)
            .map(|s| s.to_vec())
            .unwrap_or_default();
        self.loop_results.push((loop_res, target_frames));

        let loop_accepted = self.backend.loops() > loops_before || loop_res.accepted != 0;
        if loop_accepted {
            self.optimizations += 1;
            self.rebuild_preview();
            self.send_dufo_rebuild();
        } else if let Some(&pose) = self.backend.poses().last() {
            self.preview.add_transformed_points(&body_cloud, pose);
            if !self.keyframes[index].body_cloud.is_empty() {
                let cloud = Arc::clone(&self.keyframes[index].body_cloud);
                let origin = self.cfg.dufo_sensor_origin;
                if let Some(worker) = self.ensure_dufo_worker() {
                    if !worker.try_append(cloud, pose, origin) {
                        self.dufo_complete = false;
                    }
                }
            }
        }
        self.revision += 1;
        Ok(loop_res)
    }

    fn rebuild_preview(&mut self) {
        let _ = self
            .preview
            .reset(self.cfg.preview_voxel_m, self.cfg.preview_max_points);
        let poses = self.backend.poses();
        for (kf, &pose) in self.keyframes.iter().zip(poses.iter()) {
            if !kf.body_cloud.is_empty() {
                self.preview.add_transformed_points(&kf.body_cloud, pose);
            }
        }
    }

    fn latest_map_odom(&self) -> Option<Pose3d> {
        let last_kf = self.keyframes.last()?;
        let &opt_pose = self.backend.poses().last()?;
        Some(opt_to_pose(compose_pose(opt_pose, inverse_pose(last_kf.raw_odom))))
    }

    fn optimized_poses(&self) -> Vec<Pose3d> {
        self.backend.poses().iter().copied().map(opt_to_pose).collect()
    }

    fn preview_cloud(&self, stamp_s: f64, frame_id: &str) -> Cloud {
        let count = self.preview.len();
        let mut buf = vec![LtMapOptPoint::default(); count];
        let copied = self.preview.copy_points_into(&mut buf).unwrap_or(0);
        buf.truncate(copied);
        let points = buf
            .into_iter()
            .map(|p| PointXyzit {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            })
            .collect();
        Cloud {
            stamp_s,
            frame_id: frame_id.to_owned(),
            points,
        }
    }

    fn summary(&self, busy: bool, extra_dropped: usize) -> OnlineLoopSummary {
        let state = if !self.cfg.enabled {
            "disabled"
        } else if self.keyframes.is_empty() {
            "idle"
        } else {
            "active"
        };
        let patch_point_bytes: usize = self
            .keyframes
            .iter()
            .map(|k| k.body_cloud.len() * std::mem::size_of::<LtMapOptPoint>())
            .sum();
        OnlineLoopSummary {
            revision: self.revision,
            keyframes: self.keyframes.len(),
            registered_keyframes: self.backend.poses().len(),
            retained_patches: self.retained_patches,
            max_patch_snapshots: self.cfg.max_patch_snapshots,
            patch_point_bytes,
            filtered_point_bytes: self.backend.filtered_point_bytes(),
            rejected_keyframes: self.rejected_keyframes,
            dropped_frames: self.dropped_frames + extra_dropped,
            loops: self.backend.loops(),
            optimizations: self.optimizations,
            optimization_failures: self.optimization_failures,
            busy,
            state: state.to_owned(),
            latest_map_odom: self.latest_map_odom(),
        }
    }

    fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        let dufo_cache = if self.dufo_complete {
            self.dufo_worker.as_ref().and_then(OnlineDufoWorker::snapshot)
        } else {
            None
        };
        // `KeyframeRecord::body_cloud` is `Arc<[LtMapOptPoint]>`, so cloning is O(keyframes).
        SaveArchiveSnapshot {
            keyframes: self.keyframes.clone(),
            opt_poses: self.backend.poses().to_vec(),
            loop_results: self.loop_results.clone(),
            accepted_loops: self.backend.loops(),
            optimizations: self.optimizations,
            graph_error: self.backend.error(),
            filtered_point_bytes: self.backend.filtered_point_bytes(),
            dropped_frames: self.dropped_frames,
            patch_complete: self.dropped_frames == 0 && self.patch_stride == 1,
            dufo_cache,
        }
    }

    fn restore_archive(&mut self, map_dir: &Path) -> Result<usize, String> {
        let poses_path = map_dir.join("poses.txt");
        let patches_dir = map_dir.join("patches");
        let keyframes = read_poses(&poses_path)?;
        let raw_keyframes = read_poses(&map_dir.join("poses.raw.txt")).ok();
        let timestamps = load_keyframe_timestamps(&map_dir.join("keyframes.timestamps.txt"));

        self.reset();
        let mut last_stamp_s = 0.0_f64;
        for (idx, kf) in keyframes.iter().enumerate() {
            let patch_path = patches_dir.join(&kf.patch_name);
            let cloud = read_point_cloud(&patch_path)?;
            if cloud.is_empty() {
                continue;
            }
            let restored_idx = self.keyframes.len();
            let raw_stamp = timestamps
                .get(idx)
                .copied()
                .filter(|t| t.is_finite())
                .unwrap_or((idx + 1) as f64);
            let stamp_s = if restored_idx > 0 && raw_stamp <= last_stamp_s {
                last_stamp_s + 0.1
            } else {
                raw_stamp
            };
            last_stamp_s = stamp_s;
            let raw_odom = raw_keyframes
                .as_ref()
                .and_then(|v| v.get(idx))
                .map(|r| r.pose)
                .unwrap_or(kf.pose);

            let archived_rec = LtMapOptOnlineLoopResult {
                current: restored_idx,
                stamp_s,
                previous: -1,
                accepted: 0,
                ..LtMapOptOnlineLoopResult::default()
            };
            let res = self
                .backend
                .append_anchored(
                    stamp_s,
                    kf.pose,
                    None,
                    &cloud,
                    false,
                    Some((&archived_rec, &[])),
                )
                .map_err(|e| format!("restore_append_failed: {e}"))?;
            let target_frames = self
                .backend
                .record_target_frames(restored_idx)
                .map(|s| s.to_vec())
                .unwrap_or_default();
            if let Some(num) = parse_patch_number(&kf.patch_name) {
                self.next_patch_idx = self.next_patch_idx.max(num + 1);
            }
            let stored_cloud = self.store_patch_cloud(restored_idx, cloud.into());
            self.keyframes.push(KeyframeRecord {
                stamp_s,
                patch_name: kf.patch_name.clone(),
                raw_odom,
                body_cloud: stored_cloud,
            });
            self.loop_results.push((res, target_frames));
        }
        self.next_patch_idx = self.next_patch_idx.max(self.keyframes.len());
        self.needs_stamp_rebase = !self.keyframes.is_empty();
        self.rebuild_preview();
        self.send_dufo_rebuild();
        self.revision += 1;
        Ok(self.keyframes.len())
    }
}

enum WorkerCmd {
    Append {
        stamp_s: f64,
        odom_pose: Pose3d,
        initial_map_pose: Option<Pose3d>,
        cloud: Arc<Cloud>,
        relocalized: bool,
    },
    Snapshot(mpsc::Sender<SaveArchiveSnapshot>),
    OptimizedPoses(mpsc::Sender<Vec<Pose3d>>),
    Flush(mpsc::Sender<()>),
    Shutdown,
}

#[derive(Clone, Default)]
struct PublishedAsyncState {
    summary: OnlineLoopSummary,
    preview: Option<Arc<Cloud>>,
}

struct OnlineLoopWorker {
    tx: mpsc::SyncSender<WorkerCmd>,
    handle: Option<JoinHandle<OnlineLoopCore>>,
    published: Arc<Mutex<PublishedAsyncState>>,
    in_flight: Arc<AtomicUsize>,
    dropped_async: Arc<AtomicUsize>,
    map_frame: String,
}

const ASYNC_WORKER_QUEUE_CAP: usize = 4;

impl OnlineLoopWorker {
    fn spawn(core: OnlineLoopCore, map_frame: String) -> Self {
        let initial_pub = PublishedAsyncState {
            summary: core.summary(false, 0),
            preview: if core.keyframes.is_empty() {
                None
            } else {
                let ts = core.keyframes.last().map(|k| k.stamp_s).unwrap_or(0.0);
                Some(Arc::new(core.preview_cloud(ts, &map_frame)))
            },
        };
        let published = Arc::new(Mutex::new(initial_pub));
        let in_flight = Arc::new(AtomicUsize::new(0));
        let dropped_async = Arc::new(AtomicUsize::new(0));
        let (tx, rx) = mpsc::sync_channel::<WorkerCmd>(ASYNC_WORKER_QUEUE_CAP);

        let pub_w = Arc::clone(&published);
        let inflight_w = Arc::clone(&in_flight);
        let dropped_w = Arc::clone(&dropped_async);
        let frame_w = map_frame.clone();
        let handle = thread::Builder::new()
            .name("lt-online-loop".to_owned())
            .spawn(move || {
                let mut core = core;
                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        WorkerCmd::Append {
                            stamp_s,
                            odom_pose,
                            initial_map_pose,
                            cloud,
                            relocalized,
                        } => {
                            let _ = core.append_keyframe(
                                stamp_s,
                                &odom_pose,
                                initial_map_pose.as_ref(),
                                &cloud.points,
                                relocalized,
                            );
                            let remaining =
                                inflight_w.fetch_sub(1, Ordering::AcqRel).saturating_sub(1);
                            let dropped = dropped_w.load(Ordering::Relaxed);
                            let summary = core.summary(remaining > 0, dropped);
                            let preview = if core.keyframes.is_empty() {
                                None
                            } else {
                                Some(Arc::new(core.preview_cloud(stamp_s, &frame_w)))
                            };
                            if let Ok(mut g) = pub_w.lock() {
                                g.summary = summary;
                                g.preview = preview;
                            }
                        }
                        WorkerCmd::Snapshot(reply) => {
                            let _ = reply.send(core.snapshot_for_save());
                        }
                        WorkerCmd::OptimizedPoses(reply) => {
                            let _ = reply.send(core.optimized_poses());
                        }
                        WorkerCmd::Flush(reply) => {
                            let dropped = dropped_w.load(Ordering::Relaxed);
                            let summary = core.summary(false, dropped);
                            let preview = if core.keyframes.is_empty() {
                                None
                            } else {
                                let ts = core.keyframes.last().map(|k| k.stamp_s).unwrap_or(0.0);
                                Some(Arc::new(core.preview_cloud(ts, &frame_w)))
                            };
                            if let Ok(mut g) = pub_w.lock() {
                                g.summary = summary;
                                g.preview = preview;
                            }
                            let _ = reply.send(());
                        }
                        WorkerCmd::Shutdown => break,
                    }
                }
                core
            })
            .expect("spawn online loop worker");

        Self {
            tx,
            handle: Some(handle),
            published,
            in_flight,
            dropped_async,
            map_frame,
        }
    }

    fn stop(mut self) -> OnlineLoopCore {
        let _ = self.tx.send(WorkerCmd::Shutdown);
        self.handle
            .take()
            .expect("worker handle missing")
            .join()
            .expect("online loop worker panicked")
    }
}

pub struct OnlineLoopBackend {
    cfg: OnlineMappingConfig,
    sync_core: Option<OnlineLoopCore>,
    worker: Option<OnlineLoopWorker>,
    last_submitted_stamp_s: Option<f64>,
    last_submitted_odom: Option<LtMapOptPose>,
    local_stamp_offset_s: f64,
    local_needs_rebase: bool,
    last_polled_revision: u64,
}

impl Drop for OnlineLoopBackend {
    fn drop(&mut self) {
        if let Some(worker) = self.worker.take() {
            let core = worker.stop();
            self.sync_core = Some(core);
        }
    }
}

impl OnlineLoopBackend {
    pub fn new(cfg: OnlineMappingConfig) -> Result<Self, String> {
        let core = OnlineLoopCore::new(cfg.clone())?;
        Ok(Self {
            cfg,
            sync_core: Some(core),
            worker: None,
            last_submitted_stamp_s: None,
            last_submitted_odom: None,
            local_stamp_offset_s: 0.0,
            local_needs_rebase: false,
            last_polled_revision: 0,
        })
    }

    /// Moves loop-closure ICP/PGO and preview updates onto a dedicated background thread
    /// fed by a bounded channel so the LiDAR sensor thread never blocks.
    pub fn enable_async_worker(&mut self, map_frame: String) {
        if let Some(ref mut w) = self.worker {
            if w.map_frame == map_frame {
                return;
            }
            let core = self.worker.take().unwrap().stop();
            self.sync_core = Some(core);
        }
        if let Some(core) = self.sync_core.take() {
            self.sync_tracking_from_core(&core);
            self.worker = Some(OnlineLoopWorker::spawn(core, map_frame));
        }
    }

    pub fn is_async_worker_enabled(&self) -> bool {
        self.worker.is_some()
    }

    fn sync_tracking_from_core(&mut self, core: &OnlineLoopCore) {
        if let Some(last) = core.keyframes.last() {
            self.last_submitted_stamp_s = Some(last.stamp_s);
            self.last_submitted_odom = Some(last.raw_odom);
        } else {
            self.last_submitted_stamp_s = None;
            self.last_submitted_odom = None;
        }
        self.local_stamp_offset_s = core.stamp_offset_s;
        self.local_needs_rebase = core.needs_stamp_rebase;
        self.last_polled_revision = core.revision;
    }

    fn with_core_mut<R>(&mut self, f: impl FnOnce(&mut OnlineLoopCore) -> R) -> R {
        if let Some(worker) = self.worker.take() {
            let frame = worker.map_frame.clone();
            let mut core = worker.stop();
            let res = f(&mut core);
            self.sync_tracking_from_core(&core);
            self.worker = Some(OnlineLoopWorker::spawn(core, frame));
            res
        } else {
            let core = self.sync_core.as_mut().expect("sync_core present");
            let res = f(core);
            let last = core.keyframes.last().map(|k| (k.stamp_s, k.raw_odom));
            let offset = core.stamp_offset_s;
            let rebase = core.needs_stamp_rebase;
            let rev = core.revision;
            if let Some((ts, odom)) = last {
                self.last_submitted_stamp_s = Some(ts);
                self.last_submitted_odom = Some(odom);
            } else {
                self.last_submitted_stamp_s = None;
                self.last_submitted_odom = None;
            }
            self.local_stamp_offset_s = offset;
            self.local_needs_rebase = rebase;
            self.last_polled_revision = rev;
            res
        }
    }

    pub fn flush_worker(&self) {
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::Flush(tx)).is_ok() {
                let _ = rx.recv();
            }
        }
    }

    pub fn config(&self) -> &OnlineMappingConfig {
        &self.cfg
    }

    pub fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
        let cfg_clone = cfg.clone();
        self.with_core_mut(|core| core.configure(cfg_clone))?;
        self.cfg = cfg;
        Ok(())
    }

    pub fn set_dufo_sensor_origin(&mut self, origin: [f32; 3]) {
        if !origin.iter().all(|v| v.is_finite()) {
            return;
        }
        let prev = self.cfg.dufo_sensor_origin;
        if (prev[0] - origin[0]).abs() <= 1e-6
            && (prev[1] - origin[1]).abs() <= 1e-6
            && (prev[2] - origin[2]).abs() <= 1e-6
        {
            return;
        }
        self.cfg.dufo_sensor_origin = origin;
        self.with_core_mut(|core| core.set_dufo_sensor_origin(origin));
    }

    pub fn reset(&mut self) {
        self.with_core_mut(|core| core.reset());
    }

    pub fn should_accept_keyframe(
        &self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        force: bool,
    ) -> bool {
        if let Some(ref core) = self.sync_core {
            return core.should_accept_keyframe(stamp_s, odom_pose, force);
        }
        if !self.cfg.enabled {
            return false;
        }
        let (Some(last_stamp), Some(last_odom)) =
            (self.last_submitted_stamp_s, self.last_submitted_odom)
        else {
            return true;
        };
        if !stamp_s.is_finite() {
            return false;
        }
        let eff_stamp = if self.local_needs_rebase {
            if stamp_s <= last_stamp {
                last_stamp + 0.1
            } else {
                stamp_s
            }
        } else {
            stamp_s + self.local_stamp_offset_s
        };
        if eff_stamp <= last_stamp {
            return false;
        }
        if force {
            return true;
        }
        let cur = pose_to_opt(odom_pose);
        let dist = pose_translation_distance(last_odom, cur);
        let yaw = pose_yaw_difference(last_odom, cur);
        let dt = eff_stamp - last_stamp;
        if self.cfg.keyframe_min_interval_s > 0.0 && dt < self.cfg.keyframe_min_interval_s {
            return false;
        }
        dist >= self.cfg.keyframe_distance_m
            || yaw >= self.cfg.keyframe_angle_rad
            || (self.cfg.keyframe_max_time_s > 0.0 && dt >= self.cfg.keyframe_max_time_s)
    }

    /// Non-blocking submission for real-time LiDAR threads when async worker is active.
    /// Returns `true` if accepted into the bounded worker queue; drops cleanly if overloaded.
    pub fn submit_keyframe_async(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        cloud: Arc<Cloud>,
        relocalized: bool,
        force: bool,
    ) -> bool {
        let Some(ref worker) = self.worker else {
            return self
                .append_keyframe(
                    stamp_s,
                    odom_pose,
                    initial_map_pose,
                    &cloud.points,
                    relocalized,
                )
                .is_ok();
        };
        let cmd = WorkerCmd::Append {
            stamp_s,
            odom_pose: *odom_pose,
            initial_map_pose: initial_map_pose.copied(),
            cloud,
            relocalized,
        };
        let sent = if force {
            worker.tx.send(cmd).is_ok()
        } else {
            match worker.tx.try_send(cmd) {
                Ok(()) => true,
                Err(mpsc::TrySendError::Full(_)) => {
                    worker.dropped_async.fetch_add(1, Ordering::Relaxed);
                    false
                }
                Err(mpsc::TrySendError::Disconnected(_)) => false,
            }
        };
        if sent {
            worker.in_flight.fetch_add(1, Ordering::AcqRel);
            let adj_stamp = if self.local_needs_rebase {
                let off = match self.last_submitted_stamp_s {
                    Some(last) if stamp_s <= last => (last - stamp_s) + 0.1,
                    _ => 0.0,
                };
                self.local_stamp_offset_s = off;
                self.local_needs_rebase = false;
                stamp_s + off
            } else {
                stamp_s + self.local_stamp_offset_s
            };
            self.last_submitted_stamp_s = Some(adj_stamp);
            self.last_submitted_odom = Some(pose_to_opt(odom_pose));
        }
        sent
    }

    /// Non-blocking poll returning newly published `(summary, preview_cloud)` when the worker advances.
    pub fn poll_async_update(&mut self) -> Option<(OnlineLoopSummary, Option<Arc<Cloud>>)> {
        let worker = self.worker.as_ref()?;
        let guard = worker.published.lock().ok()?;
        if guard.summary.revision <= self.last_polled_revision {
            return None;
        }
        self.last_polled_revision = guard.summary.revision;
        let mut sum = guard.summary.clone();
        sum.busy = worker.in_flight.load(Ordering::Acquire) > 0;
        sum.dropped_frames = sum
            .dropped_frames
            .max(worker.dropped_async.load(Ordering::Relaxed));
        Some((sum, guard.preview.clone()))
    }

    /// Appends a body-frame scan keyframe to the incremental pose graph and preview grid.
    /// `odom_pose` must be the raw frontend `odom`-frame body pose; when anchoring after
    /// relocalization or `restore_mapping`, supply the resolved `map`-frame pose in
    /// `initial_map_pose` so `latest_map_odom()` stays consistent.
    pub fn append_keyframe(
        &mut self,
        stamp_s: f64,
        odom_pose: &Pose3d,
        initial_map_pose: Option<&Pose3d>,
        body_points: &[PointXyzit],
        relocalized: bool,
    ) -> Result<LtMapOptOnlineLoopResult, String> {
        self.with_core_mut(|core| {
            core.append_keyframe(stamp_s, odom_pose, initial_map_pose, body_points, relocalized)
        })
    }

    pub fn has_submitted_keyframe(&self) -> bool {
        if let Some(ref core) = self.sync_core {
            return !core.keyframes.is_empty();
        }
        self.last_submitted_stamp_s.is_some()
    }

    pub fn keyframe_count(&self) -> usize {
        if let Some(ref core) = self.sync_core {
            return core.keyframes.len();
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                return g.summary.keyframes;
            }
        }
        0
    }

    pub fn latest_map_odom(&self) -> Option<Pose3d> {
        if let Some(ref core) = self.sync_core {
            return core.latest_map_odom();
        }
        self.worker
            .as_ref()
            .and_then(|w| w.published.lock().ok())
            .and_then(|g| g.summary.latest_map_odom)
    }

    pub fn optimized_poses(&self) -> Vec<Pose3d> {
        if let Some(ref core) = self.sync_core {
            return core.optimized_poses();
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::OptimizedPoses(tx)).is_ok() {
                return rx.recv().unwrap_or_default();
            }
        }
        Vec::new()
    }

    pub fn preview_cloud(&self, stamp_s: f64, frame_id: &str) -> Cloud {
        if let Some(ref core) = self.sync_core {
            return core.preview_cloud(stamp_s, frame_id);
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                if let Some(ref cloud) = g.preview {
                    return (**cloud).clone();
                }
            }
        }
        Cloud {
            stamp_s,
            frame_id: frame_id.to_owned(),
            points: Vec::new(),
        }
    }

    pub fn summary(&self) -> OnlineLoopSummary {
        if let Some(ref core) = self.sync_core {
            return core.summary(false, 0);
        }
        if let Some(ref worker) = self.worker {
            if let Ok(g) = worker.published.lock() {
                let mut sum = g.summary.clone();
                sum.busy = worker.in_flight.load(Ordering::Acquire) > 0;
                sum.dropped_frames = sum
                    .dropped_frames
                    .max(worker.dropped_async.load(Ordering::Relaxed));
                return sum;
            }
        }
        OnlineLoopSummary::default()
    }

    pub fn filtered_point_bytes(&self) -> usize {
        if let Some(ref core) = self.sync_core {
            return core.backend.filtered_point_bytes();
        }
        self.summary().filtered_point_bytes
    }

    pub fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        if let Some(ref core) = self.sync_core {
            return core.snapshot_for_save();
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::Snapshot(tx)).is_ok() {
                if let Ok(mut snap) = rx.recv() {
                    let dropped_async = worker.dropped_async.load(Ordering::Relaxed);
                    snap.dropped_frames = snap.dropped_frames.saturating_add(dropped_async);
                    if dropped_async > 0 {
                        snap.patch_complete = false;
                    }
                    return snap;
                }
            }
        }
        SaveArchiveSnapshot {
            keyframes: Vec::new(),
            opt_poses: Vec::new(),
            loop_results: Vec::new(),
            accepted_loops: 0,
            optimizations: 0,
            graph_error: 0.0,
            filtered_point_bytes: 0,
            dropped_frames: 0,
            patch_complete: true,
            dufo_cache: None,
        }
    }

    /// Writes `map.pcd`, `patches/*.pcd`, `poses.txt`, `poses.raw.txt`, `trajectory.txt`,
    /// `trajectory.raw.txt`, `keyframes.timestamps.txt`, `patch_bundle.manifest`,
    /// `scan_origin.txt`, `sam_loops.json`, `map_optimization.json`, and `mapping_state.yaml`.
    pub fn write_archive(
        &self,
        map_dir: &Path,
        fallback_cloud: &[LtMapOptPoint],
        lidar_origin_in_patch: [f64; 3],
    ) -> Result<usize, String> {
        let snap = self.snapshot_for_save();
        snap.write_to_dir(map_dir, fallback_cloud, lidar_origin_in_patch)
    }

    /// Restores a previously saved keyframe archive so online mapping can resume.
    pub fn restore_archive(&mut self, map_dir: &Path) -> Result<usize, String> {
        self.with_core_mut(|core| core.restore_archive(map_dir))
    }
}

fn parse_patch_number(name: &str) -> Option<usize> {
    let stem = name.strip_prefix("patch_")?.strip_suffix(".pcd")?;
    stem.parse::<usize>().ok()
}

fn write_dufo_world_pcd(path: &Path, points: &[LtMapDufoPointXyzi]) -> Result<(), String> {
    let file = File::create(path)
        .map_err(|_| format!("failed to write pcd: {}", path.display()))?;
    let mut out = BufWriter::with_capacity(256 * 1024, file);
    let header = make_pcd_header(points.len());
    out.write_all(header.as_bytes())
        .map_err(|_| format!("failed while writing pcd: {}", path.display()))?;
    let mut buf = Vec::with_capacity(points.len().min(16_384) * 16);
    for chunk in points.chunks(16_384) {
        buf.clear();
        for p in chunk {
            buf.extend_from_slice(&p.x.to_le_bytes());
            buf.extend_from_slice(&p.y.to_le_bytes());
            buf.extend_from_slice(&p.z.to_le_bytes());
            buf.extend_from_slice(&p.intensity.to_le_bytes());
        }
        out.write_all(&buf)
            .map_err(|_| format!("failed while writing pcd: {}", path.display()))?;
    }
    out.flush()
        .map_err(|_| format!("failed while writing pcd: {}", path.display()))
}

fn transform_clouds_to_world(
    clouds: &[(&[LtMapOptPoint], LtMapOptPose)],
    total_points: usize,
    threads: usize,
) -> Vec<LtMapDufoPointXyzi> {
    let mut world_points = vec![LtMapDufoPointXyzi::default(); total_points];
    if total_points >= 65_536 && clouds.len() >= 4 && threads >= 2 {
        let mut prefix = Vec::with_capacity(clouds.len());
        let mut acc = 0usize;
        for &(pts, pose) in clouds {
            prefix.push((acc, pts, pose));
            acc += pts.len();
        }
        let workers = threads.max(2).min(prefix.len());
        let mut ranges: Vec<(usize, usize)> = Vec::with_capacity(workers);
        let mut start_kf = 0usize;
        for k in 1..workers {
            let target = (total_points * k) / workers;
            let mut end_kf = start_kf + 1;
            while end_kf < prefix.len() - (workers - k) && prefix[end_kf].0 < target {
                end_kf += 1;
            }
            ranges.push((start_kf, end_kf));
            start_kf = end_kf;
        }
        ranges.push((start_kf, prefix.len()));
        let mut slices = Vec::with_capacity(ranges.len());
        let mut rest = world_points.as_mut_slice();
        for (kf0, kf1) in ranges {
            let pt0 = prefix[kf0].0;
            let pt1 = if kf1 < prefix.len() {
                prefix[kf1].0
            } else {
                total_points
            };
            let (head, tail) = rest.split_at_mut(pt1 - pt0);
            slices.push((&prefix[kf0..kf1], head));
            rest = tail;
        }
        thread::scope(|ev_scope| {
            for (chunk, dst) in slices {
                ev_scope.spawn(move || {
                    let mut off = 0usize;
                    for &(_, pts, pose) in chunk {
                        let xf = PoseTransform::from_pose(&opt_pose_to_dufo(pose));
                        for p in pts {
                            let w = xf.apply_xyz(p.x, p.y, p.z);
                            dst[off] = LtMapDufoPointXyzi {
                                x: w[0],
                                y: w[1],
                                z: w[2],
                                intensity: p.intensity,
                            };
                            off += 1;
                        }
                    }
                });
            }
        });
    } else {
        let mut off = 0usize;
        for &(pts, pose) in clouds {
            let xf = PoseTransform::from_pose(&opt_pose_to_dufo(pose));
            for p in pts {
                let w = xf.apply_xyz(p.x, p.y, p.z);
                world_points[off] = LtMapDufoPointXyzi {
                    x: w[0],
                    y: w[1],
                    z: w[2],
                    intensity: p.intensity,
                };
                off += 1;
            }
        }
    }
    world_points
}

#[allow(clippy::too_many_arguments)]
fn write_archive_parts(
    map_dir: &Path,
    keyframes: &[KeyframeRecord],
    opt_poses: &[LtMapOptPose],
    loop_results: &[(LtMapOptOnlineLoopResult, Vec<usize>)],
    accepted_loops: usize,
    optimizations: usize,
    graph_error: f64,
    filtered_point_bytes: usize,
    dropped_frames: usize,
    patch_complete: bool,
    dufo_cache: Option<&DufoCacheData>,
    fallback_cloud: &[LtMapOptPoint],
    lidar_origin_in_patch: [f64; 3],
) -> Result<usize, String> {
    fs::create_dir_all(map_dir)
        .map_err(|e| format!("failed to create map directory {}: {e}", map_dir.display()))?;
    let patches_dir = map_dir.join("patches");
    fs::create_dir_all(&patches_dir)
        .map_err(|e| format!("failed to create patches dir: {e}"))?;

    let mut saved_records: Vec<&KeyframeRecord> = Vec::with_capacity(keyframes.len());
    let mut orig_to_saved: Vec<Option<usize>> = vec![None; keyframes.len()];
    let mut opt_keyframes = Vec::with_capacity(keyframes.len());
    let mut raw_keyframes = Vec::with_capacity(keyframes.len());
    let mut in_mem_clouds: Vec<(&[LtMapOptPoint], LtMapOptPose)> = Vec::with_capacity(keyframes.len());
    let mut total_points = 0usize;

    for (idx, kf) in keyframes.iter().enumerate() {
        if kf.body_cloud.is_empty() {
            continue;
        }
        orig_to_saved[idx] = Some(saved_records.len());
        let opt_pose = opt_poses.get(idx).copied().unwrap_or(kf.raw_odom);
        saved_records.push(kf);
        opt_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: opt_pose,
        });
        raw_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: kf.raw_odom,
        });
        in_mem_clouds.push((&kf.body_cloud, opt_pose));
        total_points += kf.body_cloud.len();
    }

    // Write `patches/*.pcd` (in parallel when >=4 keyframes) while streaming `map.pcd`
    // and verified `dufo_cache.bin` directly from in-memory data (zero disk re-read).
    let map_pcd_path = map_dir.join("map.pcd");
    let dufo_cache_path = map_dir.join(DUFO_CACHE_FILENAME);
    let cache_match = dufo_cache.filter(|c| {
        !opt_keyframes.is_empty()
            && total_points > 0
            && c.integrated_count == opt_keyframes.len()
            && (c.sensor_origin[0] - lidar_origin_in_patch[0] as f32).abs() <= 1e-6
            && (c.sensor_origin[1] - lidar_origin_in_patch[1] as f32).abs() <= 1e-6
            && (c.sensor_origin[2] - lidar_origin_in_patch[2] as f32).abs() <= 1e-6
    });
    if !opt_keyframes.is_empty() {
        let first_err: Mutex<Option<String>> = Mutex::new(None);
        let cache_threads = thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(2)
            .clamp(1, 4);
        // Transform once when emitting dufo_cache.bin so map.pcd and cache evaluation share it.
        let shared_world = cache_match.map(|_| {
            let wp = transform_clouds_to_world(&in_mem_clouds, total_points, cache_threads);
            let mut spans = Vec::with_capacity(in_mem_clouds.len());
            let mut off = 0usize;
            for &(pts, _) in &in_mem_clouds {
                let len = pts.len();
                let (fw, lw) = if len > 0 {
                    let f = &wp[off];
                    let l = &wp[off + len - 1];
                    ([f.x, f.y, f.z], [l.x, l.y, l.z])
                } else {
                    ([0.0; 3], [0.0; 3])
                };
                spans.push(DufoPatchSpan {
                    len: len as u32,
                    first_world: fw,
                    last_world: lw,
                });
                off += len;
            }
            (wp, spans)
        });
        std::thread::scope(|s| {
            let map_h = if let Some((ref wp, _)) = shared_world {
                s.spawn(|| write_dufo_world_pcd(&map_pcd_path, wp))
            } else {
                s.spawn(|| write_transformed_clouds_pcd(&map_pcd_path, &in_mem_clouds))
            };
            let cache_h = cache_match.zip(shared_world.as_ref()).map(|(cache, (wp, spans))| {
                let opt_kfs_ref = &opt_keyframes;
                let cache_path_ref = &dufo_cache_path;
                s.spawn(move || {
                    let digest_in: Vec<(&str, LtMapDufoPose)> = opt_kfs_ref
                        .iter()
                        .map(|kf| (kf.patch_name.as_str(), opt_pose_to_dufo(kf.pose)))
                        .collect();
                    let digest = compute_poses_digest(&digest_in);
                    let dufo_poses: Vec<LtMapDufoPose> =
                        opt_kfs_ref.iter().map(|kf| opt_pose_to_dufo(kf.pose)).collect();
                    if cache
                        .grid
                        .eval_and_write_cache_with_poses(
                            cache_path_ref,
                            cache.sensor_origin,
                            &dufo_poses,
                            digest,
                            spans,
                            wp,
                            cache_threads,
                        )
                        .is_err()
                    {
                        let _ = fs::remove_file(cache_path_ref);
                    }
                })
            });
            if saved_records.len() >= 4 {
                let workers = thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(1)
                    .clamp(1, 6)
                    .min(saved_records.len());
                let chunk_len = saved_records.len().div_ceil(workers);
                let patches_ref = &patches_dir;
                let err_ref = &first_err;
                for slice in saved_records.chunks(chunk_len) {
                    s.spawn(move || {
                        for kf in slice {
                            if err_ref.lock().map(|g| g.is_some()).unwrap_or(true) {
                                return;
                            }
                            if let Err(e) =
                                write_pcd_binary(&patches_ref.join(&kf.patch_name), &kf.body_cloud)
                            {
                                if let Ok(mut g) = err_ref.lock() {
                                    if g.is_none() {
                                        *g = Some(e);
                                    }
                                }
                                return;
                            }
                        }
                    });
                }
            } else {
                for kf in &saved_records {
                    if let Err(e) =
                        write_pcd_binary(&patches_dir.join(&kf.patch_name), &kf.body_cloud)
                    {
                        if let Ok(mut g) = first_err.lock() {
                            if g.is_none() {
                                *g = Some(e);
                            }
                        }
                        break;
                    }
                }
            }
            if let Some(h) = cache_h {
                let _ = h.join();
            }
            if let Err(e) = map_h.join().unwrap_or_else(|_| Err("map.pcd write panicked".to_owned()))
            {
                if let Ok(mut g) = first_err.lock() {
                    if g.is_none() {
                        *g = Some(e);
                    }
                }
            }
        });
        if let Some(err) = first_err.into_inner().ok().flatten() {
            return Err(err);
        }
    } else if !fallback_cloud.is_empty() {
        let fallback_patch = "patch_000000.pcd".to_owned();
        write_pcd_binary(&patches_dir.join(&fallback_patch), fallback_cloud)?;
        write_pcd_binary(&map_pcd_path, fallback_cloud)?;
        opt_keyframes.push(Keyframe {
            patch_name: fallback_patch.clone(),
            pose: LtMapOptPose::identity(),
        });
        raw_keyframes.push(Keyframe {
            patch_name: fallback_patch,
            pose: LtMapOptPose::identity(),
        });
        total_points = fallback_cloud.len();
    } else {
        return Err("no_map_points_to_save".to_owned());
    }

    write_poses(&map_dir.join("poses.txt"), &opt_keyframes)?;
    write_poses(&map_dir.join("poses.raw.txt"), &raw_keyframes)?;
    write_trajectory(&map_dir.join("trajectory.txt"), &saved_records, &opt_keyframes)?;
    write_trajectory(&map_dir.join("trajectory.raw.txt"), &saved_records, &raw_keyframes)?;

    {
        let file = File::create(map_dir.join("keyframes.timestamps.txt"))
            .map_err(|e| format!("failed to write keyframes.timestamps.txt: {e}"))?;
        let mut w = BufWriter::new(file);
        for (idx, kf) in opt_keyframes.iter().enumerate() {
            let ts = saved_records.get(idx).map(|k| k.stamp_s).unwrap_or(0.0);
            writeln!(w, "{} {:.9}", kf.patch_name, ts)
                .map_err(|e| format!("failed writing timestamps: {e}"))?;
        }
        w.flush()
            .map_err(|e| format!("failed flushing timestamps: {e}"))?;
    }

    {
        let file = File::create(map_dir.join("patch_bundle.manifest"))
            .map_err(|e| format!("failed to write patch_bundle.manifest: {e}"))?;
        let mut w = BufWriter::new(file);
        let patch_count = opt_keyframes.len();
        let last_seq = patch_count.saturating_sub(1);
        let complete_flag = if patch_complete && dropped_frames == 0 { 1 } else { 0 };
        writeln!(w, "LINGTU_PATCH_BUNDLE_V1")
            .and_then(|_| writeln!(w, "complete {complete_flag}"))
            .and_then(|_| writeln!(w, "dropped_count {dropped_frames}"))
            .and_then(|_| writeln!(w, "first_sequence 0"))
            .and_then(|_| writeln!(w, "last_sequence {last_seq}"))
            .and_then(|_| writeln!(w, "patch_count {patch_count}"))
            .and_then(|_| w.flush())
            .map_err(|e| format!("failed writing patch_bundle.manifest: {e}"))?;
    }

    let origin = lidar_origin_in_patch;
    fs::write(
        map_dir.join("scan_origin.txt"),
        format!(
            "lidar_origin_in_patch {:.12} {:.12} {:.12}\n",
            origin[0], origin[1], origin[2]
        ),
    )
    .map_err(|e| format!("failed to write scan_origin.txt: {e}"))?;

    let loop_entries: Vec<serde_json::Value> = loop_results
        .iter()
        .filter_map(|(res, targets)| {
            let saved_current = orig_to_saved.get(res.current).copied().flatten()?;
            let saved_previous = if res.previous < 0 {
                -1_i64
            } else {
                orig_to_saved
                    .get(res.previous as usize)
                    .copied()
                    .flatten()? as i64
            };
            let saved_targets: Vec<usize> = targets
                .iter()
                .filter_map(|&idx| orig_to_saved.get(idx).copied().flatten())
                .collect();
            Some(json!({
                "current": saved_current,
                "previous": saved_previous,
                "original_current": res.current,
                "original_previous": res.previous,
                "stamp_s": res.stamp_s,
                "accepted": res.accepted != 0,
                "reason": reason_str(res.reason_code),
                "fitness": res.fitness,
                "overlap": res.overlap,
                "inlier_rmse_m": res.inlier_rmse_m,
                "correction_translation_m": res.correction_translation_m,
                "correction_rotation_rad": res.correction_rotation_rad,
                "target_frames": saved_targets,
            }))
        })
        .collect();
    fs::write(
        map_dir.join("sam_loops.json"),
        serde_json::to_string_pretty(&json!({
            "keyframes": opt_keyframes.len(),
            "original_keyframes": keyframes.len(),
            "accepted_loops": accepted_loops,
            "loops": loop_entries,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write sam_loops.json: {e}"))?;

    let performed = accepted_loops > 0 && optimizations > 0;
    fs::write(
        map_dir.join("map_optimization.json"),
        serde_json::to_string_pretty(&json!({
            "schema": "lingtu.map_optimization.v1",
            "backend": "online_pgo",
            "success": true,
            "performed": performed,
            "code": if performed { "online_graph_snapshot" } else { "online_no_loops" },
            "pose_count": opt_keyframes.len(),
            "loop_count": accepted_loops,
            "keyframes": opt_keyframes.len(),
            "original_keyframes": keyframes.len(),
            "loops": accepted_loops,
            "optimizations": optimizations,
            "graph_error": graph_error,
            "points": total_points,
            "filtered_point_bytes": filtered_point_bytes,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write map_optimization.json: {e}"))?;

    let last_stamp = saved_records.last().map(|k| k.stamp_s).unwrap_or(0.0);
    fs::write(
        map_dir.join("mapping_state.yaml"),
        format!(
            "version: 1\nkeyframes: {}\nloops: {}\nlast_stamp_s: {:.9}\nscan_origin_z_m: {:.6}\n",
            opt_keyframes.len(),
            accepted_loops,
            last_stamp,
            origin[2]
        ),
    )
    .map_err(|e| format!("failed to write mapping_state.yaml: {e}"))?;

    Ok(total_points)
}

fn write_trajectory(
    path: &Path,
    records: &[&KeyframeRecord],
    keyframes: &[Keyframe],
) -> Result<(), String> {
    let file =
        File::create(path).map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let mut w = BufWriter::new(file);
    for (idx, kf) in keyframes.iter().enumerate() {
        let ts = records.get(idx).map(|r| r.stamp_s).unwrap_or(0.0);
        let p = kf.pose;
        writeln!(
            w,
            "{:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9}",
            ts, p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw
        )
        .map_err(|e| format!("failed writing {}: {e}", path.display()))?;
    }
    w.flush()
        .map_err(|e| format!("failed flushing {}: {e}", path.display()))
}

fn load_keyframe_timestamps(path: &Path) -> Vec<f64> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in text.lines() {
        let mut parts = line.split_whitespace();
        let _name = parts.next();
        if let Some(ts_str) = parts.next() {
            if let Ok(ts) = ts_str.parse::<f64>() {
                out.push(ts);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn room_body_cloud(pose: &Pose3d) -> Vec<PointXyzit> {
        let mut pts = Vec::new();
        for ix in -16..=16 {
            let x = (ix as f64) * 0.25;
            for iz in 0..=8 {
                let z = (iz as f64) * 0.25;
                for &y in &[-2.5_f64, 2.5_f64] {
                    pts.push((x, y, z));
                }
            }
        }
        for iy in -10..=10 {
            let y = (iy as f64) * 0.25;
            for iz in 0..=8 {
                let z = (iz as f64) * 0.25;
                for &x in &[-4.0_f64, 4.0_f64] {
                    pts.push((x, y, z));
                }
            }
        }
        for ix in -16..=16 {
            for iy in -10..=10 {
                pts.push(((ix as f64) * 0.25, (iy as f64) * 0.25, 0.0));
            }
        }
        pts.into_iter()
            .map(|(wx, wy, wz)| PointXyzit {
                x: (wx - pose.x) as f32,
                y: (wy - pose.y) as f32,
                z: (wz - pose.z) as f32,
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            })
            .collect()
    }

    // Verify loop-closure correction is applied once and subsequent keyframes do not compound Delta^2.
    #[test]
    fn loop_closure_single_delta() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();

        let mut last_odom = Pose3d::default();
        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
            last_odom = odom;
        }
        assert!(ol.summary().loops > 0, "expected loop closure");
        let loop_mo = ol.latest_map_odom().expect("map_odom after loop");
        assert!(
            loop_mo.z.abs() > 1e-3,
            "expected non-trivial loop correction in z, got {}",
            loop_mo.z
        );

        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.0,
            z: 0.0,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        for step in 1..=3 {
            let next_odom = Pose3d::translation(
                last_odom.x + (step as f64) * 0.4,
                0.2 * (step as f64),
                last_odom.z,
            );
            ol.append_keyframe(100.0 + step as f64, &next_odom, None, &sparse, false)
                .unwrap();
            let mo = ol.latest_map_odom().unwrap();
            assert!(
                pose_translation_distance(pose_to_opt(&mo), pose_to_opt(&loop_mo)) < 1e-9,
                "map_odom drifted after loop at step {step}: {mo:?} vs {loop_mo:?}"
            );
            let opt = *ol.optimized_poses().last().unwrap();
            let expected = opt_to_pose(compose_pose(pose_to_opt(&loop_mo), pose_to_opt(&next_odom)));
            assert!(
                pose_translation_distance(pose_to_opt(&opt), pose_to_opt(&expected)) < 1e-9,
                "keyframe pose compounded loop delta at step {step}"
            );
        }
    }

    // Verify restore_archive + relocalized anchor at T_reloc != I preserves T_reloc without teleporting.
    #[test]
    fn restore_anchor_preserves_reloc() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.min_time_s = 1000.0;
        let mut ol = OnlineLoopBackend::new(cfg.clone()).unwrap();
        let sparse = vec![PointXyzit {
            x: 1.0,
            y: 0.5,
            z: 0.2,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        }];
        for i in 0..3 {
            let p = Pose3d::translation((i as f64) * 0.5, 0.0, 0.0);
            ol.append_keyframe((i + 1) as f64, &p, None, &sparse, false)
                .unwrap();
        }
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-restore-{nanos}"));
        ol.write_archive(&dir, &[], [0.0; 3]).unwrap();

        let mut restored = OnlineLoopBackend::new(cfg).unwrap();
        assert_eq!(restored.restore_archive(&dir).unwrap(), 3);

        // Relocalized at T_reloc = (5.0, -2.5, 0.3, yaw=90 deg) while Session 2 odom starts at (0.1, 0, 0).
        let half = std::f64::consts::FRAC_PI_4;
        let t_reloc = Pose3d {
            x: 5.0,
            y: -2.5,
            z: 0.3,
            qx: 0.0,
            qy: 0.0,
            qz: half.sin(),
            qw: half.cos(),
        };
        let odom0 = Pose3d::translation(0.1, 0.0, 0.0);
        let map_body0 = opt_to_pose(compose_pose(pose_to_opt(&t_reloc), pose_to_opt(&odom0)));
        restored
            .append_keyframe(50.0, &odom0, Some(&map_body0), &sparse, true)
            .unwrap();
        let mo0 = restored.latest_map_odom().unwrap();
        assert!(
            pose_translation_distance(pose_to_opt(&mo0), pose_to_opt(&t_reloc)) < 1e-9,
            "first restored keyframe teleported: {mo0:?}"
        );
        assert!(pose_yaw_difference(pose_to_opt(&mo0), pose_to_opt(&t_reloc)) < 1e-9);

        let odom1 = Pose3d::translation(0.6, 0.2, 0.0);
        restored
            .append_keyframe(51.0, &odom1, None, &sparse, false)
            .unwrap();
        let mo1 = restored.latest_map_odom().unwrap();
        assert!(
            pose_translation_distance(pose_to_opt(&mo1), pose_to_opt(&t_reloc)) < 1e-9,
            "subsequent restored keyframe drifted: {mo1:?}"
        );
        let opt1 = *restored.optimized_poses().last().unwrap();
        let expected1 = opt_to_pose(compose_pose(pose_to_opt(&t_reloc), pose_to_opt(&odom1)));
        assert!(pose_translation_distance(pose_to_opt(&opt1), pose_to_opt(&expected1)) < 1e-9);

        let _ = fs::remove_dir_all(&dir);
    }

    // Verify async worker closes loops off-thread and flushes deterministically before save.
    #[test]
    fn async_worker_closes_loop_and_flushes() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();
        ol.enable_async_worker("map".to_owned());

        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = Arc::new(Cloud {
                stamp_s: stamp,
                frame_id: "body".to_owned(),
                points: room_body_cloud(&truth),
            });
            let _ = ol.poll_async_update();
            assert!(ol.submit_keyframe_async(stamp, &odom, None, cloud, false, true));
        }
        ol.flush_worker();
        let snap = ol.snapshot_for_save();
        assert_eq!(snap.keyframes.len(), 22);
        assert!(snap.accepted_loops > 0, "expected async worker to accept loop");
    }

    // Verify write_archive emits dufo_cache.bin and clean_static_map hits it cleanly
    // with rotated/translated poses and a calibrated non-zero sensor origin.
    #[test]
    fn archive_dufo_cache_hits_clean() {
        use lingtu_map_core_rs::dufo::{clean_static_map, CleanStaticOptions};
        let origin = [0.15_f32, -0.05_f32, 0.22_f32];
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.online_config.min_time_s = 1000.0;
        cfg.dufo_sensor_origin = origin;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();

        let ghost = PointXyzit {
            x: 2.025,
            y: 0.025,
            z: 0.22,
            intensity: 1.0,
            offset_time_ns: 0,
            line: 0,
            tag: 0,
        };
        let mut wall_pts = Vec::new();
        for iy in -12..=12 {
            for iz in -12..=12 {
                wall_pts.push(PointXyzit {
                    x: 4.0,
                    y: iy as f32 * 0.05,
                    z: iz as f32 * 0.05 + 0.22,
                    intensity: 1.0,
                    offset_time_ns: 0,
                    line: 0,
                    tag: 0,
                });
            }
        }
        let pose_from_rpy = |tx: f64, ty: f64, tz: f64, r: f64, p: f64, y: f64| {
            opt_to_pose(lingtu_map_opt_core::se3::pose_with_rpy(
                LtMapOptPose {
                    x: tx,
                    y: ty,
                    z: tz,
                    qw: 1.0,
                    qx: 0.0,
                    qy: 0.0,
                    qz: 0.0,
                },
                r,
                p,
                y,
            ))
        };
        let poses = [
            pose_from_rpy(0.2, -0.1, 0.05, 0.03, -0.04, 0.35),
            pose_from_rpy(0.22, -0.09, 0.04, -0.02, 0.03, 0.34),
            pose_from_rpy(0.19, -0.11, 0.06, 0.01, -0.02, 0.36),
            pose_from_rpy(0.21, -0.10, 0.05, 0.02, 0.01, 0.35),
        ];
        // Note: transform ghost/wall back into each frame so frames observe the same world target.
        let inv_transform = |pose: &Pose3d, target: [f32; 3]| -> PointXyzit {
            let p_opt = lingtu_map_opt_core::se3::inverse_pose(pose_to_opt(pose));
            let w = PoseTransform::from_pose(&opt_pose_to_dufo(p_opt))
                .apply_xyz(target[0], target[1], target[2]);
            PointXyzit {
                x: w[0],
                y: w[1],
                z: w[2],
                intensity: 1.0,
                offset_time_ns: 0,
                line: 0,
                tag: 0,
            }
        };
        let world_wall: Vec<[f32; 3]> = {
            let xf = PoseTransform::from_pose(&opt_pose_to_dufo(pose_to_opt(&poses[0])));
            wall_pts.iter().map(|p| xf.apply_xyz(p.x, p.y, p.z)).collect()
        };
        let mut first = vec![ghost];
        first.extend_from_slice(&wall_pts);
        ol.append_keyframe(1.0, &poses[0], None, &first, false)
            .unwrap();
        for (i, pose) in poses.iter().enumerate().skip(1) {
            let frame_wall: Vec<PointXyzit> = world_wall
                .iter()
                .map(|&w| inv_transform(pose, w))
                .collect();
            ol.append_keyframe(1.0 + i as f64, pose, None, &frame_wall, false)
                .unwrap();
        }
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-dufo-{nanos}"));
        let origin_f64 = [origin[0] as f64, origin[1] as f64, origin[2] as f64];
        ol.write_archive(&dir, &[], origin_f64).unwrap();
        assert!(dir.join(DUFO_CACHE_FILENAME).is_file());

        let uncached_res = {
            let bak = dir.join("cache.bak");
            fs::rename(dir.join(DUFO_CACHE_FILENAME), &bak).unwrap();
            let r = clean_static_map(&CleanStaticOptions {
                map_dir: dir.clone(),
                dry_run: true,
                ..CleanStaticOptions::default()
            });
            fs::rename(&bak, dir.join(DUFO_CACHE_FILENAME)).unwrap();
            r
        };
        // Corrupt patch payloads to confirm clean_static_map uses dufo_cache.bin directly.
        for i in 0..4 {
            fs::write(dir.join("patches").join(format!("patch_{i:06}.pcd")), b"bad").unwrap();
        }
        let cached_res = clean_static_map(&CleanStaticOptions {
            map_dir: dir.clone(),
            dry_run: true,
            ..CleanStaticOptions::default()
        });
        assert_eq!(cached_res.stats.success, 1, "{}", cached_res.message);
        assert_eq!(cached_res.stats.removed_points, uncached_res.stats.removed_points);
        assert_eq!(cached_res.stats.removed_points, 1);

        let _ = fs::remove_dir_all(&dir);
    }

    // Verify max_patch_snapshots bounds stored patch cloud memory while keeping all pose nodes,
    // loop closure, and clean archive write/restore intact.
    #[test]
    fn patch_cap_bounds_memory() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.max_patch_snapshots = 8;
        cfg.enable_online_dufo = false;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg.clone()).unwrap();

        let mut single_frame_pts = 0usize;
        for i in 0..22 {
            let x = (if i <= 10 { i } else { 21 - i }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            single_frame_pts = cloud.len();
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
        }
        assert_eq!(ol.keyframe_count(), 22);
        assert_eq!(ol.optimized_poses().len(), 22);
        assert!(ol.summary().loops > 0, "loop closure must still fire under patch cap");

        let snap = ol.snapshot_for_save();
        assert_eq!(snap.keyframes.len(), 22);
        assert!(!snap.keyframes[0].body_cloud.is_empty(), "anchor 0 must remain retained");
        let retained: usize = snap
            .keyframes
            .iter()
            .filter(|k| !k.body_cloud.is_empty())
            .count();
        let stored_pts: usize = snap.keyframes.iter().map(|k| k.body_cloud.len()).sum();
        assert!(retained <= 8 && retained >= 4, "retained={retained}");
        assert!(stored_pts <= 8 * single_frame_pts, "stored_pts={stored_pts}");

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-cap-{nanos}"));
        let written_pts = ol.write_archive(&dir, &[], [0.0; 3]).unwrap();
        assert_eq!(written_pts, stored_pts);
        let poses = read_poses(&dir.join("poses.txt")).unwrap();
        assert_eq!(poses.len(), retained);
        let pcd_count = fs::read_dir(dir.join("patches")).unwrap().count();
        assert_eq!(pcd_count, retained);

        let mut restored = OnlineLoopBackend::new(cfg).unwrap();
        assert_eq!(restored.restore_archive(&dir).unwrap(), retained);
        let _ = fs::remove_dir_all(&dir);
    }

    // Verify evicted-patch compaction remaps sam_loops.json indices into 0..keyframes,
    // aligns mapping_state.yaml last_stamp_s with the last saved record, and surfaces
    // filtered_point_bytes in summary and map_optimization.json.
    #[test]
    fn patch_cap_loop_archive() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.max_patch_snapshots = 8;
        cfg.enable_online_dufo = false;
        cfg.online_config.voxel_m = 0.15;
        cfg.online_config.min_time_s = 30.0;
        cfg.online_config.submap_half_window = 2;
        let mut ol = OnlineLoopBackend::new(cfg).unwrap();

        for i in 0..22usize {
            let x = (if i <= 10 { i } else { 20usize.abs_diff(i) }) as f64 * 0.3;
            let truth = Pose3d::translation(x, 0.0, 0.0);
            let odom = Pose3d::translation(
                x + (i as f64) * (0.075 / 21.0),
                0.0,
                (i as f64) * (0.045 / 21.0),
            );
            let stamp = (i as f64) * 3.0 + 1.0;
            let cloud = room_body_cloud(&truth);
            ol.append_keyframe(stamp, &odom, None, &cloud, false)
                .unwrap();
        }

        let sum = ol.summary();
        assert_eq!(sum.keyframes, 22);
        assert_eq!(sum.max_patch_snapshots, 8);
        assert_eq!(sum.retained_patches, 6);
        assert!(sum.loops > 0, "expected accepted loops in 22-frame revisit");
        assert!(sum.filtered_point_bytes > 0);
        assert_eq!(ol.filtered_point_bytes(), sum.filtered_point_bytes);
        assert!(sum.patch_point_bytes > 0);

        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-loop-remap-{nanos}"));
        ol.write_archive(&dir, &[], [0.0; 3]).unwrap();

        let loops_doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(dir.join("sam_loops.json")).unwrap()).unwrap();
        let saved_kfs = loops_doc["keyframes"].as_u64().unwrap() as usize;
        assert_eq!(saved_kfs, 6);
        assert_eq!(loops_doc["original_keyframes"].as_u64().unwrap(), 22);
        let loops = loops_doc["loops"].as_array().unwrap();
        assert!(!loops.is_empty());
        for entry in loops {
            let cur = entry["current"].as_u64().unwrap() as usize;
            let prev = entry["previous"].as_i64().unwrap();
            assert!(cur < saved_kfs, "current={cur} out of 0..{saved_kfs}");
            assert!(
                prev == -1 || (0 <= prev && (prev as usize) < saved_kfs),
                "previous={prev} out of -1 or 0..{saved_kfs}"
            );
            for t in entry["target_frames"].as_array().unwrap() {
                let ti = t.as_u64().unwrap() as usize;
                assert!(ti < saved_kfs, "target={ti} out of 0..{saved_kfs}");
            }
        }

        // Frame 21 (stamp 64.0) is evicted under stride=4; frame 20 (stamp 61.0) is last saved.
        let timestamps = load_keyframe_timestamps(&dir.join("keyframes.timestamps.txt"));
        let expected_last_stamp = *timestamps.last().unwrap();
        assert!((expected_last_stamp - 61.0).abs() < 1e-6);
        let yaml = fs::read_to_string(dir.join("mapping_state.yaml")).unwrap();
        let last_stamp_line = yaml
            .lines()
            .find_map(|l| l.strip_prefix("last_stamp_s:"))
            .expect("last_stamp_s present");
        let parsed_last_stamp: f64 = last_stamp_line.trim().parse().unwrap();
        assert!((parsed_last_stamp - expected_last_stamp).abs() < 1e-6);

        let opt_doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(dir.join("map_optimization.json")).unwrap())
                .unwrap();
        assert_eq!(opt_doc["original_keyframes"].as_u64().unwrap(), 22);
        assert_eq!(
            opt_doc["filtered_point_bytes"].as_u64().unwrap() as usize,
            sum.filtered_point_bytes
        );

        let _ = fs::remove_dir_all(&dir);
    }

    // Verify disabling online DUFO skips spawning worker/cache and bounded sync_channel drops
    // stale appends cleanly while still delivering Rebuild and Shutdown.
    #[test]
    fn dufo_disabled_and_bounded() {
        let mut cfg = OnlineMappingConfig::default();
        cfg.patch_voxel_m = 0.0;
        cfg.enable_online_dufo = false;
        cfg.online_config.min_time_s = 1000.0;
        let mut core = OnlineLoopCore::new(cfg).unwrap();
        let cloud = room_body_cloud(&Pose3d::default());
        for i in 0..4 {
            let pose = Pose3d::translation(i as f64 * 0.4, 0.0, 0.0);
            core.append_keyframe(1.0 + i as f64, &pose, None, &cloud, false)
                .unwrap();
        }
        assert!(core.dufo_worker.is_none());
        let snap = core.snapshot_for_save();
        assert!(snap.dufo_cache.is_none());
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lingtu-ol-nodufo-{nanos}"));
        snap.write_to_dir(&dir, &[], [0.0; 3]).unwrap();
        assert!(!dir.join(DUFO_CACHE_FILENAME).exists());
        let _ = fs::remove_dir_all(&dir);

        // Bounded DUFO worker drops burst appends without blocking and delivers Rebuild + Shutdown.
        assert_eq!(DUFO_WORKER_QUEUE_CAP, 8);
        let worker = OnlineDufoWorker::spawn();
        let sample: Arc<[LtMapOptPoint]> = vec![
            LtMapOptPoint {
                x: 2.0,
                y: 0.0,
                z: 0.2,
                intensity: 1.0,
            };
            64
        ]
        .into();
        for _ in 0..32 {
            let _ = worker.try_append(Arc::clone(&sample), LtMapOptPose::identity(), [0.0; 3]);
        }
        worker.send(DufoCmd::Rebuild {
            keyframes: vec![Arc::clone(&sample), Arc::clone(&sample)],
            poses: vec![LtMapOptPose::identity(), LtMapOptPose::identity()],
            sensor_origin: [0.0; 3],
        });
        let cache = worker.snapshot().expect("rebuilt dufo cache");
        assert_eq!(cache.integrated_count, 2);
        drop(worker);
    }
}
