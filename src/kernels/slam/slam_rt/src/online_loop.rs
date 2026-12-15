#![forbid(unsafe_code)]

//! Online loop-closure backend, adaptive preview grid, and keyframe patch archive.
//!
//! Wraps `lingtu_map_opt_core::{OnlineBackend, OnlinePreviewGrid, cloud_io, loop_icp, se3}`
//! directly in pure safe Rust (`#![forbid(unsafe_code)]`), replacing the C++ online
//! mapping worker/archive wrappers in `src/localization/online_mapping/`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::{self, JoinHandle};

use lingtu_map_opt_core::cloud_io::{
    read_point_cloud, read_poses, write_pcd_binary, write_poses, write_transformed_clouds_pcd,
    Keyframe,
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
    pub online_config: LtMapOptOnlineConfig,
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
            online_config: LtMapOptOnlineConfig::default(),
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
    stamp_offset_s: f64,
    needs_stamp_rebase: bool,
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
            stamp_offset_s: 0.0,
            needs_stamp_rebase: false,
        })
    }

    fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
        self.backend
            .configure(cfg.online_config)
            .map_err(|e| e.to_owned())?;
        self.preview
            .reset(cfg.preview_voxel_m, cfg.preview_max_points)
            .map_err(|e| e.to_owned())?;
        self.cfg = cfg;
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
        self.stamp_offset_s = 0.0;
        self.needs_stamp_rebase = false;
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
        self.keyframes.push(KeyframeRecord {
            stamp_s: adj_stamp_s,
            patch_name,
            raw_odom: odom_opt,
            body_cloud,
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
        } else if let Some(&pose) = self.backend.poses().last() {
            self.preview
                .add_transformed_points(&self.keyframes[index].body_cloud, pose);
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
            self.preview.add_transformed_points(&kf.body_cloud, pose);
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
        OnlineLoopSummary {
            revision: self.revision,
            keyframes: self.keyframes.len(),
            registered_keyframes: self.backend.poses().len(),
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
        // `KeyframeRecord::body_cloud` is `Arc<[LtMapOptPoint]>`, so cloning is O(keyframes).
        SaveArchiveSnapshot {
            keyframes: self.keyframes.clone(),
            opt_poses: self.backend.poses().to_vec(),
            loop_results: self.loop_results.clone(),
            accepted_loops: self.backend.loops(),
            optimizations: self.optimizations,
            graph_error: self.backend.error(),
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
            self.keyframes.push(KeyframeRecord {
                stamp_s,
                patch_name: kf.patch_name.clone(),
                raw_odom,
                body_cloud: cloud.into(),
            });
            self.loop_results.push((res, target_frames));
        }
        self.next_patch_idx = self.next_patch_idx.max(self.keyframes.len());
        self.needs_stamp_rebase = !self.keyframes.is_empty();
        self.rebuild_preview();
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

    pub fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        if let Some(ref core) = self.sync_core {
            return core.snapshot_for_save();
        }
        if let Some(ref worker) = self.worker {
            let (tx, rx) = mpsc::channel();
            if worker.tx.send(WorkerCmd::Snapshot(tx)).is_ok() {
                if let Ok(snap) = rx.recv() {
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

#[allow(clippy::too_many_arguments)]
fn write_archive_parts(
    map_dir: &Path,
    keyframes: &[KeyframeRecord],
    opt_poses: &[LtMapOptPose],
    loop_results: &[(LtMapOptOnlineLoopResult, Vec<usize>)],
    accepted_loops: usize,
    optimizations: usize,
    graph_error: f64,
    fallback_cloud: &[LtMapOptPoint],
    lidar_origin_in_patch: [f64; 3],
) -> Result<usize, String> {
    fs::create_dir_all(map_dir)
        .map_err(|e| format!("failed to create map directory {}: {e}", map_dir.display()))?;
    let patches_dir = map_dir.join("patches");
    fs::create_dir_all(&patches_dir)
        .map_err(|e| format!("failed to create patches dir: {e}"))?;

    let mut opt_keyframes = Vec::with_capacity(keyframes.len());
    let mut raw_keyframes = Vec::with_capacity(keyframes.len());
    let mut in_mem_clouds: Vec<(&[LtMapOptPoint], LtMapOptPose)> = Vec::with_capacity(keyframes.len());
    let mut total_points = 0usize;

    for (idx, kf) in keyframes.iter().enumerate() {
        let opt_pose = opt_poses.get(idx).copied().unwrap_or(kf.raw_odom);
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
    // directly from in-memory `body_cloud` slices (zero disk re-read).
    let map_pcd_path = map_dir.join("map.pcd");
    if !opt_keyframes.is_empty() {
        let first_err: Mutex<Option<String>> = Mutex::new(None);
        std::thread::scope(|s| {
            let map_h = s.spawn(|| write_transformed_clouds_pcd(&map_pcd_path, &in_mem_clouds));
            if keyframes.len() >= 4 {
                let workers = thread::available_parallelism()
                    .map(|n| n.get())
                    .unwrap_or(1)
                    .clamp(1, 6)
                    .min(keyframes.len());
                let chunk_len = keyframes.len().div_ceil(workers);
                let patches_ref = &patches_dir;
                let err_ref = &first_err;
                for slice in keyframes.chunks(chunk_len) {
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
                for kf in keyframes {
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
    write_trajectory(&map_dir.join("trajectory.txt"), keyframes, &opt_keyframes)?;
    write_trajectory(&map_dir.join("trajectory.raw.txt"), keyframes, &raw_keyframes)?;

    {
        let file = File::create(map_dir.join("keyframes.timestamps.txt"))
            .map_err(|e| format!("failed to write keyframes.timestamps.txt: {e}"))?;
        let mut w = BufWriter::new(file);
        for (idx, kf) in opt_keyframes.iter().enumerate() {
            let ts = keyframes.get(idx).map(|k| k.stamp_s).unwrap_or(0.0);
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
        writeln!(w, "LINGTU_PATCH_BUNDLE_V1")
            .and_then(|_| writeln!(w, "complete 1"))
            .and_then(|_| writeln!(w, "dropped_count 0"))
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
        .map(|(res, targets)| {
            json!({
                "current": res.current,
                "previous": res.previous,
                "stamp_s": res.stamp_s,
                "accepted": res.accepted != 0,
                "reason": reason_str(res.reason_code),
                "fitness": res.fitness,
                "overlap": res.overlap,
                "inlier_rmse_m": res.inlier_rmse_m,
                "correction_translation_m": res.correction_translation_m,
                "correction_rotation_rad": res.correction_rotation_rad,
                "target_frames": targets,
            })
        })
        .collect();
    fs::write(
        map_dir.join("sam_loops.json"),
        serde_json::to_string_pretty(&json!({
            "keyframes": opt_keyframes.len(),
            "accepted_loops": accepted_loops,
            "loops": loop_entries,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write sam_loops.json: {e}"))?;

    fs::write(
        map_dir.join("map_optimization.json"),
        serde_json::to_string_pretty(&json!({
            "keyframes": opt_keyframes.len(),
            "loops": accepted_loops,
            "optimizations": optimizations,
            "graph_error": graph_error,
            "points": total_points,
        }))
        .unwrap_or_else(|_| "{}".to_owned()),
    )
    .map_err(|e| format!("failed to write map_optimization.json: {e}"))?;

    let last_stamp = keyframes.last().map(|k| k.stamp_s).unwrap_or(0.0);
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
    records: &[KeyframeRecord],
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
}
