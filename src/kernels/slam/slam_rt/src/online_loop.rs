#![forbid(unsafe_code)]

//! Online loop-closure backend, adaptive preview grid, and keyframe patch archive.
//!
//! Wraps `lingtu_map_opt_core::{OnlineBackend, OnlinePreviewGrid, cloud_io, loop_icp, se3}`
//! directly in pure safe Rust (`#![forbid(unsafe_code)]`), replacing the C++ online
//! mapping worker/archive wrappers in `src/localization/online_mapping/`.

use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;

use lingtu_map_opt_core::cloud_io::{
    read_point_cloud, read_poses, write_pcd_binary, write_poses, write_transformed_map_pcd,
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
    body_cloud: Vec<LtMapOptPoint>,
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

pub struct OnlineLoopBackend {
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

impl OnlineLoopBackend {
    pub fn new(cfg: OnlineMappingConfig) -> Result<Self, String> {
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

    pub fn config(&self) -> &OnlineMappingConfig {
        &self.cfg
    }

    pub fn configure(&mut self, cfg: OnlineMappingConfig) -> Result<(), String> {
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

    pub fn reset(&mut self) {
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

    pub fn should_accept_keyframe(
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
        let body_cloud = if self.cfg.patch_voxel_m > 0.0 {
            voxel_downsample(&raw_cloud, self.cfg.patch_voxel_m, self.cfg.patch_max_points)
        } else {
            raw_cloud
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

    pub fn keyframe_count(&self) -> usize {
        self.keyframes.len()
    }

    pub fn latest_map_odom(&self) -> Option<Pose3d> {
        let last_kf = self.keyframes.last()?;
        let &opt_pose = self.backend.poses().last()?;
        Some(opt_to_pose(compose_pose(opt_pose, inverse_pose(last_kf.raw_odom))))
    }

    pub fn optimized_poses(&self) -> Vec<Pose3d> {
        self.backend.poses().iter().copied().map(opt_to_pose).collect()
    }

    pub fn preview_cloud(&self, stamp_s: f64, frame_id: &str) -> Cloud {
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

    pub fn summary(&self) -> OnlineLoopSummary {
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
            dropped_frames: self.dropped_frames,
            loops: self.backend.loops(),
            optimizations: self.optimizations,
            optimization_failures: self.optimization_failures,
            busy: false,
            state: state.to_owned(),
            latest_map_odom: self.latest_map_odom(),
        }
    }

    pub fn snapshot_for_save(&self) -> SaveArchiveSnapshot {
        SaveArchiveSnapshot {
            keyframes: self.keyframes.clone(),
            opt_poses: self.backend.poses().to_vec(),
            loop_results: self.loop_results.clone(),
            accepted_loops: self.backend.loops(),
            optimizations: self.optimizations,
            graph_error: self.backend.error(),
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
        write_archive_parts(
            map_dir,
            &self.keyframes,
            self.backend.poses(),
            &self.loop_results,
            self.backend.loops(),
            self.optimizations,
            self.backend.error(),
            fallback_cloud,
            lidar_origin_in_patch,
        )
    }

    /// Restores a previously saved keyframe archive so online mapping can resume.
    pub fn restore_archive(&mut self, map_dir: &Path) -> Result<usize, String> {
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

            // Replay archived poses without re-running live loop detection against already-closed poses.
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
                body_cloud: cloud,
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
    let mut total_points = 0usize;

    for (idx, kf) in keyframes.iter().enumerate() {
        let patch_path = patches_dir.join(&kf.patch_name);
        write_pcd_binary(&patch_path, &kf.body_cloud)?;
        let opt_pose = opt_poses.get(idx).copied().unwrap_or(kf.raw_odom);
        opt_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: opt_pose,
        });
        raw_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose: kf.raw_odom,
        });
        total_points += kf.body_cloud.len();
    }

    let map_pcd_path = map_dir.join("map.pcd");
    if !opt_keyframes.is_empty() {
        write_transformed_map_pcd(&map_pcd_path, &patches_dir, &opt_keyframes)?;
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
}
