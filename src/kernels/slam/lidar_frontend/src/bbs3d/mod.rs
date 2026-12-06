#![forbid(unsafe_code)]

//! Pure-Rust, zero-dependency 3D Branch-and-Bound Scan Matching (3D-BBS) global localizer.

mod search;
mod types;
mod voxel_grid;

#[cfg(test)]
mod tests;

use std::collections::BinaryHeap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering as AtomicOrdering};
use std::thread;
use std::time::{Duration, Instant};

use crate::math::{is_finite3, is_finite_mat3, mat3_mul};

use self::search::*;
use self::types::*;
use self::voxel_grid::*;

pub use self::types::{Bbs3dConfig, Bbs3dResult};

// ============================================================================
// Public Bbs3dLocalizer API
// ============================================================================

/// Pure-Rust 3D Branch-and-Bound Scan Matching global localizer.
#[derive(Clone, Debug)]
pub struct Bbs3dLocalizer {
    config: Bbs3dConfig,
    pyramid: Option<PyramidData>,
}

impl Bbs3dLocalizer {
    /// Construct a new localizer with the given configuration.
    pub fn new(config: Bbs3dConfig) -> Self {
        Self {
            config,
            pyramid: None,
        }
    }

    /// Borrow the active configuration.
    pub fn config(&self) -> &Bbs3dConfig {
        &self.config
    }

    /// True once [`Self::set_map`] has succeeded.
    pub fn has_map(&self) -> bool {
        self.pyramid.is_some()
    }

    /// Clear any loaded target map pyramid.
    pub fn clear_map(&mut self) {
        self.pyramid = None;
    }

    /// Return the loaded target map bounding box `(min_xyz, max_xyz)` in map coordinates.
    pub fn map_bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        self.pyramid.as_ref().map(|p| (p.map_min, p.map_max))
    }

    /// Override the translation search bounding box in map coordinates.
    pub fn set_trans_search_range(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> bool {
        if !is_finite3(min_xyz)
            || !is_finite3(max_xyz)
            || min_xyz[0] > max_xyz[0]
            || min_xyz[1] > max_xyz[1]
            || min_xyz[2] > max_xyz[2]
        {
            return false;
        }
        let Some(ref mut pyramid) = self.pyramid else {
            return false;
        };
        pyramid.search_min = min_xyz;
        pyramid.search_max = max_xyz;
        true
    }

    /// Build the multi-resolution admissible 3D occupancy pyramid from target map points.
    ///
    /// Non-finite points are skipped. Returns `false` if configuration parameters are invalid
    /// or no finite map points are provided.
    pub fn set_map(&mut self, points: &[[f64; 3]]) -> bool {
        self.pyramid = None;
        if points.is_empty()
            || !self.config.min_level_res.is_finite()
            || self.config.min_level_res <= 0.0
            || self.config.max_level > MAX_ALLOWED_LEVEL
            || !self.config.trans_search_margin.is_finite()
            || self.config.trans_search_margin < 0.0
        {
            return false;
        }

        let mut map_min = [f64::INFINITY; 3];
        let mut map_max = [f64::NEG_INFINITY; 3];
        let mut finite_count = 0usize;
        for &p in points {
            if !is_finite3(p) {
                continue;
            }
            finite_count += 1;
            for axis in 0..3 {
                map_min[axis] = map_min[axis].min(p[axis]);
                map_max[axis] = map_max[axis].max(p[axis]);
            }
        }
        if finite_count == 0 {
            return false;
        }

        let num_levels = self.config.max_level + 1;
        let mut resolutions = Vec::with_capacity(num_levels);
        let mut r = self.config.min_level_res;
        for _ in 0..num_levels {
            if !r.is_finite() || r <= 0.0 {
                return false;
            }
            resolutions.push(r);
            r *= 2.0;
        }
        let top_res = resolutions[self.config.max_level];

        // Snap the internal grid origin to an exact multiple of `top_res` so every level's
        // integer coordinates stay small and strictly aligned with `div_euclid(2)`.
        let origin_xyz = [
            (0.5 * (map_min[0] + map_max[0]) / top_res).floor() * top_res,
            (0.5 * (map_min[1] + map_max[1]) / top_res).floor() * top_res,
            (0.5 * (map_min[2] + map_max[2]) / top_res).floor() * top_res,
        ];

        let res0 = resolutions[0];
        let inv_res0 = 1.0 / res0;
        let inv_half = 2.0 / res0;
        let est_voxels = finite_count.min(262_144);

        let half_min = [
            ((map_min[0] - origin_xyz[0]) * inv_half + 0.5).floor() as i64,
            ((map_min[1] - origin_xyz[1]) * inv_half + 0.5).floor() as i64,
            ((map_min[2] - origin_xyz[2]) * inv_half + 0.5).floor() as i64,
        ];
        let half_max = [
            ((map_max[0] - origin_xyz[0]) * inv_half + 0.5).floor() as i64,
            ((map_max[1] - origin_xyz[1]) * inv_half + 0.5).floor() as i64,
            ((map_max[2] - origin_xyz[2]) * inv_half + 0.5).floor() as i64,
        ];
        let cur_min = [
            ((map_min[0] - origin_xyz[0]) * inv_res0).floor() as i64,
            ((map_min[1] - origin_xyz[1]) * inv_res0).floor() as i64,
            ((map_min[2] - origin_xyz[2]) * inv_res0).floor() as i64,
        ];
        let cur_max = [
            ((map_max[0] - origin_xyz[0]) * inv_res0).floor() as i64,
            ((map_max[1] - origin_xyz[1]) * inv_res0).floor() as i64,
            ((map_max[2] - origin_xyz[2]) * inv_res0).floor() as i64,
        ];

        let mut raw_half = match DenseBitGrid::try_new(
            half_min[0],
            half_max[0],
            half_min[1],
            half_max[1],
            half_min[2],
            half_max[2],
        ) {
            Some(d) => VoxelGrid::Dense(d),
            None => VoxelGrid::Sparse(FlatVoxelSet::with_capacity(est_voxels)),
        };
        let mut raw_cur = match DenseBitGrid::try_new(
            cur_min[0],
            cur_max[0],
            cur_min[1],
            cur_max[1],
            cur_min[2],
            cur_max[2],
        ) {
            Some(d) => VoxelGrid::Dense(d),
            None => VoxelGrid::Sparse(FlatVoxelSet::with_capacity(est_voxels)),
        };

        match (&mut raw_half, &mut raw_cur) {
            (VoxelGrid::Dense(dh), VoxelGrid::Dense(dc)) => {
                for &p in points {
                    if !is_finite3(p) {
                        continue;
                    }
                    let sx = p[0] - origin_xyz[0];
                    let sy = p[1] - origin_xyz[1];
                    let sz = p[2] - origin_xyz[2];
                    dh.insert(
                        (sx * inv_half + 0.5).floor() as i64,
                        (sy * inv_half + 0.5).floor() as i64,
                        (sz * inv_half + 0.5).floor() as i64,
                    );
                    dc.insert(
                        (sx * inv_res0).floor() as i64,
                        (sy * inv_res0).floor() as i64,
                        (sz * inv_res0).floor() as i64,
                    );
                }
            }
            _ => {
                for &p in points {
                    if !is_finite3(p) {
                        continue;
                    }
                    let sx = p[0] - origin_xyz[0];
                    let sy = p[1] - origin_xyz[1];
                    let sz = p[2] - origin_xyz[2];
                    let hx = (sx * inv_half + 0.5).floor() as i64;
                    let hy = (sy * inv_half + 0.5).floor() as i64;
                    let hz = (sz * inv_half + 0.5).floor() as i64;
                    match &mut raw_half {
                        VoxelGrid::Dense(d) => d.insert(hx, hy, hz),
                        VoxelGrid::Sparse(s) => {
                            s.insert(hx, hy, hz);
                        }
                    }
                    let cx = (sx * inv_res0).floor() as i64;
                    let cy = (sy * inv_res0).floor() as i64;
                    let cz = (sz * inv_res0).floor() as i64;
                    match &mut raw_cur {
                        VoxelGrid::Dense(d) => d.insert(cx, cy, cz),
                        VoxelGrid::Sparse(s) => {
                            s.insert(cx, cy, cz);
                        }
                    }
                }
            }
        }

        let mut levels = Vec::with_capacity(num_levels);
        levels.push(raw_half.dilate_3x3x3());

        for _level in 1..num_levels {
            let raw_next = raw_cur.coarsen_div2();
            levels.push(raw_next.dilate_3x3x3());
            raw_cur = raw_next;
        }

        let m = self.config.trans_search_margin;
        let search_min = [map_min[0] - m, map_min[1] - m, map_min[2] - m];
        let search_max = [map_max[0] + m, map_max[1] + m, map_max[2] + m];

        self.pyramid = Some(PyramidData {
            origin_xyz,
            map_min,
            map_max,
            search_min,
            search_max,
            resolutions,
            levels,
            raw_half,
        });
        true
    }

    /// Convenience wrapper around [`Self::set_map`] accepting `f32` points.
    pub fn set_map_f32(&mut self, points: &[[f32; 3]]) -> bool {
        let pts: Vec<[f64; 3]> = points
            .iter()
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        self.set_map(&pts)
    }

    /// Globally localize `scan_points` (in body frame) against the loaded target map.
    ///
    /// `body_to_level` is the row-major 3x3 rotation removing yaw so the scan is gravity-aligned
    /// while preserving the body origin (matching `BBS3DGlobalLocalizer::localize`). The returned
    /// `pose` is `T_map_body = T_map_level * diag(body_to_level, 1)`.
    pub fn localize(
        &self,
        scan_points: &[[f64; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
    ) -> Bbs3dResult {
        self.localize_with_progress(scan_points, body_to_level, cancel, None)
    }

    /// Globally localize `scan_points` while publishing monotonic 0..=1000 progress.
    pub fn localize_with_progress(
        &self,
        scan_points: &[[f64; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
        progress: Option<&AtomicU32>,
    ) -> Bbs3dResult {
        if let Some(p) = progress {
            p.store(0, AtomicOrdering::Relaxed);
        }
        let Some(ref pyramid) = self.pyramid else {
            return Bbs3dResult::failure("map not set", 0.0);
        };
        if let Some(flag) = cancel {
            if flag.load(AtomicOrdering::Acquire) {
                return Bbs3dResult::cancelled_result(0.0);
            }
        }
        if scan_points.is_empty() {
            return Bbs3dResult::failure("scan empty", 0.0);
        }
        if !is_finite_mat3(&body_to_level) {
            return Bbs3dResult::failure("scan orientation invalid", 0.0);
        }
        if !self.config.roll_pitch_margin.is_finite()
            || self.config.roll_pitch_margin < 0.0
            || !self.config.yaw_search_min.is_finite()
            || !self.config.yaw_search_max.is_finite()
            || self.config.yaw_search_min > self.config.yaw_search_max
            || !self.config.score_threshold.is_finite()
        {
            return Bbs3dResult::failure("invalid bbs3d search config", 0.0);
        }

        let src_pts = filter_and_level_scan(scan_points, &self.config, &body_to_level);
        if src_pts.len() < MIN_FILTERED_SCAN_POINTS {
            return Bbs3dResult::failure("scan too small after BBS filtering", 0.0);
        }

        let start = Instant::now();
        let deadline = if self.config.timeout_ms > 0 {
            Some(start + Duration::from_millis(self.config.timeout_ms))
        } else {
            None
        };

        let mut max_radius_sq = 0.0_f64;
        for &p in &src_pts {
            let r2 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if r2 > max_radius_sq {
                max_radius_sq = r2;
            }
        }
        let max_radius = max_radius_sq.sqrt();

        let num_levels = pyramid.resolutions.len();
        let max_level = num_levels - 1;
        let ang_info = compute_angular_info(
            &pyramid.resolutions,
            max_radius,
            self.config.roll_pitch_margin,
            self.config.yaw_search_min,
            self.config.yaw_search_max,
        );

        let shifted_min = [
            pyramid.search_min[0] - pyramid.origin_xyz[0],
            pyramid.search_min[1] - pyramid.origin_xyz[1],
            pyramid.search_min[2] - pyramid.origin_xyz[2],
        ];
        let shifted_max = [
            pyramid.search_max[0] - pyramid.origin_xyz[0],
            pyramid.search_max[1] - pyramid.origin_xyz[1],
            pyramid.search_max[2] - pyramid.origin_xyz[2],
        ];

        let mut valid_min = Vec::with_capacity(num_levels);
        let mut valid_max = Vec::with_capacity(num_levels);
        for &res in &pyramid.resolutions {
            valid_min.push([
                (shifted_min[0] / res).floor() as i32,
                (shifted_min[1] / res).floor() as i32,
                (shifted_min[2] / res).floor() as i32,
            ]);
            valid_max.push([
                (shifted_max[0] / res).floor() as i32,
                (shifted_max[1] / res).floor() as i32,
                (shifted_max[2] / res).floor() as i32,
            ]);
        }

        let total_weight = src_pts.len() as u32;
        let clamped_thresh = self.config.score_threshold.clamp(0.0, 1.0);
        let threshold_count = ((total_weight as f64) * clamped_thresh)
            .ceil()
            .clamp(1.0, total_weight as f64) as u32;

        // `shared_best` starts at `threshold_count - 1` so `min_needed = shared_best + 1`
        // enforces `>= threshold_count` before the first leaf and strictly `> best_score` after.
        let shared_best = AtomicU32::new(threshold_count.saturating_sub(1));
        let timed_out = AtomicBool::new(false);
        let cancelled = AtomicBool::new(false);

        let ctx = SearchContext {
            pyramid,
            src_pts: &src_pts,
            total_weight,
            ang_info: &ang_info,
            valid_min: &valid_min,
            valid_max: &valid_max,
            deadline,
            cancel,
            shared_best: &shared_best,
            timed_out: &timed_out,
            cancelled: &cancelled,
        };

        // Precompute root-level rotated voxel clouds once and score all root translations.
        let top_ang = &ang_info[max_level];
        let top_res = pyramid.resolutions[max_level];
        let top_grid = &pyramid.levels[max_level];
        let top_shift_scale = if max_level == 0 { 2 } else { 1 };
        let mut root_rots = Vec::new();
        let total_root_rots = (top_ang.num_div[0] as u64)
            .saturating_mul(top_ang.num_div[1] as u64)
            .saturating_mul(top_ang.num_div[2] as u64)
            .max(1);
        let mut scratch_packed = Vec::with_capacity(src_pts.len());
        let mut scratch_fallback = Vec::new();
        for r_idx in 0..top_ang.num_div[0] {
            for p_idx in 0..top_ang.num_div[1] {
                for y_idx in 0..top_ang.num_div[2] {
                    if ctx.check_stop() {
                        break;
                    }
                    let vox = quantize_rotated_scan(
                        max_level,
                        top_ang.angles(r_idx, p_idx, y_idx),
                        top_res,
                        &src_pts,
                        &mut scratch_packed,
                        &mut scratch_fallback,
                    );
                    root_rots.push(((r_idx, p_idx, y_idx), vox));
                    bump_progress(
                        progress,
                        ((root_rots.len() as u64 * 80) / total_root_rots) as u32,
                    );
                }
            }
        }
        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
        }
        if timed_out.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::timed_out_result(start.elapsed().as_secs_f64() * 1e3);
        }

        let vmin_top = valid_min[max_level];
        let vmax_top = valid_max[max_level];
        let tx_len = (vmax_top[0] as i64 - vmin_top[0] as i64 + 1).max(0) as usize;
        let ty_len = (vmax_top[1] as i64 - vmin_top[1] as i64 + 1).max(0) as usize;
        let tz_len = (vmax_top[2] as i64 - vmin_top[2] as i64 + 1).max(0) as usize;
        let Some(num_root_trans) = tx_len
            .checked_mul(ty_len)
            .and_then(|v| v.checked_mul(tz_len))
        else {
            return Bbs3dResult::failure(
                "translation search range overflow",
                start.elapsed().as_secs_f64() * 1e3,
            );
        };

        let mut root_trans = Vec::with_capacity(num_root_trans.min(1_048_576));
        for tx in vmin_top[0]..=vmax_top[0] {
            for ty in vmin_top[1]..=vmax_top[1] {
                for tz in vmin_top[2]..=vmax_top[2] {
                    root_trans.push([tx, ty, tz]);
                }
            }
        }

        let num_threads = self.config.num_threads.clamp(1, 64);
        let scored_roots = score_root_grid(
            &root_trans,
            &root_rots,
            top_grid,
            max_level as u8,
            top_shift_scale,
            &ctx,
            num_threads,
            progress,
        );

        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(start.elapsed().as_secs_f64() * 1e3);
        }
        if timed_out.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::timed_out_result(start.elapsed().as_secs_f64() * 1e3);
        }

        bump_progress(progress, 350);
        let mut queue = BinaryHeap::from(scored_roots);
        let initial_upper = queue.peek().map_or(threshold_count, |n| n.score);
        let initial_gap = initial_upper
            .saturating_sub(threshold_count.saturating_sub(1))
            .max(1);
        let mut best_leaf: Option<SearchNode> = None;

        if num_threads <= 1 {
            let mut cache = RotationCache::new(num_levels, src_pts.len());
            let worker_top = [AtomicU32::new(initial_upper)];
            let bnb_progress = progress.map(|p| BnbProgress {
                progress: p,
                worker_top: &worker_top,
                initial_gap,
                start,
                timeout_ms: self.config.timeout_ms,
            });
            best_leaf = run_bnb_worker(
                queue,
                &ctx,
                &mut cache,
                bnb_progress.as_ref().map(|bp| (bp, 0)),
            );
        } else {
            // Warm up sequentially until the frontier has enough nodes for balanced worker spread.
            let target_frontier = num_threads * 16;
            let mut warmup_cache = RotationCache::new(num_levels, src_pts.len());
            while queue.len() < target_frontier {
                if ctx.check_stop() {
                    break;
                }
                let Some(node) = queue.pop() else {
                    break;
                };
                let cur_best = shared_best.load(AtomicOrdering::Relaxed);
                if node.score <= cur_best {
                    queue.clear();
                    break;
                }
                if node.level == 0 {
                    let prev = shared_best.fetch_max(node.score, AtomicOrdering::AcqRel);
                    if node.score > prev {
                        best_leaf = Some(node);
                    }
                    if node.score >= total_weight {
                        queue.clear();
                        break;
                    }
                } else {
                    expand_node(node, &ctx, &mut warmup_cache, &mut queue, &mut best_leaf);
                    if shared_best.load(AtomicOrdering::Relaxed) >= total_weight {
                        queue.clear();
                        break;
                    }
                }
            }

            if !queue.is_empty() && !ctx.check_stop() {
                let active_workers = num_threads.min(queue.len());
                let mut worker_queues: Vec<BinaryHeap<SearchNode>> =
                    (0..active_workers).map(|_| BinaryHeap::new()).collect();
                // Deal highest-scoring frontier nodes round-robin for even load balancing.
                let mut idx = 0usize;
                while let Some(node) = queue.pop() {
                    worker_queues[idx % active_workers].push(node);
                    idx += 1;
                }
                let worker_top: Vec<AtomicU32> = worker_queues
                    .iter()
                    .map(|wq| AtomicU32::new(wq.peek().map_or(0, |n| n.score)))
                    .collect();
                let bnb_progress = progress.map(|p| BnbProgress {
                    progress: p,
                    worker_top: &worker_top,
                    initial_gap,
                    start,
                    timeout_ms: self.config.timeout_ms,
                });

                let mut warmup_cache_opt = Some(warmup_cache);
                let worker_results: Vec<Option<SearchNode>> = thread::scope(|scope| {
                    let handles: Vec<_> = worker_queues
                        .into_iter()
                        .enumerate()
                        .map(|(worker_idx, wq)| {
                            let ctx_ref = &ctx;
                            let bp_ref = bnb_progress.as_ref();
                            let scan_len = src_pts.len();
                            let reused_cache = if worker_idx == 0 {
                                warmup_cache_opt.take()
                            } else {
                                None
                            };
                            scope.spawn(move || {
                                let mut cache = reused_cache
                                    .unwrap_or_else(|| RotationCache::new(num_levels, scan_len));
                                run_bnb_worker(
                                    wq,
                                    ctx_ref,
                                    &mut cache,
                                    bp_ref.map(|bp| (bp, worker_idx)),
                                )
                            })
                        })
                        .collect();
                    handles
                        .into_iter()
                        .map(|h| h.join().unwrap_or(None))
                        .collect()
                });

                for cand in worker_results.into_iter().flatten() {
                    if best_leaf.map_or(true, |b| cand > b) {
                        best_leaf = Some(cand);
                    }
                }
            }
        }

        let elapsed_ms = start.elapsed().as_secs_f64() * 1e3;
        if cancelled.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::cancelled_result(elapsed_ms);
        }
        if timed_out.load(AtomicOrdering::Acquire) {
            return Bbs3dResult::timed_out_result(elapsed_ms);
        }

        let Some(leaf) = best_leaf else {
            return Bbs3dResult::failure("bbs3d_no_match", elapsed_ms);
        };

        bump_progress(progress, 940);
        let (polished_t_shifted, polished_rpy, final_score) =
            polish_leaf_pose(pyramid, &src_pts, leaf, &ang_info[0]);
        bump_progress(progress, 1000);
        let t_map = [
            pyramid.origin_xyz[0] + polished_t_shifted[0],
            pyramid.origin_xyz[1] + polished_t_shifted[1],
            pyramid.origin_xyz[2] + polished_t_shifted[2],
        ];
        let r_map_level = rpy_to_rot(polished_rpy[0], polished_rpy[1], polished_rpy[2]);
        let r_map_body = mat3_mul(&r_map_level, &body_to_level);

        let pose = [
            [r_map_body[0][0], r_map_body[0][1], r_map_body[0][2], t_map[0]],
            [r_map_body[1][0], r_map_body[1][1], r_map_body[1][2], t_map[1]],
            [r_map_body[2][0], r_map_body[2][1], r_map_body[2][2], t_map[2]],
            [0.0, 0.0, 0.0, 1.0],
        ];

        Bbs3dResult {
            success: true,
            timed_out: false,
            cancelled: false,
            pose,
            score_percentage: (final_score as f64 / total_weight as f64).min(1.0),
            elapsed_ms: start.elapsed().as_secs_f64() * 1e3,
            message: "ok".to_string(),
        }
    }

    /// Convenience wrapper around [`Self::localize`] accepting `f32` scan points.
    pub fn localize_f32(
        &self,
        scan_points: &[[f32; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
    ) -> Bbs3dResult {
        self.localize_f32_with_progress(scan_points, body_to_level, cancel, None)
    }

    /// Convenience wrapper around [`Self::localize_with_progress`] accepting `f32` scan points.
    pub fn localize_f32_with_progress(
        &self,
        scan_points: &[[f32; 3]],
        body_to_level: [[f64; 3]; 3],
        cancel: Option<&AtomicBool>,
        progress: Option<&AtomicU32>,
    ) -> Bbs3dResult {
        let pts: Vec<[f64; 3]> = scan_points
            .iter()
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        self.localize_with_progress(&pts, body_to_level, cancel, progress)
    }
}

fn score_root_grid(
    root_trans: &[[i32; 3]],
    root_rots: &[((u32, u32, u32), Vec<WeightedVoxel>)],
    top_grid: &VoxelGrid,
    top_level: u8,
    shift_scale: i64,
    ctx: &SearchContext<'_>,
    num_threads: usize,
    progress: Option<&AtomicU32>,
) -> Vec<SearchNode> {
    if root_trans.is_empty() || root_rots.is_empty() {
        return Vec::new();
    }

    let roots_done = AtomicUsize::new(0);
    let total_roots = root_trans.len().max(1);
    let score_chunk = |chunk: &[[i32; 3]]| -> Vec<SearchNode> {
        let mut out = Vec::new();
        let mut batch = 0usize;
        for (i, &[tx, ty, tz]) in chunk.iter().enumerate() {
            if (i as u32 & POLL_MASK) == 0 && ctx.check_stop() {
                break;
            }
            let min_needed = ctx.shared_best.load(AtomicOrdering::Relaxed).saturating_add(1);
            for &((r_idx, p_idx, y_idx), ref vox) in root_rots {
                let score = score_weighted_voxels(
                    top_grid,
                    vox,
                    ctx.total_weight,
                    tx,
                    ty,
                    tz,
                    shift_scale,
                    min_needed,
                );
                if score >= min_needed {
                    out.push(SearchNode {
                        score,
                        level: top_level,
                        tx,
                        ty,
                        tz,
                        roll: r_idx,
                        pitch: p_idx,
                        yaw: y_idx,
                    });
                }
            }
            batch += 1;
            if batch >= 16 {
                let done = roots_done.fetch_add(batch, AtomicOrdering::Relaxed) + batch;
                batch = 0;
                bump_progress(progress, 80 + ((done as u64 * 270) / total_roots as u64) as u32);
            }
        }
        if batch > 0 {
            let done = roots_done.fetch_add(batch, AtomicOrdering::Relaxed) + batch;
            bump_progress(progress, 80 + ((done as u64 * 270) / total_roots as u64) as u32);
        }
        out
    };

    if num_threads <= 1 || root_trans.len() < 32 {
        return score_chunk(root_trans);
    }

    let score_chunk_ref = &score_chunk;
    let chunk_size = root_trans.len().div_ceil(num_threads);
    thread::scope(|scope| {
        let handles: Vec<_> = root_trans
            .chunks(chunk_size)
            .map(|chunk| scope.spawn(move || score_chunk_ref(chunk)))
            .collect();
        let mut merged = Vec::new();
        for h in handles {
            if let Ok(mut part) = h.join() {
                merged.append(&mut part);
            }
        }
        merged
    })
}
