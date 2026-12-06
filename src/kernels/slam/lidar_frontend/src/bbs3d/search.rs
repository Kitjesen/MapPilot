//! Multi-resolution Branch-and-Bound rotation cache, voxel scoring, node expansion, and leaf polish.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering as AtomicOrdering};
use std::time::Instant;

use crate::math::{is_finite3, mat3_vec};

use super::types::*;
use super::voxel_grid::*;

// ============================================================================
// Pyramid & Branch-and-Bound Internal Data Structures
// ============================================================================

#[derive(Clone, Debug)]
pub(super) struct PyramidData {
    /// Grid origin aligned to an integer multiple of `res[max_level]`, keeping shifted
    /// integer voxel indices centered near zero even for large UTM/global coordinates.
    pub(super) origin_xyz: [f64; 3],
    /// Target map bounding box in map coordinates.
    pub(super) map_min: [f64; 3],
    pub(super) map_max: [f64; 3],
    /// Translation search range in map coordinates (defaults to map bbox +- margin).
    pub(super) search_min: [f64; 3],
    pub(super) search_max: [f64; 3],
    /// Resolution per level: `res[l] = min_level_res * 2^l`.
    pub(super) resolutions: Vec<f64>,
    /// Occupancy lookup grids for levels `0..=max_level`:
    /// - `levels[0]` is `dilate_3x3x3(raw_half)` at `0.5 * min_level_res` (`round` binning).
    /// - `levels[l]` (`l >= 1`) is `dilate_3x3x3(raw_l)` at `res[l]` (`floor` binning).
    pub(super) levels: Vec<VoxelGrid>,
    /// Undilated half-resolution (`0.5 * min_level_res`, `round`-binned) grid for final local polish.
    pub(super) raw_half: VoxelGrid,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct LevelAngularInfo {
    /// Subdivision factor relative to parent level (`[roll, pitch, yaw]`).
    pub(super) num_div: [u32; 3],
    /// Angular bin width at this level (`[roll, pitch, yaw]`, radians).
    pub(super) step: [f64; 3],
    /// Lower bound of each angular range (`[roll_min, pitch_min, yaw_min]`).
    pub(super) min_rpy: [f64; 3],
}

impl LevelAngularInfo {
    #[inline]
    pub(super) fn angles(&self, roll_idx: u32, pitch_idx: u32, yaw_idx: u32) -> [f64; 3] {
        [
            self.min_rpy[0] + (roll_idx as f64 + 0.5) * self.step[0],
            self.min_rpy[1] + (pitch_idx as f64 + 0.5) * self.step[1],
            self.min_rpy[2] + (yaw_idx as f64 + 0.5) * self.step[2],
        ]
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct WeightedVoxel {
    pub(super) x: i32,
    pub(super) y: i32,
    pub(super) z: i32,
    pub(super) weight: u32,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) struct SearchNode {
    pub(super) score: u32,
    pub(super) level: u8,
    pub(super) tx: i32,
    pub(super) ty: i32,
    pub(super) tz: i32,
    pub(super) roll: u32,
    pub(super) pitch: u32,
    pub(super) yaw: u32,
}

impl Ord for SearchNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Best-first max-heap by upper-bound score; break ties by preferring LOWER level
        // to plunge quickly to leaves and raise the pruning threshold early.
        self.score
            .cmp(&other.score)
            .then_with(|| other.level.cmp(&self.level))
            .then_with(|| other.tx.cmp(&self.tx))
            .then_with(|| other.ty.cmp(&self.ty))
            .then_with(|| other.tz.cmp(&self.tz))
            .then_with(|| other.yaw.cmp(&self.yaw))
            .then_with(|| other.pitch.cmp(&self.pitch))
            .then_with(|| other.roll.cmp(&self.roll))
    }
}

impl PartialOrd for SearchNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

pub(super) struct SearchContext<'a> {
    pub(super) pyramid: &'a PyramidData,
    pub(super) src_pts: &'a [[f64; 3]],
    pub(super) total_weight: u32,
    pub(super) ang_info: &'a [LevelAngularInfo],
    pub(super) valid_min: &'a [[i32; 3]],
    pub(super) valid_max: &'a [[i32; 3]],
    pub(super) deadline: Option<Instant>,
    pub(super) cancel: Option<&'a AtomicBool>,
    pub(super) shared_best: &'a AtomicU32,
    pub(super) timed_out: &'a AtomicBool,
    pub(super) cancelled: &'a AtomicBool,
}

impl<'a> SearchContext<'a> {
    #[inline]
    pub(super) fn check_stop(&self) -> bool {
        if self.cancelled.load(AtomicOrdering::Relaxed)
            || self.timed_out.load(AtomicOrdering::Relaxed)
        {
            return true;
        }
        if let Some(flag) = self.cancel {
            if flag.load(AtomicOrdering::Acquire) {
                self.cancelled.store(true, AtomicOrdering::Release);
                return true;
            }
        }
        if let Some(dl) = self.deadline {
            if Instant::now() >= dl {
                self.timed_out.store(true, AtomicOrdering::Release);
                return true;
            }
        }
        false
    }
}

#[inline]
pub(super) fn pack_rot_key(r: u32, p: u32, y: u32) -> u64 {
    ((r as u64) << 42) | ((p as u64) << 21) | (y as u64)
}

pub(super) struct RotationCache {
    per_level: Vec<HashMap<u64, Vec<WeightedVoxel>, FastU64BuildHasher>>,
    scratch_packed: Vec<u64>,
    scratch_fallback: Vec<[i64; 3]>,
}

impl RotationCache {
    pub(super) fn new(num_levels: usize, scan_len: usize) -> Self {
        Self {
            per_level: (0..num_levels)
                .map(|_| HashMap::with_hasher(FastU64BuildHasher))
                .collect(),
            scratch_packed: Vec::with_capacity(scan_len),
            scratch_fallback: Vec::new(),
        }
    }

    pub(super) fn get_or_build(
        &mut self,
        level: usize,
        key: (u32, u32, u32),
        ang_info: &LevelAngularInfo,
        res_level: f64,
        src_pts: &[[f64; 3]],
    ) -> &[WeightedVoxel] {
        let packed_key = pack_rot_key(key.0, key.1, key.2);
        let map = &mut self.per_level[level];
        if !map.contains_key(&packed_key) {
            if map.len() >= MAX_ROT_CACHE_ENTRIES_PER_LEVEL {
                map.clear();
            }
            let built = quantize_rotated_scan(
                level,
                ang_info.angles(key.0, key.1, key.2),
                res_level,
                src_pts,
                &mut self.scratch_packed,
                &mut self.scratch_fallback,
            );
            map.insert(packed_key, built);
        }
        &map[&packed_key]
    }
}

pub(super) fn quantize_rotated_scan(
    level: usize,
    rpy: [f64; 3],
    res_level: f64,
    src_pts: &[[f64; 3]],
    scratch_packed: &mut Vec<u64>,
    scratch_fallback: &mut Vec<[i64; 3]>,
) -> Vec<WeightedVoxel> {
    let rot = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
    // Level 0 indexes `levels[0]` at `half_res = 0.5 * res_0` (`round` binning):
    //   floor((r + (tx + 0.5) * res_0) / (0.5 * res_0) + 0.5)
    //     = floor(r / (0.5 * res_0) + 1.5) + 2 * tx
    // Levels >= 1 index `levels[l]` at `res_l` (`floor` binning):
    //   floor((r + (tx + 0.5) * res_l) / res_l) = floor(r / res_l + 0.5) + tx
    let (inv_res, bias) = if level == 0 {
        (2.0 / res_level, 1.5)
    } else {
        (1.0 / res_level, 0.5)
    };

    scratch_packed.clear();
    scratch_fallback.clear();
    scratch_packed.reserve(src_pts.len());
    let mut all_packed = true;
    for &p in src_pts {
        let rp = mat3_vec(&rot, p);
        let ix = (rp[0] * inv_res + bias).floor() as i64;
        let iy = (rp[1] * inv_res + bias).floor() as i64;
        let iz = (rp[2] * inv_res + bias).floor() as i64;
        if all_packed {
            if let Some(k) = pack_voxel_key(ix, iy, iz) {
                scratch_packed.push(k);
                continue;
            }
            all_packed = false;
            scratch_fallback.reserve(src_pts.len());
            for &pk in scratch_packed.iter() {
                scratch_fallback.push(unpack_voxel_key(pk));
            }
            scratch_packed.clear();
        }
        scratch_fallback.push([ix, iy, iz]);
    }

    let init_cap = if level == 0 { src_pts.len() } else { 64 };
    let mut collapsed = Vec::with_capacity(init_cap);
    let mut max_weight = 1u32;
    if all_packed {
        scratch_packed.sort_unstable();
        let mut iter = scratch_packed.iter();
        if let Some(&first) = iter.next() {
            let mut cur = first;
            let mut weight = 1u32;
            for &next in iter {
                if next == cur {
                    weight += 1;
                } else {
                    max_weight = max_weight.max(weight);
                    let [x, y, z] = unpack_voxel_key(cur);
                    collapsed.push(WeightedVoxel {
                        x: x as i32,
                        y: y as i32,
                        z: z as i32,
                        weight,
                    });
                    cur = next;
                    weight = 1;
                }
            }
            max_weight = max_weight.max(weight);
            let [x, y, z] = unpack_voxel_key(cur);
            collapsed.push(WeightedVoxel {
                x: x as i32,
                y: y as i32,
                z: z as i32,
                weight,
            });
        }
    } else {
        scratch_fallback.sort_unstable();
        let mut iter = scratch_fallback.iter();
        if let Some(&first) = iter.next() {
            let mut cur = first;
            let mut weight = 1u32;
            for &next in iter {
                if next == cur {
                    weight += 1;
                } else {
                    max_weight = max_weight.max(weight);
                    collapsed.push(WeightedVoxel {
                        x: cur[0].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                        y: cur[1].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                        z: cur[2].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                        weight,
                    });
                    cur = next;
                    weight = 1;
                }
            }
            max_weight = max_weight.max(weight);
            collapsed.push(WeightedVoxel {
                x: cur[0].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                y: cur[1].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                z: cur[2].clamp(i32::MIN as i64, i32::MAX as i64) as i32,
                weight,
            });
        }
    }
    // Descending weight order accelerates early-abort pruning when duplicate weights exist.
    if max_weight > 1 {
        collapsed.sort_unstable_by(|a, b| b.weight.cmp(&a.weight));
    }
    collapsed
}

#[inline]
pub(super) fn score_weighted_voxels(
    grid: &VoxelGrid,
    voxels: &[WeightedVoxel],
    total_weight: u32,
    tx: i32,
    ty: i32,
    tz: i32,
    shift_scale: i64,
    min_needed: u32,
) -> u32 {
    if total_weight < min_needed {
        return 0;
    }
    let max_misses = total_weight - min_needed;
    let ox = (tx as i64) * shift_scale;
    let oy = (ty as i64) * shift_scale;
    let oz = (tz as i64) * shift_scale;
    let mut misses = 0u32;
    match grid {
        VoxelGrid::Dense(d) => {
            let rox = ox - d.min_x;
            let roy = oy - d.min_y;
            let roz = oz - d.min_z;
            let sx = d.sx;
            let sy = d.sy;
            let sz = d.sz;
            let bits = &d.bits;
            if d.words_per_z == 1 {
                for v in voxels {
                    let rx = (v.x as i64 + rox) as u64;
                    let ry = (v.y as i64 + roy) as u64;
                    let rz = (v.z as i64 + roz) as u64;
                    let hit = rx < sx
                        && ry < sy
                        && rz < sz
                        && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                    if !hit {
                        misses += v.weight;
                        if misses > max_misses {
                            return 0;
                        }
                    }
                }
            } else {
                let wpz = d.words_per_z;
                for v in voxels {
                    let rx = (v.x as i64 + rox) as u64;
                    let ry = (v.y as i64 + roy) as u64;
                    let rz = (v.z as i64 + roz) as u64;
                    let hit = rx < sx
                        && ry < sy
                        && rz < sz
                        && (((bits[(rx * sy + ry) as usize * wpz + (rz as usize >> 6)]
                            >> (rz & 63))
                            & 1)
                            != 0);
                    if !hit {
                        misses += v.weight;
                        if misses > max_misses {
                            return 0;
                        }
                    }
                }
            }
        }
        VoxelGrid::Sparse(s) => {
            for v in voxels {
                if !s.contains(v.x as i64 + ox, v.y as i64 + oy, v.z as i64 + oz) {
                    misses += v.weight;
                    if misses > max_misses {
                        return 0;
                    }
                }
            }
        }
    }
    total_weight - misses
}

/// Score two Z-adjacent children (`base_t[2]` and `base_t[2] + 1`) sharing `(base_t[0], base_t[1])`
/// with a single `u64` Z-column word load per voxel when `words_per_z == 1`.
#[inline]
pub(super) fn score_z_pair_dense_w1(
    d: &DenseBitGrid,
    voxels: &[WeightedVoxel],
    total_weight: u32,
    base_t: [i32; 3],
    shift_scale: i64,
    min_needed: u32,
) -> (u32, u32) {
    if total_weight < min_needed {
        return (0, 0);
    }
    let max_misses = total_weight - min_needed;
    let rox = (base_t[0] as i64) * shift_scale - d.min_x;
    let roy = (base_t[1] as i64) * shift_scale - d.min_y;
    let roz0 = (base_t[2] as i64) * shift_scale - d.min_z;
    let roz1 = roz0 + shift_scale;
    let sx = d.sx;
    let sy = d.sy;
    let sz = d.sz;
    let bits = &d.bits;

    let mut m0 = 0u32;
    let mut m1 = 0u32;
    for (idx, v) in voxels.iter().enumerate() {
        let rx = (v.x as i64 + rox) as u64;
        let ry = (v.y as i64 + roy) as u64;
        if rx < sx && ry < sy {
            let word = bits[(rx * sy + ry) as usize];
            let rz0 = (v.z as i64 + roz0) as u64;
            let rz1 = (v.z as i64 + roz1) as u64;
            if rz0 >= sz || ((word >> rz0) & 1) == 0 {
                m0 += v.weight;
            }
            if rz1 >= sz || ((word >> rz1) & 1) == 0 {
                m1 += v.weight;
            }
        } else {
            m0 += v.weight;
            m1 += v.weight;
        }
        if m0 > max_misses {
            if m1 > max_misses {
                return (0, 0);
            }
            // Only child 1 remains alive; finish it without checking child 0.
            for v2 in &voxels[idx + 1..] {
                let rx = (v2.x as i64 + rox) as u64;
                let ry = (v2.y as i64 + roy) as u64;
                let rz = (v2.z as i64 + roz1) as u64;
                let hit = rx < sx
                    && ry < sy
                    && rz < sz
                    && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                if !hit {
                    m1 += v2.weight;
                    if m1 > max_misses {
                        return (0, 0);
                    }
                }
            }
            return (0, total_weight - m1);
        }
        if m1 > max_misses {
            // Only child 0 remains alive; finish it without checking child 1.
            for v2 in &voxels[idx + 1..] {
                let rx = (v2.x as i64 + rox) as u64;
                let ry = (v2.y as i64 + roy) as u64;
                let rz = (v2.z as i64 + roz0) as u64;
                let hit = rx < sx
                    && ry < sy
                    && rz < sz
                    && (((bits[(rx * sy + ry) as usize] >> rz) & 1) != 0);
                if !hit {
                    m0 += v2.weight;
                    if m0 > max_misses {
                        return (0, 0);
                    }
                }
            }
            return (total_weight - m0, 0);
        }
    }
    (total_weight - m0, total_weight - m1)
}

pub(super) fn expand_node(
    node: SearchNode,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache,
    queue: &mut BinaryHeap<SearchNode>,
    local_best: &mut Option<SearchNode>,
) {
    let child_level = (node.level as usize) - 1;
    let ang = &ctx.ang_info[child_level];
    let grid = &ctx.pyramid.levels[child_level];
    let res = ctx.pyramid.resolutions[child_level];
    let shift_scale = if child_level == 0 { 2 } else { 1 };

    let vmin = ctx.valid_min[child_level];
    let vmax = ctx.valid_max[child_level];
    let base_tx = node.tx.saturating_mul(2);
    let base_ty = node.ty.saturating_mul(2);
    let base_tz = node.tz.saturating_mul(2);

    // Collect valid XY columns and Z-pair mask overlapping the search bounding box.
    let z0_valid = base_tz >= vmin[2] && base_tz <= vmax[2];
    let z1_valid = (base_tz + 1) >= vmin[2] && (base_tz + 1) <= vmax[2];
    if !z0_valid && !z1_valid {
        return;
    }
    let mut xy_cols = [[0i32; 2]; 4];
    let mut n_xy = 0usize;
    for dx in 0..=1 {
        let cx = base_tx + dx;
        if cx < vmin[0] || cx > vmax[0] {
            continue;
        }
        for dy in 0..=1 {
            let cy_t = base_ty + dy;
            if cy_t < vmin[1] || cy_t > vmax[1] {
                continue;
            }
            xy_cols[n_xy] = [cx, cy_t];
            n_xy += 1;
        }
    }
    if n_xy == 0 {
        return;
    }

    let base_r = node.roll * ang.num_div[0];
    let base_p = node.pitch * ang.num_div[1];
    let base_y = node.yaw * ang.num_div[2];
    let dense_w1 = match grid {
        VoxelGrid::Dense(d) if d.words_per_z == 1 && z0_valid && z1_valid => Some(d),
        _ => None,
    };

    let mut record_child = |score: u32,
                            cx: i32,
                            cy_t: i32,
                            cz: i32,
                            cr: u32,
                            cp: u32,
                            cy: u32,
                            min_needed: &mut u32|
     -> bool {
        if score < *min_needed {
            return false;
        }
        let child = SearchNode {
            score,
            level: child_level as u8,
            tx: cx,
            ty: cy_t,
            tz: cz,
            roll: cr,
            pitch: cp,
            yaw: cy,
        };
        if child_level == 0 {
            // Raise the global pruning bound immediately upon hitting a better leaf.
            let prev = ctx.shared_best.fetch_max(score, AtomicOrdering::AcqRel);
            if score > prev {
                *local_best = Some(child);
            }
            *min_needed = ctx
                .shared_best
                .load(AtomicOrdering::Relaxed)
                .saturating_add(1);
            return node.score < *min_needed;
        }
        queue.push(child);
        false
    };

    for dr in 0..ang.num_div[0] {
        let cr = base_r + dr;
        for dp in 0..ang.num_div[1] {
            let cp = base_p + dp;
            for dy in 0..ang.num_div[2] {
                let cy = base_y + dy;
                let mut min_needed = ctx
                    .shared_best
                    .load(AtomicOrdering::Relaxed)
                    .saturating_add(1);
                if node.score < min_needed {
                    return;
                }
                let voxels = cache.get_or_build(child_level, (cr, cp, cy), ang, res, ctx.src_pts);
                if let Some(d) = dense_w1 {
                    for &[cx, cy_t] in &xy_cols[..n_xy] {
                        let (s0, s1) = score_z_pair_dense_w1(
                            d,
                            voxels,
                            ctx.total_weight,
                            [cx, cy_t, base_tz],
                            shift_scale,
                            min_needed,
                        );
                        if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed) {
                            return;
                        }
                        if record_child(s1, cx, cy_t, base_tz + 1, cr, cp, cy, &mut min_needed) {
                            return;
                        }
                    }
                } else {
                    for &[cx, cy_t] in &xy_cols[..n_xy] {
                        if z0_valid {
                            let s0 = score_weighted_voxels(
                                grid,
                                voxels,
                                ctx.total_weight,
                                cx,
                                cy_t,
                                base_tz,
                                shift_scale,
                                min_needed,
                            );
                            if record_child(s0, cx, cy_t, base_tz, cr, cp, cy, &mut min_needed) {
                                return;
                            }
                        }
                        if z1_valid {
                            let s1 = score_weighted_voxels(
                                grid,
                                voxels,
                                ctx.total_weight,
                                cx,
                                cy_t,
                                base_tz + 1,
                                shift_scale,
                                min_needed,
                            );
                            if record_child(
                                s1,
                                cx,
                                cy_t,
                                base_tz + 1,
                                cr,
                                cp,
                                cy,
                                &mut min_needed,
                            ) {
                                return;
                            }
                        }
                    }
                }
            }
        }
    }
}

#[inline]
pub(super) fn bump_progress(progress: Option<&AtomicU32>, permille: u32) {
    if let Some(p) = progress {
        p.fetch_max(permille.min(1000), AtomicOrdering::Relaxed);
    }
}

pub(super) struct BnbProgress<'a> {
    pub(super) progress: &'a AtomicU32,
    pub(super) worker_top: &'a [AtomicU32],
    pub(super) initial_gap: u32,
    pub(super) start: Instant,
    pub(super) timeout_ms: u64,
}

impl<'a> BnbProgress<'a> {
    #[inline]
    pub(super) fn update(&self, worker_idx: usize, top_score: u32, shared_best: u32) {
        self.worker_top[worker_idx].store(top_score, AtomicOrdering::Relaxed);
        let global_upper = self
            .worker_top
            .iter()
            .map(|slot| slot.load(AtomicOrdering::Relaxed))
            .max()
            .unwrap_or(0);
        let rem_gap = global_upper.saturating_sub(shared_best);
        let gap_frac = (1.0 - rem_gap as f64 / self.initial_gap as f64).clamp(0.0, 1.0);
        let time_frac = if self.timeout_ms > 0 {
            (self.start.elapsed().as_secs_f64() * 1e3 / self.timeout_ms as f64).clamp(0.0, 0.95)
        } else {
            0.0
        };
        let permille = 350 + (590.0 * gap_frac.max(time_frac)) as u32;
        self.progress
            .fetch_max(permille.min(940), AtomicOrdering::Relaxed);
    }

    #[inline]
    pub(super) fn finish_worker(&self, worker_idx: usize, shared_best: u32) {
        self.update(worker_idx, 0, shared_best);
    }
}

pub(super) fn run_bnb_worker(
    mut queue: BinaryHeap<SearchNode>,
    ctx: &SearchContext<'_>,
    cache: &mut RotationCache,
    bnb_progress: Option<(&BnbProgress<'_>, usize)>,
) -> Option<SearchNode> {
    let mut local_best: Option<SearchNode> = None;
    let mut pops = 0u32;

    while let Some(node) = queue.pop() {
        pops = pops.wrapping_add(1);
        let current_best = ctx.shared_best.load(AtomicOrdering::Relaxed);
        if (pops & POLL_MASK) == 0 {
            if let Some((bp, worker_idx)) = bnb_progress {
                bp.update(worker_idx, node.score, current_best);
            }
            if ctx.check_stop() {
                break;
            }
        }

        if node.score <= current_best {
            // Queue is a max-heap on `score`; no remaining node can beat `current_best`.
            break;
        }

        if node.level == 0 {
            let prev = ctx.shared_best.fetch_max(node.score, AtomicOrdering::AcqRel);
            if node.score > prev {
                local_best = Some(node);
            }
            if node.score >= ctx.total_weight {
                break;
            }
        } else {
            expand_node(node, ctx, cache, &mut queue, &mut local_best);
            if ctx.shared_best.load(AtomicOrdering::Relaxed) >= ctx.total_weight {
                break;
            }
        }
    }

    if let Some((bp, worker_idx)) = bnb_progress {
        bp.finish_worker(worker_idx, ctx.shared_best.load(AtomicOrdering::Relaxed));
    }

    local_best
}

pub(super) fn compute_angular_info(
    resolutions: &[f64],
    max_radius: f64,
    roll_pitch_margin: f64,
    yaw_min: f64,
    yaw_max: f64,
) -> Vec<LevelAngularInfo> {
    let num_levels = resolutions.len();
    let max_level = num_levels - 1;
    let safe_r_sq = (max_radius.max(1e-3)).powi(2);
    let mins = [-roll_pitch_margin, -roll_pitch_margin, yaw_min];
    let spans = [
        2.0 * roll_pitch_margin,
        2.0 * roll_pitch_margin,
        yaw_max - yaw_min,
    ];

    let mut info = vec![
        LevelAngularInfo {
            num_div: [1; 3],
            step: [0.0; 3],
            min_rpy: mins,
        };
        num_levels
    ];

    for level in (0..=max_level).rev() {
        // Hess/Aoki 3D-BBS level-dependent angular step: chord length `res_l` at `max_radius`.
        let res_l = resolutions[level];
        let ratio = ((res_l * res_l) / (2.0 * safe_r_sq)).min(1.99);
        let ori_res = (1.0 - ratio).clamp(-1.0, 1.0).acos().max(1e-3);

        let mut num_div = [1u32; 3];
        let mut step = [0.0f64; 3];
        for axis in 0..3 {
            let parent_span = if level == max_level {
                spans[axis]
            } else {
                info[level + 1].step[axis]
            };
            if parent_span <= 1e-12 || ori_res >= parent_span {
                num_div[axis] = 1;
                step[axis] = parent_span;
            } else {
                let d = (parent_span / ori_res).ceil().clamp(1.0, 100_000.0) as u32;
                num_div[axis] = d;
                step[axis] = parent_span / (d as f64);
            }
        }
        info[level] = LevelAngularInfo {
            num_div,
            step,
            min_rpy: mins,
        };
    }

    info
}

pub(super) fn filter_and_level_scan(
    scan_points: &[[f64; 3]],
    config: &Bbs3dConfig,
    body_to_level: &[[f64; 3]; 3],
) -> Vec<[f64; 3]> {
    let use_range = config.source_max_range.is_finite() && config.source_max_range > 0.0;
    let max_range_sq = config.source_max_range * config.source_max_range;
    let use_voxel = config.source_voxel_size.is_finite() && config.source_voxel_size > 0.0;
    let inv_voxel = if use_voxel {
        1.0 / config.source_voxel_size
    } else {
        0.0
    };

    let mut out = Vec::with_capacity(scan_points.len().min(4096));
    let mut seen = if use_voxel {
        Some(FlatVoxelSet::with_capacity(scan_points.len().min(4096)))
    } else {
        None
    };

    for &p in scan_points {
        if !is_finite3(p) {
            continue;
        }
        if use_range {
            let r2 = p[0] * p[0] + p[1] * p[1] + p[2] * p[2];
            if r2 > max_range_sq {
                continue;
            }
        }
        let leveled = mat3_vec(body_to_level, p);
        if !is_finite3(leveled) {
            continue;
        }
        if let Some(ref mut set) = seen {
            let ix = (leveled[0] * inv_voxel).floor() as i64;
            let iy = (leveled[1] * inv_voxel).floor() as i64;
            let iz = (leveled[2] * inv_voxel).floor() as i64;
            if set.insert(ix, iy, iz) {
                out.push(leveled);
            }
        } else {
            out.push(leveled);
        }
    }
    out
}

/// Local sub-voxel polish around the winning level-0 leaf using `V_0` (primary) and
/// undilated `raw_half` (tie-breaker). Never lowers `V_0` score and averages tied optima
/// to eliminate grid quantization bias.
pub(super) fn polish_leaf_pose(
    pyramid: &PyramidData,
    src_pts: &[[f64; 3]],
    leaf: SearchNode,
    ang0: &LevelAngularInfo,
) -> ([f64; 3], [f64; 3], u32) {
    let res0 = pyramid.resolutions[0];
    let inv_half = 2.0 / res0;
    let v0 = &pyramid.levels[0];
    let raw_half = &pyramid.raw_half;

    let mut best_rpy = ang0.angles(leaf.roll, leaf.pitch, leaf.yaw);
    let base_t = [
        (leaf.tx as f64 + 0.5) * res0,
        (leaf.ty as f64 + 0.5) * res0,
        (leaf.tz as f64 + 0.5) * res0,
    ];

    let score_rot_t = |rot_pts: &[[f64; 3]], t: [f64; 3]| -> (u32, u32) {
        let mut s_v0 = 0u32;
        let mut s_raw = 0u32;
        for &rp in rot_pts {
            let ix = ((rp[0] + t[0]) * inv_half + 0.5).floor() as i64;
            let iy = ((rp[1] + t[1]) * inv_half + 0.5).floor() as i64;
            let iz = ((rp[2] + t[2]) * inv_half + 0.5).floor() as i64;
            if v0.contains(ix, iy, iz) {
                s_v0 += 1;
                if raw_half.contains(ix, iy, iz) {
                    s_raw += 1;
                }
            }
        }
        (s_v0, s_raw)
    };

    let rotate_pts = |rpy: [f64; 3]| -> Vec<[f64; 3]> {
        let r = rpy_to_rot(rpy[0], rpy[1], rpy[2]);
        src_pts.iter().map(|&p| mat3_vec(&r, p)).collect()
    };

    let mut rot_pts = rotate_pts(best_rpy);
    let mut best_key = score_rot_t(&rot_pts, base_t);
    let mut best_t = base_t;

    // Stage 1: 5x5x5 coarse translation sweep spanning +-0.70 * res_0.
    let stage1_step = 0.35 * res0;
    let mut tie_sum = best_t;
    let mut tie_count = 1u32;
    for dx in -2..=2 {
        for dy in -2..=2 {
            for dz in -2..=2 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = [
                    base_t[0] + dx as f64 * stage1_step,
                    base_t[1] + dy as f64 * stage1_step,
                    base_t[2] + dz as f64 * stage1_step,
                ];
                let sc = score_rot_t(&rot_pts, cand);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        tie_sum = cand;
                        tie_count = 1;
                    }
                    Ordering::Equal => {
                        tie_sum[0] += cand[0];
                        tie_sum[1] += cand[1];
                        tie_sum[2] += cand[2];
                        tie_count += 1;
                    }
                    Ordering::Less => {}
                }
            }
        }
    }
    let stage1_t = [
        tie_sum[0] / tie_count as f64,
        tie_sum[1] / tie_count as f64,
        tie_sum[2] / tie_count as f64,
    ];
    let stage1_sc = score_rot_t(&rot_pts, stage1_t);
    if stage1_sc >= best_key {
        best_key = stage1_sc;
        best_t = stage1_t;
    } else if tie_count == 1 {
        best_t = stage1_t;
    }

    // Stage 2: small yaw polish (+-0.5 * step_yaw) around refined translation.
    if ang0.step[2] > 1e-6 {
        let base_yaw = best_rpy[2];
        for &k in &[-0.5, -0.25, 0.25, 0.5] {
            let cand_rpy = [best_rpy[0], best_rpy[1], base_yaw + k * ang0.step[2]];
            let cand_pts = rotate_pts(cand_rpy);
            let sc = score_rot_t(&cand_pts, best_t);
            if sc > best_key {
                best_key = sc;
                best_rpy = cand_rpy;
                rot_pts = cand_pts;
            }
        }
    }

    // Stage 3: 3x3x3 fine translation sweep (+-0.15 * res_0), averaging exact ties.
    let stage3_step = 0.15 * res0;
    let center_t = best_t;
    let mut fine_sum = center_t;
    let mut fine_count = 1u32;
    for dx in -1..=1 {
        for dy in -1..=1 {
            for dz in -1..=1 {
                if dx == 0 && dy == 0 && dz == 0 {
                    continue;
                }
                let cand = [
                    center_t[0] + dx as f64 * stage3_step,
                    center_t[1] + dy as f64 * stage3_step,
                    center_t[2] + dz as f64 * stage3_step,
                ];
                let sc = score_rot_t(&rot_pts, cand);
                match sc.cmp(&best_key) {
                    Ordering::Greater => {
                        best_key = sc;
                        fine_sum = cand;
                        fine_count = 1;
                    }
                    Ordering::Equal => {
                        fine_sum[0] += cand[0];
                        fine_sum[1] += cand[1];
                        fine_sum[2] += cand[2];
                        fine_count += 1;
                    }
                    Ordering::Less => {}
                }
            }
        }
    }
    let avg_fine = [
        fine_sum[0] / fine_count as f64,
        fine_sum[1] / fine_count as f64,
        fine_sum[2] / fine_count as f64,
    ];
    let avg_sc = score_rot_t(&rot_pts, avg_fine);
    if avg_sc.0 >= best_key.0 {
        best_t = avg_fine;
        best_key.0 = avg_sc.0;
    } else if fine_count == 1 {
        best_t = avg_fine;
    }

    (best_t, best_rpy, best_key.0.max(leaf.score))
}
