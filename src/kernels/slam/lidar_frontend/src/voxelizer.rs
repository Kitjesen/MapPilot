//! Scale-aware spatial-hash voxel downsampler, centroid voxel filter, and
//! power-law adaptive voxel size controller.

use std::cell::RefCell;
use std::collections::VecDeque;

use crate::deskew::LtSlamPoint;

pub const MIN_LEAF_SIZE: f64 = 0.02;
pub const MAX_LEAF_SIZE: f64 = 1.0;
pub const DEFAULT_SCAN_PERIOD: f64 = 0.1;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamScaleVoxelConfig {
    pub initial_leaf: f64,
    pub window_size: i32,
    pub setpoint_exponent: i32,
    pub scale_threshold: f64,
    pub min_points: f64,
    pub max_points: f64,
    pub error_sensitivity: f64,
    pub error_rate_sensitivity: f64,
    pub p_gain_min: f64,
    pub p_gain_max: f64,
    pub d_gain_min: f64,
    pub d_gain_max: f64,
}

impl Default for LtSlamScaleVoxelConfig {
    fn default() -> Self {
        Self {
            initial_leaf: 0.1,
            window_size: 5,
            setpoint_exponent: 2,
            scale_threshold: 30.0,
            min_points: 1000.0,
            max_points: 4000.0,
            error_sensitivity: 0.1,
            error_rate_sensitivity: 0.2,
            p_gain_min: 5.0e-6,
            p_gain_max: 5.0e-5,
            d_gain_min: 5.0e-8,
            d_gain_max: 5.0e-7,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamScaleVoxelStats {
    pub leaf_size: f64,
    pub median_range: f64,
    pub scale_indicator: f64,
    pub setpoint: f64,
    pub tracking_error: f64,
    pub mapping_count: usize,
    pub estimation_count: usize,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamAdaptiveVoxelConfig {
    pub target_points: f64,
    pub alpha: f64,
    pub min_voxel: f64,
    pub max_voxel: f64,
}

impl Default for LtSlamAdaptiveVoxelConfig {
    fn default() -> Self {
        Self {
            target_points: 2500.0,
            alpha: 1.5,
            min_voxel: 0.02,
            max_voxel: 0.8,
        }
    }
}

#[inline]
pub fn voxel_hash(x: i64, y: i64, z: i64) -> u64 {
    // High-avalanche 64-bit spatial hash with zero clustering on axis-aligned scans.
    let mut h = (x as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= (y as u64)
        .wrapping_mul(0xBF58_476D_1CE4_E5B9)
        .wrapping_add(h << 6)
        .wrapping_add(h >> 2);
    h ^= (z as u64)
        .wrapping_mul(0x94D0_49BB_1331_11EB)
        .wrapping_add(h << 6)
        .wrapping_add(h >> 2);
    h ^ (h >> 31)
}

/// Pack 3D voxel coordinates in `[-1_048_576, 1_048_575]` (`±21 km` at `2 cm` leaf) into a non-zero `u64`.
#[inline]
fn pack_fast_voxel_key(x: i64, y: i64, z: i64) -> Option<u64> {
    const BIAS: i64 = 1 << 20;
    const LIMIT: i64 = 1 << 21;
    let bx = x.wrapping_add(BIAS);
    let by = y.wrapping_add(BIAS);
    let bz = z.wrapping_add(BIAS);
    if (bx | by | bz) >= 0 && bx < LIMIT && by < LIMIT && bz < LIMIT {
        // Set bit 63 so packed keys are strictly non-zero (`0` marks an empty slot).
        Some((1u64 << 63) | ((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline(always)]
fn hash_packed_u64(k: u64) -> u64 {
    let h = k.wrapping_mul(0x517cc1b727220a95);
    h ^ (h >> 32)
}

/// Reusable zero-allocation open-addressing voxel set using compact 8-byte `u64` keys
/// (`0` = empty, bit 63 always set on valid keys) so a 64k-slot table fits in 512 KB L2 cache.
#[derive(Clone, Debug)]
struct FlatVoxelSet {
    slots: Vec<u64>,
    mask: usize,
    shift: u32,
    overflow_keys: Vec<[i64; 3]>,
}

impl FlatVoxelSet {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            mask: 0,
            shift: 63,
            overflow_keys: Vec::new(),
        }
    }

    fn prepare(&mut self, max_entries: usize) {
        self.overflow_keys.clear();
        let needed = (max_entries.saturating_mul(2)).max(64).next_power_of_two();
        if self.slots.len() < needed {
            self.slots.clear();
            self.slots.resize(needed, 0);
        } else {
            self.slots[..needed].fill(0);
        }
        self.mask = needed - 1;
    }

    #[inline]
    fn insert_packed(&mut self, pk: u64) -> bool {
        let mut slot = (hash_packed_u64(pk) as usize) & self.mask;
        loop {
            let cur = self.slots[slot];
            if cur == 0 {
                self.slots[slot] = pk;
                return true;
            }
            if cur == pk {
                return false;
            }
            slot = (slot + 1) & self.mask;
        }
    }

    #[inline(always)]
    fn insert(&mut self, key: [i64; 3]) -> bool {
        if let Some(pk) = pack_fast_voxel_key(key[0], key[1], key[2]) {
            return self.insert_packed(pk);
        }
        if self.overflow_keys.contains(&key) {
            false
        } else {
            self.overflow_keys.push(key);
            true
        }
    }
}

/// Order-preserving IEEE-754 `f32` -> `u32` key matching `curvature_cmp` (normalizing `-0.0` to `+0.0`).
#[inline(always)]
fn f32_sortable_u32(v: f32) -> u32 {
    let nv = if v == 0.0 { 0.0_f32 } else { v };
    let bits = nv.to_bits();
    let mask = ((bits as i32) >> 31) as u32;
    bits ^ (mask | 0x8000_0000)
}

#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

pub struct ScaleAwareVoxelizer {
    cfg: LtSlamScaleVoxelConfig,
    initial_leaf: f64,
    leaf_size: f64,
    median_window: VecDeque<f64>,
    previous_error: f64,
    previous_scan_time: f64,
    have_previous_scan: bool,
    voxel_set: FlatVoxelSet,
    finite_indices: Vec<u32>,
    probe_ranges: Vec<f64>,
    mapping_pairs: Vec<(f32, u32)>,
    mapping_scratch: Vec<u32>,
    sort_keys: Vec<(u64, u64)>,
    estimation_scratch: Vec<u32>,
    map_idx_scratch: Vec<u32>,
    est_idx_scratch: Vec<u32>,
}

impl ScaleAwareVoxelizer {
    pub fn new(cfg: LtSlamScaleVoxelConfig) -> Option<Self> {
        if !cfg.initial_leaf.is_finite()
            || !cfg.scale_threshold.is_finite()
            || cfg.scale_threshold <= 0.0
            || !cfg.min_points.is_finite()
            || !cfg.max_points.is_finite()
        {
            return None;
        }
        let initial_leaf = cfg.initial_leaf.clamp(MIN_LEAF_SIZE, MAX_LEAF_SIZE);
        Some(Self {
            cfg,
            initial_leaf,
            leaf_size: initial_leaf,
            median_window: VecDeque::with_capacity(cfg.window_size.max(1) as usize + 1),
            previous_error: 0.0,
            previous_scan_time: 0.0,
            have_previous_scan: false,
            voxel_set: FlatVoxelSet::new(),
            finite_indices: Vec::new(),
            probe_ranges: Vec::new(),
            mapping_pairs: Vec::new(),
            mapping_scratch: Vec::new(),
            sort_keys: Vec::new(),
            estimation_scratch: Vec::new(),
            map_idx_scratch: Vec::new(),
            est_idx_scratch: Vec::new(),
        })
    }

    pub fn reset(&mut self) {
        self.leaf_size = self.initial_leaf;
        self.median_window.clear();
        self.previous_error = 0.0;
        self.previous_scan_time = 0.0;
        self.have_previous_scan = false;
    }

    pub fn configure(&mut self, cfg: LtSlamScaleVoxelConfig) -> bool {
        if !cfg.initial_leaf.is_finite()
            || !cfg.scale_threshold.is_finite()
            || cfg.scale_threshold <= 0.0
            || !cfg.min_points.is_finite()
            || !cfg.max_points.is_finite()
        {
            return false;
        }
        self.initial_leaf = cfg.initial_leaf.clamp(MIN_LEAF_SIZE, MAX_LEAF_SIZE);
        self.leaf_size = self.leaf_size.clamp(MIN_LEAF_SIZE, MAX_LEAF_SIZE);
        self.cfg = cfg;
        let win = self.cfg.window_size.max(1) as usize;
        while self.median_window.len() > win {
            self.median_window.pop_front();
        }
        true
    }

    pub fn leaf_size(&self) -> f64 {
        self.leaf_size
    }

    fn step_controller(
        &mut self,
        probe_count: usize,
        median_range: f64,
        scan_end_time: f64,
    ) -> (f64, f64, f64) {
        let win = self.cfg.window_size.max(1) as usize;
        self.median_window.push_back(median_range);
        while self.median_window.len() > win {
            self.median_window.pop_front();
        }
        let median_sum: f64 = self.median_window.iter().copied().sum();
        let scale_indicator = median_sum / (self.median_window.len() as f64);
        let scale = (scale_indicator / self.cfg.scale_threshold).clamp(0.0, 1.0);
        let setpoint = self.cfg.min_points
            + (self.cfg.max_points - self.cfg.min_points)
                * (1.0 - (1.0 - scale).powi(self.cfg.setpoint_exponent));

        let mut dt = if self.have_previous_scan {
            scan_end_time - self.previous_scan_time
        } else {
            DEFAULT_SCAN_PERIOD
        };
        if !(dt > 1.0e-9) || !dt.is_finite() {
            dt = DEFAULT_SCAN_PERIOD;
        }
        self.previous_scan_time = scan_end_time;
        self.have_previous_scan = true;

        let tracking_error = (probe_count as f64) - setpoint;
        let error_rate = (tracking_error - self.previous_error) / dt;
        let ratio = |val: f64, limit: f64| -> f64 {
            if limit > 1.0e-9 {
                val.abs().min(limit) / limit
            } else {
                0.0
            }
        };
        let p_gain = self.cfg.p_gain_min
            + (self.cfg.p_gain_max - self.cfg.p_gain_min)
                * (scale * ratio(tracking_error, setpoint * self.cfg.error_sensitivity)).sqrt();
        let d_gain = self.cfg.d_gain_min
            + (self.cfg.d_gain_max - self.cfg.d_gain_min)
                * (scale * ratio(error_rate, setpoint * self.cfg.error_rate_sensitivity / dt))
                    .sqrt();
        self.leaf_size = (self.leaf_size + p_gain * tracking_error + d_gain * error_rate)
            .clamp(MIN_LEAF_SIZE, MAX_LEAF_SIZE);
        self.previous_error = tracking_error;
        (scale_indicator, setpoint, tracking_error)
    }

    fn process_strided_core(
        &mut self,
        buf: &[f32],
        point_count: usize,
        stride_floats: usize,
        xyz_offset: usize,
        curvature_offset: usize,
        scan_end_time: f64,
        blind_distance: f64,
    ) -> Result<LtSlamScaleVoxelStats, &'static str> {
        if stride_floats < 4 || xyz_offset + 3 > stride_floats || curvature_offset >= stride_floats {
            return Err("invalid strided point layout");
        }
        let needed = point_count
            .checked_mul(stride_floats)
            .ok_or("point buffer size overflow")?;
        if buf.len() < needed {
            return Err("strided point buffer too small");
        }
        let blind = if blind_distance.is_finite() && blind_distance > 0.0 {
            blind_distance
        } else {
            0.0
        };
        let blind_sq = blind * blind;

        let mut stats = LtSlamScaleVoxelStats {
            leaf_size: self.leaf_size,
            ..Default::default()
        };

        // 1. Fused finite/blind filter + probe voxelization at current `leaf_size`.
        self.finite_indices.clear();
        self.finite_indices.reserve(point_count);
        let inv_probe_leaf = 1.0 / self.leaf_size;
        self.voxel_set.prepare(point_count);
        self.probe_ranges.clear();
        self.probe_ranges.reserve(point_count / 2);
        for i in 0..point_count {
            let base = i * stride_floats + xyz_offset;
            let x = buf[base] as f64;
            let y = buf[base + 1] as f64;
            let z = buf[base + 2] as f64;
            let r2 = x * x + y * y + z * z;
            if r2.is_finite() && r2 >= blind_sq {
                self.finite_indices.push(i as u32);
                let key = [
                    fast_floor_i64(x * inv_probe_leaf),
                    fast_floor_i64(y * inv_probe_leaf),
                    fast_floor_i64(z * inv_probe_leaf),
                ];
                if self.voxel_set.insert(key) {
                    self.probe_ranges.push(r2);
                }
            }
        }
        if self.finite_indices.is_empty() {
            self.mapping_scratch.clear();
            self.estimation_scratch.clear();
            return Ok(stats);
        }

        let probe_count = self.probe_ranges.len();
        let mid = probe_count / 2;
        let (_, &mut median_sq, _) = self
            .probe_ranges
            .select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let median_range = median_sq.sqrt();
        let (scale_indicator, setpoint, tracking_error) =
            self.step_controller(probe_count, median_range, scan_end_time);

        // 2. Dense mapping selection (`leaf_size * 0.5`), sorted by curvature via packed u64 keys.
        //    Also precomputes the coarse (`leaf_size`) packed voxel key `key >> 1` so Pass 3
        //    never randomly re-reads the strided input buffer in curvature-sorted order.
        let inv_est_leaf = 1.0 / self.leaf_size;
        let inv_map_leaf = 2.0 * inv_est_leaf;
        self.voxel_set.prepare(self.finite_indices.len());
        self.sort_keys.clear();
        for &idx in &self.finite_indices {
            let pt_base = (idx as usize) * stride_floats;
            let base = pt_base + xyz_offset;
            let kx = fast_floor_i64((buf[base] as f64) * inv_map_leaf);
            let ky = fast_floor_i64((buf[base + 1] as f64) * inv_map_leaf);
            let kz = fast_floor_i64((buf[base + 2] as f64) * inv_map_leaf);
            if self.voxel_set.insert([kx, ky, kz]) {
                let curv_key = f32_sortable_u32(buf[pt_base + curvature_offset]) as u64;
                let est_pk = pack_fast_voxel_key(kx >> 1, ky >> 1, kz >> 1).unwrap_or(0);
                self.sort_keys.push(((curv_key << 32) | (idx as u64), est_pk));
            }
        }
        self.sort_keys.sort_unstable_by_key(|&(k, _)| k);
        self.mapping_scratch.clear();
        self.mapping_scratch.reserve(self.sort_keys.len());

        // 3. Coarse estimation selection (`leaf_size`) directly from curvature-sorted `sort_keys`.
        self.voxel_set.prepare(self.sort_keys.len());
        self.estimation_scratch.clear();
        for &(packed, est_pk) in &self.sort_keys {
            let idx = packed as u32;
            self.mapping_scratch.push(idx);
            let inserted = if est_pk != 0 {
                self.voxel_set.insert_packed(est_pk)
            } else {
                let base = (idx as usize) * stride_floats + xyz_offset;
                self.voxel_set.insert([
                    fast_floor_i64((buf[base] as f64) * inv_est_leaf),
                    fast_floor_i64((buf[base + 1] as f64) * inv_est_leaf),
                    fast_floor_i64((buf[base + 2] as f64) * inv_est_leaf),
                ])
            };
            if inserted {
                self.estimation_scratch.push(idx);
            }
        }

        stats.leaf_size = self.leaf_size;
        stats.median_range = median_range;
        stats.scale_indicator = scale_indicator;
        stats.setpoint = setpoint;
        stats.tracking_error = tracking_error;
        stats.mapping_count = self.mapping_scratch.len();
        stats.estimation_count = self.estimation_scratch.len();
        Ok(stats)
    }

    pub fn process_strided_indices(
        &mut self,
        buf: &[f32],
        point_count: usize,
        stride_floats: usize,
        xyz_offset: usize,
        curvature_offset: usize,
        scan_end_time: f64,
        blind_distance: f64,
        mapping_out: &mut [u32],
        estimation_out: &mut [u32],
    ) -> Result<LtSlamScaleVoxelStats, &'static str> {
        let stats = self.process_strided_core(
            buf,
            point_count,
            stride_floats,
            xyz_offset,
            curvature_offset,
            scan_end_time,
            blind_distance,
        )?;
        if mapping_out.len() < stats.mapping_count || estimation_out.len() < stats.estimation_count {
            return Err("output index capacity too small");
        }
        mapping_out[..stats.mapping_count].copy_from_slice(&self.mapping_scratch);
        estimation_out[..stats.estimation_count].copy_from_slice(&self.estimation_scratch);
        Ok(stats)
    }

    pub fn process_points(
        &mut self,
        points: &[LtSlamPoint],
        scan_end_time: f64,
        blind_distance: f64,
        mapping_out: &mut [LtSlamPoint],
        estimation_out: &mut [LtSlamPoint],
    ) -> Result<LtSlamScaleVoxelStats, &'static str> {
        // `LtSlamPoint` is `#[repr(C)]` with 8 contiguous `f32`s (`xyz` at 0, `curvature` at 7).
        let float_slice = unsafe {
            std::slice::from_raw_parts(points.as_ptr() as *const f32, points.len() * 8)
        };
        let mut map_idx = std::mem::take(&mut self.map_idx_scratch);
        let mut est_idx = std::mem::take(&mut self.est_idx_scratch);
        map_idx.resize(points.len(), 0);
        est_idx.resize(points.len(), 0);
        let result = self.process_strided_indices(
            float_slice,
            points.len(),
            8,
            0,
            7,
            scan_end_time,
            blind_distance,
            &mut map_idx,
            &mut est_idx,
        );
        self.map_idx_scratch = map_idx;
        self.est_idx_scratch = est_idx;
        let stats = result?;
        if mapping_out.len() < stats.mapping_count || estimation_out.len() < stats.estimation_count {
            return Err("output point capacity too small");
        }
        for (dst, &idx) in mapping_out[..stats.mapping_count]
            .iter_mut()
            .zip(&self.map_idx_scratch[..stats.mapping_count])
        {
            *dst = points[idx as usize];
        }
        for (dst, &idx) in estimation_out[..stats.estimation_count]
            .iter_mut()
            .zip(&self.est_idx_scratch[..stats.estimation_count])
        {
            *dst = points[idx as usize];
        }
        Ok(stats)
    }
}

/// Sanitize `LtSlamAdaptiveVoxelConfig` and clamp `voxel` in-place, matching
/// `AdaptiveVoxelPController::clamp_state_()` verbatim.
#[inline]
pub fn adaptive_voxel_clamp(voxel: &mut f64, cfg: &mut LtSlamAdaptiveVoxelConfig) {
    if !(cfg.alpha > 0.0) || !cfg.alpha.is_finite() {
        cfg.alpha = 1.0;
    }
    if !(cfg.target_points > 0.0) || !cfg.target_points.is_finite() {
        cfg.target_points = 1.0;
    }
    if !(cfg.min_voxel > 0.0) || !cfg.min_voxel.is_finite() {
        cfg.min_voxel = 0.001;
    }
    if !cfg.max_voxel.is_finite() || cfg.max_voxel < cfg.min_voxel {
        cfg.max_voxel = cfg.min_voxel;
    }
    if !voxel.is_finite() {
        *voxel = cfg.min_voxel;
    } else {
        *voxel = (*voxel).clamp(cfg.min_voxel, cfg.max_voxel);
    }
}

/// Power-law adaptive voxel size update `v_{t+1} = clamp(v_t * (N_t / N_target)^(1/alpha))`.
#[inline]
pub fn adaptive_voxel_step(
    current_voxel: f64,
    n_points: usize,
    raw_cfg: &LtSlamAdaptiveVoxelConfig,
) -> f64 {
    let mut cfg = *raw_cfg;
    let mut voxel = current_voxel;
    adaptive_voxel_clamp(&mut voxel, &mut cfg);
    if !(raw_cfg.alpha > 0.0) || !(raw_cfg.target_points > 0.0) {
        return voxel;
    }
    let ratio = (n_points as f64) / cfg.target_points;
    let scale = ratio.powf(1.0 / cfg.alpha);
    voxel *= scale;
    voxel.clamp(cfg.min_voxel, cfg.max_voxel)
}

#[derive(Clone, Copy, Default)]
struct VoxelCentroidAccum {
    x: f64,
    y: f64,
    z: f64,
    intensity: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    curvature: f64,
    count: u32,
}

#[derive(Default)]
struct CentroidFilterScratch {
    packed_keys: Vec<u64>,
    indices: Vec<u32>,
    mask: usize,
    overflow: Vec<([i64; 3], u32)>,
    accums: Vec<VoxelCentroidAccum>,
}

impl CentroidFilterScratch {
    fn prepare(&mut self, point_count: usize) {
        self.overflow.clear();
        self.accums.clear();
        let needed = (point_count.saturating_mul(2)).max(64).next_power_of_two();
        if self.packed_keys.len() < needed {
            self.packed_keys.clear();
            self.packed_keys.resize(needed, 0);
            self.indices.resize(needed, 0);
        } else {
            self.packed_keys[..needed].fill(0);
        }
        self.mask = needed - 1;
    }
}

thread_local! {
    static CENTROID_FILTER_SCRATCH: RefCell<CentroidFilterScratch> =
        RefCell::new(CentroidFilterScratch::default());
}

/// Deterministic first-seen spatial-hash voxel centroid filter over a strided `f32` buffer,
/// matching `LidarPipeline::applyVoxelFilter` bit-for-bit.
#[allow(clippy::too_many_arguments)]
pub fn voxel_centroid_filter_strided(
    buf: &[f32],
    point_count: usize,
    stride_floats: usize,
    xyz_offset: usize,
    intensity_offset: usize,
    normal_offset: usize,
    curvature_offset: usize,
    leaf_size: f64,
    blind_distance: f64,
    out: &mut [LtSlamPoint],
) -> Result<usize, &'static str> {
    if stride_floats < 8
        || xyz_offset + 3 > stride_floats
        || intensity_offset >= stride_floats
        || normal_offset + 3 > stride_floats
        || curvature_offset >= stride_floats
    {
        return Err("invalid strided point layout");
    }
    let needed = point_count
        .checked_mul(stride_floats)
        .ok_or("point buffer size overflow")?;
    if buf.len() < needed {
        return Err("strided point buffer too small");
    }
    let blind = if blind_distance.is_finite() && blind_distance > 0.0 {
        blind_distance
    } else {
        0.0
    };
    let blind_sq = blind * blind;

    if point_count == 0 {
        return Ok(0);
    }

    // Non-positive or non-finite leaf retains finite non-blind points in order without downsampling.
    if !(leaf_size > 0.0) || !leaf_size.is_finite() {
        let mut written = 0usize;
        for i in 0..point_count {
            let base = i * stride_floats;
            let x = buf[base + xyz_offset] as f64;
            let y = buf[base + xyz_offset + 1] as f64;
            let z = buf[base + xyz_offset + 2] as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }
            if written >= out.len() {
                return Err("output capacity too small for filtered points");
            }
            out[written] = LtSlamPoint {
                x: buf[base + xyz_offset],
                y: buf[base + xyz_offset + 1],
                z: buf[base + xyz_offset + 2],
                intensity: buf[base + intensity_offset],
                normal_x: buf[base + normal_offset],
                normal_y: buf[base + normal_offset + 1],
                normal_z: buf[base + normal_offset + 2],
                curvature: buf[base + curvature_offset],
            };
            written += 1;
        }
        return Ok(written);
    }

    let inv_leaf = 1.0 / leaf_size;
    CENTROID_FILTER_SCRATCH.with(|cell| {
        let mut scratch = cell.borrow_mut();
        scratch.prepare(point_count);
        let mask = scratch.mask;
        let CentroidFilterScratch {
            ref mut packed_keys,
            ref mut indices,
            ref mut overflow,
            ref mut accums,
            ..
        } = *scratch;

        for i in 0..point_count {
            let base = i * stride_floats;
            let x = buf[base + xyz_offset] as f64;
            let y = buf[base + xyz_offset + 1] as f64;
            let z = buf[base + xyz_offset + 2] as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }

            let key = [
                fast_floor_i64(x * inv_leaf),
                fast_floor_i64(y * inv_leaf),
                fast_floor_i64(z * inv_leaf),
            ];
            let make_first = || VoxelCentroidAccum {
                x,
                y,
                z,
                intensity: buf[base + intensity_offset] as f64,
                nx: buf[base + normal_offset] as f64,
                ny: buf[base + normal_offset + 1] as f64,
                nz: buf[base + normal_offset + 2] as f64,
                curvature: buf[base + curvature_offset] as f64,
                count: 1,
            };
            let existing = if let Some(pk) = pack_fast_voxel_key(key[0], key[1], key[2]) {
                let mut slot = (hash_packed_u64(pk) as usize) & mask;
                loop {
                    let cur = packed_keys[slot];
                    if cur == 0 {
                        let new_idx = accums.len() as u32;
                        packed_keys[slot] = pk;
                        indices[slot] = new_idx;
                        accums.push(make_first());
                        break None;
                    }
                    if cur == pk {
                        break Some(indices[slot] as usize);
                    }
                    slot = (slot + 1) & mask;
                }
            } else if let Some(&(_, idx)) = overflow.iter().find(|&&(k, _)| k == key) {
                Some(idx as usize)
            } else {
                let new_idx = accums.len() as u32;
                overflow.push((key, new_idx));
                accums.push(make_first());
                None
            };

            if let Some(acc_idx) = existing {
                let acc = &mut accums[acc_idx];
                acc.x += x;
                acc.y += y;
                acc.z += z;
                acc.intensity += buf[base + intensity_offset] as f64;
                acc.nx += buf[base + normal_offset] as f64;
                acc.ny += buf[base + normal_offset + 1] as f64;
                acc.nz += buf[base + normal_offset + 2] as f64;
                acc.curvature += buf[base + curvature_offset] as f64;
                acc.count += 1;
            }
        }

        if out.len() < accums.len() {
            return Err("output capacity too small for downsampled voxels");
        }
        for (dst, acc) in out[..accums.len()].iter_mut().zip(accums.iter()) {
            if acc.count == 1 {
                *dst = LtSlamPoint {
                    x: acc.x as f32,
                    y: acc.y as f32,
                    z: acc.z as f32,
                    intensity: acc.intensity as f32,
                    normal_x: acc.nx as f32,
                    normal_y: acc.ny as f32,
                    normal_z: acc.nz as f32,
                    curvature: acc.curvature as f32,
                };
            } else {
                let inv_n = 1.0 / (acc.count as f64);
                *dst = LtSlamPoint {
                    x: (acc.x * inv_n) as f32,
                    y: (acc.y * inv_n) as f32,
                    z: (acc.z * inv_n) as f32,
                    intensity: (acc.intensity * inv_n) as f32,
                    normal_x: (acc.nx * inv_n) as f32,
                    normal_y: (acc.ny * inv_n) as f32,
                    normal_z: (acc.nz * inv_n) as f32,
                    curvature: (acc.curvature * inv_n) as f32,
                };
            }
        }
        Ok(accums.len())
    })
}

pub fn voxel_centroid_filter(
    points: &[LtSlamPoint],
    leaf_size: f64,
    blind_distance: f64,
    out: &mut [LtSlamPoint],
) -> Result<usize, &'static str> {
    let float_slice = unsafe {
        std::slice::from_raw_parts(points.as_ptr() as *const f32, points.len() * 8)
    };
    voxel_centroid_filter_strided(
        float_slice,
        points.len(),
        8,
        0,
        3,
        4,
        7,
        leaf_size,
        blind_distance,
        out,
    )
}
