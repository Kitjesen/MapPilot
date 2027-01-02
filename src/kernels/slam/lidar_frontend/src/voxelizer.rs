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

const GEN_SHIFT: u32 = 48;
const GEN_MASK: u64 = 0xFFFF_u64 << GEN_SHIFT;
const BIAS16: i32 = 32768;

#[inline(always)]
fn prefetch_t0<T>(ptr: *const T) {
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::x86_64::_mm_prefetch(ptr as *const i8, core::arch::x86_64::_MM_HINT_T0);
    }
    #[cfg(not(target_arch = "x86_64"))]
    let _ = ptr;
}

/// Pack 3D voxel coordinates in `[-32768, 32767]` (`±655 m` at `2 cm` leaf) into 48 bits.
#[inline(always)]
fn pack_key48_i32(kx: i32, ky: i32, kz: i32) -> u64 {
    let bx = (kx + BIAS16) as u64;
    let by = (ky + BIAS16) as u64;
    let bz = (kz + BIAS16) as u64;
    (bx << 32) | (by << 16) | bz
}

/// Fast guarded pure-SSE2 floor + non-saturating `i32` conversion + 48-bit key packing
/// (zero CRT `floor()` libm calls). Returns `None` for non-finite coordinates or
/// `|coord| >= 32767.0` (handled by `overflow_keys`).
#[inline(always)]
fn fast_floor_key48(xs: f64, ys: f64, zs: f64) -> Option<(u64, i32, i32, i32)> {
    if (xs.abs() < 32767.0) & (ys.abs() < 32767.0) & (zs.abs() < 32767.0) {
        // SAFETY: `xs, ys, zs` are finite and strictly within `(-32767.0, 32767.0)`,
        // so truncation to `i32` is exact and strictly within `[-32766, 32766]`.
        let (mut kx, mut ky, mut kz) = unsafe {
            (
                xs.to_int_unchecked::<i32>(),
                ys.to_int_unchecked::<i32>(),
                zs.to_int_unchecked::<i32>(),
            )
        };
        kx -= i32::from(xs < (kx as f64));
        ky -= i32::from(ys < (ky as f64));
        kz -= i32::from(zs < (kz as f64));
        Some((pack_key48_i32(kx, ky, kz), kx, ky, kz))
    } else {
        None
    }
}

/// Single-multiply Fibonacci top-bit hash for 48-bit packed `(bx, by, bz)` keys:
/// `bx` (bits 32..47), `by` (bits 16..31), and `bz` (bits 0..15) all avalanche into
/// the top `log2(cap)` bits in one `imul` + `shr`.
#[inline(always)]
fn hash48_slot(k48: u64, shift: u32) -> usize {
    (k48.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> shift) as usize
}

/// Reusable O(1)-clear generation-tagged open-addressing voxel set using compact 8-byte
/// `u64` entries `(gen: u16, bx: u16, by: u16, bz: u16)` with automatic dynamic sizing so
/// typical probe/estimation/mapping sets stay inside 128-256 KB L2 cache with zero per-pass `memset`.
#[derive(Clone, Debug)]
struct FlatVoxelSet {
    slots: Vec<u64>,
    cap: usize,
    grow_at: usize,
    shift: u32,
    gen: u16,
    gen_bits: u64,
    len: usize,
    overflow_keys: Vec<[i64; 3]>,
}

impl FlatVoxelSet {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            cap: 0,
            grow_at: 0,
            shift: 64,
            gen: 0,
            gen_bits: 0,
            len: 0,
            overflow_keys: Vec::new(),
        }
    }

    fn prepare(&mut self, expected_unique: usize) {
        self.overflow_keys.clear();
        let target = (expected_unique.saturating_mul(3) / 2)
            .max(64)
            .next_power_of_two();
        if self.slots.len() < target {
            self.slots.resize(target, 0);
        }
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            self.slots.fill(0);
            self.gen = 1;
        }
        self.gen_bits = (self.gen as u64) << GEN_SHIFT;
        self.cap = target;
        self.grow_at = (target * 2) / 3;
        self.shift = 64 - target.trailing_zeros();
        self.len = 0;
    }

    #[cold]
    fn grow(&mut self) {
        let old_cap = self.cap;
        let new_cap = (old_cap * 2).max(64);
        let new_mask = new_cap - 1;
        let new_shift = 64 - new_cap.trailing_zeros();
        let gen_bits = self.gen_bits;
        let mut new_slots = vec![0u64; new_cap];
        for &entry in &self.slots[..old_cap] {
            if (entry & GEN_MASK) == gen_bits {
                let k48 = entry & !GEN_MASK;
                let mut slot = hash48_slot(k48, new_shift);
                while new_slots[slot] != 0 {
                    slot = (slot + 1) & new_mask;
                }
                new_slots[slot] = entry;
            }
        }
        self.slots = new_slots;
        self.cap = new_cap;
        self.grow_at = (new_cap * 2) / 3;
        self.shift = new_shift;
    }

    #[inline(always)]
    fn prefetch_key48(&self, k48: u64) {
        let slots = &self.slots[..self.cap];
        let mask = slots.len() - 1;
        let slot = hash48_slot(k48, self.shift) & mask;
        prefetch_t0(unsafe { slots.as_ptr().add(slot) });
    }

    #[inline(always)]
    fn insert_key48(&mut self, k48: u64) -> bool {
        if self.len >= self.grow_at {
            self.grow();
        }
        let gen_bits = self.gen_bits;
        let tagged = gen_bits | k48;
        let slots = &mut self.slots[..self.cap];
        let mask = slots.len() - 1;
        let mut slot = hash48_slot(k48, self.shift) & mask;
        loop {
            let cur = slots[slot];
            if cur == tagged {
                return false;
            }
            if (cur & GEN_MASK) != gen_bits {
                slots[slot] = tagged;
                self.len += 1;
                return true;
            }
            slot = (slot + 1) & mask;
        }
    }

    #[inline(always)]
    fn insert_scaled(&mut self, xs: f64, ys: f64, zs: f64) -> (bool, Option<(i32, i32, i32)>) {
        if let Some((k48, kx, ky, kz)) = fast_floor_key48(xs, ys, zs) {
            (self.insert_key48(k48), Some((kx, ky, kz)))
        } else {
            let key = [fast_floor_i64(xs), fast_floor_i64(ys), fast_floor_i64(zs)];
            let ins = if self.overflow_keys.contains(&key) {
                false
            } else {
                self.overflow_keys.push(key);
                true
            };
            (ins, None)
        }
    }

    #[inline(always)]
    fn insert_overflow(&mut self, key: [i64; 3]) -> bool {
        if key[0] >= -32768
            && key[0] <= 32767
            && key[1] >= -32768
            && key[1] <= 32767
            && key[2] >= -32768
            && key[2] <= 32767
        {
            return self.insert_key48(pack_key48_i32(key[0] as i32, key[1] as i32, key[2] as i32));
        }
        if self.overflow_keys.contains(&key) {
            false
        } else {
            self.overflow_keys.push(key);
            true
        }
    }
}

#[derive(Clone, Copy)]
struct FinitePt {
    x: f32,
    y: f32,
    z: f32,
    idx: u32,
}

/// Stable 3-pass (11+11+10 bit) LSD radix sort on the upper 32-bit curvature key.
/// Because input elements are already strictly ordered by the lower 32-bit point index,
/// stability preserves tie-break order bit-for-bit with `sort_unstable_by_key(|&(k, _)| k)`.
fn radix_sort_curv_keys(
    keys: &mut Vec<(u64, u64)>,
    tmp: &mut Vec<(u64, u64)>,
    curv_diff_mask: u32,
) {
    let n = keys.len();
    if n < 256 {
        keys.sort_unstable_by_key(|&(k, _)| k);
        return;
    }
    let p0 = (curv_diff_mask & 0x7FF) != 0;
    let p1 = ((curv_diff_mask >> 11) & 0x7FF) != 0;
    let p2 = (curv_diff_mask >> 22) != 0;
    if !(p0 || p1 || p2) {
        return;
    }

    let mut h0 = [0u32; 2048];
    let mut h1 = [0u32; 2048];
    let mut h2 = [0u32; 1024];
    for &(k, _) in keys.iter() {
        let c = (k >> 32) as u32;
        if p0 {
            h0[(c & 0x7FF) as usize] += 1;
        }
        if p1 {
            h1[((c >> 11) & 0x7FF) as usize] += 1;
        }
        if p2 {
            h2[(c >> 22) as usize] += 1;
        }
    }

    tmp.resize(n, (0, 0));
    let mut in_tmp = false;

    let scatter = |src: &[(u64, u64)],
                   dst: &mut [(u64, u64)],
                   hist: &mut [u32],
                   shift: u32,
                   mask: u32| {
        let mut sum = 0u32;
        for c in hist.iter_mut() {
            let v = *c;
            *c = sum;
            sum += v;
        }
        for &item in src {
            let bucket = (((item.0 >> 32) as u32 >> shift) & mask) as usize;
            let pos = hist[bucket] as usize;
            hist[bucket] = (pos + 1) as u32;
            dst[pos] = item;
        }
    };

    if p0 {
        scatter(keys, tmp, &mut h0, 0, 0x7FF);
        in_tmp = true;
    }
    if p1 {
        if in_tmp {
            scatter(tmp, keys, &mut h1, 11, 0x7FF);
        } else {
            scatter(keys, tmp, &mut h1, 11, 0x7FF);
        }
        in_tmp = !in_tmp;
    }
    if p2 {
        if in_tmp {
            scatter(tmp, keys, &mut h2, 22, 0x3FF);
        } else {
            scatter(keys, tmp, &mut h2, 22, 0x3FF);
        }
        in_tmp = !in_tmp;
    }
    if in_tmp {
        std::mem::swap(keys, tmp);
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
    min_leaf: f64,
    max_leaf: f64,
    last_scale_indicator: f64,
    median_window: VecDeque<f64>,
    previous_error: f64,
    previous_scan_time: f64,
    have_previous_scan: bool,
    voxel_set: FlatVoxelSet,
    est_voxel_set: FlatVoxelSet,
    last_probe_count: usize,
    last_map_count: usize,
    last_est_count: usize,
    valid_bits: Vec<u64>,
    finite_pts: Vec<FinitePt>,
    probe_ranges: Vec<f64>,
    mapping_scratch: Vec<u32>,
    sort_keys: Vec<(u64, u64)>,
    sort_tmp: Vec<(u64, u64)>,
    estimation_scratch: Vec<u32>,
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
            min_leaf: MIN_LEAF_SIZE,
            max_leaf: MAX_LEAF_SIZE,
            last_scale_indicator: 0.0,
            median_window: VecDeque::with_capacity(cfg.window_size.max(1) as usize + 1),
            previous_error: 0.0,
            previous_scan_time: 0.0,
            have_previous_scan: false,
            voxel_set: FlatVoxelSet::new(),
            est_voxel_set: FlatVoxelSet::new(),
            last_probe_count: 0,
            last_map_count: 0,
            last_est_count: 0,
            valid_bits: Vec::new(),
            finite_pts: Vec::new(),
            probe_ranges: Vec::new(),
            mapping_scratch: Vec::new(),
            sort_keys: Vec::new(),
            sort_tmp: Vec::new(),
            estimation_scratch: Vec::new(),
        })
    }

    pub fn reset(&mut self) {
        self.leaf_size = self.initial_leaf.clamp(self.min_leaf, self.max_leaf);
        self.last_scale_indicator = 0.0;
        self.median_window.clear();
        self.previous_error = 0.0;
        self.previous_scan_time = 0.0;
        self.have_previous_scan = false;
    }

    pub fn set_leaf_bounds(&mut self, min_leaf: f64, max_leaf: f64) {
        if !min_leaf.is_finite() || !max_leaf.is_finite() {
            return;
        }
        let lo = min_leaf.clamp(MIN_LEAF_SIZE, MAX_LEAF_SIZE);
        let hi = max_leaf.clamp(lo, MAX_LEAF_SIZE);
        self.min_leaf = lo;
        self.max_leaf = hi;
        self.leaf_size = self.leaf_size.clamp(lo, hi);
    }

    pub fn last_scale_indicator(&self) -> f64 {
        self.last_scale_indicator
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
            .clamp(self.min_leaf, self.max_leaf);
        self.last_scale_indicator = scale_indicator;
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
        self.finite_pts.clear();
        self.finite_pts.reserve(point_count);
        let inv_probe_leaf = 1.0 / self.leaf_size;
        let est_probe = if self.last_probe_count > 0 {
            self.last_probe_count + (self.last_probe_count >> 2)
        } else {
            (point_count / 3).max(64)
        };
        self.voxel_set.prepare(est_probe);
        self.probe_ranges.clear();
        self.probe_ranges.reserve(est_probe);
        for i in 0..point_count {
            let base = i * stride_floats + xyz_offset;
            let xf = buf[base];
            let yf = buf[base + 1];
            let zf = buf[base + 2];
            let x = xf as f64;
            let y = yf as f64;
            let z = zf as f64;
            let r2 = x * x + y * y + z * z;
            if r2.is_finite() && r2 >= blind_sq {
                self.finite_pts.push(FinitePt {
                    x: xf,
                    y: yf,
                    z: zf,
                    idx: i as u32,
                });
                let (inserted, _) = self.voxel_set.insert_scaled(
                    x * inv_probe_leaf,
                    y * inv_probe_leaf,
                    z * inv_probe_leaf,
                );
                if inserted {
                    self.probe_ranges.push(r2);
                }
            }
        }
        if self.finite_pts.is_empty() {
            self.mapping_scratch.clear();
            self.estimation_scratch.clear();
            return Ok(stats);
        }

        let probe_count = self.probe_ranges.len();
        self.last_probe_count = probe_count;
        let mid = probe_count / 2;
        let (_, &mut median_sq, _) = self
            .probe_ranges
            .select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let median_range = median_sq.sqrt();
        let (scale_indicator, setpoint, tracking_error) =
            self.step_controller(probe_count, median_range, scan_end_time);

        // 2. Dense mapping selection (`leaf_size * 0.5`) fused with coarse estimation (`leaf_size`)
        //    on monotonic curvature streams; seamlessly falls back to radix sort if out-of-order.
        let inv_est_leaf = 1.0 / self.leaf_size;
        let inv_map_leaf = 2.0 * inv_est_leaf;
        let est_map = if self.last_map_count > 0 {
            self.last_map_count + (self.last_map_count >> 2)
        } else {
            (self.finite_pts.len() / 2).max(64)
        };
        let est_coarse = if self.last_est_count > 0 {
            self.last_est_count + (self.last_est_count >> 2)
        } else {
            probe_count.max(64)
        };
        self.voxel_set.prepare(est_map);
        self.est_voxel_set.prepare(est_coarse);
        self.mapping_scratch.clear();
        self.estimation_scratch.clear();
        self.mapping_scratch.reserve(est_map);
        self.estimation_scratch.reserve(est_coarse);

        let mut prev_curv = 0u32;
        let mut break_at: Option<(usize, u32, u64)> = None;
        for (fi, fp) in self.finite_pts.iter().enumerate() {
            let xs = (fp.x as f64) * inv_map_leaf;
            let ys = (fp.y as f64) * inv_map_leaf;
            let zs = (fp.z as f64) * inv_map_leaf;
            let (inserted, k_opt) = self.voxel_set.insert_scaled(xs, ys, zs);
            if inserted {
                let curv_u32 = f32_sortable_u32(buf[(fp.idx as usize) * stride_floats + curvature_offset]);
                if !self.mapping_scratch.is_empty() && curv_u32 < prev_curv {
                    let est_k = match k_opt {
                        Some((kx, ky, kz)) => (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1),
                        None => 0,
                    };
                    break_at = Some((fi, curv_u32, est_k));
                    break;
                }
                prev_curv = curv_u32;
                self.mapping_scratch.push(fp.idx);
                let est_ins = match k_opt {
                    Some((kx, ky, kz)) => self.est_voxel_set.insert_key48(pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)),
                    None => self.est_voxel_set.insert_overflow([
                        fast_floor_i64((fp.x as f64) * inv_est_leaf),
                        fast_floor_i64((fp.y as f64) * inv_est_leaf),
                        fast_floor_i64((fp.z as f64) * inv_est_leaf),
                    ]),
                };
                if est_ins {
                    self.estimation_scratch.push(fp.idx);
                }
            }
        }

        if let Some((fi_break, break_curv, break_est_k)) = break_at {
            // Cold path: non-monotonic curvature detected — reconstruct `sort_keys`, finish Pass 2,
            // radix-sort by curvature, and run Pass 3 identically.
            self.sort_keys.clear();
            self.sort_keys.reserve(self.mapping_scratch.len() + 64);
            let mut first_curv = 0u32;
            let mut curv_diff_mask = 0u32;
            for (k, &idx) in self.mapping_scratch.iter().enumerate() {
                let pt_base = (idx as usize) * stride_floats;
                let curv_u32 = f32_sortable_u32(buf[pt_base + curvature_offset]);
                if k == 0 {
                    first_curv = curv_u32;
                } else {
                    curv_diff_mask |= curv_u32 ^ first_curv;
                }
                let base = pt_base + xyz_offset;
                let est_k = if let Some((_, kx, ky, kz)) = fast_floor_key48(
                    (buf[base] as f64) * inv_map_leaf,
                    (buf[base + 1] as f64) * inv_map_leaf,
                    (buf[base + 2] as f64) * inv_map_leaf,
                ) {
                    (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)
                } else {
                    0
                };
                self.sort_keys.push((((curv_u32 as u64) << 32) | (idx as u64), est_k));
            }
            curv_diff_mask |= break_curv ^ first_curv;
            let break_idx = self.finite_pts[fi_break].idx;
            self.sort_keys
                .push((((break_curv as u64) << 32) | (break_idx as u64), break_est_k));
            for fp in &self.finite_pts[fi_break + 1..] {
                let (inserted, k_opt) = self.voxel_set.insert_scaled(
                    (fp.x as f64) * inv_map_leaf,
                    (fp.y as f64) * inv_map_leaf,
                    (fp.z as f64) * inv_map_leaf,
                );
                if inserted {
                    let curv_u32 = f32_sortable_u32(buf[(fp.idx as usize) * stride_floats + curvature_offset]);
                    curv_diff_mask |= curv_u32 ^ first_curv;
                    let est_k = match k_opt {
                        Some((kx, ky, kz)) => (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1),
                        None => 0,
                    };
                    self.sort_keys
                        .push((((curv_u32 as u64) << 32) | (fp.idx as u64), est_k));
                }
            }
            radix_sort_curv_keys(&mut self.sort_keys, &mut self.sort_tmp, curv_diff_mask);
            self.mapping_scratch.clear();
            self.mapping_scratch.reserve(self.sort_keys.len());
            self.est_voxel_set.prepare(self.sort_keys.len());
            self.estimation_scratch.clear();
            for &(packed, est_k) in &self.sort_keys {
                let idx = packed as u32;
                self.mapping_scratch.push(idx);
                let inserted = if est_k != 0 {
                    self.est_voxel_set.insert_key48(est_k & !GEN_MASK)
                } else {
                    let base = (idx as usize) * stride_floats + xyz_offset;
                    self.est_voxel_set.insert_overflow([
                        fast_floor_i64((buf[base] as f64) * inv_est_leaf),
                        fast_floor_i64((buf[base + 1] as f64) * inv_est_leaf),
                        fast_floor_i64((buf[base + 2] as f64) * inv_est_leaf),
                    ])
                };
                if inserted {
                    self.estimation_scratch.push(idx);
                }
            }
        }

        self.last_map_count = self.mapping_scratch.len();
        self.last_est_count = self.estimation_scratch.len();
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
        let point_count = points.len();
        if point_count == 0 {
            return Ok(stats);
        }

        // 1. Specialized zero-stride finite/blind filter + probe voxelization at `leaf_size`.
        //    Stores only a compact 1-bit validity mask (3.75 KB for 30k pts, L1-resident) instead of
        //    copying 480 KB of coordinates, and bypasses it completely when all points are valid.
        let inv_probe_leaf = 1.0 / self.leaf_size;
        let est_probe = if self.last_probe_count > 0 {
            self.last_probe_count + (self.last_probe_count >> 3)
        } else {
            (point_count / 3).max(64)
        };
        self.voxel_set.prepare(est_probe);
        self.probe_ranges.clear();
        self.probe_ranges.reserve(est_probe);
        let bit_words = (point_count + 63) >> 6;
        self.valid_bits.clear();
        self.valid_bits.resize(bit_words, 0);
        let mut valid_count = 0usize;
        // Process in 8-point micro-batches so all 8 random hash-table cache lines are prefetched
        // concurrently (MLP) before probing, hiding L2/L3 latency on Zen 5 / ARM cores.
        for (w_idx, chunk64) in points.chunks(64).enumerate() {
            let mut word = 0u64;
            let mut base_b = 0usize;
            let mut c8_iter = chunk64.chunks_exact(8);
            for grp in c8_iter.by_ref() {
                let mut k48s = [0u64; 8];
                let mut r2s = [0.0_f64; 8];
                let mut kind = [0u8; 8]; // 0 = invalid/blind, 1 = fast k48, 2 = overflow
                for j in 0..8 {
                    let pt = grp[j];
                    let x = pt.x as f64;
                    let y = pt.y as f64;
                    let z = pt.z as f64;
                    let r2 = x * x + y * y + z * z;
                    if r2.is_finite() && r2 >= blind_sq {
                        word |= 1u64 << (base_b + j);
                        valid_count += 1;
                        r2s[j] = r2;
                        if let Some((k48, _, _, _)) =
                            fast_floor_key48(x * inv_probe_leaf, y * inv_probe_leaf, z * inv_probe_leaf)
                        {
                            k48s[j] = k48;
                            kind[j] = 1;
                            self.voxel_set.prefetch_key48(k48);
                        } else {
                            kind[j] = 2;
                        }
                    }
                }
                for j in 0..8 {
                    match kind[j] {
                        1 => {
                            if self.voxel_set.insert_key48(k48s[j]) {
                                self.probe_ranges.push(r2s[j]);
                            }
                        }
                        2 => {
                            let pt = grp[j];
                            let ins = self.voxel_set.insert_overflow([
                                fast_floor_i64((pt.x as f64) * inv_probe_leaf),
                                fast_floor_i64((pt.y as f64) * inv_probe_leaf),
                                fast_floor_i64((pt.z as f64) * inv_probe_leaf),
                            ]);
                            if ins {
                                self.probe_ranges.push(r2s[j]);
                            }
                        }
                        _ => {}
                    }
                }
                base_b += 8;
            }
            for (j, pt) in c8_iter.remainder().iter().enumerate() {
                let x = pt.x as f64;
                let y = pt.y as f64;
                let z = pt.z as f64;
                let r2 = x * x + y * y + z * z;
                if r2.is_finite() && r2 >= blind_sq {
                    word |= 1u64 << (base_b + j);
                    valid_count += 1;
                    let (inserted, _) = self.voxel_set.insert_scaled(
                        x * inv_probe_leaf,
                        y * inv_probe_leaf,
                        z * inv_probe_leaf,
                    );
                    if inserted {
                        self.probe_ranges.push(r2);
                    }
                }
            }
            self.valid_bits[w_idx] = word;
        }
        if valid_count == 0 {
            return Ok(stats);
        }
        let all_valid = valid_count == point_count;

        let probe_count = self.probe_ranges.len();
        self.last_probe_count = probe_count;
        let mid = probe_count / 2;
        let (_, &mut median_sq, _) = self
            .probe_ranges
            .select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let median_range = median_sq.sqrt();
        let (scale_indicator, setpoint, tracking_error) =
            self.step_controller(probe_count, median_range, scan_end_time);

        // 2+3 fused: single sequential 8-point prefetched pass over `points` writing directly into
        // `mapping_out` and `estimation_out` while curvature stays monotonic; falls back to radix
        // sort if out-of-order.
        let inv_est_leaf = 1.0 / self.leaf_size;
        let inv_map_leaf = 2.0 * inv_est_leaf;
        let est_map = if self.last_map_count > 0 {
            self.last_map_count + (self.last_map_count >> 3)
        } else {
            (valid_count / 2).max(64)
        };
        let est_coarse = if self.last_est_count > 0 {
            self.last_est_count + (self.last_est_count >> 3)
        } else {
            probe_count.max(64)
        };
        self.voxel_set.prepare(est_map);
        self.est_voxel_set.prepare(est_coarse);
        self.mapping_scratch.clear();
        self.mapping_scratch.reserve(est_map);

        let mut m_cnt = 0usize;
        let mut e_cnt = 0usize;
        let map_cap = mapping_out.len();
        let est_cap = estimation_out.len();
        let mut prev_curv = 0u32;
        let mut break_at: Option<(usize, u32, u64)> = None;

        let mut idx_base = 0usize;
        let mut p8_iter = points.chunks_exact(8);
        'pass2_batch: for grp in p8_iter.by_ref() {
            let mut k_map = [0u64; 8];
            let mut coords = [(0i32, 0i32, 0i32); 8];
            let mut kind = [0u8; 8];
            for j in 0..8 {
                let i = idx_base + j;
                if !all_valid && ((self.valid_bits[i >> 6] >> (i & 63)) & 1) == 0 {
                    continue;
                }
                let pt = grp[j];
                if let Some((km, kx, ky, kz)) = fast_floor_key48(
                    (pt.x as f64) * inv_map_leaf,
                    (pt.y as f64) * inv_map_leaf,
                    (pt.z as f64) * inv_map_leaf,
                ) {
                    k_map[j] = km;
                    coords[j] = (kx, ky, kz);
                    kind[j] = 1;
                    self.voxel_set.prefetch_key48(km);
                } else {
                    kind[j] = 2;
                }
            }
            let mut ins_j = [0u8; 8];
            let mut ins_ke = [0u64; 8];
            let mut ins_n = 0usize;
            for j in 0..8 {
                let kj = kind[j];
                if kj == 0 {
                    continue;
                }
                let i = idx_base + j;
                let pt = grp[j];
                let inserted = if kj == 1 {
                    self.voxel_set.insert_key48(k_map[j])
                } else {
                    self.voxel_set.insert_overflow([
                        fast_floor_i64((pt.x as f64) * inv_map_leaf),
                        fast_floor_i64((pt.y as f64) * inv_map_leaf),
                        fast_floor_i64((pt.z as f64) * inv_map_leaf),
                    ])
                };
                if inserted {
                    let curv_u32 = f32_sortable_u32(pt.curvature);
                    let ke = if kj == 1 {
                        let (kx, ky, kz) = coords[j];
                        pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)
                    } else {
                        0
                    };
                    if m_cnt > 0 && curv_u32 < prev_curv {
                        let est_k = if kj == 1 { (1u64 << 63) | ke } else { 0 };
                        break_at = Some((i, curv_u32, est_k));
                        break 'pass2_batch;
                    }
                    prev_curv = curv_u32;
                    self.mapping_scratch.push(i as u32);
                    if m_cnt < map_cap {
                        mapping_out[m_cnt] = pt;
                    }
                    m_cnt += 1;
                    ins_j[ins_n] = j as u8;
                    ins_ke[ins_n] = ke;
                    ins_n += 1;
                    if kj == 1 {
                        self.est_voxel_set.prefetch_key48(ke);
                    }
                }
            }
            for t in 0..ins_n {
                let j = ins_j[t] as usize;
                let pt = grp[j];
                let est_ins = if kind[j] == 1 {
                    self.est_voxel_set.insert_key48(ins_ke[t])
                } else {
                    self.est_voxel_set.insert_overflow([
                        fast_floor_i64((pt.x as f64) * inv_est_leaf),
                        fast_floor_i64((pt.y as f64) * inv_est_leaf),
                        fast_floor_i64((pt.z as f64) * inv_est_leaf),
                    ])
                };
                if est_ins {
                    if e_cnt < est_cap {
                        estimation_out[e_cnt] = pt;
                    }
                    e_cnt += 1;
                }
            }
            idx_base += 8;
        }
        if break_at.is_none() {
            for (j, &pt) in p8_iter.remainder().iter().enumerate() {
                let i = idx_base + j;
                if !all_valid && ((self.valid_bits[i >> 6] >> (i & 63)) & 1) == 0 {
                    continue;
                }
                let (inserted, k_opt) = self.voxel_set.insert_scaled(
                    (pt.x as f64) * inv_map_leaf,
                    (pt.y as f64) * inv_map_leaf,
                    (pt.z as f64) * inv_map_leaf,
                );
                if inserted {
                    let curv_u32 = f32_sortable_u32(pt.curvature);
                    if m_cnt > 0 && curv_u32 < prev_curv {
                        let est_k = match k_opt {
                            Some((kx, ky, kz)) => {
                                (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)
                            }
                            None => 0,
                        };
                        break_at = Some((i, curv_u32, est_k));
                        break;
                    }
                    prev_curv = curv_u32;
                    self.mapping_scratch.push(i as u32);
                    if m_cnt < map_cap {
                        mapping_out[m_cnt] = pt;
                    }
                    m_cnt += 1;

                    let est_ins = match k_opt {
                        Some((kx, ky, kz)) => self
                            .est_voxel_set
                            .insert_key48(pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)),
                        None => self.est_voxel_set.insert_overflow([
                            fast_floor_i64((pt.x as f64) * inv_est_leaf),
                            fast_floor_i64((pt.y as f64) * inv_est_leaf),
                            fast_floor_i64((pt.z as f64) * inv_est_leaf),
                        ]),
                    };
                    if est_ins {
                        if e_cnt < est_cap {
                            estimation_out[e_cnt] = pt;
                        }
                        e_cnt += 1;
                    }
                }
            }
        }

        if let Some((i_break, break_curv, break_est_k)) = break_at {
            self.sort_keys.clear();
            self.sort_keys.reserve(self.mapping_scratch.len() + 64);
            let mut first_curv = 0u32;
            let mut curv_diff_mask = 0u32;
            for (k, &idx) in self.mapping_scratch.iter().enumerate() {
                let pt = points[idx as usize];
                let curv_u32 = f32_sortable_u32(pt.curvature);
                if k == 0 {
                    first_curv = curv_u32;
                } else {
                    curv_diff_mask |= curv_u32 ^ first_curv;
                }
                let est_k = if let Some((_, kx, ky, kz)) = fast_floor_key48(
                    (pt.x as f64) * inv_map_leaf,
                    (pt.y as f64) * inv_map_leaf,
                    (pt.z as f64) * inv_map_leaf,
                ) {
                    (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)
                } else {
                    0
                };
                self.sort_keys
                    .push((((curv_u32 as u64) << 32) | (idx as u64), est_k));
            }
            curv_diff_mask |= break_curv ^ first_curv;
            self.sort_keys
                .push((((break_curv as u64) << 32) | (i_break as u64), break_est_k));
            for (i, &pt) in points.iter().enumerate().skip(i_break + 1) {
                if !all_valid && ((self.valid_bits[i >> 6] >> (i & 63)) & 1) == 0 {
                    continue;
                }
                let (inserted, k_opt) = self.voxel_set.insert_scaled(
                    (pt.x as f64) * inv_map_leaf,
                    (pt.y as f64) * inv_map_leaf,
                    (pt.z as f64) * inv_map_leaf,
                );
                if inserted {
                    let curv_u32 = f32_sortable_u32(pt.curvature);
                    curv_diff_mask |= curv_u32 ^ first_curv;
                    let est_k = match k_opt {
                        Some((kx, ky, kz)) => {
                            (1u64 << 63) | pack_key48_i32(kx >> 1, ky >> 1, kz >> 1)
                        }
                        None => 0,
                    };
                    self.sort_keys
                        .push((((curv_u32 as u64) << 32) | (i as u64), est_k));
                }
            }
            radix_sort_curv_keys(&mut self.sort_keys, &mut self.sort_tmp, curv_diff_mask);
            self.est_voxel_set.prepare(self.sort_keys.len());
            m_cnt = 0;
            e_cnt = 0;
            for &(packed, est_k) in &self.sort_keys {
                let idx = packed as u32;
                let pt = points[idx as usize];
                if m_cnt < map_cap {
                    mapping_out[m_cnt] = pt;
                }
                m_cnt += 1;
                let inserted = if est_k != 0 {
                    self.est_voxel_set.insert_key48(est_k & !GEN_MASK)
                } else {
                    self.est_voxel_set.insert_overflow([
                        fast_floor_i64((pt.x as f64) * inv_est_leaf),
                        fast_floor_i64((pt.y as f64) * inv_est_leaf),
                        fast_floor_i64((pt.z as f64) * inv_est_leaf),
                    ])
                };
                if inserted {
                    if e_cnt < est_cap {
                        estimation_out[e_cnt] = pt;
                    }
                    e_cnt += 1;
                }
            }
        }

        self.last_map_count = m_cnt;
        self.last_est_count = e_cnt;
        if map_cap < m_cnt || est_cap < e_cnt {
            return Err("output point capacity too small");
        }
        stats.leaf_size = self.leaf_size;
        stats.median_range = median_range;
        stats.scale_indicator = scale_indicator;
        stats.setpoint = setpoint;
        stats.tracking_error = tracking_error;
        stats.mapping_count = m_cnt;
        stats.estimation_count = e_cnt;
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

/// Lazy `f64` centroid accumulator allocated only for voxels receiving `>= 2` points.
/// Single-point voxels write directly to `out[out_idx]` with zero `f64` conversion or second pass.
#[derive(Clone, Copy, Default)]
struct MultiCentroidAccum {
    x: f64,
    y: f64,
    z: f64,
    intensity: f64,
    nx: f64,
    ny: f64,
    nz: f64,
    curvature: f64,
    out_idx: u32,
    count: u32,
}

// Compact single-word 8-byte centroid hash slot:
// - bit 63: occupied (1 = occupied, 0 = empty)
// - bits 21..63 (42 bits): biased 14-bit coords `(bx<<28)|(by<<14)|bz` for `[-8192, 8191]`
// - bit 20: is_multi (0 = single-point `out_idx`, 1 = `multi_idx`)
// - bits 0..20 (20 bits): index `< 1_048_576`
// Cuts a 65,536-slot table from 1024 KB to 512 KB (fits comfortably in 1 MB L2 cache)
// with a single 8-byte load per probe.
const C_OCC_BIT: u64 = 1u64 << 63;
const C_KEY_SHIFT: u32 = 21;
const C_KEY_OCC_MASK: u64 = !((1u64 << C_KEY_SHIFT) - 1);
const C_MULTI_BIT: u64 = 1u64 << 20;
const C_IDX_MASK: u64 = (1u64 << 20) - 1;
const C_MAX_IDX: usize = (1usize << 20) - 1;
const BIAS14: i32 = 8192;

#[inline(always)]
fn fast_floor_key42(xs: f64, ys: f64, zs: f64) -> Option<u64> {
    if (xs.abs() < 8191.0) & (ys.abs() < 8191.0) & (zs.abs() < 8191.0) {
        // SAFETY: `xs, ys, zs` are finite and strictly within `(-8191.0, 8191.0)`.
        let (mut kx, mut ky, mut kz) = unsafe {
            (
                xs.to_int_unchecked::<i32>(),
                ys.to_int_unchecked::<i32>(),
                zs.to_int_unchecked::<i32>(),
            )
        };
        kx -= i32::from(xs < (kx as f64));
        ky -= i32::from(ys < (ky as f64));
        kz -= i32::from(zs < (kz as f64));
        let bx = (kx + BIAS14) as u64;
        let by = (ky + BIAS14) as u64;
        let bz = (kz + BIAS14) as u64;
        Some((bx << 28) | (by << 14) | bz)
    } else {
        None
    }
}

#[inline(always)]
fn hash42_slot(k42: u64, shift: u32) -> usize {
    (k42.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> shift) as usize
}

#[derive(Default)]
struct CentroidFilterScratch {
    slots: Vec<u64>,
    cap: usize,
    grow_at: usize,
    shift: u32,
    len: usize,
    last_out_count: usize,
    overflow: Vec<([i64; 3], u32, u32)>,
    multi: Vec<MultiCentroidAccum>,
}

impl CentroidFilterScratch {
    fn prepare(&mut self, point_count: usize) {
        self.overflow.clear();
        self.multi.clear();
        let est = if self.last_out_count > 0 && self.last_out_count <= point_count {
            (self.last_out_count + (self.last_out_count >> 3)).min(point_count)
        } else {
            point_count
        };
        let target = (est.saturating_mul(3) / 2).max(64).next_power_of_two();
        if self.slots.len() < target {
            self.slots.resize(target, 0);
        }
        self.slots[..target].fill(0);
        self.cap = target;
        self.grow_at = (target * 2) / 3;
        self.shift = 64 - target.trailing_zeros();
        self.len = 0;
    }

    #[cold]
    fn grow(&mut self) {
        let old_cap = self.cap;
        let new_cap = (old_cap * 2).max(64);
        let new_mask = new_cap - 1;
        let new_shift = 64 - new_cap.trailing_zeros();
        let mut new_slots = vec![0u64; new_cap];
        for &entry in &self.slots[..old_cap] {
            if entry != 0 {
                let k42 = (entry & !C_OCC_BIT) >> C_KEY_SHIFT;
                let mut slot = hash42_slot(k42, new_shift);
                while new_slots[slot] != 0 {
                    slot = (slot + 1) & new_mask;
                }
                new_slots[slot] = entry;
            }
        }
        self.slots = new_slots;
        self.cap = new_cap;
        self.grow_at = (new_cap * 2) / 3;
        self.shift = new_shift;
    }

    #[inline(always)]
    fn prefetch_key42(&self, k42: u64) {
        let slots = &self.slots[..self.cap];
        let mask = slots.len() - 1;
        let slot = hash42_slot(k42, self.shift) & mask;
        prefetch_t0(unsafe { slots.as_ptr().add(slot) });
    }

    /// Inserts a new single-point entry (`Ok(true)`) or returns the existing slot index (`Ok(false)`).
    #[inline(always)]
    fn insert_or_get_slot(&mut self, k42: u64, n_out: usize) -> (usize, bool) {
        if self.len >= self.grow_at {
            self.grow();
        }
        let tagged = C_OCC_BIT | (k42 << C_KEY_SHIFT);
        let slots = &mut self.slots[..self.cap];
        let mask = slots.len() - 1;
        let mut slot = hash42_slot(k42, self.shift) & mask;
        loop {
            let cur = slots[slot];
            if cur == 0 {
                slots[slot] = tagged | (n_out as u64);
                self.len += 1;
                return (slot, true);
            }
            if (cur & C_KEY_OCC_MASK) == tagged {
                return (slot, false);
            }
            slot = (slot + 1) & mask;
        }
    }
}

thread_local! {
    static CENTROID_FILTER_SCRATCH: RefCell<CentroidFilterScratch> =
        RefCell::new(CentroidFilterScratch::default());
}

#[inline(always)]
fn accumulate_multi_packed(
    multi: &mut Vec<MultiCentroidAccum>,
    slot_word: &mut u64,
    out: &[LtSlamPoint],
    x: f64,
    y: f64,
    z: f64,
    intensity: f32,
    nx: f32,
    ny: f32,
    nz: f32,
    curvature: f32,
) {
    let w = *slot_word;
    let idx = (w & C_IDX_MASK) as usize;
    if (w & C_MULTI_BIT) == 0 {
        let first = out[idx];
        let m_idx = multi.len();
        multi.push(MultiCentroidAccum {
            x: (first.x as f64) + x,
            y: (first.y as f64) + y,
            z: (first.z as f64) + z,
            intensity: (first.intensity as f64) + (intensity as f64),
            nx: (first.normal_x as f64) + (nx as f64),
            ny: (first.normal_y as f64) + (ny as f64),
            nz: (first.normal_z as f64) + (nz as f64),
            curvature: (first.curvature as f64) + (curvature as f64),
            out_idx: idx as u32,
            count: 2,
        });
        *slot_word = (w & C_KEY_OCC_MASK) | C_MULTI_BIT | (m_idx as u64);
    } else {
        let acc = &mut multi[idx];
        acc.x += x;
        acc.y += y;
        acc.z += z;
        acc.intensity += intensity as f64;
        acc.nx += nx as f64;
        acc.ny += ny as f64;
        acc.nz += nz as f64;
        acc.curvature += curvature as f64;
        acc.count += 1;
    }
}

#[inline(always)]
fn accumulate_multi(
    multi: &mut Vec<MultiCentroidAccum>,
    multi_ref: &mut u32,
    out_idx: usize,
    out: &[LtSlamPoint],
    x: f64,
    y: f64,
    z: f64,
    intensity: f32,
    nx: f32,
    ny: f32,
    nz: f32,
    curvature: f32,
) {
    let r = *multi_ref;
    if r == 0 {
        let first = out[out_idx];
        let m_idx = multi.len();
        multi.push(MultiCentroidAccum {
            x: (first.x as f64) + x,
            y: (first.y as f64) + y,
            z: (first.z as f64) + z,
            intensity: (first.intensity as f64) + (intensity as f64),
            nx: (first.normal_x as f64) + (nx as f64),
            ny: (first.normal_y as f64) + (ny as f64),
            nz: (first.normal_z as f64) + (nz as f64),
            curvature: (first.curvature as f64) + (curvature as f64),
            out_idx: out_idx as u32,
            count: 2,
        });
        *multi_ref = (m_idx + 1) as u32;
    } else {
        let acc = &mut multi[(r - 1) as usize];
        acc.x += x;
        acc.y += y;
        acc.z += z;
        acc.intensity += intensity as f64;
        acc.nx += nx as f64;
        acc.ny += ny as f64;
        acc.nz += nz as f64;
        acc.curvature += curvature as f64;
        acc.count += 1;
    }
}

#[inline]
fn finalize_multi(multi: &[MultiCentroidAccum], out: &mut [LtSlamPoint]) {
    for acc in multi {
        let inv_n = 1.0 / (acc.count as f64);
        out[acc.out_idx as usize] = LtSlamPoint {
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
        for chunk in buf[..needed].chunks_exact(stride_floats) {
            let x = chunk[xyz_offset] as f64;
            let y = chunk[xyz_offset + 1] as f64;
            let z = chunk[xyz_offset + 2] as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }
            if written >= out.len() {
                return Err("output capacity too small for filtered points");
            }
            out[written] = LtSlamPoint {
                x: chunk[xyz_offset],
                y: chunk[xyz_offset + 1],
                z: chunk[xyz_offset + 2],
                intensity: chunk[intensity_offset],
                normal_x: chunk[normal_offset],
                normal_y: chunk[normal_offset + 1],
                normal_z: chunk[normal_offset + 2],
                curvature: chunk[curvature_offset],
            };
            written += 1;
        }
        return Ok(written);
    }

    let inv_leaf = 1.0 / leaf_size;
    CENTROID_FILTER_SCRATCH.with(|cell| {
        let mut scratch_guard = cell.borrow_mut();
        let scratch = &mut *scratch_guard;
        scratch.prepare(point_count);
        let out_cap = out.len();
        let mut n_out = 0usize;

        for i in 0..point_count {
            let base = i * stride_floats;
            let xf = buf[base + xyz_offset];
            let yf = buf[base + xyz_offset + 1];
            let zf = buf[base + xyz_offset + 2];
            let x = xf as f64;
            let y = yf as f64;
            let z = zf as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }
            let xs = x * inv_leaf;
            let ys = y * inv_leaf;
            let zs = z * inv_leaf;

            if n_out <= C_MAX_IDX && scratch.multi.len() < C_MAX_IDX {
                if let Some(k42) = fast_floor_key42(xs, ys, zs) {
                    let (slot, is_new) = scratch.insert_or_get_slot(k42, n_out);
                    if is_new {
                        if n_out >= out_cap {
                            return Err("output capacity too small for downsampled voxels");
                        }
                        out[n_out] = LtSlamPoint {
                            x: xf,
                            y: yf,
                            z: zf,
                            intensity: buf[base + intensity_offset],
                            normal_x: buf[base + normal_offset],
                            normal_y: buf[base + normal_offset + 1],
                            normal_z: buf[base + normal_offset + 2],
                            curvature: buf[base + curvature_offset],
                        };
                        n_out += 1;
                    } else {
                        accumulate_multi_packed(
                            &mut scratch.multi,
                            &mut scratch.slots[slot],
                            out,
                            x,
                            y,
                            z,
                            buf[base + intensity_offset],
                            buf[base + normal_offset],
                            buf[base + normal_offset + 1],
                            buf[base + normal_offset + 2],
                            buf[base + curvature_offset],
                        );
                    }
                    continue;
                }
            }
            let key = [fast_floor_i64(xs), fast_floor_i64(ys), fast_floor_i64(zs)];
            if let Some(entry) = scratch.overflow.iter_mut().find(|e| e.0 == key) {
                accumulate_multi(
                    &mut scratch.multi,
                    &mut entry.2,
                    entry.1 as usize,
                    out,
                    x,
                    y,
                    z,
                    buf[base + intensity_offset],
                    buf[base + normal_offset],
                    buf[base + normal_offset + 1],
                    buf[base + normal_offset + 2],
                    buf[base + curvature_offset],
                );
            } else {
                if n_out >= out_cap {
                    return Err("output capacity too small for downsampled voxels");
                }
                scratch.overflow.push((key, n_out as u32, 0));
                out[n_out] = LtSlamPoint {
                    x: xf,
                    y: yf,
                    z: zf,
                    intensity: buf[base + intensity_offset],
                    normal_x: buf[base + normal_offset],
                    normal_y: buf[base + normal_offset + 1],
                    normal_z: buf[base + normal_offset + 2],
                    curvature: buf[base + curvature_offset],
                };
                n_out += 1;
            }
        }

        scratch.last_out_count = n_out;
        finalize_multi(&scratch.multi, out);
        Ok(n_out)
    })
}

pub fn voxel_centroid_filter(
    points: &[LtSlamPoint],
    leaf_size: f64,
    blind_distance: f64,
    out: &mut [LtSlamPoint],
) -> Result<usize, &'static str> {
    let blind = if blind_distance.is_finite() && blind_distance > 0.0 {
        blind_distance
    } else {
        0.0
    };
    let blind_sq = blind * blind;

    if points.is_empty() {
        return Ok(0);
    }
    if !(leaf_size > 0.0) || !leaf_size.is_finite() {
        let mut written = 0usize;
        for &pt in points {
            let x = pt.x as f64;
            let y = pt.y as f64;
            let z = pt.z as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }
            if written >= out.len() {
                return Err("output capacity too small for filtered points");
            }
            out[written] = pt;
            written += 1;
        }
        return Ok(written);
    }

    let inv_leaf = 1.0 / leaf_size;
    CENTROID_FILTER_SCRATCH.with(|cell| {
        let mut scratch_guard = cell.borrow_mut();
        let scratch = &mut *scratch_guard;
        scratch.prepare(points.len());
        let out_cap = out.len();
        let mut n_out = 0usize;

        // 8-point batched hash prefetching over the compact 8-byte `u64` table (512 KB for 65k slots).
        let mut p8 = points.chunks_exact(8);
        for grp in p8.by_ref() {
            let mut keys = [0u64; 8];
            let mut kind = [0u8; 8];
            let can_fast = n_out + 8 <= C_MAX_IDX && scratch.multi.len() + 8 < C_MAX_IDX;
            for j in 0..8 {
                let pt = grp[j];
                let x = pt.x as f64;
                let y = pt.y as f64;
                let z = pt.z as f64;
                let r2 = x * x + y * y + z * z;
                if !r2.is_finite() || r2 < blind_sq {
                    continue;
                }
                if can_fast {
                    if let Some(k42) = fast_floor_key42(x * inv_leaf, y * inv_leaf, z * inv_leaf) {
                        keys[j] = k42;
                        kind[j] = 1;
                        scratch.prefetch_key42(k42);
                        continue;
                    }
                }
                kind[j] = 2;
            }
            for j in 0..8 {
                match kind[j] {
                    1 => {
                        let pt = grp[j];
                        let (slot, is_new) = scratch.insert_or_get_slot(keys[j], n_out);
                        if is_new {
                            if n_out >= out_cap {
                                return Err("output capacity too small for downsampled voxels");
                            }
                            out[n_out] = pt;
                            n_out += 1;
                        } else {
                            accumulate_multi_packed(
                                &mut scratch.multi,
                                &mut scratch.slots[slot],
                                out,
                                pt.x as f64,
                                pt.y as f64,
                                pt.z as f64,
                                pt.intensity,
                                pt.normal_x,
                                pt.normal_y,
                                pt.normal_z,
                                pt.curvature,
                            );
                        }
                    }
                    2 => {
                        let pt = grp[j];
                        let x = pt.x as f64;
                        let y = pt.y as f64;
                        let z = pt.z as f64;
                        let key = [
                            fast_floor_i64(x * inv_leaf),
                            fast_floor_i64(y * inv_leaf),
                            fast_floor_i64(z * inv_leaf),
                        ];
                        if let Some(entry) = scratch.overflow.iter_mut().find(|e| e.0 == key) {
                            accumulate_multi(
                                &mut scratch.multi,
                                &mut entry.2,
                                entry.1 as usize,
                                out,
                                x,
                                y,
                                z,
                                pt.intensity,
                                pt.normal_x,
                                pt.normal_y,
                                pt.normal_z,
                                pt.curvature,
                            );
                        } else {
                            if n_out >= out_cap {
                                return Err("output capacity too small for downsampled voxels");
                            }
                            scratch.overflow.push((key, n_out as u32, 0));
                            out[n_out] = pt;
                            n_out += 1;
                        }
                    }
                    _ => {}
                }
            }
        }
        for &pt in p8.remainder() {
            let x = pt.x as f64;
            let y = pt.y as f64;
            let z = pt.z as f64;
            let r2 = x * x + y * y + z * z;
            if !r2.is_finite() || r2 < blind_sq {
                continue;
            }
            let xs = x * inv_leaf;
            let ys = y * inv_leaf;
            let zs = z * inv_leaf;
            if n_out <= C_MAX_IDX && scratch.multi.len() < C_MAX_IDX {
                if let Some(k42) = fast_floor_key42(xs, ys, zs) {
                    let (slot, is_new) = scratch.insert_or_get_slot(k42, n_out);
                    if is_new {
                        if n_out >= out_cap {
                            return Err("output capacity too small for downsampled voxels");
                        }
                        out[n_out] = pt;
                        n_out += 1;
                    } else {
                        accumulate_multi_packed(
                            &mut scratch.multi,
                            &mut scratch.slots[slot],
                            out,
                            x,
                            y,
                            z,
                            pt.intensity,
                            pt.normal_x,
                            pt.normal_y,
                            pt.normal_z,
                            pt.curvature,
                        );
                    }
                    continue;
                }
            }
            let key = [fast_floor_i64(xs), fast_floor_i64(ys), fast_floor_i64(zs)];
            if let Some(entry) = scratch.overflow.iter_mut().find(|e| e.0 == key) {
                accumulate_multi(
                    &mut scratch.multi,
                    &mut entry.2,
                    entry.1 as usize,
                    out,
                    x,
                    y,
                    z,
                    pt.intensity,
                    pt.normal_x,
                    pt.normal_y,
                    pt.normal_z,
                    pt.curvature,
                );
            } else {
                if n_out >= out_cap {
                    return Err("output capacity too small for downsampled voxels");
                }
                scratch.overflow.push((key, n_out as u32, 0));
                out[n_out] = pt;
                n_out += 1;
            }
        }

        scratch.last_out_count = n_out;
        finalize_multi(&scratch.multi, out);
        Ok(n_out)
    })
}
