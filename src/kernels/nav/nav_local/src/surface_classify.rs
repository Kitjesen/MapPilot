//! 3D multi-level surface classification separating traversable support (`SUPPORT`)
//! from forbidden obstacle geometry (`FORBIDDEN_OBSTACLE`) on 3D LiDAR voxel maps.
//!
//! Operates in O(cells) with reusable scratch buffers and zero heap allocations
//! after warm-up. Preserves multiple distinct elevations at the same `(x, y)`.

use lingtu_nav_geom::scan_grid::{build_z_cols_u128, closest_bit_to, z_range_mask_u128};

#[derive(Clone, Copy, Debug)]
pub struct LocalSurfaceConfig {
    pub support_height_m: f64,
    pub headroom_m: f64,
    pub max_step_height_m: f64,
    pub min_tread_depth_m: f64,
    pub max_climb_pitch_rad: f64,
    pub max_occluded_bridge_m: f64,
}

impl Default for LocalSurfaceConfig {
    fn default() -> Self {
        Self {
            support_height_m: 0.39,
            headroom_m: 0.70,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.70,
            max_occluded_bridge_m: 0.56,
        }
    }
}

// Allows +/-1.5 cm real-LiDAR return spread on legal max-height stair steps (e.g. 25 cm).
const METRIC_STEP_TOL_M: f64 = 0.015;
// Physical underbody blind-spot radius (<= 0.30 m); never cantilever 0.65 m off cliffs.
const UNDERBODY_DISC_R_M: f64 = 0.28;

type VoxelZBoundsFn<'a> = &'a dyn Fn(usize, usize, usize) -> Option<(f32, f32)>;

#[derive(Clone, Copy)]
struct ColSpan {
    z: u16,
    bot: u16,
    next: i32,
}

#[derive(Clone, Copy, Default)]
struct BridgeLut {
    k_max: usize,
    flat_ok: [bool; 13],
    max_dz: [usize; 13],
}

#[derive(Default)]
pub struct LocalSurfaceClassifier {
    meas_cols: Vec<u128>,
    kf_cols: Vec<u128>,
    rf_cols: Vec<u128>,
    sup_cols: Vec<u128>,
    sup_top_cols: Vec<u128>,
    obs_cols: Vec<u128>,
    raw_top_cols: Vec<u128>,
    raw_thin_cols: Vec<u128>,
    raw_riser_cols: Vec<u128>,
    cand_any_cols: Vec<u128>,
    reached_cols: Vec<u128>,
    rejected_cols: Vec<u128>,
    rejected_touched: Vec<usize>,
    col_head: Vec<i32>,
    raw_col_head: Vec<i32>,
    raw_spans: Vec<ColSpan>,
    cand_spans: Vec<ColSpan>,
    bfs_queue: Vec<(u16, u16, u32)>,
    pinholes: Vec<(usize, u16)>,
}

const DIRS8: [(isize, isize); 8] = [
    (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1),
];

#[inline(always)]
fn z_mask(lo: usize, hi_incl: usize, sz: usize) -> u128 {
    if sz == 0 || lo >= sz || lo > hi_incl {
        0
    } else {
        z_range_mask_u128(lo, hi_incl.min(sz - 1))
    }
}

#[inline(always)]
fn below_z_mask(z: usize, span: usize, gap: usize, sz: usize) -> u128 {
    if z >= gap { z_mask(z.saturating_sub(span), z - gap, sz) } else { 0 }
}

#[inline(always)]
fn nearest_bit_u128(bits: u128, target: isize) -> Option<u16> {
    closest_bit_to(bits, target.clamp(0, 127) as usize, true).map(|b| b as u16)
}

#[inline(always)]
fn record_support(sup_cols: &mut [u128], sup_top_cols: &mut [u128], col: usize, bit_z: usize, top_z: usize) {
    sup_cols[col] |= 1u128 << bit_z;
    sup_top_cols[col] |= 1u128 << top_z;
}

#[inline(always)]
fn mark_reached(
    reached_cols: &mut [u128],
    bfs_queue: &mut Vec<(u16, u16, u32)>,
    col: usize,
    ix: isize,
    iy: isize,
    cidx: usize,
    cz: usize,
) {
    let bit = 1u128 << cz;
    if (reached_cols[col] & bit) == 0 {
        reached_cols[col] |= bit;
        bfs_queue.push((ix as u16, iy as u16, cidx as u32));
    }
}

fn pack_z_cols_to_bitmap(cols: &[u128], plane: usize, out: &mut [u8]) {
    for (col, &bits_init) in cols.iter().take(plane).enumerate() {
        let mut bits = bits_init;
        while bits != 0 {
            let iz = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let lin = iz * plane + col;
            out[lin >> 3] |= 1u8 << (lin & 7);
        }
    }
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn axis_span(
    cols: &[u128],
    sx: usize,
    sy: usize,
    ix: isize,
    iy: isize,
    ax: isize,
    ay: isize,
    limit: isize,
    mask: u128,
) -> isize {
    let mut cnt = 1isize;
    for sign in [-1_isize, 1] {
        for k in 1..limit {
            let (nx, ny) = (ix + ax * sign * k, iy + ay * sign * k);
            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize
                || (cols[(ny as usize) * sx + (nx as usize)] & mask) == 0
            {
                break;
            }
            cnt += 1;
            if cnt >= limit {
                return cnt;
            }
        }
    }
    cnt
}

#[inline]
#[allow(clippy::too_many_arguments)]
fn count_nb_box(
    cols: &[u128],
    sx: usize,
    sy: usize,
    ix: usize,
    iy: usize,
    r: usize,
    include_center: bool,
    mask: u128,
    stop_at: u8,
) -> u8 {
    if mask == 0 {
        return 0;
    }
    if r == 1 && ix > 0 && ix + 1 < sx && iy > 0 && iy + 1 < sy {
        let row = iy * sx;
        let (up, dn) = (row - sx, row + sx);
        return u8::from((cols[up + ix - 1] & mask) != 0)
            + u8::from((cols[up + ix] & mask) != 0)
            + u8::from((cols[up + ix + 1] & mask) != 0)
            + u8::from((cols[row + ix - 1] & mask) != 0)
            + u8::from(include_center && (cols[row + ix] & mask) != 0)
            + u8::from((cols[row + ix + 1] & mask) != 0)
            + u8::from((cols[dn + ix - 1] & mask) != 0)
            + u8::from((cols[dn + ix] & mask) != 0)
            + u8::from((cols[dn + ix + 1] & mask) != 0);
    }
    let mut cnt = 0u8;
    for ny in iy.saturating_sub(r)..=(iy + r).min(sy - 1) {
        let row = ny * sx;
        for nx in ix.saturating_sub(r)..=(ix + r).min(sx - 1) {
            if !include_center && nx == ix && ny == iy {
                continue;
            }
            if (cols[row + nx] & mask) != 0 {
                cnt += 1;
                if cnt >= stop_at {
                    return cnt;
                }
            }
        }
    }
    cnt
}

/// True when `(ix, iy, oz)` is part of a narrow overhead rail/beam (`< 3` cells wide in X or Y)
/// rather than a wide multi-level deck or floating stair tread.
#[inline]
fn is_narrow_overhead(
    meas_cols: &[u128],
    sx: usize,
    sy: usize,
    sz: usize,
    ix: usize,
    iy: usize,
    oz: usize,
) -> bool {
    let nb_mask = z_mask(oz.saturating_sub(1), oz + 1, sz);
    axis_span(meas_cols, sx, sy, ix as isize, iy as isize, 1, 0, 3, nb_mask) < 3
        || axis_span(meas_cols, sx, sy, ix as isize, iy as isize, 0, 1, 3, nb_mask) < 3
}

/// True for isolated 1-voxel mid-air speckles completely enclosed on all 6 orthogonal
/// faces by confirmed `known_free` air with at most 1 diagonal hit in the 26-neighborhood.
#[inline]
fn is_isolated_air_speckle(
    meas_cols: &[u128],
    kf_cols: &[u128],
    sx: usize,
    sy: usize,
    sz: usize,
    ix: usize,
    iy: usize,
    iz: usize,
) -> bool {
    if ix == 0 || ix + 1 >= sx || iy == 0 || iy + 1 >= sy || iz == 0 || iz + 1 >= sz {
        return false;
    }
    let col = iy * sx + ix;
    let bit = 1u128 << iz;
    let ud_mask = (1u128 << (iz - 1)) | (1u128 << (iz + 1));
    if (kf_cols[col] & ud_mask) != ud_mask || (meas_cols[col] & ud_mask) != 0 {
        return false;
    }
    for nb_col in [col - 1, col + 1, col - sx, col + sx] {
        if (kf_cols[nb_col] & bit) == 0 || (meas_cols[nb_col] & bit) != 0 {
            return false;
        }
    }
    let z3 = ud_mask | bit;
    let mut diag_hits = 0u32;
    for dy in [-1_isize, 0, 1] {
        let row = ((iy as isize + dy) as usize) * sx;
        for dx in [-1_isize, 0, 1] {
            if dx != 0 || dy != 0 {
                diag_hits += (meas_cols[row + (ix as isize + dx) as usize] & z3).count_ones();
                if diag_hits > 1 {
                    return false;
                }
            }
        }
    }
    true
}

impl LocalSurfaceClassifier {
    #[inline]
    pub fn sup_cols(&self) -> &[u128] {
        &self.sup_cols
    }

    #[inline]
    pub fn obs_cols(&self) -> &[u128] {
        &self.obs_cols
    }

    #[inline]
    pub fn kf_cols(&self) -> &[u128] {
        &self.kf_cols
    }

    fn pack_outputs(&self, ok: bool, plane: usize, req_bytes: usize, support_out: &mut [u8], obstacle_out: &mut [u8]) {
        if !support_out.is_empty() {
            support_out[..req_bytes].fill(0);
            if ok {
                pack_z_cols_to_bitmap(&self.sup_cols, plane, &mut support_out[..req_bytes]);
            }
        }
        if !obstacle_out.is_empty() {
            obstacle_out[..req_bytes].fill(0);
            if ok {
                pack_z_cols_to_bitmap(&self.obs_cols, plane, &mut obstacle_out[..req_bytes]);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn classify(
        &mut self,
        sx: usize,
        sy: usize,
        sz: usize,
        resolution_m: f64,
        aabb_min: [f64; 3],
        measured: &[u8],
        known_free: &[u8],
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        let plane = sx.saturating_mul(sy);
        let req_bytes = plane.saturating_mul(sz).div_ceil(8);
        if sx == 0 || sy == 0 || sz == 0 || sz > 128
            || !resolution_m.is_finite() || resolution_m <= 0.0
            || measured.len() < req_bytes
            || support_out.len() < req_bytes
            || obstacle_out.len() < req_bytes
        {
            return false;
        }
        build_z_cols_u128(measured, sx, sy, sz, &mut self.meas_cols);
        if known_free.len() >= req_bytes {
            build_z_cols_u128(known_free, sx, sy, sz, &mut self.kf_cols);
        } else {
            self.kf_cols.resize(plane, 0);
            self.kf_cols.fill(0);
        }
        self.rf_cols.resize(plane, 0);
        self.rf_cols[..plane].copy_from_slice(&self.kf_cols[..plane]);
        let ok = self.classify_internal(sx, sy, sz, resolution_m, aabb_min, robot_pos, cfg, None);
        self.pack_outputs(ok, plane, req_bytes, support_out, obstacle_out);
        ok
    }

    #[allow(clippy::too_many_arguments)]
    pub fn classify_with_prior_cols_z_rf(
        &mut self,
        sx: usize,
        sy: usize,
        sz: usize,
        resolution_m: f64,
        aabb_min: [f64; 3],
        meas_cols: &[u128],
        kf_cols: &[u128],
        rf_cols: &[u128],
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        _stair_route: Option<&[[f64; 3]]>,
        z_bounds_at: impl Fn(usize, usize, usize) -> Option<(f32, f32)>,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        let plane = sx.saturating_mul(sy);
        let req_bytes = plane.saturating_mul(sz).div_ceil(8);
        if sx == 0 || sy == 0 || sz == 0 || sz > 128
            || !resolution_m.is_finite() || resolution_m <= 0.0
            || meas_cols.len() < plane
            || (!support_out.is_empty() && support_out.len() < req_bytes)
            || (!obstacle_out.is_empty() && obstacle_out.len() < req_bytes)
        {
            return false;
        }
        self.meas_cols.resize(plane, 0);
        self.meas_cols[..plane].copy_from_slice(&meas_cols[..plane]);
        self.kf_cols.resize(plane, 0);
        if kf_cols.len() >= plane {
            self.kf_cols[..plane].copy_from_slice(&kf_cols[..plane]);
        } else {
            self.kf_cols[..plane].fill(0);
        }
        self.rf_cols.resize(plane, 0);
        if rf_cols.len() >= plane {
            for c in 0..plane {
                self.rf_cols[c] = rf_cols[c] | self.kf_cols[c];
            }
        } else {
            self.rf_cols[..plane].copy_from_slice(&self.kf_cols[..plane]);
        }
        let ok = self.classify_internal(
            sx, sy, sz, resolution_m, aabb_min, robot_pos, cfg, Some(&z_bounds_at),
        );
        self.pack_outputs(ok, plane, req_bytes, support_out, obstacle_out);
        ok
    }

    #[allow(clippy::too_many_arguments)]
    fn classify_internal(
        &mut self,
        sx: usize,
        sy: usize,
        sz: usize,
        resolution_m: f64,
        aabb_min: [f64; 3],
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        z_bounds_at: Option<VoxelZBoundsFn<'_>>,
    ) -> bool {
        let plane = sx * sy;
        let res = resolution_m.max(0.02);
        let headroom_cells = ((cfg.headroom_m / res).ceil() as usize).clamp(2, sz);
        // Bound riser quantization slack to +5 cm metric (0.30 m at 5 cm voxels, 0.32 m at 8 cm)
        // instead of +1 full voxel so 8 cm production voxels do not admit 40 cm vertical drops.
        let max_step_cells = ((cfg.max_step_height_m / res).ceil() as usize).max(1);
        let riser_tol_cells =
            (((cfg.max_step_height_m + 0.05) / res).ceil() as usize).max(max_step_cells);
        let step_limit_m = cfg.max_step_height_m + METRIC_STEP_TOL_M;
        let step_search_cells = if z_bounds_at.is_some() {
            max_step_cells.max(((step_limit_m / res).floor() as usize) + 1)
        } else {
            max_step_cells
        };
        // Keep voxel bands generous for quantized observations, but never authorize a
        // surface transition whose measured voxel-center height already exceeds the metric limit.
        let step_height_ok = |cells: usize| {
            (cells as f64) * res <= cfg.max_step_height_m + 1e-6
        };
        let metric_step_ok = |ux: usize, uy: usize, z1: usize, vx: usize, vy: usize, z2: usize| {
            let dz_abs = z2.abs_diff(z1);
            let Some(zb) = z_bounds_at else {
                return dz_abs <= max_step_cells && step_height_ok(dz_abs);
            };
            // Worst-case sub-voxel delta still <= step_limit_m: skip hit_bounds lookup.
            if ((dz_abs + 1) as f64) * res <= step_limit_m + 1e-6 {
                return true;
            }
            // Best-case sub-voxel delta still > step_limit_m: reject without lookup.
            if dz_abs > 0 && ((dz_abs - 1) as f64) * res > step_limit_m + 1e-6 {
                return false;
            }
            match (zb(ux, uy, z1), zb(vx, vy, z2)) {
                (Some((_, z1_max)), Some((_, z2_max))) => {
                    (z2_max as f64 - z1_max as f64).abs() <= step_limit_m
                }
                _ => dz_abs <= max_step_cells && step_height_ok(dz_abs),
            }
        };
        // Honor `cfg.max_occluded_bridge_m` directly (`<= 0` disables bridging), while keeping
        // flat floor ring speckles capped <= 0.50 m to reject open pits on level ground.
        let bridge_m = if cfg.max_occluded_bridge_m.is_finite() {
            cfg.max_occluded_bridge_m.max(0.0)
        } else {
            0.0
        };
        let stair_bridge_m = bridge_m + 1e-6;
        let flat_bridge_m = bridge_m.min(0.50) + 1e-6;
        let bridge_cells = if bridge_m > 0.0 {
            ((stair_bridge_m / res).floor() as isize).clamp(0, 12)
        } else {
            0
        };
        let max_tan = (cfg.max_climb_pitch_rad + 0.04).clamp(0.15, 1.30).tan();

        self.sup_cols.resize(plane, 0);
        self.sup_cols.fill(0);
        self.sup_top_cols.resize(plane, 0);
        self.sup_top_cols.fill(0);
        self.obs_cols.resize(plane, 0);
        self.raw_top_cols.resize(plane, 0);
        self.raw_thin_cols.resize(plane, 0);
        self.raw_riser_cols.resize(plane, 0);
        self.cand_any_cols.resize(plane, 0);
        self.reached_cols.resize(plane, 0);
        self.reached_cols.fill(0);
        self.rejected_cols.resize(plane, 0);
        for &c in &self.rejected_touched {
            if c < plane {
                self.rejected_cols[c] = 0;
            }
        }
        self.rejected_touched.clear();
        self.col_head.resize(plane, -1);
        self.raw_col_head.resize(plane, -1);
        self.raw_spans.clear();
        self.cand_spans.clear();
        self.bfs_queue.clear();

        // Pass 1a: extract all raw surface tops per XY column.
        let all_z_mask = z_mask(0, sz - 1, sz);
        let floor_clear_cells = riser_tol_cells.max(2).min(headroom_cells);
        let allow_two_gap = res <= 0.055;
        for iy in 0..sy {
            let row_off = iy * sx;
            for ix in 0..sx {
                let col = row_off + ix;
                let m_col = self.meas_cols[col] & all_z_mask;
                if m_col == 0 {
                    if self.raw_col_head[col] != -1 {
                        self.raw_col_head[col] = -1;
                        self.raw_top_cols[col] = 0;
                        self.raw_thin_cols[col] = 0;
                        self.raw_riser_cols[col] = 0;
                    }
                    if self.col_head[col] != -1 {
                        self.col_head[col] = -1;
                        self.cand_any_cols[col] = 0;
                    }
                    continue;
                }
                let kf_col = self.kf_cols[col] & all_z_mask;
                let rf_col = self.rf_cols[col] & all_z_mask;
                let (mut head, mut top_bits, mut thin_bits, mut riser_bits, mut skip_ov) =
                    (-1i32, 0u128, 0u128, 0u128, 0u128);
                let mut rem = m_col;
                while rem != 0 {
                    let iz = rem.trailing_zeros() as usize;
                    rem &= rem - 1;
                    let iz_bit = 1u128 << iz;
                    if (skip_ov & iz_bit) != 0 {
                        continue;
                    }
                    let above_mask = m_col & z_mask(iz + 1, iz + floor_clear_cells, sz);
                    if above_mask != 0 {
                        let (mut blocked, mut ignored) = (false, 0u128);
                        let mut a = above_mask;
                        while a != 0 {
                            let oz = a.trailing_zeros() as usize;
                            a &= a - 1;
                            if oz >= iz + 3
                                && is_narrow_overhead(&self.meas_cols, sx, sy, sz, ix, iy, oz)
                            {
                                let rf_gap = (rf_col & z_mask(iz + 1, oz - 1, sz)).count_ones();
                                if rf_gap >= 2
                                    || (rf_gap >= 1
                                        && count_nb_box(
                                            &self.meas_cols, sx, sy, ix, iy, 1, false,
                                            z_mask(iz.saturating_sub(1), iz + 1, sz), 2,
                                        ) >= 2)
                                {
                                    ignored |= 1u128 << oz;
                                    continue;
                                }
                            }
                            if !is_isolated_air_speckle(&self.meas_cols, &self.rf_cols, sx, sy, sz, ix, iy, oz) {
                                blocked = true;
                                break;
                            }
                            ignored |= 1u128 << oz;
                        }
                        if blocked {
                            continue;
                        }
                        skip_ov |= ignored;
                    }
                    let mut hi_ov = m_col & z_mask(iz + floor_clear_cells + 1, iz + headroom_cells, sz);
                    while hi_ov != 0 {
                        let oz = hi_ov.trailing_zeros() as usize;
                        hi_ov &= hi_ov - 1;
                        if is_narrow_overhead(&self.meas_cols, sx, sy, sz, ix, iy, oz) {
                            skip_ov |= 1u128 << oz;
                        }
                    }
                    let mut bot = iz;
                    while bot > 0 {
                        let prev = bot - 1;
                        let prev_bit = 1u128 << prev;
                        if (m_col & prev_bit) != 0 {
                            bot = prev;
                        } else if prev >= 1 && (kf_col & prev_bit) == 0 && (m_col & (1u128 << (prev - 1))) != 0 {
                            bot = prev - 1;
                        } else if allow_two_gap
                            && prev >= 2
                            && (kf_col & (prev_bit | (1u128 << (prev - 1)))) == 0
                            && (m_col & (1u128 << (prev - 2))) != 0
                        {
                            bot = prev - 2;
                        } else {
                            break;
                        }
                    }
                    let r_idx = self.raw_spans.len() as i32;
                    self.raw_spans.push(ColSpan { z: iz as u16, bot: bot as u16, next: head });
                    head = r_idx;
                    top_bits |= iz_bit;
                    let span = iz - bot;
                    if span <= 2 { thin_bits |= iz_bit; }
                    if span <= 4 { riser_bits |= iz_bit; }
                }
                self.raw_col_head[col] = head;
                self.raw_top_cols[col] = top_bits;
                self.raw_thin_cols[col] = thin_bits;
                self.raw_riser_cols[col] = riser_bits;
                self.col_head[col] = -1;
                self.cand_any_cols[col] = 0;
            }
        }

        // Pass 1b: separate tall wall/box rims from noisy stair risers backed by a nearby lower tread.
        let nb_r = ((0.16 / res).ceil() as isize).clamp(2, 4);
        let nb_r2 = nb_r * nb_r + 1;
        let patch_cells = ((0.40 / res).ceil() as isize).max(5);
        let max_riser_nb_cells = (((cfg.max_step_height_m + 0.05 + 1e-6) / res).floor() as usize).max(1);
        for iy in 0..sy {
            let (iy_i, row_off) = (iy as isize, iy * sx);
            for ix in 0..sx {
                let (ix_i, col) = (ix as isize, row_off + ix);
                let mut r_cur = self.raw_col_head[col];
                if r_cur < 0 {
                    continue;
                }
                let (mut c_head, mut c_any) = (-1i32, 0u128);
                let m_col = self.meas_cols[col] & all_z_mask;
                while r_cur >= 0 {
                    let sp = self.raw_spans[r_cur as usize];
                    r_cur = sp.next;
                    let (iz, bot) = (sp.z, sp.bot);
                    let (iz_u, span) = (iz as usize, (iz - bot) as usize);
                    let solid_curb = ((span + 1) as f64) * res >= 0.35 - 1e-6
                        && (span as f64) * res > cfg.max_step_height_m + 0.05 + 1e-6
                        && (m_col & z_mask(bot as usize, iz_u, sz)).count_ones() as usize == span + 1
                        && match z_bounds_at.and_then(|zb| Some((zb(ix, iy, bot as usize)?, zb(ix, iy, iz_u)?))) {
                            Some(((bot_min, _), (_, top_max))) => (top_max as f64 - bot_min as f64) > cfg.max_step_height_m + 0.05 + 1e-6,
                            None => true,
                        };
                    let is_riser_noise = if !solid_curb && span <= riser_tol_cells {
                        true
                    } else if span <= riser_tol_cells + 3 {
                        let riser_z_mask = below_z_mask(iz_u, max_riser_nb_cells, 1, sz);
                        let (mut found, mut x_seen, mut y_seen) = (false, 0u16, 0u16);
                        if riser_z_mask != 0 {
                            'nb_scan: for dy in -nb_r..=nb_r {
                                let ny = iy_i + dy;
                                if ny < 0 || ny >= sy as isize {
                                    continue;
                                }
                                let n_row = (ny as usize) * sx;
                                for dx in -nb_r..=nb_r {
                                    if (dx == 0 && dy == 0) || dx * dx + dy * dy > nb_r2 {
                                        continue;
                                    }
                                    let nx = ix_i + dx;
                                    if nx < 0 || nx >= sx as isize {
                                        continue;
                                    }
                                    let nc = n_row + (nx as usize);
                                    if (self.raw_riser_cols[nc] & riser_z_mask) == 0 {
                                        continue;
                                    }
                                    let mut n_cur = self.raw_col_head[nc];
                                    while n_cur >= 0 {
                                        let nsp = self.raw_spans[n_cur as usize];
                                        n_cur = nsp.next;
                                        if nsp.z < iz
                                            && (nsp.bot as isize - bot as isize).abs() <= 2
                                            && (nsp.z - nsp.bot) <= 4
                                            && (iz - nsp.z) as usize <= max_riser_nb_cells
                                        {
                                            if !solid_curb {
                                                found = true;
                                                break 'nb_scan;
                                            }
                                            x_seen |= 1u16 << ((dx + nb_r) as u32);
                                            y_seen |= 1u16 << ((dy + nb_r) as u32);
                                            if x_seen.count_ones() >= 2 && y_seen.count_ones() >= 2 {
                                                found = true;
                                                break 'nb_scan;
                                            }
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                        found
                    } else {
                        false
                    };
                    let mut rescued_bot = is_riser_noise.then_some(bot);
                    if rescued_bot.is_none() {
                        // Rescue flat upper-floor slabs over lower walls/ceilings (hollow or near thin floor).
                        let nb_z_mask = z_mask(iz_u.saturating_sub(1), iz_u + 1, sz);
                        let rescued = count_nb_box(&self.raw_thin_cols, sx, sy, ix, iy, 1, false, nb_z_mask, 5) >= 5
                            || (count_nb_box(&self.raw_top_cols, sx, sy, ix, iy, 1, false, nb_z_mask, 7) >= 7
                                && ((iz_u >= 2 && (m_col & z_mask(iz_u - 2, iz_u, sz)).count_ones() < 3)
                                    || count_nb_box(&self.raw_thin_cols, sx, sy, ix, iy, 2, false, nb_z_mask, 4) >= 4)
                                && axis_span(&self.raw_top_cols, sx, sy, ix_i, iy_i, 1, 0, patch_cells, nb_z_mask) >= patch_cells
                                && axis_span(&self.raw_top_cols, sx, sy, ix_i, iy_i, 0, 1, patch_cells, nb_z_mask) >= patch_cells);
                        if rescued {
                            rescued_bot = Some(iz);
                        }
                    }
                    if let Some(cbot) = rescued_bot {
                        let idx = self.cand_spans.len() as i32;
                        self.cand_spans.push(ColSpan { z: iz, bot: cbot, next: c_head });
                        c_head = idx;
                        c_any |= 1u128 << iz_u;
                    } else {
                        if self.rejected_cols[col] == 0 {
                            self.rejected_touched.push(col);
                        }
                        self.rejected_cols[col] |= 1u128 << iz_u;
                    }
                }
                self.col_head[col] = c_head;
                self.cand_any_cols[col] = c_any;
            }
        }

        // Pass 2: seed BFS at robot's observed footing near expected ground height.
        let rz_exp_m = robot_pos[2] - cfg.support_height_m;
        let rx_i = ((robot_pos[0] - aabb_min[0]) / res).floor() as isize;
        let ry_i = ((robot_pos[1] - aabb_min[1]) / res).floor() as isize;
        let rz_i = ((rz_exp_m - aabb_min[2]) / res - 0.5).round() as isize;
        let seed_r = ((0.70 / res).ceil() as isize).max(2);
        let seed_tol_cells =
            (step_search_cells as isize).max(((cfg.max_step_height_m.max(0.24) / res).ceil() as isize).max(3));
        let metric_seed_ok = |ix: usize, iy: usize, cz: usize| -> bool {
            let Some(zb) = z_bounds_at else {
                return true;
            };
            let z_lo = aabb_min[2] + (cz as f64) * res;
            let z_hi = z_lo + res;
            if (z_lo - rz_exp_m).abs().max((z_hi - rz_exp_m).abs()) <= step_limit_m {
                return true;
            }
            let min_diff = (z_lo - rz_exp_m).max(rz_exp_m - z_hi).max(0.0);
            if min_diff > step_limit_m {
                return false;
            }
            match zb(ix, iy, cz) {
                Some((_, top_max)) => (top_max as f64 - rz_exp_m).abs() <= step_limit_m,
                None => ((z_lo + 0.5 * res) - rz_exp_m).abs() <= step_limit_m,
            }
        };
        let is_wall_skirt = |meas_cols: &[u128], ix: isize, iy: isize, cz: usize| -> bool {
            count_nb_box(
                meas_cols, sx, sy, ix as usize, iy as usize, 1, true,
                z_mask(cz + max_step_cells + 1, cz + headroom_cells, sz), 1,
            ) > 0
        };
        #[allow(clippy::too_many_arguments)]
        fn visit_unreached<F>(
            sx: usize,
            sy: usize,
            cx: isize,
            cy: isize,
            r: isize,
            cand_any: &[u128],
            col_head: &[i32],
            cand_spans: &[ColSpan],
            reached: &mut [u128],
            q: &mut Vec<(u16, u16, u32)>,
            mut f: F,
        ) where
            F: FnMut(isize, isize, isize, isize, usize, usize, usize, &mut [u128], &mut Vec<(u16, u16, u32)>),
        {
            for dy in -r..=r {
                let iy = cy + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                let row = (iy as usize) * sx;
                for dx in -r..=r {
                    let ix = cx + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = row + (ix as usize);
                    if (cand_any[col] & !reached[col]) == 0 {
                        continue;
                    }
                    let mut cur = col_head[col];
                    while cur >= 0 {
                        let c = cur as usize;
                        let sp = cand_spans[c];
                        cur = sp.next;
                        let cz = sp.z as usize;
                        if (reached[col] & (1u128 << cz)) == 0 {
                            f(dx, dy, ix, iy, col, c, cz, reached, q);
                        }
                    }
                }
            }
        }

        let mut best_seed: Option<(isize, usize)> = None;
        let crest_seed_r = ((1.35 / res).ceil() as isize).max(seed_r);
        let crest_r2 = crest_seed_r * crest_seed_r;
        let crest_drop_mask = if rz_i >= 2 && (rz_i as usize) < sz {
            below_z_mask(rz_i as usize, riser_tol_cells.max(6), 2, sz)
        } else {
            0
        };
        let path_has_drop_air = |dx: isize, dy: isize| -> bool {
            if crest_drop_mask == 0 {
                return false;
            }
            let steps = dx.abs().max(dy.abs()).max(1);
            (1..steps).any(|s| {
                let (mx, my) = (rx_i + (dx * s) / steps, ry_i + (dy * s) / steps);
                mx >= 0 && mx < sx as isize && my >= 0 && my < sy as isize
                    && (self.kf_cols[(my as usize) * sx + (mx as usize)] & crest_drop_mask) != 0
            })
        };

        let metric_ring_ok = |ix: usize, iy: usize, cz: usize| -> bool {
            let Some(zb) = z_bounds_at else {
                return true;
            };
            let ring_tol = res + 0.04;
            match zb(ix, iy, cz) {
                Some((_, top_max)) => (top_max as f64 - rz_exp_m).abs() <= ring_tol,
                None => ((aabb_min[2] + (cz as f64 + 0.5) * res) - rz_exp_m).abs() <= ring_tol,
            }
        };
        let seed_ring = |max_r: isize, min_d2_excl: isize, allow_core: bool,
                         best: &mut Option<(isize, usize)>, reached: &mut [u128], q: &mut Vec<(u16, u16, u32)>| {
            let max_r2 = max_r * max_r;
            visit_unreached(
                sx, sy, rx_i, ry_i, max_r, &self.cand_any_cols, &self.col_head, &self.cand_spans,
                reached, q,
                |dx, dy, ix, iy, col, c, cz, reached, q| {
                    let in_core = allow_core && dx.abs() <= seed_r && dy.abs() <= seed_r;
                    let d2 = dx * dx + dy * dy;
                    if !in_core && (d2 <= min_d2_excl || d2 > max_r2) {
                        return;
                    }
                    let dz_abs = (cz as isize - rz_i).abs();
                    let z_ok = if in_core {
                        dz_abs <= seed_tol_cells && metric_seed_ok(ix as usize, iy as usize, cz)
                    } else {
                        dz_abs <= 1 && !path_has_drop_air(dx, dy) && metric_ring_ok(ix as usize, iy as usize, cz)
                    };
                    if z_ok && !is_wall_skirt(&self.meas_cols, ix, iy, cz) {
                        let score = dz_abs * 12 + d2;
                        if best.is_none_or(|b| score < b.0) {
                            *best = Some((score, cz));
                        }
                        mark_reached(reached, q, col, ix, iy, c, cz);
                    }
                },
            );
        };
        seed_ring(crest_seed_r, -1, true, &mut best_seed, &mut self.reached_cols, &mut self.bfs_queue);

        // Sparse fallback (1.35 m) searches descending treads/floor below expected ground;
        // elevated uphill steps directly in front are already seeded by the 0.70 m core ring.
        // Bounding upper fallback to `res + 0.04` prevents distant floating torso/ankle ghosts
        // in floorless scenes from fabricating a phantom floor.
        let max_fb_z_m = (rz_exp_m + (res + 0.04).min(cfg.max_step_height_m)).min(robot_pos[2] - 0.08);
        let max_fb_z = ((max_fb_z_m - aabb_min[2]) / res - 0.5).floor() as isize;
        let max_fb_z_hi = (((max_fb_z_m + METRIC_STEP_TOL_M) - aabb_min[2]) / res).floor() as isize;
        let seed_sparse_fallback = |fb_r_m: f64, fb_r_min: isize, z_drop_m: f64,
                                    reached: &mut [u128], q: &mut Vec<(u16, u16, u32)>| -> Option<usize> {
            let fb_r = ((fb_r_m / res).ceil() as isize).max(fb_r_min);
            let min_fb_z = (((rz_exp_m - z_drop_m) - aabb_min[2]) / res - 0.5).floor() as isize;
            let mut best: Option<(isize, isize, isize, usize, usize, usize)> = None;
            visit_unreached(
                sx, sy, rx_i, ry_i, fb_r, &self.cand_any_cols, &self.col_head, &self.cand_spans,
                reached, q,
                |dx, dy, ix, iy, col, c, cz, _, _| {
                    let cz_i = cz as isize;
                    let fb_z_ok = cz_i >= min_fb_z
                        && match z_bounds_at {
                            Some(zb) if cz_i <= max_fb_z_hi => match zb(ix as usize, iy as usize, cz) {
                                Some((_, top_max)) => (top_max as f64) <= max_fb_z_m + METRIC_STEP_TOL_M,
                                None => cz_i <= max_fb_z,
                            },
                            Some(_) => false,
                            None => cz_i <= max_fb_z,
                        };
                    if fb_z_ok && !is_wall_skirt(&self.meas_cols, ix, iy, cz) {
                        let score = dx * dx + dy * dy + (cz_i - rz_i).abs() * 2;
                        if best.is_none_or(|b| score < b.0) {
                            best = Some((score, ix, iy, col, c, cz));
                        }
                    }
                },
            );
            let (_, bix, biy, bcol, bc, bcz) = best?;
            mark_reached(reached, q, bcol, bix, biy, bc, bcz);
            visit_unreached(
                sx, sy, bix, biy, 3, &self.cand_any_cols, &self.col_head, &self.cand_spans,
                reached, q,
                |_, _, ix, iy, col, c, cz, reached, q| {
                    if (cz as isize - bcz as isize).abs() <= 1 && !is_wall_skirt(&self.meas_cols, ix, iy, cz) {
                        mark_reached(reached, q, col, ix, iy, c, cz);
                    }
                },
            );
            Some(bcz)
        };

        if self.bfs_queue.len() < 4 {
            if let Some(bcz) = seed_sparse_fallback(1.35, 4, 0.85, &mut self.reached_cols, &mut self.bfs_queue) {
                best_seed.get_or_insert((0, bcz));
            }
        }
        if self.bfs_queue.is_empty() {
            let wide_r = ((4.60 / res).ceil() as isize).max(crest_seed_r);
            seed_ring(wide_r, crest_r2, false, &mut best_seed, &mut self.reached_cols, &mut self.bfs_queue);
        }

        let rz_foot_ref = best_seed
            .map(|b| b.1)
            .unwrap_or_else(|| rz_i.clamp(0, sz as isize - 1) as usize);
        let under_mask_ref = below_z_mask(rz_foot_ref, riser_tol_cells.max(6), 2, sz);
        let slab_over_air_ref = under_mask_ref != 0
            && self.bfs_queue.iter().any(|&(sx_u, sy_u, _)| {
                (self.kf_cols[(sy_u as usize) * sx + (sx_u as usize)] & under_mask_ref) != 0
            });

        // Fill physical underbody LiDAR blind-zone footprint (<= 0.30 m) projected along
        // local ground slope ONLY when real ground seeds exist; never cantilever off cliffs.
        if !self.bfs_queue.is_empty() {
            let rz_foot = rz_foot_ref;
            let (mut n_s, mut sx_s, mut sy_s, mut sz_s) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
            let (mut sxx, mut sxy, mut syy, mut sxz, mut syz) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
            for &(sx_u, sy_u, cidx) in &self.bfs_queue {
                let dxs = (sx_u as isize - rx_i) as f64 * res;
                let dys = (sy_u as isize - ry_i) as f64 * res;
                if dxs * dxs + dys * dys > 1.0 {
                    continue;
                }
                let dzs = (self.cand_spans[cidx as usize].z as isize - rz_foot as isize) as f64 * res;
                n_s += 1.0; sx_s += dxs; sy_s += dys; sz_s += dzs;
                sxx += dxs * dxs; sxy += dxs * dys; syy += dys * dys; sxz += dxs * dzs; syz += dys * dzs;
            }
            let (mut slope_x, mut slope_y) = (0.0_f64, 0.0_f64);
            if n_s >= 3.0 {
                let inv_n = 1.0 / n_s;
                let (cxx, cxy, cyy) = (sxx - sx_s * sx_s * inv_n, sxy - sx_s * sy_s * inv_n, syy - sy_s * sy_s * inv_n);
                let (cxz, cyz) = (sxz - sx_s * sz_s * inv_n, syz - sy_s * sz_s * inv_n);
                let det = cxx * cyy - cxy * cxy;
                if det > 1e-4 {
                    let (gx, gy) = ((cyy * cxz - cxy * cyz) / det, (cxx * cyz - cxy * cxz) / det);
                    let gnorm = gx.hypot(gy);
                    if gnorm.is_finite() {
                        let scale = if gnorm > max_tan { max_tan / gnorm } else { 1.0 };
                        (slope_x, slope_y) = (gx * scale, gy * scale);
                    }
                }
            }

            let disc_r = ((UNDERBODY_DISC_R_M / res).floor() as isize).max(1);
            let disc_r_m2 = UNDERBODY_DISC_R_M * UNDERBODY_DISC_R_M + 1e-9;
            let z_lo_clamp = rz_foot.saturating_sub(max_step_cells) as isize;
            let z_hi_clamp = (rz_foot + max_step_cells).min(sz - 1) as isize;
            for dy in -disc_r..=disc_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                let dy_m = (dy as f64) * res;
                for dx in -disc_r..=disc_r {
                    let dx_m = (dx as f64) * res;
                    let ix = rx_i + dx;
                    if dx_m * dx_m + dy_m * dy_m > disc_r_m2 || ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    let z_proj = (rz_foot as f64 + (slope_x * dx_m + slope_y * dy_m) / res).round() as isize;
                    let z_cell = z_proj.clamp(z_lo_clamp, z_hi_clamp) as usize;
                    if (self.meas_cols[col] & z_mask(z_cell.saturating_sub(2), z_cell + headroom_cells, sz)) != 0 {
                        continue;
                    }
                    let mut cell_drop_mask = (1u128 << z_cell) & all_z_mask;
                    if !slab_over_air_ref {
                        cell_drop_mask |= below_z_mask(z_cell, riser_tol_cells.max(6), 2, sz);
                    }
                    if cell_drop_mask != 0 && (self.kf_cols[col] & cell_drop_mask) != 0 {
                        continue;
                    }
                    record_support(&mut self.sup_cols, &mut self.sup_top_cols, col, z_cell, z_cell);
                }
            }
        }

        // Precompute integer bridge LUTs (0 = cardinal, 1 = diagonal; zero FP math inside BFS).
        let mut bridge_luts = [BridgeLut::default(); 2];
        if bridge_cells >= 2 {
            let max_k = (bridge_cells as usize).min(12);
            for (lut, scale) in bridge_luts.iter_mut().zip([1.0_f64, std::f64::consts::SQRT_2]) {
                for k in 2..=max_k {
                    let dist = (k as f64) * scale * res;
                    if dist <= stair_bridge_m {
                        lut.k_max = k;
                        lut.flat_ok[k] = dist <= flat_bridge_m;
                        let dz_lim = (((dist + cfg.min_tread_depth_m) * max_tan) / res + 1e-12)
                            .floor()
                            .max(0.0) as usize;
                        lut.max_dz[k] = dz_lim.min(step_search_cells);
                    }
                }
            }
        }

        let metric_z_at = |qx: usize, qy: usize, qz: usize| -> f64 {
            if let Some(zb) = z_bounds_at {
                if let Some((_, z_max)) = zb(qx, qy, qz) {
                    return z_max as f64;
                }
            }
            aabb_min[2] + (qz as f64 + 0.5) * res
        };
        let direct_slope_ok = |ux: isize, uy: isize, z1: usize, dx: isize, dy: isize, z2: usize, cand_any: &[u128]| -> bool {
            if z1 == z2 {
                return true;
            }
            let vx = ux + dx;
            let vy = uy + dy;
            let horiz_m = if dx != 0 && dy != 0 {
                res * std::f64::consts::SQRT_2
            } else {
                res
            };
            let z1_m = metric_z_at(ux as usize, uy as usize, z1);
            let z2_m = metric_z_at(vx as usize, vy as usize, z2);
            let step_h_m = (z2_m - z1_m).abs();
            if step_h_m <= horiz_m * max_tan + 1e-6 {
                return true;
            }
            // Steep 1-cell jump (legal stair riser vs continuous > max_climb_pitch cliff/ladder):
            // walk across local tread span (skipping up to 2 empty raycast/sparse shadow cells)
            // and reject only when the multi-step chord keeps climbing beyond `step_h_m` at a
            // slope steeper than `max_tan`.
            let k_req = (((step_h_m / max_tan) / horiz_m).ceil() as isize).clamp(3, 8);
            let budget = k_req - 1;
            let walk = |sx0: isize, sy0: isize, z0: usize, step_x: isize, step_y: isize, limit: isize| -> (isize, usize, usize, usize) {
                let mut cx = sx0;
                let mut cy = sy0;
                let mut cz = z0;
                let mut total_steps = 0isize;
                let mut found_samples = 0isize;
                let mut gap = 0isize;
                while found_samples < limit && total_steps < limit + 2 {
                    let nx = cx + step_x;
                    let ny = cy + step_y;
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        break;
                    }
                    let bits = cand_any[(ny as usize) * sx + (nx as usize)]
                        & z_mask(cz.saturating_sub(step_search_cells), cz + step_search_cells, sz);
                    cx = nx;
                    cy = ny;
                    if let Some(nz) = nearest_bit_u128(bits, cz as isize) {
                        cz = nz as usize;
                        total_steps += gap + 1;
                        gap = 0;
                        found_samples += 1;
                    } else {
                        gap += 1;
                        if gap > 2 {
                            break;
                        }
                    }
                }
                let fx = (sx0 + step_x * total_steps) as usize;
                let fy = (sy0 + step_y * total_steps) as usize;
                (total_steps, fx, fy, cz)
            };
            let kb_half = budget / 2;
            let kf_half = budget - kb_half;
            let (mut kb, mut bx, mut by, mut bz) = walk(ux, uy, z1, -dx, -dy, kb_half);
            let (mut kf, mut fx, mut fy, mut fz) = walk(vx, vy, z2, dx, dy, kf_half);
            if kb < kb_half {
                let (ef, nfx, nfy, nfz) = walk(fx as isize, fy as isize, fz, dx, dy, kb_half - kb);
                kf += ef;
                fx = nfx;
                fy = nfy;
                fz = nfz;
            } else if kf < kf_half {
                let (eb, nbx, nby, nbz) = walk(bx as isize, by as isize, bz, -dx, -dy, kf_half - kf);
                kb += eb;
                bx = nbx;
                by = nby;
                bz = nbz;
            }
            if kb + kf == 0 {
                return true;
            }
            let span_m = ((kb + 1 + kf) as f64) * horiz_m;
            let chord_dz_m = (metric_z_at(fx, fy, fz) - metric_z_at(bx, by, bz)).abs();
            // A single step <= max_step_height_m onto a flat or edge-shadowed tread is legal;
            // only reject continuous multi-step climbs exceeding `max_tan`.
            chord_dz_m <= step_h_m + 0.04 || chord_dz_m <= span_m * max_tan + METRIC_STEP_TOL_M
        };

        // Pass 3: connected 3D multi-level BFS + occluded tread bridging.
        let min_support_cells = ((0.04 / (res * res)).ceil() as usize).clamp(4, 16);
        let (mut bfs_head, mut bfs_reached, mut stair_scan_done) = (0usize, 0usize, false);
        for bfs_pass in 0..3 {
            while bfs_head < self.bfs_queue.len() {
                let (ux, uy, cidx) = self.bfs_queue[bfs_head];
                bfs_head += 1;
                let (ix, iy) = (ux as isize, uy as isize);
                let z1 = self.cand_spans[cidx as usize].z;
                let (z1_i, z1_isize) = (z1 as usize, z1 as isize);
                let u_col = (uy as usize) * sx + (ux as usize);
                bfs_reached += 1;
                record_support(&mut self.sup_cols, &mut self.sup_top_cols, u_col, z1_i, z1_i);

                let step_cand_mask =
                    z_mask(z1_i.saturating_sub(step_search_cells), z1_i + step_search_cells, sz);
                let check_hr_mask = z_mask(z1_i + 1, z1_i + headroom_cells, sz);
                let upper_hr_mask = z_mask(z1_i + step_search_cells + 1, z1_i + headroom_cells, sz);
                let sub_air_mask = below_z_mask(z1_i, 4, 2, sz);
                let u_has_under_air = sub_air_mask != 0 && (self.kf_cols[u_col] & sub_air_mask) != 0;

                for &(dx, dy) in &DIRS8 {
                    let (nx, ny) = (ix + dx, iy + dy);
                    if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    let n_col = (ny as usize) * sx + (nx as usize);
                    let mut direct_connected = false;
                    if (self.cand_any_cols[n_col] & step_cand_mask) != 0 {
                        let mut cur = self.col_head[n_col];
                        while cur >= 0 {
                            let nc = cur as usize;
                            let sp = self.cand_spans[nc];
                            cur = sp.next;
                            let dz = sp.z as isize - z1_isize;
                            if dz.unsigned_abs() <= step_search_cells
                                && metric_step_ok(ux as usize, uy as usize, z1_i, nx as usize, ny as usize, sp.z as usize)
                                && direct_slope_ok(ix, iy, z1_i, dx, dy, sp.z as usize, &self.cand_any_cols)
                            {
                                let local_rise = sp.z.saturating_sub(sp.bot.max(z1.saturating_sub(1))) as usize;
                                if dz <= 1 || local_rise <= riser_tol_cells {
                                    direct_connected = true;
                                    mark_reached(&mut self.reached_cols, &mut self.bfs_queue, n_col, nx, ny, nc, sp.z as usize);
                                }
                            }
                        }
                    }

                    // Bridge occluded gaps when immediate neighbor has no candidate.
                    let lut = &bridge_luts[usize::from(dx != 0 && dy != 0)];
                    if direct_connected || lut.k_max < 2 {
                        continue;
                    }
                    let (mut flat_up_sub_air_blocked, mut cum_kf, mut cum_meas, mut cum_rej) =
                        (false, 0u128, 0u128, 0u128);
                    for k in 2..=lut.k_max {
                        let k_i = k as isize;
                        let (tx, ty) = (ix + dx * k_i, iy + dy * k_i);
                        if tx < 0 || tx >= sx as isize || ty < 0 || ty >= sy as isize {
                            break;
                        }
                        let m_col = ((iy + dy * (k_i - 1)) as usize) * sx + ((ix + dx * (k_i - 1)) as usize);
                        let m_meas = self.meas_cols[m_col];
                        if (m_meas & upper_hr_mask) != 0 {
                            break;
                        }
                        cum_meas |= m_meas;
                        let m_kf = self.kf_cols[m_col];
                        cum_kf |= m_kf;
                        cum_rej |= self.rejected_cols[m_col];
                        if sub_air_mask != 0 && (m_kf & sub_air_mask) != 0 {
                            flat_up_sub_air_blocked = true;
                        }
                        let t_col = (ty as usize) * sx + (tx as usize);
                        if (self.cand_any_cols[t_col] & step_cand_mask) == 0 {
                            continue;
                        }
                        let flat_hr_ok = (cum_meas & check_hr_mask) == 0;
                        let t_kf = self.kf_cols[t_col];
                        let plane_pierced = (cum_kf & (1u128 << z1_i)) != 0;
                        let (k_flat_ok, k_max_dz) = (lut.flat_ok[k], lut.max_dz[k]);
                        let (mut bridged, mut bridged_up_or_flat, mut min_bridged_z, mut bridge_top_z) =
                            (false, false, None::<usize>, z1_i);
                        let mut t_cur = self.col_head[t_col];
                        while t_cur >= 0 {
                            let nc = t_cur as usize;
                            let sp = self.cand_spans[nc];
                            t_cur = sp.next;
                            let (z2, z2_i, dz) = (sp.z, sp.z as usize, sp.z as isize - z1_isize);
                            if (cum_rej & z_mask(z2_i.saturating_sub(1), z2_i + 1, sz)) != 0 {
                                continue;
                            }
                            let below_tread = below_z_mask(z2_i, 4, 2, sz);
                            let slab_over_air = u_has_under_air || (below_tread != 0 && (t_kf & below_tread) != 0);
                            let flat_speckle = flat_hr_ok
                                && !plane_pierced
                                && (slab_over_air || !flat_up_sub_air_blocked)
                                && k_flat_ok
                                && dz.abs() <= 1;
                            let uphill_riser = dz > 0
                                && (dz as usize) <= k_max_dz
                                && (cum_meas & z_mask(z2_i + 1, z2_i + headroom_cells, sz)) == 0
                                && (slab_over_air || !flat_up_sub_air_blocked)
                                && metric_step_ok(ux as usize, uy as usize, z1_i, tx as usize, ty as usize, z2_i)
                                && (z2.saturating_sub(sp.bot.max(z1.saturating_sub(1))) as usize) <= riser_tol_cells;
                            let dh_below = below_z_mask(z2_i, 4, 1, sz);
                            let downhill_riser = dz < 0
                                && ((-dz) as usize) <= k_max_dz
                                && flat_hr_ok
                                && (slab_over_air || dh_below == 0 || (cum_kf & dh_below) == 0)
                                && metric_step_ok(ux as usize, uy as usize, z1_i, tx as usize, ty as usize, z2_i);
                            if flat_speckle || uphill_riser || downhill_riser {
                                bridged = true;
                                if dz >= 0 {
                                    bridged_up_or_flat = true;
                                    bridge_top_z = bridge_top_z.max(z2_i);
                                } else {
                                    min_bridged_z = Some(min_bridged_z.map_or(z2_i, |p| p.min(z2_i)));
                                }
                                mark_reached(&mut self.reached_cols, &mut self.bfs_queue, t_col, tx, ty, nc, z2_i);
                            }
                        }
                        if bridged {
                            let fill_z = if bridged_up_or_flat { z1_i } else { min_bridged_z.unwrap_or(z1_i) };
                            let sup_top = bridge_top_z.max(fill_z);
                            for m in 1..k_i {
                                record_support(&mut self.sup_cols, &mut self.sup_top_cols, ((iy + dy * m) as usize) * sx + ((ix + dx * m) as usize), fill_z, sup_top);
                            }
                            break;
                        }
                    }
                }
            }

            if bfs_pass == 0
                && bfs_reached < min_support_cells
                && seed_sparse_fallback(1.60, 6, 0.95, &mut self.reached_cols, &mut self.bfs_queue).is_some()
            {
                continue;
            }

            if !stair_scan_done {
                stair_scan_done = true;
                const RING8: [(isize, isize); 8] = [
                    (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1),
                ];
                let rz_chord = if (rz_foot_ref as isize - rz_i).abs() <= 2 {
                    rz_foot_ref
                } else {
                    rz_i.clamp(0, sz as isize - 1) as usize
                };
                let rz_chord_m = aabb_min[2] + (rz_chord as f64 + 0.5) * res;
                let r_min = ((0.24 / res).floor() as isize).max(2);
                let r_max = ((1.65 / res).ceil() as isize).max(r_min + 2);
                let (r_min2, r_max2) = (r_min * r_min, r_max * r_max);
                let mut seeded_stair = false;
                for dy in -r_max..=r_max {
                    let iy = ry_i + dy;
                    if iy < 0 || iy >= sy as isize {
                        continue;
                    }
                    for dx in -r_max..=r_max {
                        let d2 = dx * dx + dy * dy;
                        let ix = rx_i + dx;
                        if d2 < r_min2 || d2 > r_max2 || ix < 0 || ix >= sx as isize {
                            continue;
                        }
                        let col = (iy as usize) * sx + (ix as usize);
                        if (self.cand_any_cols[col] & !self.reached_cols[col]) == 0 {
                            continue;
                        }
                        let d_xy = (d2 as f64).sqrt() * res;
                        let max_dz_m = (d_xy * max_tan + 0.5 * cfg.max_step_height_m).min(0.95);
                        let min_empty_run = if d_xy < 0.55 { 1 } else { 2 };
                        let mut cur = self.col_head[col];
                        while cur >= 0 {
                            let c = cur as usize;
                            let sp = self.cand_spans[c];
                            cur = sp.next;
                            let cz = sp.z as usize;
                            if (self.reached_cols[col] & (1u128 << cz)) != 0 {
                                continue;
                            }
                            let z_cand_m = metric_z_at(ix as usize, iy as usize, cz);
                            let dz_m = z_cand_m - rz_chord_m;
                            if dz_m.abs() < 0.14 || dz_m.abs() > max_dz_m || is_wall_skirt(&self.meas_cols, ix, iy, cz) {
                                continue;
                            }
                            let steps = dx.abs().max(dy.abs()).max(2);
                            let (mut ray_ok, mut empty_run, mut max_empty_run) = (true, 0usize, 0usize);
                            let cand_over_air = slab_over_air_ref
                                || (self.kf_cols[col] & below_z_mask(cz, 4, 2, sz)) != 0;
                            let drop_mask = if cand_over_air {
                                0
                            } else if cz > rz_chord {
                                below_z_mask(rz_chord, 6, 2, sz)
                            } else {
                                below_z_mask(cz, 4, 1, sz)
                            };
                            for s in 1..steps {
                                let mx = rx_i + (dx * s) / steps;
                                let my = ry_i + (dy * s) / steps;
                                let ch_z = (rz_chord as isize + ((cz as isize - rz_chord as isize) * s) / steps)
                                    .clamp(0, sz as isize - 1) as usize;
                                let mc = (my as usize) * sx + (mx as usize);
                                if (self.meas_cols[mc] & z_mask(ch_z + 2, ch_z + headroom_cells, sz)) != 0
                                    || (drop_mask != 0 && (self.kf_cols[mc] & drop_mask) != 0)
                                {
                                    ray_ok = false;
                                    break;
                                }
                                let ground_band = z_mask(ch_z.saturating_sub(2), ch_z + 2, sz);
                                let is_gap = (self.meas_cols[mc] & ground_band) == 0
                                    || ((self.cand_any_cols[mc] & ground_band) == 0
                                        && (self.sup_cols[mc] & ground_band) == 0);
                                if is_gap {
                                    empty_run += 1;
                                    max_empty_run = max_empty_run.max(empty_run);
                                } else {
                                    empty_run = 0;
                                }
                            }
                            if !ray_ok || max_empty_run < min_empty_run {
                                continue;
                            }

                            let z_sign: isize = if cz > rz_chord { 1 } else { -1 };
                            let oct = (((dy as f64).atan2(dx as f64) / std::f64::consts::FRAC_PI_4).round() as isize)
                                .rem_euclid(8) as usize;
                            let mut stair_verified = false;
                            for &d_off in &[0usize, 1, 7] {
                                let (odx, ody) = RING8[(oct + d_off) & 7];
                                let (px, py) = (-ody, odx);
                                let step_h = if odx != 0 && ody != 0 { res * std::f64::consts::SQRT_2 } else { res };
                                let max_k = ((1.15 / step_h).ceil() as isize).clamp(6, 16);
                                let (mut cur_z, mut cur_x, mut cur_y) = (cz, ix as usize, iy as usize);
                                let (mut last_level_z, mut distinct_levels, mut gap, mut last_k) = (cz as isize, 0usize, 0usize, 0isize);
                                for k in 1..=max_k {
                                    let (bx, by) = (ix + odx * k, iy + ody * k);
                                    let mut picked = None;
                                    let band = z_mask(cur_z.saturating_sub(step_search_cells), cur_z + step_search_cells, sz);
                                    let target_z = (cur_z as isize + z_sign).clamp(0, sz as isize - 1);
                                    for &lat in &[0_isize, 1, -1] {
                                        let (nx, ny) = (bx + px * lat, by + py * lat);
                                        if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                            continue;
                                        }
                                        let nc = (ny as usize) * sx + (nx as usize);
                                        let Some(nz_u16) = nearest_bit_u128(self.cand_any_cols[nc] & band, target_z) else {
                                            continue;
                                        };
                                        let nz = nz_u16 as usize;
                                        if (nz as isize - cur_z as isize) * z_sign >= -1
                                            && metric_step_ok(cur_x, cur_y, cur_z, nx as usize, ny as usize, nz)
                                            && (self.meas_cols[nc] & z_mask(nz + 1, nz + headroom_cells, sz)) == 0
                                            && !is_wall_skirt(&self.meas_cols, nx, ny, nz)
                                        {
                                            picked = Some((nx as usize, ny as usize, nz));
                                            break;
                                        }
                                    }
                                    if let Some((nx, ny, nz)) = picked {
                                        if (nz as isize - last_level_z) * z_sign >= 1 {
                                            distinct_levels += 1;
                                            last_level_z = nz as isize;
                                        }
                                        (cur_x, cur_y, cur_z, last_k, gap) = (nx, ny, nz, k, 0);
                                    } else {
                                        gap += 1;
                                        if gap > 2 {
                                            break;
                                        }
                                    }
                                }
                                if distinct_levels >= 2 && last_k >= 2 {
                                    let out_dz = (metric_z_at(cur_x, cur_y, cur_z) - z_cand_m) * (z_sign as f64);
                                    if out_dz >= 0.22 && out_dz <= (last_k as f64) * step_h * max_tan + 0.08 {
                                        stair_verified = true;
                                        break;
                                    }
                                }
                            }
                            if stair_verified {
                                mark_reached(&mut self.reached_cols, &mut self.bfs_queue, col, ix, iy, c, cz);
                                seeded_stair = true;
                            }
                        }
                    }
                }
                if seeded_stair {
                    continue;
                }
            }
            if bfs_head >= self.bfs_queue.len() {
                break;
            }
        }

        if bfs_reached < min_support_cells {
            self.sup_cols[..plane].fill(0);
            self.obs_cols[..plane].fill(0);
            return false;
        }

        // Pass 3c: close small enclosed sparse-scan pinholes (up to 2x2 or 1x3 cells).
        self.pinholes.clear();
        if sx >= 5 && sy >= 5 {
            let sup_cols = &self.sup_cols;
            for iy in 1..(sy - 1) {
                let row = iy * sx;
                for ix in 1..(sx - 1) {
                    let col = row + ix;
                    let self_bits = sup_cols[col];
                    let left_bits = sup_cols[col - 1];
                    if self_bits != 0
                        && left_bits != 0
                        && (left_bits & (left_bits - 1)) == 0
                        && (self_bits & (left_bits | (left_bits << 1) | (left_bits >> 1))) != 0
                    {
                        continue;
                    }
                    if count_nb_box(sup_cols, sx, sy, ix, iy, 1, false, u128::MAX, 5) < 5 {
                        continue;
                    }
                    let (ix_i, iy_i) = (ix as isize, iy as isize);
                    let (mut card_z, mut card_cols, mut card_dist) = ([0u16; 4], [0usize; 4], [0isize; 4]);
                    let (mut all_card, mut ref_z) = (true, None::<isize>);
                    for (ci, &(dx, dy)) in DIRS8[..4].iter().enumerate() {
                        let mut found = None;
                        for k in 1..=3_isize {
                            let (nx, ny) = (ix_i + dx * k, iy_i + dy * k);
                            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                break;
                            }
                            let nc = (ny as usize) * sx + (nx as usize);
                            if let Some(zv) = nearest_bit_u128(sup_cols[nc], ref_z.unwrap_or(rz_i)) {
                                found = Some((nc, zv, k));
                                break;
                            }
                        }
                        if let Some((nc, zv, k)) = found {
                            (card_cols[ci], card_z[ci], card_dist[ci]) = (nc, zv, k);
                            ref_z.get_or_insert(zv as isize);
                        } else {
                            all_card = false;
                            break;
                        }
                    }
                    let (span_x, span_y) = (card_dist[0] + card_dist[1], card_dist[2] + card_dist[3]);
                    let small_pinhole = (span_x <= 3 && span_y <= 3)
                        || (span_x.min(span_y) <= 2 && span_x.max(span_y) <= 4);
                    if !all_card || !small_pinhole {
                        continue;
                    }
                    let z_min = card_z[0].min(card_z[1]).min(card_z[2]).min(card_z[3]);
                    let z_max = card_z[0].max(card_z[1]).max(card_z[2]).max(card_z[3]);
                    if z_max - z_min > 2 {
                        continue;
                    }
                    let z_fill = ((card_z[0] as usize + card_z[1] as usize + card_z[2] as usize + card_z[3] as usize + 2) / 4) as u16;
                    let z_fill_u = z_fill as usize;
                    let fill_band = z_mask(z_fill_u.saturating_sub(2), z_fill_u + 2, sz);
                    if (self_bits & fill_band) != 0
                        || (self.meas_cols[col] & z_mask(z_fill_u + 1, z_fill_u + floor_clear_cells, sz)) != 0
                    {
                        continue;
                    }
                    let floating_nb = card_cols
                        .iter()
                        .zip(card_z.iter())
                        .filter(|&(&nc, &zv)| (self.kf_cols[nc] & below_z_mask(zv as usize, 6, 3, sz)).count_ones() >= 2)
                        .count();
                    if floating_nb >= 2 && (self.kf_cols[col] & (1u128 << z_fill_u)) != 0 {
                        continue;
                    }
                    if count_nb_box(sup_cols, sx, sy, ix, iy, 1, false, fill_band, 5) >= 5 {
                        self.pinholes.push((col, z_fill));
                    }
                }
            }
            for i in 0..self.pinholes.len() {
                let (col, z_fill) = self.pinholes[i];
                record_support(&mut self.sup_cols, &mut self.sup_top_cols, col, z_fill as usize, z_fill as usize);
            }
        }

        // Pass 4: emit unwalked measured voxels into `obs_cols`, absorbing contiguous
        // vertical risers and filtering 6-face known-free mid-air speckles.
        let floor_thick_cells = ((0.16 / res).floor() as usize).clamp(1, 3);
        let riser_thick_cells =
            ((cfg.max_step_height_m / res).floor() as usize).clamp(floor_thick_cells, 6);
        for iy in 0..sy {
            let row = iy * sx;
            for ix in 0..sx {
                let col = row + ix;
                let m_col = self.meas_cols[col] & all_z_mask;
                if m_col == 0 {
                    if self.obs_cols[col] != 0 {
                        self.obs_cols[col] = 0;
                    }
                    continue;
                }
                let mut walkable_mask = 0u128;
                let nb_sup_4 = (if ix > 0 { self.sup_cols[col - 1] } else { 0 })
                    | (if ix + 1 < sx { self.sup_cols[col + 1] } else { 0 })
                    | (if iy > 0 { self.sup_cols[col - sx] } else { 0 })
                    | (if iy + 1 < sy { self.sup_cols[col + sx] } else { 0 });
                let mut s_bits = self.sup_top_cols[col];
                while s_bits != 0 {
                    let zs = s_bits.trailing_zeros() as usize;
                    s_bits &= s_bits - 1;
                    let riser_lo = zs.saturating_sub(riser_thick_cells);
                    let lo = if (m_col & (1u128 << zs)) != 0 {
                        let mut cur = zs;
                        while cur > riser_lo && (m_col & (1u128 << (cur - 1))) != 0 {
                            cur -= 1;
                        }
                        cur
                    } else {
                        zs.saturating_sub(floor_thick_cells)
                    };
                    walkable_mask |= z_mask(lo, zs, sz);
                    if zs > riser_lo {
                        walkable_mask |= m_col & nb_sup_4 & z_mask(riser_lo, zs - 1, sz);
                    }
                }
                let mut obs_col = m_col & !walkable_mask;
                if obs_col != 0 && self.rf_cols[col] != 0 {
                    let mut rem = obs_col;
                    while rem != 0 {
                        let iz = rem.trailing_zeros() as usize;
                        rem &= rem - 1;
                        if is_isolated_air_speckle(&self.meas_cols, &self.rf_cols, sx, sy, sz, ix, iy, iz) {
                            obs_col &= !(1u128 << iz);
                        }
                    }
                }
                self.obs_cols[col] = obs_col;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    impl LocalSurfaceClassifier {
        #[allow(clippy::too_many_arguments)]
        fn classify_with_prior_z(
            &mut self,
            sx: usize,
            sy: usize,
            sz: usize,
            resolution_m: f64,
            aabb_min: [f64; 3],
            measured: &[u8],
            known_free: &[u8],
            robot_pos: [f64; 3],
            cfg: LocalSurfaceConfig,
            stair_route: Option<&[[f64; 3]]>,
            z_bounds_at: impl Fn(usize, usize, usize) -> Option<(f32, f32)>,
            support_out: &mut [u8],
            obstacle_out: &mut [u8],
        ) -> bool {
            let plane = sx.saturating_mul(sy);
            let req_bytes = plane.saturating_mul(sz).div_ceil(8);
            if measured.len() < req_bytes {
                return false;
            }
            let (mut mc, mut kc) = (Vec::new(), Vec::new());
            build_z_cols_u128(measured, sx, sy, sz, &mut mc);
            if known_free.len() >= req_bytes {
                build_z_cols_u128(known_free, sx, sy, sz, &mut kc);
            } else {
                kc.resize(plane, 0);
            }
            self.classify_with_prior_cols_z_rf(
                sx, sy, sz, resolution_m, aabb_min, &mc, &kc, &kc, robot_pos, cfg,
                stair_route, z_bounds_at, support_out, obstacle_out,
            )
        }

        #[allow(clippy::too_many_arguments)]
        fn classify_with_prior_cols_z(
            &mut self,
            sx: usize,
            sy: usize,
            sz: usize,
            resolution_m: f64,
            aabb_min: [f64; 3],
            meas_cols: &[u128],
            kf_cols: &[u128],
            robot_pos: [f64; 3],
            cfg: LocalSurfaceConfig,
            stair_route: Option<&[[f64; 3]]>,
            z_bounds_at: impl Fn(usize, usize, usize) -> Option<(f32, f32)>,
            support_out: &mut [u8],
            obstacle_out: &mut [u8],
        ) -> bool {
            self.classify_with_prior_cols_z_rf(
                sx, sy, sz, resolution_m, aabb_min, meas_cols, kf_cols, kf_cols, robot_pos, cfg,
                stair_route, z_bounds_at, support_out, obstacle_out,
            )
        }
    }

    fn mark_voxel(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
        let idx = (z * sy + y) * sx + x;
        buf[idx >> 3] |= 1u8 << (idx & 7);
    }

    fn has_voxel(buf: &[u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) -> bool {
        let idx = (z * sy + y) * sx + x;
        (buf[idx >> 3] & (1u8 << (idx & 7))) != 0
    }

    #[test]
    fn rejects_step_above_metric_limit_at_coarse_resolution() {
        let (sx, sy, sz, res) = (80usize, 24usize, 32usize, 0.08_f64);
        let aabb_min = [-1.0, -0.96, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let kf = vec![0u8; bytes];
        let step_ix = ((0.80 - aabb_min[0]) / res).round() as usize;

        for step_h in [0.24_f64, 0.25, 0.32] {
            let mut meas = vec![0u8; bytes];
            let mut sup = vec![0u8; bytes];
            let mut obs = vec![0u8; bytes];
            let top_iz = (step_h / res).round() as usize;
            for ix in 0..sx {
                let iz = if ix < step_ix { 0 } else { top_iz };
                for iy in 0..sy {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }

            let mut clf = LocalSurfaceClassifier::default();
            let cfg = LocalSurfaceConfig::default();
            assert!(clf.classify(
                sx,
                sy,
                sz,
                res,
                aabb_min,
                &meas,
                &kf,
                [0.0, 0.0, cfg.support_height_m],
                cfg,
                &mut sup,
                &mut obs,
            ));

            let upper_ix = (step_ix + 4).min(sx - 1);
            let upper_y = sy / 2;
            let admitted = has_voxel(&sup, sx, sy, upper_ix, upper_y, top_iz);
            assert_eq!(
                admitted,
                step_h <= 0.25,
                "step height {step_h:.2} m at {res:.2} m voxels must follow the metric limit"
            );
        }
    }

    #[test]
    fn clears_24x28_occluded_stairs() {
        let (sx, sy, sz, res) = (100usize, 40usize, 50usize, 0.05);
        let aabb_min = [-1.0, -1.0, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            // Omit first cell behind riser to mimic LiDAR tread occlusion shadow.
            let shadowed = x >= 0.80 && ((x - 0.80) % 0.28) < 0.06;
            if shadowed {
                continue;
            }
            for iy in 4..36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        for _ in 0..2 {
            clf.classify(
                sx,
                sy,
                sz,
                res,
                aabb_min,
                &meas,
                &kf,
                [0.0, 0.0, 0.437],
                cfg,
                &mut sup,
                &mut obs,
            );
        }

        let top_ix = ((2.90 - aabb_min[0]) / res) as usize;
        let top_iy = ((0.0 - aabb_min[1]) / res) as usize;
        let top_iz = (1.92 / res).round() as usize;
        assert!(
            has_voxel(&sup, sx, sy, top_ix, top_iy, top_iz),
            "24x28 occluded stair top must remain connected in support"
        );
        for (i, &b) in obs.iter().enumerate() {
            assert_eq!(b, 0, "clean stairs produced unexpected obstacle byte at {i}");
        }
    }

    #[test]
    fn blocks_box_walls_and_top_on_stairs() {
        for (step_h, step_w, bx_lo, bx_hi, bz_lo, bz_hi) in [
            (0.16, 0.28, 1.30, 1.70, 0.48, 0.98),
            (0.24, 0.32, 1.40, 1.80, 0.72, 1.22),
        ] {
            let (sx, sy, sz, res) = (100usize, 60usize, 50usize, 0.05);
            let aabb_min = [-1.0, -1.5, 0.0];
            let bytes = (sx * sy * sz + 7) / 8;
            let mut meas = vec![0u8; bytes];
            let kf = vec![0u8; bytes];
            let mut sup = vec![0u8; bytes];
            let mut obs = vec![0u8; bytes];

            for ix in 6..92 {
                let x = aabb_min[0] + (ix as f64 + 0.5) * res;
                let z_top = if x < 0.80 {
                    0.0
                } else {
                    (((x - 0.80) / step_w).floor() + 1.0) * step_h
                };
                let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
                for iy in 4..56 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                }
            }
            let x0 = ((bx_lo - aabb_min[0]) / res).round() as usize;
            let x1 = ((bx_hi - aabb_min[0]) / res).round() as usize;
            let y0 = ((-0.30 - aabb_min[1]) / res).round() as usize;
            let y1 = ((0.30 - aabb_min[1]) / res).round() as usize;
            let z0 = (bz_lo / res).round() as usize;
            let z1 = (bz_hi / res).round() as usize;
            for ix in x0..=x1 {
                for iy in y0..=y1 {
                    let is_wall = ix == x0 || ix == x1 || iy == y0 || iy == y1;
                    for iz in z0..=z1 {
                        // Mimic vertical ring gaps on walls while filling the solid box top.
                        if iz == z1 || (is_wall && (iz - z0) % 2 == 0) {
                            mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                        }
                    }
                }
            }

            let mut clf = LocalSurfaceClassifier::default();
            clf.classify(
                sx,
                sy,
                sz,
                res,
                aabb_min,
                &meas,
                &kf,
                [0.0, 0.0, 0.437],
                LocalSurfaceConfig::default(),
                &mut sup,
                &mut obs,
            );

            let cx = (x0 + x1) / 2;
            let cy = (y0 + y1) / 2;
            assert!(
                has_voxel(&obs, sx, sy, cx, cy, z1) && !has_voxel(&sup, sx, sy, cx, cy, z1),
                "box top ({step_h}x{step_w}) must be FORBIDDEN_OBSTACLE and excluded from support"
            );
            assert!(
                has_voxel(&obs, sx, sy, x0, cy, z0 + 4),
                "box front wall must be FORBIDDEN_OBSTACLE"
            );
            let flank_iy = ((0.95 - aabb_min[1]) / res) as usize;
            let stair_ix = x0;
            let sx_world = aabb_min[0] + (stair_ix as f64 + 0.5) * res;
            let sz_top = ((((sx_world - 0.80) / step_w).floor() + 1.0) * step_h / res).round() as usize;
            assert!(
                has_voxel(&sup, sx, sy, stair_ix, flank_iy, sz_top)
                    && !has_voxel(&obs, sx, sy, stair_ix, flank_iy, sz_top),
                "flanking stair tread must stay traversable support"
            );
        }
    }

    #[test]
    fn blocks_high_curb_and_overhang() {
        let (sx, sy, sz, res) = (60usize, 30usize, 30usize, 0.05);
        let aabb_min = [-1.0, -0.75, -0.10];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 0..sx {
            for iy in 0..sy {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2); // z = 0.025
            }
        }
        // 0.30 m curb starting at x = 1.0 (ix = 40), rising 6 cells (iz = 2..=8).
        let curb_ix = ((1.0 - aabb_min[0]) / res) as usize;
        for iy in 5..25 {
            for iz in 2..=8 {
                mark_voxel(&mut meas, sx, sy, curb_ix, iy, iz);
            }
        }
        // Overhead lintel 0.35 m above floor at x = -0.45 (ix = 11, iz = 9).
        let ov_ix = ((-0.45 - aabb_min[0]) / res) as usize;
        let ov_iy = 15usize;
        mark_voxel(&mut meas, sx, sy, ov_ix, ov_iy, 9);

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.46],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        assert!(has_voxel(&obs, sx, sy, curb_ix, 15, 8), "30 cm curb must be obstacle");
        assert!(has_voxel(&obs, sx, sy, ov_ix, ov_iy, 9), "low overhang must be obstacle");
    }

    #[test]
    fn preserves_multi_level_decks() {
        let (sx, sy, sz, res) = (80usize, 50usize, 48usize, 0.05);
        let aabb_min = [-1.0, -1.25, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 5..55 {
            for iy in 5..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
                mark_voxel(&mut meas, sx, sy, ix, iy, 32);
                for kz in 10..24 {
                    mark_voxel(&mut kf, sx, sy, ix, iy, kz);
                }
            }
        }
        for ix in 55..70 {
            for iy in 5..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 32);
            }
        }
        for ix in 5..15 {
            for iy in 22..37 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        for ix in 5..70 {
            for iy in 37..42 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 2);
            }
        }
        for step in 0..=15 {
            let iy = 22 + step;
            let iz = 32 - step * 2;
            for ix in 55..70 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.25, -0.65, 0.562],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        assert!(
            has_voxel(&sup, sx, sy, 25, 12, 2) && has_voxel(&sup, sx, sy, 25, 12, 32),
            "both stacked decks at same (x, y) must stay simultaneously in support_out"
        );
    }

    #[test]
    fn cliff_dropoff_blocks_standing_disc_and_bridge() {
        let (sx, sy, sz, res) = (50usize, 40usize, 30usize, 0.05);
        let aabb_min = [-1.0, -1.0, 0.0];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let edge_ix = ((0.15 - aabb_min[0]) / res) as usize;
        for ix in 4..=edge_ix {
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 10); // floor at z = 0.525
            }
        }
        // Confirmed air past the cliff edge below rz_foot - 1 (iz = 2..=8).
        for ix in (edge_ix + 1)..46 {
            for iy in 6..34 {
                for iz in 2..=8 {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.962],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );
        let beyond_ix = ((0.30 - aabb_min[0]) / res) as usize;
        let cy = ((-aabb_min[1]) / res) as usize;
        assert!(
            !has_voxel(&sup, sx, sy, beyond_ix, cy, 10),
            "confirmed known_free drop-off inside standing disc must NOT receive synthetic support"
        );
    }

    #[test]
    fn clears_noisy_24x28_stairs_blocks_box() {
        let (sx, sy, sz, res) = (100usize, 70usize, 60usize, 0.05);
        let aabb_min = [-1.0, -1.75, -0.50];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let z_lo = ((z_top - 0.12 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let z_hi = ((z_top + 0.06 - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let stair_rel = x - 0.80;
            let step_idx = if stair_rel >= 0.0 {
                (stair_rel / 0.28).floor() as isize
            } else {
                -1
            };
            let near_riser = (-0.06..=0.06).contains(&(stair_rel - (step_idx.max(0) as f64) * 0.28));
            for iy in 6..64 {
                for iz in z_lo..=z_hi {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
                // Fill noisy 8-cell riser connecting previous lower tread into this tread.
                if near_riser && step_idx >= 0 {
                    let prev_top = (step_idx as f64) * 0.24;
                    let r_lo = ((prev_top - 0.12 - aabb_min[2]) / res)
                        .floor()
                        .clamp(0.0, (sz - 1) as f64) as usize;
                    for iz in r_lo..=z_hi {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        // Stray subsurface noise 7 cells beneath Step 1 top without known_free separating them.
        let s1_ix = ((0.95 - aabb_min[0]) / res) as usize;
        let sub_iz = ((-0.05 - aabb_min[2]) / res) as usize;
        let flank_iy = ((0.80 - aabb_min[1]) / res) as usize;
        mark_voxel(&mut meas, sx, sy, s1_ix, flank_iy, sub_iz);

        // 0.50 m tall box on Step 2 (z = 0.48..0.98) blocking the stair centerline.
        let bx0 = ((1.08 - aabb_min[0]) / res).round() as usize;
        let bx1 = ((1.36 - aabb_min[0]) / res).round() as usize;
        let by0 = ((-0.30 - aabb_min[1]) / res).round() as usize;
        let by1 = ((0.30 - aabb_min[1]) / res).round() as usize;
        let bz0 = ((0.48 - aabb_min[2]) / res).round() as usize;
        let bz1 = ((0.98 - aabb_min[2]) / res).round() as usize;
        for ix in bx0..=bx1 {
            for iy in by0..=by1 {
                for iz in bz0..=bz1 {
                    if ix == bx0 || ix == bx1 || iy == by0 || iy == by1 || iz == bz1 {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, 0.437],
            LocalSurfaceConfig::default(),
            &mut sup,
            &mut obs,
        );

        let s3_ix = ((1.50 - aabb_min[0]) / res) as usize;
        let s3_top_iz = ((0.72 + 0.06 - aabb_min[2]) / res).floor() as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, flank_iy, s3_top_iz)
                || has_voxel(&sup, sx, sy, s3_ix, flank_iy, s3_top_iz - 1),
            "flanking noisy 24x28 stair tread up to Step 3 must remain in support_out"
        );
        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.24
            };
            let z_hi = ((z_top + 0.06 - aabb_min[2]) / res)
                .floor()
                .clamp(0.0, (sz - 1) as f64) as usize;
            // Tread top and thin slab thickness (<= 0.15 m) produce zero false obstacles.
            for iz in z_hi.saturating_sub(3)..=z_hi {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, flank_iy, iz),
                    "flanking noisy 24x28 stair tread must produce zero obstacle voxels (hit ix={ix} iz={iz})"
                );
            }
        }
        // Subsurface return 0.35 m below Step 1 (identical geometry to a stair soffit) stays in obs.
        assert!(
            has_voxel(&obs, sx, sy, s1_ix, flank_iy, sub_iz),
            "subsurface/soffit voxel 0.35 m below stair tread must remain solid in obs"
        );
        let box_cy = (by0 + by1) / 2;
        assert!(
            has_voxel(&obs, sx, sy, (bx0 + bx1) / 2, box_cy, bz1)
                && !has_voxel(&sup, sx, sy, (bx0 + bx1) / 2, box_cy, bz1),
            "box top on Step 2 must be obstacle and excluded from support"
        );
        assert!(
            has_voxel(&obs, sx, sy, bx0, box_cy, bz0 + 4),
            "box front wall on Step 2 must remain FORBIDDEN_OBSTACLE"
        );
    }

    #[test]
    fn bridges_occluded_downhill_tread() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min: [f64; 3] = [-1.0, -1.0, -0.20];
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // 24x28 stair treads with a 2-cell riser shadow behind Step 4 (x in [1.54, 1.64)).
        // Place robot >0.65 m past the lip so Pass 2's underbody disc does not mask Pass 3 bridging.
        let s3_iz = ((0.72 - aabb_min[2]) / res).round() as usize;
        let s4_iz = ((0.96 - aabb_min[2]) / res).round() as usize;
        for ix in 20..76 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let (step_iz, keep) = if x < 1.36 {
                (((0.48 - aabb_min[2]) / res).round() as usize, true)
            } else if x < 1.64 {
                (s3_iz, x < 1.54)
            } else {
                (s4_iz, true)
            };
            if !keep {
                continue;
            }
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, step_iz);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [2.35, 0.0, 0.96 + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        );

        let cy = ((-aabb_min[1]) / res) as usize;
        let s3_ix = ((1.45 - aabb_min[0]) / res) as usize;
        let gap_ix = ((1.57 - aabb_min[0]) / res) as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "2-cell shadowed lower tread behind climbing robot must stay in support"
        );
        assert!(
            has_voxel(&sup, sx, sy, gap_ix, cy, s3_iz) && !has_voxel(&sup, sx, sy, gap_ix, cy, s4_iz),
            "shadowed downhill gap must fill at lower tread height, not upper lip"
        );
        let s3_lo = ((1.36 - aabb_min[0]) / res) as usize;
        let s3_hi = ((1.64 - aabb_min[0]) / res) as usize;
        for ix in s3_lo..s3_hi {
            for iz in 0..sz {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, cy, iz),
                    "shadowed lower stair tread must produce zero obstacle voxels (ix={ix} iz={iz})"
                );
            }
        }

        // Confirmed known_free strictly below the lower tread (real cliff/overhang void)
        // blocks downhill bridging, whereas open air above s3_iz in front of the riser does not.
        let kf_ix = ((1.61 - aabb_min[0]) / res) as usize;
        for iy in 6..34 {
            mark_voxel(&mut kf, sx, sy, kf_ix, iy, s3_iz - 1);
            mark_voxel(&mut kf, sx, sy, kf_ix, iy, s3_iz - 2);
        }
        clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [2.35, 0.0, 0.96 + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        );
        assert!(
            !has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "confirmed air below lip must prevent downhill bridging"
        );
    }

    // Live descending-stair LiDAR rays cross open air above the lip grazing line `z1 - m`
    // while observing the lower tread; that air must not block downhill stair bridging.
    #[test]
    fn bridges_descending_stair_with_live_lidar_rays() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min: [f64; 3] = [-1.0, -1.0, -0.20];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let s3_iz = ((0.76 - aabb_min[2]) / res).round() as usize;
        let s4_iz = ((0.96 - aabb_min[2]) / res).round() as usize;
        for ix in 20..76 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let (step_iz, keep) = if x < 1.54 {
                (s3_iz, true)
            } else if x < 1.69 {
                (s3_iz, false)
            } else {
                (s4_iz, true)
            };
            if !keep {
                continue;
            }
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, step_iz);
            }
        }
        // Mark known_free along steep descending nose-LiDAR rays (> 45 deg down) above s3_iz.
        let lip_ix = ((1.69 - aabb_min[0]) / res).ceil() as usize;
        for iy in 6..34 {
            mark_voxel(&mut kf, sx, sy, lip_ix - 1, iy, s4_iz - 1);
            mark_voxel(&mut kf, sx, sy, lip_ix - 1, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 1);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 2, iy, s4_iz - 3);
            mark_voxel(&mut kf, sx, sy, lip_ix - 3, iy, s4_iz - 2);
            mark_voxel(&mut kf, sx, sy, lip_ix - 3, iy, s4_iz - 3);
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [2.40, 0.0, 0.96 + cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let cy = ((-aabb_min[1]) / res) as usize;
        let s3_ix = ((1.45 - aabb_min[0]) / res) as usize;
        assert!(
            has_voxel(&sup, sx, sy, s3_ix, cy, s3_iz),
            "descending stair tread observed through live LiDAR air must reach support"
        );
        assert!(
            !has_voxel(&obs, sx, sy, s3_ix, cy, s3_iz),
            "descending stair tread must not be dumped into obstacle_bits"
        );
    }

    // Sparse flat LiDAR rings (0.25 m apart at 5 cm voxels) stay connected as floor support
    // instead of becoming obstacle voxels, while confirmed known_free underneath still blocks.
    #[test]
    fn bridges_sparse_floor_rings() {
        let (sx, sy, sz, res) = (80usize, 40usize, 24usize, 0.05_f64);
        let aabb_min = [-0.5, -1.0, -0.30];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let fz = ((0.0 - aabb_min[2]) / res).round() as usize;

        for ix in (0..sx).step_by(5) {
            for iy in (2..sy - 2).step_by(5) {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let far_ix = 50usize; // x = 2.0 m, well outside the 0.65 m underbody seed disc
        let cy = 22usize;
        assert!(has_voxel(&sup, sx, sy, far_ix, cy, fz), "sparse 0.25 m floor ring must reach support");
        assert!(obs.iter().all(|&b| b == 0), "sparse flat floor must emit zero obstacle voxels");

        // Confirmed known_free trench below floor level stops flat ring bridging across the trench.
        for iy in 0..sy {
            for iz in (fz - 4)..=(fz - 2) {
                mark_voxel(&mut kf, sx, sy, 32, iy, iz);
            }
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, far_ix, cy, fz),
            "known_free trench below floor must stop flat bridging"
        );
    }

    // Open-underside floating stairs and thin elevated decks over previously scanned lower-floor
    // known_free must bridge 1-cell riser/ring shadows without turning upper treads into obstacles,
    // while plane-piercing stairwell openings on the elevated deck remain blocked.
    #[test]
    fn floating_stair_and_deck_over_air() {
        let (sx, sy, sz, res) = (80usize, 40usize, 50usize, 0.05_f64);
        let aabb_min = [-0.5, -1.0, -0.10];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let z_ix = |z: f64| ((z - aabb_min[2]) / res).round() as usize;
        let f1_iz = z_ix(0.0);
        let s4_iz = z_ix(0.45);
        let s5_iz = z_ix(0.56);
        // Scanned Floor 1 + open room air beneath floating Steps 4 and 5.
        for ix in 10..70 {
            for iy in 6..34 {
                mark_voxel(&mut meas, sx, sy, ix, iy, f1_iz);
                for iz in (f1_iz + 1)..s4_iz {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        // Floating Step 4 (ix 12..=36) and Step 5 (ix 38..=56) with 1-cell riser shadow at ix=37,
        // placed >0.65 m ahead of robot_pos (ix=18.5) so Pass 2's disc does not mask Pass 3.
        for iy in 8..32 {
            for ix in 12..=36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, s4_iz);
            }
            for ix in 38..=56 {
                mark_voxel(&mut meas, sx, sy, ix, iy, s5_iz);
            }
        }
        // Horizontal Floor 1 rays underneath Step 5's soffit fill `[s4_iz, s5_iz - 1]` in the
        // riser shadow column ix=37 without piercing Step 5's solid tread `s5_iz`.
        for iy in 8..32 {
            for iz in s4_iz..s5_iz {
                mark_voxel(&mut kf, sx, sy, 37, iy, iz);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        let robot_pos = [aabb_min[0] + 18.5 * res, 0.0, 0.45 + cfg.support_height_m];
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        let cy = 20usize;
        assert!(
            has_voxel(&sup, sx, sy, 42, cy, s5_iz),
            "floating Step 5 over scanned Floor 1 under-soffit air must bridge into support"
        );
        assert!(
            !has_voxel(&obs, sx, sy, 42, cy, s5_iz),
            "floating Step 5 must not be dumped into obstacle_bits"
        );

        // Air at z2 (s5_iz) in riser gap column ix=37 (any ray hitting Step 5's riser passes
        // through it) must NOT kill uphill bridging from Step 4 -> Step 5.
        for iy in 8..32 {
            mark_voxel(&mut kf, sx, sy, 37, iy, s5_iz);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(
            has_voxel(&sup, sx, sy, 42, cy, s5_iz),
            "uphill riser air at z2 must NOT veto Step 4 -> Step 5 bridging"
        );

        // Plane-piercing stairwell opening through the FLAT elevated deck (dz=0 at ix=46)
        // must still stay strictly blocked!
        for iy in 8..32 {
            let lin = (s5_iz * sy + iy) * sx + 46;
            meas[lin >> 3] &= !(1u8 << (lin & 7));
            mark_voxel(&mut kf, sx, sy, 46, iy, s5_iz);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, 50, cy, s5_iz),
            "plane-piercing opening in flat elevated deck must stay blocked"
        );
    }

    // Stair treads flanked by side-wall rims at tread height stay walkable support, while
    // occluded uphill treads tolerate riser-height voxels and single-cell grazing air.
    #[test]
    fn keeps_walled_treads_and_uphill_riser_noise() {
        let (sx, sy, sz, res) = (100usize, 50usize, 50usize, 0.05_f64);
        let aabb_min = [-1.0, -1.25, 0.0];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 6..92 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.20
            };
            let iz_top = (z_top / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            let step_idx = if x >= 0.80 { ((x - 0.80) / 0.28).floor() as usize } else { 0 };
            let shadowed = x >= 0.80 && ((x - 0.80) % 0.28) < 0.06;
            for iy in 14..36 {
                if !shadowed {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                }
            }
            // Side cheek-wall rims at iy=13 and iy=36 flush with each tread's height.
            if x >= 0.80 && step_idx <= 4 {
                for iz in 0..=iz_top {
                    mark_voxel(&mut meas, sx, sy, ix, 13, iz);
                    mark_voxel(&mut meas, sx, sy, ix, 36, iz);
                }
            }
        }
        // Tall riser-face column (wall_rim, not a candidate) plus single-cell grazing known_free
        // at z1-1 before Step 3 (x=1.36) forces Pass 3 bridging past gap_ix.
        let gap_ix = ((1.36 - aabb_min[0]) / res).floor() as usize;
        let s2_iz = (0.40_f64 / res).round() as usize;
        for iy in 14..36 {
            for iz in 0..=(s2_iz + 2) {
                mark_voxel(&mut meas, sx, sy, gap_ix, iy, iz);
            }
            mark_voxel(&mut kf, sx, sy, gap_ix, iy, s2_iz - 1);
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        let s2_ix = ((1.20 - aabb_min[0]) / res) as usize;
        let s4_ix = ((1.80 - aabb_min[0]) / res) as usize;
        let s4_iz = (0.80_f64 / res).round() as usize;
        assert!(
            has_voxel(&sup, sx, sy, s2_ix, 14, s2_iz) && !has_voxel(&obs, sx, sy, s2_ix, 14, s2_iz),
            "tread cell right next to flush side wall rim must stay walkable"
        );
        assert!(
            has_voxel(&obs, sx, sy, s2_ix, 13, s2_iz) && !has_voxel(&sup, sx, sy, s2_ix, 13, s2_iz),
            "side wall rim itself must remain obstacle"
        );
        assert!(
            has_voxel(&sup, sx, sy, s4_ix, 25, s4_iz),
            "uphill tread behind riser voxel and z1-1 grazing ray must stay connected"
        );
        assert!(
            !has_voxel(&obs, sx, sy, gap_ix, 25, s2_iz + 1)
                && !has_voxel(&obs, sx, sy, gap_ix, 25, s2_iz + 2),
            "bridged stair riser voxels must not be dumped into obstacle_bits"
        );

        // Real overhang above z2 blocks bridging across the gap column.
        for iy in 14..36 {
            mark_voxel(&mut meas, sx, sy, gap_ix, iy, s2_iz + 8);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, s4_ix, 25, s4_iz),
            "genuine overhang above z2 must still block uphill bridging"
        );
    }

    // Production 8 cm voxels with 15 cm risers (quantizing to dz=1..2) and solid riser faces
    // must keep the entire staircase walkable with zero false obstacles.
    #[test]
    fn clears_15cm_stairs_at_8cm_voxels() {
        let (sx, sy, sz, res) = (80usize, 36usize, 40usize, 0.08_f64);
        let aabb_min = [-1.0, -1.44, -0.24];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        for ix in 4..74 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let (z_prev, z_top) = if x < 0.80 {
                (0.0, 0.0)
            } else {
                let s = ((x - 0.80) / 0.28).floor();
                (s * 0.15, (s + 1.0) * 0.15)
            };
            let iz_top = ((z_top - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let iz_prev = ((z_prev - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            let on_riser = x >= 0.80 && ((x - 0.80) % 0.28) < 0.08;
            // Narrow 0.88 m stairwell (11 cells) with side walls at iy=12 and iy=24.
            for iy in 13..24 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                if on_riser {
                    for iz in iz_prev..=iz_top {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
            for iz in iz_top..=(iz_top + 12).min(sz - 1) {
                mark_voxel(&mut meas, sx, sy, ix, 12, iz);
                mark_voxel(&mut meas, sx, sy, ix, 24, iz);
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        ));
        let s5_ix = ((2.20 - aabb_min[0]) / res) as usize;
        let cy = 18usize;
        let s5_iz = ((0.90 - aabb_min[2]) / res).floor() as usize;
        assert!(
            has_voxel(&sup, sx, sy, s5_ix, cy, s5_iz)
                || has_voxel(&sup, sx, sy, s5_ix, cy, s5_iz.saturating_sub(1)),
            "15 cm stairs at 8 cm voxels must stay connected in support_out"
        );
        for ix in 6..58 {
            for iz in 0..sz {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, cy, iz),
                    "clean 15 cm stairs at 8 cm voxels emitted false obstacle at ix={ix} iz={iz}"
                );
            }
        }
    }

    // TGS-Planner Eq. 11-12 prior-route protection keeps occluded/drifted 8 cm mapped stairs
    // in support_out while preserving a 22 cm box standing on Step 2 as a hard obstacle.
    #[test]
    fn prior_route_protects_stairs_keeps_box() {
        let (sx, sy, sz, res) = (80usize, 36usize, 40usize, 0.08_f64);
        let aabb_min = [-1.0, -1.44, -0.24];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let cfg = LocalSurfaceConfig::default();

        // Simulate +0.08 m vertical drift plus a 0.24 m occluded riser shadow before Step 3
        // (bridged purely by 3D geometric BFS without a route-corridor hack).
        let z_drift = 0.08_f64;
        for ix in 4..68 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            if (1.36..1.60).contains(&x) {
                continue;
            }
            let z_top = if x < 0.80 {
                z_drift
            } else {
                (((x - 0.80) / 0.28).floor() + 1.0) * 0.16 + z_drift
            };
            let iz_top = ((z_top - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 10..26 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
            }
        }
        // 40 cm obstacle box (> max_step_height_m) sitting on Step 5 (x=2.36..2.60, y=-0.16..0.16).
        let bx0 = ((2.36 - aabb_min[0]) / res) as usize;
        let bx1 = ((2.60 - aabb_min[0]) / res) as usize;
        let s5_z = 6.0 * 0.16 + z_drift;
        let box_iz0 = ((s5_z - aabb_min[2]) / res).floor() as usize;
        let box_iz1 = ((s5_z + 0.40 - aabb_min[2]) / res).floor() as usize;
        for ix in bx0..=bx1 {
            for iy in 16..=20 {
                for iz in box_iz0..=box_iz1 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }

        let mut route = vec![[0.0, 0.0, cfg.support_height_m], [0.80, 0.0, cfg.support_height_m]];
        for s in 1..=10 {
            route.push([0.80 + (s as f64 - 0.5) * 0.28, 0.0, s as f64 * 0.16 + cfg.support_height_m]);
        }

        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify_with_prior_z(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, z_drift + cfg.support_height_m],
            cfg,
            Some(&route),
            |_, _, _| None,
            &mut sup,
            &mut obs,
        ));

        // Disconnected Step 5 flank is rescued into support_out (zero obstacle voxels).
        let flank_iy = 13usize;
        assert!(
            has_voxel(&sup, sx, sy, bx0, flank_iy, box_iz0)
                && !has_voxel(&obs, sx, sy, bx0, flank_iy, box_iz0),
            "prior-route stair corridor must rescue clean occluded stairs into support"
        );
        // Box standing on Step 5 centerline stays a hard obstacle.
        assert!(
            has_voxel(&obs, sx, sy, bx0, 18, box_iz1),
            "real box sitting above stair tread must stay in obstacle_out"
        );
    }

    // Bug 5: on multi-floor routes where an upper-floor flat walkway passes directly over an
    // active lower stair flight (and columns carry multi-level support), protect_stair_route_corridor
    // must align bz across the full support list and protect the lower flight without shadowing.
    #[test]
    fn prior_route_stacked_floors() {
        let (sx, sy, sz, res) = (80usize, 36usize, 48usize, 0.08_f64);
        let aabb_min = [-1.0, -1.44, -0.24];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let cfg = LocalSurfaceConfig::default();

        let z_drift = 0.08_f64;
        let f2_z = 2.24_f64 + z_drift;
        let f2_iz = ((f2_z - aabb_min[2]) / res).floor() as usize;
        for ix in 4..68 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            // Occluded riser shadow bridged cleanly by 3D geometric BFS beneath upper slab.
            if !(1.36..1.60).contains(&x) {
                let z_top = if x < 0.80 {
                    z_drift
                } else {
                    (((x - 0.80) / 0.28).floor() + 1.0) * 0.16 + z_drift
                };
                let iz_top =
                    ((z_top - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
                for iy in 10..26 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                }
            }
            // Upper-floor flat slab directly overhead inside local Z window, separated by room air.
            for iy in 10..26 {
                mark_voxel(&mut meas, sx, sy, ix, iy, f2_iz);
                mark_voxel(&mut kf, sx, sy, ix, iy, f2_iz - 2);
            }
        }
        // 40 cm obstacle box (> max_step_height_m) sitting on Step 5 centerline.
        let bx0 = ((2.36 - aabb_min[0]) / res) as usize;
        let bx1 = ((2.60 - aabb_min[0]) / res) as usize;
        let s5_z = 6.0 * 0.16 + z_drift;
        let box_iz0 = ((s5_z - aabb_min[2]) / res).floor() as usize;
        let box_iz1 = ((s5_z + 0.40 - aabb_min[2]) / res).floor() as usize;
        for ix in bx0..=bx1 {
            for iy in 16..=20 {
                for iz in box_iz0..=box_iz1 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }

        // Route climbs Floor 1 stairs, turns around, and returns along a flat Floor 2 walkway
        // directly above the exact same XY (y = 0.0).
        let mut route = vec![[0.0, 0.0, cfg.support_height_m], [0.80, 0.0, cfg.support_height_m]];
        for s in 1..=14 {
            route.push([
                0.80 + (s as f64 - 0.5) * 0.28,
                0.0,
                s as f64 * 0.16 + cfg.support_height_m,
            ]);
        }
        for k in 0..=10 {
            let x = 3.60 - (k as f64) * 0.35;
            route.push([x, 0.0, 2.24 + cfg.support_height_m]);
        }

        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify_with_prior_z(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, z_drift + cfg.support_height_m],
            cfg,
            Some(&route),
            |_, _, _| None,
            &mut sup,
            &mut obs,
        ));

        assert!(
            has_voxel(&sup, sx, sy, bx0, 13, box_iz0) && !has_voxel(&obs, sx, sy, bx0, 13, box_iz0),
            "upper-floor flat walkway must not shadow lower stair flight protection"
        );
        assert!(
            has_voxel(&obs, sx, sy, bx0, 18, box_iz1),
            "box on lower stair tread must remain obstacle on multi-floor route"
        );
    }

    // Configured max_occluded_bridge_m strictly bounds stair shadow bridging (0 disables it).
    #[test]
    fn honors_max_occluded_bridge_m() {
        let (sx, sy, sz, res) = (80usize, 30usize, 40usize, 0.05_f64);
        let aabb_min = [-1.0, -0.75, 0.0];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Floor up to ix=36 (x=0.825), 4-cell shadow (0.25 m center-to-center span), step at ix>=41.
        for iy in 6..24 {
            for ix in 6..=36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 0);
            }
            for ix in 41..66 {
                mark_voxel(&mut meas, sx, sy, ix, iy, 4);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let robot = [0.0, 0.0, 0.39];
        for (bridge_m, expect_bridged) in [(0.0, false), (0.15, false), (0.30, true)] {
            let cfg = LocalSurfaceConfig {
                max_occluded_bridge_m: bridge_m,
                ..LocalSurfaceConfig::default()
            };
            assert!(clf.classify(sx, sy, sz, res, aabb_min, &meas, &kf, robot, cfg, &mut sup, &mut obs));
            assert_eq!(
                has_voxel(&sup, sx, sy, 45, 15, 4),
                expect_bridged,
                "bridge_m={bridge_m} expected bridged={expect_bridged}"
            );
        }
    }

    // Default config bridges sparse 0.48 m outdoor ground gaps and 0.50 m stair shadows
    // while keeping known_free trenches blocked.
    #[test]
    fn bridges_outdoor_sparse_ground() {
        let (sx, sy, sz, res) = (80usize, 30usize, 32usize, 0.08_f64);
        let aabb_min = [-1.0, -1.20, -0.32];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let fz = ((0.0 - aabb_min[2]) / res).round() as usize;

        // Sparse 6-cell (0.48 m) flat floor rings plus a 7-cell (0.56 m) occluded stair step.
        for iy in 6..24 {
            for ix in (6..=36).step_by(6) {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
            for ix in 43..56 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz + 2);
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(has_voxel(&sup, sx, sy, 36, 15, fz), "0.48 m sparse outdoor ground must bridge");
        assert!(has_voxel(&sup, sx, sy, 45, 15, fz + 2), "0.56 m occluded stair shadow must bridge");

        // Confirmed known_free trench below floor blocks flat outdoor bridging.
        for iy in 0..sy {
            for iz in (fz - 3)..=(fz - 2) {
                mark_voxel(&mut kf, sx, sy, 33, iy, iz);
            }
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg, &mut sup, &mut obs,
        ));
        assert!(!has_voxel(&sup, sx, sy, 36, 15, fz), "known_free trench must reject outdoor bridge");
    }

    // Long flat outdoor route skips stair corridor arc-length construction in O(1) work.
    #[test]
    fn flat_route_skips_corridor() {
        let (sx, sy, sz, res) = (40usize, 40usize, 24usize, 0.08_f64);
        let aabb_min = [-1.6, -1.6, -0.32];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let fz = ((0.0 - aabb_min[2]) / res).round() as usize;
        for iy in 8..32 {
            for ix in 8..32 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        let route: Vec<[f64; 3]> = (0..1000).map(|i| [i as f64 * 0.25, 0.0, 0.39]).collect();
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify_with_prior_z(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg,
            Some(&route), |_, _, _| None, &mut sup, &mut obs,
        ));
        assert!(has_voxel(&sup, sx, sy, 20, 20, fz), "flat floor must stay support with prior route");
        assert!(obs.iter().all(|&b| b == 0), "clean flat floor must emit zero obstacle voxels");
    }

    // Multi-floor indoor lobby (8 cm voxels, 5 cm floor noise, overhead 2nd floor, handrail
    // trim at +0.64 m, and an isolated 6-face known-free mid-air speckle) must keep floor and
    // stair treads as support with zero full-body collision, while walls, curbs, connected low
    // overhangs, and unobserved lintels remain obstacles.
    #[test]
    fn indoor_lobby_trim_and_speckle() {
        use lingtu_nav_geom::scan_grid::{
            BodyProfile3d, LtScanGridConfig, ScanBitmaps, ScanGrid,
        };

        let (sx, sy, sz, res) = (64usize, 48usize, 48usize, 0.08_f64);
        let aabb_min = [-2.56, -1.92, -0.80];
        let aabb_max = [
            aabb_min[0] + sx as f64 * res,
            aabb_min[1] + sy as f64 * res,
            aabb_min[2] + sz as f64 * res,
        ];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Lobby floor at z ~ -0.40 m (iz = 5, with +-5 cm jitter -> iz 5..6) and 2nd floor at +2.0 m.
        let fz = 5usize;
        let ceil_z = 35usize;
        for iy in 4..44 {
            for ix in 4..44 {
                let jitter = usize::from((ix + iy) % 5 == 0);
                mark_voxel(&mut meas, sx, sy, ix, iy, fz + jitter);
                if jitter == 1 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, fz);
                }
                mark_voxel(&mut meas, sx, sy, ix, iy, ceil_z);
                for kz in (fz + 2)..(fz + 14) {
                    mark_voxel(&mut kf, sx, sy, ix, iy, kz);
                }
            }
        }
        // Overhead handrail/trim at +0.64 m (iz = fz + 8) across lobby side; floor below must stay support.
        for ix in 16..34 {
            mark_voxel(&mut meas, sx, sy, ix, 26, fz + 8);
            mark_voxel(&mut meas, sx, sy, ix, 27, fz + 8);
        }
        // Stairwell ascending in +X for ix >= 44 with side handrail at +0.64 m above each tread.
        for step in 0..4 {
            let step_z = fz + (step + 1) * 2;
            let x0 = 44 + step * 4;
            for ix in x0..(x0 + 4).min(sx - 2) {
                for iy in 18..30 {
                    mark_voxel(&mut meas, sx, sy, ix, iy, step_z);
                }
                mark_voxel(&mut meas, sx, sy, ix, 18, step_z + 8);
                mark_voxel(&mut meas, sx, sy, ix, 29, step_z + 8);
            }
        }
        // Isolated 6-face known-free mid-air dust speckle at +0.48 m (iz = fz + 6) right over robot.
        let (rx_i, ry_i) = (32usize, 24usize);
        let speckle_z = fz + 6;
        mark_voxel(&mut meas, sx, sy, rx_i, ry_i, speckle_z);
        // Solid wall at ix = 8, 40 cm vertical box at (20..23, 14..17), and connected low beam at +0.48 m.
        for iy in 6..42 {
            for iz in fz..(fz + 20) {
                mark_voxel(&mut meas, sx, sy, 8, iy, iz);
            }
        }
        for iy in 14..18 {
            for ix in 20..24 {
                for iz in fz..=(fz + 5) {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }
        for ix in 10..15 {
            mark_voxel(&mut meas, sx, sy, ix, 24, fz + 6);
            mark_voxel(&mut meas, sx, sy, ix, 25, fz + 6);
        }
        // Single-voxel lintel at same height (+0.48 m) in unknown space (kf=0) must stay obstacle.
        let (lx, ly, lz) = (36usize, 12usize, fz + 6);
        for dz in -1_isize..=1 {
            for dy in -1_isize..=1 {
                for dx in -1_isize..=1 {
                    let lin = (((lz as isize + dz) as usize) * sy + (ly as isize + dy) as usize) * sx
                        + (lx as isize + dx) as usize;
                    kf[lin >> 3] &= !(1u8 << (lin & 7));
                }
            }
        }
        mark_voxel(&mut meas, sx, sy, lx, ly, lz);

        let floor_z = aabb_min[2] + (fz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig {
            support_height_m: 0.35,
            headroom_m: 0.65,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            max_occluded_bridge_m: 0.56,
        };
        let robot_pos = [
            aabb_min[0] + (rx_i as f64 + 0.5) * res,
            aabb_min[1] + (ry_i as f64 + 0.5) * res,
            floor_z + cfg.support_height_m,
        ];
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));

        // Floor under overhead trim (both jittered and flat cells), floor under speckle,
        // and stair treads under handrail stay support without leaking floor voxels into obs.
        assert!(has_voxel(&sup, sx, sy, 24, 26, fz + 1), "jittered lobby floor under +0.64 m trim must be support");
        assert!(has_voxel(&sup, sx, sy, 25, 26, fz), "flat lobby floor under +0.64 m trim must be support");
        assert!(
            !has_voxel(&obs, sx, sy, 24, 26, fz)
                && !has_voxel(&obs, sx, sy, 24, 26, fz + 1)
                && !has_voxel(&obs, sx, sy, 25, 26, fz),
            "lobby floor under +0.64 m trim must not leak into obs"
        );
        assert!(has_voxel(&sup, sx, sy, rx_i, ry_i, fz), "floor under dust speckle must be support");
        assert!(!has_voxel(&obs, sx, sy, rx_i, ry_i, speckle_z), "isolated 6-face kf dust speckle must be ignored");
        assert!(has_voxel(&sup, sx, sy, 46, 18, fz + 2), "stair tread under side handrail must be support");
        assert!(has_voxel(&sup, sx, sy, 50, 29, fz + 4), "upper stair tread under handrail must be support");

        // Real overhead trim, 2nd floor, wall, 40 cm box, connected low beam, and kf=0 lintel stay obs.
        assert!(has_voxel(&obs, sx, sy, 24, 26, fz + 8), "overhead trim voxel itself must stay obs");
        assert!(has_voxel(&obs, sx, sy, rx_i, ry_i, ceil_z), "2nd floor slab must stay obs");
        assert!(has_voxel(&obs, sx, sy, 8, 24, fz + 4), "lobby wall must stay obs");
        assert!(has_voxel(&obs, sx, sy, 22, 16, fz + 5), "40 cm vertical box top must stay obs");
        assert!(has_voxel(&obs, sx, sy, 12, 24, fz + 6), "connected low overhang beam must stay obs");
        assert!(has_voxel(&obs, sx, sy, lx, ly, lz), "lintel in unknown space (kf=0) must stay obs");

        // Full-body 3D occupancy must be clear at robot start pose and hit when entering low beam.
        let bp = BodyProfile3d {
            support_height_m: cfg.support_height_m,
            upper_half_length_m: 0.38,
            upper_half_width_m: 0.18,
            upper_clearance_below_m: 0.10,
            upper_clearance_above_m: 0.24,
            lower_half_length_m: 0.38,
            lower_half_width_m: 0.16,
            wheel_ground_margin_m: 0.06,
            wheelbase_half_m: 0.25,
            track_half_m: 0.14,
            max_step_height_m: 0.25,
            max_climb_pitch_rad: 0.75,
        };
        let gcfg = LtScanGridConfig {
            valid: 1, check_obstacle: 1, collision_valid: 1, allow_boundary_departure: 1,
            cylinder_offset: 0.19, cylinder_radius: 0.25,
            clearance_below: 0.10, clearance_above: 0.24,
            prediction_age_s: 0.0, prediction_horizon_s: 0.0,
            size_x: sx as i32, size_y: sy as i32, size_z: sz as i32, resolution: res,
            aabb_min, aabb_max,
        };
        let inf = vec![0u8; bytes];
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new()).with_body_profile(bp);
        let view = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf);
        assert_eq!(
            view.full_body_occupancy_3d(robot_pos, 0.0, 0.0, 0.0),
            0,
            "lobby start pose must not false-collide on noisy floor or isolated dust speckle"
        );
        let under_beam = [
            aabb_min[0] + (12.0 + 0.5) * res,
            aabb_min[1] + (24.0 + 0.5) * res,
            floor_z + cfg.support_height_m,
        ];
        assert_eq!(
            view.full_body_occupancy_3d(under_beam, 0.0, 0.0, 0.0),
            1,
            "connected low overhang beam must still trigger upper-body collision"
        );
    }

    // Solid outdoor ground with grazing known_free rays below floor must close small enclosed
    // pinholes (1x1, 2x2, 1x3 ring slits) while keeping 3x3 pits, full-width trenches, cliffs,
    // and pierced floating-deck openings open.
    #[test]
    fn sparse_ground_pinhole_vs_pit() {
        let (sx, sy, sz, res) = (64usize, 48usize, 32usize, 0.08_f64);
        let aabb_min = [-2.56, -1.92, -1.28];
        let bytes = (sx * sy * sz).div_ceil(8);
        let fz = 16usize;
        let floor_z = aabb_min[2] + (fz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig::default();
        let robot_pos = [0.0, 0.0, floor_z + cfg.support_height_m];

        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let clear_voxel = |buf: &mut [u8], ix: usize, iy: usize, iz: usize| {
            let lin = (iz * sy + iy) * sx + ix;
            buf[lin >> 3] &= !(1u8 << (lin & 7));
        };

        // Solid outdoor road spanning x in 6..54, y in 6..42 (cliff at x >= 54).
        for iy in 6..42 {
            for ix in 6..54 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        // 1. Enclosed 2x2 pinhole at (20..22, 20..22) with grazing sub-ground known_free.
        for iy in 20..22 {
            for ix in 20..22 {
                clear_voxel(&mut meas, ix, iy, fz);
                for iz in (fz - 4)..=(fz - 1) {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        // 2. Enclosed 1x3 horizontal ring slit at (36..39, 24) with grazing sub-ground kf.
        for ix in 36..39 {
            clear_voxel(&mut meas, ix, 24, fz);
            for iz in (fz - 4)..=(fz - 1) {
                mark_voxel(&mut kf, sx, sy, ix, 24, iz);
            }
        }
        // 3. Real 3x3 pit at (20..23, 30..33) with known_free below.
        for iy in 30..33 {
            for ix in 20..23 {
                clear_voxel(&mut meas, ix, iy, fz);
                for iz in (fz - 4)..=fz {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }
        // 4. Full-width 1-cell trench at ix = 12 with known_free below.
        for iy in 6..42 {
            clear_voxel(&mut meas, 12, iy, fz);
            for iz in (fz - 4)..=(fz - 1) {
                mark_voxel(&mut kf, sx, sy, 12, iy, iz);
            }
        }
        // 5. Real cliff beyond x = 54 with known_free below.
        for iy in 6..42 {
            for ix in 54..58 {
                for iz in (fz - 5)..=fz {
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz);
                }
            }
        }

        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(has_voxel(&sup, sx, sy, 20, 20, fz), "2x2 sparse pinhole must close into support");
        assert!(has_voxel(&sup, sx, sy, 21, 21, fz), "2x2 sparse pinhole far cell must close");
        assert!(has_voxel(&sup, sx, sy, 36, 24, fz), "1x3 ring slit left cell must close");
        assert!(has_voxel(&sup, sx, sy, 38, 24, fz), "1x3 ring slit right cell must close");
        for iy in 30..33 {
            for ix in 20..23 {
                assert!(
                    !has_voxel(&sup, sx, sy, ix, iy, fz),
                    "3x3 pit cell ({ix},{iy}) must stay open"
                );
            }
        }
        assert!(!has_voxel(&sup, sx, sy, 12, 24, fz), "1-cell full-width trench must stay open");
        assert!(!has_voxel(&sup, sx, sy, 54, 24, fz), "cliff edge must stay open");

        // 6. Real floating elevated deck with multi-cell air beneath and a 1x1 pierced opening
        // must NOT close the opening.
        let mut deck_meas = vec![0u8; bytes];
        let mut deck_kf = vec![0u8; bytes];
        for iy in 12..36 {
            for ix in 12..52 {
                mark_voxel(&mut deck_meas, sx, sy, ix, iy, fz);
                for iz in (fz - 6)..=(fz - 3) {
                    mark_voxel(&mut deck_kf, sx, sy, ix, iy, iz);
                }
            }
        }
        clear_voxel(&mut deck_meas, 38, 24, fz);
        mark_voxel(&mut deck_kf, sx, sy, 38, 24, fz);
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &deck_meas, &deck_kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, 38, 24, fz),
            "1x1 pierced opening in floating elevated deck must stay open"
        );
    }

    // Flat upper floor slab directly over a lower-floor wall/pillar and road under a floating
    // overhang (>= 2 known-free gap cells) stay walkable support, while the lower wall,
    // real 40 cm boxes, and walls stay in obstacle_out.
    #[test]
    fn floor_over_lower_wall_and_twig() {
        let (sx, sy, sz, res) = (64usize, 48usize, 40usize, 0.08_f64);
        let aabb_min = [-2.56, -1.92, -1.60];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Continuous upper floor at iz = 20 (z = 0.04 m) across x in 6..58, y in 6..42.
        let fz = 20usize;
        for iy in 6..42 {
            for ix in 6..58 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        // 1-cell-thick lower-floor wall directly beneath the upper slab at ix = 36 (iz 4..20),
        // with no known-free below the slab (occluded from above).
        for iy in 10..38 {
            for iz in 4..fz {
                mark_voxel(&mut meas, sx, sy, 36, iy, iz);
            }
        }
        // Floating twig/overhang 3 cells (+0.24 m) above the floor at (22, 24, fz + 3) with
        // 2 confirmed known-free air cells between floor and twig.
        mark_voxel(&mut meas, sx, sy, 22, 24, fz + 3);
        mark_voxel(&mut meas, sx, sy, 23, 24, fz + 3);
        for ix in 22..=23 {
            mark_voxel(&mut kf, sx, sy, ix, 24, fz + 1);
            mark_voxel(&mut kf, sx, sy, ix, 24, fz + 2);
        }
        // Solid 40 cm obstacle box (5 cells tall) sitting on the floor at (44..48, 22..26).
        for iy in 22..26 {
            for ix in 44..48 {
                for iz in fz..=(fz + 5) {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }

        let floor_z = aabb_min[2] + (fz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig {
            support_height_m: 0.35,
            headroom_m: 0.65,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            max_occluded_bridge_m: 0.56,
        };
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, floor_z + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        ));

        // Upper floor directly above the lower wall stays walkable support (not wall-rim obs),
        // while the lower wall strictly below the slab remains an obstacle.
        assert!(has_voxel(&sup, sx, sy, 36, 24, fz), "upper floor over lower wall must be support");
        assert!(!has_voxel(&obs, sx, sy, 36, 24, fz), "upper floor over lower wall must not be obs");
        assert!(has_voxel(&sup, sx, sy, 35, 24, fz), "adjacent floor next to lower wall must be support");
        assert!(has_voxel(&obs, sx, sy, 36, 24, 10), "lower-floor wall beneath slab must stay obs");

        // Floor underneath a floating twig separated by >= 2 known-free cells stays support.
        assert!(has_voxel(&sup, sx, sy, 22, 24, fz), "road under floating twig must remain support");
        assert!(!has_voxel(&obs, sx, sy, 22, 24, fz), "road under floating twig must not leak to obs");

        // Real 40 cm solid box stays strictly blocked in obstacle_out.
        assert!(has_voxel(&obs, sx, sy, 45, 24, fz + 5), "40 cm solid box top must remain obs");
        assert!(!has_voxel(&sup, sx, sy, 45, 24, fz + 5), "40 cm solid box top must not be support");
        // Floating twig at +0.24 m stays strictly in obstacle_out (never promoted to support).
        assert!(has_voxel(&obs, sx, sy, 22, 24, fz + 3), "floating +0.24 m twig must stay obs");
        assert!(!has_voxel(&sup, sx, sy, 22, 24, fz + 3), "floating +0.24 m twig must not be support");
    }

    // Solid 0.16-0.24 m 2F concrete slab over 1F ceiling stays walkable SUPPORT at 8 cm voxels
    // (never bridged into wall_rims), while a 0.35 m curb and 0.32 m box top stay obstacle_out.
    #[test]
    fn second_floor_slab_vs_curb_and_box() {
        let (sx, sy, sz, res) = (64usize, 48usize, 48usize, 0.08_f64);
        let aabb_min = [-2.56, -1.92, -1.60];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // 2F floor slab at iz = 24 (z = 0.36 m) with 2 empty core cells (0.16 m) above a
        // noisy 2-voxel-thick 1F ceiling (iz = 20..=21) and a 1-cell-gap thin slab patch
        // (iz = 22 empty, 1F duct at iz = 16..=21) in the +X half.
        let f2_iz = 24usize;
        for iy in 6..42 {
            for ix in 6..58 {
                mark_voxel(&mut meas, sx, sy, ix, iy, f2_iz);
                if ix < 40 {
                    // 0.16 m solid slab core (iz = 22, 23 empty, kf = 0) over 1F ceiling iz = 20..=21.
                    mark_voxel(&mut meas, sx, sy, ix, iy, 21);
                    mark_voxel(&mut meas, sx, sy, ix, iy, 20);
                } else {
                    // Thin 0.08 m slab gap (iz = 23 empty, kf = 0) over thick 1F soffit iz = 17..=22.
                    for iz in 17..=22 {
                        mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                    }
                }
            }
        }
        // 0.35 m vertical curb on 2F at ix = 16, iy in 12..36 (5 voxels tall: f2_iz..=f2_iz+4).
        for iy in 12..36 {
            for iz in f2_iz..=(f2_iz + 4) {
                mark_voxel(&mut meas, sx, sy, 16, iy, iz);
            }
        }
        // 0.32 m x 0.32 m solid box on 2F at ix in 46..50, iy in 20..24 (5 voxels tall).
        for iy in 20..24 {
            for ix in 46..50 {
                for iz in f2_iz..=(f2_iz + 4) {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }

        let f2_z = aabb_min[2] + (f2_iz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig {
            support_height_m: 0.35,
            headroom_m: 0.65,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            max_occluded_bridge_m: 0.56,
        };
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, f2_z + cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        ));

        // Both the 0.16 m slab region and the 1-cell-gap soffit slab region stay walkable SUPPORT.
        for &(ix, iy) in &[(28, 24), (36, 24), (42, 24), (54, 30)] {
            assert!(
                has_voxel(&sup, sx, sy, ix, iy, f2_iz) && !has_voxel(&obs, sx, sy, ix, iy, f2_iz),
                "2F floor slab at ({ix},{iy}) must stay SUPPORT, not obstacle_out"
            );
        }
        // 0.35 m curb and 0.32 m box top stay strictly FORBIDDEN_OBSTACLE.
        assert!(
            has_voxel(&obs, sx, sy, 16, 24, f2_iz + 4) && !has_voxel(&sup, sx, sy, 16, 24, f2_iz + 4),
            "0.35 m curb must remain obstacle_out"
        );
        assert!(
            has_voxel(&obs, sx, sy, 47, 22, f2_iz + 4) && !has_voxel(&sup, sx, sy, 47, 22, f2_iz + 4),
            "0.32 m solid box top must remain obstacle_out"
        );

        // Verify classify_with_prior_cols_z produces bit-exact identical sup_cols/obs_cols/bitmaps.
        let mut meas_cols = Vec::new();
        let mut kf_cols = Vec::new();
        build_z_cols_u128(&meas, sx, sy, sz, &mut meas_cols);
        build_z_cols_u128(&kf, sx, sy, sz, &mut kf_cols);
        let ref_sup_cols = clf.sup_cols().to_vec();
        let ref_obs_cols = clf.obs_cols().to_vec();
        let mut sup2 = vec![0u8; bytes];
        let mut obs2 = vec![0u8; bytes];
        assert!(clf.classify_with_prior_cols_z(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas_cols,
            &kf_cols,
            [0.0, 0.0, f2_z + cfg.support_height_m],
            cfg,
            None,
            |_, _, _| None,
            &mut sup2,
            &mut obs2,
        ));
        assert_eq!(sup2, sup);
        assert_eq!(obs2, obs);
        assert_eq!(clf.sup_cols(), ref_sup_cols.as_slice());
        assert_eq!(clf.obs_cols(), ref_obs_cols.as_slice());
    }

    // Narrow 0.85 m stairwell (11 cells at 8 cm) with 0.15 m steps (quantizing to dz = 1..2),
    // flush cheek walls, and overhead handrails at +0.24..0.35 m: treads stay SUPPORT while
    // cheek walls and overhead handrails stay strictly in obstacle_out.
    #[test]
    fn narrow_stairwell_handrail_and_cheeks() {
        let (sx, sy, sz, res) = (72usize, 32usize, 40usize, 0.08_f64);
        let aabb_min = [-1.0, -1.28, -0.24];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // 0.88 m stairwell (iy in 11..22, 11 cells) with solid cheek walls at iy = 10 and iy = 22.
        for ix in 4..64 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            let z_top = if x < 0.80 {
                0.0
            } else {
                let s = ((x - 0.80) / 0.28).floor();
                (s + 1.0) * 0.15
            };
            let iz_top = ((z_top - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 11..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz_top);
                // Overhead handrail at +0.35 m (+4..5 cells) above tread along side edge iy=11,
                // and open balustrade at +0.24 m (+3 cells) with 1 kf cell along iy=21.
                if x >= 0.80 && iy == 11 && iz_top + 5 < sz {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top + 5);
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz_top + 2);
                }
                if x >= 0.80 && iy == 21 && iz_top + 3 < sz {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz_top + 3);
                    mark_voxel(&mut kf, sx, sy, ix, iy, iz_top + 2);
                }
            }
            // Cheek wall rims rising from z=0 up to tread height (flush side curbs/walls).
            for iz in 0..=iz_top {
                mark_voxel(&mut meas, sx, sy, ix, 10, iz);
                mark_voxel(&mut meas, sx, sy, ix, 22, iz);
            }
        }

        let cfg = LocalSurfaceConfig {
            support_height_m: 0.35,
            headroom_m: 0.65,
            max_step_height_m: 0.25,
            min_tread_depth_m: 0.20,
            max_climb_pitch_rad: 0.75,
            max_occluded_bridge_m: 0.56,
        };
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, cfg.support_height_m],
            cfg,
            &mut sup,
            &mut obs,
        ));

        let test_ix = ((1.80 - aabb_min[0]) / res) as usize;
        let test_x = aabb_min[0] + (test_ix as f64 + 0.5) * res;
        let test_z = (((test_x - 0.80) / 0.28).floor() + 1.0) * 0.15;
        let test_iz = ((test_z - aabb_min[2]) / res).floor() as usize;

        // Every tread column across the 0.85 m stairwell width (including under handrails) stays SUPPORT.
        for iy in 11..22 {
            assert!(
                has_voxel(&sup, sx, sy, test_ix, iy, test_iz)
                    && !has_voxel(&obs, sx, sy, test_ix, iy, test_iz),
                "narrow stairwell tread at iy={iy} must remain SUPPORT"
            );
        }
        // Cheek walls and overhead handrails stay strictly in obstacle_out (never support).
        assert!(
            has_voxel(&obs, sx, sy, test_ix, 10, test_iz)
                && !has_voxel(&sup, sx, sy, test_ix, 10, test_iz),
            "left cheek wall must remain obstacle_out"
        );
        assert!(
            has_voxel(&obs, sx, sy, test_ix, 22, test_iz)
                && !has_voxel(&sup, sx, sy, test_ix, 22, test_iz),
            "right cheek wall must remain obstacle_out"
        );
        assert!(
            has_voxel(&obs, sx, sy, test_ix, 11, test_iz + 5)
                && !has_voxel(&sup, sx, sy, test_ix, 11, test_iz + 5),
            "+0.35 m overhead handrail must remain obstacle_out"
        );
        assert!(
            has_voxel(&obs, sx, sy, test_ix, 21, test_iz + 3)
                && !has_voxel(&sup, sx, sy, test_ix, 21, test_iz + 3),
            "+0.24 m balustrade rail must remain obstacle_out"
        );

        // Pass 3b (Fix D): an occluded stair tread under an overhead soffit/handrail (> 0.30 m
        // above tread envelope) is still protected by the route prior without erasing the soffit.
        let mut route = vec![[0.0, 0.0, cfg.support_height_m], [0.80, 0.0, cfg.support_height_m]];
        for s in 1..=10 {
            route.push([
                0.80 + (s as f64 - 0.5) * 0.28,
                0.0,
                s as f64 * 0.15 + cfg.support_height_m,
            ]);
        }
        // Carve a 0.16 m occluded riser shadow before test_ix and place an overhead soffit
        // at test_iz + 7 (+0.56 m): 3D BFS bridges the tread while keeping the soffit in obs.
        let gap_lo = test_ix.saturating_sub(2);
        for ix in gap_lo..test_ix {
            for iy in 11..22 {
                for iz in 0..sz {
                    let lin = (iz * sy + iy) * sx + ix;
                    meas[lin >> 3] &= !(1u8 << (lin & 7));
                }
            }
        }
        mark_voxel(&mut meas, sx, sy, test_ix, 16, test_iz + 7);
        assert!(clf.classify_with_prior_z(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, cfg.support_height_m],
            cfg,
            Some(&route),
            |_, _, _| None,
            &mut sup,
            &mut obs,
        ));
        assert!(
            has_voxel(&sup, sx, sy, test_ix, 16, test_iz)
                && !has_voxel(&obs, sx, sy, test_ix, 16, test_iz),
            "3D BFS must bridge stair tread under >0.30 m overhead soffit"
        );
        assert!(
            has_voxel(&obs, sx, sy, test_ix, 16, test_iz + 7)
                && !has_voxel(&sup, sx, sy, test_ix, 16, test_iz + 7),
            "overhead soffit >0.30 m above tread must remain obstacle_out"
        );
    }

    // Exact metric hit-Z bounds separate 24-25 cm legal steps (all phases including phase-straddling
    // 7.5 cm where dz=4) from 28-34 cm illegal ledges at both near-robot (64 cm) and far (120 cm)
    // edges on 8 cm production voxels, while preserving continuous ramps and 25 cm multi-tread stairs.
    #[test]
    fn metric_z_step_separation() {
        use crate::local_map::{LocalMapConfig, LocalObstacleMap};

        let res = 0.08_f64;
        let lm_cfg = LocalMapConfig {
            resolution_m: res,
            size_x: 80,
            size_y: 48,
            size_z: 32,
            max_ray_range_m: 4.5,
            min_range_m: 0.20,
            inflation_radius_m: 0.31,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.05,
            roll_slide_m: 0.16,
        };
        let surf_cfg = LocalSurfaceConfig::default();

        for edge_m in [0.64_f64, 1.20] {
            for phase_m in [0.01_f64, 0.03, 0.05, 0.07, 0.075] {
                for (rise_m, expect_pass) in [
                    (0.24_f64, true),
                    (0.25, true),
                    (0.28, false),
                    (0.30, false),
                    (0.32, false),
                    (0.34, false),
                ] {
                    let mut map = LocalObstacleMap::new(lm_cfg).unwrap();
                    let mut pts = Vec::new();
                    for yi in -20..=20 {
                        let y = yi as f32 * 0.04 + 0.01;
                        for xi in -20..=60 {
                            let x = xi as f32 * 0.04 + 0.01;
                            let z = if (x as f64) >= edge_m {
                                phase_m + rise_m
                            } else {
                                phase_m
                            };
                            pts.extend_from_slice(&[x, y, z as f32, 0.0]);
                        }
                        let steps = ((rise_m / 0.04).round() as usize).max(1);
                        for k in 1..=steps {
                            let rz = phase_m + (k as f64) * 0.04;
                            pts.extend_from_slice(&[(edge_m + 0.01) as f32, y, rz as f32, 0.0]);
                        }
                    }
                    let sensor = [0.40, 0.0, phase_m + 0.45];
                    let meta = map.update(sensor, &pts);
                    let mut meas_cols = Vec::new();
                    let mut kf_cols = Vec::new();
                    map.pack_z_cols_u128(&mut meas_cols, &mut kf_cols);

                    let mut clf = LocalSurfaceClassifier::default();
                    let mut sup = vec![0u8; meta.bitmap_bytes];
                    let mut obs = vec![0u8; meta.bitmap_bytes];
                    let robot_pos = [0.0, 0.0, phase_m + surf_cfg.support_height_m];
                    assert!(clf.classify_with_prior_cols_z(
                        meta.size_x,
                        meta.size_y,
                        meta.size_z,
                        meta.resolution_m,
                        meta.min_xyz,
                        &meas_cols,
                        &kf_cols,
                        robot_pos,
                        surf_cfg,
                        None,
                        |lx, ly, lz| map.hit_z_bounds_m(lx, ly, lz),
                        &mut sup,
                        &mut obs,
                    ));

                    let ux = (((edge_m + 0.40) - meta.min_xyz[0]) / res).floor() as usize;
                    let uy = ((0.0 - meta.min_xyz[1]) / res).floor() as usize;
                    let z_upper_m = (phase_m + rise_m) as f32 as f64;
                    let uz = ((z_upper_m - meta.min_xyz[2]) / res).floor() as usize;
                    let upper_sup = has_voxel(&sup, meta.size_x, meta.size_y, ux, uy, uz);
                    let upper_obs = has_voxel(&obs, meta.size_x, meta.size_y, ux, uy, uz);
                    assert_eq!(
                        upper_sup, expect_pass,
                        "edge={edge_m:.2} phase={phase_m:.3} rise={rise_m:.2}: expected support={expect_pass}"
                    );
                    assert_eq!(
                        upper_obs, !expect_pass,
                        "edge={edge_m:.2} phase={phase_m:.3} rise={rise_m:.2}: expected obs={}",
                        !expect_pass
                    );
                }
            }
        }
    }

    // Continuous 30 deg ramp and 4-tread 25 cm staircase at worst-case 7.5 cm phase stay support.
    #[test]
    fn metric_z_ramp_and_25cm_stairs() {
        use crate::local_map::{LocalMapConfig, LocalObstacleMap};

        let res = 0.08_f64;
        let lm_cfg = LocalMapConfig {
            resolution_m: res,
            size_x: 80,
            size_y: 48,
            size_z: 40,
            max_ray_range_m: 4.5,
            min_range_m: 0.20,
            inflation_radius_m: 0.31,
            inflate_z_min_m: -0.35,
            inflate_z_max_m: 0.05,
            roll_slide_m: 0.16,
        };
        let surf_cfg = LocalSurfaceConfig::default();
        let base = 0.075_f64;

        // 1) Continuous 30 deg ramp rising 0.80 m over 1.40 m.
        let mut map = LocalObstacleMap::new(lm_cfg).unwrap();
        let mut pts = Vec::new();
        for yi in -16..=16 {
            let y = yi as f32 * 0.04 + 0.01;
            for xi in -16..=60 {
                let x = xi as f32 * 0.04 + 0.01;
                let z = if (x as f64) <= 0.64 {
                    base
                } else {
                    base + ((x as f64 - 0.64) * 0.577).min(0.80)
                };
                pts.extend_from_slice(&[x, y, z as f32, 0.0]);
            }
        }
        let meta = map.update([0.40, 0.0, base + 0.45], &pts);
        let mut meas_cols = Vec::new();
        let mut kf_cols = Vec::new();
        map.pack_z_cols_u128(&mut meas_cols, &mut kf_cols);
        let mut clf = LocalSurfaceClassifier::default();
        let mut sup = vec![0u8; meta.bitmap_bytes];
        let mut obs = vec![0u8; meta.bitmap_bytes];
        assert!(clf.classify_with_prior_cols_z(
            meta.size_x,
            meta.size_y,
            meta.size_z,
            meta.resolution_m,
            meta.min_xyz,
            &meas_cols,
            &kf_cols,
            [0.0, 0.0, base + surf_cfg.support_height_m],
            surf_cfg,
            None,
            |lx, ly, lz| map.hit_z_bounds_m(lx, ly, lz),
            &mut sup,
            &mut obs,
        ));
        let rx = ((2.20 - meta.min_xyz[0]) / res).floor() as usize;
        let ry = ((0.0 - meta.min_xyz[1]) / res).floor() as usize;
        let rz = (((base + 0.80) - meta.min_xyz[2]) / res).floor() as usize;
        assert!(has_voxel(&sup, meta.size_x, meta.size_y, rx, ry, rz), "30 deg ramp top must be support");

        // 2) 4-tread 25 cm x 32 cm staircase starting at x = 0.64 m with phase = 7.5 cm.
        let mut smap = LocalObstacleMap::new(lm_cfg).unwrap();
        pts.clear();
        for yi in -16..=16 {
            let y = yi as f32 * 0.04 + 0.01;
            for xi in -16..=60 {
                let x = xi as f32 * 0.04 + 0.01;
                let step = if (x as f64) < 0.64 {
                    0.0
                } else {
                    (((x as f64 - 0.64) / 0.32).floor() + 1.0).min(4.0)
                };
                let z = base + step * 0.25;
                pts.extend_from_slice(&[x, y, z as f32, 0.0]);
            }
        }
        let smeta = smap.update([0.40, 0.0, base + 0.45], &pts);
        smap.pack_z_cols_u128(&mut meas_cols, &mut kf_cols);
        sup.resize(smeta.bitmap_bytes, 0);
        obs.resize(smeta.bitmap_bytes, 0);
        assert!(clf.classify_with_prior_cols_z(
            smeta.size_x,
            smeta.size_y,
            smeta.size_z,
            smeta.resolution_m,
            smeta.min_xyz,
            &meas_cols,
            &kf_cols,
            [0.0, 0.0, base + surf_cfg.support_height_m],
            surf_cfg,
            None,
            |lx, ly, lz| smap.hit_z_bounds_m(lx, ly, lz),
            &mut sup,
            &mut obs,
        ));
        let sx_top = ((2.10 - smeta.min_xyz[0]) / res).floor() as usize;
        let sy_mid = ((0.0 - smeta.min_xyz[1]) / res).floor() as usize;
        let sz_top = (((base + 1.00) - smeta.min_xyz[2]) / res).floor() as usize;
        assert!(
            has_voxel(&sup, smeta.size_x, smeta.size_y, sx_top, sy_mid, sz_top),
            "4-tread 25 cm staircase at 7.5 cm phase must stay connected in support"
        );
    }

    // Uphill tread bridging must NOT be vetoed when rays hitting the upper riser set kf_cols
    // at z2 (air above the lower tread); clean slope and exact metric step height govern bridging.
    #[test]
    fn uphill_riser_air_kf_never_kills_stair() {
        let (sx, sy, sz, res) = (80usize, 32usize, 40usize, 0.08_f64);
        let aabb_min = [-1.0, -1.28, -0.24];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Floor up to x=0.80, then 4 ascending 16 cm x 32 cm stairs with 1-cell riser shadow
        // AND kf_cols set at z2 (air directly above lower tread in front of each higher riser).
        let fz = ((0.0 - aabb_min[2]) / res).round() as usize;
        for iy in 6..26 {
            for ix in 4..23 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
            for step in 1..=4 {
                let gap_ix = 23 + (step - 1) * 4;
                let z2 = fz + step * 2;
                // Riser-hitting ray marks open air at z2 in gap_ix.
                mark_voxel(&mut kf, sx, sy, gap_ix, iy, z2);
                for dx in 1..4 {
                    mark_voxel(&mut meas, sx, sy, gap_ix + dx, iy, z2);
                }
            }
        }
        let mut clf = LocalSurfaceClassifier::default();
        let cfg = LocalSurfaceConfig::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg,
            &mut sup, &mut obs,
        ));
        let top_ix = 23 + 3 * 4 + 2;
        let top_iz = fz + 8;
        assert!(
            has_voxel(&sup, sx, sy, top_ix, 16, top_iz),
            "uphill staircase with kf air at z2 above lower tread must bridge cleanly into support"
        );
        assert!(
            !has_voxel(&obs, sx, sy, top_ix, 16, top_iz),
            "bridged uphill stair tread must not leak into obstacle_out"
        );
    }

    // Pass 4 downward absorption stays strictly <= thin floor thickness (<= 0.16 m / <= 2 voxels
    // at 8 cm) so switchback stair soffits 16-48 cm below upper treads stay 100% solid in obs_cols.
    #[test]
    fn pass4_preserves_switchback_stair_soffit() {
        let (sx, sy, sz, res) = (64usize, 32usize, 48usize, 0.08_f64);
        let aabb_min = [-2.56, -1.28, -0.32];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Upper flight landing/tread at iz = 20 (z = 1.32 m) where robot stands.
        let top_iz = 20usize;
        for iy in 6..26 {
            for ix in 10..54 {
                mark_voxel(&mut meas, sx, sy, ix, iy, top_iz);
            }
        }
        // Switchback stair undersides (soffits) beneath the upper tread:
        // 1) 16 cm hollow slab soffit (iz=19 empty core, iz=18 soffit) at ix=20..30
        // 2) 24-40 cm thick stair soffit (iz=15..=17, 24-40 cm below) at ix=34..46
        for iy in 8..24 {
            for ix in 20..30 {
                mark_voxel(&mut meas, sx, sy, ix, iy, top_iz - 2);
            }
            for ix in 34..46 {
                for iz in (top_iz - 5)..=(top_iz - 3) {
                    mark_voxel(&mut meas, sx, sy, ix, iy, iz);
                }
            }
        }
        let top_z = aabb_min[2] + (top_iz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig::default();
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, top_z + cfg.support_height_m], cfg,
            &mut sup, &mut obs,
        ));
        assert!(has_voxel(&sup, sx, sy, 25, 16, top_iz), "upper tread must stay support");
        assert!(
            has_voxel(&obs, sx, sy, 25, 16, top_iz - 2),
            "16 cm hollow stair slab soffit must remain solid in obs_cols"
        );
        for dz in 3..=5 {
            assert!(
                has_voxel(&obs, sx, sy, 40, 16, top_iz - dz),
                "switchback stair soffit {} cm below tread must remain solid in obs_cols",
                dz * 8
            );
        }
    }

    // Pass 2 blind-spot disc stays strictly <= 0.30 m physical body footprint (never cantilevering
    // 0.65 m phantom floor off an unobserved cliff in Mid-360's -7 deg lower blind zone).
    #[test]
    fn pass2_blind_disc_no_cliff_cantilever() {
        let (sx, sy, sz, res) = (64usize, 40usize, 32usize, 0.08_f64);
        let aabb_min = [-2.56, -1.60, -0.32];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes]; // Completely unobserved cliff (meas == 0 && kf == 0).
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // Floor observed only up to x = +0.16 m (unobserved drop-off past x > 0.16 m).
        let fz = 12usize;
        let edge_ix = ((0.16 - aabb_min[0]) / res).floor() as usize;
        for iy in 6..34 {
            for ix in 6..=edge_ix {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
        }
        let floor_z = aabb_min[2] + (fz as f64 + 0.5) * res;
        let cfg = LocalSurfaceConfig::default();
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, floor_z + cfg.support_height_m], cfg,
            &mut sup, &mut obs,
        ));
        let cy = ((0.0 - aabb_min[1]) / res).floor() as usize;
        for x_off in [0.35_f64, 0.45, 0.60] {
            let ix = ((x_off - aabb_min[0]) / res).floor() as usize;
            assert!(
                !has_voxel(&sup, sx, sy, ix, cy, fz),
                "Pass 2 blind disc must NOT cantilever synthetic floor at x={x_off:.2} m off cliff"
            );
        }
    }

    // Direct 8-neighbor slope check rejects impossible 60 deg cliffs even when each step is
    // <= max_step_height_m, and unknown/empty maps fail closed (return false with empty support).
    #[test]
    fn slope_rejects_steep_cliff_and_unknown_fails_safe() {
        let (sx, sy, sz, res) = (64usize, 32usize, 40usize, 0.08_f64);
        let aabb_min = [-2.56, -1.28, -0.32];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let cfg = LocalSurfaceConfig::default();

        // 1) Completely unknown/empty map fails closed with zero synthetic support.
        let mut clf = LocalSurfaceClassifier::default();
        assert!(
            !clf.classify(
                sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg,
                &mut sup, &mut obs,
            ),
            "empty unknown map must return false"
        );
        assert!(sup.iter().all(|&b| b == 0), "empty unknown map must fabricate zero support");

        // 2) Flat floor up to ix=36, then a 63 deg rock cliff rising 2 voxels (0.16 m) every
        // 1 voxel (0.08 m) — each individual step is <= 0.25 m yet slope=2.0 >> max_climb_pitch.
        let fz = 4usize;
        for iy in 6..26 {
            for ix in 6..=36 {
                mark_voxel(&mut meas, sx, sy, ix, iy, fz);
            }
            for step in 1..=8 {
                let ix = 36 + step;
                let iz = fz + step * 2;
                mark_voxel(&mut meas, sx, sy, ix, iy, iz);
            }
        }
        let floor_z = aabb_min[2] + (fz as f64 + 0.5) * res;
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, floor_z + cfg.support_height_m], cfg,
            &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, 42, 16, fz + 12),
            "63 deg cliff (> max_climb_pitch) must NOT become walkable support"
        );
        assert!(
            has_voxel(&obs, sx, sy, 42, 16, fz + 12),
            "63 deg cliff face must remain in obstacle_out"
        );
    }

    // Descending a -32 deg stair with a blind-cone gap underfoot must keep rear uphill
    // stair treads (0.24..0.80 m behind robot) in support_out rather than obstacle_out.
    #[test]
    fn descend_rear_uphill_treads() {
        let (sx, sy, sz, res) = (80usize, 32usize, 48usize, 0.08_f64);
        let aabb_min = [-3.20, -1.28, -2.00];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        // -32 deg stairs descending along +X (tan = 0.625 -> 0.20 m rise per 0.32 m run).
        // Carve a 0.48 m blind-cone gap directly under the robot (x in [-0.24, +0.24]).
        for ix in 6..74 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            if (-0.24..=0.24).contains(&x) {
                continue;
            }
            let step_idx = (-x / 0.32).floor();
            let z_top = step_idx * 0.20;
            let iz = ((z_top - aabb_min[2]) / res).floor().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 10..22 {
                mark_voxel(&mut meas, sx, sy, ix, iy, iz);
            }
        }
        let cfg = LocalSurfaceConfig::default();
        let robot_pos = [0.0, 0.0, cfg.support_height_m];
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));

        // Rear uphill treads right behind the blind cone (-0.36 m and -0.68 m) must be support.
        let cy = 16usize;
        for &rx_m in &[-0.36_f64, -0.68, -1.00] {
            let ix = ((rx_m - aabb_min[0]) / res).floor() as usize;
            let z_top = (-rx_m / 0.32).floor() * 0.20;
            let iz = ((z_top - aabb_min[2]) / res).floor() as usize;
            assert!(
                has_voxel(&sup, sx, sy, ix, cy, iz) && !has_voxel(&obs, sx, sy, ix, cy, iz),
                "rear uphill stair tread at x={rx_m:.2} m must remain SUPPORT, not obstacle"
            );
        }
    }

    // A wide 25 cm floor slab (top 3 voxels above its underside with grazed air inside the slab
    // cavity) must keep the upper floor in support and the underside in obstacle, while a narrow
    // handrail 3 voxels above a tread still preserves the tread beneath it.
    #[test]
    fn floor_slab_keeps_upper_surface() {
        let (sx, sy, sz, res) = (48usize, 32usize, 32usize, 0.08_f64);
        let aabb_min = [-1.92, -1.28, -1.20];
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut kf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];

        let z_bot = 8usize;
        let z_top = z_bot + 3; // 24 cm slab thickness
        for iy in 6..26 {
            for ix in 6..42 {
                mark_voxel(&mut meas, sx, sy, ix, iy, z_top);
            }
        }
        // Wide concrete slab underside + grazed known_free air inside the slab cavity.
        for iy in 10..22 {
            for ix in 22..38 {
                mark_voxel(&mut meas, sx, sy, ix, iy, z_bot);
                mark_voxel(&mut kf, sx, sy, ix, iy, z_bot + 1);
            }
        }
        // Narrow 1-cell handrail 3 voxels above the floor on the far side.
        for ix in 10..20 {
            mark_voxel(&mut meas, sx, sy, ix, 8, z_top + 3);
            mark_voxel(&mut kf, sx, sy, ix, 8, z_top + 1);
            mark_voxel(&mut kf, sx, sy, ix, 8, z_top + 2);
        }

        let cfg = LocalSurfaceConfig::default();
        let floor_z = aabb_min[2] + (z_top as f64 + 0.5) * res;
        let mut clf = LocalSurfaceClassifier::default();
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, [-0.5, 0.0, floor_z + cfg.support_height_m],
            cfg, &mut sup, &mut obs,
        ));

        for ix in 24..36 {
            assert!(
                has_voxel(&sup, sx, sy, ix, 16, z_top) && !has_voxel(&obs, sx, sy, ix, 16, z_top),
                "wide 2F floor slab top at ix={ix} must stay SUPPORT"
            );
            assert!(
                !has_voxel(&sup, sx, sy, ix, 16, z_bot) && has_voxel(&obs, sx, sy, ix, 16, z_bot),
                "slab underside at ix={ix} must stay OBSTACLE"
            );
        }
        assert!(
            has_voxel(&sup, sx, sy, 15, 8, z_top) && has_voxel(&obs, sx, sy, 15, 8, z_top + 3),
            "narrow handrail must keep floor below in SUPPORT and rail in OBSTACLE"
        );
    }

    // In a floorless 2.5D scan, distant floating ghosts at +0.18 m above expected foot elevation
    // must not hijack the outer ring or sparse fallback to fabricate a phantom ground floor.
    #[test]
    fn distant_floating_ghost_no_floor_seed() {
        let (sx, sy, sz, res) = (80usize, 40usize, 24usize, 0.08_f64);
        let aabb_min = [-3.20, -1.60, -0.36];
        let plane = sx * sy;
        let mut meas_cols = vec![0u128; plane];
        let kf_cols = vec![0u128; plane];
        // Place a small floating ankle-ghost patch 1.6 m behind the robot at exact top_max = 0.24 m
        // while expected ground is rz_exp_m = 0.45 - 0.39 = 0.06 m (+0.18 m above feet).
        let iz_ghost = ((0.24 - aabb_min[2]) / res).floor() as usize;
        for ix in 18..=21 {
            for iy in 20..=22 {
                meas_cols[iy * sx + ix] |= 1u128 << iz_ghost;
            }
        }
        let cfg = LocalSurfaceConfig::default();
        let mut clf = LocalSurfaceClassifier::default();
        let bytes = (plane * sz).div_ceil(8);
        let (mut sup, mut obs) = (vec![0u8; bytes], vec![0u8; bytes]);
        let ok = clf.classify_with_prior_cols_z_rf(
            sx, sy, sz, res, aabb_min, &meas_cols, &kf_cols, &kf_cols,
            [0.0, 0.0, 0.45], cfg, None,
            |_ix, _iy, iz| (iz == iz_ghost).then_some((0.24_f32, 0.24_f32)),
            &mut sup, &mut obs,
        );
        let sup_cells: usize = clf.sup_cols().iter().map(|b| b.count_ones() as usize).sum();
        assert!(!ok && sup_cells == 0, "floating +0.18 m ghost must not seed a phantom floor (ok={ok}, sup={sup_cells})");
    }
}
