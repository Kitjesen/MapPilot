//! 3D multi-level surface classification separating traversable support (`SUPPORT`)
//! from forbidden obstacle geometry (`FORBIDDEN_OBSTACLE`) on 3D LiDAR voxel maps.
//!
//! Operates in O(cells) with reusable scratch buffers and zero heap allocations
//! after warm-up. Preserves multiple distinct elevations at the same `(x, y)`.

use lingtu_nav_geom::scan_grid::build_z_cols_u128;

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

const CAND_STATE_MASK: u8 = 0x03;
// Allows +/-1.5 cm real-LiDAR return spread on legal max-height stair steps (e.g. 25 cm).
const METRIC_STEP_TOL_M: f64 = 0.015;
// Physical underbody blind-spot radius (<= 0.30 m); never cantilever 0.65 m off cliffs.
const UNDERBODY_DISC_R_M: f64 = 0.28;

type VoxelZBoundsFn<'a> = &'a dyn Fn(usize, usize, usize) -> Option<(f32, f32)>;

#[derive(Default)]
pub struct LocalSurfaceClassifier {
    meas_cols: Vec<u128>,
    kf_cols: Vec<u128>,
    rf_cols: Vec<u128>,
    sup_cols: Vec<u128>,
    obs_cols: Vec<u128>,
    raw_top_cols: Vec<u128>,
    raw_thin_cols: Vec<u128>,
    raw_riser_cols: Vec<u128>,
    cand_any_cols: Vec<u128>,
    rejected_cols: Vec<u128>,
    rejected_touched: Vec<usize>,
    col_head: Vec<i32>,
    col_sup_head: Vec<i32>,
    sup_z: Vec<u16>,
    sup_bot: Vec<u16>,
    sup_next: Vec<i32>,
    raw_col_head: Vec<i32>,
    raw_z: Vec<u16>,
    raw_bot: Vec<u16>,
    raw_next: Vec<i32>,
    cand_z: Vec<u16>,
    cand_bot: Vec<u16>,
    cand_next: Vec<i32>,
    cand_reached: Vec<u8>,
    bfs_queue: Vec<(u16, u16, u32)>,
    pinholes: Vec<(usize, u16)>,
}

const DIRS8: [(isize, isize); 8] = [
    (1, 0),
    (-1, 0),
    (0, 1),
    (0, -1),
    (1, 1),
    (1, -1),
    (-1, 1),
    (-1, -1),
];

#[inline(always)]
fn z_mask(lo: usize, hi_incl: usize, sz: usize) -> u128 {
    if sz == 0 || lo >= sz || lo > hi_incl {
        return 0;
    }
    let hi = hi_incl.min(sz - 1);
    (u128::MAX >> (127 - hi)) & (u128::MAX << lo)
}

#[inline(always)]
fn nearest_bit_u128(bits: u128, target: isize) -> Option<u16> {
    if bits == 0 {
        return None;
    }
    if target <= 0 {
        return Some(bits.trailing_zeros() as u16);
    }
    if target >= 127 {
        return Some((127 - bits.leading_zeros()) as u16);
    }
    let t = target as u32;
    let hi_mask = bits & (u128::MAX << t);
    let lo_mask = bits & ((1u128 << t) - 1);
    match (lo_mask != 0, hi_mask != 0) {
        (true, true) => {
            let l = (127 - lo_mask.leading_zeros()) as u16;
            let h = hi_mask.trailing_zeros() as u16;
            if (h as isize - target) <= (target - l as isize) {
                Some(h)
            } else {
                Some(l)
            }
        }
        (true, false) => Some((127 - lo_mask.leading_zeros()) as u16),
        (false, true) => Some(hi_mask.trailing_zeros() as u16),
        (false, false) => None,
    }
}

fn pack_z_cols_to_bitmap(cols: &[u128], plane: usize, out: &mut [u8]) {
    let req_bytes = cols.len().min(plane);
    let mut col = 0usize;
    while col + 4 <= req_bytes {
        let c0 = cols[col];
        let c1 = cols[col + 1];
        let c2 = cols[col + 2];
        let c3 = cols[col + 3];
        if (c0 | c1 | c2 | c3) != 0 {
            for (off, mut bits) in [(0, c0), (1, c1), (2, c2), (3, c3)] {
                let c = col + off;
                while bits != 0 {
                    let iz = bits.trailing_zeros() as usize;
                    bits &= bits - 1;
                    let lin = iz * plane + c;
                    out[lin >> 3] |= 1u8 << (lin & 7);
                }
            }
        }
        col += 4;
    }
    while col < req_bytes {
        let mut bits = cols[col];
        while bits != 0 {
            let iz = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            let lin = iz * plane + col;
            out[lin >> 3] |= 1u8 << (lin & 7);
        }
        col += 1;
    }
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
    let ix_i = ix as isize;
    let iy_i = iy as isize;
    let span = |ax: isize, ay: isize| -> usize {
        let mut cnt = 1usize;
        for sign in [-1_isize, 1] {
            for k in 1..=2_isize {
                let nx = ix_i + ax * sign * k;
                let ny = iy_i + ay * sign * k;
                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                    break;
                }
                if (meas_cols[(ny as usize) * sx + (nx as usize)] & nb_mask) == 0 {
                    break;
                }
                cnt += 1;
                if cnt >= 3 {
                    return cnt;
                }
            }
        }
        cnt
    };
    span(1, 0) < 3 || span(0, 1) < 3
}

/// True when `(ix, iy, iz)` has at least 2 of 8 XY neighbors with a measured hit within `|nz - iz| <= 1`.
#[inline]
fn has_horiz_meas_support(
    meas_cols: &[u128],
    sx: usize,
    sy: usize,
    sz: usize,
    ix: usize,
    iy: usize,
    iz: usize,
) -> bool {
    let nb_mask = z_mask(iz.saturating_sub(1), iz + 1, sz);
    let ix_i = ix as isize;
    let iy_i = iy as isize;
    let mut cnt = 0u8;
    for dy in -1_isize..=1 {
        let ny = iy_i + dy;
        if ny < 0 || ny >= sy as isize {
            continue;
        }
        let row = (ny as usize) * sx;
        for dx in -1_isize..=1 {
            if dx == 0 && dy == 0 {
                continue;
            }
            let nx = ix_i + dx;
            if nx < 0 || nx >= sx as isize {
                continue;
            }
            if (meas_cols[row + (nx as usize)] & nb_mask) != 0 {
                cnt += 1;
                if cnt >= 2 {
                    return true;
                }
            }
        }
    }
    false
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
            if dx == 0 && dy == 0 {
                continue;
            }
            let nc = row + (ix as isize + dx) as usize;
            diag_hits += (meas_cols[nc] & z3).count_ones();
            if diag_hits > 1 {
                return false;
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

    #[inline]
    pub fn meas_cols(&self) -> &[u128] {
        &self.meas_cols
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
        self.classify_bitmap_impl(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            measured,
            known_free,
            robot_pos,
            cfg,
            None,
            None,
            support_out,
            obstacle_out,
        )
    }

    /// Classify 3D support vs obstacle voxels, optionally fusing an active 3D global route
    /// (TGS-Planner Eq. 11-12 non-flat stair surface protection) and per-voxel metric
    /// `(min_z, max_z)` hit bounds (world meters) for phase-invariant step height checks.
    #[allow(clippy::too_many_arguments)]
    pub fn classify_with_prior_z(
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
        self.classify_bitmap_impl(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            measured,
            known_free,
            robot_pos,
            cfg,
            stair_route,
            Some(&z_bounds_at),
            support_out,
            obstacle_out,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn classify_bitmap_impl(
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
        z_bounds_at: Option<VoxelZBoundsFn<'_>>,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        let plane = sx.saturating_mul(sy);
        let cell_count = plane.saturating_mul(sz);
        let req_bytes = cell_count.div_ceil(8);
        if sx == 0
            || sy == 0
            || sz == 0
            || sz > 128
            || !resolution_m.is_finite()
            || resolution_m <= 0.0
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
        let ok = self.classify_internal(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            robot_pos,
            cfg,
            stair_route,
            z_bounds_at,
        );
        support_out[..req_bytes].fill(0);
        obstacle_out[..req_bytes].fill(0);
        if ok {
            pack_z_cols_to_bitmap(&self.sup_cols, plane, &mut support_out[..req_bytes]);
            pack_z_cols_to_bitmap(&self.obs_cols, plane, &mut obstacle_out[..req_bytes]);
        }
        ok
    }

    /// Classify directly from pre-packed per-column `u128` Z-bitmasks (`meas_cols`, `kf_cols`),
    /// skipping Z-major bitmap unpacking, using per-voxel metric `(min_z, max_z)` hit bounds
    /// (world meters) for phase-invariant step height checks. Always populates `sup_cols()`
    /// and `obs_cols()`; packs `support_out` / `obstacle_out` whenever non-empty slices
    /// (`>= req_bytes`) are passed.
    /// Same as `classify_with_prior_cols_z`, also supplying true 3D ray-cleared air
    /// (`rf_cols`) for mid-air speckle and overhead gap rejection while keeping `kf_cols`
    /// strictly for downward cliff detection.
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
        stair_route: Option<&[[f64; 3]]>,
        z_bounds_at: impl Fn(usize, usize, usize) -> Option<(f32, f32)>,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        self.classify_cols_impl(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            meas_cols,
            kf_cols,
            Some(rf_cols),
            robot_pos,
            cfg,
            stair_route,
            Some(&z_bounds_at),
            support_out,
            obstacle_out,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn classify_with_prior_cols_z(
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
        self.classify_cols_impl(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            meas_cols,
            kf_cols,
            None,
            robot_pos,
            cfg,
            stair_route,
            Some(&z_bounds_at),
            support_out,
            obstacle_out,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn classify_cols_impl(
        &mut self,
        sx: usize,
        sy: usize,
        sz: usize,
        resolution_m: f64,
        aabb_min: [f64; 3],
        meas_cols: &[u128],
        kf_cols: &[u128],
        rf_cols: Option<&[u128]>,
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        stair_route: Option<&[[f64; 3]]>,
        z_bounds_at: Option<VoxelZBoundsFn<'_>>,
        support_out: &mut [u8],
        obstacle_out: &mut [u8],
    ) -> bool {
        let plane = sx.saturating_mul(sy);
        let cell_count = plane.saturating_mul(sz);
        let req_bytes = cell_count.div_ceil(8);
        if sx == 0
            || sy == 0
            || sz == 0
            || sz > 128
            || !resolution_m.is_finite()
            || resolution_m <= 0.0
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
        if let Some(rf) = rf_cols.filter(|r| r.len() >= plane) {
            for c in 0..plane {
                self.rf_cols[c] = rf[c] | self.kf_cols[c];
            }
        } else {
            self.rf_cols[..plane].copy_from_slice(&self.kf_cols[..plane]);
        }
        let ok = self.classify_internal(
            sx,
            sy,
            sz,
            resolution_m,
            aabb_min,
            robot_pos,
            cfg,
            stair_route,
            z_bounds_at,
        );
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
        _stair_route: Option<&[[f64; 3]]>,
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
        self.obs_cols.resize(plane, 0);
        self.raw_top_cols.resize(plane, 0);
        self.raw_thin_cols.resize(plane, 0);
        self.raw_riser_cols.resize(plane, 0);
        self.cand_any_cols.resize(plane, 0);
        self.rejected_cols.resize(plane, 0);
        for &c in &self.rejected_touched {
            if c < plane {
                self.rejected_cols[c] = 0;
            }
        }
        self.rejected_touched.clear();
        self.col_head.resize(plane, -1);
        self.col_sup_head.resize(plane, -1);
        self.col_sup_head.fill(-1);
        self.raw_col_head.resize(plane, -1);
        self.sup_z.clear();
        self.sup_bot.clear();
        self.sup_next.clear();
        self.raw_z.clear();
        self.raw_bot.clear();
        self.raw_next.clear();
        self.cand_z.clear();
        self.cand_bot.clear();
        self.cand_next.clear();
        self.cand_reached.clear();
        self.bfs_queue.clear();

        // Pass 1a: extract all raw surface tops per XY column.
        // Reject only voxels directly capped by solid structure within `floor_clear_cells`
        // (walls, curbs, boxes, vertical rings) so overhead handrails/ceilings/soffits above
        // `riser_tol_cells` stay in `obstacle_out` for upper-body OBB/ESDF checks without
        // erasing the underlying floor/stair tread or dumping floor voxels into `obstacle_out`.
        let all_z_mask = z_mask(0, sz - 1, sz);
        let floor_clear_cells = riser_tol_cells.max(2).min(headroom_cells);
        // Cap `kf == 0` downward gap bridging to metric <= 0.10 m (1 empty cell at 8 cm voxels,
        // 2 cells only at <= 5.5 cm) so >= 0.16 m solid 2F slabs stay separated from 1F ceilings.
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
                let mut head = -1i32;
                let mut top_bits = 0u128;
                let mut thin_bits = 0u128;
                let mut riser_bits = 0u128;
                let mut skip_overhang_mask = 0u128;
                let mut rem = m_col;
                while rem != 0 {
                    let iz = rem.trailing_zeros() as usize;
                    rem &= rem - 1;
                    let iz_bit = 1u128 << iz;
                    // Never promote an overhead return that sat above a retained floor/tread
                    // into walkable support; it emits into `obs_cols` in Pass 4.
                    if (skip_overhang_mask & iz_bit) != 0 {
                        continue;
                    }
                    let above_mask = m_col & z_mask(iz + 1, iz + floor_clear_cells, sz);
                    if above_mask != 0 {
                        let mut blocked = false;
                        let mut ignored_overhangs = 0u128;
                        let mut a = above_mask;
                        while a != 0 {
                            let oz = a.trailing_zeros() as usize;
                            a &= a - 1;
                            // Ignore narrow overhead handrails/balustrades/twigs (>= +0.24 m above
                            // tread) separated by open air so they cannot erase the floor/tread
                            // below; wide multi-level slabs (>= 3x3 cells, e.g. 2F floor over its
                            // 25 cm slab underside) must block the ceiling underside and keep the
                            // upper floor surface intact.
                            if oz >= iz + 3
                                && is_narrow_overhead(&self.meas_cols, sx, sy, sz, ix, iy, oz)
                            {
                                let rf_gap = (rf_col & z_mask(iz + 1, oz - 1, sz)).count_ones();
                                if rf_gap >= 2
                                    || (rf_gap >= 1
                                        && has_horiz_meas_support(
                                            &self.meas_cols,
                                            sx,
                                            sy,
                                            sz,
                                            ix,
                                            iy,
                                            iz,
                                        ))
                                {
                                    ignored_overhangs |= 1u128 << oz;
                                    continue;
                                }
                            }
                            if !is_isolated_air_speckle(
                                &self.meas_cols,
                                &self.rf_cols,
                                sx,
                                sy,
                                sz,
                                ix,
                                iy,
                                oz,
                            ) {
                                blocked = true;
                                break;
                            }
                            ignored_overhangs |= 1u128 << oz;
                        }
                        if blocked {
                            continue;
                        }
                        skip_overhang_mask |= ignored_overhangs;
                    }
                    // Suppress narrow overhead rails/beams (e.g. sloped stair handrails) inside
                    // standing headroom above a retained floor/tread so Pass 3 BFS cannot step
                    // sideways from higher treads onto the handrail; wide multi-level decks keep support.
                    let mut hi_ov =
                        m_col & z_mask(iz + floor_clear_cells + 1, iz + headroom_cells, sz);
                    while hi_ov != 0 {
                        let oz = hi_ov.trailing_zeros() as usize;
                        hi_ov &= hi_ov - 1;
                        if is_narrow_overhead(&self.meas_cols, sx, sy, sz, ix, iy, oz) {
                            skip_overhang_mask |= 1u128 << oz;
                        }
                    }
                    let mut bot = iz;
                    while bot > 0 {
                        let prev = bot - 1;
                        let prev_bit = 1u128 << prev;
                        if (m_col & prev_bit) != 0 {
                            bot = prev;
                        } else if prev >= 1
                            && (kf_col & prev_bit) == 0
                            && (m_col & (1u128 << (prev - 1))) != 0
                        {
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
                    let r_idx = self.raw_z.len();
                    self.raw_z.push(iz as u16);
                    self.raw_bot.push(bot as u16);
                    self.raw_next.push(head);
                    head = r_idx as i32;
                    top_bits |= iz_bit;
                    let span = iz - bot;
                    if span <= 2 {
                        thin_bits |= iz_bit;
                    }
                    if span <= 4 {
                        riser_bits |= iz_bit;
                    }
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
        for iy in 0..sy {
            let iy_i = iy as isize;
            let row_off = iy * sx;
            for ix in 0..sx {
                let ix_i = ix as isize;
                let col = row_off + ix;
                let mut r_cur = self.raw_col_head[col];
                if r_cur < 0 {
                    continue;
                }
                let mut c_head = -1i32;
                let mut c_any = 0u128;
                let m_col = self.meas_cols[col] & all_z_mask;
                while r_cur >= 0 {
                    let ri = r_cur as usize;
                    let iz = self.raw_z[ri];
                    let bot = self.raw_bot[ri];
                    let iz_u = iz as usize;
                    let span = (iz - bot) as usize;
                    // Reject continuous solid vertical curbs/walls >= 0.35 m tall whose
                    // height exceeds `max_step_height_m + 0.05`; when metric hit bounds are
                    // available, verify exact column span so phase-straddling legal steps survive.
                    let solid_curb = ((span + 1) as f64) * res >= 0.35 - 1e-6
                        && (span as f64) * res > cfg.max_step_height_m + 0.05 + 1e-6
                        && (m_col & z_mask(bot as usize, iz_u, sz)).count_ones() as usize
                            == span + 1
                        && match z_bounds_at {
                            Some(zb) => match (zb(ix, iy, bot as usize), zb(ix, iy, iz_u)) {
                                (Some((bot_min, _)), Some((_, top_max))) => {
                                    (top_max as f64 - bot_min as f64)
                                        > cfg.max_step_height_m + 0.05 + 1e-6
                                }
                                _ => true,
                            },
                            None => true,
                        };
                    let max_riser_nb_cells =
                        (((cfg.max_step_height_m + 0.05 + 1e-6) / res).floor() as usize).max(1);
                    let is_riser_noise = if !solid_curb && span <= riser_tol_cells {
                        true
                    } else if span <= riser_tol_cells + 3 {
                        let riser_z_mask = if iz_u > 0 {
                            z_mask(iz_u.saturating_sub(max_riser_nb_cells), iz_u - 1, sz)
                        } else {
                            0
                        };
                        // Require a genuine 2D lower tread patch (>= 2 distinct X and >= 2 distinct Y
                        // columns) when `solid_curb` is set so 1-cell-wide vertical cheek walls are
                        // never misclassified as noisy stair risers.
                        let mut found = false;
                        let mut x_seen: u16 = 0;
                        let mut y_seen: u16 = 0;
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
                                        let ni = n_cur as usize;
                                        let nz = self.raw_z[ni];
                                        let nbot = self.raw_bot[ni];
                                        if nz < iz
                                            && (nbot as isize - bot as isize).abs() <= 2
                                            && (nz - nbot) <= 4
                                            && (iz - nz) as usize <= max_riser_nb_cells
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
                                        n_cur = self.raw_next[ni];
                                    }
                                }
                            }
                        }
                        found
                    } else {
                        false
                    };
                    if is_riser_noise {
                        let idx = self.cand_z.len();
                        self.cand_z.push(iz);
                        self.cand_bot.push(bot);
                        self.cand_next.push(c_head);
                        self.cand_reached.push(0);
                        c_head = idx as i32;
                        c_any |= 1u128 << iz_u;
                    } else {
                        // Rescue flat upper-floor slabs sitting over lower-floor walls or ceilings:
                        // 1) >= 5 thin immediate floor neighbors (1-cell lower wall/pillar), OR
                        // 2) interior of a >= 0.40 m planar patch (>= 7 of 8 neighbors at |nz - iz| <= 1)
                        //    that is either hollow below the top slab skin (not a solid vertical box/wall)
                        //    or backed by nearby thin floor cells (2-cell-thick lower wall).
                        let nb_z_mask = z_mask(iz_u.saturating_sub(1), iz_u + 1, sz);
                        let mut thin_floor_nb = 0u8;
                        let mut planar_nb = 0u8;
                        for dy in -1_isize..=1 {
                            let ny = iy_i + dy;
                            if ny < 0 || ny >= sy as isize {
                                continue;
                            }
                            let n_row = (ny as usize) * sx;
                            for dx in -1_isize..=1 {
                                if dx == 0 && dy == 0 {
                                    continue;
                                }
                                let nx = ix_i + dx;
                                if nx < 0 || nx >= sx as isize {
                                    continue;
                                }
                                let nc = n_row + (nx as usize);
                                if (self.raw_thin_cols[nc] & nb_z_mask) != 0 {
                                    thin_floor_nb += 1;
                                    planar_nb += 1;
                                } else if (self.raw_top_cols[nc] & nb_z_mask) != 0 {
                                    planar_nb += 1;
                                }
                            }
                        }
                        let mut rescued = thin_floor_nb >= 5;
                        if !rescued && planar_nb >= 7 {
                            let has_slab_gap = iz_u >= 2
                                && (m_col & z_mask(iz_u - 2, iz_u, sz)).count_ones() < 3;
                            let mut has_nearby_thin = false;
                            if !has_slab_gap {
                                let mut thin_r2 = 0u8;
                                'thin2: for dy in -2_isize..=2 {
                                    let ny = iy_i + dy;
                                    if ny < 0 || ny >= sy as isize {
                                        continue;
                                    }
                                    let n_row = (ny as usize) * sx;
                                    for dx in -2_isize..=2 {
                                        if dx == 0 && dy == 0 {
                                            continue;
                                        }
                                        let nx = ix_i + dx;
                                        if nx < 0 || nx >= sx as isize {
                                            continue;
                                        }
                                        if (self.raw_thin_cols[n_row + (nx as usize)] & nb_z_mask)
                                            != 0
                                        {
                                            thin_r2 += 1;
                                            if thin_r2 >= 4 {
                                                has_nearby_thin = true;
                                                break 'thin2;
                                            }
                                        }
                                    }
                                }
                            }
                            if has_slab_gap || has_nearby_thin {
                                let span_axis = |ax: isize, ay: isize| -> isize {
                                    let mut cnt = 1isize;
                                    for sign in [-1_isize, 1] {
                                        for k in 1..patch_cells {
                                            let nx = ix_i + ax * sign * k;
                                            let ny = iy_i + ay * sign * k;
                                            if nx < 0
                                                || nx >= sx as isize
                                                || ny < 0
                                                || ny >= sy as isize
                                            {
                                                break;
                                            }
                                            if (self.raw_top_cols[(ny as usize) * sx + (nx as usize)]
                                                & nb_z_mask)
                                                == 0
                                            {
                                                break;
                                            }
                                            cnt += 1;
                                        }
                                    }
                                    cnt
                                };
                                if span_axis(1, 0) >= patch_cells && span_axis(0, 1) >= patch_cells
                                {
                                    rescued = true;
                                }
                            }
                        }
                        if rescued {
                            let idx = self.cand_z.len();
                            self.cand_z.push(iz);
                            self.cand_bot.push(iz);
                            self.cand_next.push(c_head);
                            self.cand_reached.push(0);
                            c_head = idx as i32;
                            c_any |= 1u128 << iz_u;
                        } else {
                            // Mark tall wall/box rim columns directly without eroding neighboring treads.
                            if self.rejected_cols[col] == 0 {
                                self.rejected_touched.push(col);
                            }
                            self.rejected_cols[col] |= 1u128 << iz_u;
                        }
                    }
                    r_cur = self.raw_next[ri];
                }
                self.col_head[col] = c_head;
                self.cand_any_cols[col] = c_any;
            }
        }

        // Pass 2: seed BFS at robot's observed footing near expected ground height.
        let rx_f = (robot_pos[0] - aabb_min[0]) / res;
        let ry_f = (robot_pos[1] - aabb_min[1]) / res;
        let rz_exp_m = robot_pos[2] - cfg.support_height_m;
        let rz_exp_f = (rz_exp_m - aabb_min[2]) / res - 0.5;
        let seed_r = ((0.70 / res).ceil() as isize).max(2);
        let seed_tol_cells =
            (step_search_cells as isize).max(((cfg.max_step_height_m.max(0.24) / res).ceil() as isize).max(3));
        let rx_i = rx_f.floor() as isize;
        let ry_i = ry_f.floor() as isize;
        let rz_i = rz_exp_f.round() as isize;
        let metric_seed_ok = |ix: usize, iy: usize, cz: usize| -> bool {
            let Some(zb) = z_bounds_at else {
                return true;
            };
            let z_lo = aabb_min[2] + (cz as f64) * res;
            let z_hi = z_lo + res;
            if (z_lo - rz_exp_m).abs().max((z_hi - rz_exp_m).abs()) <= step_limit_m {
                return true;
            }
            let min_diff = if rz_exp_m < z_lo {
                z_lo - rz_exp_m
            } else if rz_exp_m > z_hi {
                rz_exp_m - z_hi
            } else {
                0.0
            };
            if min_diff > step_limit_m {
                return false;
            }
            match zb(ix, iy, cz) {
                Some((_, top_max)) => (top_max as f64 - rz_exp_m).abs() <= step_limit_m,
                None => ((z_lo + 0.5 * res) - rz_exp_m).abs() <= step_limit_m,
            }
        };

        let push_seed = |ix: isize,
                         iy: isize,
                         cidx: usize,
                         q: &mut Vec<(u16, u16, u32)>,
                         reached: &mut [u8]| {
            if (reached[cidx] & CAND_STATE_MASK) == 0 {
                reached[cidx] = (reached[cidx] & !CAND_STATE_MASK) | 1;
                q.push((ix as u16, iy as u16, cidx as u32));
            }
        };
        // Reject jittered vertical-wall skirt voxels as ground seeds: check immediate +-1 cell
        // contact rather than +-2 so narrow stairwells and steep flights keep valid ground seeds.
        let is_wall_skirt = |meas_cols: &[u128], ix: isize, iy: isize, cz: usize| -> bool {
            let tall_mask = z_mask(cz + max_step_cells + 1, cz + headroom_cells, sz);
            if tall_mask == 0 {
                return false;
            }
            for ny_off in -1_isize..=1 {
                let ny = iy + ny_off;
                if ny < 0 || ny >= sy as isize {
                    continue;
                }
                let n_row = (ny as usize) * sx;
                for nx_off in -1_isize..=1 {
                    let nx = ix + nx_off;
                    if nx < 0 || nx >= sx as isize {
                        continue;
                    }
                    if (meas_cols[n_row + (nx as usize)] & tall_mask) != 0 {
                        return true;
                    }
                }
            }
            false
        };
        let mut best_seed: Option<(isize, usize)> = None;
        // Extend exact foot-plane seeding (|cz - rz_i| <= 1 cell) to 1.35 m across solid
        // blind-cone shadows (no intervening below-floor known_free trench) so flat top landings
        // emerging beyond a nose-tilted Mid-360 blind cone behind a stair crest never become walls.
        let crest_seed_r = ((1.35 / res).ceil() as isize).max(seed_r);
        let crest_r2 = crest_seed_r * crest_seed_r;
        let crest_drop_mask = if rz_i >= 2 && (rz_i as usize) < sz {
            z_mask(
                (rz_i as usize).saturating_sub(riser_tol_cells.max(6)),
                (rz_i as usize) - 2,
                sz,
            )
        } else {
            0
        };
        let path_has_drop_air = |dx: isize, dy: isize| -> bool {
            if crest_drop_mask == 0 {
                return false;
            }
            let steps = dx.abs().max(dy.abs()).max(1);
            for s in 1..steps {
                let mx = rx_i + (dx * s) / steps;
                let my = ry_i + (dy * s) / steps;
                if mx >= 0 && mx < sx as isize && my >= 0 && my < sy as isize {
                    let mc = (my as usize) * sx + (mx as usize);
                    if (self.kf_cols[mc] & crest_drop_mask) != 0 {
                        return true;
                    }
                }
            }
            false
        };

        for dy in -crest_seed_r..=crest_seed_r {
            let iy = ry_i + dy;
            if iy < 0 || iy >= sy as isize {
                continue;
            }
            for dx in -crest_seed_r..=crest_seed_r {
                let ix = rx_i + dx;
                if ix < 0 || ix >= sx as isize {
                    continue;
                }
                let in_core = dx.abs() <= seed_r && dy.abs() <= seed_r;
                let d2 = dx * dx + dy * dy;
                if !in_core && d2 > crest_r2 {
                    continue;
                }
                let col = (iy as usize) * sx + (ix as usize);
                let mut cur = self.col_head[col];
                while cur >= 0 {
                    let c = cur as usize;
                    if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                        let cz = self.cand_z[c] as isize;
                        let dz_abs = (cz - rz_i).abs();
                        let z_ok = if in_core {
                            dz_abs <= seed_tol_cells
                                && metric_seed_ok(ix as usize, iy as usize, cz as usize)
                        } else {
                            dz_abs <= 1 && !path_has_drop_air(dx, dy)
                        };
                        if z_ok && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize) {
                            let score = dz_abs * 12 + d2;
                            if best_seed.is_none_or(|b| score < b.0) {
                                best_seed = Some((score, cz as usize));
                            }
                            push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
                        }
                    }
                    cur = self.cand_next[c];
                }
            }
        }

        // Sparse-scan fallback when directly underfoot has too few hits (e.g. pitched stance on
        // steep downhill stairs where the lower treads sit beyond the sensor's blind cone).
        if self.bfs_queue.len() < 4 {
            let fb_r = ((1.35 / res).ceil() as isize).max(4);
            let mut best: Option<(isize, isize, isize, usize)> = None;
            let min_fb_z = (((rz_exp_m - 0.85) - aabb_min[2]) / res - 0.5).floor() as isize;
            let max_fb_z_m = (rz_exp_m + cfg.max_step_height_m).min(robot_pos[2] - 0.08);
            let max_fb_z = ((max_fb_z_m - aabb_min[2]) / res - 0.5).floor() as isize;
            let max_fb_z_hi =
                (((max_fb_z_m + METRIC_STEP_TOL_M) - aabb_min[2]) / res).floor() as isize;
            for dy in -fb_r..=fb_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                for dx in -fb_r..=fb_r {
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    let mut cur = self.col_head[col];
                    while cur >= 0 {
                        let c = cur as usize;
                        if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                            let cz = self.cand_z[c] as isize;
                            let fb_z_ok = cz >= min_fb_z
                                && match z_bounds_at {
                                    Some(zb) if cz <= max_fb_z_hi => {
                                        match zb(ix as usize, iy as usize, cz as usize) {
                                            Some((_, top_max)) => {
                                                (top_max as f64) <= max_fb_z_m + METRIC_STEP_TOL_M
                                            }
                                            None => cz <= max_fb_z,
                                        }
                                    }
                                    Some(_) => false,
                                    None => cz <= max_fb_z,
                                };
                            if fb_z_ok && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize) {
                                let score = dx * dx + dy * dy + (cz - rz_i).abs() * 2;
                                if best.is_none_or(|b| score < b.0) {
                                    best = Some((score, ix, iy, c));
                                }
                            }
                        }
                        cur = self.cand_next[c];
                    }
                }
            }
            if let Some((_, bix, biy, bc)) = best {
                let bcz = self.cand_z[bc] as isize;
                if best_seed.is_none() {
                    best_seed = Some((0, bcz as usize));
                }
                push_seed(bix, biy, bc, &mut self.bfs_queue, &mut self.cand_reached);
                // Also seed co-planar tread neighbors around `best` so sparse stairs do not
                // strand BFS on a single isolated voxel.
                for dy in -3_isize..=3 {
                    let iy = biy + dy;
                    if iy < 0 || iy >= sy as isize {
                        continue;
                    }
                    for dx in -3_isize..=3 {
                        let ix = bix + dx;
                        if ix < 0 || ix >= sx as isize {
                            continue;
                        }
                        let col = (iy as usize) * sx + (ix as usize);
                        let mut cur = self.col_head[col];
                        while cur >= 0 {
                            let c = cur as usize;
                            if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                                let cz = self.cand_z[c] as isize;
                                if (cz - bcz).abs() <= 1 && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize) {
                                    push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
                                }
                            }
                            cur = self.cand_next[c];
                        }
                    }
                }
            }
        }

        // Mid-360 stationary startup blind cone (-7 deg bottom FoV at h=0.55 m reaches ~4.5 m):
        // when the 1.35 m inner ring has zero floor hits, seed from exact foot-plane cells up
        // to 4.6 m with zero intervening below-floor known_free void so flat rooms stay in 3D
        // surface-layer mode instead of falling back to the legacy inflated-cylinder engine.
        if self.bfs_queue.is_empty() {
            let wide_r = ((4.60 / res).ceil() as isize).max(crest_seed_r);
            let wide_r2 = wide_r * wide_r;
            for dy in -wide_r..=wide_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                for dx in -wide_r..=wide_r {
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let d2 = dx * dx + dy * dy;
                    if d2 <= crest_r2 || d2 > wide_r2 {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    let mut cur = self.col_head[col];
                    while cur >= 0 {
                        let c = cur as usize;
                        if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                            let cz = self.cand_z[c] as isize;
                            if (cz - rz_i).abs() <= 1
                                && !path_has_drop_air(dx, dy)
                                && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize)
                            {
                                let score = (cz - rz_i).abs() * 12 + d2;
                                if best_seed.is_none_or(|b| score < b.0) {
                                    best_seed = Some((score, cz as usize));
                                }
                                push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
                            }
                        }
                        cur = self.cand_next[c];
                    }
                }
            }
        }

        // Fill physical underbody LiDAR blind-zone footprint (<= 0.30 m) projected along
        // local ground slope ONLY when real ground seeds exist; never cantilever off cliffs.
        if !self.bfs_queue.is_empty() {
            let rz_foot = best_seed
                .map(|b| b.1)
                .unwrap_or_else(|| rz_i.clamp(0, sz as isize - 1) as usize);
            // Fit local slope (gx, gy) from nearby observed ground seeds within 1.0 m.
            let (mut n_s, mut sx_s, mut sy_s, mut sz_s) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
            let (mut sxx, mut sxy, mut syy, mut sxz, mut syz) =
                (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
            for &(sx_u, sy_u, cidx) in &self.bfs_queue {
                let dxs = (sx_u as isize - rx_i) as f64 * res;
                let dys = (sy_u as isize - ry_i) as f64 * res;
                if dxs * dxs + dys * dys > 1.0 {
                    continue;
                }
                let dzs = (self.cand_z[cidx as usize] as isize - rz_foot as isize) as f64 * res;
                n_s += 1.0;
                sx_s += dxs;
                sy_s += dys;
                sz_s += dzs;
                sxx += dxs * dxs;
                sxy += dxs * dys;
                syy += dys * dys;
                sxz += dxs * dzs;
                syz += dys * dzs;
            }
            let (mut slope_x, mut slope_y) = (0.0_f64, 0.0_f64);
            if n_s >= 3.0 {
                let inv_n = 1.0 / n_s;
                let cxx = sxx - sx_s * sx_s * inv_n;
                let cxy = sxy - sx_s * sy_s * inv_n;
                let cyy = syy - sy_s * sy_s * inv_n;
                let cxz = sxz - sx_s * sz_s * inv_n;
                let cyz = syz - sy_s * sz_s * inv_n;
                let det = cxx * cyy - cxy * cxy;
                if det > 1e-4 {
                    let gx = (cyy * cxz - cxy * cyz) / det;
                    let gy = (cxx * cyz - cxy * cxz) / det;
                    let gnorm = gx.hypot(gy);
                    if gnorm.is_finite() {
                        let scale = if gnorm > max_tan { max_tan / gnorm } else { 1.0 };
                        slope_x = gx * scale;
                        slope_y = gy * scale;
                    }
                }
            }

            let disc_r = ((UNDERBODY_DISC_R_M / res).floor() as isize).max(1);
            let disc_r_m2 = UNDERBODY_DISC_R_M * UNDERBODY_DISC_R_M + 1e-9;
            let under_mask_foot = if rz_foot >= 2 {
                z_mask(rz_foot.saturating_sub(riser_tol_cells.max(6)), rz_foot - 2, sz)
            } else {
                0
            };
            let under_slab_air = under_mask_foot != 0
                && self.bfs_queue.iter().any(|&(sx_u, sy_u, _)| {
                    let sc = (sy_u as usize) * sx + (sx_u as usize);
                    (self.kf_cols[sc] & under_mask_foot) != 0
                });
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
                    if dx_m * dx_m + dy_m * dy_m > disc_r_m2 {
                        continue;
                    }
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    let z_proj = (rz_foot as f64 + (slope_x * dx_m + slope_y * dy_m) / res)
                        .round() as isize;
                    let z_cell = z_proj.clamp(z_lo_clamp, z_hi_clamp) as usize;
                    let near_mask = z_mask(z_cell.saturating_sub(2), z_cell + headroom_cells, sz);
                    if (self.meas_cols[col] & near_mask) != 0 {
                        continue;
                    }
                    let cell_drop_mask: u128 = if under_slab_air {
                        (1u128 << z_cell) & all_z_mask
                    } else if z_cell >= 2 {
                        ((1u128 << z_cell) & all_z_mask)
                            | z_mask(z_cell.saturating_sub(riser_tol_cells.max(6)), z_cell - 2, sz)
                    } else {
                        (1u128 << z_cell) & all_z_mask
                    };
                    if cell_drop_mask != 0 && (self.kf_cols[col] & cell_drop_mask) != 0 {
                        continue;
                    }
                    self.record_support(col, z_cell, z_cell as u16, z_cell as u16);
                }
            }
        }

        // Precompute integer bridge LUTs (zero floating-point math inside Pass 3 BFS).
        let mut card_k_max = 0usize;
        let mut diag_k_max = 0usize;
        let mut card_flat_ok = [false; 13];
        let mut diag_flat_ok = [false; 13];
        let mut card_max_dz = [0usize; 13];
        let mut diag_max_dz = [0usize; 13];
        if bridge_cells >= 2 {
            let max_k = (bridge_cells as usize).min(12);
            for k in 2..=max_k {
                let cs = (k as f64) * res;
                if cs <= stair_bridge_m {
                    card_k_max = k;
                    card_flat_ok[k] = cs <= flat_bridge_m;
                    let dz_lim = (((cs + cfg.min_tread_depth_m) * max_tan) / res + 1e-12)
                        .floor()
                        .max(0.0) as usize;
                    card_max_dz[k] = dz_lim.min(step_search_cells);
                }
                let ds = (k as f64) * std::f64::consts::SQRT_2 * res;
                if ds <= stair_bridge_m {
                    diag_k_max = k;
                    diag_flat_ok[k] = ds <= flat_bridge_m;
                    let dz_lim = (((ds + cfg.min_tread_depth_m) * max_tan) / res + 1e-12)
                        .floor()
                        .max(0.0) as usize;
                    diag_max_dz[k] = dz_lim.min(step_search_cells);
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

        // Pass 3: connected 3D multi-level BFS + occluded tread bridging, with post-drain
        // rescue for steep pitched stairs (bfs_reached < min_support_cells) and verified
        // multi-step staircases beyond a lower-FOV blind cone (never fabricating blind floor
        // or admitting flat > max_step_height curbs/boxes).
        let min_support_cells = ((0.04 / (res * res)).ceil() as usize).clamp(4, 16);
        let rz_foot_ref = best_seed
            .map(|b| b.1)
            .unwrap_or_else(|| rz_i.clamp(0, sz as isize - 1) as usize);
        let under_mask_ref = if rz_foot_ref >= 2 {
            z_mask(rz_foot_ref.saturating_sub(riser_tol_cells.max(6)), rz_foot_ref - 2, sz)
        } else {
            0
        };
        let slab_over_air_ref = under_mask_ref != 0
            && self.bfs_queue.iter().any(|&(sx_u, sy_u, _)| {
                let sc = (sy_u as usize) * sx + (sx_u as usize);
                (self.kf_cols[sc] & under_mask_ref) != 0
            });
        let mut bfs_head = 0usize;
        let mut bfs_reached = 0usize;
        let mut stair_scan_done = false;
        for bfs_pass in 0..3 {
            while bfs_head < self.bfs_queue.len() {
            let (ux, uy, cidx) = self.bfs_queue[bfs_head];
            bfs_head += 1;
            let ci = cidx as usize;
            let ix = ux as isize;
            let iy = uy as isize;
            let z1 = self.cand_z[ci];
            let z1_i = z1 as usize;
            let z1_isize = z1 as isize;
            let u_col = (uy as usize) * sx + (ux as usize);
            bfs_reached += 1;
            self.record_support(u_col, z1_i, z1, self.cand_bot[ci]);

            let step_cand_mask =
                z_mask(z1_i.saturating_sub(step_search_cells), z1_i + step_search_cells, sz);
            let check_hr_mask = z_mask(z1_i + 1, z1_i + headroom_cells, sz);
            // Headroom strictly above legal step height always stops bridging immediately;
            // voxels within [z1 + 1, z2] are checked per-candidate so occluded risers do not break uphill steps.
            let upper_hr_mask = z_mask(z1_i + step_search_cells + 1, z1_i + headroom_cells, sz);
            let sub_air_mask = if z1_i >= 2 {
                z_mask(z1_i.saturating_sub(4), z1_i - 2, sz)
            } else {
                0
            };
            let u_has_under_air = sub_air_mask != 0 && (self.kf_cols[u_col] & sub_air_mask) != 0;

            for &(dx, dy) in &DIRS8 {
                let nx = ix + dx;
                let ny = iy + dy;
                if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                    continue;
                }
                let n_col = (ny as usize) * sx + (nx as usize);
                let mut direct_connected = false;
                if (self.cand_any_cols[n_col] & step_cand_mask) != 0 {
                    let mut cur = self.col_head[n_col];
                    while cur >= 0 {
                        let nc = cur as usize;
                        let st = self.cand_reached[nc] & CAND_STATE_MASK;
                        if st != 2 {
                            let z2 = self.cand_z[nc];
                            let bot2 = self.cand_bot[nc];
                            let dz = z2 as isize - z1_isize;
                            if dz.unsigned_abs() <= step_search_cells
                                && metric_step_ok(
                                    ux as usize,
                                    uy as usize,
                                    z1_i,
                                    nx as usize,
                                    ny as usize,
                                    z2 as usize,
                                )
                                && direct_slope_ok(ix, iy, z1_i, dx, dy, z2 as usize, &self.cand_any_cols)
                            {
                                // A stair riser from z1 up to z2 never exceeds riser_tol_cells above z1.
                                let local_rise =
                                    z2.saturating_sub(bot2.max(z1.saturating_sub(1))) as usize;
                                if dz <= 1 || local_rise <= riser_tol_cells {
                                    direct_connected = true;
                                    if st == 0 {
                                        self.cand_reached[nc] =
                                            (self.cand_reached[nc] & !CAND_STATE_MASK) | 1;
                                        self.bfs_queue.push((nx as u16, ny as u16, nc as u32));
                                    }
                                }
                            }
                        }
                        cur = self.cand_next[nc];
                    }
                }

                // Bridge occluded gaps when immediate neighbor has no candidate:
                // 1) flat tread/floor ring gaps up to `flat_bridge_m` (<= 0.50 m, |dz| <= 1)
                // 2) uphill/downhill stair riser shadows up to `stair_bridge_m`
                let (k_max, flat_lut, dz_lut) = if dx != 0 && dy != 0 {
                    (diag_k_max, &diag_flat_ok, &diag_max_dz)
                } else {
                    (card_k_max, &card_flat_ok, &card_max_dz)
                };
                if direct_connected || k_max < 2 {
                    continue;
                }
                let mut flat_up_sub_air_blocked = false;
                let mut cum_kf_cols: u128 = 0;
                let mut cum_meas_m: u128 = 0;
                let mut cum_rej_cols: u128 = 0;
                for k in 2..=k_max {
                    let k_i = k as isize;
                    let tx = ix + dx * k_i;
                    let ty = iy + dy * k_i;
                    if tx < 0 || tx >= sx as isize || ty < 0 || ty >= sy as isize {
                        break;
                    }
                    // Verify intermediate column `k - 1` has no headroom obstacle above the
                    // legal step band; descending rays are checked strictly below target `z2`.
                    let mx = (ix + dx * (k_i - 1)) as usize;
                    let my = (iy + dy * (k_i - 1)) as usize;
                    let m_col = my * sx + mx;
                    let m_meas = self.meas_cols[m_col];
                    if (m_meas & upper_hr_mask) != 0 {
                        break;
                    }
                    cum_meas_m |= m_meas;
                    let m_kf = self.kf_cols[m_col];
                    cum_kf_cols |= m_kf;
                    cum_rej_cols |= self.rejected_cols[m_col];
                    if sub_air_mask != 0 && (m_kf & sub_air_mask) != 0 {
                        flat_up_sub_air_blocked = true;
                    }
                    let t_col = (ty as usize) * sx + (tx as usize);
                    if (self.cand_any_cols[t_col] & step_cand_mask) == 0 {
                        continue;
                    }
                    let flat_hr_ok = (cum_meas_m & check_hr_mask) == 0;
                    let t_kf = self.kf_cols[t_col];
                    let plane_pierced = (cum_kf_cols & (1u128 << z1_i)) != 0;
                    let k_flat_ok = flat_lut[k];
                    let k_max_dz = dz_lut[k];
                    let mut bridged = false;
                    let mut bridged_up_or_flat = false;
                    let mut min_bridged_z: Option<usize> = None;
                    let mut bridge_top_z = z1_i;
                    let mut bridge_bot_z = z1_i;
                    let mut t_cur = self.col_head[t_col];
                    while t_cur >= 0 {
                        let nc = t_cur as usize;
                        let st = self.cand_reached[nc] & CAND_STATE_MASK;
                        if st != 2 {
                            let z2 = self.cand_z[nc];
                            let bot2 = self.cand_bot[nc];
                            let dz = z2 as isize - z1_isize;
                            let z2_i = z2 as usize;
                            // Never bridge across an already-rejected wall/box rim at target height.
                            if (cum_rej_cols & z_mask(z2_i.saturating_sub(1), z2_i + 1, sz)) != 0 {
                                t_cur = self.cand_next[nc];
                                continue;
                            }
                            let below_tread_mask = if z2_i >= 2 {
                                z_mask(z2_i.saturating_sub(4), z2_i - 2, sz)
                            } else {
                                0
                            };
                            let slab_over_air = u_has_under_air
                                || (below_tread_mask != 0 && (t_kf & below_tread_mask) != 0);
                            let flat_air_ok =
                                !plane_pierced && (slab_over_air || !flat_up_sub_air_blocked);
                            let flat_speckle =
                                flat_hr_ok && flat_air_ok && k_flat_ok && dz.abs() <= 1;
                            let uphill_hr_ok =
                                (cum_meas_m & z_mask(z2_i + 1, z2_i + headroom_cells, sz)) == 0;
                            // Never veto uphill tread bridging on `kf_cols` at `z2_i` (rays hitting
                            // the higher riser naturally cross open air at `z2_i` above the lower tread);
                            // enforce headroom, clean slope (`k_max_dz`), and exact metric step height.
                            let uphill_air_ok = slab_over_air || !flat_up_sub_air_blocked;
                            let uphill_riser = uphill_hr_ok
                                && uphill_air_ok
                                && dz > 0
                                && (dz as usize) <= k_max_dz
                                && metric_step_ok(
                                    ux as usize,
                                    uy as usize,
                                    z1_i,
                                    tx as usize,
                                    ty as usize,
                                    z2_i,
                                )
                                && (z2.saturating_sub(bot2.max(z1.saturating_sub(1))) as usize)
                                    <= riser_tol_cells;
                            let downhill_below_z2_mask = if z2_i >= 1 {
                                z_mask(z2_i.saturating_sub(4), z2_i - 1, sz)
                            } else {
                                0
                            };
                            // Symmetric with uphill_riser: on floating/switchback flights
                            // (`slab_over_air`), rays down to the lower tread naturally graze `z2_i`
                            // through open air; enforce headroom, `k_max_dz`, and `metric_step_ok`.
                            let downhill_air_below = !slab_over_air
                                && downhill_below_z2_mask != 0
                                && (cum_kf_cols & downhill_below_z2_mask) != 0;
                            let downhill_riser = flat_hr_ok
                                && !downhill_air_below
                                && dz < 0
                                && ((-dz) as usize) <= k_max_dz
                                && metric_step_ok(
                                    ux as usize,
                                    uy as usize,
                                    z1_i,
                                    tx as usize,
                                    ty as usize,
                                    z2_i,
                                );
                            if flat_speckle || uphill_riser || downhill_riser {
                                bridged = true;
                                if dz >= 0 {
                                    bridged_up_or_flat = true;
                                    bridge_top_z = bridge_top_z.max(z2_i);
                                } else {
                                    min_bridged_z =
                                        Some(min_bridged_z.map_or(z2_i, |p| p.min(z2_i)));
                                    bridge_bot_z = bridge_bot_z.min(z2_i);
                                }
                                if st == 0 {
                                    self.cand_reached[nc] =
                                        (self.cand_reached[nc] & !CAND_STATE_MASK) | 1;
                                    self.bfs_queue.push((tx as u16, ty as u16, nc as u32));
                                }
                            }
                        }
                        t_cur = self.cand_next[nc];
                    }
                    if bridged {
                        let fill_z = if bridged_up_or_flat {
                            z1_i
                        } else {
                            min_bridged_z.unwrap_or(z1_i)
                        };
                        let sup_top = bridge_top_z.max(fill_z) as u16;
                        let sup_bot = bridge_bot_z.min(fill_z) as u16;
                        for m in 1..k_i {
                            let fx = (ix + dx * m) as usize;
                            let fy = (iy + dy * m) as usize;
                            self.record_support(fy * sx + fx, fill_z, sup_top, sup_bot);
                        }
                        break;
                    }
                }
            }
            }

            if bfs_pass == 0 && bfs_reached < min_support_cells {
                // Pitched-stair rescue: if initial core seeds failed to reach a valid patch
                // (e.g. descending a steep 35 deg flight whose treads sit > 0.26 m below rz_exp),
                // seed the nearest unreached non-wall-skirt tread within 1.60 m (capped <= max_step
                // above rz_exp so illegal upward curbs are never seeded) and continue BFS.
                let fb_r = ((1.60 / res).ceil() as isize).max(6);
                let min_fb_z = (((rz_exp_m - 0.95) - aabb_min[2]) / res - 0.5).floor() as isize;
                let max_fb_z_m = (rz_exp_m + cfg.max_step_height_m).min(robot_pos[2] - 0.08);
                let max_fb_z = ((max_fb_z_m - aabb_min[2]) / res - 0.5).floor() as isize;
                let max_fb_z_hi =
                    (((max_fb_z_m + METRIC_STEP_TOL_M) - aabb_min[2]) / res).floor() as isize;
                let mut best_fb: Option<(isize, isize, isize, usize)> = None;
                for dy in -fb_r..=fb_r {
                    let iy = ry_i + dy;
                    if iy < 0 || iy >= sy as isize {
                        continue;
                    }
                    for dx in -fb_r..=fb_r {
                        let ix = rx_i + dx;
                        if ix < 0 || ix >= sx as isize {
                            continue;
                        }
                        let col = (iy as usize) * sx + (ix as usize);
                        let mut cur = self.col_head[col];
                        while cur >= 0 {
                            let c = cur as usize;
                            if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                                let cz = self.cand_z[c] as isize;
                                let fb_z_ok = cz >= min_fb_z
                                    && match z_bounds_at {
                                        Some(zb) if cz <= max_fb_z_hi => {
                                            match zb(ix as usize, iy as usize, cz as usize) {
                                                Some((_, top_max)) => {
                                                    (top_max as f64) <= max_fb_z_m + METRIC_STEP_TOL_M
                                                }
                                                None => cz <= max_fb_z,
                                            }
                                        }
                                        Some(_) => false,
                                        None => cz <= max_fb_z,
                                    };
                                if fb_z_ok && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize) {
                                    let score = dx * dx + dy * dy + (cz - rz_i).abs() * 2;
                                    if best_fb.is_none_or(|b| score < b.0) {
                                        best_fb = Some((score, ix, iy, c));
                                    }
                                }
                            }
                            cur = self.cand_next[c];
                        }
                    }
                }
                if let Some((_, bix, biy, bc)) = best_fb {
                    let bcz = self.cand_z[bc] as isize;
                    push_seed(bix, biy, bc, &mut self.bfs_queue, &mut self.cand_reached);
                    for dy in -3_isize..=3 {
                        let iy = biy + dy;
                        if iy < 0 || iy >= sy as isize {
                            continue;
                        }
                        for dx in -3_isize..=3 {
                            let ix = bix + dx;
                            if ix < 0 || ix >= sx as isize {
                                continue;
                            }
                            let col = (iy as usize) * sx + (ix as usize);
                            let mut cur = self.col_head[col];
                            while cur >= 0 {
                                let c = cur as usize;
                                if (self.cand_reached[c] & CAND_STATE_MASK) == 0 {
                                    let cz = self.cand_z[c] as isize;
                                    if (cz - bcz).abs() <= 1 && !is_wall_skirt(&self.meas_cols, ix, iy, cz as usize) {
                                        push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
                                    }
                                }
                                cur = self.cand_next[c];
                            }
                        }
                    }
                    continue;
                }
            }

            if !stair_scan_done {
                stair_scan_done = true;
                // Blind-cone multi-step staircase seeding (pure 3D geometry, zero fabricated floor):
                // When the sensor's lower FOV blind cone hides floor/Step 1 between the robot and
                // Step 2..N (or rear uphill / front downhill treads on steep pitched stairs), seed
                // ONLY unreached candidates separated by an unreached blind/riser gap with clean
                // headroom/no drop-off air AND backed outward by >= 2 further distinct legal stair
                // risers (>= 0.22 m, <= max_tan). Flat curbs/boxes fail the multi-step check.
                const RING8: [(isize, isize); 8] = [
                    (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1),
                ];
                let rz_chord = if (rz_foot_ref as isize - rz_i).abs() <= 2 {
                    rz_foot_ref
                } else {
                    rz_i.clamp(0, sz as isize - 1) as usize
                };
                let rz_chord_m = aabb_min[2] + (rz_chord as f64 + 0.5) * res;
                let r_min_cells = ((0.24 / res).floor() as isize).max(2);
                let r_max_cells = ((1.65 / res).ceil() as isize).max(r_min_cells + 2);
                let r_min2 = r_min_cells * r_min_cells;
                let r_max2 = r_max_cells * r_max_cells;
                let mut seeded_stair = false;
                for dy in -r_max_cells..=r_max_cells {
                    let iy = ry_i + dy;
                    if iy < 0 || iy >= sy as isize {
                        continue;
                    }
                    for dx in -r_max_cells..=r_max_cells {
                        let d2 = dx * dx + dy * dy;
                        if d2 < r_min2 || d2 > r_max2 {
                            continue;
                        }
                        let ix = rx_i + dx;
                        if ix < 0 || ix >= sx as isize {
                            continue;
                        }
                        let col = (iy as usize) * sx + (ix as usize);
                        if self.cand_any_cols[col] == 0 {
                            continue;
                        }
                        let d_xy = (d2 as f64).sqrt() * res;
                        let max_dz_m = (d_xy * max_tan + 0.5 * cfg.max_step_height_m).min(0.95);
                        let min_empty_run = if d_xy < 0.55 { 1 } else { 2 };
                        let mut cur = self.col_head[col];
                        while cur >= 0 {
                            let c = cur as usize;
                            cur = self.cand_next[c];
                            if (self.cand_reached[c] & CAND_STATE_MASK) != 0 {
                                continue;
                            }
                            let cz = self.cand_z[c] as usize;
                            let z_cand_m = metric_z_at(ix as usize, iy as usize, cz);
                            let dz_m = z_cand_m - rz_chord_m;
                            if dz_m.abs() < 0.14 || dz_m.abs() > max_dz_m {
                                continue;
                            }
                            if is_wall_skirt(&self.meas_cols, ix, iy, cz) {
                                continue;
                            }
                            // 1) Verify line-of-sight chord from robot footing crosses an actual
                            //    blind/unreached gap with clear headroom and zero drop-off air.
                            let steps = dx.abs().max(dy.abs()).max(2);
                            let mut ray_ok = true;
                            let mut empty_run = 0usize;
                            let mut max_empty_run = 0usize;
                            let cand_over_air = slab_over_air_ref
                                || (cz >= 2
                                    && (self.kf_cols[col]
                                        & z_mask(cz.saturating_sub(4), cz - 2, sz))
                                        != 0);
                            let drop_mask = if cz > rz_chord {
                                if rz_chord >= 2 && !cand_over_air {
                                    z_mask(rz_chord.saturating_sub(6), rz_chord - 2, sz)
                                } else {
                                    0
                                }
                            } else if cz >= 1 && !cand_over_air {
                                z_mask(cz.saturating_sub(4), cz - 1, sz)
                            } else {
                                0
                            };
                            for s in 1..steps {
                                let mx = rx_i + (dx * s) / steps;
                                let my = ry_i + (dy * s) / steps;
                                let ch_z = (rz_chord as isize
                                    + ((cz as isize - rz_chord as isize) * s) / steps)
                                    .clamp(0, sz as isize - 1) as usize;
                                let mc = (my as usize) * sx + (mx as usize);
                                if (self.meas_cols[mc]
                                    & z_mask(ch_z + 2, ch_z + headroom_cells, sz))
                                    != 0
                                {
                                    ray_ok = false;
                                    break;
                                }
                                if drop_mask != 0 && (self.kf_cols[mc] & drop_mask) != 0 {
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

                            // 2) Verify >= 2 further distinct legal stair risers continue outward
                            //    with total elevation change >= 0.22 m and slope <= max_tan.
                            let z_sign: isize = if cz > rz_chord { 1 } else { -1 };
                            let ang = (dy as f64).atan2(dx as f64);
                            let oct = ((ang / std::f64::consts::FRAC_PI_4).round() as isize)
                                .rem_euclid(8) as usize;
                            let mut stair_verified = false;
                            for &d_off in &[0usize, 1, 7] {
                                let (odx, ody) = RING8[(oct + d_off) & 7];
                                let (px, py) = (-ody, odx);
                                let step_h = if odx != 0 && ody != 0 {
                                    res * std::f64::consts::SQRT_2
                                } else {
                                    res
                                };
                                let max_k = ((1.15 / step_h).ceil() as isize).clamp(6, 16);
                                let mut cur_z = cz;
                                let mut cur_x = ix as usize;
                                let mut cur_y = iy as usize;
                                let mut last_level_z = cz as isize;
                                let mut distinct_levels = 0usize;
                                let mut gap = 0usize;
                                let mut last_k = 0isize;
                                for k in 1..=max_k {
                                    let bx = ix + odx * k;
                                    let by = iy + ody * k;
                                    let mut picked: Option<(usize, usize, usize)> = None;
                                    for &lat in &[0_isize, 1, -1] {
                                        let nx = bx + px * lat;
                                        let ny = by + py * lat;
                                        if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                            continue;
                                        }
                                        let nc = (ny as usize) * sx + (nx as usize);
                                        let band = z_mask(
                                            cur_z.saturating_sub(step_search_cells),
                                            cur_z + step_search_cells,
                                            sz,
                                        );
                                        let bits = self.cand_any_cols[nc] & band;
                                        if bits == 0 {
                                            continue;
                                        }
                                        // Prefer candidate continuing in `z_sign` within legal step.
                                        let target_z = (cur_z as isize + z_sign).clamp(0, sz as isize - 1);
                                        if let Some(nz_u16) = nearest_bit_u128(bits, target_z) {
                                            let nz = nz_u16 as usize;
                                            let step_dz = nz as isize - cur_z as isize;
                                            if step_dz * z_sign >= -1
                                                && metric_step_ok(cur_x, cur_y, cur_z, nx as usize, ny as usize, nz)
                                                && (self.meas_cols[nc] & z_mask(nz + 1, nz + headroom_cells, sz)) == 0
                                                && !is_wall_skirt(&self.meas_cols, nx, ny, nz)
                                            {
                                                picked = Some((nx as usize, ny as usize, nz));
                                                break;
                                            }
                                        }
                                    }
                                    if let Some((nx, ny, nz)) = picked {
                                        if (nz as isize - last_level_z) * z_sign >= 1 {
                                            distinct_levels += 1;
                                            last_level_z = nz as isize;
                                        }
                                        cur_x = nx;
                                        cur_y = ny;
                                        cur_z = nz;
                                        last_k = k;
                                        gap = 0;
                                    } else {
                                        gap += 1;
                                        if gap > 2 {
                                            break;
                                        }
                                    }
                                }
                                if distinct_levels >= 2 && last_k >= 2 {
                                    let out_dz = (metric_z_at(cur_x, cur_y, cur_z) - z_cand_m)
                                        * (z_sign as f64);
                                    let out_dist = (last_k as f64) * step_h;
                                    if out_dz >= 0.22 && out_dz <= out_dist * max_tan + 0.08 {
                                        stair_verified = true;
                                        break;
                                    }
                                }
                            }
                            if stair_verified {
                                push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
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

        // Pass 3c: close small enclosed sparse-scan pinholes (up to 2x2 or 1x3 cells) bounded
        // on all 4 cardinal sides by continuous reached solid-ground support at compatible
        // elevation, so grazing outdoor rays through sparse gaps do not leave false cliffs.
        self.pinholes.clear();
        if sx >= 5 && sy >= 5 {
            const CARD4: [(isize, isize); 4] = [(-1, 0), (1, 0), (0, -1), (0, 1)];
            let sup_cols = &self.sup_cols;
            let has_multi_cell_air_below = |col: usize, z_v: usize| -> bool {
                if z_v < 3 {
                    return false;
                }
                let mask = z_mask(z_v.saturating_sub(6), z_v - 3, sz);
                (self.kf_cols[col] & mask).count_ones() >= 2
            };
            for iy in 1..(sy - 1) {
                let row = iy * sx;
                let row_up = row - sx;
                let row_dn = row + sx;
                for ix in 1..(sx - 1) {
                    let col = row + ix;
                    let self_bits = sup_cols[col];
                    let left_bits = sup_cols[col - 1];
                    // Fast single-layer skip: already supported within +-1 of single-level left neighbor.
                    if self_bits != 0
                        && left_bits != 0
                        && (left_bits & (left_bits - 1)) == 0
                        && (self_bits & (left_bits | (left_bits << 1) | (left_bits >> 1))) != 0
                    {
                        continue;
                    }
                    // Prune ~98% of cells in O(1) before any 4-cardinal walk.
                    let nb3_any = u8::from(sup_cols[row_up + ix - 1] != 0)
                        + u8::from(sup_cols[row_up + ix] != 0)
                        + u8::from(sup_cols[row_up + ix + 1] != 0)
                        + u8::from(left_bits != 0)
                        + u8::from(sup_cols[col + 1] != 0)
                        + u8::from(sup_cols[row_dn + ix - 1] != 0)
                        + u8::from(sup_cols[row_dn + ix] != 0)
                        + u8::from(sup_cols[row_dn + ix + 1] != 0);
                    if nb3_any < 5 {
                        continue;
                    }
                    let ix_i = ix as isize;
                    let iy_i = iy as isize;
                    let mut card_z = [0u16; 4];
                    let mut card_cols = [0usize; 4];
                    let mut card_dist = [0isize; 4];
                    let mut all_card = true;
                    let mut ref_z: Option<isize> = None;
                    for (ci, &(dx, dy)) in CARD4.iter().enumerate() {
                        let mut found = None;
                        for k in 1..=3_isize {
                            let nx = ix_i + dx * k;
                            let ny = iy_i + dy * k;
                            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                break;
                            }
                            let nc = (ny as usize) * sx + (nx as usize);
                            let n_bits = sup_cols[nc];
                            if n_bits != 0 {
                                let target = ref_z.unwrap_or(rz_i);
                                if let Some(zv) = nearest_bit_u128(n_bits, target) {
                                    found = Some((nc, zv, k));
                                    break;
                                }
                            }
                        }
                        if let Some((nc, zv, k)) = found {
                            card_cols[ci] = nc;
                            card_z[ci] = zv;
                            card_dist[ci] = k;
                            if ref_z.is_none() {
                                ref_z = Some(zv as isize);
                            }
                        } else {
                            all_card = false;
                            break;
                        }
                    }
                    let span_x = card_dist[0] + card_dist[1];
                    let span_y = card_dist[2] + card_dist[3];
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
                    let z_fill = ((card_z[0] as usize
                        + card_z[1] as usize
                        + card_z[2] as usize
                        + card_z[3] as usize
                        + 2)
                        / 4) as u16;
                    let fill_band = z_mask((z_fill as usize).saturating_sub(2), z_fill as usize + 2, sz);
                    if (self_bits & fill_band) != 0 {
                        continue;
                    }
                    if (self.meas_cols[col]
                        & z_mask(z_fill as usize + 1, z_fill as usize + floor_clear_cells, sz))
                        != 0
                    {
                        continue;
                    }
                    let floating_nb = card_cols
                        .iter()
                        .zip(card_z.iter())
                        .filter(|&(&nc, &zv)| has_multi_cell_air_below(nc, zv as usize))
                        .count();
                    if floating_nb >= 2 && (self.kf_cols[col] & (1u128 << (z_fill as usize))) != 0 {
                        continue;
                    }
                    let nb3 = u8::from((sup_cols[row_up + ix - 1] & fill_band) != 0)
                        + u8::from((sup_cols[row_up + ix] & fill_band) != 0)
                        + u8::from((sup_cols[row_up + ix + 1] & fill_band) != 0)
                        + u8::from((left_bits & fill_band) != 0)
                        + u8::from((sup_cols[col + 1] & fill_band) != 0)
                        + u8::from((sup_cols[row_dn + ix - 1] & fill_band) != 0)
                        + u8::from((sup_cols[row_dn + ix] & fill_band) != 0)
                        + u8::from((sup_cols[row_dn + ix + 1] & fill_band) != 0);
                    if nb3 >= 5 {
                        self.pinholes.push((col, z_fill));
                    }
                }
            }
            for i in 0..self.pinholes.len() {
                let (col, z_fill) = self.pinholes[i];
                self.record_support(col, z_fill as usize, z_fill, z_fill);
            }
        }

        // Pass 4: every measured voxel not accounted for as a reached support surface is marked
        // in `obs_cols`, skipping isolated 6-face known-free mid-air speckles. For measured
        // treads/floors, absorb contiguous vertical riser runs up to `max_step_height_m` (stopping
        // at the first empty gap so hollow stair soffits and deeper subsurface returns stay 100%
        // solid in `obs_cols`); unmeasured/bridged support stays capped to thin slab `<= 0.16 m`.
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
                let mut s_cur = self.col_sup_head[col];
                let rf_col = self.rf_cols[col];
                while s_cur >= 0 {
                    let si = s_cur as usize;
                    let zs = self.sup_z[si] as usize;
                    let riser_lo = zs.saturating_sub(riser_thick_cells);
                    let lo = if (m_col & (1u128 << zs)) != 0 {
                        // Stop at the first empty gap below a measured floor/tread so hollow stair
                        // soffits and > max_step_height_m returns remain solid in `obs_cols`.
                        let mut cur = zs;
                        while cur > riser_lo && (m_col & (1u128 << (cur - 1))) != 0 {
                            cur -= 1;
                        }
                        cur
                    } else {
                        zs.saturating_sub(floor_thick_cells)
                    };
                    walkable_mask |= z_mask(lo, zs, sz);
                    // On stair nosing columns sharing an upper tread `zs` and a shadowed lower
                    // tread within `max_step_height_m`, absorb only lower bits directly continuing
                    // an adjacent walked support tread (`nb_sup_4`); hanging soffits have no
                    // adjacent support at that Z and stay solid in `obs_cols`.
                    if zs > riser_lo {
                        walkable_mask |= m_col & nb_sup_4 & z_mask(riser_lo, zs - 1, sz);
                    }
                    s_cur = self.sup_next[si];
                }
                let mut obs_col = m_col & !walkable_mask;
                if obs_col != 0 && rf_col != 0 {
                    let mut rem = obs_col;
                    while rem != 0 {
                        let iz = rem.trailing_zeros() as usize;
                        rem &= rem - 1;
                        if iz > 0 && iz + 1 < sz {
                            let ud = (1u128 << (iz - 1)) | (1u128 << (iz + 1));
                            if (rf_col & ud) == ud
                                && is_isolated_air_speckle(
                                    &self.meas_cols,
                                    &self.rf_cols,
                                    sx,
                                    sy,
                                    sz,
                                    ix,
                                    iy,
                                    iz,
                                )
                            {
                                obs_col &= !(1u128 << iz);
                            }
                        }
                    }
                }
                self.obs_cols[col] = obs_col;
            }
        }
        true
    }

    #[inline(always)]
    fn record_support(&mut self, col: usize, bit_z: usize, top_z: u16, bot_z: u16) {
        self.sup_cols[col] |= 1u128 << bit_z;
        let s_idx = self.sup_z.len();
        let s_next = self.col_sup_head[col];
        self.col_sup_head[col] = s_idx as i32;
        self.sup_z.push(top_z);
        self.sup_bot.push(bot_z);
        self.sup_next.push(s_next);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
            configured_resolution: res, cylinder_offset: 0.19, cylinder_radius: 0.25,
            clearance_below: 0.10, clearance_above: 0.24, heading_align_threshold_rad: 0.90,
            max_departure_yaw_rate_rad_s: 1.0, heading_sweep_padding: 0.0, robot_yaw: 0.0,
            robot_pos, prediction_age_s: 0.0, prediction_horizon_s: 0.0,
            size_x: sx as i32, size_y: sy as i32, size_z: sz as i32, resolution: res,
            aabb_min, aabb_max, grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0, grid_from_planning_cos: 1.0, grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(), inflated_bytes: 0,
            measured_bits: std::ptr::null(), measured_bytes: 0,
            body_headings: std::ptr::null(), body_headings_count: 0,
            no_go_boxes: std::ptr::null(), no_go_count: 0,
            predictions: std::ptr::null(), prediction_count: 0,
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
}
