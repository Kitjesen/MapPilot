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
                    self.record_support(col, z_cell, z_cell as u16);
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
            self.record_support(u_col, z1_i, z1);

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
                    let mut t_cur = self.col_head[t_col];
                    while t_cur >= 0 {
                        let nc = t_cur as usize;
                        let st = self.cand_reached[nc] & CAND_STATE_MASK;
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
                            }
                            if st == 0 {
                                self.cand_reached[nc] =
                                    (self.cand_reached[nc] & !CAND_STATE_MASK) | 1;
                                self.bfs_queue.push((tx as u16, ty as u16, nc as u32));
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
                        for m in 1..k_i {
                            let fx = (ix + dx * m) as usize;
                            let fy = (iy + dy * m) as usize;
                            self.record_support(fy * sx + fx, fill_z, sup_top);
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
                self.record_support(col, z_fill as usize, z_fill);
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
    fn record_support(&mut self, col: usize, bit_z: usize, top_z: u16) {
        self.sup_cols[col] |= 1u128 << bit_z;
        let s_idx = self.sup_z.len();
        let s_next = self.col_sup_head[col];
        self.col_sup_head[col] = s_idx as i32;
        self.sup_z.push(top_z);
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

}
