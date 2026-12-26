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

#[derive(Clone, Copy, Default)]
struct LocalRouteSeg {
    ax: f64,
    ay: f64,
    az_floor: f64,
    dx: f64,
    dy: f64,
    dz: f64,
    inv_l2: f64,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    is_non_flat: bool,
}

const CAND_STATE_MASK: u8 = 0x03;
const CAND_TREAD_TESTED: u8 = 0x80;
const CAND_TREAD_OK: u8 = 0x40;
// Allows +/-1.5 cm real-LiDAR return spread on legal max-height stair steps (e.g. 25 cm).
const METRIC_STEP_TOL_M: f64 = 0.015;

type VoxelZBoundsFn<'a> = &'a dyn Fn(usize, usize, usize) -> Option<(f32, f32)>;

#[derive(Default)]
pub struct LocalSurfaceClassifier {
    meas_cols: Vec<u128>,
    kf_cols: Vec<u128>,
    sup_cols: Vec<u128>,
    obs_cols: Vec<u128>,
    raw_top_cols: Vec<u128>,
    raw_thin_cols: Vec<u128>,
    raw_riser_cols: Vec<u128>,
    cand_thin_cols: Vec<u128>,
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
    cand_best_cost: Vec<u8>,
    wall_rims: Vec<(u16, u16, u16)>,
    is_rim_col: Vec<bool>,
    rim_buckets: [Vec<(u16, u16, u16)>; 7],
    bfs_queue: Vec<(u16, u16, u32)>,
    route_arc: Vec<f64>,
    route_local_segs: Vec<LocalRouteSeg>,
    route_residuals: Vec<f64>,
    route_col_cands: Vec<(bool, f64, f64, f64)>,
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

#[inline(always)]
fn project_local_seg_2d(wx: f64, wy: f64, seg: &LocalRouteSeg) -> (f64, f64) {
    let t = if seg.inv_l2 > 0.0 {
        (((wx - seg.ax) * seg.dx + (wy - seg.ay) * seg.dy) * seg.inv_l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let ex = wx - (seg.ax + t * seg.dx);
    let ey = wy - (seg.ay + t * seg.dy);
    (t, ex * ex + ey * ey)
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
        self.classify_with_prior(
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
            support_out,
            obstacle_out,
        )
    }

    /// Classify 3D support vs obstacle voxels, optionally fusing an active 3D global route
    /// (TGS-Planner Eq. 11-12 non-flat stair surface protection).
    #[allow(clippy::too_many_arguments)]
    pub fn classify_with_prior(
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
            None,
            support_out,
            obstacle_out,
        )
    }

    /// Like `classify_with_prior`, using per-voxel metric `(min_z, max_z)` hit bounds
    /// (world meters) for phase-invariant step height checks.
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
    /// skipping Z-major bitmap unpacking. Always populates `sup_cols()` and `obs_cols()`;
    /// packs `support_out` / `obstacle_out` whenever non-empty slices (`>= req_bytes`) are passed.
    #[allow(clippy::too_many_arguments)]
    pub fn classify_with_prior_cols(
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
            robot_pos,
            cfg,
            stair_route,
            None,
            support_out,
            obstacle_out,
        )
    }

    /// Like `classify_with_prior_cols`, using per-voxel metric `(min_z, max_z)` hit bounds
    /// (world meters) for phase-invariant step height checks.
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
        stair_route: Option<&[[f64; 3]]>,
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
        self.cand_thin_cols.resize(plane, 0);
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
        self.wall_rims.clear();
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
                        self.cand_thin_cols[col] = 0;
                    }
                    continue;
                }
                let kf_col = self.kf_cols[col] & all_z_mask;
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
                            // Ignore overhead handrails/balustrades/twigs (>= +0.24 m above tread)
                            // separated by open air so they cannot erase the floor/tread below.
                            if oz >= iz + 3 {
                                let kf_gap = (kf_col & z_mask(iz + 1, oz - 1, sz)).count_ones();
                                if kf_gap >= 2
                                    || (kf_gap >= 1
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
                                &self.kf_cols,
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
                self.cand_thin_cols[col] = 0;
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
                let mut c_thin = 0u128;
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
                        let mut found = false;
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
                                            found = true;
                                            break 'nb_scan;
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
                        let bit = 1u128 << iz_u;
                        c_any |= bit;
                        if span <= riser_tol_cells {
                            c_thin |= bit;
                        }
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
                            let bit = 1u128 << iz_u;
                            c_any |= bit;
                            c_thin |= bit;
                        } else {
                            self.wall_rims.push((ix as u16, iy as u16, iz));
                        }
                    }
                    r_cur = self.raw_next[ri];
                }
                self.col_head[col] = c_head;
                self.cand_any_cols[col] = c_any;
                self.cand_thin_cols[col] = c_thin;
            }
        }

        // Pass 1c: exclude obstacle/box tops connected to tall wall rims without jumping gaps
        // or evicting stair treads/landings/open floors that connect cleanly away from rims.
        if !self.wall_rims.is_empty() {
            let rim_r = ((0.16 / res).ceil() as isize).clamp(1, 3);
            let max_cost = (rim_r as usize) * 2;
            let tread_r = ((cfg.min_tread_depth_m + 0.22) / res).ceil().clamp(4.0, 10.0) as isize;
            let chain_r =
                ((2.0 * cfg.min_tread_depth_m + 0.24) / res).ceil().clamp(6.0, 14.0) as isize;
            let open_floor_cells = ((0.40 / res).ceil() as isize).max(5);
            if self.is_rim_col.len() < plane {
                self.is_rim_col.resize(plane, false);
            }
            for &(wx, wy, _) in &self.wall_rims {
                self.is_rim_col[(wy as usize) * sx + (wx as usize)] = true;
            }
            self.cand_best_cost.resize(self.cand_z.len(), u8::MAX);
            self.cand_best_cost.fill(u8::MAX);
            for b in &mut self.rim_buckets {
                b.clear();
            }

            let col_head = &self.col_head;
            let cand_z = &self.cand_z;
            let cand_bot = &self.cand_bot;
            let cand_next = &self.cand_next;
            let cand_any_cols = &self.cand_any_cols;
            let cand_thin_cols = &self.cand_thin_cols;
            let meas_cols = &self.meas_cols;
            let is_rim_col = &self.is_rim_col;
            let cand_reached = &mut self.cand_reached;
            let cand_best_cost = &mut self.cand_best_cost;
            let rejected_cols = &mut self.rejected_cols;
            let rejected_touched = &mut self.rejected_touched;

            let mut record_rejected_col = |col: usize, cz: u16| {
                if rejected_cols[col] == 0 {
                    rejected_touched.push(col);
                }
                rejected_cols[col] |= 1u128 << (cz as usize);
            };

            let eval_tread_supported = |ix: isize, iy: isize, cz: u16, bot: u16| -> bool {
                if (cz - bot) as usize > riser_tol_cells {
                    return false;
                }
                let cz_u = cz as usize;
                let flat_mask = z_mask(cz_u.saturating_sub(1), cz_u + 1, sz);
                let mut flat_nb = 0usize;
                for dy in -1_isize..=1 {
                    let ny = iy + dy;
                    if ny < 0 || ny >= sy as isize {
                        continue;
                    }
                    let row = (ny as usize) * sx;
                    for dx in -1_isize..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = ix + dx;
                        if nx < 0 || nx >= sx as isize {
                            continue;
                        }
                        if (cand_thin_cols[row + (nx as usize)] & flat_mask) != 0 {
                            flat_nb += 1;
                        }
                    }
                }
                if flat_nb < 2 {
                    return false;
                }
                let wall_block_mask = z_mask(cz_u + max_step_cells + 1, cz_u + headroom_cells, sz);
                // Exempt wide open floors/landings (>= 0.40 m contiguous in both X and Y
                // without hitting enclosing box rims), keeping <= 0.35 m box/curb tops blocked.
                let horiz_span = |ax: isize, ay: isize| -> isize {
                    let mut cnt = 1isize;
                    for sign in [-1_isize, 1] {
                        for k in 1..open_floor_cells {
                            let nx = ix + ax * sign * k;
                            let ny = iy + ay * sign * k;
                            if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                                break;
                            }
                            let col = (ny as usize) * sx + (nx as usize);
                            if is_rim_col[col]
                                || (meas_cols[col] & wall_block_mask) != 0
                                || (cand_thin_cols[col] & flat_mask) == 0
                            {
                                break;
                            }
                            cnt += 1;
                        }
                    }
                    cnt
                };
                if horiz_span(1, 0) >= open_floor_cells && horiz_span(0, 1) >= open_floor_cells {
                    return true;
                }
                // Rays stop on any wall_rim column (box perimeter wall) or headroom obstacle.
                // Accept either a single >= 2-cell step within `tread_r` or a monotonic staircase
                // chain (`dz >= 1` twice in the same direction summing to >= 2, e.g. 15 cm steps at 8 cm).
                let up_single_mask = z_mask(cz_u + 2, cz_u + max_step_cells, sz);
                let dn_single_mask = if cz_u >= 2 {
                    z_mask(cz_u.saturating_sub(max_step_cells), cz_u - 2, sz)
                } else {
                    0
                };
                let single_step_mask = up_single_mask | dn_single_mask;
                for &(ax, ay) in &DIRS8 {
                    let mut up_z = cz_u;
                    let mut up_steps = 0u8;
                    let mut dn_z = cz_u;
                    let mut dn_steps = 0u8;
                    for k in 1..=chain_r {
                        let nx = ix + ax * k;
                        let ny = iy + ay * k;
                        if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                            break;
                        }
                        let col = (ny as usize) * sx + (nx as usize);
                        let dyn_block_mask =
                            z_mask(up_z + max_step_cells + 1, up_z + headroom_cells, sz);
                        if is_rim_col[col] || (meas_cols[col] & dyn_block_mask) != 0 {
                            break;
                        }
                        let c_bits = cand_thin_cols[col];
                        if c_bits == 0 {
                            continue;
                        }
                        if k <= tread_r && (c_bits & single_step_mask) != 0 {
                            return true;
                        }
                        let up_band = c_bits & z_mask(up_z + 1, up_z + max_step_cells, sz);
                        if up_band != 0 {
                            up_z = up_band.trailing_zeros() as usize;
                            up_steps += 1;
                            if up_steps >= 2 && up_z >= cz_u + 2 {
                                return true;
                            }
                        }
                        if dn_z >= 1 {
                            let dn_band =
                                c_bits & z_mask(dn_z.saturating_sub(max_step_cells), dn_z - 1, sz);
                            if dn_band != 0 {
                                dn_z = 127 - dn_band.leading_zeros() as usize;
                                dn_steps += 1;
                                if dn_steps >= 2 && cz_u >= dn_z + 2 {
                                    return true;
                                }
                            }
                        }
                    }
                }
                false
            };

            for &(wx, wy, wz) in &self.wall_rims {
                let col = (wy as usize) * sx + (wx as usize);
                let wz_mask = z_mask((wz as usize).saturating_sub(1), (wz as usize) + 1, sz);
                if (cand_any_cols[col] & wz_mask) != 0 {
                    let mut cur = col_head[col];
                    while cur >= 0 {
                        let c = cur as usize;
                        if (cand_z[c] as isize - wz as isize).abs() <= 1 {
                            cand_best_cost[c] = 0;
                            cand_reached[c] = (cand_reached[c] & !CAND_STATE_MASK) | 2;
                            record_rejected_col(col, cand_z[c]);
                        }
                        cur = cand_next[c];
                    }
                }
                self.rim_buckets[0].push((wx, wy, wz));
            }

            // Multi-source octile bucketed BFS: step cost 2 cardinal / 3 diagonal with budget
            // `2 * rim_r` reproduces the exact Euclidean disk `dx^2 + dy^2 <= rim_r^2` for
            // `rim_r in 1..=3` while expanding each candidate at most once.
            for cost in 0..=max_cost {
                let mut idx = 0usize;
                while idx < self.rim_buckets[cost].len() {
                    let (cx_u, cy_u, wz_ref) = self.rim_buckets[cost][idx];
                    idx += 1;
                    let cxi = cx_u as isize;
                    let cyi = cy_u as isize;
                    let wzi = wz_ref as isize;
                    let wz_mask =
                        z_mask((wz_ref as usize).saturating_sub(1), (wz_ref as usize) + 1, sz);
                    for &(dx, dy) in &DIRS8 {
                        let step_cost = if dx != 0 && dy != 0 { 3usize } else { 2usize };
                        let next_cost = cost + step_cost;
                        if next_cost > max_cost {
                            continue;
                        }
                        let nx = cxi + dx;
                        let ny = cyi + dy;
                        if nx < 0 || nx >= sx as isize || ny < 0 || ny >= sy as isize {
                            continue;
                        }
                        let ncol = (ny as usize) * sx + (nx as usize);
                        if (cand_any_cols[ncol] & wz_mask) == 0 {
                            continue;
                        }
                        let next_cost_u8 = next_cost as u8;
                        let mut should_push = false;
                        let mut ccur = col_head[ncol];
                        while ccur >= 0 {
                            let c = ccur as usize;
                            let cz = cand_z[c];
                            if (cz as isize - wzi).abs() <= 1 && next_cost_u8 < cand_best_cost[c] {
                                let flags = cand_reached[c];
                                let supported = if (flags & CAND_TREAD_TESTED) != 0 {
                                    (flags & CAND_TREAD_OK) != 0
                                } else {
                                    let ok = eval_tread_supported(nx, ny, cz, cand_bot[c]);
                                    cand_reached[c] = flags
                                        | CAND_TREAD_TESTED
                                        | if ok { CAND_TREAD_OK } else { 0 };
                                    ok
                                };
                                if !supported {
                                    cand_best_cost[c] = next_cost_u8;
                                    cand_reached[c] = (cand_reached[c] & !CAND_STATE_MASK) | 2;
                                    record_rejected_col(ncol, cz);
                                    should_push = true;
                                }
                            }
                            ccur = cand_next[c];
                        }
                        if should_push && next_cost + 2 <= max_cost {
                            self.rim_buckets[next_cost].push((nx as u16, ny as u16, wz_ref));
                        }
                    }
                }
            }
            for &(wx, wy, _) in &self.wall_rims {
                self.is_rim_col[(wy as usize) * sx + (wx as usize)] = false;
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
        let is_wall_skirt = |ix: isize, iy: isize, cz: usize| -> bool {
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
                    if (self.meas_cols[n_row + (nx as usize)] & tall_mask) != 0 {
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
                        if z_ok && !is_wall_skirt(ix, iy, cz as usize) {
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

        // Sparse-scan fallback when directly underfoot has no hits (e.g. pitched stance at ledge).
        if self.bfs_queue.is_empty() {
            let fb_r = ((1.20 / res).ceil() as isize).max(4);
            let mut best: Option<(isize, isize, isize, usize)> = None;
            let min_fb_z = (((rz_exp_m - 0.65) - aabb_min[2]) / res - 0.5).floor() as isize;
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
                            if fb_z_ok && !is_wall_skirt(ix, iy, cz as usize) {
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
            if let Some((_, ix, iy, c)) = best {
                best_seed = Some((0, self.cand_z[c] as usize));
                push_seed(ix, iy, c, &mut self.bfs_queue, &mut self.cand_reached);
            }
        }

        // Fill underbody LiDAR blind-zone support disc ONLY when real ground seeds exist.
        if !self.bfs_queue.is_empty() {
            let rz_foot = best_seed
                .map(|b| b.1)
                .unwrap_or_else(|| rz_i.clamp(0, sz as isize - 1) as usize);
            let disc_r = ((0.65 / res).ceil() as isize).clamp(2, 14);
            let disc_r2 = disc_r * disc_r;
            // Only skip underbody disc fill if a real surface exists within 2 cells (10 cm)
            // below rz_foot or an obstacle exists above rz_foot; do not let a lower floor 30 cm
            // beneath a floating stair suppress the standing support disc on Steps 2-3.
            let near_foot_mask = z_mask(rz_foot.saturating_sub(2), rz_foot + headroom_cells, sz);
            let under_mask_foot = if rz_foot >= 2 {
                z_mask(rz_foot.saturating_sub(riser_tol_cells.max(6)), rz_foot - 2, sz)
            } else {
                0
            };
            // On open-underside floating stairs or thin elevated decks (where lower-floor air
            // was scanned earlier), real ground seeds already sit over `under_mask_foot` air;
            // only reject disc cells where rays pierced the deck plane itself (e.g. stairwell drop).
            let under_slab_air = under_mask_foot != 0
                && self.bfs_queue.iter().any(|&(sx_u, sy_u, _)| {
                    let sc = (sy_u as usize) * sx + (sx_u as usize);
                    (self.kf_cols[sc] & under_mask_foot) != 0
                });
            let foot_drop_mask: u128 = if under_slab_air {
                (1u128 << rz_foot) & all_z_mask
            } else {
                under_mask_foot
            };
            for dy in -disc_r..=disc_r {
                let iy = ry_i + dy;
                if iy < 0 || iy >= sy as isize {
                    continue;
                }
                for dx in -disc_r..=disc_r {
                    if dx * dx + dy * dy > disc_r2 {
                        continue;
                    }
                    let ix = rx_i + dx;
                    if ix < 0 || ix >= sx as isize {
                        continue;
                    }
                    let col = (iy as usize) * sx + (ix as usize);
                    if (self.meas_cols[col] & near_foot_mask) != 0 {
                        continue;
                    }
                    if foot_drop_mask != 0 && (self.kf_cols[col] & foot_drop_mask) != 0 {
                        continue;
                    }
                    self.record_support(col, rz_foot, rz_foot as u16, rz_foot as u16);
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

        // Pass 3: connected 3D multi-level BFS + occluded uphill tread bridging.
        let mut bfs_head = 0usize;
        let mut bfs_reached = 0usize;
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
            let riser_air_mask = if z1_i >= 1 {
                z_mask(z1_i.saturating_sub(2), z1_i - 1, sz)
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
                // 2) uphill/downhill stair riser shadows up to `stair_bridge_m` without crossing known_free
                let (k_max, flat_lut, dz_lut) = if dx != 0 && dy != 0 {
                    (diag_k_max, &diag_flat_ok, &diag_max_dz)
                } else {
                    (card_k_max, &card_flat_ok, &card_max_dz)
                };
                if direct_connected || k_max < 2 {
                    continue;
                }
                let mut flat_up_sub_air_blocked = false;
                let mut riser_air_blocked = false;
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
                    if riser_air_mask != 0 && (m_kf & riser_air_mask) != 0 {
                        riser_air_blocked = true;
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
                            // Never bridge across an already-rejected box rim/top at target height.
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
                            let flat_air_ok = if slab_over_air {
                                !plane_pierced
                            } else {
                                !flat_up_sub_air_blocked
                            };
                            let flat_speckle =
                                flat_hr_ok && flat_air_ok && k_flat_ok && dz.abs() <= 1;
                            let uphill_hr_ok =
                                (cum_meas_m & z_mask(z2_i + 1, z2_i + headroom_cells, sz)) == 0;
                            let uphill_air_ok = if slab_over_air {
                                (cum_kf_cols & (1u128 << z2_i)) == 0
                            } else {
                                !flat_up_sub_air_blocked && !(plane_pierced && riser_air_blocked)
                            };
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
                            let downhill_air_below = if slab_over_air {
                                (cum_kf_cols & (1u128 << z2_i)) != 0
                            } else {
                                downhill_below_z2_mask != 0
                                    && (cum_kf_cols & downhill_below_z2_mask) != 0
                            };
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
        // Pass 3b (TGS-Planner Eq. 11-12): on mapped non-flat stair route corridors, align
        // 1-DoF vertical drift b_z and protect measured stair tread/riser returns that sit on
        // the prior surface without tall obstacles above them, so sparse Mid-360 scans or 8 cm
        // quantization never dump mapped stairs into `obstacle_out`.
        if let Some(route) = stair_route.filter(|r| r.len() >= 2) {
            bfs_reached += self.protect_stair_route_corridor(
                route,
                sx,
                sy,
                sz,
                res,
                aabb_min,
                robot_pos,
                cfg,
                headroom_cells,
                all_z_mask,
            );
        }

        let min_support_cells = ((0.04 / (res * res)).ceil() as usize).clamp(4, 16);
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

        // Pass 4: every measured voxel not accounted for as a reached support tread/riser
        // is marked in `obs_cols`, skipping isolated 6-face known-free mid-air speckles.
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
                // Build bitmask of Z slices covered by reached support (tread + riser + bounded subsurface noise).
                let mut walkable_mask = 0u128;
                let mut s_cur = self.col_sup_head[col];
                let kf_col = self.kf_cols[col];
                while s_cur >= 0 {
                    let si = s_cur as usize;
                    let zs = self.sup_z[si] as usize;
                    let mut lo = zs.saturating_sub(riser_tol_cells).min(self.sup_bot[si] as usize);
                    let sub_lo = zs.saturating_sub(riser_tol_cells + 2);
                    if sub_lo < lo && (kf_col & z_mask(sub_lo, lo - 1, sz)) == 0 {
                        lo = sub_lo;
                    }
                    walkable_mask |= z_mask(lo, zs, sz);
                    s_cur = self.sup_next[si];
                }
                let mut obs_col = m_col & !walkable_mask;
                if obs_col != 0 && kf_col != 0 {
                    let mut rem = obs_col;
                    while rem != 0 {
                        let iz = rem.trailing_zeros() as usize;
                        rem &= rem - 1;
                        if iz > 0 && iz + 1 < sz {
                            let ud = (1u128 << (iz - 1)) | (1u128 << (iz + 1));
                            if (kf_col & ud) == ud
                                && is_isolated_air_speckle(
                                    &self.meas_cols,
                                    &self.kf_cols,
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

    #[allow(clippy::too_many_arguments)]
    fn protect_stair_route_corridor(
        &mut self,
        route: &[[f64; 3]],
        sx: usize,
        sy: usize,
        sz: usize,
        res: f64,
        aabb_min: [f64; 3],
        robot_pos: [f64; 3],
        cfg: LocalSurfaceConfig,
        headroom_cells: usize,
        all_z_mask: u128,
    ) -> usize {
        let n = route.len();
        let max_x = aabb_min[0] + (sx as f64) * res;
        let max_y = aabb_min[1] + (sy as f64) * res;
        let max_z = aabb_min[2] + (sz as f64) * res;
        let corridor_hw = 0.85_f64;
        // Cover sawtooth stair nosings (~0.08 m above the diagonal polyline) while keeping
        // >= 20-24 cm boxes on stair treads firmly inside `above_mask`.
        let tau_obs = 0.11_f64.max(res);
        let below_band = cfg.max_step_height_m + 0.04;
        let z_pad = 0.25_f64;
        // Restrict tread-protection veto band to <= 0.30 m so boxes sitting on treads still
        // veto protection while overhead handrails/soffits remain in `obs_cols` without erasing treads.
        let veto_cells = ((0.30 / res).ceil() as usize).clamp(1, headroom_cells);

        // Fast-path skip for flat routes: skip arc-length and corridor scans when no local
        // route segment overlapping the padded AABB varies by >= 0.06 m in Z.
        let xy_pad = corridor_hw + 0.75;
        let (mut loc_z_min, mut loc_z_max) = (f64::INFINITY, f64::NEG_INFINITY);
        for w in route.windows(2) {
            let (a, b) = (w[0], w[1]);
            if a[0].max(b[0]) < aabb_min[0] - xy_pad
                || a[0].min(b[0]) > max_x + xy_pad
                || a[1].max(b[1]) < aabb_min[1] - xy_pad
                || a[1].min(b[1]) > max_y + xy_pad
            {
                continue;
            }
            if a[2].is_finite() {
                loc_z_min = loc_z_min.min(a[2]);
                loc_z_max = loc_z_max.max(a[2]);
            }
            if b[2].is_finite() {
                loc_z_min = loc_z_min.min(b[2]);
                loc_z_max = loc_z_max.max(b[2]);
            }
            if loc_z_max - loc_z_min >= 0.06 {
                break;
            }
        }
        if !loc_z_min.is_finite() || loc_z_max - loc_z_min < 0.06 {
            return 0;
        }

        // 1. Arc-length & non-flat mask (TGS-Planner flat_span_thresh = 0.07 m over +-0.70 m).
        self.route_arc.clear();
        self.route_arc.push(0.0_f64);
        for i in 1..n {
            let d = (route[i][0] - route[i - 1][0]).hypot(route[i][1] - route[i - 1][1]);
            self.route_arc.push(self.route_arc[i - 1] + d);
        }
        let arc = &self.route_arc;
        let interp_z = |s_q: f64| -> f64 {
            if s_q <= arc[0] {
                return route[0][2];
            }
            if s_q >= arc[n - 1] {
                return route[n - 1][2];
            }
            let hi = arc.partition_point(|&a| a < s_q).clamp(1, n - 1);
            let lo = hi - 1;
            let span = (arc[hi] - arc[lo]).max(1e-9);
            let frac = ((s_q - arc[lo]) / span).clamp(0.0, 1.0);
            route[lo][2] + frac * (route[hi][2] - route[lo][2])
        };

        self.route_local_segs.clear();
        let mut any_non_flat = false;
        let mut nf_min_x = f64::INFINITY;
        let mut nf_max_x = f64::NEG_INFINITY;
        let mut nf_min_y = f64::INFINITY;
        let mut nf_max_y = f64::NEG_INFINITY;
        for i in 0..(n - 1) {
            let a = route[i];
            let b = route[i + 1];
            if !(a[0].is_finite()
                && a[1].is_finite()
                && a[2].is_finite()
                && b[0].is_finite()
                && b[1].is_finite()
                && b[2].is_finite())
            {
                continue;
            }
            let seg_min_x = a[0].min(b[0]) - corridor_hw;
            let seg_max_x = a[0].max(b[0]) + corridor_hw;
            let seg_min_y = a[1].min(b[1]) - corridor_hw;
            let seg_max_y = a[1].max(b[1]) + corridor_hw;
            if seg_max_x < aabb_min[0]
                || seg_min_x > max_x
                || seg_max_y < aabb_min[1]
                || seg_min_y > max_y
            {
                continue;
            }
            let za = a[2] - cfg.support_height_m;
            let zb = b[2] - cfg.support_height_m;
            if za.max(zb) < aabb_min[2] - tau_obs - z_pad
                || za.min(zb) > max_z + below_band + z_pad
            {
                continue;
            }
            let s_mid = 0.5 * (arc[i] + arc[i + 1]);
            let z_lo = interp_z(s_mid - 0.70);
            let z_mid = 0.5 * (a[2] + b[2]);
            let z_hi = interp_z(s_mid + 0.70);
            let is_non_flat = z_lo.max(z_mid).max(z_hi) - z_lo.min(z_mid).min(z_hi) >= 0.07;
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let l2 = dx * dx + dy * dy;
            self.route_local_segs.push(LocalRouteSeg {
                ax: a[0],
                ay: a[1],
                az_floor: za,
                dx,
                dy,
                dz: b[2] - a[2],
                inv_l2: if l2 > 1e-9 { 1.0 / l2 } else { 0.0 },
                min_x: seg_min_x,
                max_x: seg_max_x,
                min_y: seg_min_y,
                max_y: seg_max_y,
                is_non_flat,
            });
            if is_non_flat {
                any_non_flat = true;
                nf_min_x = nf_min_x.min(seg_min_x);
                nf_max_x = nf_max_x.max(seg_max_x);
                nf_min_y = nf_min_y.min(seg_min_y);
                nf_max_y = nf_max_y.max(seg_max_y);
            }
        }
        if !any_non_flat {
            return 0;
        }

        // 2. 1-DoF vertical drift alignment b_z against nearby BFS support near the robot.
        self.route_residuals.clear();
        let r_align = 1.80_f64;
        let ix0_a = (((robot_pos[0] - r_align) - aabb_min[0]) / res).floor().max(0.0) as usize;
        let ix1_a = (((robot_pos[0] + r_align) - aabb_min[0]) / res)
            .ceil()
            .min((sx - 1) as f64) as usize;
        let iy0_a = (((robot_pos[1] - r_align) - aabb_min[1]) / res).floor().max(0.0) as usize;
        let iy1_a = (((robot_pos[1] + r_align) - aabb_min[1]) / res)
            .ceil()
            .min((sy - 1) as f64) as usize;
        let stride = if res < 0.06 { 2 } else { 1 };
        let mut iy = iy0_a;
        while iy <= iy1_a {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let row_off = iy * sx;
            let mut ix = ix0_a;
            while ix <= ix1_a {
                let mut s_cur = self.col_sup_head[row_off + ix];
                if s_cur >= 0 {
                    let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
                    while s_cur >= 0 {
                        let si = s_cur as usize;
                        let z_sup = aabb_min[2] + (self.sup_z[si] as f64 + 0.5) * res;
                        let mut best_d2 = corridor_hw * corridor_hw;
                        let mut best_z = f64::NAN;
                        for seg in &self.route_local_segs {
                            if wx < seg.min_x
                                || wx > seg.max_x
                                || wy < seg.min_y
                                || wy > seg.max_y
                            {
                                continue;
                            }
                            let (t, d2) = project_local_seg_2d(wx, wy, seg);
                            let qz = seg.az_floor + t * seg.dz;
                            if d2 < best_d2 && (z_sup - qz).abs() <= 0.22 {
                                best_d2 = d2;
                                best_z = qz;
                            }
                        }
                        if best_z.is_finite() {
                            self.route_residuals.push(z_sup - best_z);
                        }
                        s_cur = self.sup_next[si];
                    }
                }
                ix += stride;
            }
            iy += stride;
        }
        let bz = if self.route_residuals.len() >= 6 {
            let mid = self.route_residuals.len() / 2;
            self.route_residuals.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            self.route_residuals[mid].clamp(-0.18, 0.18)
        } else {
            0.0
        };

        // 3. Protect clean measured stair tread/riser voxels inside the non-flat route corridor.
        // Restrict each column to the vertical band nearest the robot's current elevation so
        // upper-floor walkways or overlapping scissor flights never shadow the active flight,
        // then pick the closest XY segment within that band so adjacent steps do not mask boxes.
        let hw2 = corridor_hw * corridor_hw;
        let robot_floor_z = robot_pos[2] - cfg.support_height_m;
        let z_band = 0.90_f64;
        let ix0 = ((nf_min_x - aabb_min[0]) / res).floor().clamp(0.0, (sx - 1) as f64) as usize;
        let ix1 = ((nf_max_x - aabb_min[0]) / res).ceil().clamp(0.0, (sx - 1) as f64) as usize;
        let iy0 = ((nf_min_y - aabb_min[1]) / res).floor().clamp(0.0, (sy - 1) as f64) as usize;
        let iy1 = ((nf_max_y - aabb_min[1]) / res).ceil().clamp(0.0, (sy - 1) as f64) as usize;
        let mut promoted = 0usize;

        for iy in iy0..=iy1 {
            let wy = aabb_min[1] + (iy as f64 + 0.5) * res;
            let row_off = iy * sx;
            for ix in ix0..=ix1 {
                let col = row_off + ix;
                let m_col = self.meas_cols[col] & all_z_mask;
                if m_col == 0 {
                    continue;
                }
                let wx = aabb_min[0] + (ix as f64 + 0.5) * res;
                self.route_col_cands.clear();
                let mut min_dz_r = f64::INFINITY;
                for seg in &self.route_local_segs {
                    if wx < seg.min_x || wx > seg.max_x || wy < seg.min_y || wy > seg.max_y {
                        continue;
                    }
                    let (t, d2) = project_local_seg_2d(wx, wy, seg);
                    if d2 > hw2 {
                        continue;
                    }
                    let h_prior = seg.az_floor + t * seg.dz + bz;
                    if h_prior < aabb_min[2] - tau_obs || h_prior > max_z + below_band {
                        continue;
                    }
                    let dz_r = (h_prior - robot_floor_z).abs();
                    min_dz_r = min_dz_r.min(dz_r);
                    self.route_col_cands.push((seg.is_non_flat, h_prior, d2, dz_r));
                }
                let max_dz_r = min_dz_r + z_band;
                let mut best_d2 = f64::INFINITY;
                let mut best_dz = f64::INFINITY;
                let mut best_hit: Option<(bool, f64)> = None;
                for &(is_nf, h_prior, d2, dz_r) in &self.route_col_cands {
                    if dz_r <= max_dz_r
                        && (d2 < best_d2 - 1e-9 || ((d2 - best_d2).abs() <= 1e-9 && dz_r < best_dz))
                    {
                        best_d2 = d2;
                        best_dz = dz_r;
                        best_hit = Some((is_nf, h_prior));
                    }
                }
                let Some((true, h_prior)) = best_hit else {
                    continue;
                };
                let lo_raw = ((h_prior - below_band - aabb_min[2]) / res - 0.5).floor() as isize;
                let hi_raw = ((h_prior + tau_obs - aabb_min[2]) / res - 0.5).ceil() as isize;
                if hi_raw < 0 || lo_raw >= sz as isize || lo_raw > hi_raw {
                    continue;
                }
                let iz_lo = lo_raw.clamp(0, (sz - 1) as isize) as usize;
                let iz_hi = hi_raw.clamp(0, (sz - 1) as isize) as usize;
                let band_hits = m_col & z_mask(iz_lo, iz_hi, sz);
                if band_hits == 0 {
                    continue;
                }
                let top_iz = 127 - band_hits.leading_zeros() as usize;
                let bot_iz = band_hits.trailing_zeros() as usize;
                let veto_hi = top_iz + veto_cells;
                if iz_hi < veto_hi && (m_col & z_mask(iz_hi + 1, veto_hi, sz)) != 0 {
                    continue;
                }
                if (self.kf_cols[col] & (1u128 << top_iz)) != 0 {
                    continue;
                }
                self.record_support(col, top_iz, top_iz as u16, bot_iz as u16);
                promoted += 1;
            }
        }
        promoted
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
            for iz in 0..sz {
                assert!(
                    !has_voxel(&obs, sx, sy, ix, flank_iy, iz),
                    "flanking noisy 24x28 stair must produce zero obstacle voxels (hit ix={ix} iz={iz})"
                );
            }
        }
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

        // Plane-piercing stairwell opening at ix=37 (rays pierce Step 5's plane s5_iz) must block!
        for iy in 8..32 {
            mark_voxel(&mut kf, sx, sy, 37, iy, s5_iz);
        }
        assert!(clf.classify(
            sx, sy, sz, res, aabb_min, &meas, &kf, robot_pos, cfg, &mut sup, &mut obs,
        ));
        assert!(
            !has_voxel(&sup, sx, sy, 42, cy, s5_iz),
            "plane-piercing opening between elevated slabs must stay blocked"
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
        assert!(clf.classify_with_prior(
            sx,
            sy,
            sz,
            res,
            aabb_min,
            &meas,
            &kf,
            [0.0, 0.0, cfg.support_height_m],
            cfg,
            None,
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

        // Simulate +0.08 m vertical drift between route prior and live returns, plus a 0.64 m
        // occluded gap before Step 4 that breaks pure local BFS.
        let z_drift = 0.08_f64;
        for ix in 4..68 {
            let x = aabb_min[0] + (ix as f64 + 0.5) * res;
            if (1.36..2.00).contains(&x) {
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
        // 24 cm obstacle box sitting on Step 5 (x=2.36..2.60, y=-0.16..0.16).
        let bx0 = ((2.36 - aabb_min[0]) / res) as usize;
        let bx1 = ((2.60 - aabb_min[0]) / res) as usize;
        let s5_z = 6.0 * 0.16 + z_drift;
        let box_iz0 = ((s5_z - aabb_min[2]) / res).floor() as usize;
        let box_iz1 = ((s5_z + 0.24 - aabb_min[2]) / res).floor() as usize;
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
        assert!(clf.classify_with_prior(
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
            // Occluded gap breaking pure BFS before Step 4.
            if !(1.36..2.00).contains(&x) {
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
        // Obstacle box sitting on Step 5 centerline.
        let bx0 = ((2.36 - aabb_min[0]) / res) as usize;
        let bx1 = ((2.60 - aabb_min[0]) / res) as usize;
        let s5_z = 6.0 * 0.16 + z_drift;
        let box_iz0 = ((s5_z - aabb_min[2]) / res).floor() as usize;
        let box_iz1 = ((s5_z + 0.24 - aabb_min[2]) / res).floor() as usize;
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
        assert!(clf.classify_with_prior(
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
        assert!(clf.classify_with_prior(
            sx, sy, sz, res, aabb_min, &meas, &kf, [0.0, 0.0, cfg.support_height_m], cfg,
            Some(&route), &mut sup, &mut obs,
        ));
        assert!(clf.route_arc.is_empty(), "flat route must fast-return before building route_arc");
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

        // Verify classify_with_prior_cols produces bit-exact identical sup_cols/obs_cols/bitmaps.
        let mut meas_cols = Vec::new();
        let mut kf_cols = Vec::new();
        build_z_cols_u128(&meas, sx, sy, sz, &mut meas_cols);
        build_z_cols_u128(&kf, sx, sy, sz, &mut kf_cols);
        let ref_sup_cols = clf.sup_cols().to_vec();
        let ref_obs_cols = clf.obs_cols().to_vec();
        let mut sup2 = vec![0u8; bytes];
        let mut obs2 = vec![0u8; bytes];
        assert!(clf.classify_with_prior_cols(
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
        // Carve a 0.64 m occluded gap before test_ix so pure BFS cannot reach test_ix,
        // and place an overhead soffit at test_iz + 7 (+0.56 m) above the tread centerline.
        let gap_lo = test_ix.saturating_sub(9);
        for ix in gap_lo..test_ix {
            for iy in 11..22 {
                for iz in 0..sz {
                    let lin = (iz * sy + iy) * sx + ix;
                    meas[lin >> 3] &= !(1u8 << (lin & 7));
                }
            }
        }
        mark_voxel(&mut meas, sx, sy, test_ix, 16, test_iz + 7);
        assert!(clf.classify_with_prior(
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
            &mut sup,
            &mut obs,
        ));
        assert!(
            has_voxel(&sup, sx, sy, test_ix, 16, test_iz)
                && !has_voxel(&obs, sx, sy, test_ix, 16, test_iz),
            "Pass 3b must protect stair tread under >0.30 m overhead soffit"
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
}
