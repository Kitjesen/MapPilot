//! Robot-centered 3D body-swept Euclidean Signed Distance Field (`LocalEsdf3d`).
//!
//! Computes exact horizontal Euclidean distance to the nearest 3D obstacle surface
//! overlapping each elevation slice's vertical body band
//! `[z - clearance_below, z + clearance_above]`, using the O(N) Felzenszwalb-
//! Huttenlocher separable squared distance transform.
//!
//! Key 3D invariants:
//! - Ground below `z - clearance_below` never reduces clearance at robot height.
//! - Overhangs inside `[z - clearance_below, z + clearance_above]` block and
//!   produce smooth outward gradients, while higher ceilings remain clear.
//! - Multi-level decks at the same `(x, y)` retain distinct obstacle geometry
//!   across Z slices.
//! - Zero heap allocations after construction; pure safe Rust (`std`-only).

use lingtu_nav_geom::scan_grid::ScanGridView;

const INF_SQ_U16: u16 = u16::MAX;
const REBUILD_SHIFT_XY_M: f64 = 0.30;
const REBUILD_SHIFT_Z_M: f64 = 0.15;

#[derive(Clone, Copy, Debug)]
pub struct EsdfZSlice {
    pub z0_base: usize,
    pub z1_base: usize,
    pub tz: f32,
    pub out_of_band: bool,
}

/// Zero-branch single-plane 2D bilinear ESDF view for flat-floor rollouts (when adjacent Z layers
/// are identical or `tz == 0`), pre-offset relative to `start_pos` for direct `f32` lookups.
#[derive(Clone, Copy)]
pub struct EsdfFlatPlane<'a> {
    plane: &'a [f32],
    nx: usize,
    max_x_f32: f32,
    max_y_f32: f32,
    max_x_idx: usize,
    max_y_idx: usize,
    orig_x: f32,
    orig_y: f32,
    inv_res: f32,
    max_dist_m: f32,
}

#[inline(always)]
fn bilinear_plane(plane: &[f32], nx: usize, x0: usize, y0: usize, tx: f32, ty: f32) -> f32 {
    let r00 = y0 * nx + x0;
    let s = &plane[r00..r00 + nx + 2];
    let a0 = s[0] + tx * (s[1] - s[0]);
    let a1 = s[nx] + tx * (s[nx + 1] - s[nx]);
    a0 + ty * (a1 - a0)
}

impl<'a> EsdfFlatPlane<'a> {
    #[inline(always)]
    pub fn distance_local(&self, rx: f32, ry: f32) -> f32 {
        let fx = self.orig_x + rx * self.inv_res;
        let fy = self.orig_y + ry * self.inv_res;
        if fx < -1.0 || fy < -1.0 || fx > self.max_x_f32 + 1.0 || fy > self.max_y_f32 + 1.0 {
            return self.max_dist_m;
        }
        let (cx, cy) = (fx.clamp(0.0, self.max_x_f32), fy.clamp(0.0, self.max_y_f32));
        let x0 = (cx as usize).min(self.max_x_idx);
        let y0 = (cy as usize).min(self.max_y_idx);
        bilinear_plane(self.plane, self.nx, x0, y0, cx - x0 as f32, cy - y0 as f32).max(0.0)
    }

    #[inline(always)]
    pub fn twin_cylinder_local(&self, rx: f32, ry: f32, ox: f32, oy: f32) -> f32 {
        self.distance_local(rx + ox, ry + oy)
            .min(self.distance_local(rx - ox, ry - oy))
    }

    /// 4-point batch bilinear ESDF lookup for flat-floor rollout guards.
    #[inline(always)]
    pub fn distance_local_4(&self, rx: [f32; 4], ry: [f32; 4]) -> [f32; 4] {
        std::array::from_fn(|i| self.distance_local(rx[i], ry[i]))
    }
}

#[allow(clippy::too_many_arguments)]
fn build_axis_spans(
    out: &mut Vec<[u16; 2]>,
    g0: usize,
    g1: usize,
    aabb_min: f64,
    win_min: f64,
    scan_res: f64,
    esdf_res: f64,
    n: usize,
) {
    out.clear();
    out.reserve(g1 - g0);
    let inv_esdf = 1.0 / esdf_res;
    let n_i = n as isize;
    let n_f = n as f64;
    // When scan voxels are coarser than ESDF cells, stamp every overlapped ESDF cell
    // so 1-voxel-thick walls never perforate into dashed holes.
    let coarse_scan = scan_res > esdf_res + 1e-9;
    const EDGE_EPS: f64 = 1e-9;
    for g in g0..g1 {
        let span = if coarse_scan {
            let c0 = aabb_min + (g as f64) * scan_res;
            let lo = (((c0 - win_min) * inv_esdf + EDGE_EPS).floor() as isize).clamp(0, n_i);
            let hi =
                (((c0 + scan_res - win_min) * inv_esdf - EDGE_EPS).ceil() as isize).clamp(0, n_i);
            if lo < hi { [lo as u16, hi as u16] } else { [0, 0] }
        } else {
            let d = (aabb_min + (g as f64 + 0.5) * scan_res - win_min) * inv_esdf;
            if d >= 0.0 && d < n_f {
                let i = d as u16;
                [i, i + 1]
            } else {
                [0, 0]
            }
        };
        out.push(span);
    }
}

#[inline(always)]
fn z_range_mask(lo: usize, hi: usize) -> u64 {
    let count = hi - lo + 1;
    if count >= 64 {
        u64::MAX
    } else {
        ((1u64 << count) - 1) << lo
    }
}

#[inline(always)]
fn load_unaligned_u64_bits(bits: &[u8], bit_pos: usize) -> u64 {
    let bp = bit_pos >> 3;
    let sh = (bit_pos & 7) as u32;
    let rem = bits.len().saturating_sub(bp);
    if rem >= 8 {
        let mut bytes = [0u8; 8];
        bytes.copy_from_slice(&bits[bp..bp + 8]);
        let lo = u64::from_le_bytes(bytes);
        if sh == 0 {
            lo
        } else {
            let hi = if rem > 8 { bits[bp + 8] as u64 } else { 0 };
            (lo >> sh) | (hi << (64 - sh))
        }
    } else {
        let mut raw = 0u64;
        for i in 0..rem {
            raw |= (bits[bp + i] as u64) << (i * 8);
        }
        raw >> sh
    }
}

#[inline(always)]
fn build_inv_2d() -> [f32; 129] {
    let mut lut = [0.0_f32; 129];
    let mut d = 1usize;
    while d <= 128 {
        lut[d] = 0.5 / (d as f32);
        d += 1;
    }
    lut
}

#[derive(Clone, Copy, Debug)]
pub struct LocalEsdf3dConfig {
    pub resolution_m: f32,
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    /// Offset of the lowest Z slice relative to the robot center Z (negative = below).
    pub z_min_offset_m: f32,
}

impl Default for LocalEsdf3dConfig {
    fn default() -> Self {
        Self {
            resolution_m: 0.10,
            size_x: 56,
            size_y: 56,
            size_z: 32,
            z_min_offset_m: -1.60,
        }
    }
}

/// Robot-centered 3D layered ESDF with pre-allocated Felzenszwalb-Huttenlocher scratch.
pub struct LocalEsdf3d {
    res: f32,
    inv_res: f32,
    z_res: f32,
    inv_z_res: f32,
    nx: usize,
    ny: usize,
    nz: usize,
    max_x_f32: f32,
    max_y_f32: f32,
    z_min_offset_m: f32,
    max_dist_m: f32,
    /// Neutral distance returned outside the solved Z band (strictly between
    /// MPPI hard-reject and safe-shell thresholds so exact 3D checks always run).
    out_of_band_dist_m: f32,
    /// Minimum corner of the ESDF window in `ScanGrid` coordinates.
    origin_grid: [f64; 3],
    /// First cell center `origin_grid + 0.5 * res` for branch-minimal trilinear lookups.
    origin_center: [f64; 3],
    /// Robot center (planning frame) at which the window was built.
    window_center: [f64; 3],
    /// Cached distance field `[iz * ny * nx + iy * nx + ix]` in meters (center to obstacle surface).
    dist: Vec<f32>,
    /// Per-column Z-layer occupancy mask (`bit iz` set iff layer `iz` is occupied).
    col_occ: Vec<u64>,
    /// Pre-allocated scratch for integer-squared 1D EDT passes (zero per-update heap allocation).
    plane_sq: Vec<u16>,
    edt_v: Vec<u16>,
    edt_v_num: Vec<i32>,
    edt_z: Vec<f32>,
    inv_2d: [f32; 129],
    /// Precomputed `((sq as f32).sqrt() * res - surface_offset).clamp(0.0, max_d)` table.
    sqrt_lut: Vec<f32>,
    sqrt_lut_offset: f32,
    z_impact_masks: Vec<u64>,
    z_refine_masks: Vec<u64>,
    gx_to_ix: Vec<[u16; 2]>,
    gy_to_iy: Vec<[u16; 2]>,
    solved_mask: u64,
    solved_z_lo: usize,
    solved_z_hi: usize,
    same_as_next_z_mask: u64,
    valid: bool,
    last_check_obstacle: bool,
    last_collision_valid: bool,
    last_has_hit_bounds: bool,
    last_generation: u64,
    last_geofence_rev: u64,
    revision: u64,
}

impl Default for LocalEsdf3d {
    fn default() -> Self {
        Self::new(LocalEsdf3dConfig::default())
    }
}

impl LocalEsdf3d {
    pub fn new(cfg: LocalEsdf3dConfig) -> Self {
        let res = if cfg.resolution_m.is_finite() && cfg.resolution_m >= 0.04 {
            cfg.resolution_m
        } else {
            0.10
        };
        let nx = cfg.size_x.clamp(8, 128);
        let ny = cfg.size_y.clamp(8, 128);
        // Subdivide coarse >= 8 cm vertical slices to 5 cm (`u64` supports up to 64 layers,
        // preserving exact vertical span while halving overhang/ceiling quantization error).
        let (z_res, nz) = if res >= 0.08 && cfg.size_z <= 32 {
            (0.5 * res, (cfg.size_z * 2).clamp(2, 64))
        } else {
            (res, cfg.size_z.clamp(2, 64))
        };
        let max_axis = nx.max(ny);
        let max_sq = nx * nx + ny * ny;
        let max_dist_m = (max_sq as f32).sqrt() * res;
        let total = nx * ny * nz;
        let plane = nx * ny;
        let sqrt_lut: Vec<f32> = (0..=max_sq)
            .map(|sq| ((sq as f32).sqrt() * res).min(max_dist_m))
            .collect();
        Self {
            res,
            inv_res: 1.0 / res,
            z_res,
            inv_z_res: 1.0 / z_res,
            nx,
            ny,
            nz,
            max_x_f32: (nx - 1) as f32,
            max_y_f32: (ny - 1) as f32,
            z_min_offset_m: cfg.z_min_offset_m,
            max_dist_m,
            out_of_band_dist_m: (0.31 + 0.5 * res).min(max_dist_m),
            origin_grid: [0.0; 3],
            origin_center: [0.0; 3],
            window_center: [0.0; 3],
            dist: vec![max_dist_m; total],
            col_occ: vec![0u64; plane],
            plane_sq: vec![INF_SQ_U16; plane],
            edt_v: vec![0u16; max_axis],
            edt_v_num: vec![0i32; max_axis],
            edt_z: vec![0.0_f32; max_axis + 1],
            inv_2d: build_inv_2d(),
            sqrt_lut,
            sqrt_lut_offset: 0.0,
            z_impact_masks: Vec::with_capacity(128),
            z_refine_masks: Vec::with_capacity(128),
            gx_to_ix: Vec::with_capacity(256),
            gy_to_iy: Vec::with_capacity(256),
            solved_mask: 0,
            solved_z_lo: 0,
            solved_z_hi: nz - 1,
            same_as_next_z_mask: 0,
            valid: false,
            last_check_obstacle: true,
            last_collision_valid: false,
            last_has_hit_bounds: false,
            last_generation: u64::MAX,
            last_geofence_rev: u64::MAX,
            revision: 0,
        }
    }

    pub fn invalidate(&mut self) {
        self.valid = false;
        self.last_collision_valid = false;
        self.last_has_hit_bounds = false;
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;
        self.last_generation = u64::MAX;
        self.last_geofence_rev = u64::MAX;
    }

    #[inline(always)]
    fn snap_origin_z(&self, z0: f64) -> f64 {
        let z_res_f64 = self.z_res as f64;
        let z_shift = if self.z_res < self.res { 0.5 * z_res_f64 } else { 0.0 };
        (z0 / z_res_f64).floor() * z_res_f64 - z_shift
    }

    #[inline(always)]
    fn stamp_col_occ_rect(&mut self, ix0: usize, ix1: usize, iy0: usize, iy1: usize, mask: u64) {
        let nx = self.nx;
        for iy in iy0..iy1 {
            let row = iy * nx;
            for ix in ix0..ix1 {
                self.col_occ[row + ix] |= mask;
            }
        }
    }

    #[inline(always)]
    fn gz_in_solved_band(&self, gz: f64) -> bool {
        let fz = ((gz - self.origin_center[2]) as f32) * self.inv_z_res;
        fz >= self.solved_z_lo as f32 - 0.5 && fz <= self.solved_z_hi as f32 + 0.5
    }

    #[inline]
    pub fn valid(&self) -> bool {
        self.valid
    }

    #[inline]
    pub fn resolution_m(&self) -> f32 {
        self.res
    }

    #[inline]
    pub fn max_dist_m(&self) -> f32 {
        self.max_dist_m
    }

    /// Identifies the actual solution, including when switching between two
    /// prebuilt maps with the same generation or expanding the solved Z band.
    #[inline]
    pub fn revision(&self) -> u64 {
        self.revision
    }

    #[inline]
    pub fn update_if_needed(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        self.update_if_needed_for_z_range(
            view, center_planning, f64::NEG_INFINITY, f64::INFINITY, map_generation, geofence_rev,
        )
    }

    /// Lazy Z-band 3D ESDF update: stamps and solves only the vertical slice band required by
    /// `[z_min_planning, z_max_planning]`. On flat floors this solves only 2 layers instead of 20
    /// (skipping floor voxels and inactive elevations), and incrementally expands on demand if a
    /// subsequent path climbs/descends stairs on the same map generation.
    pub fn update_if_needed_for_z_range(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        z_min_planning: f64,
        z_max_planning: f64,
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        let dx = center_planning[0] - self.window_center[0];
        let dy = center_planning[1] - self.window_center[1];
        let z_res_f64 = self.z_res as f64;
        let span_z = (self.nz as f64) * z_res_f64;
        let z_in_window = if !self.valid {
            false
        } else if !z_min_planning.is_finite() || !z_max_planning.is_finite() {
            center_planning[2].is_finite() && self.gz_in_solved_band(center_planning[2])
        } else {
            let z_lo_g = z_min_planning.min(z_max_planning);
            let z_hi_g = z_min_planning.max(z_max_planning);
            let (min_origin_z, max_origin_z) = Self::z_origin_bounds(center_planning[2], span_z);
            if z_hi_g - z_lo_g > span_z - 0.10 {
                // Path Z span exceeds window height (multi-meter stairs): match `rebuild_z_band`
                // centering so stationary ticks keep cache hits instead of thrashing every tick.
                let desired = (0.5 * (z_lo_g + z_hi_g) - 0.5 * span_z).clamp(min_origin_z, max_origin_z);
                (self.snap_origin_z(desired) - self.origin_grid[2]).abs() < 1.5 * z_res_f64
            } else {
                let out_lo = z_lo_g < self.origin_grid[2] + 0.05
                    && self.origin_grid[2] > min_origin_z + z_res_f64;
                let out_hi = z_hi_g > self.origin_grid[2] + span_z - 0.05
                    && self.origin_grid[2] < max_origin_z - z_res_f64;
                !(out_lo || out_hi)
            }
        };
        let cache_valid = self.valid
            && z_in_window
            && self.last_generation == map_generation
            && self.last_geofence_rev == geofence_rev
            && self.last_check_obstacle == view.grid.check_obstacle()
            && self.last_collision_valid == view.grid.collision_valid()
            && self.last_has_hit_bounds == view.hit_bounds().is_some()
            && dx * dx + dy * dy < REBUILD_SHIFT_XY_M * REBUILD_SHIFT_XY_M
            && (center_planning[2] - self.window_center[2]).abs() < REBUILD_SHIFT_Z_M;

        if cache_valid {
            let (req_lo, req_hi) = self.z_band_for_planning_range(z_min_planning, z_max_planning);
            let new_lo = self.solved_z_lo.min(req_lo);
            let new_hi = self.solved_z_hi.max(req_hi);
            let union_mask = z_range_mask(new_lo, new_hi);
            let missing_mask = union_mask & !self.solved_mask;
            if missing_mask == 0 {
                return false;
            }
            self.stamp_and_solve_band(view, missing_mask, new_lo, new_hi, false);
            return true;
        }
        self.rebuild_z_band(
            view,
            center_planning,
            z_min_planning,
            z_max_planning,
            map_generation,
            geofence_rev,
        );
        true
    }

    #[inline]
    pub fn rebuild(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) {
        self.rebuild_z_band(
            view, center_planning, f64::NEG_INFINITY, f64::INFINITY, map_generation, geofence_rev,
        );
    }

    /// Unconditionally rebuild only the vertical Z-band covering `[z_min_planning, z_max_planning]`.
    fn rebuild_z_band(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        z_min_planning: f64,
        z_max_planning: f64,
        map_generation: u64,
        geofence_rev: u64,
    ) {
        let grid = view.grid;
        self.last_generation = map_generation;
        self.last_geofence_rev = geofence_rev;
        self.last_check_obstacle = grid.check_obstacle();
        self.last_collision_valid = grid.collision_valid();
        self.last_has_hit_bounds = view.hit_bounds().is_some();
        self.window_center = center_planning;
        let cyl_r = grid.cylinder_radius().max(0.10) as f32;
        self.out_of_band_dist_m = (cyl_r + 0.5 * self.res).min(self.max_dist_m);

        let res_f64 = self.res as f64;
        let z_res_f64 = self.z_res as f64;
        let span_z = (self.nz as f64) * z_res_f64;
        let mut z0 = center_planning[2] + self.z_min_offset_m as f64;
        let (gz_lo, gz_hi) = if z_min_planning.is_finite() && z_max_planning.is_finite() {
            (z_min_planning.min(z_max_planning), z_min_planning.max(z_max_planning))
        } else {
            // Full-window callers still need the robot height inside the solved band.
            (center_planning[2], center_planning[2])
        };
        if gz_lo < z0 + 0.10 || gz_hi > z0 + span_z - 0.10 {
            let desired_z0 = 0.5 * (gz_lo + gz_hi) - 0.5 * span_z;
            let (lo_bound, hi_bound) = Self::z_origin_bounds(center_planning[2], span_z);
            z0 = desired_z0.clamp(lo_bound, hi_bound);
        }
        // Snap window origin onto multiples of `res`/`z_res` so stationary walls do not shimmer.
        self.origin_grid = [
            ((center_planning[0] - 0.5 * (self.nx as f64) * res_f64) / res_f64).floor() * res_f64,
            ((center_planning[1] - 0.5 * (self.ny as f64) * res_f64) / res_f64).floor() * res_f64,
            self.snap_origin_z(z0),
        ];
        let half_res = 0.5 * res_f64;
        self.origin_center = [
            self.origin_grid[0] + half_res,
            self.origin_grid[1] + half_res,
            self.origin_grid[2] + 0.5 * z_res_f64,
        ];

        self.col_occ.fill(0);
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;

        let (req_lo, req_hi) = self.z_band_for_planning_range(z_min_planning, z_max_planning);
        let active_mask = z_range_mask(req_lo, req_hi);
        self.stamp_and_solve_band(view, active_mask, req_lo, req_hi, true);
        self.valid = true;
    }

    // Keep equal room on each side of the body when the entire window is shorter than 60 cm.
    fn z_origin_bounds(center: f64, span: f64) -> (f64, f64) {
        let pad = 0.30_f64.min(0.5 * span);
        (center - (span - pad), center - pad)
    }

    #[inline]
    fn z_band_for_planning_range(
        &self,
        z_min_planning: f64,
        z_max_planning: f64,
    ) -> (usize, usize) {
        if !z_min_planning.is_finite() || !z_max_planning.is_finite() {
            return (0, self.nz - 1);
        }
        let gz_lo = z_min_planning.min(z_max_planning);
        let gz_hi = z_min_planning.max(z_max_planning);
        let fz_lo = ((gz_lo - self.origin_center[2]) as f32) * self.inv_z_res;
        let fz_hi = ((gz_hi - self.origin_center[2]) as f32) * self.inv_z_res;
        let lo = (fz_lo.floor() as isize).clamp(0, (self.nz - 1) as isize) as usize;
        let hi = ((fz_hi.floor() as isize) + 1).clamp(lo as isize, (self.nz - 1) as isize) as usize;
        (lo, hi)
    }

    fn stamp_and_solve_band(
        &mut self,
        view: &ScanGridView<'_>,
        active_mask: u64,
        new_lo: usize,
        new_hi: usize,
        fresh_window: bool,
    ) {
        use std::sync::atomic::{AtomicU64, Ordering};
        static NEXT_REVISION: AtomicU64 = AtomicU64::new(1);
        self.revision = NEXT_REVISION.fetch_add(1, Ordering::Relaxed);

        let grid = view.grid;
        let no_go = grid.no_go_boxes();
        let check_obs = grid.valid() && grid.check_obstacle() && grid.collision_valid();
        let plane = self.nx * self.ny;
        let scan_res = grid.resolution();
        let mut any_band_occupied = false;

        if check_obs || !no_go.is_empty() {
            let (clearance_below, clearance_above) = Self::layer_clearances(view);
            let (sx_i, sy_i, sz_i) = grid.dimensions();
            if check_obs
                && sx_i > 0
                && sy_i > 0
                && sz_i > 0
                && scan_res.is_finite()
                && scan_res > 0.0
            {
                let sx = sx_i as usize;
                let sy = sy_i as usize;
                let sz = sz_i as usize;
                let aabb_min = grid.aabb_min();
                let half_scan = 0.5 * scan_res;
                let cell_count = grid.cell_count();
                let has_layers = view.has_surface_layers();
                let source_bits = if has_layers {
                    view.obstacle_bits
                } else {
                    view.bits.measured
                };
                let has_source = !source_bits.is_empty() && source_bits.len() * 8 >= cell_count;
                let source_z_cols =
                    if has_layers && sz <= 128 && view.obstacle_z_cols.len() >= sx * sy {
                        Some(view.obstacle_z_cols)
                    } else {
                        None
                    };

                if (has_source || source_z_cols.is_some())
                    && self.stamp_measured_voxels(
                        source_bits,
                        source_z_cols,
                        view.hit_bounds(),
                        sx,
                        sy,
                        sz,
                        aabb_min,
                        scan_res,
                        if has_layers { 0.0 } else { half_scan },
                        half_scan,
                        clearance_below,
                        clearance_above,
                        active_mask,
                    ) > 0
                {
                    any_band_occupied = true;
                }
            }

            if !no_go.is_empty()
                && self.stamp_no_go_boxes(no_go, clearance_below, clearance_above, active_mask)
            {
                any_band_occupied = true;
            }
        }

        if !any_band_occupied {
            for iz in new_lo..=new_hi {
                if (active_mask & (1u64 << iz)) != 0 {
                    let base = iz * plane;
                    self.dist[base..base + plane].fill(self.max_dist_m);
                }
            }
            let changed_adj = if fresh_window {
                0
            } else {
                self.col_occ.iter().fold(0u64, |m, &c| m | (c ^ (c >> 1)))
            };
            self.finish_solved_band(active_mask, new_lo, new_hi, changed_adj);
            return;
        }

        let surface_offset_m = (0.5 * scan_res.clamp(0.0, self.res as f64)) as f32;
        self.solve_layers(active_mask, new_lo, new_hi, surface_offset_m);
    }

    #[inline(always)]
    fn finish_solved_band(&mut self, active_mask: u64, new_lo: usize, new_hi: usize, changed_adj: u64) {
        self.solved_mask |= active_mask;
        self.solved_z_lo = new_lo;
        self.solved_z_hi = new_hi;
        self.same_as_next_z_mask = (self.solved_mask & (self.solved_mask >> 1)) & !changed_adj;
    }

    fn layer_clearances(view: &ScanGridView<'_>) -> (f64, f64) {
        let grid = view.grid;
        if view.has_surface_layers() {
            let p = grid.body_profile().unwrap_or_default();
            // Match `full_body_occupancy_3d` physical wheel-ground clearance without inflating
            // to 10 cm on 8 cm grids so low curbs/rail bars stay stamped in ESDF too.
            let ankle = p.wheel_ground_margin_m.max(0.02);
            let body_below = (p.support_height_m - ankle).max(0.08);
            let below = if grid.body_profile().is_some() {
                body_below
            } else {
                body_below.max(grid.clearance_below())
            };
            (
                below.max(0.0),
                p.upper_clearance_above_m
                    .max(grid.clearance_above())
                    .max(0.0),
            )
        } else {
            (
                grid.clearance_below().max(0.0),
                grid.clearance_above().max(0.0),
            )
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn refine_voxel_z_mask(
        hb: &lingtu_nav_geom::body::NavTerrain,
        gx: usize, gy: usize, gz: usize,
        aabb_min: [f64; 3], scan_res: f64, origin_z: f64, esdf_z_res: f64,
        clearance_below: f64, clearance_above: f64, coarse_mask: u64,
    ) -> u64 {
        use lingtu_nav_geom::body::{LtNavAabb, LtNavVec3};
        let half = 0.5 * scan_res;
        let cell = LtNavAabb {
            center: LtNavVec3 {
                x: aabb_min[0] + (gx as f64 + 0.5) * scan_res,
                y: aabb_min[1] + (gy as f64 + 0.5) * scan_res,
                z: aabb_min[2] + (gz as f64 + 0.5) * scan_res,
            },
            half_size: LtNavVec3 { x: half, y: half, z: half },
        };
        let Some((z_lo, z_hi)) = hb.voxel_hit_z_bounds(&cell) else {
            return coarse_mask;
        };
        let (mut refined, mut m) = (0u64, coarse_mask);
        while m != 0 {
            let iz = m.trailing_zeros() as usize;
            m &= m - 1;
            let z_esdf = origin_z + (iz as f64 + 0.5) * esdf_z_res;
            if z_hi >= z_esdf - clearance_below - 1e-6 && z_lo <= z_esdf + clearance_above + 1e-6 {
                refined |= 1u64 << iz;
            }
        }
        refined
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_measured_voxels(
        &mut self,
        measured: &[u8],
        z_cols: Option<&[u128]>,
        hit_bounds: Option<&lingtu_nav_geom::body::NavTerrain>,
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
        half_scan_below: f64,
        half_scan_above: f64,
        clearance_below: f64,
        clearance_above: f64,
        active_z_mask: u64,
    ) -> usize {
        if active_z_mask == 0 {
            return 0;
        }
        let res_f64 = self.res as f64;
        let win_min_x = self.origin_grid[0];
        let win_min_y = self.origin_grid[1];
        let inv_scan = 1.0 / scan_res;
        let gx0 = (((win_min_x - aabb_min[0]) * inv_scan).floor() as isize)
            .clamp(0, sx as isize) as usize;
        let gx1 = (((win_min_x + (self.nx as f64) * res_f64 - aabb_min[0]) * inv_scan).ceil()
            as isize)
            .clamp(0, sx as isize) as usize;
        let gy0 = (((win_min_y - aabb_min[1]) * inv_scan).floor() as isize)
            .clamp(0, sy as isize) as usize;
        let gy1 = (((win_min_y + (self.ny as f64) * res_f64 - aabb_min[1]) * inv_scan).ceil()
            as isize)
            .clamp(0, sy as isize) as usize;
        if gx0 >= gx1 || gy0 >= gy1 {
            return 0;
        }
        build_axis_spans(
            &mut self.gx_to_ix,
            gx0,
            gx1,
            aabb_min[0],
            win_min_x,
            scan_res,
            res_f64,
            self.nx,
        );
        build_axis_spans(
            &mut self.gy_to_iy,
            gy0,
            gy1,
            aabb_min[1],
            win_min_y,
            scan_res,
            res_f64,
            self.ny,
        );

        // O(1) scan Z-slice bounds for `active_z_mask` (skips floor and inactive elevations).
        let z_res_f64 = self.z_res as f64;
        let iz_min = active_z_mask.trailing_zeros() as usize;
        let iz_max = (63 - active_z_mask.leading_zeros()) as usize;
        let z_band_lo =
            self.origin_grid[2] + (iz_min as f64 + 0.5) * z_res_f64 - clearance_below - half_scan_below;
        let z_band_hi =
            self.origin_grid[2] + (iz_max as f64 + 0.5) * z_res_f64 + clearance_above + half_scan_above;
        let gz_scan_lo = (((z_band_lo - aabb_min[2]) * inv_scan).floor() as isize).clamp(0, sz as isize) as usize;
        let gz_scan_hi = ((((z_band_hi - aabb_min[2]) * inv_scan).ceil() as isize) + 1).clamp(0, sz as isize) as usize;
        if gz_scan_lo >= gz_scan_hi {
            return 0;
        }

        self.z_impact_masks.clear();
        self.z_impact_masks.resize(gz_scan_hi - gz_scan_lo, 0u64);
        self.z_refine_masks.clear();
        self.z_refine_masks.resize(gz_scan_hi - gz_scan_lo, 0u64);
        let mut gz_min = gz_scan_hi;
        let mut gz_max = gz_scan_lo;
        let mut z_band_mask = 0u128;
        let half_scan = 0.5 * scan_res;
        for gz in gz_scan_lo..gz_scan_hi {
            let z_obs = aabb_min[2] + (gz as f64 + 0.5) * scan_res;
            let z_v_lo = z_obs - half_scan;
            let z_v_hi = z_obs + half_scan;
            let mut mask = 0u64;
            let mut refine_mask = 0u64;
            let mut m = active_z_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * z_res_f64;
                let e_lo = z_esdf - clearance_below;
                let e_hi = z_esdf + clearance_above;
                if z_obs + half_scan_below >= e_lo - 1e-6 && z_obs - half_scan_above <= e_hi + 1e-6 {
                    let bit = 1u64 << iz;
                    mask |= bit;
                    // Only voxels straddling an ESDF band edge can be cleared by sub-voxel hit_bounds.
                    if z_v_lo < e_lo - 1e-6 || z_v_hi > e_hi + 1e-6 {
                        refine_mask |= bit;
                    }
                }
            }
            if mask != 0 {
                self.z_impact_masks[gz - gz_scan_lo] = mask;
                self.z_refine_masks[gz - gz_scan_lo] = refine_mask;
                gz_min = gz_min.min(gz);
                gz_max = gz_max.max(gz + 1);
                if gz < 128 {
                    z_band_mask |= 1u128 << gz;
                }
            }
        }
        if gz_min >= gz_max {
            return 0;
        }

        let origin_z = self.origin_grid[2];
        let refine_if_needed = |gx: usize, gy: usize, gz: usize, full_m: u64, ref_m: u64| match hit_bounds {
            Some(hb) if ref_m != 0 => {
                (full_m & !ref_m)
                    | Self::refine_voxel_z_mask(
                        hb, gx, gy, gz, aabb_min, scan_res, origin_z, z_res_f64,
                        clearance_below, clearance_above, ref_m,
                    )
            }
            _ => full_m,
        };
        let mut hits = 0usize;

        // Production fast path: stamp directly from column-indexed `obstacle_z_cols` (`sz <= 128`).
        let nx = self.nx;
        if let Some(cols) = z_cols {
            for gy in gy0..gy1 {
                let [iy0, iy1] = self.gy_to_iy[gy - gy0];
                if iy0 >= iy1 {
                    continue;
                }
                let row_scan = gy * sx;
                let single_y = iy1 == iy0 + 1;
                let y_row_off = (iy0 as usize) * nx;
                for gx in gx0..gx1 {
                    let mut bits = cols[row_scan + gx] & z_band_mask;
                    if bits == 0 {
                        continue;
                    }
                    let [ix0, ix1] = self.gx_to_ix[gx - gx0];
                    if ix0 >= ix1 {
                        continue;
                    }
                    let mut occ = 0u64;
                    while bits != 0 {
                        let gz = bits.trailing_zeros() as usize;
                        bits &= bits - 1;
                        let gzi = gz - gz_scan_lo;
                        occ |= refine_if_needed(gx, gy, gz, self.z_impact_masks[gzi], self.z_refine_masks[gzi]);
                    }
                    if occ != 0 {
                        if single_y && ix1 == ix0 + 1 {
                            self.col_occ[y_row_off + (ix0 as usize)] |= occ;
                        } else {
                            self.stamp_col_occ_rect(ix0 as usize, ix1 as usize, iy0 as usize, iy1 as usize, occ);
                        }
                        hits += 1;
                    }
                }
            }
            return hits;
        }

        // Raw Z-major bitmap fallback: scan 64 contiguous X-bits per `u64` word.
        let plane_scan = sx * sy;
        for gz in gz_min..gz_max {
            let gzi = gz - gz_scan_lo;
            let (z_mask, z_ref) = (self.z_impact_masks[gzi], self.z_refine_masks[gzi]);
            if z_mask == 0 {
                continue;
            }
            let z_base = gz * plane_scan;
            let no_refine = hit_bounds.is_none() || z_ref == 0;
            for gy in gy0..gy1 {
                let [iy0, iy1] = self.gy_to_iy[gy - gy0];
                if iy0 >= iy1 {
                    continue;
                }
                let single_y = iy1 == iy0 + 1;
                let y_row_off = (iy0 as usize) * nx;
                let row_bit_base = z_base + gy * sx;
                let mut gx = gx0;
                while gx < gx1 {
                    let chunk = (gx1 - gx).min(64);
                    let mask = if chunk == 64 { u64::MAX } else { (1u64 << chunk) - 1 };
                    let mut w = load_unaligned_u64_bits(measured, row_bit_base + gx) & mask;
                    while w != 0 {
                        let lx = gx + w.trailing_zeros() as usize;
                        w &= w - 1;
                        let [ix0, ix1] = self.gx_to_ix[lx - gx0];
                        if ix0 < ix1 {
                            let occ = if no_refine {
                                z_mask
                            } else {
                                refine_if_needed(lx, gy, gz, z_mask, z_ref)
                            };
                            if occ != 0 {
                                if single_y && ix1 == ix0 + 1 {
                                    self.col_occ[y_row_off + (ix0 as usize)] |= occ;
                                } else {
                                    self.stamp_col_occ_rect(ix0 as usize, ix1 as usize, iy0 as usize, iy1 as usize, occ);
                                }
                                hits += 1;
                            }
                        }
                    }
                    gx += chunk;
                }
            }
        }
        hits
    }

    fn stamp_no_go_boxes(
        &mut self,
        boxes: &[lingtu_nav_geom::scan_grid::LtScanNoGoBox],
        clearance_below: f64,
        clearance_above: f64,
        active_z_mask: u64,
    ) -> bool {
        let res_f64 = self.res as f64;
        let z_res_f64 = self.z_res as f64;
        let inv = 1.0 / res_f64;
        let mut stamped = false;
        for b in boxes {
            let ix0 = (((b.min[0] - self.origin_grid[0]) * inv).floor() as isize).clamp(0, self.nx as isize);
            let ix1 = (((b.max[0] - self.origin_grid[0]) * inv).ceil() as isize).clamp(0, self.nx as isize);
            let iy0 = (((b.min[1] - self.origin_grid[1]) * inv).floor() as isize).clamp(0, self.ny as isize);
            let iy1 = (((b.max[1] - self.origin_grid[1]) * inv).ceil() as isize).clamp(0, self.ny as isize);
            if ix0 >= ix1 || iy0 >= iy1 {
                continue;
            }
            let (mut z_mask, mut m) = (0u64, active_z_mask);
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * z_res_f64;
                if z_esdf + clearance_above >= b.min[2] && z_esdf - clearance_below <= b.max[2] {
                    z_mask |= 1u64 << iz;
                }
            }
            if z_mask != 0 {
                self.stamp_col_occ_rect(ix0 as usize, ix1 as usize, iy0 as usize, iy1 as usize, z_mask);
                stamped = true;
            }
        }
        stamped
    }

    fn ensure_sqrt_lut(&mut self, surface_offset_m: f32) {
        if (self.sqrt_lut_offset - surface_offset_m).abs() <= 1e-6 {
            return;
        }
        let res = self.res;
        let max_d = self.max_dist_m;
        for (sq, dst) in self.sqrt_lut.iter_mut().enumerate() {
            *dst = if sq == 0 {
                // Keep exact signed `-surface_offset_m` at occupied cell centers so bilinear
                // interpolation reaches 0.0 at the outer voxel face (clamped >= 0.0 at read time).
                (-surface_offset_m).min(0.0)
            } else {
                ((sq as f32).sqrt() * res - surface_offset_m).clamp(0.0, max_d)
            };
        }
        self.sqrt_lut_offset = surface_offset_m;
    }

    fn solve_layers(
        &mut self,
        active_mask: u64,
        new_lo: usize,
        new_hi: usize,
        surface_offset_m: f32,
    ) {
        self.ensure_sqrt_lut(surface_offset_m);
        let nx = self.nx;
        let ny = self.ny;
        let plane = nx * ny;
        let max_d = self.max_dist_m;

        let mut any_occ_mask = 0u64;
        let mut changed_adj_mask = 0u64;
        for &c in &self.col_occ {
            any_occ_mask |= c;
            changed_adj_mask |= c ^ (c >> 1);
        }

        let mut solve_mask = 0u64;
        let mut empty_mask = 0u64;
        let mut copy_mask = 0u64;
        let mut avail = self.solved_mask;
        let mut todo = active_mask;
        while todo != 0 {
            let iz = todo.trailing_zeros() as usize;
            todo &= todo - 1;
            let z_bit = 1u64 << iz;
            if iz > 0 && (avail & (1u64 << (iz - 1))) != 0 && (changed_adj_mask & (1u64 << (iz - 1))) == 0 {
                copy_mask |= z_bit;
            } else if (any_occ_mask & z_bit) == 0 {
                empty_mask |= z_bit;
            } else {
                solve_mask |= z_bit;
            }
            avail |= z_bit;
        }

        let work_mask = solve_mask | empty_mask;
        if solve_mask.count_ones() >= 4 && crate::worker_pool::worker_threads() > 1 {
            let lo_z = work_mask.trailing_zeros() as usize;
            let hi_z = 63 - work_mask.leading_zeros() as usize;
            let col_occ: &[u64] = &self.col_occ;
            let inv_2d = &self.inv_2d;
            let sqrt_lut: &[f32] = &self.sqrt_lut;
            crate::worker_pool::parallel_for_chunks_mut(
                &mut self.dist[lo_z * plane..(hi_z + 1) * plane],
                plane,
                1,
                |rel_z, sub| {
                    let mut sq_stack = [0u16; 4096];
                    let mut sq_heap = if plane > 4096 { vec![0u16; plane] } else { Vec::new() };
                    let plane_sq: &mut [u16] = if plane <= 4096 {
                        &mut sq_stack[..plane]
                    } else {
                        &mut sq_heap[..plane]
                    };
                    let mut edt_v = [0u16; 128];
                    let mut edt_v_num = [0i32; 128];
                    let mut edt_z = [0.0_f32; 129];
                    let n_layers = sub.len() / plane;
                    for k in 0..n_layers {
                        let iz = lo_z + rel_z + k;
                        let z_bit = 1u64 << iz;
                        let dst = &mut sub[k * plane..(k + 1) * plane];
                        if (empty_mask & z_bit) != 0 {
                            dst.fill(max_d);
                        } else if (solve_mask & z_bit) != 0 {
                            solve_layer_contig(
                                col_occ,
                                nx,
                                ny,
                                z_bit,
                                inv_2d,
                                sqrt_lut,
                                max_d,
                                plane_sq,
                                &mut edt_v[..nx],
                                &mut edt_v_num[..nx],
                                &mut edt_z[..=nx],
                                dst,
                            );
                        }
                    }
                },
            );
        } else {
            let mut m = empty_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let base = iz * plane;
                self.dist[base..base + plane].fill(max_d);
            }
            let mut m = solve_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let base = iz * plane;
                solve_layer_contig(
                    &self.col_occ,
                    nx,
                    ny,
                    1u64 << iz,
                    &self.inv_2d,
                    &self.sqrt_lut,
                    max_d,
                    &mut self.plane_sq,
                    &mut self.edt_v[..nx],
                    &mut self.edt_v_num[..nx],
                    &mut self.edt_z[..=nx],
                    &mut self.dist[base..base + plane],
                );
            }
        }

        let mut cp = copy_mask;
        while cp != 0 {
            let iz = cp.trailing_zeros() as usize;
            cp &= cp - 1;
            let prev_base = (iz - 1) * plane;
            self.dist.copy_within(prev_base..prev_base + plane, iz * plane);
        }

        self.finish_solved_band(active_mask, new_lo, new_hi, changed_adj_mask);
    }

    #[inline(always)]
    fn z_interp_params(&self, gz: f64) -> (usize, usize, f32) {
        let fz = ((gz - self.origin_center[2]) as f32) * self.inv_z_res;
        let lo = self.solved_z_lo;
        let hi = self.solved_z_hi;
        let cz = fz.clamp(lo as f32, hi as f32);
        let z0 = (cz as usize).clamp(lo, hi);
        let z1 = (z0 + 1).min(hi);
        let plane = self.nx * self.ny;
        // Exact bilinear fast-path whenever adjacent layers are bit-identical (typical vertical walls).
        if z0 == z1 || (self.same_as_next_z_mask & (1u64 << z0)) != 0 {
            return (z0 * plane, z0 * plane, 0.0);
        }
        let tz = cz - z0 as f32;
        (z0 * plane, z1 * plane, tz)
    }

    /// Precompute the ESDF vertical slice parameters once per tick for flat-floor rollouts.
    #[inline(always)]
    pub fn z_slice(&self, z_planning: f64) -> EsdfZSlice {
        let out_of_band = !self.gz_in_solved_band(z_planning);
        let (z0_base, z1_base, tz) = self.z_interp_params(z_planning);
        EsdfZSlice {
            z0_base,
            z1_base,
            tz,
            out_of_band,
        }
    }

    /// Return a zero-branch single-plane 2D bilinear view centered on `start_pos` when
    /// the active Z slice needs no vertical interpolation.
    #[inline]
    pub fn flat_plane(&self, start_pos: [f64; 3]) -> Option<EsdfFlatPlane<'_>> {
        if !self.valid || !self.gz_in_solved_band(start_pos[2]) {
            return None;
        }
        let (z0_base, z1_base, tz) = self.z_interp_params(start_pos[2]);
        if z0_base != z1_base && tz > 1e-5 {
            return None;
        }
        let plane_len = self.nx * self.ny;
        Some(EsdfFlatPlane {
            plane: &self.dist[z0_base..z0_base + plane_len],
            nx: self.nx,
            max_x_f32: self.max_x_f32,
            max_y_f32: self.max_y_f32,
            max_x_idx: self.nx - 2,
            max_y_idx: self.ny - 2,
            orig_x: ((start_pos[0] - self.origin_center[0]) as f32) * self.inv_res,
            orig_y: ((start_pos[1] - self.origin_center[1]) as f32) * self.inv_res,
            inv_res: self.inv_res,
            max_dist_m: self.max_dist_m,
        })
    }

    #[inline(always)]
    fn distance_grid_xy(
        &self,
        gx: f64,
        gy: f64,
        z0_base: usize,
        z1_base: usize,
        tz: f32,
    ) -> f32 {
        let fx = ((gx - self.origin_center[0]) as f32) * self.inv_res;
        let fy = ((gy - self.origin_center[1]) as f32) * self.inv_res;
        if fx < -1.0 || fy < -1.0 || fx > self.max_x_f32 + 1.0 || fy > self.max_y_f32 + 1.0 {
            return self.max_dist_m;
        }
        let (cx, cy) = (fx.clamp(0.0, self.max_x_f32), fy.clamp(0.0, self.max_y_f32));
        let nx = self.nx;
        let x0 = (cx as usize).min(nx - 2);
        let y0 = (cy as usize).min(self.ny - 2);
        let (tx, ty) = (cx - x0 as f32, cy - y0 as f32);
        let plane = nx * self.ny;
        let c0 = bilinear_plane(&self.dist[z0_base..z0_base + plane], nx, x0, y0, tx, ty);
        if z0_base == z1_base || tz <= 1e-5 {
            return c0.max(0.0);
        }
        let c1 = bilinear_plane(&self.dist[z1_base..z1_base + plane], nx, x0, y0, tx, ty);
        // Cap linear Z interpolation by the nearest slice across discontinuous ledges/overhangs.
        let lin = c0 + tz * (c1 - c0);
        lin.min(if tz < 0.5 { c0 } else { c1 }).max(0.0)
    }

    #[inline(always)]
    fn distance_grid_z(&self, x: f64, y: f64, z: f64) -> f32 {
        if !self.gz_in_solved_band(z) {
            return self.out_of_band_dist_m;
        }
        let (z0_base, z1_base, tz) = self.z_interp_params(z);
        self.distance_grid_xy(x, y, z0_base, z1_base, tz)
    }

    /// Fast flat-floor twin-cylinder distance using precomputed `EsdfZSlice` and offset `(ox, oy)`.
    #[inline(always)]
    pub fn twin_cylinder_distance_flat(
        &self,
        x: f64,
        y: f64,
        ox: f64,
        oy: f64,
        zs: EsdfZSlice,
    ) -> f32 {
        if zs.out_of_band {
            return self.out_of_band_dist_m;
        }
        self.distance_grid_xy(x + ox, y + oy, zs.z0_base, zs.z1_base, zs.tz)
            .min(self.distance_grid_xy(x - ox, y - oy, zs.z0_base, zs.z1_base, zs.tz))
    }

    /// Trilinearly interpolated distance in meters from `p` (planning frame) to
    /// the nearest 3D obstacle surface within `[p.z - clearance_below, p.z + clearance_above]`.
    #[inline(always)]
    pub fn distance_m(&self, p: [f64; 3]) -> f32 {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return self.max_dist_m;
        }
        self.distance_grid_z(p[0], p[1], p[2])
    }

    /// Minimum obstacle-center distance across both front and rear twin-cylinder centers.
    #[inline]
    pub fn twin_cylinder_distance_m(
        &self,
        center: [f64; 3],
        yaw: f64,
        cylinder_offset: f64,
    ) -> f32 {
        if cylinder_offset <= 1e-6 {
            return self.distance_m(center);
        }
        let (s, c) = yaw.sin_cos();
        self.twin_cylinder_distance_pitched(center, c, s, cylinder_offset, 0.0)
    }

    /// Twin-cylinder ESDF distance with front/rear vertical pitch offset `+-z_half_delta`
    /// for sloped ramps and stairs (`z_half_delta == 0.0` reuses the fast flat path).
    #[inline(always)]
    pub fn twin_cylinder_distance_pitched(
        &self,
        center: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        cylinder_offset: f64,
        z_half_delta: f64,
    ) -> f32 {
        if !self.valid
            || !center[0].is_finite()
            || !center[1].is_finite()
            || !center[2].is_finite()
        {
            return self.max_dist_m;
        }
        if cylinder_offset <= 1e-6 {
            return self.distance_grid_z(center[0], center[1], center[2]);
        }
        let (ox, oy) = (cylinder_offset * cos_yaw, cylinder_offset * sin_yaw);
        if z_half_delta.abs() <= 1e-4 {
            return self.twin_cylinder_distance_flat(center[0], center[1], ox, oy, self.z_slice(center[2]));
        }
        self.distance_grid_z(center[0] + ox, center[1] + oy, center[2] + z_half_delta)
            .min(self.distance_grid_z(center[0] - ox, center[1] - oy, center[2] - z_half_delta))
    }
}

/// Transpose-free 2D EDT for one Z layer: contiguous branchless Pass 1 along Y
/// followed by contiguous stride-1 1D Felzenszwalb-Huttenlocher EDT along X rows.
#[allow(clippy::too_many_arguments)]
#[inline]
fn solve_layer_contig(
    col_occ: &[u64],
    nx: usize,
    ny: usize,
    z_bit: u64,
    inv_2d: &[f32; 129],
    sqrt_lut: &[f32],
    max_d: f32,
    plane_sq: &mut [u16],
    edt_v: &mut [u16],
    edt_v_num: &mut [i32],
    edt_z: &mut [f32],
    dist_slice: &mut [f32],
) {
    let inf_d = (ny as u16) + 1;
    let mut col_d = [inf_d; 128];

    // Pass 1 forward along Y (contiguous along X -> SIMD-friendly).
    for iy in 0..ny {
        let row = iy * nx;
        let occ_row = &col_occ[row..row + nx];
        let sq_row = &mut plane_sq[row..row + nx];
        for ix in 0..nx {
            let prev = col_d[ix];
            let d = if (occ_row[ix] & z_bit) != 0 {
                0
            } else if prev < inf_d {
                prev + 1
            } else {
                inf_d
            };
            col_d[ix] = d;
            sq_row[ix] = d;
        }
    }

    // Pass 1 backward along Y + square.
    col_d[..nx].fill(inf_d);
    for iy in (0..ny).rev() {
        let row = iy * nx;
        let sq_row = &mut plane_sq[row..row + nx];
        for ix in 0..nx {
            let rf = sq_row[ix];
            let prev = col_d[ix];
            let db = if rf == 0 {
                0
            } else if prev < inf_d {
                prev + 1
            } else {
                inf_d
            };
            col_d[ix] = db;
            let df = rf.min(db);
            sq_row[ix] = if df >= inf_d { INF_SQ_U16 } else { df * df };
        }
    }

    // Pass 2 along contiguous X rows (stride = 1, SIMD copy_within on identical adjacent rows).
    for iy in 0..ny {
        let row = iy * nx;
        if iy > 0 && plane_sq[row..row + nx] == plane_sq[row - nx..row] {
            dist_slice.copy_within(row - nx..row, row);
            continue;
        }
        edt_1d_u16_contig(
            &plane_sq[row..row + nx],
            edt_v,
            edt_v_num,
            edt_z,
            inv_2d,
            sqrt_lut,
            max_d,
            &mut dist_slice[row..row + nx],
        );
    }
}

/// Exact O(n) 1D integer-squared Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012)
/// writing meters contiguously (`stride == 1`) with precomputed parabola numerators and span fill.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn edt_1d_u16_contig(
    f: &[u16],
    v: &mut [u16],
    v_num: &mut [i32],
    z: &mut [f32],
    inv_2d: &[f32; 129],
    sqrt_lut: &[f32],
    max_d: f32,
    out: &mut [f32],
) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let mut k = 0usize;
    let mut has_finite = f[0] < INF_SQ_U16;
    v[0] = 0;
    v_num[0] = f[0] as i32;
    z[0] = f32::NEG_INFINITY;
    z[1] = f32::INFINITY;

    for q in 1..n {
        let fq = f[q];
        if fq == INF_SQ_U16 {
            continue;
        }
        let q_num = (fq as i32) + ((q * q) as i32);
        if !has_finite {
            has_finite = true;
            v[0] = q as u16;
            v_num[0] = q_num;
            z[0] = f32::NEG_INFINITY;
            z[1] = f32::INFINITY;
            k = 0;
            continue;
        }
        loop {
            let vk = v[k] as usize;
            let s = ((q_num - v_num[k]) as f32) * inv_2d[q - vk];
            if s <= z[k] {
                if k == 0 {
                    v[0] = q as u16;
                    v_num[0] = q_num;
                    z[0] = f32::NEG_INFINITY;
                    z[1] = f32::INFINITY;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q as u16;
                v_num[k] = q_num;
                z[k] = s;
                z[k + 1] = f32::INFINITY;
                break;
            }
        }
    }

    if !has_finite {
        out.fill(max_d);
        return;
    }

    let max_lut = sqrt_lut.len() - 1;
    let n_f = n as f32;
    let mut q = 0usize;
    for seg in 0..=k {
        let vk = v[seg] as usize;
        let fvk = f[vk] as usize;
        let z_next = z[seg + 1];
        let q_end = if seg == k || z_next >= n_f {
            n
        } else if z_next < 0.0 {
            q
        } else {
            ((z_next as usize) + 1).min(n)
        };
        while q < q_end {
            let diff = q.abs_diff(vk);
            let sq = fvk + diff * diff;
            out[q] = sqrt_lut[sq.min(max_lut)];
            q += 1;
        }
    }
}

/// Test-compat strided wrapper around `edt_1d_u16_contig`.
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
#[inline]
fn edt_1d_u16_to_dist(
    f: &[u16],
    v: &mut [u16],
    z: &mut [f32],
    inv_2d: &[f32; 129],
    sqrt_lut: &[f32],
    max_d: f32,
    dist_slice: &mut [f32],
    ix: usize,
    stride: usize,
) {
    let n = f.len();
    let mut v_num = [0i32; 128];
    if stride == 1 && ix == 0 {
        edt_1d_u16_contig(f, v, &mut v_num[..n], z, inv_2d, sqrt_lut, max_d, &mut dist_slice[..n]);
        return;
    }
    let mut tmp = [0.0f32; 128];
    edt_1d_u16_contig(f, v, &mut v_num[..n], z, inv_2d, sqrt_lut, max_d, &mut tmp[..n]);
    let mut idx = ix;
    for &val in &tmp[..n] {
        dist_slice[idx] = val;
        idx += stride;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_nav_geom::scan_grid::{LtScanGridConfig, LtScanNoGoBox, ScanBitmaps, ScanGrid};

    fn set_voxel(buf: &mut [u8], sx: usize, sy: usize, x: usize, y: usize, z: usize) {
        let idx = (z * sy + y) * sx + x;
        buf[idx >> 3] |= 1u8 << (idx & 7);
    }

    fn make_grid(sx: i32, sy: i32, sz: i32, res: f64, no_go: Vec<LtScanNoGoBox>) -> ScanGrid {
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            cylinder_offset: 0.15,
            cylinder_radius: 0.28,
            clearance_below: 0.20,
            clearance_above: 0.80,
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx,
            size_y: sy,
            size_z: sz,
            resolution: res,
            aabb_min: [-3.0, -3.0, 0.0],
            aabb_max: [
                -3.0 + (sx as f64) * res,
                -3.0 + (sy as f64) * res,
                (sz as f64) * res,
            ],
        };
        ScanGrid::from_parts(&cfg, no_go, Vec::new())
    }

    // Exact 1D Felzenszwalb-Huttenlocher integer-squared EDT matches brute force.
    #[test]
    fn edt_1d_matches_bruteforce() {
        let f = [INF_SQ_U16, INF_SQ_U16, 0, INF_SQ_U16, INF_SQ_U16, INF_SQ_U16, 0, INF_SQ_U16];
        let mut out = [0.0_f32; 8];
        let mut v = [0u16; 8];
        let mut z = [0.0_f32; 9];
        let inv_2d = build_inv_2d();
        let lut: Vec<f32> = (0..=64).map(|sq| sq as f32).collect();
        edt_1d_u16_to_dist(&f, &mut v, &mut z, &inv_2d, &lut, 64.0, &mut out, 0, 1);
        let expected = [4.0, 1.0, 0.0, 1.0, 4.0, 1.0, 0.0, 1.0];
        for i in 0..8 {
            assert!((out[i] - expected[i]).abs() < 1e-5, "idx {i}: {} != {}", out[i], expected[i]);
        }
    }

    // Floor below clearance_below does not reduce clearance; low overhang blocks; high lintel stays free.
    #[test]
    fn floor_excluded_and_overhang_detected() {
        let (sx, sy, sz) = (120usize, 120usize, 40usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Fill flat floor at z = 0.025 (gz = 0).
        for gy in 0..sy {
            for gx in 0..sx {
                set_voxel(&mut meas, sx, sy, gx, gy, 0);
            }
        }
        // High lintel at x = 1.0 m, z = 1.625 m (gz = 32, above 0.45 + 0.80 = 1.25 m).
        let gx_lintel = ((1.0 - (-3.0)) / res) as usize;
        for gy in 40..80 {
            set_voxel(&mut meas, sx, sy, gx_lintel, gy, 32);
        }
        // Low overhang at x = -1.0 m, z = 0.925 m (gz = 18, inside [0.25, 1.25]).
        let gx_overhang = ((-1.0 - (-3.0)) / res) as usize;
        for gy in 40..80 {
            set_voxel(&mut meas, sx, sy, gx_overhang, gy, 18);
        }

        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.45], 1, 0);

        // At origin (x = 0, z = 0.45): only the low overhang at x = -1.0 matters (~0.95..1.05 m).
        let fp = esdf.flat_plane([0.0, 0.0, 0.45]).unwrap();
        let d_origin = fp.distance_local(0.0, 0.0);
        assert!(
            (d_origin - 0.98).abs() <= 0.12,
            "origin distance should reflect overhang ~1.0m, not floor: got {d_origin}"
        );
        assert!(
            fp.distance_local(0.10, 0.0) > d_origin + 0.07,
            "distance at origin should increase +x away from overhang at x=-1"
        );

        // Directly under the high lintel (x = 1.0, z = 0.45): distance to overhang is ~2.0 m.
        let d_under_lintel = esdf.distance_m([1.0, 0.0, 0.45]);
        assert!(
            d_under_lintel > 1.80,
            "high lintel at z=1.625 must not block z=0.45: got {d_under_lintel}"
        );

        // Directly under the low overhang (x = -1.0, z = 0.45): distance is ~0.
        let d_under_overhang = esdf.distance_m([-1.0, 0.0, 0.45]);
        assert!(
            d_under_overhang <= 0.06,
            "low overhang at z=0.925 must block z=0.45: got {d_under_overhang}"
        );
    }

    // Distinct multi-level surfaces at the same XY retain independent obstacle clearance.
    #[test]
    fn multilevel_xy_stays_distinct() {
        let (sx, sy, sz) = (120usize, 120usize, 44usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Pillar ONLY on upper deck: z in [1.40, 1.80] at (x=0.5, y=0.0).
        let gx = ((0.5 - (-3.0)) / res) as usize;
        let gy = ((0.0 - (-3.0)) / res) as usize;
        for gz in 28..36 {
            set_voxel(&mut meas, sx, sy, gx, gy, gz);
        }

        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.85], 1, 0);

        // Lower deck (z = 0.45, clearance_above = 0.80 -> top 1.25 < 1.40) stays free.
        let d_lower = esdf.distance_m([0.525, 0.025, 0.45]);
        assert!(
            d_lower > 3.0,
            "upper-deck pillar must not block lower deck: got {d_lower}"
        );
        // Upper deck (z = 1.45) is blocked right at the pillar center (0.525, 0.025).
        let d_upper = esdf.distance_m([0.525, 0.025, 1.45]);
        assert!(
            d_upper <= 0.05,
            "upper-deck pillar must block upper deck: got {d_upper}"
        );
    }

    // Querying inside a solid ledge slice near an open neighbor slice must not average out to ghost clearance.
    #[test]
    fn ledge_z_cap_blocks_ghost_clearance() {
        let (sx, sy, sz) = (120usize, 120usize, 40usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Low rock ledge at x=0.50, y=0.0, z in [0.35, 0.40) (gz=7); with clearance_below=0.20,
        // ESDF slice z=0.55 is occupied (0.0 m) while neighbor slice z=0.65 is open (~max_dist).
        let gx = ((0.50 - (-3.0)) / res) as usize;
        let gy = ((0.0 - (-3.0)) / res) as usize;
        set_voxel(&mut meas, sx, sy, gx, gy, 7);

        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.55], 1, 0);

        // At z=0.58 (tz=0.30 between occupied z=0.55 and free z=0.65), distance must stay <= 0.05 m
        // rather than linearly interpolating 0.30 * max_dist (~2.4 m) over the solid ledge.
        let d_edge = esdf.distance_m([0.525, 0.025, 0.58]);
        assert!(
            d_edge <= 0.05,
            "solid ledge slice must not average with open slice above: got {d_edge}"
        );
    }

    // No-go boxes stamp into the 3D ESDF and incremental cache avoids redundant rebuilds.
    #[test]
    fn nogo_box_and_rebuild_hysteresis() {
        let (sx, sy, sz) = (80usize, 80usize, 30usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let nogo = vec![LtScanNoGoBox {
            min: [0.8, -0.5, 0.0],
            max: [1.2, 0.5, 1.0],
        }];
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, nogo);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        assert!(esdf.update_if_needed(&view, [0.0, 0.0, 0.45], 1, 1));
        let rev1 = esdf.revision();
        assert!(!esdf.update_if_needed(&view, [0.10, 0.0, 0.45], 1, 1));
        assert_eq!(esdf.revision(), rev1);
        assert!(esdf.update_if_needed(&view, [0.35, 0.0, 0.45], 1, 1));
        assert_ne!(esdf.revision(), rev1);

        let d_center = esdf.distance_m([1.0, 0.0, 0.45]);
        assert!(d_center <= 0.05, "inside no-go box should be 0: {d_center}");
        let d_front = esdf.distance_m([0.0, 0.0, 0.45]);
        assert!(
            (d_front - 0.80).abs() <= 0.12,
            "distance to no-go box edge at x=0.8 should be ~0.80m: got {d_front}"
        );
    }

    // Symmetric [-1.0, +1.0] m Z window resolves distinct obstacles 0.9 m below (downstairs) and above.
    #[test]
    fn symmetric_z_window_covers_downstairs() {
        let (sx, sy, sz) = (120usize, 120usize, 64usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Lower-stair obstacle ONLY around z in [0.70, 0.90] (gz = 14..18) at (x=1.0, y=0.0).
        let gx_low = ((1.0 - (-3.0)) / res) as usize;
        let gy_mid = ((0.0 - (-3.0)) / res) as usize;
        for gz in 14..18 {
            set_voxel(&mut meas, sx, sy, gx_low, gy_mid, gz);
        }

        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 1.65], 1, 0);

        // At z = 1.65 (upper landing): lower-stair obstacle (< 1.45) must not block.
        let d_upper = esdf.distance_m([1.025, 0.025, 1.65]);
        assert!(
            d_upper > 2.5,
            "lower-stair obstacle must not block upper landing z=1.65: got {d_upper}"
        );
        // At z = 0.75 (-0.90 m below robot): inside symmetric Z window -> detected accurately.
        let d_lower_hit = esdf.distance_m([1.025, 0.025, 0.75]);
        assert!(
            d_lower_hit <= 0.06,
            "lower-stair obstacle at z=0.75 (-0.90 m) must be detected: got {d_lower_hit}"
        );
        let d_lower_approach = esdf.distance_m([0.225, 0.025, 0.75]);
        assert!(
            (d_lower_approach - 0.80).abs() <= 0.14,
            "approach distance at z=0.75 should be ~0.80 m: got {d_lower_approach}"
        );
    }

    // Eight 5 cm layers leave less than 30 cm of padding on each side.
    #[test]
    fn compact_window_recenters() {
        let grid = make_grid(24, 24, 16, 0.05, Vec::new());
        let empty = vec![0u8; 24 * 24 * 16 / 8];
        let view = grid.view(ScanBitmaps {
            inflated: &empty,
            measured: &empty,
        });
        let pos = [0.0, 0.0, 0.45];
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            size_x: 24,
            size_y: 24,
            size_z: 8,
            z_min_offset_m: -0.30,
        });
        assert!(esdf.update_if_needed_for_z_range(&view, pos, 0.35, 0.55, 1, 0));
        assert!(esdf.gz_in_solved_band(0.35) && esdf.gz_in_solved_band(0.55));
        assert!(!esdf.update_if_needed_for_z_range(&view, pos, 0.35, 0.55, 1, 0));
    }

    // Lazy Z-band ESDF matches full 20-layer rebuild bit-for-bit on flat floors and expands cleanly to stairs.
    #[test]
    fn z_band_matches_full_rebuild() {
        let (sx, sy, sz) = (120usize, 120usize, 44usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Floor + lower wall + upper-deck-only pillar.
        for gy in 0..sy {
            for gx in 0..sx {
                set_voxel(&mut meas, sx, sy, gx, gy, 0);
            }
        }
        let gx_wall = ((0.9 - (-3.0)) / res) as usize;
        for gy in 30..90 {
            for gz in 4..24 {
                set_voxel(&mut meas, sx, sy, gx_wall, gy, gz);
            }
        }
        let gx_up = ((-0.6 - (-3.0)) / res) as usize;
        let gy_up = ((0.2 - (-3.0)) / res) as usize;
        for gz in 28..38 {
            set_voxel(&mut meas, sx, sy, gx_up, gy_up, gz);
        }

        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let center = [0.0, 0.0, 0.85];
        let mut full = LocalEsdf3d::default();
        full.rebuild(&view, center, 1, 0);

        let mut band = LocalEsdf3d::default();
        assert!(band.update_if_needed_for_z_range(&view, center, 0.45, 0.45, 1, 0));
        // Repeated call within already-solved band is a zero-cost cache hit.
        assert!(!band.update_if_needed_for_z_range(&view, center, 0.45, 0.45, 1, 0));

        for ix in -10..=10 {
            for iy in -10..=10 {
                let p = [ix as f64 * 0.17, iy as f64 * 0.17, 0.45];
                let d_full = full.distance_m(p);
                let d_band = band.distance_m(p);
                assert!(
                    (d_full - d_band).abs() <= 1e-6,
                    "flat Z-band mismatch at {p:?}: full={d_full}, band={d_band}"
                );
            }
        }

        // Incremental expansion on the SAME map_generation when path climbs to z = 1.45.
        assert!(band.update_if_needed_for_z_range(&view, center, 0.45, 1.45, 1, 0));
        for ix in -8..=8 {
            for iy in -8..=8 {
                for &z in &[0.45_f64, 0.95, 1.45] {
                    let p = [ix as f64 * 0.19, iy as f64 * 0.19, z];
                    let d_full = full.distance_m(p);
                    let d_band = band.distance_m(p);
                    assert!(
                        (d_full - d_band).abs() <= 1e-6,
                        "expanded Z-band mismatch at {p:?}: full={d_full}, band={d_band}"
                    );
                }
            }
        }
    }

    // 32-slice Z window covers [-1.5, +1.5] m without shift overflow, and out-of-band Z queries
    // return a safe neutral value rather than cloning lower-floor walls or skipping voxel checks.
    #[test]
    fn out_of_band_z_neutral_and_32_slices() {
        let (sx, sy, sz) = (80usize, 80usize, 80usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Lower-floor wall at (x = 0.0, y = 0.0), z in [0.30, 0.70] (gz = 6..14).
        let gx = ((0.0 - (-3.0)) / res) as usize;
        let gy = ((0.0 - (-3.0)) / res) as usize;
        for gz in 6..14 {
            set_voxel(&mut meas, sx, sy, gx, gy, gz);
        }
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        let mut esdf = LocalEsdf3d::default();
        // Solve only flat band around z = 0.45 m.
        assert!(esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 0.45], 0.45, 0.45, 1, 0));
        assert!(esdf.gz_in_solved_band(0.45));
        assert!(!esdf.gz_in_solved_band(1.85));
        // Lower-floor wall is detected inside solved band.
        assert!(esdf.distance_m([0.025, 0.025, 0.45]) <= 0.06);
        // Out-of-band query above solved band must neither clone 0.0 wall nor return max_dist_m.
        let d_out = esdf.distance_m([0.025, 0.025, 1.85]);
        assert!(d_out > 0.20 && d_out < 0.42, "expected neutral out-of-band dist, got {d_out}");

        // Full 32-slice rebuild covers z in [-1.5, +1.5] relative to center without overflow.
        esdf.rebuild(&view, [0.0, 0.0, 1.80], 2, 0);
        assert!(esdf.gz_in_solved_band(0.35));
        assert!(esdf.gz_in_solved_band(3.25));

        // At half the default resolution, 32 slices span only 1.60 m. The
        // default lower offset must not put the robot above the last slice.
        let mut fine = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            ..Default::default()
        });
        let center = [0.0, 0.0, 0.45];
        assert!(fine.update_if_needed(&view, center, 3, 0));
        assert!(fine.gz_in_solved_band(center[2]));
        assert!(fine.distance_m([0.025, 0.025, 0.45]) <= 0.06);
        assert!(!fine.update_if_needed(&view, center, 3, 0));
    }

    // Cache invalidates on collision_valid change at same generation.
    #[test]
    fn cache_invalidates_on_collision_valid() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let make_cfg = |coll_valid: u8| LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: coll_valid,
            allow_boundary_departure: 1,
            cylinder_offset: 0.15,
            cylinder_radius: 0.28,
            clearance_below: 0.20,
            clearance_above: 0.80,
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [-1.0, -1.0, 0.0],
            aabb_max: [1.0, 1.0, 1.0],
        };

        let g0 = ScanGrid::from_parts(&make_cfg(1), Vec::new(), Vec::new());
        let mut esdf = LocalEsdf3d::default();
        assert!(esdf.update_if_needed(&g0.view(bits), [0.0, 0.0, 0.45], 7, 1));
        let rev1 = esdf.revision();
        assert!(!esdf.update_if_needed(&g0.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_eq!(esdf.revision(), rev1);

        // collision_valid toggle on same generation must trigger rebuild.
        let g_cv = ScanGrid::from_parts(&make_cfg(0), Vec::new(), Vec::new());
        assert!(esdf.update_if_needed(&g_cv.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_ne!(esdf.revision(), rev1);
    }

    // Steep descent dynamically shifts the Z window downward to cover pos[2] - 1.35 m
    // without allocating extra vertical slices.
    #[test]
    fn steep_descent_shifts_z_window() {
        let (sx, sy, sz) = (120usize, 120usize, 64usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];

        // Post at (x=1.20, y=0.0, z=0.60..0.80), which is 1.35 m below robot pos[2]=2.00 m.
        let gx_obs = ((1.20 - (-3.0)) / res) as usize;
        let gy_mid = ((0.0 - (-3.0)) / res) as usize;
        for gz in 12..16 {
            set_voxel(&mut meas, sx, sy, gx_obs, gy_mid, gz);
        }
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });

        let mut esdf = LocalEsdf3d::default();
        assert!(esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 2.00], 0.65, 2.00, 1, 0));
        // Repeated steep-descent query is cached cleanly without thrashing.
        assert!(!esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 2.00], 0.65, 2.00, 1, 0));

        let d_hit = esdf.distance_m([1.225, 0.025, 0.65]);
        assert!(
            d_hit <= 0.06,
            "obstacle at pos[2]-1.35 m must be resolved by shifted Z window: got {d_hit}"
        );
        let d_approach = esdf.distance_m([0.425, 0.025, 0.65]);
        assert!(
            (d_approach - 0.80).abs() <= 0.14,
            "approach distance at z=0.65 should be ~0.80 m: got {d_approach}"
        );
    }

    #[test]
    fn bench_esdf_3d_latency() {
        use std::time::Instant;
        let (sx, sy, sz) = (200usize, 200usize, 80usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        // Realistic cluttered 3D warehouse + stairs/overhangs spanning 32 ESDF Z layers.
        for iz in 4..72 {
            // Sloped ramp/stair wall shifting with Z so each layer is unique.
            let x_shift = iz % 40;
            for iy in 20..180 {
                if iy % 3 == 0 {
                    set_voxel(&mut meas, sx, sy, 60 + x_shift, iy, iz);
                    set_voxel(&mut meas, sx, sy, 140 - x_shift, iy, iz);
                }
            }
            // Pillars & overhangs at varying heights.
            for px in [85usize, 115usize] {
                for py in [70usize, 130usize] {
                    set_voxel(&mut meas, sx, sy, px + (iz & 3), py, iz);
                }
            }
        }
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(bits);
        let mut esdf = LocalEsdf3d::default();
        // Warmup
        esdf.rebuild(&view, [5.0, 5.0, 1.5], 0, 0);
        let iters = 30usize;
        let t0 = Instant::now();
        for i in 0..iters {
            esdf.rebuild(&view, [5.0, 5.0, 1.5], (i + 1) as u64, 0);
        }
        let full_us = t0.elapsed().as_secs_f64() * 1e6 / iters as f64;
        let t1 = Instant::now();
        for i in 0..iters {
            esdf.rebuild_z_band(&view, [5.0, 5.0, 1.5], 1.5, 1.5, (iters + i + 1) as u64, 0);
        }
        let band_us = t1.elapsed().as_secs_f64() * 1e6 / iters as f64;
        eprintln!(
            "[esdf_3d 200x200x80->56x56x32] full_32z={full_us:.1}us flat_band={band_us:.1}us"
        );
    }

    // A far raw wall outside the ESDF window whose inflated halo touches the window edge must NOT
    // trigger inflated fallback and corrupt raw geofence `no_go_boxes` distances by `+cyl_rad`.
    #[test]
    fn nogo_not_corrupted_by_far_wall() {
        let (sx, sy, sz) = (160usize, 160usize, 32usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut inf = vec![0u8; bytes];
        // Grid aabb_min is [-3.0, -3.0, 0.0]; place a far wall at x = 2.95 m (outside +-2.80 m
        // window around robot at x = 0.0) and its inflated halo entering x = 2.65 m.
        let gx_far = ((2.95 - (-3.0)) / res) as usize;
        let gx_halo = ((2.65 - (-3.0)) / res) as usize;
        let gy_mid = ((0.0 - (-3.0)) / res) as usize;
        for gz in 6..14 {
            set_voxel(&mut meas, sx, sy, gx_far, gy_mid, gz);
            for gx in gx_halo..=gx_far {
                set_voxel(&mut inf, sx, sy, gx, gy_mid, gz);
            }
        }
        let nogo = vec![LtScanNoGoBox {
            min: [1.0, -0.5, 0.0],
            max: [1.5, 0.5, 1.5],
        }];
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, nogo);
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.45], 1, 1);
        // 0.15 m outside the no_go box must report ~0.15 m, NOT 0.15 + 0.28 = 0.43 m.
        let d = esdf.distance_m([0.85, 0.0, 0.45]);
        assert!(
            d <= 0.22,
            "no_go_box distance must not be inflated by +cyl_rad from far-wall fallback, got {d:.3}"
        );
    }

    // Multi-meter stair path spanning > window height (3.4 m > 3.2 m) must keep cache hits on
    // repeated ticks instead of thrashing full 32-layer rebuilds every tick.
    #[test]
    fn stair_span_exceeding_window_caches() {
        let (sx, sy, sz) = (80usize, 80usize, 80usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::default();
        assert!(esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 1.70], 0.0, 3.40, 1, 0));
        let rev1 = esdf.revision();
        assert!(
            !esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 1.70], 0.0, 3.40, 1, 0),
            "stationary multi-meter stair query must hit ESDF cache without rebuilding"
        );
        assert_eq!(esdf.revision(), rev1);
    }

    // Compact Z-band (`span_z < 0.60 m`, e.g. 8 * 0.05_f32) must never panic in f64::clamp.
    #[test]
    fn compact_z_band_no_clamp_panic() {
        let (sx, sy, sz) = (80usize, 80usize, 16usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            size_x: 64,
            size_y: 64,
            size_z: 8,
            z_min_offset_m: -0.20,
        });
        assert!(esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 0.45], 0.45, 0.45, 1, 0));
        assert!(esdf.valid());
    }

    // Occupied voxel faces cross 0.0 cleanly without +res/2 bilinear overestimate and clamp >= 0.0.
    #[test]
    fn signed_face_zero() {
        let (sx, sy, sz) = (120usize, 120usize, 16usize);
        let res = 0.05;
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        // Solid wall along x in [0.50, 0.55) (voxel center 0.525, left face at x = 0.50).
        let gx_wall = ((0.525 - (-3.0)) / res) as usize;
        for gy in 0..sy {
            for gz in 4..12 {
                set_voxel(&mut meas, sx, sy, gx_wall, gy, gz);
            }
        }
        let grid = make_grid(sx as i32, sy as i32, sz as i32, res, Vec::new());
        let view = grid.view(ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        });
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            size_x: 64,
            size_y: 64,
            size_z: 8,
            z_min_offset_m: -0.20,
        });
        esdf.rebuild(&view, [0.0, 0.0, 0.45], 1, 0);
        let fp = esdf.flat_plane([0.0, 0.0, 0.45]).expect("flat plane valid");
        let d_face = fp.distance_local(0.50, 0.0);
        assert!(
            (0.0..=1e-4).contains(&d_face),
            "voxel face must hit 0.0, got {d_face}"
        );
        let d_inside = fp.distance_local(0.525, 0.0);
        assert_eq!(d_inside, 0.0, "inside occupied voxel must clamp to 0.0");
        let d_out = fp.distance_local(0.30, 0.0);
        assert!((d_out - 0.20).abs() < 0.015, "distance 0.20 m from face, got {d_out}");
        assert!(
            fp.distance_local(0.20, 0.0) > d_out + 0.08,
            "distance must increase moving -x away from wall"
        );
    }

    #[test]
    fn esdf_with_surface_layers_sees_box_below_base_and_ignores_stairs() {
        use lingtu_nav_geom::scan_grid::BodyProfile3d;

        let (sx, sy, sz, res) = (120usize, 120usize, 32usize, 0.05);
        let bytes = (sx * sy * sz).div_ceil(8);
        let mut meas = vec![0u8; bytes];
        let mut inf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];

        // Stairs in x in [0.50, 2.00]: populated in `inflated` & `support_bits`, empty `obstacle_bits`.
        for ix in ((0.50 - (-3.0)) / res) as usize..=((2.00 - (-3.0)) / res) as usize {
            let x = -3.0 + (ix as f64 + 0.5) * res;
            let z = (((x - 0.50) / 0.28).floor() + 1.0) * 0.24;
            let iz = ((z - (-0.20)) / res).round().clamp(0.0, (sz - 1) as f64) as usize;
            for iy in 50..70 {
                set_voxel(&mut meas, sx, sy, ix, iy, iz);
                set_voxel(&mut inf, sx, sy, ix, iy, iz);
                set_voxel(&mut sup, sx, sy, ix, iy, iz);
            }
        }

        let mut cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.05,
            clearance_above: 0.35,
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [-3.0, -3.0, -0.20],
            aabb_max: [3.0, 3.0, 1.40],
        };
        let _ = &mut cfg;
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new())
            .with_body_profile(BodyProfile3d::default());
        let mut esdf = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            size_x: 64,
            size_y: 64,
            size_z: 12,
            z_min_offset_m: -0.20,
        });
        let view_clean = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf);
        esdf.rebuild(&view_clean, [0.40, 0.0, 0.44], 1, 0);
        let fp_clean = esdf.flat_plane([0.40, 0.0, 0.44]).expect("clean plane");
        assert!(
            (fp_clean.distance_local(0.80, 0.0) - esdf.max_dist_m()).abs() < 1e-4,
            "clean stairs must stay max_dist_m without falling back to inflated"
        );

        // Stamp a 15 cm tall box voxel at (x=0.80, y=0.0, z=0.15) into obstacle_bits:
        // despite clearance_below=0.05, body_profile extends ESDF down to wheel margin.
        let bx = ((0.80 - (-3.0)) / res) as usize;
        let by = ((0.0 - (-3.0)) / res) as usize;
        let bz = ((0.15 - (-0.20)) / res) as usize;
        set_voxel(&mut obs, sx, sy, bx, by, bz);
        let view_box = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf);
        esdf.rebuild(&view_box, [0.0, 0.0, 0.44], 2, 0);
        let fp_box = esdf.flat_plane([0.0, 0.0, 0.44]).expect("box plane");
        assert!(
            fp_box.distance_local(0.80, 0.0) < 0.05,
            "15 cm floor box must appear in ESDF at torso height 0.44 m, got {}",
            fp_box.distance_local(0.80, 0.0)
        );
    }

    // At 8 cm production voxels, ESDF bottom obstacle band matches `full_body_occupancy_3d`
    // 0.10 m ankle clearance: floor skirting (< 0.10 m) stays clear while 0.35 m curbs and
    // S7a low overhangs stay stamped.
    #[test]
    fn ankle_clearance_matches_body_at_8cm() {
        use lingtu_nav_geom::scan_grid::BodyProfile3d;

        let (sx, sy, sz, res) = (80usize, 80usize, 32usize, 0.08);
        let aabb_min = [-3.20, -3.20, -0.36];
        let aabb_max = [
            aabb_min[0] + sx as f64 * res,
            aabb_min[1] + sy as f64 * res,
            aabb_min[2] + sz as f64 * res,
        ];
        let bytes = (sx * sy * sz).div_ceil(8);
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];

        // Floor plane at gz = 4 (z in [-0.04, 0.04], center 0.00 m < 0.06 m wheel margin).
        for gy in 0..sy {
            for gx in 0..sx {
                set_voxel(&mut sup, sx, sy, gx, gy, 4);
            }
        }
        // 1-voxel floor skirting noise in obstacle_bits strictly below 0.06 m wheel margin.
        let gx_start = ((0.0 - aabb_min[0]) / res) as usize;
        let gy_mid = ((0.0 - aabb_min[1]) / res) as usize;
        set_voxel(&mut obs, sx, sy, gx_start, gy_mid, 4);

        // 0.35 m curb at x = 1.20 m (gz = 4..=8 -> z up to 0.36 m).
        let gx_curb = ((1.20 - aabb_min[0]) / res) as usize;
        for gz in 4..=8 {
            set_voxel(&mut obs, sx, sy, gx_curb, gy_mid, gz);
        }
        // S7a low overhang at x = -1.20 m, +0.24 m above base (base z=0.35 -> z_obs = 0.56 m -> gz = 11).
        let gx_ov = ((-1.20 - aabb_min[0]) / res) as usize;
        set_voxel(&mut obs, sx, sy, gx_ov, gy_mid, 11);

        let bp = BodyProfile3d {
            support_height_m: 0.35,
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
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            cylinder_offset: 0.19,
            cylinder_radius: 0.25,
            clearance_below: 0.10,
            clearance_above: 0.24,
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min,
            aabb_max,
        };
        let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(bp);
        let view = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf);

        // Parity with full_body_occupancy_3d: start pose over 0.04 m skirting noise is clear.
        assert_eq!(view.full_body_occupancy_3d([0.0, 0.0, 0.35], 0.0, 0.0, 0.0), 0);

        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.35], 1, 0);

        // Start ESDF reflects the curb/overhang ~1.20 m away, NOT the 0.04 m floor skirting.
        let d_start = esdf.distance_m([0.0, 0.0, 0.35]);
        assert!(
            d_start > 1.00,
            "1-voxel floor skirting (< 0.10 m ankle) must not collapse start_esdf, got {d_start:.3}"
        );
        // 0.35 m curb and S7a low overhang remain strictly stamped.
        assert!(
            esdf.distance_m([1.24, 0.04, 0.35]) <= 0.06,
            "0.35 m curb must remain stamped in ESDF"
        );
        assert!(
            esdf.distance_m([-1.16, 0.04, 0.35]) <= 0.06,
            "S7a low overhang (+0.24 m above base) must remain stamped in ESDF"
        );
    }

    // Coarse scan grids (scan_res > esdf.res, e.g. 0.15 m and 0.20 m into 0.10 m ESDF) must
    // stamp full overlapped cell footprints so 1-voxel thin walls never perforate into holes.
    #[test]
    fn coarse_scan_thin_wall_solid() {
        for scan_res in [0.15_f64, 0.20_f64] {
            let (sx, sy, sz) = (40usize, 40usize, 16usize);
            let aabb_min = [-3.0, -3.0, 0.0];
            let aabb_max = [
                aabb_min[0] + sx as f64 * scan_res,
                aabb_min[1] + sy as f64 * scan_res,
                aabb_min[2] + sz as f64 * scan_res,
            ];
            let bytes = (sx * sy * sz).div_ceil(8);
            let mut meas = vec![0u8; bytes];
            let inf = vec![0u8; bytes];
            let sup = vec![0u8; bytes];
            let mut obs = vec![0u8; bytes];
            let kf = vec![0u8; bytes];

            // 1-voxel-thick vertical wall along Y at x = 0.60 m.
            let gx_wall = ((0.60 - aabb_min[0]) / scan_res).floor() as usize;
            let wall_x = aabb_min[0] + (gx_wall as f64 + 0.5) * scan_res;
            for gy in 0..sy {
                for gz in 1..10 {
                    set_voxel(&mut meas, sx, sy, gx_wall, gy, gz);
                    set_voxel(&mut obs, sx, sy, gx_wall, gy, gz);
                }
            }
            let cfg = LtScanGridConfig {
                valid: 1,
                check_obstacle: 1,
                collision_valid: 1,
                allow_boundary_departure: 0,
                cylinder_offset: 0.15,
                cylinder_radius: 0.25,
                clearance_below: 0.20,
                clearance_above: 0.40,
                prediction_age_s: 0.0,
                prediction_horizon_s: 0.0,
                size_x: sx as i32,
                size_y: sy as i32,
                size_z: sz as i32,
                resolution: scan_res,
                aabb_min,
                aabb_max,
            };
            let grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new());

            // Verify both raw bitmap path and column-indexed surface-layer path stay solid.
            let mut esdf_raw = LocalEsdf3d::default();
            let view_raw = grid.view(ScanBitmaps { inflated: &inf, measured: &meas });
            esdf_raw.rebuild(&view_raw, [0.0, 0.0, 0.45], 1, 0);

            let mut esdf_cols = LocalEsdf3d::default();
            let mut obs_cols = Vec::new();
            lingtu_nav_geom::scan_grid::build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);
            let sup_cols = vec![0u128; sx * sy];
            let view_cols = grid
                .view(ScanBitmaps { inflated: &inf, measured: &meas })
                .with_surface_layers(&sup, &obs, &kf)
                .with_surface_layer_cols(&sup_cols, &obs_cols);
            esdf_cols.rebuild(&view_cols, [0.0, 0.0, 0.45], 2, 0);

            for step in -15..=15 {
                let y = step as f64 * 0.05;
                let d_raw = esdf_raw.distance_m([wall_x, y, 0.45]);
                let d_cols = esdf_cols.distance_m([wall_x, y, 0.45]);
                assert!(
                    d_raw <= 1e-4,
                    "raw ESDF perforated thin wall at scan_res={scan_res} y={y:.2}: d={d_raw}"
                );
                assert!(
                    d_cols <= 1e-4,
                    "cols ESDF perforated thin wall at scan_res={scan_res} y={y:.2}: d={d_cols}"
                );
            }
        }
    }

    // Shared fixture for ESDF vertical stamping with hit_bounds mirroring ref[76]:
    // voxel [1.76, 1.84] at (wx, wy) queried at z=1.55 (top = 1.55 + 0.24 = 1.79 m).
    fn eval_overhang_esdf(
        make_boxes: impl FnOnce(f64, f64, f64) -> Option<Vec<lingtu_nav_geom::body::LtNavAabb>>,
    ) -> (f32, f32) {
        use lingtu_nav_geom::body::NavTerrain;
        use lingtu_nav_geom::scan_grid::BodyProfile3d;
        use std::sync::Arc;

        let (sx, sy, sz, scan_res) = (48usize, 48usize, 32usize, 0.08_f64);
        let aabb_min = [-1.92, -1.92, 0.0];
        let aabb_max = [1.92, 1.92, 2.56];
        let bytes = (sx * sy * sz).div_ceil(8);
        let inf = vec![0u8; bytes];
        let mut meas = vec![0u8; bytes];
        let mut sup = vec![0u8; bytes];
        let mut obs = vec![0u8; bytes];
        let kf = vec![0u8; bytes];
        let iz_floor = ((1.16 - aabb_min[2]) / scan_res).floor() as usize;
        for gy in 4..44 {
            for gx in 4..44 {
                set_voxel(&mut sup, sx, sy, gx, gy, iz_floor);
            }
        }
        // Single overhang obstacle voxel at x=0.40, y=0.00, z in [1.76, 1.84] (gz=22).
        let gx = ((0.40 - aabb_min[0]) / scan_res).floor() as usize;
        let gy = ((0.00 - aabb_min[1]) / scan_res).floor() as usize;
        let gz = ((1.80 - aabb_min[2]) / scan_res).floor() as usize;
        set_voxel(&mut meas, sx, sy, gx, gy, gz);
        set_voxel(&mut obs, sx, sy, gx, gy, gz);
        let wx = aabb_min[0] + (gx as f64 + 0.5) * scan_res;
        let wy = aabb_min[1] + (gy as f64 + 0.5) * scan_res;
        let mut sup_cols = Vec::new();
        let mut obs_cols = Vec::new();
        lingtu_nav_geom::scan_grid::build_z_cols_u128(&sup, sx, sy, sz, &mut sup_cols);
        lingtu_nav_geom::scan_grid::build_z_cols_u128(&obs, sx, sy, sz, &mut obs_cols);

        let profile = BodyProfile3d {
            support_height_m: 0.35,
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
        let cfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 0,
            cylinder_offset: 0.19,
            cylinder_radius: 0.25,
            clearance_below: 0.10,
            clearance_above: 0.24,
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: scan_res,
            aabb_min,
            aabb_max,
        };
        let mut grid = ScanGrid::from_parts(&cfg, Vec::new(), Vec::new()).with_body_profile(profile);
        if let Some(boxes) = make_boxes(wx, wy, scan_res) {
            grid = grid.with_hit_bounds(Arc::new(
                NavTerrain::from_owned_hit_bounds(boxes, scan_res).unwrap(),
            ));
        }

        let mut e_cols = LocalEsdf3d::default();
        let v_cols = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf)
            .with_surface_layer_cols(&sup_cols, &obs_cols);
        e_cols.rebuild(&v_cols, [0.0, 0.0, 1.50], 1, 0);

        let mut e_raw = LocalEsdf3d::default();
        let v_raw = grid
            .view(ScanBitmaps { inflated: &inf, measured: &meas })
            .with_surface_layers(&sup, &obs, &kf);
        e_raw.rebuild(&v_raw, [0.0, 0.0, 1.50], 1, 0);

        // Query at z = 1.55 (center of ESDF layer [1.50, 1.60], top = 1.55 + 0.24 = 1.79 m).
        (e_cols.distance_m([wx, wy, 1.55]), e_raw.distance_m([wx, wy, 1.55]))
    }

    fn z_box(wx: f64, wy: f64, z_lo: f64, z_hi: f64) -> lingtu_nav_geom::body::LtNavAabb {
        lingtu_nav_geom::body::LtNavAabb {
            center: lingtu_nav_geom::body::LtNavVec3 { x: wx, y: wy, z: 0.5 * (z_lo + z_hi) },
            half_size: lingtu_nav_geom::body::LtNavVec3 { x: 0.01, y: 0.01, z: 0.5 * (z_hi - z_lo) },
        }
    }

    // Sub-cases 1-2: coarse no-hit_bounds stamps 0; observed high overhang [1.827, 1.835] clears z=1.55.
    #[test]
    fn overhang_esdf_hit_bounds() {
        let (dc0, dr0) = eval_overhang_esdf(|_, _, _| None);
        assert!(dc0 <= 1e-4 && dr0 <= 1e-4, "coarse overhang must stamp 0: cols={dc0} raw={dr0}");
        let (dc_hi, dr_hi) = eval_overhang_esdf(|wx, wy, _| Some(vec![z_box(wx, wy, 1.827, 1.835)]));
        assert!(
            dc_hi > 0.20 && dr_hi > 0.20,
            "observed high overhang [1.827, 1.835] must not zero z=1.55 layer: cols={dc_hi} raw={dr_hi}"
        );
    }

    // Sub-case 3 (Negative): real low beam [1.761, 1.780] (<= 1.79) must stamp dist == 0.
    #[test]
    fn overhang_esdf_neg_low_beam() {
        let (dc_lo, dr_lo) = eval_overhang_esdf(|wx, wy, _| Some(vec![z_box(wx, wy, 1.761, 1.780)]));
        assert!(dc_lo <= 1e-4 && dr_lo <= 1e-4, "real low beam must stamp 0: cols={dc_lo} raw={dr_lo}");
    }
}
