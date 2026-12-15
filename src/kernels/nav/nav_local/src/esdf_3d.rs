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
use crate::worker_pool;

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

impl<'a> EsdfFlatPlane<'a> {
    /// True iff `(rx, ry)` stays at least `margin_m` strictly inside the solved ESDF XY window,
    /// guaranteeing no obstacle outside the window can lie within `margin_m`.
    #[inline(always)]
    pub fn inside_safe_xy(&self, rx: f32, ry: f32, margin_m: f32) -> bool {
        let fx = self.orig_x + rx * self.inv_res;
        let fy = self.orig_y + ry * self.inv_res;
        let pad = margin_m * self.inv_res;
        fx >= pad && fy >= pad && fx <= self.max_x_f32 - pad && fy <= self.max_y_f32 - pad
    }

    #[inline(always)]
    pub fn distance_local(&self, rx: f32, ry: f32) -> f32 {
        let fx = self.orig_x + rx * self.inv_res;
        let fy = self.orig_y + ry * self.inv_res;
        if fx < -1.0 || fy < -1.0 || fx > self.max_x_f32 + 1.0 || fy > self.max_y_f32 + 1.0 {
            return self.max_dist_m;
        }
        let cx = fx.clamp(0.0, self.max_x_f32);
        let cy = fy.clamp(0.0, self.max_y_f32);
        let x0 = (cx as usize).min(self.max_x_idx);
        let y0 = (cy as usize).min(self.max_y_idx);
        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;
        let nx = self.nx;
        let r00 = y0 * nx + x0;
        let s = &self.plane[r00..r00 + nx + 2];
        let a0 = s[0] + tx * (s[1] - s[0]);
        let a1 = s[nx] + tx * (s[nx + 1] - s[nx]);
        (a0 + ty * (a1 - a0)).max(0.0)
    }

    #[inline(always)]
    pub fn twin_cylinder_local(&self, rx: f32, ry: f32, ox: f32, oy: f32) -> f32 {
        self.distance_local(rx + ox, ry + oy)
            .min(self.distance_local(rx - ox, ry - oy))
    }

    /// 4-wide SoA bilinear ESDF lookup for SIMD-vectorized batch MPPI rollouts.
    /// Mathematically identical to calling `distance_local` 4 times.
    #[inline(always)]
    pub fn distance_local_4(&self, rx: [f32; 4], ry: [f32; 4]) -> [f32; 4] {
        let mut fx = [0.0_f32; 4];
        let mut fy = [0.0_f32; 4];
        for i in 0..4 {
            fx[i] = self.orig_x + rx[i] * self.inv_res;
            fy[i] = self.orig_y + ry[i] * self.inv_res;
        }
        let max_x_oob = self.max_x_f32 + 1.0;
        let max_y_oob = self.max_y_f32 + 1.0;
        let in0 = fx[0] >= -1.0 && fy[0] >= -1.0 && fx[0] <= max_x_oob && fy[0] <= max_y_oob;
        let in1 = fx[1] >= -1.0 && fy[1] >= -1.0 && fx[1] <= max_x_oob && fy[1] <= max_y_oob;
        let in2 = fx[2] >= -1.0 && fy[2] >= -1.0 && fx[2] <= max_x_oob && fy[2] <= max_y_oob;
        let in3 = fx[3] >= -1.0 && fy[3] >= -1.0 && fx[3] <= max_x_oob && fy[3] <= max_y_oob;
        if in0 & in1 & in2 & in3 {
            let nx = self.nx;
            let plane = self.plane;
            let mut tx = [0.0_f32; 4];
            let mut ty = [0.0_f32; 4];
            let mut s00 = [0.0_f32; 4];
            let mut s10 = [0.0_f32; 4];
            let mut s01 = [0.0_f32; 4];
            let mut s11 = [0.0_f32; 4];
            for i in 0..4 {
                let cx = fx[i].clamp(0.0, self.max_x_f32);
                let cy = fy[i].clamp(0.0, self.max_y_f32);
                let x0 = (cx as usize).min(self.max_x_idx);
                let y0 = (cy as usize).min(self.max_y_idx);
                tx[i] = cx - x0 as f32;
                ty[i] = cy - y0 as f32;
                let r00 = y0 * nx + x0;
                let s = &plane[r00..r00 + nx + 2];
                s00[i] = s[0];
                s10[i] = s[1];
                s01[i] = s[nx];
                s11[i] = s[nx + 1];
            }
            let mut out = [0.0_f32; 4];
            for i in 0..4 {
                let a0 = s00[i] + tx[i] * (s10[i] - s00[i]);
                let a1 = s01[i] + tx[i] * (s11[i] - s01[i]);
                out[i] = (a0 + ty[i] * (a1 - a0)).max(0.0);
            }
            return out;
        }
        let mut out = [self.max_dist_m; 4];
        let in_b = [in0, in1, in2, in3];
        for i in 0..4 {
            if in_b[i] {
                out[i] = self.distance_local(rx[i], ry[i]);
            }
        }
        out
    }

    /// 4-wide SoA twin-cylinder minimum ESDF distance matching `twin_cylinder_local`.
    #[inline(always)]
    pub fn twin_cylinder_local_4(
        &self,
        rx: [f32; 4],
        ry: [f32; 4],
        ox: [f32; 4],
        oy: [f32; 4],
    ) -> [f32; 4] {
        let mut fx = [0.0_f32; 4];
        let mut fy = [0.0_f32; 4];
        let mut bx = [0.0_f32; 4];
        let mut by = [0.0_f32; 4];
        for i in 0..4 {
            fx[i] = rx[i] + ox[i];
            fy[i] = ry[i] + oy[i];
            bx[i] = rx[i] - ox[i];
            by[i] = ry[i] - oy[i];
        }
        let df = self.distance_local_4(fx, fy);
        let db = self.distance_local_4(bx, by);
        [
            df[0].min(db[0]),
            df[1].min(db[1]),
            df[2].min(db[2]),
            df[3].min(db[3]),
        ]
    }

    /// Single-load bilinear distance and analytical 2D outward gradient `(d, gx, gy)`.
    /// Reuses the exact 4 grid corners already fetched for interpolation (zero extra loads).
    #[inline(always)]
    pub fn distance_and_grad_local(&self, rx: f32, ry: f32) -> (f32, f32, f32) {
        let fx = self.orig_x + rx * self.inv_res;
        let fy = self.orig_y + ry * self.inv_res;
        if fx < -1.0 || fy < -1.0 || fx > self.max_x_f32 + 1.0 || fy > self.max_y_f32 + 1.0 {
            return (self.max_dist_m, 0.0, 0.0);
        }
        let cx = fx.clamp(0.0, self.max_x_f32);
        let cy = fy.clamp(0.0, self.max_y_f32);
        let x0 = (cx as usize).min(self.max_x_idx);
        let y0 = (cy as usize).min(self.max_y_idx);
        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;
        let nx = self.nx;
        let r00 = y0 * nx + x0;
        let s = &self.plane[r00..r00 + nx + 2];
        let s00 = s[0];
        let s10 = s[1];
        let s01 = s[nx];
        let s11 = s[nx + 1];
        let a0 = s00 + tx * (s10 - s00);
        let a1 = s01 + tx * (s11 - s01);
        let d = (a0 + ty * (a1 - a0)).max(0.0);
        let gx = ((s10 - s00) + ty * ((s11 - s01) - (s10 - s00))) * self.inv_res;
        let gy = (a1 - a0) * self.inv_res;
        (d, gx, gy)
    }

    /// Twin-cylinder minimum distance together with the closer cylinder's outward gradient.
    #[inline(always)]
    pub fn twin_cylinder_and_grad_local(
        &self,
        rx: f32,
        ry: f32,
        ox: f32,
        oy: f32,
    ) -> (f32, f32, f32) {
        let f = self.distance_and_grad_local(rx + ox, ry + oy);
        let r = self.distance_and_grad_local(rx - ox, ry - oy);
        if f.0 <= r.0 { f } else { r }
    }
}

#[inline(always)]
fn load_u64_exact(bytes: &[u8], byte_off: usize) -> u64 {
    let arr: [u8; 8] = bytes[byte_off..byte_off + 8].try_into().unwrap();
    u64::from_le_bytes(arr)
}

#[inline]
fn bitmap_has_any_bit(bytes: &[u8]) -> bool {
    let chunks = bytes.chunks_exact(8);
    let rem = chunks.remainder();
    for c in chunks {
        if u64::from_ne_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]) != 0 {
            return true;
        }
    }
    rem.iter().any(|&b| b != 0)
}

#[inline(always)]
fn z_range_mask(lo: usize, hi: usize) -> u32 {
    let count = hi - lo + 1;
    (((1u64 << count) - 1) << lo) as u32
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

#[inline(always)]
fn load_u64_le(bytes: &[u8], byte_off: usize) -> u64 {
    if let Some(chunk) = bytes.get(byte_off..byte_off + 8) {
        let arr: [u8; 8] = chunk.try_into().unwrap();
        u64::from_le_bytes(arr)
    } else {
        let mut buf = [0u8; 8];
        if byte_off < bytes.len() {
            let n = (bytes.len() - byte_off).min(8);
            buf[..n].copy_from_slice(&bytes[byte_off..byte_off + n]);
        }
        u64::from_le_bytes(buf)
    }
}

#[inline(always)]
fn load_bits_u64(bytes: &[u8], bit_off: usize) -> u64 {
    let byte_idx = bit_off >> 3;
    let shift = bit_off & 7;
    let lo = load_u64_le(bytes, byte_idx) >> shift;
    if shift == 0 {
        lo
    } else {
        let hi = bytes.get(byte_idx + 8).copied().unwrap_or(0) as u64;
        lo | (hi << (64 - shift))
    }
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
    /// Rigid transform from planning frame to `ScanGrid` frame.
    gfp_trans: [f64; 3],
    gfp_cos: f64,
    gfp_sin: f64,
    gfp_identity: bool,
    last_gfp_translation: [f64; 3],
    last_gfp_yaw: f64,
    /// Cached distance field `[iz * ny * nx + iy * nx + ix]` in meters (center to obstacle surface).
    dist: Vec<f32>,
    /// Per-column Z-layer occupancy mask (`bit iz` set iff layer `iz` is occupied).
    col_occ: Vec<u32>,
    /// Pre-allocated scratch for integer-squared 1D EDT passes (zero per-update heap allocation).
    plane_sq: Vec<u16>,
    edt_v: Vec<u16>,
    edt_z: Vec<f32>,
    row_dist: Vec<u16>,
    inv_2d: [f32; 129],
    /// Precomputed `((sq as f32).sqrt() * res - surface_offset).clamp(0.0, max_d)` table.
    sqrt_lut: Vec<f32>,
    sqrt_lut_offset: f32,
    z_impact_masks: Vec<u32>,
    gz_runs: Vec<(usize, usize, u32)>,
    gy_runs: Vec<(usize, usize, u16)>,
    gx_to_ix: Vec<u16>,
    gy_to_iy: Vec<u16>,
    chunk_buf: Vec<u64>,
    row_lo: Vec<u64>,
    row_hi: Vec<u64>,
    xy_cache_key: [u64; 7],
    xy_cache_valid: bool,
    cached_gx0: usize,
    cached_gx1: usize,
    cached_gy0: usize,
    cached_gy1: usize,
    cached_pair_2to1: bool,
    solved_mask: u32,
    solved_z_lo: usize,
    solved_z_hi: usize,
    same_as_next_z_mask: u32,
    used_inflated_fallback: bool,
    valid: bool,
    last_check_obstacle: bool,
    last_collision_valid: bool,
    last_generation: u64,
    last_geofence_rev: u64,
    rebuild_count: u64,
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
        // Bitmask uses u32 so up to 32 vertical layers are supported without extra storage.
        let nz = cfg.size_z.clamp(2, 32);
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
            gfp_trans: [0.0; 3],
            gfp_cos: 1.0,
            gfp_sin: 0.0,
            gfp_identity: true,
            last_gfp_translation: [0.0; 3],
            last_gfp_yaw: 0.0,
            dist: vec![max_dist_m; total],
            col_occ: vec![0u32; plane],
            plane_sq: vec![INF_SQ_U16; plane],
            edt_v: vec![0u16; max_axis],
            edt_z: vec![0.0_f32; max_axis + 1],
            row_dist: vec![0u16; nx],
            inv_2d: build_inv_2d(),
            sqrt_lut,
            sqrt_lut_offset: 0.0,
            z_impact_masks: Vec::with_capacity(128),
            gz_runs: Vec::with_capacity(48),
            gy_runs: Vec::with_capacity(128),
            gx_to_ix: Vec::with_capacity(256),
            gy_to_iy: Vec::with_capacity(256),
            chunk_buf: Vec::with_capacity(ny * 4),
            row_lo: Vec::with_capacity(ny),
            row_hi: Vec::with_capacity(ny),
            xy_cache_key: [0; 7],
            xy_cache_valid: false,
            cached_gx0: 0,
            cached_gx1: 0,
            cached_gy0: 0,
            cached_gy1: 0,
            cached_pair_2to1: false,
            solved_mask: 0,
            solved_z_lo: 0,
            solved_z_hi: nz - 1,
            same_as_next_z_mask: 0,
            used_inflated_fallback: false,
            valid: false,
            last_check_obstacle: true,
            last_collision_valid: false,
            last_generation: u64::MAX,
            last_geofence_rev: u64::MAX,
            rebuild_count: 0,
            revision: 0,
        }
    }

    pub fn invalidate(&mut self) {
        self.valid = false;
        self.last_collision_valid = false;
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;
        self.last_generation = u64::MAX;
        self.last_geofence_rev = u64::MAX;
    }

    #[inline]
    pub fn contains_z(&self, z_planning: f64) -> bool {
        if !self.valid || !z_planning.is_finite() {
            return false;
        }
        let gz = if self.gfp_identity {
            z_planning
        } else {
            self.gfp_trans[2] + z_planning
        };
        self.gz_in_solved_band(gz)
    }

    /// True iff `p` (planning frame) lies at least `margin_m` strictly inside the solved ESDF XY window.
    #[inline(always)]
    pub fn inside_safe_xy(&self, p: [f64; 3], margin_m: f64) -> bool {
        if !self.valid {
            return false;
        }
        let gp = self.to_grid_point(p);
        let fx = ((gp[0] - self.origin_center[0]) as f32) * self.inv_res;
        let fy = ((gp[1] - self.origin_center[1]) as f32) * self.inv_res;
        let pad = (margin_m as f32) * self.inv_res;
        fx >= pad && fy >= pad && fx <= self.max_x_f32 - pad && fy <= self.max_y_f32 - pad
    }

    #[inline(always)]
    fn gz_in_solved_band(&self, gz: f64) -> bool {
        let fz = ((gz - self.origin_center[2]) as f32) * self.inv_res;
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
    pub fn rebuild_count(&self) -> u64 {
        self.rebuild_count
    }

    /// Rebuild the full 3D ESDF window only when map generation, geofence revision,
    /// obstacle-checking state, or robot center moved beyond the sliding-window hysteresis.
    pub fn update_if_needed(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        self.update_if_needed_for_z_range(
            view,
            center_planning,
            f64::NEG_INFINITY,
            f64::INFINITY,
            map_generation,
            geofence_rev,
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
        let (gfp_t, gfp_c, gfp_s) = view.grid.grid_from_planning_transform();
        let gfp_yaw = view.grid.grid_from_planning_yaw();
        let same_gfp = (gfp_t[0] - self.last_gfp_translation[0]).abs() <= 1e-12
            && (gfp_t[1] - self.last_gfp_translation[1]).abs() <= 1e-12
            && (gfp_t[2] - self.last_gfp_translation[2]).abs() <= 1e-12
            && (gfp_yaw - self.last_gfp_yaw).abs() <= 1e-12
            && (gfp_c - self.gfp_cos).abs() <= 1e-12
            && (gfp_s - self.gfp_sin).abs() <= 1e-12;
        let dx = center_planning[0] - self.window_center[0];
        let dy = center_planning[1] - self.window_center[1];
        let span_z = (self.nz as f64) * (self.res as f64);
        let z_in_window = if !self.valid {
            false
        } else if !z_min_planning.is_finite() || !z_max_planning.is_finite() {
            self.contains_z(center_planning[2])
        } else {
            let off_z = if self.gfp_identity { 0.0 } else { self.gfp_trans[2] };
            let z_lo_g = off_z + z_min_planning.min(z_max_planning);
            let z_hi_g = off_z + z_min_planning.max(z_max_planning);
            let cg_z = off_z + center_planning[2];
            let (min_origin_z, max_origin_z) = Self::z_origin_bounds(cg_z, span_z);
            if z_hi_g - z_lo_g > span_z - 0.10 {
                // Path Z span exceeds window height (multi-meter stairs): match `rebuild_z_band`
                // centering so stationary ticks keep cache hits instead of thrashing every tick.
                let res_f64 = self.res as f64;
                let desired = (0.5 * (z_lo_g + z_hi_g) - 0.5 * span_z).clamp(min_origin_z, max_origin_z);
                let snapped = (desired / res_f64).floor() * res_f64;
                (snapped - self.origin_grid[2]).abs() < 1.5 * res_f64
            } else {
                let out_lo = z_lo_g < self.origin_grid[2] + 0.05
                    && self.origin_grid[2] > min_origin_z + (self.res as f64);
                let out_hi = z_hi_g > self.origin_grid[2] + span_z - 0.05
                    && self.origin_grid[2] < max_origin_z - (self.res as f64);
                !(out_lo || out_hi)
            }
        };
        let cache_valid = self.valid
            && z_in_window
            && self.last_generation == map_generation
            && self.last_geofence_rev == geofence_rev
            && self.last_check_obstacle == view.grid.check_obstacle()
            && self.last_collision_valid == view.grid.collision_valid()
            && same_gfp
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

    /// Unconditionally rebuild all Z layers of the 3D ESDF from `view` centered at `center_planning`.
    pub fn rebuild(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) {
        self.rebuild_z_band(
            view,
            center_planning,
            f64::NEG_INFINITY,
            f64::INFINITY,
            map_generation,
            geofence_rev,
        );
    }

    /// Unconditionally rebuild only the vertical Z-band covering `[z_min_planning, z_max_planning]`.
    pub fn rebuild_z_band(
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
        self.window_center = center_planning;
        let cyl_r = grid.cylinder_radius().max(0.10) as f32;
        self.out_of_band_dist_m = (cyl_r + 0.5 * self.res).min(self.max_dist_m);

        let (gfp_t, gfp_c, gfp_s) = grid.grid_from_planning_transform();
        let gfp_yaw = grid.grid_from_planning_yaw();
        self.last_gfp_translation = gfp_t;
        self.last_gfp_yaw = gfp_yaw;
        self.gfp_trans = gfp_t;
        self.gfp_cos = gfp_c;
        self.gfp_sin = gfp_s;
        self.gfp_identity = gfp_t == [0.0, 0.0, 0.0]
            && (gfp_c - 1.0).abs() <= 1e-12
            && gfp_s.abs() <= 1e-12;

        let center_grid = self.to_grid_point(center_planning);
        let res_f64 = self.res as f64;
        let span_z = (self.nz as f64) * res_f64;
        let mut z0 = center_grid[2] + self.z_min_offset_m as f64;
        let (gz_lo, gz_hi) = if z_min_planning.is_finite() && z_max_planning.is_finite() {
            let off_z = if self.gfp_identity { 0.0 } else { self.gfp_trans[2] };
            (off_z + z_min_planning.min(z_max_planning), off_z + z_min_planning.max(z_max_planning))
        } else {
            // Full-window callers still need the robot height inside the solved band.
            (center_grid[2], center_grid[2])
        };
        if gz_lo < z0 + 0.10 || gz_hi > z0 + span_z - 0.10 {
            let desired_z0 = 0.5 * (gz_lo + gz_hi) - 0.5 * span_z;
            let (lo_bound, hi_bound) = Self::z_origin_bounds(center_grid[2], span_z);
            z0 = desired_z0.clamp(lo_bound, hi_bound);
        }
        // Snap window origin onto multiples of `res` so stationary walls do not shimmer
        // across ESDF cell boundaries as the robot moves.
        self.origin_grid = [
            ((center_grid[0] - 0.5 * (self.nx as f64) * res_f64) / res_f64).floor() * res_f64,
            ((center_grid[1] - 0.5 * (self.ny as f64) * res_f64) / res_f64).floor() * res_f64,
            (z0 / res_f64).floor() * res_f64,
        ];
        let half_res = 0.5 * res_f64;
        self.origin_center = [
            self.origin_grid[0] + half_res,
            self.origin_grid[1] + half_res,
            self.origin_grid[2] + half_res,
        ];

        self.col_occ.fill(0);
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;
        self.used_inflated_fallback = false;

        let (req_lo, req_hi) = self.z_band_for_planning_range(z_min_planning, z_max_planning);
        let active_mask = z_range_mask(req_lo, req_hi);
        self.stamp_and_solve_band(view, active_mask, req_lo, req_hi, true);
        self.valid = true;
        self.rebuild_count += 1;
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
        let z_lo_p = z_min_planning.min(z_max_planning);
        let z_hi_p = z_min_planning.max(z_max_planning);
        let gz_lo = if self.gfp_identity {
            z_lo_p
        } else {
            self.gfp_trans[2] + z_lo_p
        };
        let gz_hi = if self.gfp_identity {
            z_hi_p
        } else {
            self.gfp_trans[2] + z_hi_p
        };
        let fz_lo = ((gz_lo - self.origin_center[2]) as f32) * self.inv_res;
        let fz_hi = ((gz_hi - self.origin_center[2]) as f32) * self.inv_res;
        let lo = (fz_lo.floor() as isize).clamp(0, (self.nz - 1) as isize) as usize;
        let hi = ((fz_hi.floor() as isize) + 1).clamp(lo as isize, (self.nz - 1) as isize) as usize;
        (lo, hi)
    }

    fn stamp_and_solve_band(
        &mut self,
        view: &ScanGridView<'_>,
        active_mask: u32,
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
        if !check_obs && no_go.is_empty() {
            for iz in new_lo..=new_hi {
                if (active_mask & (1u32 << iz)) != 0 {
                    let base = iz * plane;
                    self.dist[base..base + plane].fill(self.max_dist_m);
                }
            }
            self.solved_mask |= active_mask;
            self.solved_z_lo = new_lo;
            self.solved_z_hi = new_hi;
            self.same_as_next_z_mask = self.solved_mask & (self.solved_mask >> 1);
            return;
        }

        let (sx_i, sy_i, sz_i) = grid.dimensions();
        let scan_res = grid.resolution();
        let mut any_band_occupied = false;

        let (clearance_below, clearance_above) = Self::layer_clearances(view);
        if check_obs && sx_i > 0 && sy_i > 0 && sz_i > 0 && scan_res.is_finite() && scan_res > 0.0 {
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

            let mut measured_hits = 0usize;
            if has_source && !self.used_inflated_fallback {
                measured_hits = self.stamp_measured_voxels(
                    source_bits,
                    sx,
                    sy,
                    sz,
                    aabb_min,
                    scan_res,
                    half_scan,
                    clearance_below,
                    clearance_above,
                    active_mask,
                );
                if measured_hits > 0 {
                    any_band_occupied = true;
                }
            }

            // Fallback ONLY for synthetic grids whose `measured` bitmap is absent or globally
            // empty; never trigger inflated fallback on real maps merely because no raw obstacle
            // falls inside the local ESDF window while a far wall's inflated halo touches the edge.
            // Skip fallback when 3D surface layers are active: empty `obstacle_bits` means no obstacles.
            let allow_inflated = !has_layers
                && (self.used_inflated_fallback
                    || (measured_hits == 0
                        && (fresh_window || self.col_occ.iter().all(|&c| c == 0))
                        && (!has_source || !bitmap_has_any_bit(source_bits))));
            if allow_inflated
                && !view.bits.inflated.is_empty()
                && view.bits.inflated.len() * 8 >= cell_count
            {
                let inf_hits = self.stamp_inflated_fallback(
                    view.bits.inflated,
                    sx,
                    sy,
                    sz,
                    aabb_min,
                    scan_res,
                    active_mask,
                );
                if inf_hits > 0 {
                    self.used_inflated_fallback = true;
                    any_band_occupied = true;
                }
            }
        }

        if !no_go.is_empty() {
            let pad_xy = if self.used_inflated_fallback {
                grid.cylinder_radius().max(0.0)
            } else {
                0.0
            };
            if self.stamp_no_go_boxes(no_go, clearance_below, clearance_above, pad_xy, active_mask) {
                any_band_occupied = true;
            }
        }

        if !any_band_occupied {
            for iz in new_lo..=new_hi {
                if (active_mask & (1u32 << iz)) != 0 {
                    let base = iz * plane;
                    self.dist[base..base + plane].fill(self.max_dist_m);
                }
            }
            self.solved_mask |= active_mask;
            self.solved_z_lo = new_lo;
            self.solved_z_hi = new_hi;
            let mut changed_adj_mask = 0u32;
            if !fresh_window {
                for &c in &self.col_occ {
                    changed_adj_mask |= c ^ (c >> 1);
                }
            }
            self.same_as_next_z_mask =
                (self.solved_mask & (self.solved_mask >> 1)) & !changed_adj_mask;
            return;
        }

        let surface_offset_m = if self.used_inflated_fallback {
            -(grid.cylinder_radius().max(0.0) as f32)
        } else {
            (0.5 * scan_res.clamp(0.0, self.res as f64)) as f32
        };
        self.solve_layers(active_mask, new_lo, new_hi, surface_offset_m);
    }

    fn layer_clearances(view: &ScanGridView<'_>) -> (f64, f64) {
        let grid = view.grid;
        if view.has_surface_layers() {
            let p = grid.body_profile().unwrap_or_default();
            (
                (p.support_height_m - p.wheel_ground_margin_m)
                    .max(grid.clearance_below())
                    .max(0.0),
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
    fn stamp_measured_voxels(
        &mut self,
        measured: &[u8],
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
        half_scan: f64,
        clearance_below: f64,
        clearance_above: f64,
        active_z_mask: u32,
    ) -> usize {
        if active_z_mask == 0 {
            return 0;
        }
        let res_f64 = self.res as f64;
        let win_min_x = self.origin_grid[0];
        let win_min_y = self.origin_grid[1];
        let xy_key = [
            win_min_x.to_bits(),
            win_min_y.to_bits(),
            aabb_min[0].to_bits(),
            aabb_min[1].to_bits(),
            scan_res.to_bits(),
            sx as u64,
            sy as u64,
        ];
        if !self.xy_cache_valid || self.xy_cache_key != xy_key {
            let win_max_x = win_min_x + (self.nx as f64) * res_f64;
            let win_max_y = win_min_y + (self.ny as f64) * res_f64;
            let inv_scan = 1.0 / scan_res;
            let gx0_i = (((win_min_x - aabb_min[0]) * inv_scan).floor() as isize).clamp(0, sx as isize);
            let gx1_i = (((win_max_x - aabb_min[0]) * inv_scan).ceil() as isize).clamp(0, sx as isize);
            let gy0_i = (((win_min_y - aabb_min[1]) * inv_scan).floor() as isize).clamp(0, sy as isize);
            let gy1_i = (((win_max_y - aabb_min[1]) * inv_scan).ceil() as isize).clamp(0, sy as isize);
            self.cached_gx0 = gx0_i as usize;
            self.cached_gx1 = gx1_i as usize;
            self.cached_gy0 = gy0_i as usize;
            self.cached_gy1 = gy1_i as usize;
            self.gx_to_ix.clear();
            self.gy_to_iy.clear();
            self.gy_runs.clear();
            self.cached_pair_2to1 = false;
            if self.cached_gx0 < self.cached_gx1 && self.cached_gy0 < self.cached_gy1 {
                let inv_esdf = 1.0 / res_f64;
                let nx_f = self.nx as f64;
                let ny_f = self.ny as f64;
                let gx0 = self.cached_gx0;
                let gx1 = self.cached_gx1;
                let gy0 = self.cached_gy0;
                let gy1 = self.cached_gy1;
                self.gx_to_ix.reserve(gx1 - gx0);
                for gx in gx0..gx1 {
                    let d = (aabb_min[0] + (gx as f64 + 0.5) * scan_res - win_min_x) * inv_esdf;
                    let mapped = if d >= 0.0 && d < nx_f { d as u16 } else { u16::MAX };
                    self.gx_to_ix.push(mapped);
                }
                self.gy_to_iy.reserve(gy1 - gy0);
                for gy in gy0..gy1 {
                    let d = (aabb_min[1] + (gy as f64 + 0.5) * scan_res - win_min_y) * inv_esdf;
                    let mapped = if d >= 0.0 && d < ny_f { d as u16 } else { u16::MAX };
                    self.gy_to_iy.push(mapped);
                }
                let mut gy = gy0;
                while gy < gy1 {
                    let iy = self.gy_to_iy[gy - gy0];
                    if iy == u16::MAX {
                        gy += 1;
                        continue;
                    }
                    let start = gy;
                    gy += 1;
                    while gy < gy1 && self.gy_to_iy[gy - gy0] == iy {
                        gy += 1;
                    }
                    self.gy_runs.push((start, gy, iy));
                }
                let width = gx1 - gx0;
                self.cached_pair_2to1 = width >= 2
                    && (width & 1) == 0
                    && (0..(width >> 1))
                        .all(|k| self.gx_to_ix[k << 1] == self.gx_to_ix[(k << 1) + 1]);
            }
            self.xy_cache_key = xy_key;
            self.xy_cache_valid = true;
        }
        let gx0 = self.cached_gx0;
        let gx1 = self.cached_gx1;
        let gy1 = self.cached_gy1;
        if gx0 >= gx1 || self.gy_runs.is_empty() {
            return 0;
        }

        // O(1) scan Z-slice bounds for `active_z_mask` (skips floor and inactive elevations).
        let iz_min = active_z_mask.trailing_zeros() as usize;
        let iz_max = (31 - active_z_mask.leading_zeros()) as usize;
        let z_band_lo = self.origin_grid[2] + (iz_min as f64 + 0.5) * res_f64 - clearance_below - half_scan;
        let z_band_hi = self.origin_grid[2] + (iz_max as f64 + 0.5) * res_f64 + clearance_above + half_scan;
        let inv_scan = 1.0 / scan_res;
        let gz_scan_lo = (((z_band_lo - aabb_min[2]) * inv_scan).floor() as isize).clamp(0, sz as isize) as usize;
        let gz_scan_hi = ((((z_band_hi - aabb_min[2]) * inv_scan).ceil() as isize) + 1).clamp(0, sz as isize) as usize;
        if gz_scan_lo >= gz_scan_hi {
            return 0;
        }

        self.z_impact_masks.clear();
        self.z_impact_masks.resize(gz_scan_hi - gz_scan_lo, 0u32);
        let mut gz_min = gz_scan_hi;
        let mut gz_max = gz_scan_lo;
        for gz in gz_scan_lo..gz_scan_hi {
            let z_obs = aabb_min[2] + (gz as f64 + 0.5) * scan_res;
            let mut mask = 0u32;
            let mut m = active_z_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
                if z_obs + half_scan >= z_esdf - clearance_below
                    && z_obs - half_scan <= z_esdf + clearance_above
                {
                    mask |= 1u32 << iz;
                }
            }
            if mask != 0 {
                self.z_impact_masks[gz - gz_scan_lo] = mask;
                gz_min = gz_min.min(gz);
                gz_max = gz_max.max(gz + 1);
            }
        }
        if gz_min >= gz_max {
            return 0;
        }

        // Collapse consecutive Z slices sharing the same ESDF layer mask.
        self.gz_runs.clear();
        let mut gz = gz_min;
        while gz < gz_max {
            let z_mask = self.z_impact_masks[gz - gz_scan_lo];
            if z_mask == 0 {
                gz += 1;
                continue;
            }
            let start = gz;
            gz += 1;
            while gz < gz_max && self.z_impact_masks[gz - gz_scan_lo] == z_mask {
                gz += 1;
            }
            self.gz_runs.push((start, gz, z_mask));
        }
        if self.gz_runs.is_empty() {
            return 0;
        }

        let plane_scan = sx * sy;
        let width = gx1 - gx0;
        let pair_2to1 = self.cached_pair_2to1;
        let nx = self.nx;
        let mut hits = 0usize;

        // Fast path for any grid whose ESDF width <= 120 bits: uses two 64-bit registers
        // (`row_lo`, `row_hi`) and single-instruction 64-bit `trailing_zeros` / `blsr` extraction.
        // Byte-stride grids (`sx % 8 == 0`, e.g. 200) shift once outside the Z/Y OR loop;
        // half-byte/general grids (e.g. production `sx = 220`) shift inline per row (`rsh <= 7`,
        // `rsh + width <= 127 < 128`, so two 64-bit loads always cover every bit).
        let shift = (gx0 & 7) as u32;
        let last_byte_needed =
            (((gz_max - 1) * plane_scan + (gy1 - 1) * sx + gx0) >> 3) + 16;
        if width <= 120 && last_byte_needed <= measured.len() {
            let hi_bits = width.saturating_sub(64);
            let lo_mask: u64 = if width >= 64 {
                u64::MAX
            } else {
                (1u64 << width) - 1
            };
            let hi_mask: u64 = if hi_bits == 0 {
                0
            } else if hi_bits >= 64 {
                u64::MAX
            } else {
                (1u64 << hi_bits) - 1
            };
            let n_gy = self.gy_runs.len();
            self.row_lo.resize(n_gy, 0u64);
            self.row_hi.resize(n_gy, 0u64);
            const PAIR_MASK_64: u64 = 0x5555_5555_5555_5555;
            let byte_stride_rows = (sx & 7) == 0 && shift + (width as u32) <= 128;

            for r_idx in 0..self.gz_runs.len() {
                let (gz_lo, gz_hi, z_mask) = self.gz_runs[r_idx];
                self.row_lo[..n_gy].fill(0);
                self.row_hi[..n_gy].fill(0);
                if byte_stride_rows {
                    let row_stride_bytes = sx >> 3;
                    let plane_stride_bytes = plane_scan >> 3;
                    let x_byte_off = gx0 >> 3;
                    for z_i in gz_lo..gz_hi {
                        let z_byte = z_i * plane_stride_bytes + x_byte_off;
                        for (ry, &(gy_lo, gy_hi, _)) in self.gy_runs.iter().enumerate() {
                            let mut acc_lo = self.row_lo[ry];
                            let mut acc_hi = self.row_hi[ry];
                            for y_i in gy_lo..gy_hi {
                                let off = z_byte + y_i * row_stride_bytes;
                                acc_lo |= load_u64_exact(measured, off);
                                acc_hi |= load_u64_exact(measured, off + 8);
                            }
                            self.row_lo[ry] = acc_lo;
                            self.row_hi[ry] = acc_hi;
                        }
                    }
                } else {
                    for z_i in gz_lo..gz_hi {
                        let z_bit = z_i * plane_scan + gx0;
                        for (ry, &(gy_lo, gy_hi, _)) in self.gy_runs.iter().enumerate() {
                            let mut acc_lo = self.row_lo[ry];
                            let mut acc_hi = self.row_hi[ry];
                            for y_i in gy_lo..gy_hi {
                                let bit = z_bit + y_i * sx;
                                let off = bit >> 3;
                                let rsh = (bit & 7) as u32;
                                let r0 = load_u64_exact(measured, off);
                                let r1 = load_u64_exact(measured, off + 8);
                                if rsh == 0 {
                                    acc_lo |= r0;
                                    acc_hi |= r1;
                                } else {
                                    acc_lo |= (r0 >> rsh) | (r1 << (64 - rsh));
                                    acc_hi |= r1 >> rsh;
                                }
                            }
                            self.row_lo[ry] = acc_lo;
                            self.row_hi[ry] = acc_hi;
                        }
                    }
                }
                for (ry, &(_, _, iy)) in self.gy_runs.iter().enumerate() {
                    let raw_lo = self.row_lo[ry];
                    let raw_hi = self.row_hi[ry];
                    if (raw_lo | raw_hi) == 0 {
                        continue;
                    }
                    let (mut w0, mut w1) = if byte_stride_rows {
                        let lo = if shift == 0 {
                            raw_lo
                        } else {
                            (raw_lo >> shift) | (raw_hi << (64 - shift))
                        } & lo_mask;
                        let hi = (raw_hi >> shift) & hi_mask;
                        (lo, hi)
                    } else {
                        (raw_lo & lo_mask, raw_hi & hi_mask)
                    };
                    if pair_2to1 {
                        w0 = (w0 | (w0 >> 1)) & PAIR_MASK_64;
                        w1 = (w1 | (w1 >> 1)) & PAIR_MASK_64;
                    }
                    let row_esdf = (iy as usize) * nx;
                    while w0 != 0 {
                        let b = w0.trailing_zeros() as usize;
                        w0 &= w0 - 1;
                        let ix = self.gx_to_ix[b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                    while w1 != 0 {
                        let b = w1.trailing_zeros() as usize;
                        w1 &= w1 - 1;
                        let ix = self.gx_to_ix[64 + b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                }
            }
            return hits;
        }

        let full_chunks = width >> 6;
        let tail_bits = width & 63;
        let tail_mask = if tail_bits > 0 {
            (1u64 << tail_bits) - 1
        } else {
            0
        };
        let total_chunks = full_chunks + usize::from(tail_bits > 0);

        let needed = self.gy_runs.len() * total_chunks;
        self.chunk_buf.resize(needed, 0u64);

        // General fallback: Z-outer, Y-middle, chunk-inner sequential scan.
        for r_idx in 0..self.gz_runs.len() {
            let (gz_lo, gz_hi, z_mask) = self.gz_runs[r_idx];
            self.chunk_buf[..needed].fill(0);
            for z_i in gz_lo..gz_hi {
                let z_base = z_i * plane_scan + gx0;
                for (ry, &(gy_lo, gy_hi, _)) in self.gy_runs.iter().enumerate() {
                    let dst_row = ry * total_chunks;
                    for y_i in gy_lo..gy_hi {
                        let y_base = z_base + y_i * sx;
                        for chunk in 0..total_chunks {
                            self.chunk_buf[dst_row + chunk] |=
                                load_bits_u64(measured, y_base + (chunk << 6));
                        }
                    }
                }
            }
            for (ry, &(_, _, iy)) in self.gy_runs.iter().enumerate() {
                let row_esdf = (iy as usize) * nx;
                let src_row = ry * total_chunks;
                for chunk in 0..total_chunks {
                    let mut word = self.chunk_buf[src_row + chunk];
                    if chunk == full_chunks {
                        word &= tail_mask;
                    }
                    if word == 0 {
                        continue;
                    }
                    if pair_2to1 {
                        word = (word | (word >> 1)) & 0x5555_5555_5555_5555;
                    }
                    let bit_delta = chunk << 6;
                    while word != 0 {
                        let b = word.trailing_zeros() as usize;
                        word &= word - 1;
                        let ix = self.gx_to_ix[bit_delta + b];
                        if ix != u16::MAX {
                            self.col_occ[row_esdf + ix as usize] |= z_mask;
                            hits += 1;
                        }
                    }
                }
            }
        }
        hits
    }

    #[allow(clippy::too_many_arguments)]
    fn stamp_inflated_fallback(
        &mut self,
        inflated: &[u8],
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
        active_z_mask: u32,
    ) -> usize {
        let res_f64 = self.res as f64;
        let inv_scan = 1.0 / scan_res;
        let plane_scan = sx * sy;
        let sx_f = sx as f64;
        let sy_f = sy as f64;
        let sz_f = sz as f64;

        // Precompute ESDF -> scan X/Y indices once (zero floor() calls inside the inner loop).
        let mut ix_to_gx = [u16::MAX; 128];
        let mut iy_to_gy = [u16::MAX; 128];
        let mut any_x = false;
        for ix in 0..self.nx {
            let d = (self.origin_grid[0] + (ix as f64 + 0.5) * res_f64 - aabb_min[0]) * inv_scan;
            if d >= 0.0 && d < sx_f {
                ix_to_gx[ix] = d as u16;
                any_x = true;
            }
        }
        let mut any_y = false;
        for iy in 0..self.ny {
            let d = (self.origin_grid[1] + (iy as f64 + 0.5) * res_f64 - aabb_min[1]) * inv_scan;
            if d >= 0.0 && d < sy_f {
                iy_to_gy[iy] = d as u16;
                any_y = true;
            }
        }
        if !any_x || !any_y {
            return 0;
        }

        let mut hits = 0usize;
        let mut m = active_z_mask;
        while m != 0 {
            let iz = m.trailing_zeros() as usize;
            m &= m - 1;
            let dz = (self.origin_grid[2] + (iz as f64 + 0.5) * res_f64 - aabb_min[2]) * inv_scan;
            if !(dz >= 0.0 && dz < sz_f) {
                continue;
            }
            let z_base = (dz as usize) * plane_scan;
            let z_bit = 1u32 << iz;
            for iy in 0..self.ny {
                let gy = iy_to_gy[iy];
                if gy == u16::MAX {
                    continue;
                }
                let row_scan = z_base + (gy as usize) * sx;
                let row_esdf = iy * self.nx;
                for ix in 0..self.nx {
                    let gx = ix_to_gx[ix];
                    if gx == u16::MAX {
                        continue;
                    }
                    let lin = row_scan + gx as usize;
                    if (inflated[lin >> 3] & (1u8 << (lin & 7))) != 0 {
                        self.col_occ[row_esdf + ix] |= z_bit;
                        hits += 1;
                    }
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
        pad_xy: f64,
        active_z_mask: u32,
    ) -> bool {
        let res_f64 = self.res as f64;
        let inv = 1.0 / res_f64;
        let mut stamped = false;
        for b in boxes {
            let ix0 = (((b.min[0] - pad_xy - self.origin_grid[0]) * inv).floor() as isize)
                .clamp(0, self.nx as isize);
            let ix1 = (((b.max[0] + pad_xy - self.origin_grid[0]) * inv).ceil() as isize)
                .clamp(0, self.nx as isize);
            let iy0 = (((b.min[1] - pad_xy - self.origin_grid[1]) * inv).floor() as isize)
                .clamp(0, self.ny as isize);
            let iy1 = (((b.max[1] + pad_xy - self.origin_grid[1]) * inv).ceil() as isize)
                .clamp(0, self.ny as isize);
            if ix0 >= ix1 || iy0 >= iy1 {
                continue;
            }
            let mut z_mask = 0u32;
            let mut m = active_z_mask;
            while m != 0 {
                let iz = m.trailing_zeros() as usize;
                m &= m - 1;
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
                if z_esdf + clearance_above >= b.min[2] && z_esdf - clearance_below <= b.max[2] {
                    z_mask |= 1u32 << iz;
                }
            }
            if z_mask == 0 {
                continue;
            }
            for iy in (iy0 as usize)..(iy1 as usize) {
                let row = iy * self.nx;
                for ix in (ix0 as usize)..(ix1 as usize) {
                    self.col_occ[row + ix] |= z_mask;
                }
            }
            stamped = true;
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
        active_mask: u32,
        new_lo: usize,
        new_hi: usize,
        surface_offset_m: f32,
    ) {
        self.ensure_sqrt_lut(surface_offset_m);
        let nx = self.nx;
        let ny = self.ny;
        let plane = nx * ny;
        let max_d = self.max_dist_m;
        let inf_d = (nx as u16) + 1;

        let mut any_occ_mask = 0u32;
        let mut changed_adj_mask = 0u32;
        let mut layer_hash = [0u64; 32];
        let hash_dedup = active_mask.count_ones() >= 3 || self.solved_mask != 0;
        if hash_dedup {
            for (idx, &c) in self.col_occ.iter().enumerate() {
                if c != 0 {
                    any_occ_mask |= c;
                    changed_adj_mask |= c ^ (c >> 1);
                    let h = (idx as u64)
                        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
                        .rotate_left(17)
                        ^ 0x517C_C1B7_2722_0A95;
                    let mut m = c;
                    while m != 0 {
                        let iz = m.trailing_zeros() as usize;
                        m &= m - 1;
                        layer_hash[iz] ^= h;
                    }
                }
            }
        } else {
            for &c in &self.col_occ {
                any_occ_mask |= c;
                changed_adj_mask |= c ^ (c >> 1);
            }
        }

        // Seed deduplication list with already-solved non-empty layers on incremental expansion.
        let mut solved_layers = [0usize; 32];
        let mut solved_count = 0usize;
        let mut prev_m = self.solved_mask & !active_mask & any_occ_mask;
        while prev_m != 0 {
            let iz = prev_m.trailing_zeros() as usize;
            prev_m &= prev_m - 1;
            solved_layers[solved_count] = iz;
            solved_count += 1;
        }

        // Partition active Z layers into empty, duplicate copies, and unique layers to solve.
        let mut unique_mask = 0u32;
        let mut unique_count = 0usize;
        let mut empty_mask = 0u32;
        let mut copies = [(0u8, 0u8); 32];
        let mut copy_count = 0usize;

        let mut todo = active_mask;
        let mut available_mask = self.solved_mask;
        while todo != 0 {
            let iz = todo.trailing_zeros() as usize;
            todo &= todo - 1;
            let z_bit = 1u32 << iz;

            if iz > 0
                && (available_mask & (1u32 << (iz - 1))) != 0
                && (changed_adj_mask & (1u32 << (iz - 1))) == 0
            {
                copies[copy_count] = (iz as u8, (iz - 1) as u8);
                copy_count += 1;
                available_mask |= z_bit;
                continue;
            }
            if (any_occ_mask & z_bit) == 0 {
                empty_mask |= z_bit;
                available_mask |= z_bit;
                continue;
            }
            // Exact non-adjacent layer deduplication (e.g., identical walls above/below an overhang);
            // filter via 1-pass per-layer hash and verify bit-for-bit only on hash hit.
            let mut matched_prev = None;
            let h_iz = layer_hash[iz];
            for &prev_iz in &solved_layers[..solved_count] {
                if hash_dedup && layer_hash[prev_iz] != h_iz {
                    continue;
                }
                let mut identical = true;
                for &c in &self.col_occ {
                    if (((c >> iz) ^ (c >> prev_iz)) & 1) != 0 {
                        identical = false;
                        break;
                    }
                }
                if identical {
                    matched_prev = Some(prev_iz);
                    break;
                }
            }
            if let Some(prev_iz) = matched_prev {
                copies[copy_count] = (iz as u8, prev_iz as u8);
                copy_count += 1;
                available_mask |= z_bit;
                continue;
            }
            solved_layers[solved_count] = iz;
            solved_count += 1;
            unique_mask |= z_bit;
            unique_count += 1;
            available_mask |= z_bit;
        }

        let solve_one_layer = |iz: usize,
                               col_occ: &[u32],
                               inv_2d: &[f32; 129],
                               sqrt_lut: &[f32],
                               row_dist: &mut [u16],
                               plane_sq: &mut [u16],
                               edt_v: &mut [u16],
                               edt_z: &mut [f32],
                               dist_slice: &mut [f32]| {
            let z_bit = 1u32 << iz;
            // Pass 1: exact 1D binary distance along X rows, stored transposed as u16 squared
            // distances in `plane_sq` (6 KB for 56x56 -> stays hot in L1 cache).
            for iy in 0..ny {
                let row = iy * nx;
                let mut d = inf_d;
                for ix in 0..nx {
                    if (col_occ[row + ix] & z_bit) != 0 {
                        d = 0;
                    } else if d < inf_d {
                        d += 1;
                    }
                    row_dist[ix] = d;
                }
                if d == inf_d {
                    for ix in 0..nx {
                        plane_sq[ix * ny + iy] = INF_SQ_U16;
                    }
                    continue;
                }
                let mut d_back = inf_d;
                for ix in (0..nx).rev() {
                    let rf = row_dist[ix];
                    if rf == 0 {
                        d_back = 0;
                    } else if d_back < inf_d {
                        d_back += 1;
                    }
                    let df = rf.min(d_back);
                    plane_sq[ix * ny + iy] = df * df;
                }
            }

            // Pass 2: exact 1D squared EDT along contiguous transposed Y columns,
            // writing final meters directly through `sqrt_lut` (zero division, zero sqrt),
            // skipping identical adjacent columns (common along straight walls/corridors).
            for ix in 0..nx {
                let col = ix * ny;
                if ix > 0 && plane_sq[col..col + ny] == plane_sq[(col - ny)..col] {
                    let mut dst = ix;
                    let mut src = ix - 1;
                    for _ in 0..ny {
                        dist_slice[dst] = dist_slice[src];
                        dst += nx;
                        src += nx;
                    }
                    continue;
                }
                edt_1d_u16_to_dist(
                    &plane_sq[col..col + ny],
                    &mut edt_v[..ny],
                    &mut edt_z[..=ny],
                    inv_2d,
                    sqrt_lut,
                    max_d,
                    dist_slice,
                    ix,
                    nx,
                );
            }
        };

        if unique_count >= 4 && worker_pool::worker_threads() > 1 {
            let col_occ = &self.col_occ;
            let inv_2d = &self.inv_2d;
            let sqrt_lut = &self.sqrt_lut;
            let nz_active_span = self.nz;
            worker_pool::parallel_for_chunks_mut(
                &mut self.dist[..nz_active_span * plane],
                plane,
                2,
                |iz_start, dist_sub| {
                    let count = dist_sub.len() / plane;
                    let chunk_mask = (((1u64 << count) - 1) << iz_start) as u32;
                    if (unique_mask & chunk_mask) == 0 && (empty_mask & chunk_mask) == 0 {
                        return;
                    }
                    let mut row_dist_buf = [0u16; 128];
                    let mut edt_v_buf = [0u16; 128];
                    let mut edt_z_buf = [0.0f32; 129];
                    let mut plane_stack = [0u16; 4096];
                    let mut plane_heap = if plane > 4096 {
                        vec![0u16; plane]
                    } else {
                        Vec::new()
                    };
                    let plane_sq: &mut [u16] = if plane <= 4096 {
                        &mut plane_stack[..plane]
                    } else {
                        &mut plane_heap
                    };
                    let row_dist = &mut row_dist_buf[..nx];
                    let edt_v = &mut edt_v_buf[..ny];
                    let edt_z = &mut edt_z_buf[..=ny];
                    for off in 0..count {
                        let iz = iz_start + off;
                        let z_bit = 1u32 << iz;
                        let dist_slice = &mut dist_sub[off * plane..(off + 1) * plane];
                        if (empty_mask & z_bit) != 0 {
                            dist_slice.fill(max_d);
                        } else if (unique_mask & z_bit) != 0 {
                            solve_one_layer(
                                iz,
                                col_occ,
                                inv_2d,
                                sqrt_lut,
                                row_dist,
                                plane_sq,
                                edt_v,
                                edt_z,
                                dist_slice,
                            );
                        }
                    }
                },
            );
        } else {
            let mut em = empty_mask;
            while em != 0 {
                let iz = em.trailing_zeros() as usize;
                em &= em - 1;
                let out_base = iz * plane;
                self.dist[out_base..out_base + plane].fill(max_d);
            }
            let mut um = unique_mask;
            while um != 0 {
                let iz = um.trailing_zeros() as usize;
                um &= um - 1;
                let out_base = iz * plane;
                solve_one_layer(
                    iz,
                    &self.col_occ,
                    &self.inv_2d,
                    &self.sqrt_lut,
                    &mut self.row_dist,
                    &mut self.plane_sq,
                    &mut self.edt_v,
                    &mut self.edt_z,
                    &mut self.dist[out_base..out_base + plane],
                );
            }
        }

        // Propagate canonical layer distances to deduplicated copies in ascending Z order.
        for &(dst_iz, src_iz) in &copies[..copy_count] {
            let src_base = (src_iz as usize) * plane;
            let dst_base = (dst_iz as usize) * plane;
            self.dist
                .copy_within(src_base..src_base + plane, dst_base);
        }

        self.solved_mask |= active_mask;
        self.solved_z_lo = new_lo;
        self.solved_z_hi = new_hi;
        self.same_as_next_z_mask =
            (self.solved_mask & (self.solved_mask >> 1)) & !changed_adj_mask;
    }

    #[inline(always)]
    fn to_grid_point(&self, p: [f64; 3]) -> [f64; 3] {
        if self.gfp_identity {
            return p;
        }
        [
            self.gfp_trans[0] + self.gfp_cos * p[0] - self.gfp_sin * p[1],
            self.gfp_trans[1] + self.gfp_sin * p[0] + self.gfp_cos * p[1],
            self.gfp_trans[2] + p[2],
        ]
    }

    #[inline(always)]
    fn z_interp_params(&self, gz: f64) -> (usize, usize, f32) {
        let fz = ((gz - self.origin_center[2]) as f32) * self.inv_res;
        let lo = self.solved_z_lo;
        let hi = self.solved_z_hi;
        let cz = fz.clamp(lo as f32, hi as f32);
        let z0 = (cz as usize).clamp(lo, hi);
        let z1 = (z0 + 1).min(hi);
        let plane = self.nx * self.ny;
        // Exact bilinear fast-path whenever adjacent layers are bit-identical (typical vertical walls).
        if z0 == z1 || (self.same_as_next_z_mask & (1u32 << z0)) != 0 {
            return (z0 * plane, z0 * plane, 0.0);
        }
        let tz = cz - z0 as f32;
        (z0 * plane, z1 * plane, tz)
    }

    /// Precompute the ESDF vertical slice parameters once per tick for flat-floor rollouts.
    #[inline(always)]
    pub fn z_slice(&self, z_planning: f64) -> EsdfZSlice {
        let gz = if self.gfp_identity {
            z_planning
        } else {
            self.gfp_trans[2] + z_planning
        };
        let out_of_band = !self.gz_in_solved_band(gz);
        let (z0_base, z1_base, tz) = self.z_interp_params(gz);
        EsdfZSlice {
            z0_base,
            z1_base,
            tz,
            out_of_band,
        }
    }

    /// Return a zero-branch single-plane 2D bilinear view centered on `start_pos` when the grid
    /// frame equals the planning frame and the active Z slice needs no vertical interpolation.
    #[inline]
    pub fn flat_plane(&self, start_pos: [f64; 3]) -> Option<EsdfFlatPlane<'_>> {
        if !self.valid || !self.gfp_identity || !self.gz_in_solved_band(start_pos[2]) {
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
        let cx = fx.clamp(0.0, self.max_x_f32);
        let cy = fy.clamp(0.0, self.max_y_f32);

        let nx = self.nx;
        let x0 = (cx as usize).min(nx - 2);
        let y0 = (cy as usize).min(self.ny - 2);
        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;

        // Single slice subrange lets LLVM elide all 4 per-element bounds checks safely.
        let r00 = z0_base + y0 * nx + x0;
        let s0 = &self.dist[r00..r00 + nx + 2];
        let a0 = s0[0] + tx * (s0[1] - s0[0]);
        let a1 = s0[nx] + tx * (s0[nx + 1] - s0[nx]);
        let c0 = a0 + ty * (a1 - a0);

        if z0_base == z1_base || tz <= 1e-5 {
            return c0.max(0.0);
        }
        let r00_1 = z1_base + y0 * nx + x0;
        let s1 = &self.dist[r00_1..r00_1 + nx + 2];
        let b0 = s1[0] + tx * (s1[1] - s1[0]);
        let b1 = s1[nx] + tx * (s1[nx + 1] - s1[nx]);
        let c1 = b0 + ty * (b1 - b0);
        // Horizontal-per-Z ESDF jumps discontinuously across rock-ledge tops and overhang bottoms;
        // cap linear Z interpolation by the nearest slice so an open adjacent slice (`max_dist_m`)
        // cannot average out a zero-distance obstacle inside the current slice and skip voxel checks.
        let lin = c0 + tz * (c1 - c0);
        let c_near = if tz < 0.5 { c0 } else { c1 };
        lin.min(c_near).max(0.0)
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
        let (gx, gy, gox, goy) = if self.gfp_identity {
            (x, y, ox, oy)
        } else {
            (
                self.gfp_trans[0] + self.gfp_cos * x - self.gfp_sin * y,
                self.gfp_trans[1] + self.gfp_sin * x + self.gfp_cos * y,
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let df = self.distance_grid_xy(gx + gox, gy + goy, zs.z0_base, zs.z1_base, zs.tz);
        let dr = self.distance_grid_xy(gx - gox, gy - goy, zs.z0_base, zs.z1_base, zs.tz);
        df.min(dr)
    }

    /// Fast flat-floor single-point distance using precomputed `EsdfZSlice`.
    #[inline(always)]
    pub fn distance_flat(&self, x: f64, y: f64, zs: EsdfZSlice) -> f32 {
        if zs.out_of_band {
            return self.out_of_band_dist_m;
        }
        let (gx, gy) = if self.gfp_identity {
            (x, y)
        } else {
            (
                self.gfp_trans[0] + self.gfp_cos * x - self.gfp_sin * y,
                self.gfp_trans[1] + self.gfp_sin * x + self.gfp_cos * y,
            )
        };
        self.distance_grid_xy(gx, gy, zs.z0_base, zs.z1_base, zs.tz)
    }

    /// Trilinearly interpolated distance in meters from `p` (planning frame) to
    /// the nearest 3D obstacle surface within `[p.z - clearance_below, p.z + clearance_above]`.
    #[inline]
    pub fn distance_m(&self, p: [f64; 3]) -> f32 {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(p);
        if !self.gz_in_solved_band(gp[2]) {
            return self.out_of_band_dist_m;
        }
        let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
        self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz)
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
        self.twin_cylinder_distance_sincos(center, c, s, cylinder_offset)
    }

    #[inline]
    pub fn twin_cylinder_distance_sincos(
        &self,
        center: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        cylinder_offset: f64,
    ) -> f32 {
        if !self.valid
            || !center[0].is_finite()
            || !center[1].is_finite()
            || !center[2].is_finite()
        {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(center);
        if !self.gz_in_solved_band(gp[2]) {
            return self.out_of_band_dist_m;
        }
        let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
        if cylinder_offset <= 1e-6 {
            return self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz);
        }
        let ox = cylinder_offset * cos_yaw;
        let oy = cylinder_offset * sin_yaw;
        let (gox, goy) = if self.gfp_identity {
            (ox, oy)
        } else {
            (
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let df = self.distance_grid_xy(gp[0] + gox, gp[1] + goy, z0_base, z1_base, tz);
        let dr = self.distance_grid_xy(gp[0] - gox, gp[1] - goy, z0_base, z1_base, tz);
        df.min(dr)
    }

    /// Twin-cylinder ESDF distance with front/rear vertical pitch offset `+-z_half_delta`
    /// for sloped ramps and stairs (`z_half_delta == 0.0` reuses the fast flat path).
    #[inline]
    pub fn twin_cylinder_distance_pitched(
        &self,
        center: [f64; 3],
        cos_yaw: f64,
        sin_yaw: f64,
        cylinder_offset: f64,
        z_half_delta: f64,
    ) -> f32 {
        if z_half_delta.abs() <= 1e-4 {
            return self.twin_cylinder_distance_sincos(center, cos_yaw, sin_yaw, cylinder_offset);
        }
        if !self.valid
            || !center[0].is_finite()
            || !center[1].is_finite()
            || !center[2].is_finite()
        {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(center);
        if cylinder_offset <= 1e-6 {
            if !self.gz_in_solved_band(gp[2]) {
                return self.out_of_band_dist_m;
            }
            let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
            return self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz);
        }
        let ox = cylinder_offset * cos_yaw;
        let oy = cylinder_offset * sin_yaw;
        let (gox, goy) = if self.gfp_identity {
            (ox, oy)
        } else {
            (
                self.gfp_cos * ox - self.gfp_sin * oy,
                self.gfp_sin * ox + self.gfp_cos * oy,
            )
        };
        let fz = gp[2] + z_half_delta;
        let rz = gp[2] - z_half_delta;
        let df = if self.gz_in_solved_band(fz) {
            let (fz0, fz1, ftz) = self.z_interp_params(fz);
            self.distance_grid_xy(gp[0] + gox, gp[1] + goy, fz0, fz1, ftz)
        } else {
            self.out_of_band_dist_m
        };
        let dr = if self.gz_in_solved_band(rz) {
            let (rz0, rz1, rtz) = self.z_interp_params(rz);
            self.distance_grid_xy(gp[0] - gox, gp[1] - goy, rz0, rz1, rtz)
        } else {
            self.out_of_band_dist_m
        };
        df.min(dr)
    }

    /// 4-wide SoA pitched twin-cylinder ESDF lookup for SIMD-vectorized 3D stair/ramp rollouts.
    /// Mathematically identical to calling `twin_cylinder_distance_pitched` 4 times.
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    pub fn twin_cylinder_distance_pitched_4(
        &self,
        x: [f64; 4],
        y: [f64; 4],
        z: [f64; 4],
        ox: [f64; 4],
        oy: [f64; 4],
        z_half_delta: [f64; 4],
    ) -> [f32; 4] {
        if !self.valid {
            return [self.max_dist_m; 4];
        }
        if !self.gfp_identity {
            let mut out = [self.max_dist_m; 4];
            for i in 0..4 {
                let gp = self.to_grid_point([x[i], y[i], z[i]]);
                let gox = self.gfp_cos * ox[i] - self.gfp_sin * oy[i];
                let goy = self.gfp_sin * ox[i] + self.gfp_cos * oy[i];
                let fz = gp[2] + z_half_delta[i];
                let rz = gp[2] - z_half_delta[i];
                let df = if self.gz_in_solved_band(fz) {
                    let (z0, z1, tz) = self.z_interp_params(fz);
                    self.distance_grid_xy(gp[0] + gox, gp[1] + goy, z0, z1, tz)
                } else {
                    self.out_of_band_dist_m
                };
                let dr = if self.gz_in_solved_band(rz) {
                    let (z0, z1, tz) = self.z_interp_params(rz);
                    self.distance_grid_xy(gp[0] - gox, gp[1] - goy, z0, z1, tz)
                } else {
                    self.out_of_band_dist_m
                };
                out[i] = df.min(dr);
            }
            return out;
        }
        let inv_res = self.inv_res;
        let orig_x = self.origin_center[0];
        let orig_y = self.origin_center[1];
        let orig_z = self.origin_center[2];
        let max_x_f32 = self.max_x_f32;
        let max_y_f32 = self.max_y_f32;
        let max_x_oob = max_x_f32 + 1.0;
        let max_y_oob = max_y_f32 + 1.0;
        let nx = self.nx;
        let max_x_idx = nx - 2;
        let max_y_idx = self.ny - 2;
        let plane = nx * self.ny;
        let lo = self.solved_z_lo;
        let hi = self.solved_z_hi;
        let lo_f = lo as f32;
        let hi_f = hi as f32;
        let same_mask = self.same_as_next_z_mask;
        let dist = &self.dist;
        let max_d = self.max_dist_m;
        let oob_d = self.out_of_band_dist_m;

        let eval_4 = |px: [f64; 4], py: [f64; 4], pz: [f64; 4]| -> [f32; 4] {
            let mut out = [max_d; 4];
            let lo_band = lo_f - 0.5;
            let hi_band = hi_f + 0.5;
            for i in 0..4 {
                let fz = ((pz[i] - orig_z) as f32) * inv_res;
                if fz < lo_band || fz > hi_band {
                    out[i] = oob_d;
                    continue;
                }
                let fx = ((px[i] - orig_x) as f32) * inv_res;
                let fy = ((py[i] - orig_y) as f32) * inv_res;
                if fx < -1.0 || fy < -1.0 || fx > max_x_oob || fy > max_y_oob {
                    continue;
                }
                let cx = fx.clamp(0.0, max_x_f32);
                let cy = fy.clamp(0.0, max_y_f32);
                let x0 = (cx as usize).min(max_x_idx);
                let y0 = (cy as usize).min(max_y_idx);
                let tx = cx - x0 as f32;
                let ty = cy - y0 as f32;

                let cz = fz.clamp(lo_f, hi_f);
                let z0 = (cz as usize).clamp(lo, hi);
                let z1 = (z0 + 1).min(hi);
                let r00 = z0 * plane + y0 * nx + x0;
                let s0 = &dist[r00..r00 + nx + 2];
                let a0 = s0[0] + tx * (s0[1] - s0[0]);
                let a1 = s0[nx] + tx * (s0[nx + 1] - s0[nx]);
                let c0 = a0 + ty * (a1 - a0);
                if z0 == z1 || (same_mask & (1u32 << z0)) != 0 {
                    out[i] = c0.max(0.0);
                    continue;
                }
                let tz = cz - z0 as f32;
                if tz <= 1e-5 {
                    out[i] = c0.max(0.0);
                    continue;
                }
                let r00_1 = z1 * plane + y0 * nx + x0;
                let s1 = &dist[r00_1..r00_1 + nx + 2];
                let b0 = s1[0] + tx * (s1[1] - s1[0]);
                let b1 = s1[nx] + tx * (s1[nx + 1] - s1[nx]);
                let c1 = b0 + ty * (b1 - b0);
                let lin = c0 + tz * (c1 - c0);
                let c_near = if tz < 0.5 { c0 } else { c1 };
                out[i] = lin.min(c_near).max(0.0);
            }
            out
        };

        let mut fx = [0.0; 4];
        let mut fy = [0.0; 4];
        let mut fz = [0.0; 4];
        let mut rx = [0.0; 4];
        let mut ry = [0.0; 4];
        let mut rz = [0.0; 4];
        for i in 0..4 {
            fx[i] = x[i] + ox[i];
            fy[i] = y[i] + oy[i];
            fz[i] = z[i] + z_half_delta[i];
            rx[i] = x[i] - ox[i];
            ry[i] = y[i] - oy[i];
            rz[i] = z[i] - z_half_delta[i];
        }
        let df = eval_4(fx, fy, fz);
        let dr = eval_4(rx, ry, rz);
        [
            df[0].min(dr[0]),
            df[1].min(dr[1]),
            df[2].min(dr[2]),
            df[3].min(dr[3]),
        ]
    }
}

/// Exact O(n) 1D integer-squared Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012)
/// writing meters directly into a column of `dist_slice` via precomputed reciprocal & sqrt tables.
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
    if n == 0 {
        return;
    }
    let mut k = 0usize;
    let mut has_finite = f[0] < INF_SQ_U16;
    v[0] = 0;
    z[0] = f32::NEG_INFINITY;
    z[1] = f32::INFINITY;

    for q in 1..n {
        let fq = f[q];
        if fq == INF_SQ_U16 {
            continue;
        }
        if !has_finite {
            has_finite = true;
            v[0] = q as u16;
            z[0] = f32::NEG_INFINITY;
            z[1] = f32::INFINITY;
            k = 0;
            continue;
        }
        let q_num = (fq as i32) + ((q * q) as i32);
        loop {
            let vk = v[k] as usize;
            let fvk = f[vk];
            let s = ((q_num - ((fvk as i32) + ((vk * vk) as i32))) as f32) * inv_2d[q - vk];
            if s <= z[k] {
                if k == 0 {
                    v[0] = q as u16;
                    z[0] = f32::NEG_INFINITY;
                    z[1] = f32::INFINITY;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q as u16;
                z[k] = s;
                z[k + 1] = f32::INFINITY;
                break;
            }
        }
    }

    if !has_finite {
        let mut idx = ix;
        for _ in 0..n {
            dist_slice[idx] = max_d;
            idx += stride;
        }
        return;
    }

    let max_lut = sqrt_lut.len() - 1;
    let mut idx = ix;
    if k == 0 {
        let vk = v[0] as usize;
        let fvk = f[vk] as usize;
        for q in 0..n {
            let diff = q.abs_diff(vk);
            let sq = fvk + diff * diff;
            dist_slice[idx] = sqrt_lut[sq.min(max_lut)];
            idx += stride;
        }
        return;
    }

    let mut cur = 0usize;
    for q in 0..n {
        let qf = q as f32;
        while z[cur + 1] < qf {
            cur += 1;
        }
        let vk = v[cur] as usize;
        let diff = q.abs_diff(vk);
        let sq = (f[vk] as usize) + diff * diff;
        dist_slice[idx] = sqrt_lut[sq.min(max_lut)];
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
            configured_resolution: res,
            cylinder_offset: 0.15,
            cylinder_radius: 0.28,
            clearance_below: 0.20,
            clearance_above: 0.80,
            heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.45],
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
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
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
        let (d_origin, gx, gy) = fp.distance_and_grad_local(0.0, 0.0);
        assert!(
            (d_origin - 0.98).abs() <= 0.12,
            "origin distance should reflect overhang ~1.0m, not floor: got {d_origin}"
        );
        assert!(
            gx > 0.7,
            "gradient at origin should point +x away from overhang at x=-1: ({gx}, {gy})"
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
        assert!(!esdf.update_if_needed(&view, [0.10, 0.0, 0.45], 1, 1));
        assert_eq!(esdf.rebuild_count(), 1);
        assert!(esdf.update_if_needed(&view, [0.35, 0.0, 0.45], 1, 1));
        assert_eq!(esdf.rebuild_count(), 2);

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
        assert!(esdf.contains_z(0.35) && esdf.contains_z(0.55));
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
        assert!(esdf.contains_z(0.45));
        assert!(!esdf.contains_z(1.85));
        // Lower-floor wall is detected inside solved band.
        assert!(esdf.distance_m([0.025, 0.025, 0.45]) <= 0.06);
        // Out-of-band query above solved band must neither clone 0.0 wall nor return max_dist_m.
        let d_out = esdf.distance_m([0.025, 0.025, 1.85]);
        assert!(d_out > 0.20 && d_out < 0.42, "expected neutral out-of-band dist, got {d_out}");

        // Full 32-slice rebuild covers z in [-1.5, +1.5] relative to center without overflow.
        esdf.rebuild(&view, [0.0, 0.0, 1.80], 2, 0);
        assert!(esdf.contains_z(0.35));
        assert!(esdf.contains_z(3.25));

        // At half the default resolution, 32 slices span only 1.60 m. The
        // default lower offset must not put the robot above the last slice.
        let mut fine = LocalEsdf3d::new(LocalEsdf3dConfig {
            resolution_m: 0.05,
            ..Default::default()
        });
        let center = [0.0, 0.0, 0.45];
        assert!(fine.update_if_needed(&view, center, 3, 0));
        assert!(fine.contains_z(center[2]));
        assert!(fine.distance_m([0.025, 0.025, 0.45]) <= 0.06);
        assert!(!fine.update_if_needed(&view, center, 3, 0));
    }

    // Cache invalidates on grid_from_planning transform or collision_valid change at same generation.
    #[test]
    fn cache_invalidates_on_gfp_and_collision_valid() {
        let (sx, sy, sz) = (40usize, 40usize, 20usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
        let meas = vec![0u8; bytes];
        let inf = vec![0u8; bytes];
        let bits = ScanBitmaps {
            inflated: &inf,
            measured: &meas,
        };
        let make_cfg = |tx: f64, yaw: f64, coll_valid: u8| LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: coll_valid,
            allow_boundary_departure: 1,
            configured_resolution: res,
            cylinder_offset: 0.15,
            cylinder_radius: 0.28,
            clearance_below: 0.20,
            clearance_above: 0.80,
            heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.45],
            prediction_age_s: 0.0,
            prediction_horizon_s: 1.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [-1.0, -1.0, 0.0],
            aabb_max: [1.0, 1.0, 1.0],
            grid_from_planning_translation: [tx, 0.0, 0.0],
            grid_from_planning_yaw: yaw,
            grid_from_planning_cos: yaw.cos(),
            grid_from_planning_sin: yaw.sin(),
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };

        let g0 = ScanGrid::from_parts(&make_cfg(0.0, 0.0, 1), Vec::new(), Vec::new());
        let mut esdf = LocalEsdf3d::default();
        assert!(esdf.update_if_needed(&g0.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert!(!esdf.update_if_needed(&g0.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_eq!(esdf.rebuild_count(), 1);

        // Translation change on same generation must trigger rebuild.
        let g_tx = ScanGrid::from_parts(&make_cfg(0.25, 0.0, 1), Vec::new(), Vec::new());
        assert!(esdf.update_if_needed(&g_tx.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_eq!(esdf.rebuild_count(), 2);

        // Yaw change on same generation must trigger rebuild.
        let g_yaw = ScanGrid::from_parts(&make_cfg(0.25, 0.30, 1), Vec::new(), Vec::new());
        assert!(esdf.update_if_needed(&g_yaw.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_eq!(esdf.rebuild_count(), 3);

        // collision_valid toggle on same generation must trigger rebuild.
        let g_cv = ScanGrid::from_parts(&make_cfg(0.25, 0.30, 0), Vec::new(), Vec::new());
        assert!(esdf.update_if_needed(&g_cv.view(bits), [0.0, 0.0, 0.45], 7, 1));
        assert_eq!(esdf.rebuild_count(), 4);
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
        assert!(
            !esdf.update_if_needed_for_z_range(&view, [0.0, 0.0, 1.70], 0.0, 3.40, 1, 0),
            "stationary multi-meter stair query must hit ESDF cache without rebuilding"
        );
        assert_eq!(esdf.rebuild_count(), 1);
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

    // Occupied voxel faces cross 0.0 cleanly without +res/2 bilinear overestimate, clamp >= 0.0,
    // and `inside_safe_xy` flags queries approaching the ESDF XY border.
    #[test]
    fn signed_face_zero_and_safe_xy() {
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
        let (d_out, gx, _) = fp.distance_and_grad_local(0.30, 0.0);
        assert!((d_out - 0.20).abs() < 0.015, "distance 0.20 m from face, got {d_out}");
        assert!(gx < -0.95, "outward gradient must point -x, got {gx}");
        assert!(fp.inside_safe_xy(0.5, 0.0, 0.30));
        assert!(!fp.inside_safe_xy(1.5, 0.0, 0.30));
        assert!(esdf.inside_safe_xy([0.5, 0.0, 0.45], 0.30));
        assert!(!esdf.inside_safe_xy([1.5, 0.0, 0.45], 0.30));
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
            configured_resolution: res,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.05,
            clearance_above: 0.35,
            heading_align_threshold_rad: 0.8,
            max_departure_yaw_rate_rad_s: 1.0,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.44],
            prediction_age_s: 0.0,
            prediction_horizon_s: 0.0,
            size_x: sx as i32,
            size_y: sy as i32,
            size_z: sz as i32,
            resolution: res,
            aabb_min: [-3.0, -3.0, -0.20],
            aabb_max: [3.0, 3.0, 1.40],
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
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
}
