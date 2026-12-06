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

mod query;
mod rebuild;
#[cfg(test)]
mod tests;

const INF_SQ_U16: u16 = u16::MAX;
const REBUILD_SHIFT_XY_M: f64 = 0.30;
const REBUILD_SHIFT_Z_M: f64 = 0.15;

#[derive(Clone, Copy, Debug)]
pub(crate) struct EsdfZSlice {
    pub(crate) z0_base: usize,
    pub(crate) z1_base: usize,
    pub(crate) tz: f32,
}

/// Zero-branch single-plane 2D bilinear ESDF view for flat-floor rollouts (when adjacent Z layers
/// are identical or `tz == 0`), pre-offset relative to `start_pos` for direct `f32` lookups.
#[derive(Clone, Copy)]
pub(crate) struct EsdfFlatPlane<'a> {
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
    #[inline(always)]
    pub(crate) fn distance_local(&self, rx: f32, ry: f32) -> f32 {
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
        a0 + ty * (a1 - a0)
    }

    #[inline(always)]
    pub(crate) fn twin_cylinder_local(&self, rx: f32, ry: f32, ox: f32, oy: f32) -> f32 {
        self.distance_local(rx + ox, ry + oy)
            .min(self.distance_local(rx - ox, ry - oy))
    }
}

#[inline(always)]
fn load_u64_exact(bytes: &[u8], byte_off: usize) -> u64 {
    let arr: [u8; 8] = bytes[byte_off..byte_off + 8].try_into().unwrap();
    u64::from_le_bytes(arr)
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
            size_z: 20,
            z_min_offset_m: -1.00,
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
    last_generation: u64,
    last_geofence_rev: u64,
    rebuild_count: u64,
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
            origin_grid: [0.0; 3],
            origin_center: [0.0; 3],
            window_center: [0.0; 3],
            gfp_trans: [0.0; 3],
            gfp_cos: 1.0,
            gfp_sin: 0.0,
            gfp_identity: true,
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
            last_generation: u64::MAX,
            last_geofence_rev: u64::MAX,
            rebuild_count: 0,
        }
    }

    pub fn invalidate(&mut self) {
        self.valid = false;
        self.solved_mask = 0;
        self.same_as_next_z_mask = 0;
        self.last_generation = u64::MAX;
        self.last_geofence_rev = u64::MAX;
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

    #[inline]
    pub fn rebuild_count(&self) -> u64 {
        self.rebuild_count
    }
}
