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

use crate::scan_grid::ScanGridView;

const EDT_INF: f32 = 1.0e12;
const REBUILD_SHIFT_XY_M: f64 = 0.30;
const REBUILD_SHIFT_Z_M: f64 = 0.15;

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
    z_min_offset_m: f32,
    max_dist_m: f32,
    /// Minimum corner of the ESDF window in `ScanGrid` coordinates.
    origin_grid: [f64; 3],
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
    /// Pre-allocated scratch for 1D EDT passes (zero per-update heap allocation).
    plane_sq: Vec<f32>,
    edt_out: Vec<f32>,
    edt_v: Vec<usize>,
    edt_z: Vec<f32>,
    row_dist: Vec<u16>,
    z_impact_masks: Vec<u32>,
    gx_to_ix: Vec<u16>,
    gy_to_iy: Vec<u16>,
    valid: bool,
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
        let max_dist_m = ((nx * nx + ny * ny) as f32).sqrt() * res;
        let total = nx * ny * nz;
        let plane = nx * ny;
        Self {
            res,
            inv_res: 1.0 / res,
            nx,
            ny,
            nz,
            z_min_offset_m: cfg.z_min_offset_m,
            max_dist_m,
            origin_grid: [0.0; 3],
            window_center: [0.0; 3],
            gfp_trans: [0.0; 3],
            gfp_cos: 1.0,
            gfp_sin: 0.0,
            gfp_identity: true,
            dist: vec![max_dist_m; total],
            col_occ: vec![0u32; plane],
            plane_sq: vec![EDT_INF; plane],
            edt_out: vec![EDT_INF; max_axis],
            edt_v: vec![0usize; max_axis],
            edt_z: vec![0.0_f32; max_axis + 1],
            row_dist: vec![0u16; nx],
            z_impact_masks: Vec::with_capacity(64),
            gx_to_ix: Vec::with_capacity(128),
            gy_to_iy: Vec::with_capacity(128),
            valid: false,
            last_generation: u64::MAX,
            last_geofence_rev: u64::MAX,
            rebuild_count: 0,
        }
    }

    pub fn invalidate(&mut self) {
        self.valid = false;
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

    /// Rebuild the 3D ESDF window only when map generation, geofence revision,
    /// or robot center moved beyond the sliding-window hysteresis threshold.
    pub fn update_if_needed(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) -> bool {
        if self.valid
            && self.last_generation == map_generation
            && self.last_geofence_rev == geofence_rev
            && (center_planning[0] - self.window_center[0])
                .hypot(center_planning[1] - self.window_center[1])
                < REBUILD_SHIFT_XY_M
            && (center_planning[2] - self.window_center[2]).abs() < REBUILD_SHIFT_Z_M
        {
            return false;
        }
        self.rebuild(view, center_planning, map_generation, geofence_rev);
        true
    }

    /// Unconditionally rebuild the 3D ESDF from `view` centered at `center_planning`.
    pub fn rebuild(
        &mut self,
        view: &ScanGridView<'_>,
        center_planning: [f64; 3],
        map_generation: u64,
        geofence_rev: u64,
    ) {
        let grid = view.grid;
        self.last_generation = map_generation;
        self.last_geofence_rev = geofence_rev;
        self.window_center = center_planning;

        let (gfp_t, gfp_c, gfp_s) = grid.grid_from_planning_transform();
        self.gfp_trans = gfp_t;
        self.gfp_cos = gfp_c;
        self.gfp_sin = gfp_s;
        self.gfp_identity = gfp_t == [0.0, 0.0, 0.0]
            && (gfp_c - 1.0).abs() <= 1e-12
            && gfp_s.abs() <= 1e-12;

        let center_grid = self.to_grid_point(center_planning);
        let res_f64 = self.res as f64;
        // Snap window origin onto multiples of `res` so stationary walls do not shimmer
        // across ESDF cell boundaries as the robot moves.
        self.origin_grid = [
            ((center_grid[0] - 0.5 * (self.nx as f64) * res_f64) / res_f64).floor() * res_f64,
            ((center_grid[1] - 0.5 * (self.ny as f64) * res_f64) / res_f64).floor() * res_f64,
            ((center_grid[2] + self.z_min_offset_m as f64) / res_f64).floor() * res_f64,
        ];

        self.col_occ.fill(0);

        let no_go = grid.no_go_boxes();
        let check_obs = grid.valid() && grid.check_obstacle() && grid.collision_valid();
        if !check_obs && no_go.is_empty() {
            self.dist.fill(self.max_dist_m);
            self.valid = true;
            self.rebuild_count += 1;
            return;
        }

        let (sx_i, sy_i, sz_i) = grid.dimensions();
        let scan_res = grid.resolution();
        let mut used_inflated_fallback = false;
        let mut any_occupied = false;

        if check_obs && sx_i > 0 && sy_i > 0 && sz_i > 0 && scan_res.is_finite() && scan_res > 0.0 {
            let sx = sx_i as usize;
            let sy = sy_i as usize;
            let sz = sz_i as usize;
            let aabb_min = grid.aabb_min();
            let clearance_below = grid.clearance_below().max(0.0);
            let clearance_above = grid.clearance_above().max(0.0);
            let half_scan = 0.5 * scan_res;
            let cell_count = grid.cell_count();
            let has_measured =
                !view.bits.measured.is_empty() && view.bits.measured.len() * 8 >= cell_count;

            let mut measured_hits = 0usize;
            if has_measured {
                measured_hits = self.stamp_measured_voxels(
                    view.bits.measured,
                    sx,
                    sy,
                    sz,
                    aabb_min,
                    scan_res,
                    half_scan,
                    clearance_below,
                    clearance_above,
                );
                if measured_hits > 0 {
                    any_occupied = true;
                }
            }

            // Fallback for synthetic grids that populate only the inflated bitmap.
            if measured_hits == 0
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
                );
                if inf_hits > 0 {
                    used_inflated_fallback = true;
                    any_occupied = true;
                }
            }
        }

        if !no_go.is_empty() {
            let clearance_below = grid.clearance_below().max(0.0);
            let clearance_above = grid.clearance_above().max(0.0);
            if self.stamp_no_go_boxes(no_go, clearance_below, clearance_above) {
                any_occupied = true;
            }
        }

        if !any_occupied {
            self.dist.fill(self.max_dist_m);
            self.valid = true;
            self.rebuild_count += 1;
            return;
        }

        let surface_offset_m = if used_inflated_fallback {
            -(grid.cylinder_radius().max(0.0) as f32)
        } else {
            (0.5 * scan_res.clamp(0.0, self.res as f64)) as f32
        };
        self.solve_all_layers(surface_offset_m);
        self.valid = true;
        self.rebuild_count += 1;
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
    ) -> usize {
        let res_f64 = self.res as f64;
        let win_min_x = self.origin_grid[0];
        let win_max_x = win_min_x + (self.nx as f64) * res_f64;
        let win_min_y = self.origin_grid[1];
        let win_max_y = win_min_y + (self.ny as f64) * res_f64;

        let gx0 = (((win_min_x - aabb_min[0]) / scan_res).floor() as isize).clamp(0, sx as isize);
        let gx1 = (((win_max_x - aabb_min[0]) / scan_res).ceil() as isize).clamp(0, sx as isize);
        let gy0 = (((win_min_y - aabb_min[1]) / scan_res).floor() as isize).clamp(0, sy as isize);
        let gy1 = (((win_max_y - aabb_min[1]) / scan_res).ceil() as isize).clamp(0, sy as isize);
        if gx0 >= gx1 || gy0 >= gy1 {
            return 0;
        }
        let gx0 = gx0 as usize;
        let gx1 = gx1 as usize;
        let gy0 = gy0 as usize;
        let gy1 = gy1 as usize;

        // Precompute which ESDF Z-layers each scan Z-slice impacts via the vertical body band.
        self.z_impact_masks.clear();
        self.z_impact_masks.resize(sz, 0u32);
        let mut gz_min = sz;
        let mut gz_max = 0usize;
        for gz in 0..sz {
            let z_obs = aabb_min[2] + (gz as f64 + 0.5) * scan_res;
            let mut mask = 0u32;
            for iz in 0..self.nz {
                let z_esdf = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
                if z_obs + half_scan >= z_esdf - clearance_below
                    && z_obs - half_scan <= z_esdf + clearance_above
                {
                    mask |= 1u32 << iz;
                }
            }
            if mask != 0 {
                self.z_impact_masks[gz] = mask;
                gz_min = gz_min.min(gz);
                gz_max = gz_max.max(gz + 1);
            }
        }
        if gz_min >= gz_max {
            return 0;
        }

        let plane_scan = sx * sy;
        let inv_esdf = 1.0 / res_f64;
        self.gx_to_ix.clear();
        self.gx_to_ix.reserve(gx1 - gx0);
        for gx in gx0..gx1 {
            let wx = aabb_min[0] + (gx as f64 + 0.5) * scan_res;
            let ix_f = ((wx - win_min_x) * inv_esdf).floor() as isize;
            let mapped = if ix_f >= 0 && ix_f < self.nx as isize {
                ix_f as u16
            } else {
                u16::MAX
            };
            self.gx_to_ix.push(mapped);
        }
        self.gy_to_iy.clear();
        self.gy_to_iy.reserve(gy1 - gy0);
        for gy in gy0..gy1 {
            let wy = aabb_min[1] + (gy as f64 + 0.5) * scan_res;
            let iy_f = ((wy - win_min_y) * inv_esdf).floor() as isize;
            let mapped = if iy_f >= 0 && iy_f < self.ny as isize {
                iy_f as u16
            } else {
                u16::MAX
            };
            self.gy_to_iy.push(mapped);
        }
        let mut hits = 0usize;

        for gz in gz_min..gz_max {
            let z_mask = self.z_impact_masks[gz];
            if z_mask == 0 {
                continue;
            }
            let z_base = gz * plane_scan;
            for gy in gy0..gy1 {
                let iy = self.gy_to_iy[gy - gy0];
                if iy == u16::MAX {
                    continue;
                }
                let row_esdf = (iy as usize) * self.nx;
                let row_scan = z_base + gy * sx;
                let bit_begin = row_scan + gx0;
                let bit_end = row_scan + gx1;
                let mut byte_idx = bit_begin >> 3;
                let last_byte = (bit_end - 1) >> 3;
                while byte_idx <= last_byte {
                    while byte_idx + 8 <= last_byte && (byte_idx << 3) >= bit_begin {
                        let word = u64::from_le_bytes([
                            measured[byte_idx],
                            measured[byte_idx + 1],
                            measured[byte_idx + 2],
                            measured[byte_idx + 3],
                            measured[byte_idx + 4],
                            measured[byte_idx + 5],
                            measured[byte_idx + 6],
                            measured[byte_idx + 7],
                        ]);
                        if word == 0 {
                            byte_idx += 8;
                        } else {
                            break;
                        }
                    }
                    let mut byte = measured[byte_idx];
                    if byte != 0 {
                        let base_bit = byte_idx << 3;
                        if base_bit < bit_begin {
                            byte &= !((1u8 << (bit_begin - base_bit)) - 1);
                        }
                        if base_bit + 8 > bit_end {
                            let keep = (bit_end - base_bit) as u32;
                            byte &= (1u8 << keep) - 1;
                        }
                        while byte != 0 {
                            let b = byte.trailing_zeros() as usize;
                            byte &= byte - 1;
                            let gx = (base_bit + b) - row_scan;
                            let ix = self.gx_to_ix[gx - gx0];
                            if ix != u16::MAX {
                                self.col_occ[row_esdf + ix as usize] |= z_mask;
                                hits += 1;
                            }
                        }
                    }
                    byte_idx += 1;
                }
            }
        }
        hits
    }

    fn stamp_inflated_fallback(
        &mut self,
        inflated: &[u8],
        sx: usize,
        sy: usize,
        sz: usize,
        aabb_min: [f64; 3],
        scan_res: f64,
    ) -> usize {
        let res_f64 = self.res as f64;
        let inv_scan = 1.0 / scan_res;
        let plane_scan = sx * sy;
        let mut hits = 0usize;
        for iz in 0..self.nz {
            let wz = self.origin_grid[2] + (iz as f64 + 0.5) * res_f64;
            let gz = ((wz - aabb_min[2]) * inv_scan).floor() as isize;
            if gz < 0 || gz >= sz as isize {
                continue;
            }
            let z_base = (gz as usize) * plane_scan;
            let z_bit = 1u32 << iz;
            for iy in 0..self.ny {
                let wy = self.origin_grid[1] + (iy as f64 + 0.5) * res_f64;
                let gy = ((wy - aabb_min[1]) * inv_scan).floor() as isize;
                if gy < 0 || gy >= sy as isize {
                    continue;
                }
                let row_scan = z_base + (gy as usize) * sx;
                let row_esdf = iy * self.nx;
                for ix in 0..self.nx {
                    let wx = self.origin_grid[0] + (ix as f64 + 0.5) * res_f64;
                    let gx = ((wx - aabb_min[0]) * inv_scan).floor() as isize;
                    if gx < 0 || gx >= sx as isize {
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
        boxes: &[crate::scan_grid::LtScanNoGoBox],
        clearance_below: f64,
        clearance_above: f64,
    ) -> bool {
        let res_f64 = self.res as f64;
        let inv = 1.0 / res_f64;
        let mut stamped = false;
        for b in boxes {
            let ix0 = (((b.min[0] - self.origin_grid[0]) * inv).floor() as isize)
                .clamp(0, self.nx as isize);
            let ix1 = (((b.max[0] - self.origin_grid[0]) * inv).ceil() as isize)
                .clamp(0, self.nx as isize);
            let iy0 = (((b.min[1] - self.origin_grid[1]) * inv).floor() as isize)
                .clamp(0, self.ny as isize);
            let iy1 = (((b.max[1] - self.origin_grid[1]) * inv).ceil() as isize)
                .clamp(0, self.ny as isize);
            if ix0 >= ix1 || iy0 >= iy1 {
                continue;
            }
            let mut z_mask = 0u32;
            for iz in 0..self.nz {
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

    fn solve_all_layers(&mut self, surface_offset_m: f32) {
        let nx = self.nx;
        let ny = self.ny;
        let plane = nx * ny;
        let res = self.res;
        let max_d = self.max_dist_m;
        let inf_d = (nx as u16) + 1;

        let mut any_occ_mask = 0u32;
        let mut changed_adj_mask = 0u32;
        for &c in &self.col_occ {
            any_occ_mask |= c;
            changed_adj_mask |= c ^ (c >> 1);
        }

        for iz in 0..self.nz {
            let out_base = iz * plane;
            if iz > 0 && (changed_adj_mask & (1u32 << (iz - 1))) == 0 {
                let prev_base = (iz - 1) * plane;
                self.dist
                    .copy_within(prev_base..prev_base + plane, out_base);
                continue;
            }
            let z_bit = 1u32 << iz;
            if (any_occ_mask & z_bit) == 0 {
                self.dist[out_base..out_base + plane].fill(max_d);
                continue;
            }

            // Pass 1: exact 1D binary distance along X rows, stored transposed in `plane_sq`
            // so Pass 2 can scan contiguous Y columns in cache.
            for iy in 0..ny {
                let row = iy * nx;
                let mut d = inf_d;
                for ix in 0..nx {
                    if (self.col_occ[row + ix] & z_bit) != 0 {
                        d = 0;
                    } else if d < inf_d {
                        d += 1;
                    }
                    self.row_dist[ix] = d;
                }
                if d == inf_d {
                    for ix in 0..nx {
                        self.plane_sq[ix * ny + iy] = EDT_INF;
                    }
                    continue;
                }
                let mut d_back = inf_d;
                for ix in (0..nx).rev() {
                    let rf = self.row_dist[ix];
                    if rf == 0 {
                        d_back = 0;
                    } else if d_back < inf_d {
                        d_back += 1;
                    }
                    let df = rf.min(d_back) as f32;
                    self.plane_sq[ix * ny + iy] = df * df;
                }
            }

            // Pass 2: exact 1D squared EDT along contiguous transposed Y columns.
            for ix in 0..nx {
                let col = ix * ny;
                edt_1d(
                    &self.plane_sq[col..col + ny],
                    &mut self.edt_out[..ny],
                    &mut self.edt_v[..ny],
                    &mut self.edt_z[..=ny],
                );
                for iy in 0..ny {
                    let sq = self.edt_out[iy];
                    let d = if sq <= 0.0 {
                        0.0
                    } else if sq >= EDT_INF * 0.5 {
                        max_d
                    } else {
                        (sq.sqrt() * res - surface_offset_m).clamp(0.0, max_d)
                    };
                    self.dist[out_base + iy * nx + ix] = d;
                }
            }
        }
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
        let fz = ((gz - self.origin_grid[2]) as f32) * self.inv_res - 0.5;
        let max_z = (self.nz - 1) as f32;
        let cz = fz.clamp(0.0, max_z);
        let z0 = (cz.floor() as usize).min(self.nz - 1);
        let z1 = (z0 + 1).min(self.nz - 1);
        let tz = cz - z0 as f32;
        let plane = self.nx * self.ny;
        (z0 * plane, z1 * plane, tz)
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
        let fx = ((gx - self.origin_grid[0]) as f32) * self.inv_res - 0.5;
        let fy = ((gy - self.origin_grid[1]) as f32) * self.inv_res - 0.5;

        let max_x = (self.nx - 1) as f32;
        let max_y = (self.ny - 1) as f32;
        if fx < -1.0 || fy < -1.0 || fx > max_x + 1.0 || fy > max_y + 1.0 {
            return self.max_dist_m;
        }
        let cx = fx.clamp(0.0, max_x);
        let cy = fy.clamp(0.0, max_y);

        let nx = self.nx;
        let x0 = (cx.floor() as usize).min(nx - 1);
        let y0 = (cy.floor() as usize).min(self.ny - 1);
        let x1 = (x0 + 1).min(nx - 1);
        let y1 = (y0 + 1).min(self.ny - 1);

        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;

        let plane = nx * self.ny;
        let r00 = y0 * nx;
        let r10 = y1 * nx;
        let p0 = &self.dist[z0_base..z0_base + plane];
        let c00 = p0[r00 + x0] + tx * (p0[r00 + x1] - p0[r00 + x0]);
        let c10 = p0[r10 + x0] + tx * (p0[r10 + x1] - p0[r10 + x0]);
        let c0 = c00 + ty * (c10 - c00);

        if z0_base == z1_base || tz == 0.0 {
            return c0;
        }
        let p1 = &self.dist[z1_base..z1_base + plane];
        let c01 = p1[r00 + x0] + tx * (p1[r00 + x1] - p1[r00 + x0]);
        let c11 = p1[r10 + x0] + tx * (p1[r10 + x1] - p1[r10 + x0]);
        let c1 = c01 + ty * (c11 - c01);
        c0 + tz * (c1 - c0)
    }

    /// Trilinearly interpolated distance in meters from `p` (planning frame) to
    /// the nearest 3D obstacle surface within `[p.z - clearance_below, p.z + clearance_above]`.
    #[inline]
    pub fn distance_m(&self, p: [f64; 3]) -> f32 {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return self.max_dist_m;
        }
        let gp = self.to_grid_point(p);
        let (z0_base, z1_base, tz) = self.z_interp_params(gp[2]);
        self.distance_grid_xy(gp[0], gp[1], z0_base, z1_base, tz)
    }

    /// Trilinearly interpolated distance and spatial gradient `[dx, dy, dz]` in planning frame.
    #[inline]
    pub fn distance_and_grad(&self, p: [f64; 3]) -> (f32, [f32; 3]) {
        if !self.valid || !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
            return (self.max_dist_m, [0.0; 3]);
        }
        let gp = self.to_grid_point(p);
        let fx = ((gp[0] - self.origin_grid[0]) as f32) * self.inv_res - 0.5;
        let fy = ((gp[1] - self.origin_grid[1]) as f32) * self.inv_res - 0.5;
        let fz = ((gp[2] - self.origin_grid[2]) as f32) * self.inv_res - 0.5;

        let max_x = (self.nx - 1) as f32;
        let max_y = (self.ny - 1) as f32;
        let max_z = (self.nz - 1) as f32;
        if fx < -1.0 || fy < -1.0 || fx > max_x + 1.0 || fy > max_y + 1.0 {
            return (self.max_dist_m, [0.0; 3]);
        }
        let cx = fx.clamp(0.0, max_x);
        let cy = fy.clamp(0.0, max_y);
        let cz = fz.clamp(0.0, max_z);

        let x0 = (cx.floor() as usize).min(self.nx - 1);
        let y0 = (cy.floor() as usize).min(self.ny - 1);
        let z0 = (cz.floor() as usize).min(self.nz - 1);
        let x1 = (x0 + 1).min(self.nx - 1);
        let y1 = (y0 + 1).min(self.ny - 1);
        let z1 = (z0 + 1).min(self.nz - 1);

        let tx = cx - x0 as f32;
        let ty = cy - y0 as f32;
        let tz = cz - z0 as f32;

        let nx = self.nx;
        let plane = nx * self.ny;
        let z0_base = z0 * plane;
        let z1_base = z1 * plane;

        let c000 = self.dist[z0_base + y0 * nx + x0];
        let c100 = self.dist[z0_base + y0 * nx + x1];
        let c010 = self.dist[z0_base + y1 * nx + x0];
        let c110 = self.dist[z0_base + y1 * nx + x1];
        let c001 = self.dist[z1_base + y0 * nx + x0];
        let c101 = self.dist[z1_base + y0 * nx + x1];
        let c011 = self.dist[z1_base + y1 * nx + x0];
        let c111 = self.dist[z1_base + y1 * nx + x1];

        let c00 = c000 + tx * (c100 - c000);
        let c10 = c010 + tx * (c110 - c010);
        let c01 = c001 + tx * (c101 - c001);
        let c11 = c011 + tx * (c111 - c011);

        let c0 = c00 + ty * (c10 - c00);
        let c1 = c01 + ty * (c11 - c01);
        let dist = c0 + tz * (c1 - c0);

        let d00 = c100 - c000;
        let d10 = c110 - c010;
        let d01 = c101 - c001;
        let d11 = c111 - c011;
        let gx_g = ((d00 + ty * (d10 - d00)) * (1.0 - tz) + (d01 + ty * (d11 - d01)) * tz)
            * self.inv_res;
        let gy_g = ((c10 - c00) * (1.0 - tz) + (c11 - c01) * tz) * self.inv_res;
        let gz_g = (c1 - c0) * self.inv_res;

        if self.gfp_identity {
            (dist, [gx_g, gy_g, gz_g])
        } else {
            let c = self.gfp_cos as f32;
            let s = self.gfp_sin as f32;
            (dist, [c * gx_g + s * gy_g, -s * gx_g + c * gy_g, gz_g])
        }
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
    pub(crate) fn twin_cylinder_distance_sincos(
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
    pub(crate) fn twin_cylinder_distance_pitched(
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
        let (fz0, fz1, ftz) = self.z_interp_params(gp[2] + z_half_delta);
        let (rz0, rz1, rtz) = self.z_interp_params(gp[2] - z_half_delta);
        let df = self.distance_grid_xy(gp[0] + gox, gp[1] + goy, fz0, fz1, ftz);
        let dr = self.distance_grid_xy(gp[0] - gox, gp[1] - goy, rz0, rz1, rtz);
        df.min(dr)
    }
}

/// Exact O(n) 1D squared Euclidean distance transform (Felzenszwalb & Huttenlocher, 2012).
#[inline]
fn edt_1d(f: &[f32], d: &mut [f32], v: &mut [usize], z: &mut [f32]) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f32::NEG_INFINITY;
    z[1] = f32::INFINITY;

    for q in 1..n {
        let fq = f[q];
        if fq >= EDT_INF * 0.5 {
            continue;
        }
        let qf = q as f32;
        let q_sq = qf * qf;
        loop {
            let vk = v[k];
            let fvk = f[vk];
            let s = if fvk >= EDT_INF * 0.5 {
                f32::NEG_INFINITY
            } else {
                let vkf = vk as f32;
                ((fq + q_sq) - (fvk + vkf * vkf)) / (2.0 * (qf - vkf))
            };
            if s <= z[k] {
                if k == 0 {
                    v[0] = q;
                    z[0] = f32::NEG_INFINITY;
                    z[1] = f32::INFINITY;
                    break;
                }
                k -= 1;
            } else {
                k += 1;
                v[k] = q;
                z[k] = s;
                z[k + 1] = f32::INFINITY;
                break;
            }
        }
    }

    if f[v[0]] >= EDT_INF * 0.5 {
        d.fill(EDT_INF);
        return;
    }

    let mut idx = 0usize;
    for q in 0..n {
        let qf = q as f32;
        while z[idx + 1] < qf {
            idx += 1;
        }
        let diff = qf - (v[idx] as f32);
        d[q] = diff * diff + f[v[idx]];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scan_grid::{LtScanGridConfig, LtScanNoGoBox, ScanBitmaps, ScanGrid};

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
        ScanGrid::from_parts(&cfg, Vec::new(), no_go, Vec::new(), None, None)
    }

    // Exact 1D Felzenszwalb-Huttenlocher EDT matches brute force.
    #[test]
    fn edt_1d_matches_bruteforce() {
        let f = [EDT_INF, EDT_INF, 0.0, EDT_INF, EDT_INF, EDT_INF, 0.0, EDT_INF];
        let mut d = [0.0_f32; 8];
        let mut v = [0usize; 8];
        let mut z = [0.0_f32; 9];
        edt_1d(&f, &mut d, &mut v, &mut z);
        let expected = [4.0, 1.0, 0.0, 1.0, 4.0, 1.0, 0.0, 1.0];
        for i in 0..8 {
            assert!((d[i] - expected[i]).abs() < 1e-5, "idx {i}: {} != {}", d[i], expected[i]);
        }
    }

    // Floor below clearance_below does not reduce clearance; low overhang blocks; high lintel stays free.
    #[test]
    fn floor_excluded_and_overhang_detected() {
        let (sx, sy, sz) = (120usize, 120usize, 40usize);
        let res = 0.05;
        let bytes = (sx * sy * sz + 7) / 8;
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
        let (d_origin, grad_origin) = esdf.distance_and_grad([0.0, 0.0, 0.45]);
        assert!(
            (d_origin - 0.98).abs() <= 0.12,
            "origin distance should reflect overhang ~1.0m, not floor: got {d_origin}"
        );
        assert!(
            grad_origin[0] > 0.7,
            "gradient at origin should point +x away from overhang at x=-1: {:?}",
            grad_origin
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
}
