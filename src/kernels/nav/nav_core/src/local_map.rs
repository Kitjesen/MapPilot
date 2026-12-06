//! In-process 3D rolling occupancy grid with shifted-Minkowski body-window inflation.
//!
//! Preserves all measured 3D occupied voxels (including ground and stairs) and
//! known-free evidence while inflating each occupied cell `z_occ` strictly into
//! `[z_occ + inflate_z_min_m, z_occ + inflate_z_max_m]`. In ground-hugging mode
//! (`[-body_height, -step_clearance]`), ground voxels never collide with a
//! ground-level query while obstacles above `step_clearance` and overhangs below
//! `body_height` are conservatively blocked.


mod bitops;
mod inflation;
mod negative_obstacles;
mod raycast;
mod ring;
#[cfg(test)]
mod tests;

use self::bitops::*;
use self::raycast::*;

// Quantized log-odds (scale = 20, 1 byte/cell = 4 MB for 200x200x100 vs 16 MB for f32).
// Asymmetric hysteresis: 1 hit blocks immediately, a fresh wall hit (0 -> +35) survives
// 1 grazing miss (+18 >= L_OCC_EXIT) before clearing on the 2nd miss (+1), a single hit
// in known-free space (-40 -> -5) still clears on 1 miss (-22), and saturated L_MAX
// clears on 3 misses (65 -> 48 -> 31 -> 14).
const L_HIT: i8 = 35; // ~ln(0.85 / 0.15) * 20
const L_MISS: i8 = -17; // ~ln(0.30 / 0.70) * 20
const L_MIN: i8 = -40; // ~ln(0.12 / 0.88) * 20
const L_MAX: i8 = 65; // ~ln(0.96 / 0.04) * 20
const L_OCC_EXIT: i8 = 16; // ~ln(0.69 / 0.31) * 20
// Guarantees log_odds == L_MIN implies cell was last updated by a miss (never an
// unresolved hit or untouched cell), so trace_ray_clear only needs `log_odds > L_MIN`.
const _: () = assert!(L_MIN + L_HIT > L_MIN && 0 > L_MIN);
const _: () = assert!(L_HIT + L_MISS >= L_OCC_EXIT && L_HIT + 2 * L_MISS < L_OCC_EXIT);
const _: () = assert!(L_MIN + L_HIT + L_MISS < L_OCC_EXIT);
const _: () = assert!(L_MAX + 2 * L_MISS >= L_OCC_EXIT && L_MAX + 3 * L_MISS < L_OCC_EXIT);

#[derive(Clone, Copy, Debug)]
pub struct LocalMapConfig {
    pub resolution_m: f64,
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub max_ray_range_m: f64,
    pub min_range_m: f64,
    pub inflation_radius_m: f64,
    pub inflate_z_min_m: f64,
    pub inflate_z_max_m: f64,
    pub roll_slide_m: f64,
}

impl Default for LocalMapConfig {
    fn default() -> Self {
        Self {
            resolution_m: 0.05,
            size_x: 200,
            size_y: 200,
            size_z: 100,
            max_ray_range_m: 5.0,
            min_range_m: 0.25,
            inflation_radius_m: 0.40,
            inflate_z_min_m: -0.80,
            inflate_z_max_m: -0.20,
            roll_slide_m: 0.20,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LocalMapMeta {
    pub size_x: usize,
    pub size_y: usize,
    pub size_z: usize,
    pub resolution_m: f64,
    pub min_xyz: [f64; 3],
    pub max_xyz: [f64; 3],
    pub generation: u64,
    pub occupied_cells: usize,
    pub inflated_cells: usize,
    pub known_free_cells: usize,
    pub bitmap_bytes: usize,
    pub hit_bounds_count: usize,
}

#[derive(Clone, Copy, Debug)]
struct InflationSpan {
    dy: i32,
    x_min: i32,
    x_max: i32,
}

#[derive(Clone, Copy, Debug)]
struct HitCell {
    bounds: [f32; 6],
    last_scan: u32,
}

pub struct LocalObstacleMap {
    cfg: LocalMapConfig,
    inv_res: f64,
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
    div_sx: FastDiv,
    div_plane: FastDiv,
    bitmap_bytes: usize,
    origin_cell: [i32; 3],
    ring: [usize; 3],
    initialized: bool,
    generation: u64,
    scan_seq: u64,
    occupied_count: usize,
    inflated_count: usize,
    known_free_count: usize,
    inflate_xy_cells: i32,
    dz_min: i32,
    dz_max: i32,
    roll_threshold_cells: i32,
    spans: Vec<InflationSpan>,
    inflation_dirty: bool,

    // Physical-indexed ring storage: phys = (pz * sy + py) * sx + px
    log_odds: Vec<i8>,
    occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    // 6-bit face-neighbor free masks (+-X, +-Y, +-Z) stored as 6 flat bitsets for
    // word-parallel bitwise OR updates with zero HashMap lookups in Phase 2.
    adj_free_bits: [Vec<u64>; 6],
    // Bit = 1 iff log_odds[p] == L_MIN, letting Phase 2 skip saturated-free words 64 voxels at a time.
    saturated_free_bits: Vec<u64>,
    // Hierarchical 8x8x4 brick summary (1.96 KB L1-hot for 200x200x100):
    // bit = 1 iff all 256 physical cells in the brick are saturated L_MIN free.
    brick_dims: [usize; 3],
    sat_block_bits: Vec<u64>,
    sat_block_count: Vec<u16>,
    sat_block_total: usize,
    sat_cell_total: usize,
    occ_block_bits: Vec<u64>,
    occ_block_count: Vec<u16>,
    frame_skip_blocks: Vec<u64>,
    #[cfg(test)]
    force_disable_brick_skip: bool,
    // Logical-indexed inflated bitmap: lin = (lz * sy + ly) * sx + lx.
    // Rebuilt via 64-bit word-parallel bitwise separable dilation only when occupied_bits or ring changes.
    inflated_bits: Vec<u64>,
    // Per-occupied-cell actual LiDAR hit AABB [min_x, min_y, min_z, max_x, max_y, max_z]
    // and last-hit scan sequence for exact body/terrain checks and transient ghost pruning.
    hit_bounds: FxHashMap<u32, HitCell>,

    // Reusable per-scan scratch (zero allocations after first scan)
    ray_seen_mask: Vec<u64>,
    ray_pool: Option<LocalRayPool>,
    dirty_ray_words: Vec<u32>,
    hit_cells: Vec<u32>,
    ray_targets: Vec<RayTarget>,
    far_targets: Vec<RayTarget>,

    // Reusable scratch for word-parallel separable 3D inflation (lazy-sized).
    inf_occ_planes: Vec<u64>,
    inf_occ_z_nonempty: Vec<bool>,
    inf_occ_z_dirty: Vec<bool>,
    inf_all_dirty: bool,
    inf_lz_counts: Vec<u32>,
    inf_z_suffix: Vec<u64>,
    inf_z_suffix_nonempty: Vec<bool>,
    inf_z_prefix: Vec<u64>,
    inf_out_plane: Vec<u64>,
    inf_hx: Vec<u64>,

    // Reusable scratch for overlay_negative_obstacles (lazy-sized, zero alloc per frame).
    neg_floor_z: Vec<i16>,
    neg_horiz_z: Vec<i16>,
    neg_dilated_z: Vec<i16>,
    neg_raw: Vec<u8>,
    neg_confirmed: Vec<u8>,
    neg_inflated_2d: Vec<u64>,
    neg_list: Vec<(usize, usize)>,
    neg_shadow: Vec<(usize, usize)>,
    neg_support: Vec<u8>,
    neg_bridge_z: Vec<i16>,
    neg_queue: Vec<u32>,
    neg_mapped_z: Vec<i16>,
    neg_mapped_dist2: Vec<f32>,
    neg_max_free_z: Vec<i16>,
    neg_max_occ_z: Vec<i16>,
    neg_active_row_words: Vec<u64>,
}

impl LocalObstacleMap {
    pub fn new(cfg: LocalMapConfig) -> Option<Self> {
        if !cfg.resolution_m.is_finite()
            || cfg.resolution_m <= 0.0
            || cfg.size_x == 0
            || cfg.size_y == 0
            || cfg.size_z == 0
            || !cfg.max_ray_range_m.is_finite()
            || cfg.max_ray_range_m <= 0.0
            || !cfg.min_range_m.is_finite()
            || cfg.min_range_m < 0.0
            || !cfg.inflation_radius_m.is_finite()
            || cfg.inflation_radius_m < 0.0
            || !cfg.inflate_z_min_m.is_finite()
            || !cfg.inflate_z_max_m.is_finite()
            || cfg.inflate_z_min_m > cfg.inflate_z_max_m
            || !cfg.roll_slide_m.is_finite()
            || cfg.roll_slide_m < 0.0
        {
            return None;
        }
        let sx = cfg.size_x;
        let sy = cfg.size_y;
        let sz = cfg.size_z;
        let plane_xy = sx.checked_mul(sy)?;
        let total_cells = plane_xy.checked_mul(sz)?;
        if total_cells > (u32::MAX as usize) {
            return None;
        }
        let words = total_cells.div_ceil(64);
        let bitmap_bytes = total_cells.div_ceil(8);

        let res = cfg.resolution_m;
        let r_cells = ((cfg.inflation_radius_m / res) - 1e-9).ceil().max(0.0) as i32;
        let r_sq = (cfg.inflation_radius_m / res + 1e-6).powi(2);
        let mut spans = Vec::new();
        for dy in -r_cells..=r_cells {
            let rem_sq = r_sq - (dy as f64) * (dy as f64);
            if rem_sq < 0.0 {
                continue;
            }
            let x_max = rem_sq.sqrt().floor() as i32;
            spans.push(InflationSpan {
                dy,
                x_min: -x_max,
                x_max,
            });
        }
        if spans.is_empty() {
            spans.push(InflationSpan {
                dy: 0,
                x_min: 0,
                x_max: 0,
            });
        }

        let dz_min = ((cfg.inflate_z_min_m / res) + 1e-9).floor() as i32;
        let dz_max = ((cfg.inflate_z_max_m / res) - 1e-9).ceil() as i32;
        let roll_threshold_cells = if cfg.roll_slide_m <= 0.0 {
            1
        } else {
            ((cfg.roll_slide_m / res) - 1e-9).ceil().max(1.0) as i32
        };

        let brick_dims = [sx >> 3, sy >> 3, sz >> 2];
        let brick_count = brick_dims[0] * brick_dims[1] * brick_dims[2];
        let brick_words = brick_count.div_ceil(64);
        Some(Self {
            cfg,
            inv_res: 1.0 / res,
            sx,
            sy,
            sz,
            plane_xy,
            div_sx: FastDiv::new(sx),
            div_plane: FastDiv::new(plane_xy),
            bitmap_bytes,
            origin_cell: [0, 0, 0],
            ring: [0, 0, 0],
            initialized: false,
            generation: 0,
            scan_seq: 0,
            occupied_count: 0,
            inflated_count: 0,
            known_free_count: 0,
            inflate_xy_cells: r_cells,
            dz_min,
            dz_max,
            roll_threshold_cells,
            spans,
            inflation_dirty: false,
            log_odds: vec![0; total_cells],
            occupied_bits: vec![0; words],
            known_free_bits: vec![0; words],
            adj_free_bits: std::array::from_fn(|_| vec![0; words]),
            saturated_free_bits: vec![0; words],
            brick_dims,
            sat_block_bits: vec![0; brick_words],
            sat_block_count: vec![0; brick_count],
            sat_block_total: 0,
            sat_cell_total: 0,
            occ_block_bits: vec![0; brick_words],
            occ_block_count: vec![0; brick_count],
            frame_skip_blocks: vec![0; brick_words],
            #[cfg(test)]
            force_disable_brick_skip: false,
            inflated_bits: vec![0; words],
            hit_bounds: FxHashMap::with_capacity_and_hasher(4096, Default::default()),
            ray_seen_mask: vec![0; words],
            ray_pool: None,
            dirty_ray_words: Vec::with_capacity(8192),
            hit_cells: Vec::with_capacity(4096),
            ray_targets: Vec::with_capacity(4096),
            far_targets: Vec::with_capacity(512),
            inf_occ_planes: Vec::new(),
            inf_occ_z_nonempty: Vec::new(),
            inf_occ_z_dirty: vec![true; sz],
            inf_all_dirty: true,
            inf_lz_counts: vec![0; sz],
            inf_z_suffix: Vec::new(),
            inf_z_suffix_nonempty: Vec::new(),
            inf_z_prefix: Vec::new(),
            inf_out_plane: Vec::new(),
            inf_hx: Vec::new(),
            neg_floor_z: Vec::new(),
            neg_horiz_z: Vec::new(),
            neg_dilated_z: Vec::new(),
            neg_raw: Vec::new(),
            neg_confirmed: Vec::new(),
            neg_inflated_2d: Vec::new(),
            neg_list: Vec::new(),
            neg_shadow: Vec::new(),
            neg_support: Vec::new(),
            neg_bridge_z: Vec::new(),
            neg_queue: Vec::new(),
            neg_mapped_z: Vec::new(),
            neg_mapped_dist2: Vec::new(),
            neg_max_free_z: Vec::new(),
            neg_max_occ_z: Vec::new(),
            neg_active_row_words: Vec::new(),
        })
    }

    pub fn clear(&mut self) {
        self.log_odds.fill(0);
        self.occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        for bits in &mut self.adj_free_bits {
            bits.fill(0);
        }
        self.saturated_free_bits.fill(0);
        self.sat_block_bits.fill(0);
        self.sat_block_count.fill(0);
        self.sat_block_total = 0;
        self.sat_cell_total = 0;
        self.occ_block_bits.fill(0);
        self.occ_block_count.fill(0);
        self.inflated_bits.fill(0);
        self.hit_bounds.clear();
        self.origin_cell = [0, 0, 0];
        self.ring = [0, 0, 0];
        self.initialized = false;
        self.scan_seq = 0;
        self.occupied_count = 0;
        self.inflated_count = 0;
        self.known_free_count = 0;
        self.inflation_dirty = false;
        self.inf_all_dirty = true;
        self.inf_occ_z_dirty.fill(true);
        self.inf_lz_counts.fill(0);
    }

    pub fn clear_occupied_box(&mut self, min_xyz: [f64; 3], max_xyz: [f64; 3]) -> usize {
        if !self.initialized
            || !min_xyz.iter().all(|v| v.is_finite())
            || !max_xyz.iter().all(|v| v.is_finite())
            || min_xyz[0] > max_xyz[0]
            || min_xyz[1] > max_xyz[1]
            || min_xyz[2] > max_xyz[2]
        {
            return 0;
        }
        let res = self.cfg.resolution_m;
        let x0 = ((min_xyz[0] / res).floor() as i32 - self.origin_cell[0]).max(0);
        let x1 = ((max_xyz[0] / res).floor() as i32 - self.origin_cell[0])
            .min(self.sx as i32 - 1);
        let y0 = ((min_xyz[1] / res).floor() as i32 - self.origin_cell[1]).max(0);
        let y1 = ((max_xyz[1] / res).floor() as i32 - self.origin_cell[1])
            .min(self.sy as i32 - 1);
        let z0 = ((min_xyz[2] / res).floor() as i32 - self.origin_cell[2]).max(0);
        let z1 = ((max_xyz[2] / res).floor() as i32 - self.origin_cell[2])
            .min(self.sz as i32 - 1);
        if x0 > x1 || y0 > y1 || z0 > z1 {
            return 0;
        }
        let mut cleared = 0usize;
        for lz in z0 as usize..=z1 as usize {
            let z_base = wrap_add(self.ring[2], lz, self.sz) * self.plane_xy;
            for ly in y0 as usize..=y1 as usize {
                let row = z_base + wrap_add(self.ring[1], ly, self.sy) * self.sx;
                for lx in x0 as usize..=x1 as usize {
                    let p = row + wrap_add(self.ring[0], lx, self.sx);
                    let was_occ = test_bit(&self.occupied_bits, p);
                    if !was_occ && self.log_odds[p] <= 0 {
                        continue;
                    }
                    if was_occ {
                        clear_bit(&mut self.occupied_bits, p);
                        self.occupied_count -= 1;
                        self.dec_occ_block(p);
                        self.hit_bounds.remove(&(p as u32));
                        self.inf_occ_z_dirty[lz] = true;
                        cleared += 1;
                    }
                    if self.log_odds[p] > 0 {
                        self.log_odds[p] = 0;
                    }
                }
            }
        }
        if cleared > 0 {
            self.inflation_dirty = true;
            self.rebuild_inflated();
            self.generation = self.generation.wrapping_add(1);
        }
        cleared
    }

    pub fn hit_bounds_count(&self) -> usize {
        self.hit_bounds.len()
    }

    pub fn for_each_hit_bounds<F: FnMut([f32; 6])>(&self, mut f: F) {
        for (&phys, cell) in &self.hit_bounds {
            if test_bit(&self.occupied_bits, phys as usize) {
                f(cell.bounds);
            }
        }
    }

    pub fn meta(&self) -> LocalMapMeta {
        let res = self.cfg.resolution_m;
        let min_xyz = [
            self.origin_cell[0] as f64 * res,
            self.origin_cell[1] as f64 * res,
            self.origin_cell[2] as f64 * res,
        ];
        let max_xyz = [
            (self.origin_cell[0] + self.sx as i32) as f64 * res,
            (self.origin_cell[1] + self.sy as i32) as f64 * res,
            (self.origin_cell[2] + self.sz as i32) as f64 * res,
        ];
        LocalMapMeta {
            size_x: self.sx,
            size_y: self.sy,
            size_z: self.sz,
            resolution_m: res,
            min_xyz,
            max_xyz,
            generation: self.generation,
            occupied_cells: self.occupied_count,
            inflated_cells: self.inflated_count,
            known_free_cells: self.known_free_count,
            bitmap_bytes: self.bitmap_bytes,
            hit_bounds_count: self.hit_bounds.len(),
        }
    }

    #[inline(always)]
    fn phys_index(&self, lx: usize, ly: usize, lz: usize) -> usize {
        let px = wrap_add(self.ring[0], lx, self.sx);
        let py = wrap_add(self.ring[1], ly, self.sy);
        let pz = wrap_add(self.ring[2], lz, self.sz);
        (pz * self.sy + py) * self.sx + px
    }

    #[cfg(test)]
    #[inline(always)]
    fn logical_index(&self, lx: usize, ly: usize, lz: usize) -> usize {
        (lz * self.sy + ly) * self.sx + lx
    }

    #[inline(always)]
    fn world_to_logical(&self, x: f64, y: f64, z: f64) -> Option<(usize, usize, usize)> {
        let res = self.cfg.resolution_m;
        let gx = (x / res).floor() as i32;
        let gy = (y / res).floor() as i32;
        let gz = (z / res).floor() as i32;
        let lx = gx - self.origin_cell[0];
        let ly = gy - self.origin_cell[1];
        let lz = gz - self.origin_cell[2];
        if lx < 0
            || ly < 0
            || lz < 0
            || lx >= self.sx as i32
            || ly >= self.sy as i32
            || lz >= self.sz as i32
        {
            return None;
        }
        Some((lx as usize, ly as usize, lz as usize))
    }

    pub fn update(&mut self, sensor_origin: [f64; 3], points_xyzh: &[f32]) -> LocalMapMeta {
        if !sensor_origin[0].is_finite()
            || !sensor_origin[1].is_finite()
            || !sensor_origin[2].is_finite()
        {
            return self.meta();
        }
        let res = self.cfg.resolution_m;
        let inv_res = self.inv_res;
        let target_origin = [
            (sensor_origin[0] / res).floor() as i32 - (self.sx as i32) / 2,
            (sensor_origin[1] / res).floor() as i32 - (self.sy as i32) / 2,
            (sensor_origin[2] / res).floor() as i32 - (self.sz as i32) / 2,
        ];
        self.roll_to_origin(target_origin);

        self.hit_cells.clear();
        self.ray_targets.clear();
        self.far_targets.clear();

        let min_r_sq = self.cfg.min_range_m * self.cfg.min_range_m;
        let max_r = self.cfg.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let ox = sensor_origin[0];
        let oy = sensor_origin[1];
        let oz = sensor_origin[2];

        let next_scan = self.scan_seq + 1;
        let next_scan_u32 = next_scan.min(u32::MAX as u64) as u32;
        let mut prev_phys = u32::MAX;
        let mut prev_bounds = [0.0f32; 6];
        let mut prev_dirty = false;
        for chunk in points_xyzh.chunks_exact(4) {
            let fx = chunk[0];
            let fy = chunk[1];
            let fz = chunk[2];
            let px = fx as f64;
            let py = fy as f64;
            let pz = fz as f64;
            if !px.is_finite() || !py.is_finite() || !pz.is_finite() {
                continue;
            }
            let dx = px - ox;
            let dy = py - oy;
            let dz = pz - oz;
            let dist_sq = dx * dx + dy * dy + dz * dz;
            if dist_sq < min_r_sq || dist_sq <= 1e-12 {
                continue;
            }
            if dist_sq <= max_r_sq {
                if let Some((lx, ly, lz)) = self.world_to_logical(px, py, pz) {
                    let phys = self.phys_index(lx, ly, lz);
                    let phys_u32 = phys as u32;
                    if phys_u32 == prev_phys {
                        if fx < prev_bounds[0] { prev_bounds[0] = fx; }
                        if fy < prev_bounds[1] { prev_bounds[1] = fy; }
                        if fz < prev_bounds[2] { prev_bounds[2] = fz; }
                        if fx > prev_bounds[3] { prev_bounds[3] = fx; }
                        if fy > prev_bounds[4] { prev_bounds[4] = fy; }
                        if fz > prev_bounds[5] { prev_bounds[5] = fz; }
                        prev_dirty = true;
                        continue;
                    }
                    if prev_dirty {
                        if let Some(cell) = self.hit_bounds.get_mut(&prev_phys) {
                            let b = &mut cell.bounds;
                            if prev_bounds[0] < b[0] { b[0] = prev_bounds[0]; }
                            if prev_bounds[1] < b[1] { b[1] = prev_bounds[1]; }
                            if prev_bounds[2] < b[2] { b[2] = prev_bounds[2]; }
                            if prev_bounds[3] > b[3] { b[3] = prev_bounds[3]; }
                            if prev_bounds[4] > b[4] { b[4] = prev_bounds[4]; }
                            if prev_bounds[5] > b[5] { b[5] = prev_bounds[5]; }
                        }
                        prev_dirty = false;
                    }
                    prev_phys = phys_u32;
                    prev_bounds = [fx, fy, fz, fx, fy, fz];
                    self.hit_bounds
                        .entry(phys_u32)
                        .and_modify(|cell| {
                            cell.last_scan = next_scan_u32;
                            let b = &mut cell.bounds;
                            if fx < b[0] { b[0] = fx; }
                            if fy < b[1] { b[1] = fy; }
                            if fz < b[2] { b[2] = fz; }
                            if fx > b[3] { b[3] = fx; }
                            if fy > b[4] { b[4] = fy; }
                            if fz > b[5] { b[5] = fz; }
                        })
                        .or_insert(HitCell {
                            bounds: [fx, fy, fz, fx, fy, fz],
                            last_scan: next_scan_u32,
                        });
                    if !test_bit(&self.ray_seen_mask, phys) {
                        set_bit(&mut self.ray_seen_mask, phys);
                        self.hit_cells.push(phys_u32);
                        self.ray_targets.push(RayTarget {
                            p: phys_u32,
                            ex: px,
                            ey: py,
                            ez: pz,
                            lx: lx as i32,
                            ly: ly as i32,
                            lz: lz as i32,
                        });
                    }
                } else if let Some((cx, cy, cz)) = self.clip_ray_to_window(ox, oy, oz, px, py, pz) {
                    if let Some((lx, ly, lz)) = self.world_to_logical(cx, cy, cz) {
                        let phys = self.phys_index(lx, ly, lz) as u32;
                        self.far_targets.push(RayTarget {
                            p: phys,
                            ex: cx,
                            ey: cy,
                            ez: cz,
                            lx: lx as i32,
                            ly: ly as i32,
                            lz: lz as i32,
                        });
                    }
                }
            } else {
                let scale = max_r / dist_sq.sqrt();
                let mut ex = ox + dx * scale;
                let mut ey = oy + dy * scale;
                let mut ez = oz + dz * scale;
                let logical = match self.world_to_logical(ex, ey, ez) {
                    Some(pos) => Some(pos),
                    None => {
                        if let Some((cx, cy, cz)) = self.clip_ray_to_window(ox, oy, oz, ex, ey, ez)
                        {
                            ex = cx;
                            ey = cy;
                            ez = cz;
                            self.world_to_logical(ex, ey, ez)
                        } else {
                            None
                        }
                    }
                };
                if let Some((lx, ly, lz)) = logical {
                    let phys = self.phys_index(lx, ly, lz) as u32;
                    self.far_targets.push(RayTarget {
                        p: phys,
                        ex,
                        ey,
                        ez,
                        lx: lx as i32,
                        ly: ly as i32,
                        lz: lz as i32,
                    });
                }
            }
        }
        if prev_dirty {
            if let Some(cell) = self.hit_bounds.get_mut(&prev_phys) {
                let b = &mut cell.bounds;
                if prev_bounds[0] < b[0] { b[0] = prev_bounds[0]; }
                if prev_bounds[1] < b[1] { b[1] = prev_bounds[1]; }
                if prev_bounds[2] < b[2] { b[2] = prev_bounds[2]; }
                if prev_bounds[3] > b[3] { b[3] = prev_bounds[3]; }
                if prev_bounds[4] > b[4] { b[4] = prev_bounds[4]; }
                if prev_bounds[5] > b[5] { b[5] = prev_bounds[5]; }
            }
        }

        if self.far_targets.len() > 1 {
            self.far_targets.sort_unstable_by_key(|t| t.p);
            self.far_targets.dedup_by_key(|t| t.p);
        }

        // Clear hit-dedup bits before Phase 1 so `ray_seen_mask` starts clean for ray tracing;
        // cleared again after Phase 1 so endpoints never receive a miss.
        for &p in &self.hit_cells {
            clear_bit(&mut self.ray_seen_mask, p as usize);
        }

        // Phase 1: exact safe f64 forward DDA with L1-hot 8x8x4 empty-space brick skipping
        // (persistent parallel pool for large scans).
        let track_stale = self.hit_bounds.len() > self.hit_cells.len();
        #[cfg(test)]
        let skip_allowed = !self.force_disable_brick_skip;
        #[cfg(not(test))]
        let skip_allowed = true;
        let use_skip_blocks = skip_allowed && self.sat_block_total > 0 && !self.sat_block_bits.is_empty();
        if use_skip_blocks {
            self.frame_skip_blocks.copy_from_slice(&self.sat_block_bits);
            if track_stale {
                let [bx_cnt, by_cnt, bz_cnt] = self.brick_dims;
                let b_plane = bx_cnt * by_cnt;
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                if (sx & 7) == 0 && (sy & 7) == 0 && (sz & 3) == 0 {
                    // Exact O(sat_blocks) brick-level guard: any saturated brick 6-adjacent
                    // to a brick containing >= 1 occupied cell disables skip for this frame.
                    let occ_blocks = &self.occ_block_bits;
                    for (wi, &word) in self.sat_block_bits.iter().enumerate() {
                        let mut w = word;
                        while w != 0 {
                            let tz = w.trailing_zeros() as usize;
                            w &= w - 1;
                            let bi = (wi << 6) + tz;
                            let bz = bi / b_plane;
                            let rem = bi - bz * b_plane;
                            let by = rem / bx_cnt;
                            let bx = rem - by * bx_cnt;
                            let bx_m = if bx == 0 { bx_cnt - 1 } else { bx - 1 };
                            let bx_p = if bx + 1 == bx_cnt { 0 } else { bx + 1 };
                            let by_m = if by == 0 { by_cnt - 1 } else { by - 1 };
                            let by_p = if by + 1 == by_cnt { 0 } else { by + 1 };
                            let bz_m = if bz == 0 { bz_cnt - 1 } else { bz - 1 };
                            let bz_p = if bz + 1 == bz_cnt { 0 } else { bz + 1 };
                            let z_off = bz * b_plane;
                            let row_off = z_off + by * bx_cnt;
                            if test_bit(occ_blocks, row_off + bx_m)
                                || test_bit(occ_blocks, row_off + bx_p)
                                || test_bit(occ_blocks, z_off + by_m * bx_cnt + bx)
                                || test_bit(occ_blocks, z_off + by_p * bx_cnt + bx)
                                || test_bit(occ_blocks, bz_m * b_plane + by * bx_cnt + bx)
                                || test_bit(occ_blocks, bz_p * b_plane + by * bx_cnt + bx)
                            {
                                clear_bit(&mut self.frame_skip_blocks, bi);
                            }
                        }
                    }
                } else {
                    // General fallback for non-brick-aligned dimensions.
                    let plane = self.plane_xy;
                    let occ_bits = &self.occupied_bits;
                    let mut clear_cell_brick = |p: usize| {
                        let pz = p / plane;
                        let rem = p - pz * plane;
                        let py = rem / sx;
                        let px = rem - py * sx;
                        let bx = px >> 3;
                        let by = py >> 3;
                        let bz = pz >> 2;
                        if bx < bx_cnt && by < by_cnt && bz < bz_cnt {
                            clear_bit(&mut self.frame_skip_blocks, bz * b_plane + by * bx_cnt + bx);
                        }
                    };
                    for (&phys_u32, cell) in &self.hit_bounds {
                        if cell.last_scan >= next_scan_u32 {
                            continue;
                        }
                        let p = phys_u32 as usize;
                        if !test_bit(occ_bits, p) {
                            continue;
                        }
                        let pz = p / plane;
                        let rem = p - pz * plane;
                        let py = rem / sx;
                        let px = rem - py * sx;
                        let lx8 = px & 7;
                        let ly8 = py & 7;
                        let lz4 = pz & 3;
                        if lx8 == 0 {
                            clear_cell_brick((pz * sy + py) * sx + if px == 0 { sx - 1 } else { px - 1 });
                        } else if lx8 == 7 {
                            clear_cell_brick((pz * sy + py) * sx + if px + 1 == sx { 0 } else { px + 1 });
                        }
                        if ly8 == 0 {
                            let py_m = if py == 0 { sy - 1 } else { py - 1 };
                            clear_cell_brick((pz * sy + py_m) * sx + px);
                        } else if ly8 == 7 {
                            let py_p = if py + 1 == sy { 0 } else { py + 1 };
                            clear_cell_brick((pz * sy + py_p) * sx + px);
                        }
                        if lz4 == 0 {
                            let pz_m = if pz == 0 { sz - 1 } else { pz - 1 };
                            clear_cell_brick((pz_m * sy + py) * sx + px);
                        } else if lz4 == 3 {
                            let pz_p = if pz + 1 == sz { 0 } else { pz + 1 };
                            clear_cell_brick((pz_p * sy + py) * sx + px);
                        }
                    }
                }
            }
        }
        let traced_rays =
            if let Some((start_lx, start_ly, start_lz)) = self.world_to_logical(ox, oy, oz) {
                let gx0 = ox / res;
                let gy0 = oy / res;
                let gz0 = oz / res;
                let frac_x_neg =
                    ((self.origin_cell[0] + start_lx as i32) as f64 - gx0).clamp(-1.0, 0.0);
                let frac_x_pos = (frac_x_neg + 1.0).clamp(0.0, 1.0);
                let frac_y_neg =
                    ((self.origin_cell[1] + start_ly as i32) as f64 - gy0).clamp(-1.0, 0.0);
                let frac_y_pos = (frac_y_neg + 1.0).clamp(0.0, 1.0);
                let frac_z_neg =
                    ((self.origin_cell[2] + start_lz as i32) as f64 - gz0).clamp(-1.0, 0.0);
                let frac_z_pos = (frac_z_neg + 1.0).clamp(0.0, 1.0);
                let sx = self.sx;
                let sy = self.sy;
                let sz = self.sz;
                let plane = self.plane_xy;
                let brick_dims = self.brick_dims;
                let start_px = wrap_add(self.ring[0], start_lx, sx);
                let start_py = wrap_add(self.ring[1], start_ly, sy);
                let start_pz = wrap_add(self.ring[2], start_lz, sz);
                let start_p = (start_pz * sy + start_py) * sx + start_px;
                let x0 = start_lx as i32;
                let y0 = start_ly as i32;
                let z0 = start_lz as i32;
                let mask = self.ray_seen_mask.as_mut_slice();
                let ray_pool = &mut self.ray_pool;
                let skip_blocks = &mut self.frame_skip_blocks;
                if !self.far_targets.is_empty() {
                    trace_rays_parallel(
                        mask,
                        ray_pool,
                        skip_blocks,
                        use_skip_blocks,
                        brick_dims,
                        sx,
                        sy,
                        sz,
                        plane,
                        x0,
                        y0,
                        z0,
                        start_px,
                        start_py,
                        start_pz,
                        start_p,
                        ox,
                        oy,
                        oz,
                        inv_res,
                        frac_x_pos,
                        frac_x_neg,
                        frac_y_pos,
                        frac_y_neg,
                        frac_z_pos,
                        frac_z_neg,
                        &mut self.far_targets,
                        false,
                    );
                }
                if !self.ray_targets.is_empty() {
                    trace_rays_parallel(
                        mask,
                        ray_pool,
                        skip_blocks,
                        use_skip_blocks,
                        brick_dims,
                        sx,
                        sy,
                        sz,
                        plane,
                        x0,
                        y0,
                        z0,
                        start_px,
                        start_py,
                        start_pz,
                        start_p,
                        ox,
                        oy,
                        oz,
                        inv_res,
                        frac_x_pos,
                        frac_x_neg,
                        frac_y_pos,
                        frac_y_neg,
                        frac_z_pos,
                        frac_z_neg,
                        &mut self.ray_targets,
                        true,
                    );
                }
                true
            } else {
                false
            };

        // Exclude this scan's hit endpoints before Phase 2 so hit cells never receive a miss.
        for &p in &self.hit_cells {
            clear_bit(&mut self.ray_seen_mask, p as usize);
        }

        // Phase 2: word-parallel ANDN skips saturated L_MIN cells 64 at a time (zero log_odds
        // reads in steady state). Only stale hit_bounds cells inspect ray_seen_mask for ghost pruning.
        if traced_rays {
            let n_words = self.ray_seen_mask.len();
            if !track_stale {
                for wi in 0..n_words {
                    let w = self.ray_seen_mask[wi];
                    if w == 0 {
                        continue;
                    }
                    self.ray_seen_mask[wi] = 0;
                    let mut w_dirty = w & !self.saturated_free_bits[wi];
                    let base = wi << 6;
                    while w_dirty != 0 {
                        let tz = w_dirty.trailing_zeros() as usize;
                        w_dirty &= w_dirty - 1;
                        self.apply_miss_phys(base + tz);
                    }
                }
            } else {
                self.dirty_ray_words.clear();
                for wi in 0..n_words {
                    let w = self.ray_seen_mask[wi];
                    if w == 0 {
                        continue;
                    }
                    self.dirty_ray_words.push(wi as u32);
                    let mut w_dirty = w & !self.saturated_free_bits[wi];
                    let base = wi << 6;
                    while w_dirty != 0 {
                        let tz = w_dirty.trailing_zeros() as usize;
                        w_dirty &= w_dirty - 1;
                        self.apply_miss_phys(base + tz);
                    }
                }
                self.update_stale_adj_free_from_rays();
                for &wi in &self.dirty_ray_words {
                    self.ray_seen_mask[wi as usize] = 0;
                }
            }
        }

        for i in 0..self.hit_cells.len() {
            let p = self.hit_cells[i] as usize;
            // Reset all 6 neighbor-free flags for cells hit in this scan (runs after Phase 2 so
            // current-scan hits never inherit neighbor-free bits from the same scan's rays).
            let wi = p >> 6;
            let clear_m = !(1u64 << (p & 63));
            self.adj_free_bits[0][wi] &= clear_m;
            self.adj_free_bits[1][wi] &= clear_m;
            self.adj_free_bits[2][wi] &= clear_m;
            self.adj_free_bits[3][wi] &= clear_m;
            self.adj_free_bits[4][wi] &= clear_m;
            self.adj_free_bits[5][wi] &= clear_m;
            self.apply_hit_phys(p);
        }

        if self.inflation_dirty {
            self.rebuild_inflated();
        }

        self.scan_seq = next_scan;
        self.generation += 1;
        self.meta()
    }

    // Zero-HashMap 64-bit word-parallel bitwise OR updating `adj_free_bits[0..6]` for all
    // occupied cells adjacent to free rays in `dirty_ray_words`. Current-scan hits are cleared
    // right afterwards in the `hit_cells` pass, keeping semantics bit-identical.
    fn update_stale_adj_free_from_rays(&mut self) {
        let sx = self.sx;
        let sy = self.sy;
        let sz = self.sz;
        let plane = self.plane_xy;
        let div_plane = self.div_plane;
        let div_sx = self.div_sx;
        let rx = self.ring[0];
        let ry = self.ring[1];
        let rz = self.ring[2];
        let occ_bits = &self.occupied_bits;
        let ray_mask = &self.ray_seen_mask;
        let free_bits = &self.known_free_bits;
        let adj = &mut self.adj_free_bits;
        for &wi_u32 in &self.dirty_ray_words {
            let wi = wi_u32 as usize;
            let w_free = ray_mask[wi] & free_bits[wi];
            if w_free == 0 {
                continue;
            }
            let base = wi << 6;
            let pz0 = div_plane.div(base);
            let rem0 = base - pz0 * plane;
            let py0 = div_sx.div(rem0);
            let px0 = rem0 - py0 * sx;
            if px0 > 0
                && px0 + 64 < sx
                && py0 > 0
                && py0 + 1 < sy
                && pz0 > 0
                && pz0 + 1 < sz
            {
                let mut m_mx = w_free & read_u64_at_bit(occ_bits, base + 1);
                if m_mx != 0 {
                    if rx > px0 && rx <= px0 + 64 {
                        m_mx &= !(1u64 << (rx - px0 - 1));
                    }
                    if m_mx != 0 {
                        or_u64_at_bit(&mut adj[0], base + 1, m_mx);
                    }
                }
                let mut m_px = w_free & read_u64_at_bit(occ_bits, base - 1);
                if m_px != 0 {
                    if rx >= px0 && rx < px0 + 64 {
                        m_px &= !(1u64 << (rx - px0));
                    }
                    if m_px != 0 {
                        or_u64_at_bit(&mut adj[1], base - 1, m_px);
                    }
                }
                if py0 + 1 != ry {
                    let m_my = w_free & read_u64_at_bit(occ_bits, base + sx);
                    if m_my != 0 {
                        or_u64_at_bit(&mut adj[2], base + sx, m_my);
                    }
                }
                if py0 != ry {
                    let m_py = w_free & read_u64_at_bit(occ_bits, base - sx);
                    if m_py != 0 {
                        or_u64_at_bit(&mut adj[3], base - sx, m_py);
                    }
                }
                if pz0 + 1 != rz {
                    let m_mz = w_free & read_u64_at_bit(occ_bits, base + plane);
                    if m_mz != 0 {
                        or_u64_at_bit(&mut adj[4], base + plane, m_mz);
                    }
                }
                if pz0 != rz {
                    let m_pz = w_free & read_u64_at_bit(occ_bits, base - plane);
                    if m_pz != 0 {
                        or_u64_at_bit(&mut adj[5], base - plane, m_pz);
                    }
                }
            } else if sx >= 64 && py0 > 0 && py0 + 2 < sy && pz0 > 0 && pz0 + 1 < sz {
                let split = sx - px0;
                let first_row_mask = if split >= 64 {
                    u64::MAX
                } else {
                    (1u64 << split) - 1
                };
                let second_row_mask = !first_row_mask;
                let row0_base = (pz0 * sy + py0) * sx;

                let mask_end_x = if split <= 64 {
                    1u64 << (split - 1)
                } else {
                    0
                };
                if (w_free & mask_end_x) != 0 && rx != 0 && test_bit(occ_bits, row0_base) {
                    set_bit(&mut adj[0], row0_base);
                }
                let mut ok_mx = !mask_end_x;
                if rx > px0 && rx - px0 - 1 < split.min(64) {
                    ok_mx &= !(1u64 << (rx - px0 - 1));
                }
                if split < 64 && rx >= 1 && split + rx - 1 < 64 {
                    ok_mx &= !(1u64 << (split + rx - 1));
                }
                let m_mx = (w_free & ok_mx) & read_u64_at_bit(occ_bits, base + 1);
                if m_mx != 0 {
                    or_u64_at_bit(&mut adj[0], base + 1, m_mx);
                }

                let mut mask_start_x = 0u64;
                if px0 == 0 {
                    mask_start_x |= 1u64;
                    if (w_free & 1u64) != 0
                        && rx != 0
                        && test_bit(occ_bits, row0_base + sx - 1)
                    {
                        set_bit(&mut adj[1], row0_base + sx - 1);
                    }
                }
                if split < 64 {
                    let sb = 1u64 << split;
                    mask_start_x |= sb;
                    if (w_free & sb) != 0
                        && rx != 0
                        && test_bit(occ_bits, row0_base + sx + sx - 1)
                    {
                        set_bit(&mut adj[1], row0_base + sx + sx - 1);
                    }
                }
                let mut ok_px = !mask_start_x;
                if rx >= px0 && rx - px0 < split.min(64) {
                    ok_px &= !(1u64 << (rx - px0));
                }
                if split < 64 && split + rx < 64 {
                    ok_px &= !(1u64 << (split + rx));
                }
                let m_px = (w_free & ok_px) & read_u64_at_bit(occ_bits, base - 1);
                if m_px != 0 {
                    or_u64_at_bit(&mut adj[1], base - 1, m_px);
                }

                let ok_my = (if py0 + 1 != ry { first_row_mask } else { 0 })
                    | (if py0 + 2 != ry { second_row_mask } else { 0 });
                if ok_my != 0 {
                    let m_my = (w_free & ok_my) & read_u64_at_bit(occ_bits, base + sx);
                    if m_my != 0 {
                        or_u64_at_bit(&mut adj[2], base + sx, m_my);
                    }
                }
                let ok_py = (if py0 != ry { first_row_mask } else { 0 })
                    | (if py0 + 1 != ry { second_row_mask } else { 0 });
                if ok_py != 0 {
                    let m_py = (w_free & ok_py) & read_u64_at_bit(occ_bits, base - sx);
                    if m_py != 0 {
                        or_u64_at_bit(&mut adj[3], base - sx, m_py);
                    }
                }
                if pz0 + 1 != rz {
                    let m_mz = w_free & read_u64_at_bit(occ_bits, base + plane);
                    if m_mz != 0 {
                        or_u64_at_bit(&mut adj[4], base + plane, m_mz);
                    }
                }
                if pz0 != rz {
                    let m_pz = w_free & read_u64_at_bit(occ_bits, base - plane);
                    if m_pz != 0 {
                        or_u64_at_bit(&mut adj[5], base - plane, m_pz);
                    }
                }
            } else {
                let mut m = w_free;
                while m != 0 {
                    let tz = m.trailing_zeros() as usize;
                    m &= m - 1;
                    let np = base + tz;
                    let pz = div_plane.div(np);
                    let rem = np - pz * plane;
                    let py = div_sx.div(rem);
                    let px = rem - py * sx;
                    let row_base = pz * plane + py * sx;

                    let px_p = if px + 1 == sx { 0 } else { px + 1 };
                    if px_p != rx {
                        let p = row_base + px_p;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[0], p);
                        }
                    }
                    if px != rx {
                        let px_m = if px == 0 { sx - 1 } else { px - 1 };
                        let p = row_base + px_m;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[1], p);
                        }
                    }
                    let py_p = if py + 1 == sy { 0 } else { py + 1 };
                    if py_p != ry {
                        let p = pz * plane + py_p * sx + px;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[2], p);
                        }
                    }
                    if py != ry {
                        let py_m = if py == 0 { sy - 1 } else { py - 1 };
                        let p = pz * plane + py_m * sx + px;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[3], p);
                        }
                    }
                    let pz_p = if pz + 1 == sz { 0 } else { pz + 1 };
                    if pz_p != rz {
                        let p = pz_p * plane + py * sx + px;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[4], p);
                        }
                    }
                    if pz != rz {
                        let pz_m = if pz == 0 { sz - 1 } else { pz - 1 };
                        let p = pz_m * plane + py * sx + px;
                        if test_bit(occ_bits, p) {
                            set_bit(&mut adj[5], p);
                        }
                    }
                }
            }
        }
    }

    fn clip_ray_to_window(
        &self,
        ox: f64,
        oy: f64,
        oz: f64,
        ex: f64,
        ey: f64,
        ez: f64,
    ) -> Option<(f64, f64, f64)> {
        let res = self.cfg.resolution_m;
        let min_b = [
            self.origin_cell[0] as f64 * res,
            self.origin_cell[1] as f64 * res,
            self.origin_cell[2] as f64 * res,
        ];
        let max_b = [
            (self.origin_cell[0] + self.sx as i32) as f64 * res,
            (self.origin_cell[1] + self.sy as i32) as f64 * res,
            (self.origin_cell[2] + self.sz as i32) as f64 * res,
        ];
        let orig = [ox, oy, oz];
        let dir = [ex - ox, ey - oy, ez - oz];
        let mut exit_t = f64::MAX;
        for a in 0..3 {
            if dir[a].abs() > 1e-12 {
                let t1 = (max_b[a] - orig[a]) / dir[a];
                let t2 = (min_b[a] - orig[a]) / dir[a];
                if t1 > 0.0 && t1 < exit_t {
                    exit_t = t1;
                }
                if t2 > 0.0 && t2 < exit_t {
                    exit_t = t2;
                }
            }
        }
        if !exit_t.is_finite() || exit_t >= f64::MAX * 0.5 || exit_t <= 1e-3 {
            return None;
        }
        let t = (exit_t - 1e-3).clamp(0.0, 1.0);
        Some((ox + dir[0] * t, oy + dir[1] * t, oz + dir[2] * t))
    }
}
