#![forbid(unsafe_code)]

use crate::common::{fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult};

const LOG_ODDS_SCALE: f64 = 256.0;
const UNKNOWN_LOG_ODDS_OFFSET: f64 = 0.01;
const MAP_BOUNDARY_EPSILON: f64 = 1.0e-4;
const BITS_PER_WORD: usize = 64;
const MAX_CELLS: u64 = 64 * 1024 * 1024;

pub const OCCUPANCY_UNKNOWN: u8 = 0;
pub const OCCUPANCY_FREE: u8 = 1;
pub const OCCUPANCY_OCCUPIED: u8 = 2;

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LtMapRollingOccConfig {
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub roll_margin_x: i32,
    pub roll_margin_y: i32,
    pub roll_margin_z: i32,
    pub resolution_m: f64,
    pub max_ray_range_m: f64,
    pub hit_log_odds: f64,
    pub miss_log_odds: f64,
    pub min_log_odds: f64,
    pub max_log_odds: f64,
    pub occupied_probability: f64,
    pub inflation_radius_m: f64,
    pub inflation_z_up_m: f64,
    pub inflation_z_down_m: f64,
    pub ground_height_m: f64,
    pub local_update_range_x_m: f64,
    pub local_update_range_y_m: f64,
    pub local_update_range_z_m: f64,
    pub decay_after_ns: i64,
    pub decay_factor: f64,
    pub auto_roll: u8,
    pub reject_out_of_order: u8,
    pub _pad: [u8; 6],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapCollisionHitBounds {
    pub cell_index: u32,
    pub _pad: u32,
    pub min_x: f64,
    pub min_y: f64,
    pub min_z: f64,
    pub max_x: f64,
    pub max_y: f64,
    pub max_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapRollingOccUpdateStats {
    pub input_points: usize,
    pub accepted_points: usize,
    pub rejected_points: usize,
    pub unique_rays: usize,
    pub free_updates: usize,
    pub hit_updates: usize,
    pub rolled_out_cells: usize,
    pub decayed_cells: usize,
    pub generation: u64,
    pub rolled: u8,
    pub _pad: [u8; 7],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapRollingOccFrameParams {
    pub stamp_ns: i64,
    pub decay_stamp_ns: i64,
    pub sensor_origin_x_m: f64,
    pub sensor_origin_y_m: f64,
    pub sensor_origin_z_m: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMapObservedFreeParams {
    pub half_m: f64,
    pub min_bound_x: f64,
    pub min_bound_y: f64,
    pub min_bound_z: f64,
    pub max_bound_x: f64,
    pub max_bound_y: f64,
    pub max_bound_z: f64,
    pub map_min_x: i64,
    pub map_min_y: i64,
    pub map_min_z: i64,
    pub min_key_x: i32,
    pub max_key_x: i32,
    pub min_key_y: i32,
    pub max_key_y: i32,
    pub min_key_z: i32,
    pub max_key_z: i32,
}

impl LtMapObservedFreeParams {
    #[inline]
    pub fn contains_key(&self, vx: i32, vy: i32, vz: i32) -> bool {
        vx >= self.min_key_x
            && vx <= self.max_key_x
            && vy >= self.min_key_y
            && vy <= self.max_key_y
            && vz >= self.min_key_z
            && vz <= self.max_key_z
    }
}

#[derive(Clone, Debug, Default)]
pub struct RollingOccupancyCellChunk {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub generation: u64,
    pub resolution_m: f32,
    pub center_x_m: Vec<f32>,
    pub center_y_m: Vec<f32>,
    pub center_z_m: Vec<f32>,
    pub log_odds_q8: Vec<i16>,
    pub hit_count: Vec<u16>,
    pub miss_count: Vec<u16>,
    pub state: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct RollingOccupancySnapshot {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub generation: u64,
    pub resolution_m: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub origin_x_m: f64,
    pub origin_y_m: f64,
    pub origin_z_m: f64,
    pub state: Vec<u8>,
    pub log_odds_q8: Vec<i16>,
}

#[derive(Clone, Debug)]
pub struct RollingInflatedSnapshot {
    pub frame_id: String,
    pub stamp_ns: i64,
    pub generation: u64,
    pub resolution_m: f64,
    pub size_x: i32,
    pub size_y: i32,
    pub size_z: i32,
    pub origin_x_m: f64,
    pub origin_y_m: f64,
    pub origin_z_m: f64,
    pub occupied_cells: usize,
    pub occupied_bits: Vec<u8>,
    pub measured_occupied_bits: Vec<u8>,
    pub known_free_bits: Vec<u8>,
    pub hit_bounds: Vec<LtMapCollisionHitBounds>,
}

#[derive(Clone, Debug)]
pub struct RollingProject2DResult {
    pub rows: i32,
    pub cols: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub data: Vec<f32>,
}

#[derive(Clone, Copy, Debug)]
struct Cell {
    log_odds: f64,
    hits: u16,
    misses: u16,
    observed: bool,
    unresolved_hit: bool,
    ray_free: bool,
    has_hit_bounds: bool,
}

impl Cell {
    #[inline]
    fn unknown(min_log_odds: f64) -> Self {
        Self {
            log_odds: min_log_odds - UNKNOWN_LOG_ODDS_OFFSET,
            hits: 0,
            misses: 0,
            observed: false,
            unresolved_hit: false,
            ray_free: false,
            has_hit_bounds: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct CellCoord {
    x: i32,
    y: i32,
    z: i32,
}

#[derive(Clone, Copy, Debug)]
struct InflationSpan {
    dy: i32,
    x_min: i32,
    x_max: i32,
}

#[inline]
fn bit_word_count(cell_count: usize) -> usize {
    cell_count.div_ceil(BITS_PER_WORD)
}

#[inline]
fn packed_byte_count(cell_count: usize) -> usize {
    cell_count.div_ceil(8)
}

#[inline]
fn set_bit(bits: &mut [u64], index: usize, value: bool) {
    let word = index / BITS_PER_WORD;
    let mask = 1u64 << (index % BITS_PER_WORD);
    if value {
        bits[word] |= mask;
    } else {
        bits[word] &= !mask;
    }
}

#[inline]
fn bit_set(bits: &[u64], index: usize) -> bool {
    (bits[index / BITS_PER_WORD] & (1u64 << (index % BITS_PER_WORD))) != 0
}

#[inline]
fn count_set_bits(bits: &[u64]) -> usize {
    bits.iter().map(|w| w.count_ones() as usize).sum()
}

#[inline]
fn for_each_set_bit<F: FnMut(usize)>(bits: &[u64], cell_count: usize, mut callback: F) {
    for (word_index, &w) in bits.iter().enumerate() {
        let mut word = w;
        if word == 0 {
            continue;
        }
        let base = word_index * BITS_PER_WORD;
        while word != 0 {
            let bit = word.trailing_zeros() as usize;
            let index = base + bit;
            if index < cell_count {
                callback(index);
            }
            word &= word - 1;
        }
    }
}

#[inline]
fn copy_bit_span(
    src: &[u64],
    mut src_bit: usize,
    dst: &mut [u8],
    mut dst_bit: usize,
    mut count: usize,
) {
    while count > 0 {
        let src_word = src_bit / BITS_PER_WORD;
        let src_off = src_bit % BITS_PER_WORD;
        let word = src[src_word];
        if word == 0 {
            let skip = count.min(BITS_PER_WORD - src_off);
            src_bit += skip;
            dst_bit += skip;
            count -= skip;
            continue;
        }
        let dst_byte = dst_bit / 8;
        let dst_off = dst_bit % 8;
        let chunk = count.min(BITS_PER_WORD - src_off).min(8 - dst_off);
        let mask = (1u64 << chunk) - 1;
        let bits = ((word >> src_off) & mask) as u8;
        if bits != 0 {
            dst[dst_byte] |= bits << dst_off;
        }
        src_bit += chunk;
        dst_bit += chunk;
        count -= chunk;
    }
}

#[inline]
fn quantize_log_odds(value: f64) -> i16 {
    (value * LOG_ODDS_SCALE)
        .round()
        .clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

#[inline]
fn probability(log_odds: f64) -> f64 {
    if log_odds >= 0.0 {
        1.0 / (1.0 + (-log_odds).exp())
    } else {
        let exp_pos = log_odds.exp();
        exp_pos / (1.0 + exp_pos)
    }
}

fn checked_cell_count(config: &LtMapRollingOccConfig) -> MapResult<usize> {
    let sx = config.size_x as u64;
    let sy = config.size_y as u64;
    let sz = config.size_z as u64;
    let xy = sx
        .checked_mul(sy)
        .ok_or_else(|| MapError::overflow("rolling occupancy grid cell count overflow"))?;
    let count = xy
        .checked_mul(sz)
        .ok_or_else(|| MapError::overflow("rolling occupancy grid cell count overflow"))?;
    if count > MAX_CELLS || count > usize::MAX as u64 {
        return Err(MapError::capacity(
            "rolling occupancy grid exceeds the 64M cell product limit",
        ));
    }
    Ok(count as usize)
}

pub struct RollingOccupancyGrid {
    config: LtMapRollingOccConfig,
    occupied_log_odds_threshold: f64,
    cells: Vec<Cell>,
    last_observed_ns: Vec<i64>,
    hit_bounds: FastHashMap<usize, LtMapCollisionHitBounds>,
    ray_total_counts: Vec<u32>,
    ray_hit_counts: Vec<u32>,
    touched_indices: Vec<usize>,
    ray_endpoint_bits: Vec<u64>,
    observed_bits: Vec<u64>,
    measured_occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    occupied_bits: Vec<u64>,
    inflation_counts: Vec<u16>,
    inflated_bits: Vec<u64>,
    inflation_spans: Vec<InflationSpan>,
    inflation_z_down: i32,
    inflation_z_up: i32,
    collision_dirty: bool,
    ring_x: i32,
    ring_y: i32,
    ring_z: i32,
    origin_x_m: f64,
    origin_y_m: f64,
    origin_z_m: f64,
    frame_id: String,
    stamp_ns: i64,
    generation: u64,
    last_rolled_out: RollingOccupancyCellChunk,
    last_stats: LtMapRollingOccUpdateStats,
}

impl RollingOccupancyGrid {
    pub fn validate_config(config: &LtMapRollingOccConfig) -> MapResult<usize> {
        if config.size_x <= 0 || config.size_y <= 0 || config.size_z <= 0 {
            return Err(MapError::invalid_arg(
                "rolling occupancy dimensions must be positive",
            ));
        }
        let count = checked_cell_count(config)?;
        if !(config.resolution_m > 0.0) || !config.resolution_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy resolution must be finite and positive",
            ));
        }
        if config.max_ray_range_m < 0.0 || !config.max_ray_range_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy max ray range must be finite and non-negative",
            ));
        }
        if !(config.hit_log_odds > 0.0)
            || !(config.miss_log_odds > 0.0)
            || !config.hit_log_odds.is_finite()
            || !config.miss_log_odds.is_finite()
            || !config.min_log_odds.is_finite()
            || !config.max_log_odds.is_finite()
            || !(config.min_log_odds < 0.0)
            || !(config.max_log_odds > 0.0)
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy log-odds configuration is invalid",
            ));
        }
        if !(config.occupied_probability > 0.5) || !(config.occupied_probability < 1.0) {
            return Err(MapError::invalid_arg(
                "rolling occupancy probability thresholds are invalid",
            ));
        }
        if !config.inflation_radius_m.is_finite()
            || config.inflation_radius_m < 0.0
            || !config.inflation_z_up_m.is_finite()
            || config.inflation_z_up_m < 0.0
            || !config.inflation_z_down_m.is_finite()
            || config.inflation_z_down_m < 0.0
            || !config.ground_height_m.is_finite()
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy inflation configuration is invalid",
            ));
        }
        if !config.local_update_range_x_m.is_finite()
            || !config.local_update_range_y_m.is_finite()
            || !config.local_update_range_z_m.is_finite()
            || config.local_update_range_x_m < 0.0
            || config.local_update_range_y_m < 0.0
            || config.local_update_range_z_m < 0.0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy local update ranges must be finite and non-negative",
            ));
        }
        let valid_margin = |margin: i32, size: i32| margin >= 0 && (margin as i64) * 2 < size as i64;
        if !valid_margin(config.roll_margin_x, config.size_x)
            || !valid_margin(config.roll_margin_y, config.size_y)
            || !valid_margin(config.roll_margin_z, config.size_z)
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy margins must leave a non-empty inner window",
            ));
        }
        if config.decay_after_ns < 0
            || !config.decay_factor.is_finite()
            || config.decay_factor < 0.0
            || config.decay_factor > 1.0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy decay configuration is invalid",
            ));
        }
        Ok(count)
    }

    pub fn new(config: LtMapRollingOccConfig) -> MapResult<Self> {
        let count = Self::validate_config(&config)?;
        let occupied_log_odds_threshold =
            (config.occupied_probability / (1.0 - config.occupied_probability)).ln();
        let xy_cells = ((config.inflation_radius_m / config.resolution_m - 1e-9).ceil()).max(0.0)
            as i32;
        let inflation_z_up =
            ((config.inflation_z_up_m / config.resolution_m - 1e-9).ceil()).max(0.0) as i32;
        let inflation_z_down =
            ((config.inflation_z_down_m / config.resolution_m - 1e-9).ceil()).max(0.0) as i32;

        let radius_sq = config.inflation_radius_m * config.inflation_radius_m;
        let z_span = (inflation_z_down as usize) + (inflation_z_up as usize) + 1;
        let mut inflation_spans = Vec::new();
        let mut footprint_cells = 0usize;
        for y in -xy_cells..=xy_cells {
            let mut found = false;
            let mut x_min = 0;
            let mut x_max = -1;
            let dy = (y as f64) * config.resolution_m;
            let dy_sq = dy * dy;
            for x in -xy_cells..=xy_cells {
                let dx = (x as f64) * config.resolution_m;
                if dx * dx + dy_sq < radius_sq {
                    if !found {
                        x_min = x;
                        found = true;
                    }
                    x_max = x;
                }
            }
            if found {
                inflation_spans.push(InflationSpan { dy: y, x_min, x_max });
                footprint_cells += ((x_max - x_min + 1) as usize) * z_span;
            }
        }
        if footprint_cells > u16::MAX as usize {
            return Err(MapError::capacity(
                "rolling occupancy inflation footprint is too large",
            ));
        }

        let words = bit_word_count(count);
        let mut grid = Self {
            config,
            occupied_log_odds_threshold,
            cells: vec![Cell::unknown(config.min_log_odds); count],
            last_observed_ns: if config.decay_after_ns > 0 {
                vec![0i64; count]
            } else {
                Vec::new()
            },
            hit_bounds: fast_map_with_capacity(256),
            ray_total_counts: vec![0u32; count],
            ray_hit_counts: vec![0u32; count],
            touched_indices: Vec::new(),
            ray_endpoint_bits: vec![0u64; words],
            observed_bits: vec![0u64; words],
            measured_occupied_bits: vec![0u64; words],
            known_free_bits: vec![0u64; words],
            occupied_bits: vec![0u64; words],
            inflation_counts: vec![0u16; count],
            inflated_bits: vec![0u64; words],
            inflation_spans,
            inflation_z_down,
            inflation_z_up,
            collision_dirty: false,
            ring_x: 0,
            ring_y: 0,
            ring_z: 0,
            origin_x_m: 0.0,
            origin_y_m: 0.0,
            origin_z_m: 0.0,
            frame_id: "map".to_string(),
            stamp_ns: 0,
            generation: 1,
            last_rolled_out: RollingOccupancyCellChunk {
                frame_id: "map".to_string(),
                resolution_m: config.resolution_m as f32,
                ..Default::default()
            },
            last_stats: LtMapRollingOccUpdateStats::default(),
        };
        grid.initialize_origin(0.0, 0.0, 0.0);
        Ok(grid)
    }

    fn initialize_origin(&mut self, center_x_m: f64, center_y_m: f64, center_z_m: f64) {
        let res = self.config.resolution_m;
        let minimum = |center: f64, size: i32| {
            ((center - 0.5 * (size as f64) * res) / res).floor() * res
        };
        self.origin_x_m = minimum(center_x_m, self.config.size_x);
        self.origin_y_m = minimum(center_y_m, self.config.size_y);
        self.origin_z_m = minimum(center_z_m, self.config.size_z);
    }

    pub fn reset(
        &mut self,
        frame_id: &str,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
    ) -> MapResult<()> {
        if frame_id.is_empty()
            || !center_x_m.is_finite()
            || !center_y_m.is_finite()
            || !center_z_m.is_finite()
            || stamp_ns < 0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy reset arguments are invalid",
            ));
        }
        let unknown = Cell::unknown(self.config.min_log_odds);
        self.cells.fill(unknown);
        if !self.last_observed_ns.is_empty() {
            self.last_observed_ns.fill(0);
        }
        self.hit_bounds.clear();
        self.ray_total_counts.fill(0);
        self.ray_hit_counts.fill(0);
        self.touched_indices.clear();
        self.ray_endpoint_bits.fill(0);
        self.observed_bits.fill(0);
        self.measured_occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.occupied_bits.fill(0);
        self.inflation_counts.fill(0);
        self.inflated_bits.fill(0);
        self.collision_dirty = false;
        self.ring_x = 0;
        self.ring_y = 0;
        self.ring_z = 0;
        self.initialize_origin(center_x_m, center_y_m, center_z_m);
        self.frame_id = frame_id.to_string();
        self.stamp_ns = stamp_ns;
        self.generation += 1;
        self.last_rolled_out = RollingOccupancyCellChunk {
            frame_id: self.frame_id.clone(),
            stamp_ns: 0,
            generation: self.generation,
            resolution_m: self.config.resolution_m as f32,
            ..Default::default()
        };
        self.last_stats = LtMapRollingOccUpdateStats {
            generation: self.generation,
            ..Default::default()
        };
        Ok(())
    }

    #[inline]
    fn world_to_cell(&self, x_m: f64, y_m: f64, z_m: f64) -> Option<CellCoord> {
        if !x_m.is_finite() || !y_m.is_finite() || !z_m.is_finite() {
            return None;
        }
        let res = self.config.resolution_m;
        let max_x_m = self.origin_x_m + (self.config.size_x as f64) * res;
        let max_y_m = self.origin_y_m + (self.config.size_y as f64) * res;
        let max_z_m = self.origin_z_m + (self.config.size_z as f64) * res;
        if x_m < self.origin_x_m + MAP_BOUNDARY_EPSILON
            || y_m < self.origin_y_m + MAP_BOUNDARY_EPSILON
            || z_m < self.origin_z_m + MAP_BOUNDARY_EPSILON
            || x_m > max_x_m - MAP_BOUNDARY_EPSILON
            || y_m > max_y_m - MAP_BOUNDARY_EPSILON
            || z_m > max_z_m - MAP_BOUNDARY_EPSILON
        {
            return None;
        }
        let logical = |val: f64, origin: f64| -> i64 {
            ((val / res).floor() as i64) - ((origin / res).round() as i64)
        };
        let x = logical(x_m, self.origin_x_m);
        let y = logical(y_m, self.origin_y_m);
        let z = logical(z_m, self.origin_z_m);
        if x < 0
            || x >= self.config.size_x as i64
            || y < 0
            || y >= self.config.size_y as i64
            || z < 0
            || z >= self.config.size_z as i64
        {
            return None;
        }
        Some(CellCoord {
            x: x as i32,
            y: y as i32,
            z: z as i32,
        })
    }

    #[inline]
    fn physical_index(&self, logical: CellCoord) -> usize {
        let mut px = logical.x + self.ring_x;
        if px >= self.config.size_x {
            px -= self.config.size_x;
        }
        let mut py = logical.y + self.ring_y;
        if py >= self.config.size_y {
            py -= self.config.size_y;
        }
        let mut pz = logical.z + self.ring_z;
        if pz >= self.config.size_z {
            pz -= self.config.size_z;
        }
        ((pz as usize) * (self.config.size_y as usize) + (py as usize))
            * (self.config.size_x as usize)
            + (px as usize)
    }

    #[inline]
    fn physical_to_logical(&self, physical: usize) -> CellCoord {
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let plane = sx * sy;
        let pz = (physical / plane) as i32;
        let rem = physical % plane;
        let py = (rem / sx) as i32;
        let px = (rem % sx) as i32;
        CellCoord {
            x: (px - self.ring_x).rem_euclid(self.config.size_x),
            y: (py - self.ring_y).rem_euclid(self.config.size_y),
            z: (pz - self.ring_z).rem_euclid(self.config.size_z),
        }
    }

    #[inline]
    fn state_for(&self, cell: &Cell) -> u8 {
        if !cell.observed {
            return OCCUPANCY_UNKNOWN;
        }
        if cell.unresolved_hit || cell.log_odds > self.occupied_log_odds_threshold {
            return OCCUPANCY_OCCUPIED;
        }
        if cell.ray_free {
            OCCUPANCY_FREE
        } else {
            OCCUPANCY_UNKNOWN
        }
    }

    fn update_inflation(&mut self, occupied: CellCoord, delta: i32) -> MapResult<()> {
        if self.inflation_spans.is_empty() {
            return Ok(());
        }
        let z_lo = (occupied.z - self.inflation_z_down).max(0);
        let z_hi = (occupied.z + self.inflation_z_up).min(self.config.size_z - 1);
        if z_lo > z_hi {
            return Ok(());
        }
        let sx = self.config.size_x;
        let sy = self.config.size_y;
        let sz = self.config.size_z;
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let wrap_x = sx - self.ring_x;

        let apply_span = |counts: &mut [u16],
                          inflated_bits: &mut [u64],
                          dirty: &mut bool,
                          row_base: usize,
                          px_begin: i32,
                          px_end: i32|
         -> MapResult<()> {
            if delta > 0 {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c == u16::MAX {
                        return Err(MapError::overflow(
                            "rolling occupancy inflation count overflow",
                        ));
                    }
                    counts[idx] = c + 1;
                    if c == 0 {
                        set_bit(inflated_bits, idx, true);
                        *dirty = true;
                    }
                }
            } else {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c > 0 {
                        let next = c - 1;
                        counts[idx] = next;
                        if next == 0 {
                            set_bit(inflated_bits, idx, false);
                            *dirty = true;
                        }
                    }
                }
            }
            Ok(())
        };

        for span in &self.inflation_spans {
            let ty = occupied.y + span.dy;
            if ty < 0 || ty >= sy {
                continue;
            }
            let tx_lo = (occupied.x + span.x_min).max(0);
            let tx_hi = (occupied.x + span.x_max).min(sx - 1);
            if tx_lo > tx_hi {
                continue;
            }
            let mut py = ty + self.ring_y;
            if py >= sy {
                py -= sy;
            }
            let py_off = (py as usize) * sx_u;
            for tz in z_lo..=z_hi {
                let mut pz = tz + self.ring_z;
                if pz >= sz {
                    pz -= sz;
                }
                let row_base = (pz as usize) * plane + py_off;
                if tx_hi < wrap_x {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        tx_hi + self.ring_x,
                    )?;
                } else if tx_lo >= wrap_x {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo - wrap_x,
                        tx_hi - wrap_x,
                    )?;
                } else {
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        sx - 1,
                    )?;
                    apply_span(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        0,
                        tx_hi - wrap_x,
                    )?;
                }
            }
        }
        Ok(())
    }

    fn refresh_membership(&mut self, physical: usize) -> MapResult<()> {
        let cell = self.cells[physical];
        let was_occupied = bit_set(&self.occupied_bits, physical);
        let state = self.state_for(&cell);
        let is_occupied = state == OCCUPANCY_OCCUPIED;
        set_bit(&mut self.observed_bits, physical, cell.observed);
        let measured_occupied = is_occupied;
        let known_free = state == OCCUPANCY_FREE;
        self.collision_dirty = self.collision_dirty
            || bit_set(&self.measured_occupied_bits, physical) != measured_occupied
            || bit_set(&self.known_free_bits, physical) != known_free;
        set_bit(&mut self.measured_occupied_bits, physical, measured_occupied);
        set_bit(&mut self.known_free_bits, physical, known_free);
        if !is_occupied && cell.has_hit_bounds {
            self.hit_bounds.remove(&physical);
            self.cells[physical].has_hit_bounds = false;
        }
        if was_occupied != is_occupied {
            let logical = self.physical_to_logical(physical);
            self.update_inflation(logical, if is_occupied { 1 } else { -1 })?;
            set_bit(&mut self.occupied_bits, physical, is_occupied);
        }
        Ok(())
    }

    fn chunk_from_physical_indices(
        &self,
        indices: &[usize],
        stamp_ns: i64,
        generation: u64,
    ) -> RollingOccupancyCellChunk {
        let mut chunk = RollingOccupancyCellChunk {
            frame_id: self.frame_id.clone(),
            stamp_ns,
            generation,
            resolution_m: self.config.resolution_m as f32,
            center_x_m: Vec::with_capacity(indices.len()),
            center_y_m: Vec::with_capacity(indices.len()),
            center_z_m: Vec::with_capacity(indices.len()),
            log_odds_q8: Vec::with_capacity(indices.len()),
            hit_count: Vec::with_capacity(indices.len()),
            miss_count: Vec::with_capacity(indices.len()),
            state: Vec::with_capacity(indices.len()),
        };
        let res = self.config.resolution_m;
        for &physical in indices {
            if physical >= self.cells.len() {
                continue;
            }
            let cell = &self.cells[physical];
            if !cell.observed {
                continue;
            }
            let logical = self.physical_to_logical(physical);
            chunk
                .center_x_m
                .push((self.origin_x_m + (logical.x as f64 + 0.5) * res) as f32);
            chunk
                .center_y_m
                .push((self.origin_y_m + (logical.y as f64 + 0.5) * res) as f32);
            chunk
                .center_z_m
                .push((self.origin_z_m + (logical.z as f64 + 0.5) * res) as f32);
            chunk.log_odds_q8.push(quantize_log_odds(cell.log_odds));
            chunk.hit_count.push(cell.hits);
            chunk.miss_count.push(cell.misses);
            chunk.state.push(self.state_for(cell));
        }
        chunk
    }

    fn roll_by(
        &mut self,
        shift_x: i32,
        shift_y: i32,
        shift_z: i32,
        stamp_ns: i64,
        commit_revision: bool,
    ) -> RollingOccupancyCellChunk {
        if shift_x == 0 && shift_y == 0 && shift_z == 0 {
            return RollingOccupancyCellChunk {
                frame_id: self.frame_id.clone(),
                stamp_ns,
                generation: self.generation,
                resolution_m: self.config.resolution_m as f32,
                ..Default::default()
            };
        }

        let full_reset = shift_x.unsigned_abs() >= self.config.size_x as u32
            || shift_y.unsigned_abs() >= self.config.size_y as u32
            || shift_z.unsigned_abs() >= self.config.size_z as u32;

        let mut outgoing = Vec::new();
        if full_reset {
            outgoing.reserve(count_set_bits(&self.observed_bits));
            for_each_set_bit(&self.observed_bits, self.cells.len(), |physical| {
                outgoing.push(physical);
            });
        } else {
            let sizes = [self.config.size_x, self.config.size_y, self.config.size_z];
            let shifts = [shift_x, shift_y, shift_z];
            let mut clear_bits = vec![0u64; bit_word_count(self.cells.len())];
            for dim in 0..3 {
                let shift = shifts[dim];
                let count = shift.abs();
                let dim_a = (dim + 1) % 3;
                let dim_b = (dim + 2) % 3;
                for k in 0..count {
                    let cleared = if shift > 0 { k } else { sizes[dim] - 1 - k };
                    for a in 0..sizes[dim_a] {
                        for b in 0..sizes[dim_b] {
                            let mut c = [0i32; 3];
                            c[dim] = cleared;
                            c[dim_a] = a;
                            c[dim_b] = b;
                            let physical = self.physical_index(CellCoord {
                                x: c[0],
                                y: c[1],
                                z: c[2],
                            });
                            if !bit_set(&clear_bits, physical) {
                                set_bit(&mut clear_bits, physical, true);
                                outgoing.push(physical);
                            }
                        }
                    }
                }
            }
        }

        let chunk = self.chunk_from_physical_indices(&outgoing, stamp_ns, self.generation + 1);
        let unknown = Cell::unknown(self.config.min_log_odds);

        if full_reset {
            self.cells.fill(unknown);
            if !self.last_observed_ns.is_empty() {
                self.last_observed_ns.fill(0);
            }
            self.hit_bounds.clear();
            self.ray_total_counts.fill(0);
            self.ray_hit_counts.fill(0);
            self.observed_bits.fill(0);
            self.measured_occupied_bits.fill(0);
            self.known_free_bits.fill(0);
            self.occupied_bits.fill(0);
            self.inflation_counts.fill(0);
            self.inflated_bits.fill(0);
        } else {
            let sx = self.config.size_x;
            let sy = self.config.size_y;
            let sz = self.config.size_z;
            let keep_x_lo = shift_x.max(0);
            let keep_x_hi = (sx - 1).min(sx + shift_x - 1);
            let keep_y_lo = shift_y.max(0);
            let keep_y_hi = (sy - 1).min(sy + shift_y - 1);
            let keep_z_lo = shift_z.max(0);
            let keep_z_hi = (sz - 1).min(sz + shift_z - 1);
            let sx_u = sx as usize;
            let plane = sx_u * (sy as usize);
            let wrap_x = sx - self.ring_x;
            let track_decay = !self.last_observed_ns.is_empty();

            let decrement_span = |counts: &mut [u16],
                                  inflated_bits: &mut [u64],
                                  row_base: usize,
                                  px_begin: i32,
                                  px_end: i32| {
                for px in px_begin..=px_end {
                    let idx = row_base + px as usize;
                    let c = counts[idx];
                    if c > 0 {
                        let next = c - 1;
                        counts[idx] = next;
                        if next == 0 {
                            set_bit(inflated_bits, idx, false);
                        }
                    }
                }
            };

            for &index in &outgoing {
                if self.cells[index].has_hit_bounds {
                    self.hit_bounds.remove(&index);
                }
                if bit_set(&self.occupied_bits, index) && !self.inflation_spans.is_empty() {
                    let occupied = self.physical_to_logical(index);
                    let z_lo = keep_z_lo.max(occupied.z - self.inflation_z_down);
                    let z_hi = keep_z_hi.min(occupied.z + self.inflation_z_up);
                    if z_lo <= z_hi {
                        for span in &self.inflation_spans {
                            let ty = occupied.y + span.dy;
                            if ty < keep_y_lo || ty > keep_y_hi {
                                continue;
                            }
                            let tx_lo = keep_x_lo.max(occupied.x + span.x_min);
                            let tx_hi = keep_x_hi.min(occupied.x + span.x_max);
                            if tx_lo > tx_hi {
                                continue;
                            }
                            let mut py = ty + self.ring_y;
                            if py >= sy {
                                py -= sy;
                            }
                            let py_off = (py as usize) * sx_u;
                            for tz in z_lo..=z_hi {
                                let mut pz = tz + self.ring_z;
                                if pz >= sz {
                                    pz -= sz;
                                }
                                let row_base = (pz as usize) * plane + py_off;
                                if tx_hi < wrap_x {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo + self.ring_x,
                                        tx_hi + self.ring_x,
                                    );
                                } else if tx_lo >= wrap_x {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo - wrap_x,
                                        tx_hi - wrap_x,
                                    );
                                } else {
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        tx_lo + self.ring_x,
                                        sx - 1,
                                    );
                                    decrement_span(
                                        &mut self.inflation_counts,
                                        &mut self.inflated_bits,
                                        row_base,
                                        0,
                                        tx_hi - wrap_x,
                                    );
                                }
                            }
                        }
                    }
                }
                self.cells[index] = unknown;
                if track_decay {
                    self.last_observed_ns[index] = 0;
                }
                set_bit(&mut self.observed_bits, index, false);
                set_bit(&mut self.measured_occupied_bits, index, false);
                set_bit(&mut self.known_free_bits, index, false);
                set_bit(&mut self.occupied_bits, index, false);
                self.inflation_counts[index] = 0;
                set_bit(&mut self.inflated_bits, index, false);
                self.ray_total_counts[index] = 0;
                self.ray_hit_counts[index] = 0;
            }
        }

        self.origin_x_m += (shift_x as f64) * self.config.resolution_m;
        self.origin_y_m += (shift_y as f64) * self.config.resolution_m;
        self.origin_z_m += (shift_z as f64) * self.config.resolution_m;
        self.ring_x = (self.ring_x + shift_x).rem_euclid(self.config.size_x);
        self.ring_y = (self.ring_y + shift_y).rem_euclid(self.config.size_y);
        self.ring_z = (self.ring_z + shift_z).rem_euclid(self.config.size_z);
        self.stamp_ns = self.stamp_ns.max(stamp_ns);
        if commit_revision {
            self.generation += 1;
            self.collision_dirty = false;
        }
        self.last_rolled_out = chunk.clone();
        chunk
    }

    fn roll_to_center_impl(
        &mut self,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
        commit_revision: bool,
    ) -> MapResult<(RollingOccupancyCellChunk, bool)> {
        if !center_x_m.is_finite()
            || !center_y_m.is_finite()
            || !center_z_m.is_finite()
            || stamp_ns < 0
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy center is invalid",
            ));
        }
        let res = self.config.resolution_m;
        let current_cell = |val: f64, origin: f64| -> i64 {
            ((val / res).floor() as i64) - ((origin / res).round() as i64)
        };
        let shift_x = current_cell(center_x_m, self.origin_x_m) - (self.config.size_x / 2) as i64;
        let shift_y = current_cell(center_y_m, self.origin_y_m) - (self.config.size_y / 2) as i64;
        let shift_z = current_cell(center_z_m, self.origin_z_m) - (self.config.size_z / 2) as i64;
        let threshold_x = (self.config.size_x / 2 - self.config.roll_margin_x) as i64;
        let threshold_y = (self.config.size_y / 2 - self.config.roll_margin_y) as i64;
        let threshold_z = (self.config.size_z / 2 - self.config.roll_margin_z) as i64;
        if shift_x.abs() < threshold_x
            && shift_y.abs() < threshold_y
            && shift_z.abs() < threshold_z
        {
            return Ok((
                RollingOccupancyCellChunk {
                    frame_id: self.frame_id.clone(),
                    stamp_ns,
                    generation: self.generation,
                    resolution_m: self.config.resolution_m as f32,
                    ..Default::default()
                },
                false,
            ));
        }

        let desired_x = (center_x_m / res).floor() as i64 - (self.config.size_x / 2) as i64;
        let desired_y = (center_y_m / res).floor() as i64 - (self.config.size_y / 2) as i64;
        let desired_z = (center_z_m / res).floor() as i64 - (self.config.size_z / 2) as i64;
        let shift_x_64 = desired_x - (self.origin_x_m / res).round() as i64;
        let shift_y_64 = desired_y - (self.origin_y_m / res).round() as i64;
        let shift_z_64 = desired_z - (self.origin_z_m / res).round() as i64;
        let checked = |v: i64| -> MapResult<i32> {
            i32::try_from(v).map_err(|_| {
                MapError::overflow("rolling occupancy window shift exceeds int32 range")
            })
        };
        let chunk = self.roll_by(
            checked(shift_x_64)?,
            checked(shift_y_64)?,
            checked(shift_z_64)?,
            stamp_ns,
            commit_revision,
        );
        Ok((chunk, true))
    }

    pub fn roll_to_center(
        &mut self,
        center_x_m: f64,
        center_y_m: f64,
        center_z_m: f64,
        stamp_ns: i64,
    ) -> MapResult<RollingOccupancyCellChunk> {
        Ok(self
            .roll_to_center_impl(center_x_m, center_y_m, center_z_m, stamp_ns, true)?
            .0)
    }

    fn decay_internal(&mut self, now_ns: i64) -> MapResult<usize> {
        if self.config.decay_after_ns == 0 || now_ns <= 0 || self.last_observed_ns.is_empty() {
            return Ok(0);
        }
        let mut to_visit = Vec::new();
        for_each_set_bit(&self.observed_bits, self.cells.len(), |p| {
            to_visit.push(p);
        });
        let mut changed = 0usize;
        let unknown = Cell::unknown(self.config.min_log_odds);
        for physical in to_visit {
            let last_ns = self.last_observed_ns[physical];
            if !self.cells[physical].observed
                || last_ns <= 0
                || now_ns - last_ns < self.config.decay_after_ns
            {
                continue;
            }
            let previous = self.cells[physical].log_odds;
            self.cells[physical].log_odds *= self.config.decay_factor;
            if self.cells[physical].log_odds.abs() < 1.0 / LOG_ODDS_SCALE {
                let had_hit_bounds = self.cells[physical].has_hit_bounds;
                self.cells[physical] = unknown;
                self.cells[physical].has_hit_bounds = had_hit_bounds;
                self.last_observed_ns[physical] = 0;
            } else {
                self.last_observed_ns[physical] = now_ns;
            }
            self.refresh_membership(physical)?;
            if self.cells[physical].log_odds != previous {
                changed += 1;
            }
        }
        Ok(changed)
    }

    pub fn decay(&mut self, now_ns: i64) -> MapResult<usize> {
        if now_ns < 0 {
            return Err(MapError::invalid_arg(
                "rolling occupancy decay timestamp is invalid",
            ));
        }
        self.collision_dirty = false;
        let changed = self.decay_internal(now_ns)?;
        if self.collision_dirty {
            self.generation += 1;
        }
        self.collision_dirty = false;
        self.last_stats = LtMapRollingOccUpdateStats {
            decayed_cells: changed,
            generation: self.generation,
            ..Default::default()
        };
        Ok(changed)
    }

    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn trace_ray_free<F: FnMut(usize)>(
        size_x: i32,
        size_y: i32,
        size_z: i32,
        ring_x: i32,
        ring_y: i32,
        ring_z: i32,
        res: f64,
        max_steps: usize,
        origin_x_m: f64,
        origin_y_m: f64,
        origin_z_m: f64,
        sensor: CellCoord,
        end_x_m: f64,
        end_y_m: f64,
        end_z_m: f64,
        endpoint: CellCoord,
        mut callback: F,
    ) {
        if endpoint == sensor {
            return;
        }
        let mut current = endpoint;
        let size_x_u = size_x as usize;
        let size_y_u = size_y as usize;
        let mut px = current.x + ring_x;
        if px >= size_x {
            px -= size_x;
        }
        let mut py = current.y + ring_y;
        if py >= size_y {
            py -= size_y;
        }
        let mut pz = current.z + ring_z;
        if pz >= size_z {
            pz -= size_z;
        }

        let start_x = end_x_m / res;
        let start_y = end_y_m / res;
        let start_z = end_z_m / res;
        let dx = (origin_x_m - end_x_m) / res;
        let dy = (origin_y_m - end_y_m) / res;
        let dz = (origin_z_m - end_z_m) / res;

        let sign = |v: f64| -> i32 {
            if v == 0.0 {
                0
            } else if v < 0.0 {
                -1
            } else {
                1
            }
        };
        let integer_boundary = |val: f64, delta: f64| -> f64 {
            if delta > 0.0 {
                (val.floor() + 1.0 - val) / delta
            } else if delta < 0.0 {
                (val - val.floor()) / -delta
            } else {
                f64::INFINITY
            }
        };
        let step_x = sign(dx);
        let step_y = sign(dy);
        let step_z = sign(dz);
        let mut t_max_x = integer_boundary(start_x, dx);
        let mut t_max_y = integer_boundary(start_y, dy);
        let mut t_max_z = integer_boundary(start_z, dz);
        let t_delta_x = if dx == 0.0 {
            f64::INFINITY
        } else {
            (1.0 / dx).abs()
        };
        let t_delta_y = if dy == 0.0 {
            f64::INFINITY
        } else {
            (1.0 / dy).abs()
        };
        let t_delta_z = if dz == 0.0 {
            f64::INFINITY
        } else {
            (1.0 / dz).abs()
        };

        for visited in 0..=max_steps {
            if current == sensor {
                break;
            }
            if visited > 0 {
                let physical =
                    ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
                callback(physical);
            }
            if current.x == sensor.x {
                t_max_x = f64::INFINITY;
            }
            if current.y == sensor.y {
                t_max_y = f64::INFINITY;
            }
            if current.z == sensor.z {
                t_max_z = f64::INFINITY;
            }
            let crossing = t_max_x.min(t_max_y).min(t_max_z);
            let tolerance = 4.0 * f64::EPSILON * crossing.abs().max(1.0);
            if t_max_x - crossing <= tolerance {
                current.x += step_x;
                t_max_x += t_delta_x;
                px += step_x;
                if px == size_x {
                    px = 0;
                } else if px < 0 {
                    px = size_x - 1;
                }
            }
            if t_max_y - crossing <= tolerance {
                current.y += step_y;
                t_max_y += t_delta_y;
                py += step_y;
                if py == size_y {
                    py = 0;
                } else if py < 0 {
                    py = size_y - 1;
                }
            }
            if t_max_z - crossing <= tolerance {
                current.z += step_z;
                t_max_z += t_delta_z;
                pz += step_z;
                if pz == size_z {
                    pz = 0;
                } else if pz < 0 {
                    pz = size_z - 1;
                }
            }
            if current.x < 0
                || current.x >= size_x
                || current.y < 0
                || current.y >= size_y
                || current.z < 0
                || current.z >= size_z
            {
                break;
            }
        }
    }

    fn cleanup_touched(&mut self) {
        for &physical in &self.touched_indices {
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            self.ray_endpoint_bits[physical / BITS_PER_WORD] = 0;
        }
        self.touched_indices.clear();
    }

    pub fn update(
        &mut self,
        cloud: &CloudSlice<'_>,
        frame_id: &str,
        params: &LtMapRollingOccFrameParams,
    ) -> MapResult<LtMapRollingOccUpdateStats> {
        let incoming_frame = if frame_id.is_empty() { "map" } else { frame_id };
        if params.stamp_ns < 0
            || params.decay_stamp_ns < 0
            || !params.sensor_origin_x_m.is_finite()
            || !params.sensor_origin_y_m.is_finite()
            || !params.sensor_origin_z_m.is_finite()
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy observation metadata is invalid",
            ));
        }
        if incoming_frame != self.frame_id {
            return Err(MapError::invalid_arg(format!(
                "rolling occupancy frame mismatch: expected '{}', received '{}'",
                self.frame_id, incoming_frame
            )));
        }
        if self.config.reject_out_of_order != 0
            && params.stamp_ns > 0
            && self.stamp_ns > 0
            && params.stamp_ns < self.stamp_ns
        {
            return Err(MapError::invalid_arg(
                "rolling occupancy rejected an out-of-order observation",
            ));
        }
        let decay_stamp_ns = if params.decay_stamp_ns > 0 {
            params.decay_stamp_ns
        } else {
            params.stamp_ns
        };

        let mut stats = LtMapRollingOccUpdateStats {
            input_points: cloud.point_count,
            ..Default::default()
        };
        self.collision_dirty = false;

        if self.config.auto_roll != 0 {
            let (chunk, rolled) = self.roll_to_center_impl(
                params.sensor_origin_x_m,
                params.sensor_origin_y_m,
                params.sensor_origin_z_m,
                params.stamp_ns,
                false,
            )?;
            stats.rolled = u8::from(rolled);
            stats.rolled_out_cells = chunk.state.len();
        }
        stats.decayed_cells = self.decay_internal(decay_stamp_ns)?;

        self.touched_indices.clear();
        let wanted = cloud.point_count.saturating_mul(8);
        if self.touched_indices.capacity() < wanted {
            self.touched_indices
                .reserve(wanted - self.touched_indices.len());
        }

        let size_x = self.config.size_x;
        let size_y = self.config.size_y;
        let size_z = self.config.size_z;
        let res = self.config.resolution_m;
        let origin_x = self.origin_x_m;
        let origin_y = self.origin_y_m;
        let origin_z = self.origin_z_m;
        let max_x_m = origin_x + (size_x as f64) * res;
        let max_y_m = origin_y + (size_y as f64) * res;
        let max_z_m = origin_z + (size_z as f64) * res;
        let min_bound_x = origin_x + MAP_BOUNDARY_EPSILON;
        let min_bound_y = origin_y + MAP_BOUNDARY_EPSILON;
        let min_bound_z = origin_z + MAP_BOUNDARY_EPSILON;
        let max_bound_x = max_x_m - MAP_BOUNDARY_EPSILON;
        let max_bound_y = max_y_m - MAP_BOUNDARY_EPSILON;
        let max_bound_z = max_z_m - MAP_BOUNDARY_EPSILON;
        let map_min_x = (origin_x / res).round() as i64;
        let map_min_y = (origin_y / res).round() as i64;
        let map_min_z = (origin_z / res).round() as i64;
        let sensor_x = params.sensor_origin_x_m;
        let sensor_y = params.sensor_origin_y_m;
        let sensor_z = params.sensor_origin_z_m;

        let world_to_cell_fast = |x_m: f64, y_m: f64, z_m: f64| -> Option<CellCoord> {
            if !(x_m >= min_bound_x
                && x_m <= max_bound_x
                && y_m >= min_bound_y
                && y_m <= max_bound_y
                && z_m >= min_bound_z
                && z_m <= max_bound_z)
            {
                return None;
            }
            let cx = (x_m / res).floor() as i64 - map_min_x;
            let cy = (y_m / res).floor() as i64 - map_min_y;
            let cz = (z_m / res).floor() as i64 - map_min_z;
            if cx < 0
                || cx >= size_x as i64
                || cy < 0
                || cy >= size_y as i64
                || cz < 0
                || cz >= size_z as i64
            {
                return None;
            }
            Some(CellCoord {
                x: cx as i32,
                y: cy as i32,
                z: cz as i32,
            })
        };

        let sensor_coord = world_to_cell_fast(sensor_x, sensor_y, sensor_z);
        let local_range_x = if self.config.local_update_range_x_m > 0.0 {
            self.config.local_update_range_x_m
        } else {
            0.5 * (size_x as f64) * res
        };
        let local_range_y = if self.config.local_update_range_y_m > 0.0 {
            self.config.local_update_range_y_m
        } else {
            0.5 * (size_y as f64) * res
        };
        let local_range_z = if self.config.local_update_range_z_m > 0.0 {
            self.config.local_update_range_z_m
        } else {
            0.5 * (size_z as f64) * res
        };

        let origins = [sensor_x, sensor_y, sensor_z];
        let minimum = [origin_x, origin_y, origin_z];
        let maximum = [max_x_m, max_y_m, max_z_m];
        let ring_x = self.ring_x;
        let ring_y = self.ring_y;
        let ring_z = self.ring_z;
        let max_steps = self.cells.len();

        for point in 0..cloud.point_count {
            let (mut hit_x, mut hit_y, mut hit_z) = match cloud.read_f64_checked(point) {
                Ok(p) => p,
                Err(err) => {
                    self.cleanup_touched();
                    return Err(err);
                }
            };
            if !hit_x.is_finite() || !hit_y.is_finite() || !hit_z.is_finite() {
                stats.rejected_points += 1;
                continue;
            }
            let dx = hit_x - sensor_x;
            let dy = hit_y - sensor_y;
            let dz = hit_z - sensor_z;
            let mut length = (dx * dx + dy * dy + dz * dz).sqrt();
            let in_local_range =
                dx.abs() <= local_range_x && dy.abs() <= local_range_y && dz.abs() <= local_range_z;
            if !in_local_range && length <= self.config.max_ray_range_m {
                stats.rejected_points += 1;
                continue;
            }

            let hit_coord_opt = world_to_cell_fast(hit_x, hit_y, hit_z);
            let (endpoint_coord, has_hit, hit_coord) = if let Some(hc) = hit_coord_opt {
                if length > self.config.max_ray_range_m {
                    let scale = self.config.max_ray_range_m / length;
                    hit_x = sensor_x + dx * scale;
                    hit_y = sensor_y + dy * scale;
                    hit_z = sensor_z + dz * scale;
                    let Some(ec) = world_to_cell_fast(hit_x, hit_y, hit_z) else {
                        stats.rejected_points += 1;
                        continue;
                    };
                    (ec, false, hc)
                } else {
                    (hc, true, hc)
                }
            } else {
                if sensor_coord.is_none() {
                    stats.rejected_points += 1;
                    continue;
                }
                let direction = [dx, dy, dz];
                let mut exit_t = f64::MAX;
                for axis in 0..3 {
                    if direction[axis].abs() > 0.0 {
                        let max_t = (maximum[axis] - origins[axis]) / direction[axis];
                        let min_t = (minimum[axis] - origins[axis]) / direction[axis];
                        if max_t > 0.0 {
                            exit_t = exit_t.min(max_t);
                        }
                        if min_t > 0.0 {
                            exit_t = exit_t.min(min_t);
                        }
                    }
                }
                if !exit_t.is_finite() || exit_t == f64::MAX {
                    stats.rejected_points += 1;
                    continue;
                }
                let clipped_t = exit_t - 1.0e-3;
                hit_x = sensor_x + dx * clipped_t;
                hit_y = sensor_y + dy * clipped_t;
                hit_z = sensor_z + dz * clipped_t;
                let Some(mut ec) = world_to_cell_fast(hit_x, hit_y, hit_z) else {
                    stats.rejected_points += 1;
                    continue;
                };
                let cdx = hit_x - sensor_x;
                let cdy = hit_y - sensor_y;
                let cdz = hit_z - sensor_z;
                length = (cdx * cdx + cdy * cdy + cdz * cdz).sqrt();
                if length > self.config.max_ray_range_m {
                    let scale = self.config.max_ray_range_m / length;
                    hit_x = sensor_x + cdx * scale;
                    hit_y = sensor_y + cdy * scale;
                    hit_z = sensor_z + cdz * scale;
                    let Some(ec2) = world_to_cell_fast(hit_x, hit_y, hit_z) else {
                        stats.rejected_points += 1;
                        continue;
                    };
                    ec = ec2;
                }
                (ec, false, ec)
            };

            stats.accepted_points += 1;
            let reached_hit = has_hit && endpoint_coord == hit_coord;
            let endpoint = self.physical_index(endpoint_coord);
            if reached_hit {
                use std::collections::hash_map::Entry;
                match self.hit_bounds.entry(endpoint) {
                    Entry::Vacant(v) => {
                        v.insert(LtMapCollisionHitBounds {
                            cell_index: 0,
                            _pad: 0,
                            min_x: hit_x,
                            min_y: hit_y,
                            min_z: hit_z,
                            max_x: hit_x,
                            max_y: hit_y,
                            max_z: hit_z,
                        });
                        self.cells[endpoint].has_hit_bounds = true;
                        self.collision_dirty = true;
                    }
                    Entry::Occupied(mut o) => {
                        let b = o.get_mut();
                        if hit_x < b.min_x
                            || hit_y < b.min_y
                            || hit_z < b.min_z
                            || hit_x > b.max_x
                            || hit_y > b.max_y
                            || hit_z > b.max_z
                        {
                            b.min_x = b.min_x.min(hit_x);
                            b.min_y = b.min_y.min(hit_y);
                            b.min_z = b.min_z.min(hit_z);
                            b.max_x = b.max_x.max(hit_x);
                            b.max_y = b.max_y.max(hit_y);
                            b.max_z = b.max_z.max(hit_z);
                            self.collision_dirty = true;
                        }
                    }
                }
            }

            if self.ray_total_counts[endpoint] == 0 {
                self.touched_indices.push(endpoint);
            }
            self.ray_total_counts[endpoint] += 1;
            if reached_hit {
                self.ray_hit_counts[endpoint] += 1;
            }
            if !bit_set(&self.ray_endpoint_bits, endpoint) {
                set_bit(&mut self.ray_endpoint_bits, endpoint, true);
                stats.unique_rays += 1;
            }

            if let Some(sc) = sensor_coord {
                let ray_total = &mut self.ray_total_counts;
                let touched = &mut self.touched_indices;
                Self::trace_ray_free(
                    size_x,
                    size_y,
                    size_z,
                    ring_x,
                    ring_y,
                    ring_z,
                    res,
                    max_steps,
                    sensor_x,
                    sensor_y,
                    sensor_z,
                    sc,
                    hit_x,
                    hit_y,
                    hit_z,
                    endpoint_coord,
                    |physical| {
                        if ray_total[physical] == 0 {
                            touched.push(physical);
                        }
                        ray_total[physical] += 1;
                    },
                );
            }
        }

        let global_cell = |val: f64| -> i64 { (val / res).floor() as i64 };
        let local_min_x = map_min_x.max(global_cell(sensor_x - local_range_x));
        let local_min_y = map_min_y.max(global_cell(sensor_y - local_range_y));
        let local_min_z = map_min_z.max(global_cell(sensor_z - local_range_z));
        let local_max_x =
            (map_min_x + size_x as i64 - 1).min(global_cell(sensor_x + local_range_x));
        let local_max_y =
            (map_min_y + size_y as i64 - 1).min(global_cell(sensor_y + local_range_y));
        let local_max_z =
            (map_min_z + size_z as i64 - 1).min(global_cell(sensor_z + local_range_z));
        let full_window_local = local_min_x == map_min_x
            && local_max_x == map_min_x + size_x as i64 - 1
            && local_min_y == map_min_y
            && local_max_y == map_min_y + size_y as i64 - 1
            && local_min_z == map_min_z
            && local_max_z == map_min_z + size_z as i64 - 1;
        let track_decay = !self.last_observed_ns.is_empty();

        let touched = std::mem::take(&mut self.touched_indices);
        for &physical in &touched {
            let hits = self.ray_hit_counts[physical];
            let total = self.ray_total_counts[physical];
            let hit = hits >= total - hits;
            {
                let cell = &mut self.cells[physical];
                cell.unresolved_hit = hits > 0;
                cell.ray_free = hits == 0;
                cell.observed = true;
            }
            let update = if hit {
                self.config.hit_log_odds
            } else {
                -self.config.miss_log_odds
            };
            let cur_lo = self.cells[physical].log_odds;
            if update >= 0.0 && cur_lo >= self.config.max_log_odds {
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                }
                if let Err(err) = self.refresh_membership(physical) {
                    self.touched_indices = touched;
                    self.cleanup_touched();
                    return Err(err);
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                self.ray_endpoint_bits[physical / BITS_PER_WORD] = 0;
                continue;
            }
            if update <= 0.0 && cur_lo <= self.config.min_log_odds {
                self.cells[physical].log_odds = self.config.min_log_odds;
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                }
                if let Err(err) = self.refresh_membership(physical) {
                    self.touched_indices = touched;
                    self.cleanup_touched();
                    return Err(err);
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                self.ray_endpoint_bits[physical / BITS_PER_WORD] = 0;
                stats.free_updates += 1;
                continue;
            }

            if !full_window_local {
                let logical = self.physical_to_logical(physical);
                let gx = map_min_x + logical.x as i64;
                let gy = map_min_y + logical.y as i64;
                let gz = map_min_z + logical.z as i64;
                let in_local = gx >= local_min_x
                    && gx <= local_max_x
                    && gy >= local_min_y
                    && gy <= local_max_y
                    && gz >= local_min_z
                    && gz <= local_max_z;
                if !in_local {
                    self.cells[physical].log_odds = self.config.min_log_odds;
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        return Err(err);
                    }
                }
            }

            {
                let cell = &mut self.cells[physical];
                cell.log_odds = (cell.log_odds + update)
                    .clamp(self.config.min_log_odds, self.config.max_log_odds);
                if hit {
                    cell.hits = cell.hits.saturating_add(1);
                    stats.hit_updates += 1;
                } else {
                    cell.misses = cell.misses.saturating_add(1);
                    stats.free_updates += 1;
                }
            }
            if track_decay {
                self.last_observed_ns[physical] = decay_stamp_ns;
            }
            if let Err(err) = self.refresh_membership(physical) {
                self.touched_indices = touched;
                self.cleanup_touched();
                return Err(err);
            }
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            self.ray_endpoint_bits[physical / BITS_PER_WORD] = 0;
        }
        self.touched_indices = touched;
        self.touched_indices.clear();

        if stats.rolled != 0 || self.collision_dirty {
            self.generation += 1;
        }
        self.collision_dirty = false;
        self.stamp_ns = self.stamp_ns.max(params.stamp_ns);
        stats.generation = self.generation;
        self.last_stats = stats;
        Ok(stats)
    }

    pub fn state_at(&self, x_m: f64, y_m: f64, z_m: f64) -> u8 {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return OCCUPANCY_UNKNOWN;
        };
        let physical = self.physical_index(coord);
        self.state_for(&self.cells[physical])
    }

    pub fn occupancy_probability(&self, x_m: f64, y_m: f64, z_m: f64) -> f64 {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return 0.5;
        };
        let cell = &self.cells[self.physical_index(coord)];
        if cell.observed {
            probability(cell.log_odds)
        } else {
            0.5
        }
    }

    #[inline]
    pub fn contains(&self, x_m: f64, y_m: f64, z_m: f64) -> bool {
        self.state_at(x_m, y_m, z_m) == OCCUPANCY_OCCUPIED
    }

    pub fn inflated_contains(&self, x_m: f64, y_m: f64, z_m: f64) -> bool {
        let Some(coord) = self.world_to_cell(x_m, y_m, z_m) else {
            return true;
        };
        bit_set(&self.inflated_bits, self.physical_index(coord))
    }

    pub fn observed_free_params(&self, voxel_size_m: f32) -> MapResult<LtMapObservedFreeParams> {
        if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 {
            return Err(MapError::invalid_arg(
                "surface voxel size must be finite and positive",
            ));
        }
        let res = self.config.resolution_m;
        let half_m = (voxel_size_m as f64) * 0.49999;
        let max_x_m = self.origin_x_m + (self.config.size_x as f64) * res;
        let max_y_m = self.origin_y_m + (self.config.size_y as f64) * res;
        let max_z_m = self.origin_z_m + (self.config.size_z as f64) * res;
        let key_range = |origin_m: f64, max_m: f64| -> (i32, i32) {
            let lo_m = origin_m + half_m;
            let hi_m = max_m - half_m;
            if lo_m > hi_m {
                return (1, 0);
            }
            let voxel_m = voxel_size_m as f64;
            let lo_k = (lo_m / voxel_m).floor() - 2.0;
            let hi_k = (hi_m / voxel_m).ceil() + 2.0;
            (
                lo_k.clamp(i32::MIN as f64, i32::MAX as f64) as i32,
                hi_k.clamp(i32::MIN as f64, i32::MAX as f64) as i32,
            )
        };
        let (min_key_x, max_key_x) = key_range(self.origin_x_m, max_x_m);
        let (min_key_y, max_key_y) = key_range(self.origin_y_m, max_y_m);
        let (min_key_z, max_key_z) = key_range(self.origin_z_m, max_z_m);
        Ok(LtMapObservedFreeParams {
            half_m,
            min_bound_x: self.origin_x_m + MAP_BOUNDARY_EPSILON,
            min_bound_y: self.origin_y_m + MAP_BOUNDARY_EPSILON,
            min_bound_z: self.origin_z_m + MAP_BOUNDARY_EPSILON,
            max_bound_x: max_x_m - MAP_BOUNDARY_EPSILON,
            max_bound_y: max_y_m - MAP_BOUNDARY_EPSILON,
            max_bound_z: max_z_m - MAP_BOUNDARY_EPSILON,
            map_min_x: (self.origin_x_m / res).round() as i64,
            map_min_y: (self.origin_y_m / res).round() as i64,
            map_min_z: (self.origin_z_m / res).round() as i64,
            min_key_x,
            max_key_x,
            min_key_y,
            max_key_y,
            min_key_z,
            max_key_z,
        })
    }

    #[inline]
    pub fn is_center_free_with_params(
        &self,
        p: &LtMapObservedFreeParams,
        x_m: f64,
        y_m: f64,
        z_m: f64,
    ) -> bool {
        let x_lo = x_m - p.half_m;
        let y_lo = y_m - p.half_m;
        let z_lo = z_m - p.half_m;
        let x_hi = x_m + p.half_m;
        let y_hi = y_m + p.half_m;
        let z_hi = z_m + p.half_m;
        if !(x_lo >= p.min_bound_x
            && x_hi <= p.max_bound_x
            && y_lo >= p.min_bound_y
            && y_hi <= p.max_bound_y
            && z_lo >= p.min_bound_z
            && z_hi <= p.max_bound_z)
        {
            return false;
        }
        let res = self.config.resolution_m;
        let lx0 = (x_lo / res).floor() as i64 - p.map_min_x;
        let ly0 = (y_lo / res).floor() as i64 - p.map_min_y;
        let lz0 = (z_lo / res).floor() as i64 - p.map_min_z;
        let lx1 = (x_hi / res).floor() as i64 - p.map_min_x;
        let ly1 = (y_hi / res).floor() as i64 - p.map_min_y;
        let lz1 = (z_hi / res).floor() as i64 - p.map_min_z;
        let sx = self.config.size_x;
        let sy = self.config.size_y;
        let sz = self.config.size_z;
        if lx0 < 0
            || lx1 >= sx as i64
            || ly0 < 0
            || ly1 >= sy as i64
            || lz0 < 0
            || lz1 >= sz as i64
        {
            return false;
        }
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let rx = self.ring_x;
        let ry = self.ring_y;
        let rz = self.ring_z;
        for iz in (lz0 as i32)..=(lz1 as i32) {
            let mut pz = iz + rz;
            if pz >= sz {
                pz -= sz;
            }
            let z_off = (pz as usize) * plane;
            for iy in (ly0 as i32)..=(ly1 as i32) {
                let mut py = iy + ry;
                if py >= sy {
                    py -= sy;
                }
                let row_off = z_off + (py as usize) * sx_u;
                for ix in (lx0 as i32)..=(lx1 as i32) {
                    let mut px = ix + rx;
                    if px >= sx {
                        px -= sx;
                    }
                    if !bit_set(&self.known_free_bits, row_off + px as usize) {
                        return false;
                    }
                }
            }
        }
        true
    }

    pub fn observed_free_voxels(
        &self,
        centers: &CloudSlice<'_>,
        voxel_size_m: f32,
    ) -> MapResult<Vec<u8>> {
        let params = self.observed_free_params(voxel_size_m)?;
        let mut out = vec![0u8; centers.point_count];
        for i in 0..centers.point_count {
            let (x, y, z) = centers.read_f64_checked(i)?;
            if self.is_center_free_with_params(&params, x, y, z) {
                out[i] = 1;
            }
        }
        Ok(out)
    }

    pub fn snapshot(&self) -> RollingOccupancySnapshot {
        let n = self.cells.len();
        let mut state = vec![OCCUPANCY_UNKNOWN; n];
        let mut log_odds_q8 = vec![0i16; n];
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        for_each_set_bit(&self.observed_bits, n, |physical| {
            let logical = self.physical_to_logical(physical);
            let idx = ((logical.z as usize) * sy + (logical.y as usize)) * sx + (logical.x as usize);
            let cell = &self.cells[physical];
            state[idx] = self.state_for(cell);
            log_odds_q8[idx] = quantize_log_odds(cell.log_odds);
        });
        RollingOccupancySnapshot {
            frame_id: self.frame_id.clone(),
            stamp_ns: self.stamp_ns,
            generation: self.generation,
            resolution_m: self.config.resolution_m,
            size_x: self.config.size_x,
            size_y: self.config.size_y,
            size_z: self.config.size_z,
            origin_x_m: self.origin_x_m,
            origin_y_m: self.origin_y_m,
            origin_z_m: self.origin_z_m,
            state,
            log_odds_q8,
        }
    }

    pub fn project_2d(&self, min_z_m: f64, max_z_m: f64) -> MapResult<RollingProject2DResult> {
        if !min_z_m.is_finite() || !max_z_m.is_finite() {
            return Err(MapError::invalid_arg(
                "rolling occupancy projection z bounds must be finite",
            ));
        }
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let mut data = vec![-1.0_f32; sy * sx];
        let inv_res = 1.0 / self.config.resolution_m;
        let max_z_d = self.config.size_z as f64;
        let min_layer = ((min_z_m - self.origin_z_m) * inv_res - 0.5)
            .ceil()
            .clamp(0.0, max_z_d) as i32;
        let max_layer_excl = (((max_z_m - self.origin_z_m) * inv_res - 0.5).floor() + 1.0)
            .clamp(0.0, max_z_d) as i32;
        if min_layer >= max_layer_excl {
            return Ok(RollingProject2DResult {
                rows: self.config.size_y,
                cols: self.config.size_x,
                resolution: self.config.resolution_m,
                origin_x: self.origin_x_m,
                origin_y: self.origin_y_m,
                data,
            });
        }

        let plane = sx * sy;
        let ring_x = self.ring_x as usize;
        let first_len = sx - ring_x;

        let project_span = |mut phys_bit: usize,
                            mut logical_x: usize,
                            mut count: usize,
                            dst_row: &mut [f32]| {
            while count > 0 {
                let word_idx = phys_bit / BITS_PER_WORD;
                let bit_off = phys_bit % BITS_PER_WORD;
                let chunk = count.min(BITS_PER_WORD - bit_off);
                let mask = if chunk == BITS_PER_WORD {
                    !0u64
                } else {
                    (1u64 << chunk) - 1
                };
                let mut occ = (self.measured_occupied_bits[word_idx] >> bit_off) & mask;
                let mut free = (self.known_free_bits[word_idx] >> bit_off) & mask;
                if (occ | free) != 0 {
                    while occ != 0 {
                        let bit = occ.trailing_zeros() as usize;
                        dst_row[logical_x + bit] = 100.0;
                        occ &= occ - 1;
                    }
                    while free != 0 {
                        let bit = free.trailing_zeros() as usize;
                        let cell_val = &mut dst_row[logical_x + bit];
                        if *cell_val < 0.0 {
                            *cell_val = 0.0;
                        }
                        free &= free - 1;
                    }
                }
                phys_bit += chunk;
                logical_x += chunk;
                count -= chunk;
            }
        };

        for lz in min_layer..max_layer_excl {
            let mut pz = lz + self.ring_z;
            if pz >= self.config.size_z {
                pz -= self.config.size_z;
            }
            let phys_plane = (pz as usize) * plane;
            for ly in 0..self.config.size_y {
                let mut py = ly + self.ring_y;
                if py >= self.config.size_y {
                    py -= self.config.size_y;
                }
                let phys_row = phys_plane + (py as usize) * sx;
                let dst_start = (ly as usize) * sx;
                let dst_row = &mut data[dst_start..dst_start + sx];
                project_span(phys_row + ring_x, 0, first_len, dst_row);
                if ring_x > 0 {
                    project_span(phys_row, first_len, ring_x, dst_row);
                }
            }
        }

        Ok(RollingProject2DResult {
            rows: self.config.size_y,
            cols: self.config.size_x,
            resolution: self.config.resolution_m,
            origin_x: self.origin_x_m,
            origin_y: self.origin_y_m,
            data,
        })
    }

    pub fn inflated_snapshot(&self) -> RollingInflatedSnapshot {
        let packed_len = packed_byte_count(self.cells.len());
        let mut occupied_bits = vec![0u8; packed_len];
        let mut measured_occupied_bits = vec![0u8; packed_len];
        let mut known_free_bits = vec![0u8; packed_len];

        let pack = |physical_bits: &[u64], logical_bits: &mut [u8]| {
            if self.ring_x == 0 && self.ring_y == 0 && self.ring_z == 0 {
                let mut byte = 0usize;
                for &word in physical_bits {
                    let mut shift = 0u32;
                    while shift < 64 && byte < logical_bits.len() {
                        logical_bits[byte] = (word >> shift) as u8;
                        byte += 1;
                        shift += 8;
                    }
                }
                return;
            }
            let sx = self.config.size_x as usize;
            let sy = self.config.size_y as usize;
            let plane = sx * sy;
            let ring_x = self.ring_x as usize;
            let first_len = sx - ring_x;
            for lz in 0..self.config.size_z {
                let mut pz = lz + self.ring_z;
                if pz >= self.config.size_z {
                    pz -= self.config.size_z;
                }
                let phys_plane = (pz as usize) * plane;
                let log_plane = (lz as usize) * plane;
                for ly in 0..self.config.size_y {
                    let mut py = ly + self.ring_y;
                    if py >= self.config.size_y {
                        py -= self.config.size_y;
                    }
                    let phys_row = phys_plane + (py as usize) * sx;
                    let log_row = log_plane + (ly as usize) * sx;
                    copy_bit_span(
                        physical_bits,
                        phys_row + ring_x,
                        logical_bits,
                        log_row,
                        first_len,
                    );
                    if ring_x > 0 {
                        copy_bit_span(
                            physical_bits,
                            phys_row,
                            logical_bits,
                            log_row + first_len,
                            ring_x,
                        );
                    }
                }
            }
        };

        pack(&self.inflated_bits, &mut occupied_bits);
        pack(&self.measured_occupied_bits, &mut measured_occupied_bits);
        pack(&self.known_free_bits, &mut known_free_bits);

        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let mut hit_bounds = Vec::with_capacity(self.hit_bounds.len());
        for (&physical, &stored) in &self.hit_bounds {
            if !bit_set(&self.measured_occupied_bits, physical) {
                continue;
            }
            let logical = self.physical_to_logical(physical);
            let mut b = stored;
            b.cell_index = (((logical.z as usize) * sy + (logical.y as usize)) * sx
                + (logical.x as usize)) as u32;
            hit_bounds.push(b);
        }

        RollingInflatedSnapshot {
            frame_id: self.frame_id.clone(),
            stamp_ns: self.stamp_ns,
            generation: self.generation,
            resolution_m: self.config.resolution_m,
            size_x: self.config.size_x,
            size_y: self.config.size_y,
            size_z: self.config.size_z,
            origin_x_m: self.origin_x_m,
            origin_y_m: self.origin_y_m,
            origin_z_m: self.origin_z_m,
            occupied_cells: count_set_bits(&self.inflated_bits),
            occupied_bits,
            measured_occupied_bits,
            known_free_bits,
            hit_bounds,
        }
    }

    pub fn observed_cells(&self) -> RollingOccupancyCellChunk {
        let mut indices = Vec::with_capacity(count_set_bits(&self.observed_bits));
        for_each_set_bit(&self.observed_bits, self.cells.len(), |p| indices.push(p));
        self.chunk_from_physical_indices(&indices, self.stamp_ns, self.generation)
    }

    #[inline]
    pub fn last_rolled_out(&self) -> RollingOccupancyCellChunk {
        self.last_rolled_out.clone()
    }

    #[inline]
    pub fn last_stats(&self) -> LtMapRollingOccUpdateStats {
        self.last_stats
    }

    #[inline]
    pub fn config(&self) -> LtMapRollingOccConfig {
        self.config
    }

    #[inline]
    pub fn generation(&self) -> u64 {
        self.generation
    }
}
