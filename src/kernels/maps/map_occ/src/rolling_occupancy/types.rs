//! C-ABI structs, internal cell representations, and bitset/quantization helpers.

use lingtu_map_io::common::{MapError, MapResult};

pub(super) const LOG_ODDS_SCALE: f64 = 256.0;
pub(super) const UNKNOWN_LOG_ODDS_OFFSET: f64 = 0.01;
pub(super) const MAP_BOUNDARY_EPSILON: f64 = 1.0e-4;
pub(super) const BITS_PER_WORD: usize = 64;
pub(super) const MAX_CELLS: u64 = 64 * 1024 * 1024;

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
pub(super) struct Cell {
    pub(super) log_odds: f64,
    pub(super) hits: u16,
    pub(super) misses: u16,
    pub(super) observed: bool,
    pub(super) unresolved_hit: bool,
    pub(super) ray_free: bool,
    pub(super) has_hit_bounds: bool,}

impl Cell {
    #[inline]
    pub(super) fn unknown(min_log_odds: f64) -> Self {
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
pub(super) struct CellCoord {
    pub(super) x: i32,
    pub(super) y: i32,
    pub(super) z: i32,}

#[derive(Clone, Copy, Debug)]
pub(super) struct InflationSpan {
    pub(super) dy: i32,
    pub(super) x_min: i32,
    pub(super) x_max: i32,}

#[inline]
pub(super) fn bit_word_count(cell_count: usize) -> usize {
    cell_count.div_ceil(BITS_PER_WORD)
}

#[inline]
pub(super) fn packed_byte_count(cell_count: usize) -> usize {
    cell_count.div_ceil(8)
}

#[inline]
pub(super) fn set_bit(bits: &mut [u64], index: usize, value: bool) {
    let word = index / BITS_PER_WORD;
    let mask = 1u64 << (index % BITS_PER_WORD);
    if value {
        bits[word] |= mask;
    } else {
        bits[word] &= !mask;
    }
}

#[inline]
pub(super) fn bit_set(bits: &[u64], index: usize) -> bool {
    (bits[index / BITS_PER_WORD] & (1u64 << (index % BITS_PER_WORD))) != 0
}

#[inline]
pub(super) fn count_set_bits(bits: &[u64]) -> usize {
    bits.iter().map(|w| w.count_ones() as usize).sum()
}

#[inline]
pub(super) fn for_each_set_bit<F: FnMut(usize)>(bits: &[u64], cell_count: usize, mut callback: F) {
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
pub(super) fn copy_bit_span(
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
pub(super) fn quantize_log_odds(value: f64) -> i16 {
    (value * LOG_ODDS_SCALE)
        .round()
        .clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

#[inline]
pub(super) fn probability(log_odds: f64) -> f64 {
    if log_odds >= 0.0 {
        1.0 / (1.0 + (-log_odds).exp())
    } else {
        let exp_pos = log_odds.exp();
        exp_pos / (1.0 + exp_pos)
    }
}

pub(super) fn checked_cell_count(config: &LtMapRollingOccConfig) -> MapResult<usize> {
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
