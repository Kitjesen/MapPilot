#![forbid(unsafe_code)]

use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

use lingtu_map_io::common::{fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult};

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

#[derive(Clone, Copy)]
struct RayJob {
    hit_x: f64,
    hit_y: f64,
    hit_z: f64,
    endpoint: CellCoord,
}

struct OccRayBatch {
    jobs: Vec<RayJob>,
    ep_bits: Vec<u64>,
    ep_summary: Vec<u64>,
    chunk_size: usize,
    n_words: usize,
    size_x: i32,
    size_y: i32,
    size_z: i32,
    ring_x: i32,
    ring_y: i32,
    ring_z: i32,
    map_min_x: i64,
    map_min_y: i64,
    map_min_z: i64,
    res: f64,
    max_steps: usize,
    sensor_x: f64,
    sensor_y: f64,
    sensor_z: f64,
    sc: CellCoord,
    sensor_p: usize,
}

struct OccRayWorkerOut {
    free_bits: Vec<u64>,
    dirty_words: Vec<u32>,
    ep_hits: Vec<u32>,
}

#[inline(always)]
fn flush_ray_word_worker(
    wi: usize,
    bits: u64,
    ep_summary: &[u64],
    ep_bits: &[u64],
    fb: &mut [u64],
    dirty: &mut Vec<u32>,
    eh: &mut Vec<u32>,
) {
    if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) == 0 {
        let prev = fb[wi];
        if (prev & bits) != bits {
            if prev == 0 {
                dirty.push(wi as u32);
            }
            fb[wi] = prev | bits;
        }
        return;
    }
    let ep_w = ep_bits[wi];
    let free_m = bits & !ep_w;
    if free_m != 0 {
        let prev = fb[wi];
        if (prev & free_m) != free_m {
            if prev == 0 {
                dirty.push(wi as u32);
            }
            fb[wi] = prev | free_m;
        }
    }
    let mut ep_m = bits & ep_w;
    if ep_m != 0 {
        let base = (wi << 6) as u32;
        while ep_m != 0 {
            eh.push(base + ep_m.trailing_zeros());
            ep_m &= ep_m - 1;
        }
    }
}

#[inline(always)]
fn flush_ray_word_main(
    wi: usize,
    bits: u64,
    ep_summary: &[u64],
    ep_bits: &[u64],
    fb: &mut [u64],
    ray_total: &mut [u32],
) {
    if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) == 0 {
        let prev = fb[wi];
        if (prev & bits) != bits {
            fb[wi] = prev | bits;
        }
        return;
    }
    let ep_w = ep_bits[wi];
    let free_m = bits & !ep_w;
    if free_m != 0 {
        let prev = fb[wi];
        if (prev & free_m) != free_m {
            fb[wi] = prev | free_m;
        }
    }
    let mut ep_m = bits & ep_w;
    if ep_m != 0 {
        let base = wi << 6;
        while ep_m != 0 {
            ray_total[base + ep_m.trailing_zeros() as usize] += 1;
            ep_m &= ep_m - 1;
        }
    }
}

struct OccRayPoolState {
    gen: u64,
    shutdown: bool,
    active_workers: usize,
    remaining: usize,
    batch: Option<Arc<OccRayBatch>>,
}

struct OccRayPoolShared {
    state: Mutex<OccRayPoolState>,
    cv_work: Condvar,
    cv_done: Condvar,
    outputs: Vec<Mutex<OccRayWorkerOut>>,
}

/// Safe (`#![forbid(unsafe_code)]`) persistent worker pool for large-frame rolling
/// occupancy ray tracing (`Drop`-joined, zero per-frame OS thread spawns or copies).
struct OccRayPool {
    num_workers: usize,
    shared: Arc<OccRayPoolShared>,
    handles: Vec<JoinHandle<()>>,
}

impl OccRayPool {
    fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(OccRayWorkerOut {
                free_bits: Vec::new(),
                dirty_words: Vec::with_capacity(2048),
                ep_hits: Vec::new(),
            }));
        }
        let shared = Arc::new(OccRayPoolShared {
            state: Mutex::new(OccRayPoolState {
                gen: 0,
                shutdown: false,
                active_workers: 0,
                remaining: 0,
                batch: None,
            }),
            cv_work: Condvar::new(),
            cv_done: Condvar::new(),
            outputs,
        });
        let mut handles = Vec::with_capacity(num_workers);
        for id in 0..num_workers {
            let s = Arc::clone(&shared);
            handles.push(std::thread::spawn(move || {
                let mut seen_gen = 0u64;
                loop {
                    let batch = {
                        let mut st = s.state.lock().unwrap();
                        while st.gen == seen_gen && !st.shutdown {
                            st = s.cv_work.wait(st).unwrap();
                        }
                        if st.shutdown {
                            return;
                        }
                        seen_gen = st.gen;
                        if id < st.active_workers {
                            st.batch.clone()
                        } else {
                            None
                        }
                    };
                    if let Some(b) = batch {
                        let start = (id + 1) * b.chunk_size;
                        let end = (start + b.chunk_size).min(b.jobs.len());
                        {
                            let mut out = s.outputs[id].lock().unwrap();
                            if out.free_bits.len() < b.n_words {
                                out.free_bits.resize(b.n_words, 0);
                            }
                            out.ep_hits.clear();
                            if start < end {
                                let ep_bits = b.ep_bits.as_slice();
                                let ep_summary = b.ep_summary.as_slice();
                                let out_ref = &mut *out;
                                let fb = &mut out_ref.free_bits[..b.n_words];
                                let dirty = &mut out_ref.dirty_words;
                                let eh = &mut out_ref.ep_hits;
                                for job in &b.jobs[start..end] {
                                    let mut cur_wi = usize::MAX;
                                    let mut cur_bits = 0u64;
                                    RollingOccupancyGrid::trace_ray_free(
                                        b.size_x, b.size_y, b.size_z, b.ring_x, b.ring_y, b.ring_z,
                                        b.map_min_x, b.map_min_y, b.map_min_z, b.res, b.max_steps,
                                        b.sensor_x, b.sensor_y, b.sensor_z, b.sc, b.sensor_p,
                                        job.hit_x, job.hit_y, job.hit_z, job.endpoint,
                                        |physical| {
                                            let wi = physical >> 6;
                                            let bit = 1u64 << (physical & 63);
                                            if wi != cur_wi {
                                                if cur_wi != usize::MAX {
                                                    flush_ray_word_worker(
                                                        cur_wi, cur_bits, ep_summary, ep_bits, fb,
                                                        dirty, eh,
                                                    );
                                                }
                                                cur_wi = wi;
                                                cur_bits = bit;
                                            } else {
                                                cur_bits |= bit;
                                            }
                                        },
                                    );
                                    if cur_wi != usize::MAX {
                                        flush_ray_word_worker(
                                            cur_wi, cur_bits, ep_summary, ep_bits, fb, dirty, eh,
                                        );
                                    }
                                }
                            }
                        }
                        drop(b);
                        let mut st = s.state.lock().unwrap();
                        st.remaining -= 1;
                        if st.remaining == 0 {
                            st.batch = None;
                            s.cv_done.notify_one();
                        }
                    }
                }
            }));
        }
        Self {
            num_workers,
            shared,
            handles,
        }
    }

    fn run(
        &self,
        batch: OccRayBatch,
        active_workers: usize,
        main_free: &mut [u64],
        ray_total: &mut [u32],
    ) -> (Vec<RayJob>, Vec<u64>, Vec<u64>) {
        let active = active_workers.min(self.num_workers);
        let arc = Arc::new(batch);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&arc));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let end0 = arc.chunk_size.min(arc.jobs.len());
        let ep_bits = arc.ep_bits.as_slice();
        let ep_summary = arc.ep_summary.as_slice();
        for job in &arc.jobs[..end0] {
            let mut cur_wi = usize::MAX;
            let mut cur_bits = 0u64;
            RollingOccupancyGrid::trace_ray_free(
                arc.size_x, arc.size_y, arc.size_z, arc.ring_x, arc.ring_y, arc.ring_z,
                arc.map_min_x, arc.map_min_y, arc.map_min_z, arc.res, arc.max_steps,
                arc.sensor_x, arc.sensor_y, arc.sensor_z, arc.sc, arc.sensor_p,
                job.hit_x, job.hit_y, job.hit_z, job.endpoint,
                |physical| {
                    let wi = physical >> 6;
                    let bit = 1u64 << (physical & 63);
                    if wi != cur_wi {
                        if cur_wi != usize::MAX {
                            flush_ray_word_main(
                                cur_wi, cur_bits, ep_summary, ep_bits, main_free, ray_total,
                            );
                        }
                        cur_wi = wi;
                        cur_bits = bit;
                    } else {
                        cur_bits |= bit;
                    }
                },
            );
            if cur_wi != usize::MAX {
                flush_ray_word_main(cur_wi, cur_bits, ep_summary, ep_bits, main_free, ray_total);
            }
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        for id in 0..active {
            let mut out = self.shared.outputs[id].lock().unwrap();
            let out_ref = &mut *out;
            for &wi_u32 in &out_ref.dirty_words {
                let wi = wi_u32 as usize;
                main_free[wi] |= out_ref.free_bits[wi];
                out_ref.free_bits[wi] = 0;
            }
            out_ref.dirty_words.clear();
            for &p in &out_ref.ep_hits {
                ray_total[p as usize] += 1;
            }
        }
        let owned = Arc::try_unwrap(arc)
            .ok()
            .expect("all rolling occupancy ray workers drop batch Arc before completion");
        (owned.jobs, owned.ep_bits, owned.ep_summary)
    }
}

impl Drop for OccRayPool {
    fn drop(&mut self) {
        {
            let mut st = self.shared.state.lock().unwrap();
            st.shutdown = true;
            self.shared.cv_work.notify_all();
        }
        for h in self.handles.drain(..) {
            let _ = h.join();
        }
    }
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
    /// Split endpoint and free bitsets so Pass 2 workers read immutable `ray_ep_bits`
    /// and write private free bitsets with zero atomics or false sharing.
    ray_ep_bits: Vec<u64>,
    /// L1-hot 1-bit-per-word summary (`ray_ep_bits[wi] != 0`) skipping `ray_ep_bits` reads on ~97% of words.
    ray_ep_summary: Vec<u64>,
    ray_free_bits: Vec<u64>,
    ray_pool: Option<OccRayPool>,
    ray_jobs: Vec<RayJob>,
    observed_bits: Vec<u64>,
    measured_occupied_bits: Vec<u64>,
    known_free_bits: Vec<u64>,
    /// Bit = 1 iff the cell is already at saturated `min_log_odds` free with no hit bounds,
    /// letting Pass 3b skip stable-free words 64 voxels at a time without touching `cells`.
    stable_free_bits: Vec<u64>,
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
            ray_ep_bits: vec![0u64; words],
            ray_ep_summary: vec![0u64; words.div_ceil(BITS_PER_WORD)],
            ray_free_bits: vec![0u64; words],
            ray_pool: None,
            ray_jobs: Vec::new(),
            observed_bits: vec![0u64; words],
            measured_occupied_bits: vec![0u64; words],
            known_free_bits: vec![0u64; words],
            stable_free_bits: vec![0u64; words],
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
        self.ray_ep_bits.fill(0);
        self.ray_ep_summary.fill(0);
        self.ray_free_bits.fill(0);
        self.ray_jobs.clear();
        self.observed_bits.fill(0);
        self.measured_occupied_bits.fill(0);
        self.known_free_bits.fill(0);
        self.stable_free_bits.fill(0);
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

    #[inline(always)]
    fn physical_to_logical(&self, physical: usize) -> CellCoord {
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let plane = sx * sy;
        let pz = (physical / plane) as i32;
        let rem = physical - (pz as usize) * plane;
        let py = (rem / sx) as i32;
        let px = (rem - (py as usize) * sx) as i32;
        let lx = if px >= self.ring_x {
            px - self.ring_x
        } else {
            px + self.config.size_x - self.ring_x
        };
        let ly = if py >= self.ring_y {
            py - self.ring_y
        } else {
            py + self.config.size_y - self.ring_y
        };
        let lz = if pz >= self.ring_z {
            pz - self.ring_z
        } else {
            pz + self.config.size_z - self.ring_z
        };
        CellCoord { x: lx, y: ly, z: lz }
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
        let has_hit_bounds = self.cells[physical].has_hit_bounds;
        let is_stable_free = cell.observed
            && !cell.unresolved_hit
            && cell.ray_free
            && !has_hit_bounds
            && cell.log_odds == self.config.min_log_odds
            && known_free
            && !is_occupied;
        set_bit(&mut self.stable_free_bits, physical, is_stable_free);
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
            self.stable_free_bits.fill(0);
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
                set_bit(&mut self.stable_free_bits, index, false);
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
        map_min_x: i64,
        map_min_y: i64,
        map_min_z: i64,
        res: f64,
        max_steps: usize,
        origin_x_m: f64,
        origin_y_m: f64,
        origin_z_m: f64,
        sensor: CellCoord,
        sensor_p: usize,
        end_x_m: f64,
        end_y_m: f64,
        end_z_m: f64,
        endpoint: CellCoord,
        mut callback: F,
    ) {
        if endpoint == sensor {
            return;
        }
        let size_x_u = size_x as usize;
        let size_y_u = size_y as usize;
        let plane = size_x_u * size_y_u;
        let mut px = endpoint.x + ring_x;
        if px >= size_x {
            px -= size_x;
        }
        let mut py = endpoint.y + ring_y;
        if py >= size_y {
            py -= size_y;
        }
        let mut pz = endpoint.z + ring_z;
        if pz >= size_z {
            pz -= size_z;
        }

        // Anchor fractional start offsets to the exact global cell selected by `world_to_cell_fast`
        // so `/ res` and `* (1/res)` never disagree on the starting cell boundary.
        let start_x = end_x_m / res;
        let start_y = end_y_m / res;
        let start_z = end_z_m / res;
        let dx = (origin_x_m - end_x_m) / res;
        let dy = (origin_y_m - end_y_m) / res;
        let dz = (origin_z_m - end_z_m) / res;
        let cell_x = (map_min_x + endpoint.x as i64) as f64;
        let cell_y = (map_min_y + endpoint.y as i64) as f64;
        let cell_z = (map_min_z + endpoint.z as i64) as f64;

        let step_x = if dx > 0.0 { 1 } else if dx < 0.0 { -1 } else { 0 };
        let step_y = if dy > 0.0 { 1 } else if dy < 0.0 { -1 } else { 0 };
        let step_z = if dz > 0.0 { 1 } else if dz < 0.0 { -1 } else { 0 };

        let mut rem_x = (sensor.x - endpoint.x).abs();
        let mut rem_y = (sensor.y - endpoint.y).abs();
        let mut rem_z = (sensor.z - endpoint.z).abs();

        let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
            let inv = 1.0 / dx;
            (inv, (cell_x + 1.0 - start_x).clamp(0.0, 1.0) * inv)
        } else if rem_x > 0 && step_x < 0 {
            let inv = -1.0 / dx;
            (inv, (start_x - cell_x).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
            let inv = 1.0 / dy;
            (inv, (cell_y + 1.0 - start_y).clamp(0.0, 1.0) * inv)
        } else if rem_y > 0 && step_y < 0 {
            let inv = -1.0 / dy;
            (inv, (start_y - cell_y).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };
        let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
            let inv = 1.0 / dz;
            (inv, (cell_z + 1.0 - start_z).clamp(0.0, 1.0) * inv)
        } else if rem_z > 0 && step_z < 0 {
            let inv = -1.0 / dz;
            (inv, (start_z - cell_z).clamp(0.0, 1.0) * inv)
        } else {
            (f64::INFINITY, f64::INFINITY)
        };

        // Fast path when the entire segment from endpoint to sensor stays inside physical [0, size)
        // without crossing a ring boundary: exact f64 DDA with incremental `p` and zero wraps.
        let no_wrap = (if step_x >= 0 { px + rem_x < size_x } else { px >= rem_x })
            && (if step_y >= 0 { py + rem_y < size_y } else { py >= rem_y })
            && (if step_z >= 0 { pz + rem_z < size_z } else { pz >= rem_z });

        if no_wrap {
            let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
            let dp_x = step_x as isize;
            let dp_y = (step_y as isize) * (size_x_u as isize);
            let dp_z = (step_z as isize) * (plane as isize);
            let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
            if limit == 0 {
                return;
            }
            // Peel step 0 (endpoint itself is skipped by callback).
            {
                let crossing = t_max_x.min(t_max_y).min(t_max_z);
                let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
                if t_max_x <= thresh {
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 { f64::INFINITY } else { t_max_x + t_delta_x };
                }
                if t_max_y <= thresh {
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 { f64::INFINITY } else { t_max_y + t_delta_y };
                }
                if t_max_z <= thresh {
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 { f64::INFINITY } else { t_max_z + t_delta_z };
                }
            }
            for _ in 1..=limit {
                if p == sensor_p {
                    break;
                }
                callback(p);
                let crossing = t_max_x.min(t_max_y).min(t_max_z);
                let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
                if t_max_x <= thresh {
                    p = p.wrapping_add_signed(dp_x);
                    rem_x -= 1;
                    t_max_x = if rem_x == 0 { f64::INFINITY } else { t_max_x + t_delta_x };
                }
                if t_max_y <= thresh {
                    p = p.wrapping_add_signed(dp_y);
                    rem_y -= 1;
                    t_max_y = if rem_y == 0 { f64::INFINITY } else { t_max_y + t_delta_y };
                }
                if t_max_z <= thresh {
                    p = p.wrapping_add_signed(dp_z);
                    rem_z -= 1;
                    t_max_z = if rem_z == 0 { f64::INFINITY } else { t_max_z + t_delta_z };
                }
            }
            return;
        }

        let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
        let plane_minus_sx = plane - size_x_u;
        let z_wrap = (size_z as usize - 1) * plane;
        let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
        for visited in 0..=limit {
            if p == sensor_p {
                break;
            }
            if visited > 0 {
                callback(p);
            }
            let crossing = t_max_x.min(t_max_y).min(t_max_z);
            let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
            if t_max_x <= thresh {
                if step_x > 0 {
                    if px + 1 == size_x {
                        px = 0;
                        p -= size_x_u - 1;
                    } else {
                        px += 1;
                        p += 1;
                    }
                } else if px == 0 {
                    px = size_x - 1;
                    p += size_x_u - 1;
                } else {
                    px -= 1;
                    p -= 1;
                }
                rem_x -= 1;
                t_max_x = if rem_x == 0 {
                    f64::INFINITY
                } else {
                    t_max_x + t_delta_x
                };
            }
            if t_max_y <= thresh {
                if step_y > 0 {
                    if py + 1 == size_y {
                        py = 0;
                        p -= plane_minus_sx;
                    } else {
                        py += 1;
                        p += size_x_u;
                    }
                } else if py == 0 {
                    py = size_y - 1;
                    p += plane_minus_sx;
                } else {
                    py -= 1;
                    p -= size_x_u;
                }
                rem_y -= 1;
                t_max_y = if rem_y == 0 {
                    f64::INFINITY
                } else {
                    t_max_y + t_delta_y
                };
            }
            if t_max_z <= thresh {
                if step_z > 0 {
                    if pz + 1 == size_z {
                        pz = 0;
                        p -= z_wrap;
                    } else {
                        pz += 1;
                        p += plane;
                    }
                } else if pz == 0 {
                    pz = size_z - 1;
                    p += z_wrap;
                } else {
                    pz -= 1;
                    p -= plane;
                }
                rem_z -= 1;
                t_max_z = if rem_z == 0 {
                    f64::INFINITY
                } else {
                    t_max_z + t_delta_z
                };
            }
        }
    }

    fn cleanup_touched(&mut self) {
        for &physical in &self.touched_indices {
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            let ep_wi = physical / BITS_PER_WORD;
            self.ray_ep_bits[ep_wi] = 0;
            self.ray_ep_summary[ep_wi >> 6] = 0;
        }
        self.touched_indices.clear();
        self.ray_jobs.clear();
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
        self.ray_jobs.clear();
        if sensor_coord.is_some() {
            self.ray_jobs.reserve(cloud.point_count);
        }

        // Pass 1: ingest endpoints, record hit bounds + ray_endpoint_bits, and queue ray jobs.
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
            let len_sq = dx * dx + dy * dy + dz * dz;
            let max_r = self.config.max_ray_range_m;
            let max_r_sq = max_r * max_r;
            let in_local_range =
                dx.abs() <= local_range_x && dy.abs() <= local_range_y && dz.abs() <= local_range_z;
            if !in_local_range && len_sq <= max_r_sq {
                stats.rejected_points += 1;
                continue;
            }

            let hit_coord_opt = world_to_cell_fast(hit_x, hit_y, hit_z);
            let (endpoint_coord, has_hit, hit_coord) = if let Some(hc) = hit_coord_opt {
                if len_sq > max_r_sq {
                    let scale = max_r / len_sq.sqrt();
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
                let clen_sq = cdx * cdx + cdy * cdy + cdz * cdz;
                if clen_sq > max_r_sq {
                    let scale = max_r / clen_sq.sqrt();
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
                        set_bit(&mut self.stable_free_bits, endpoint, false);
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
            let ep_wi = endpoint >> 6;
            let ep_bit = 1u64 << (endpoint & 63);
            if (self.ray_ep_bits[ep_wi] & ep_bit) == 0 {
                self.ray_ep_bits[ep_wi] |= ep_bit;
                self.ray_ep_summary[ep_wi >> 6] |= 1u64 << (ep_wi & 63);
                stats.unique_rays += 1;
            }
            if let Some(sc) = sensor_coord {
                if endpoint_coord != sc {
                    self.ray_jobs.push(RayJob {
                        hit_x,
                        hit_y,
                        hit_z,
                        endpoint: endpoint_coord,
                    });
                }
            }
        }

        // Pass 2: exact f64 ray tracing against immutable `ray_ep_bits`. Large frames split
        // across up to half the host cores into private free bitsets + endpoint-hit lists.
        let mut traced_free_rays = false;
        if let Some(sc) = sensor_coord {
            if !self.ray_jobs.is_empty() {
                traced_free_rays = true;
                let sensor_p = self.physical_index(sc);
                let jobs = &self.ray_jobs;
                let ep_bits = self.ray_ep_bits.as_slice();
                let n_words = self.ray_free_bits.len();
                let n_threads = if jobs.len() >= 2048 {
                    let cores = std::thread::available_parallelism()
                        .map(|n| n.get())
                        .unwrap_or(1);
                    (cores / 2).clamp(1, 8).min(jobs.len() / 1024).max(1)
                } else {
                    1
                };
                if n_threads <= 1 {
                    let free_bits = self.ray_free_bits.as_mut_slice();
                    let ray_total = self.ray_total_counts.as_mut_slice();
                    let ep_summary = self.ray_ep_summary.as_slice();
                    for job in jobs {
                        let mut cur_wi = usize::MAX;
                        let mut cur_bits = 0u64;
                        Self::trace_ray_free(
                            size_x, size_y, size_z, ring_x, ring_y, ring_z, map_min_x, map_min_y,
                            map_min_z, res, max_steps, sensor_x, sensor_y, sensor_z, sc, sensor_p,
                            job.hit_x, job.hit_y, job.hit_z, job.endpoint,
                            |physical| {
                                let wi = physical >> 6;
                                let bit = 1u64 << (physical & 63);
                                if wi != cur_wi {
                                    if cur_wi != usize::MAX {
                                        flush_ray_word_main(
                                            cur_wi, cur_bits, ep_summary, ep_bits, free_bits,
                                            ray_total,
                                        );
                                    }
                                    cur_wi = wi;
                                    cur_bits = bit;
                                } else {
                                    cur_bits |= bit;
                                }
                            },
                        );
                        if cur_wi != usize::MAX {
                            flush_ray_word_main(
                                cur_wi, cur_bits, ep_summary, ep_bits, free_bits, ray_total,
                            );
                        }
                    }
                } else {
                    let extra = n_threads - 1;
                    let pool = self.ray_pool.get_or_insert_with(|| {
                        let cores = std::thread::available_parallelism()
                            .map(|n| n.get())
                            .unwrap_or(1);
                        let max_extra = (cores / 2).clamp(1, 8).saturating_sub(1).max(1);
                        OccRayPool::new(max_extra)
                    });
                    let active_extra = extra.min(pool.num_workers);
                    let active_total = active_extra + 1;
                    let chunk_size = self.ray_jobs.len().div_ceil(active_total);
                    let taken_jobs = std::mem::take(&mut self.ray_jobs);
                    let taken_ep = std::mem::take(&mut self.ray_ep_bits);
                    let taken_ep_sum = std::mem::take(&mut self.ray_ep_summary);
                    let batch = OccRayBatch {
                        jobs: taken_jobs,
                        ep_bits: taken_ep,
                        ep_summary: taken_ep_sum,
                        chunk_size,
                        n_words,
                        size_x,
                        size_y,
                        size_z,
                        ring_x,
                        ring_y,
                        ring_z,
                        map_min_x,
                        map_min_y,
                        map_min_z,
                        res,
                        max_steps,
                        sensor_x,
                        sensor_y,
                        sensor_z,
                        sc,
                        sensor_p,
                    };
                    let (jobs_back, ep_back, ep_sum_back) = pool.run(
                        batch,
                        active_extra,
                        self.ray_free_bits.as_mut_slice(),
                        self.ray_total_counts.as_mut_slice(),
                    );
                    self.ray_jobs = jobs_back;
                    self.ray_ep_bits = ep_back;
                    self.ray_ep_summary = ep_sum_back;
                }
            }
        }
        self.ray_jobs.clear();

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
        let min_lo = self.config.min_log_odds;
        let max_lo = self.config.max_log_odds;
        let hit_lo = self.config.hit_log_odds;
        let miss_lo = self.config.miss_log_odds;

        // Pass 3a: resolve all endpoints (exact majority vote hits >= total - hits).
        let touched = std::mem::take(&mut self.touched_indices);
        for &physical in &touched {
            let hits = self.ray_hit_counts[physical];
            let total = self.ray_total_counts[physical];
            let hit = hits >= total - hits;
            let (was_stable_occ, was_stable_free, cur_lo) = {
                let cell = &mut self.cells[physical];
                let stable_occ =
                    cell.observed && cell.unresolved_hit && !cell.ray_free && cell.log_odds == max_lo;
                let stable_free = cell.observed
                    && !cell.unresolved_hit
                    && cell.ray_free
                    && !cell.has_hit_bounds
                    && cell.log_odds == min_lo;
                cell.unresolved_hit = hits > 0;
                cell.ray_free = hits == 0;
                cell.observed = true;
                (stable_occ, stable_free, cell.log_odds)
            };
            let update = if hit { hit_lo } else { -miss_lo };
            if update >= 0.0 && cur_lo >= max_lo {
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                }
                if !(hits > 0
                    && was_stable_occ
                    && bit_set(&self.occupied_bits, physical)
                    && bit_set(&self.measured_occupied_bits, physical)
                    && !bit_set(&self.known_free_bits, physical))
                {
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                let ep_wi = physical / BITS_PER_WORD;
                self.ray_ep_bits[ep_wi] = 0;
                self.ray_ep_summary[ep_wi >> 6] = 0;
                continue;
            }
            if update <= 0.0 && cur_lo <= min_lo {
                self.cells[physical].log_odds = min_lo;
                if track_decay {
                    self.last_observed_ns[physical] = decay_stamp_ns;
                }
                if !(hits == 0
                    && was_stable_free
                    && bit_set(&self.known_free_bits, physical)
                    && !bit_set(&self.occupied_bits, physical))
                {
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
                self.ray_total_counts[physical] = 0;
                self.ray_hit_counts[physical] = 0;
                let ep_wi = physical / BITS_PER_WORD;
                self.ray_ep_bits[ep_wi] = 0;
                self.ray_ep_summary[ep_wi >> 6] = 0;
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
                    self.cells[physical].log_odds = min_lo;
                    if let Err(err) = self.refresh_membership(physical) {
                        self.touched_indices = touched;
                        self.cleanup_touched();
                        if traced_free_rays {
                            self.ray_free_bits.fill(0);
                        }
                        return Err(err);
                    }
                }
            }

            {
                let cell = &mut self.cells[physical];
                cell.log_odds = (cell.log_odds + update).clamp(min_lo, max_lo);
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
                if traced_free_rays {
                    self.ray_free_bits.fill(0);
                }
                return Err(err);
            }
            self.ray_total_counts[physical] = 0;
            self.ray_hit_counts[physical] = 0;
            let ep_wi = physical / BITS_PER_WORD;
            self.ray_ep_bits[ep_wi] = 0;
            self.ray_ep_summary[ep_wi >> 6] = 0;
        }
        self.touched_indices = touched;
        self.touched_indices.clear();

        // Pass 3b: strictly ascending sequential sweep over pure ray-free cells (`hits == 0`).
        // When decay tracking is disabled, skip already-stable-free cells 64 voxels at a time
        // via `stable_free_bits` without touching the 20 MB `cells` array.
        if traced_free_rays {
            let n_words = self.ray_free_bits.len();
            for wi in 0..n_words {
                let mut w = self.ray_free_bits[wi];
                if w == 0 {
                    continue;
                }
                self.ray_free_bits[wi] = 0;
                if !track_decay {
                    let stable_hits = w & self.stable_free_bits[wi];
                    if stable_hits != 0 {
                        stats.free_updates += stable_hits.count_ones() as usize;
                        w &= !stable_hits;
                        if w == 0 {
                            continue;
                        }
                    }
                }
                let base = wi << 6;
                while w != 0 {
                    let tz = w.trailing_zeros() as usize;
                    w &= w - 1;
                    let physical = base + tz;
                    let (was_stable_free, cur_lo) = {
                        let cell = &mut self.cells[physical];
                        let stable_free = cell.observed
                            && !cell.unresolved_hit
                            && cell.ray_free
                            && !cell.has_hit_bounds
                            && cell.log_odds == min_lo;
                        cell.unresolved_hit = false;
                        cell.ray_free = true;
                        cell.observed = true;
                        (stable_free, cell.log_odds)
                    };
                    if cur_lo <= min_lo {
                        self.cells[physical].log_odds = min_lo;
                        if track_decay {
                            self.last_observed_ns[physical] = decay_stamp_ns;
                        }
                        if !(was_stable_free
                            && bit_set(&self.known_free_bits, physical)
                            && !bit_set(&self.occupied_bits, physical))
                        {
                            if let Err(err) = self.refresh_membership(physical) {
                                self.ray_free_bits[wi + 1..].fill(0);
                                return Err(err);
                            }
                        }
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
                            self.cells[physical].log_odds = min_lo;
                            if let Err(err) = self.refresh_membership(physical) {
                                self.ray_free_bits[wi + 1..].fill(0);
                                return Err(err);
                            }
                        }
                    }

                    {
                        let cell = &mut self.cells[physical];
                        cell.log_odds = (cell.log_odds - miss_lo).clamp(min_lo, max_lo);
                        cell.misses = cell.misses.saturating_add(1);
                        stats.free_updates += 1;
                    }
                    if track_decay {
                        self.last_observed_ns[physical] = decay_stamp_ns;
                    }
                    if let Err(err) = self.refresh_membership(physical) {
                        self.ray_free_bits[wi + 1..].fill(0);
                        return Err(err);
                    }
                }
            }
        }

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
