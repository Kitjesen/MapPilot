#![forbid(unsafe_code)]

use std::hint;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::thread::JoinHandle;

use lingtu_map_io::common::{
    fast_map_with_capacity, CloudSlice, FastHashMap, MapError, MapResult,
    LT_MAP_CLOUD_XYZ_F32_INTERLEAVED, LT_MAP_CLOUD_XYZ_F32_SOA,
};

use crate::exploration_projection::{
    finalize_exploration_projection, LtMapExplorationGridSummary, LtMapExplorationProjectionConfig,
};

const OCC_WORKER_SPIN_FAST: u32 = 256;
const OCC_MAIN_SPIN_FAST: u32 = 512;
const OCC_WORKER_SPIN_CONTENDED: u32 = 32;
const OCC_MAIN_SPIN_CONTENDED: u32 = 64;
const OCC_CONTENTION_DECAY_STEPS: u32 = 64;
const OCC_MAX_DEFAULT_THREADS: usize = 3;
const OCC_MAX_CONFIGURED_THREADS: usize = 8;
const OCC_RAY_STEAL_CHUNK: usize = 128;

#[repr(align(64))]
struct CachePadded<T>(T);

#[inline(always)]
fn fast_floor_i64(x: f64) -> i64 {
    let i = x as i64;
    i - i64::from(x < (i as f64))
}

#[inline]
fn occ_max_threads() -> usize {
    static MAX_THREADS: OnceLock<usize> = OnceLock::new();
    *MAX_THREADS.get_or_init(|| {
        let hw = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .max(1);
        for key in ["LINGTU_MAP_THREADS", "LINGTU_OCC_THREADS"] {
            if let Ok(raw) = std::env::var(key) {
                if let Ok(n) = raw.trim().parse::<usize>() {
                    return n.clamp(1, OCC_MAX_CONFIGURED_THREADS.min(hw));
                }
            }
        }
        if hw <= 1 {
            1
        } else if hw <= 8 {
            // Keep default threads bounded on 6-8 core embedded boards so sibling
            // daemons (slamd/navd/driver) are not oversubscribed.
            (hw / 2).clamp(2, OCC_MAX_DEFAULT_THREADS).min(hw)
        } else {
            (hw / 2).clamp(2, OCC_MAX_CONFIGURED_THREADS)
        }
    })
}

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
    ep_hits: Vec<u32>,
    touched: bool,
}

#[derive(Clone, Copy)]
struct EpEntry {
    physical: u32,
    total: u32,
    hits: u32,
    bounds_idx: u32,
}

impl Default for EpEntry {
    fn default() -> Self {
        Self {
            physical: 0,
            total: 0,
            hits: 0,
            bounds_idx: u32::MAX,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct EpSlot {
    physical: u32,
    entry_idx: u32,
    gen: u32,
}

/// Compact generation-stamped open-addressing endpoint counter replacing the 9.8 MB dense
/// `ray_counts` array so Pass 1, Pass 2 endpoint hits, and Pass 3a stay L2-cache resident.
struct FlatEndpointTable {
    slots: Vec<EpSlot>,
    mask: usize,
    grow_at: usize,
    gen: u32,
    last_unique: usize,
    entries: Vec<EpEntry>,
    entry_bounds: Vec<[f64; 6]>,
    sort_tmp: Vec<EpEntry>,
}

impl FlatEndpointTable {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            mask: 0,
            grow_at: 0,
            gen: 0,
            last_unique: 0,
            entries: Vec::new(),
            entry_bounds: Vec::new(),
            sort_tmp: Vec::new(),
        }
    }

    #[inline(always)]
    fn hash_u32(p: u32) -> usize {
        let h = (p as u64).wrapping_mul(0x517c_c1b7_2722_0a95);
        (h ^ (h >> 32)) as usize
    }

    fn prepare(&mut self, point_count: usize) {
        self.entries.clear();
        self.entry_bounds.clear();
        let hint = if self.last_unique > 0 {
            self.last_unique + (self.last_unique >> 2)
        } else {
            point_count >> 1
        };
        let needed = (hint.saturating_mul(2)).max(256).next_power_of_two();
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.slots {
                s.gen = 0;
            }
            self.gen = 1;
        }
        if self.slots.len() < needed {
            self.slots.resize(needed, EpSlot::default());
        }
        self.mask = needed - 1;
        self.grow_at = needed >> 1;
    }

    #[cold]
    fn grow(&mut self) {
        let new_cap = (self.mask + 1) * 2;
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.slots {
                s.gen = 0;
            }
            self.gen = 1;
        }
        if self.slots.len() < new_cap {
            self.slots.resize(new_cap, EpSlot::default());
        }
        let new_mask = new_cap - 1;
        let cur_gen = self.gen;
        for (idx, e) in self.entries.iter().enumerate() {
            let mut slot = Self::hash_u32(e.physical) & new_mask;
            while self.slots[slot].gen == cur_gen {
                slot = (slot + 1) & new_mask;
            }
            self.slots[slot] = EpSlot {
                physical: e.physical,
                entry_idx: idx as u32,
                gen: cur_gen,
            };
        }
        self.mask = new_mask;
        self.grow_at = new_cap >> 1;
    }

    #[inline(always)]
    fn record_hit(&mut self, physical: usize, reached_hit: bool, hx: f64, hy: f64, hz: f64) {
        let p = physical as u32;
        let hit_inc = u32::from(reached_hit);
        let cur_gen = self.gen;
        let mask = self.mask;
        let mut slot = Self::hash_u32(p) & mask;
        loop {
            let s = self.slots[slot];
            if s.gen != cur_gen {
                let idx = self.entries.len() as u32;
                let bounds_idx = if reached_hit {
                    let b_idx = self.entry_bounds.len() as u32;
                    self.entry_bounds.push([hx, hy, hz, hx, hy, hz]);
                    b_idx
                } else {
                    u32::MAX
                };
                self.slots[slot] = EpSlot {
                    physical: p,
                    entry_idx: idx,
                    gen: cur_gen,
                };
                self.entries.push(EpEntry {
                    physical: p,
                    total: 1,
                    hits: hit_inc,
                    bounds_idx,
                });
                if self.entries.len() >= self.grow_at {
                    self.grow();
                }
                return;
            }
            if s.physical == p {
                let e = &mut self.entries[s.entry_idx as usize];
                e.total += 1;
                if reached_hit {
                    e.hits += 1;
                    if e.bounds_idx == u32::MAX {
                        let b_idx = self.entry_bounds.len() as u32;
                        self.entry_bounds.push([hx, hy, hz, hx, hy, hz]);
                        e.bounds_idx = b_idx;
                    } else {
                        let b = &mut self.entry_bounds[e.bounds_idx as usize];
                        b[0] = b[0].min(hx);
                        b[1] = b[1].min(hy);
                        b[2] = b[2].min(hz);
                        b[3] = b[3].max(hx);
                        b[4] = b[4].max(hy);
                        b[5] = b[5].max(hz);
                    }
                }
                return;
            }
            slot = (slot + 1) & mask;
        }
    }

    #[inline(always)]
    fn add_ray(&mut self, physical: usize) {
        let p = physical as u32;
        let cur_gen = self.gen;
        let mask = self.mask;
        let mut slot = Self::hash_u32(p) & mask;
        loop {
            let s = self.slots[slot];
            if s.gen != cur_gen {
                return;
            }
            if s.physical == p {
                self.entries[s.entry_idx as usize].total += 1;
                return;
            }
            slot = (slot + 1) & mask;
        }
    }

    /// Sort entries by ascending `physical` index (O(N) 11-bit LSD radix sort) so Pass 3a
    /// streams sequentially through the 20 MB `cells` array instead of random DRAM misses.
    fn sort_by_physical(&mut self) {
        let n = self.entries.len();
        if n < 256 {
            self.entries.sort_unstable_by_key(|e| e.physical);
            return;
        }
        let mut max_p = 0u32;
        let mut already_sorted = true;
        let mut prev = 0u32;
        for &e in &self.entries {
            if e.physical < prev {
                already_sorted = false;
            }
            prev = e.physical;
            max_p |= e.physical;
        }
        if already_sorted {
            return;
        }
        let p0 = (max_p & 0x7FF) != 0;
        let p1 = ((max_p >> 11) & 0x7FF) != 0;
        let p2 = (max_p >> 22) != 0;
        let mut h0 = [0u32; 2048];
        let mut h1 = [0u32; 2048];
        let mut h2 = [0u32; 1024];
        for &e in &self.entries {
            let k = e.physical;
            if p0 {
                h0[(k & 0x7FF) as usize] += 1;
            }
            if p1 {
                h1[((k >> 11) & 0x7FF) as usize] += 1;
            }
            if p2 {
                h2[(k >> 22) as usize] += 1;
            }
        }
        self.sort_tmp.resize(n, EpEntry::default());
        let mut in_tmp = false;
        let scatter = |src: &[EpEntry], dst: &mut [EpEntry], hist: &mut [u32], shift: u32, m: u32| {
            let mut sum = 0u32;
            for c in hist.iter_mut() {
                let v = *c;
                *c = sum;
                sum += v;
            }
            for &item in src {
                let b = ((item.physical >> shift) & m) as usize;
                let pos = hist[b] as usize;
                hist[b] = (pos + 1) as u32;
                dst[pos] = item;
            }
        };
        if p0 {
            scatter(&self.entries, &mut self.sort_tmp, &mut h0, 0, 0x7FF);
            in_tmp = true;
        }
        if p1 {
            if in_tmp {
                scatter(&self.sort_tmp, &mut self.entries, &mut h1, 11, 0x7FF);
            } else {
                scatter(&self.entries, &mut self.sort_tmp, &mut h1, 11, 0x7FF);
            }
            in_tmp = !in_tmp;
        }
        if p2 {
            if in_tmp {
                scatter(&self.sort_tmp, &mut self.entries, &mut h2, 22, 0x3FF);
            } else {
                scatter(&self.entries, &mut self.sort_tmp, &mut h2, 22, 0x3FF);
            }
            in_tmp = !in_tmp;
        }
        if in_tmp {
            std::mem::swap(&mut self.entries, &mut self.sort_tmp);
        }
    }
}

struct OccRayPoolState {
    shutdown: bool,
    active_workers: usize,
    batch: Option<Arc<OccRayBatch>>,
}

struct OccRayPoolShared {
    state: Mutex<OccRayPoolState>,
    generation: CachePadded<AtomicU64>,
    next_job: CachePadded<AtomicUsize>,
    active_count: AtomicUsize,
    done_workers: CachePadded<AtomicUsize>,
    sleeping_workers: CachePadded<AtomicUsize>,
    main_sleeping: CachePadded<AtomicBool>,
    contention_decay: AtomicU32,
    cv_work: Condvar,
    done_mu: Mutex<()>,
    cv_done: Condvar,
    outputs: Vec<Mutex<OccRayWorkerOut>>,
}

/// Safe (`#![forbid(unsafe_code)]`) persistent hybrid-spin work-stealing worker pool
/// for large-frame rolling occupancy ray tracing.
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
                ep_hits: Vec::new(),
                touched: false,
            }));
        }
        let shared = Arc::new(OccRayPoolShared {
            state: Mutex::new(OccRayPoolState {
                shutdown: false,
                active_workers: 0,
                batch: None,
            }),
            generation: CachePadded(AtomicU64::new(0)),
            next_job: CachePadded(AtomicUsize::new(0)),
            active_count: AtomicUsize::new(0),
            done_workers: CachePadded(AtomicUsize::new(0)),
            sleeping_workers: CachePadded(AtomicUsize::new(0)),
            main_sleeping: CachePadded(AtomicBool::new(false)),
            contention_decay: AtomicU32::new(0),
            cv_work: Condvar::new(),
            done_mu: Mutex::new(()),
            cv_done: Condvar::new(),
            outputs,
        });
        let mut handles = Vec::with_capacity(num_workers);
        for id in 0..num_workers {
            let s = Arc::clone(&shared);
            handles.push(std::thread::spawn(move || {
                let mut seen_gen = 0u64;
                loop {
                    let mut gen = s.generation.0.load(Ordering::Acquire);
                    if gen == seen_gen {
                        let spin_budget = if s.contention_decay.load(Ordering::Relaxed) > 0 {
                            OCC_WORKER_SPIN_CONTENDED
                        } else {
                            OCC_WORKER_SPIN_FAST
                        };
                        for _ in 0..spin_budget {
                            hint::spin_loop();
                            gen = s.generation.0.load(Ordering::Acquire);
                            if gen != seen_gen {
                                break;
                            }
                        }
                    }
                    let batch = {
                        let mut st = s.state.lock().unwrap();
                        if s.generation.0.load(Ordering::SeqCst) == seen_gen && !st.shutdown {
                            s.sleeping_workers.0.fetch_add(1, Ordering::SeqCst);
                            while s.generation.0.load(Ordering::SeqCst) == seen_gen && !st.shutdown {
                                st = s.cv_work.wait(st).unwrap();
                            }
                            s.sleeping_workers.0.fetch_sub(1, Ordering::Relaxed);
                        }
                        if st.shutdown {
                            return;
                        }
                        seen_gen = s.generation.0.load(Ordering::Acquire);
                        if id < st.active_workers {
                            st.batch.clone()
                        } else {
                            None
                        }
                    };
                    if let Some(b) = batch {
                        let total_jobs = b.jobs.len();
                        {
                            let mut out = s.outputs[id].lock().unwrap();
                            if out.free_bits.len() < b.n_words {
                                out.free_bits.resize(b.n_words, 0);
                            }
                            out.ep_hits.clear();
                            out.touched = false;
                            let ep_bits = b.ep_bits.as_slice();
                            let ep_summary = b.ep_summary.as_slice();
                            let out_ref = &mut *out;
                            let fb = &mut out_ref.free_bits[..b.n_words];
                            let eh = &mut out_ref.ep_hits;
                            let mut any = false;
                            loop {
                                let start =
                                    s.next_job.0.fetch_add(OCC_RAY_STEAL_CHUNK, Ordering::Relaxed);
                                if start >= total_jobs {
                                    break;
                                }
                                any = true;
                                let end = (start + OCC_RAY_STEAL_CHUNK).min(total_jobs);
                                RollingOccupancyGrid::trace_ray_batch_into(
                                    b.size_x, b.size_y, b.size_z, b.ring_x, b.ring_y, b.ring_z,
                                    b.map_min_x, b.map_min_y, b.map_min_z, b.res, b.max_steps,
                                    b.sensor_x, b.sensor_y, b.sensor_z, b.sc, b.sensor_p,
                                    &b.jobs[start..end],
                                    fb, ep_bits, ep_summary,
                                    |physical| eh.push(physical as u32),
                                );
                            }
                            out_ref.touched = any;
                        }
                        drop(b);
                        let active = s.active_count.load(Ordering::Acquire);
                        let prev = s.done_workers.0.fetch_add(1, Ordering::SeqCst);
                        if prev + 1 == active && s.main_sleeping.0.load(Ordering::SeqCst) {
                            let _g = s.done_mu.lock().unwrap();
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
        ep_table: &mut FlatEndpointTable,
    ) -> (Vec<RayJob>, Vec<u64>, Vec<u64>) {
        let active = active_workers.min(self.num_workers);
        let n_words = batch.n_words;
        let arc = Arc::new(batch);
        self.shared.next_job.0.store(0, Ordering::Relaxed);
        self.shared.active_count.store(active, Ordering::Relaxed);
        self.shared.done_workers.0.store(0, Ordering::Relaxed);
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&arc));
            st.active_workers = active;
            let next_gen = self.shared.generation.0.load(Ordering::Relaxed).wrapping_add(1);
            self.shared.generation.0.store(next_gen, Ordering::SeqCst);
            if self.shared.sleeping_workers.0.load(Ordering::SeqCst) > 0 {
                self.shared.cv_work.notify_all();
            }
        }

        let total_jobs = arc.jobs.len();
        let ep_bits = arc.ep_bits.as_slice();
        let ep_summary = arc.ep_summary.as_slice();
        loop {
            let start = self
                .shared
                .next_job
                .0
                .fetch_add(OCC_RAY_STEAL_CHUNK, Ordering::Relaxed);
            if start >= total_jobs {
                break;
            }
            let end = (start + OCC_RAY_STEAL_CHUNK).min(total_jobs);
            RollingOccupancyGrid::trace_ray_batch_into(
                arc.size_x, arc.size_y, arc.size_z, arc.ring_x, arc.ring_y, arc.ring_z,
                arc.map_min_x, arc.map_min_y, arc.map_min_z, arc.res, arc.max_steps,
                arc.sensor_x, arc.sensor_y, arc.sensor_z, arc.sc, arc.sensor_p,
                &arc.jobs[start..end],
                main_free, ep_bits, ep_summary,
                |physical| ep_table.add_ray(physical),
            );
        }

        let mut done = self.shared.done_workers.0.load(Ordering::Acquire);
        let decayed = self.shared.contention_decay.load(Ordering::Relaxed);
        let main_spin = if decayed > 0 {
            OCC_MAIN_SPIN_CONTENDED
        } else {
            OCC_MAIN_SPIN_FAST
        };
        if done < active {
            for _ in 0..main_spin {
                hint::spin_loop();
                done = self.shared.done_workers.0.load(Ordering::Acquire);
                if done == active {
                    break;
                }
            }
        }
        if done < active {
            // External preemption stalled a worker beyond spin budget: drop spin
            // immediately so sibling daemons on shared ARM64 cores are not starved.
            self.shared
                .contention_decay
                .store(OCC_CONTENTION_DECAY_STEPS, Ordering::Relaxed);
            let mut guard = self.shared.done_mu.lock().unwrap();
            self.shared.main_sleeping.0.store(true, Ordering::SeqCst);
            while self.shared.done_workers.0.load(Ordering::SeqCst) < active {
                guard = self.shared.cv_done.wait(guard).unwrap();
            }
            self.shared.main_sleeping.0.store(false, Ordering::Relaxed);
        } else if decayed > 0 {
            self.shared
                .contention_decay
                .store(decayed - 1, Ordering::Relaxed);
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = None;
        }
        for id in 0..active {
            let mut out = self.shared.outputs[id].lock().unwrap();
            let out_ref = &mut *out;
            if out_ref.touched {
                for (dst, src) in main_free[..n_words]
                    .iter_mut()
                    .zip(out_ref.free_bits[..n_words].iter_mut())
                {
                    *dst |= *src;
                    *src = 0;
                }
                for &p in &out_ref.ep_hits {
                    ep_table.add_ray(p as usize);
                }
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
    min_observed_ns: i64,
    decay_buf: Vec<usize>,
    /// Compact `[min_x, min_y, min_z, max_x, max_y, max_z]` per hit cell (`u32` key).
    hit_bounds: FastHashMap<u32, [f64; 6]>,
    ep_table: FlatEndpointTable,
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
            min_observed_ns: i64::MAX,
            decay_buf: Vec::new(),
            hit_bounds: fast_map_with_capacity(256),
            ep_table: FlatEndpointTable::new(),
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
        self.min_observed_ns = i64::MAX;
        self.decay_buf.clear();
        self.hit_bounds.clear();
        self.ep_table.entries.clear();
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

    #[inline]
    fn logical_to_physical(&self, lx: i32, ly: i32, lz: i32) -> Option<usize> {
        if lx < 0
            || ly < 0
            || lz < 0
            || lx >= self.config.size_x
            || ly >= self.config.size_y
            || lz >= self.config.size_z
        {
            return None;
        }
        Some(self.physical_index(CellCoord { x: lx, y: ly, z: lz }))
    }

    fn update_inflation_in_box(
        &mut self,
        occupied: CellCoord,
        delta: i32,
        x_bounds: (i32, i32),
        y_bounds: (i32, i32),
        z_bounds: (i32, i32),
        mark_dirty: bool,
    ) -> MapResult<()> {
        if self.inflation_spans.is_empty() {
            return Ok(());
        }
        let z_lo = z_bounds.0.max(occupied.z - self.inflation_z_down);
        let z_hi = z_bounds.1.min(occupied.z + self.inflation_z_up);
        if z_lo > z_hi {
            return Ok(());
        }
        let sx = self.config.size_x;
        let sy = self.config.size_y;
        let sz = self.config.size_z;
        let sx_u = sx as usize;
        let plane = sx_u * (sy as usize);
        let wrap_x = sx - self.ring_x;

        let apply_span_inc = |counts: &mut [u16],
                              inflated_bits: &mut [u64],
                              dirty: &mut bool,
                              row_base: usize,
                              px_begin: i32,
                              px_end: i32|
         -> MapResult<()> {
            let start = row_base + px_begin as usize;
            let end = row_base + px_end as usize;
            for slot in &mut counts[start..=end] {
                let c = *slot;
                if c == u16::MAX {
                    return Err(MapError::overflow(
                        "rolling occupancy inflation count overflow",
                    ));
                }
                *slot = c + 1;
            }
            // Every cell in `[start..=end]` now has count >= 1: set bits in 1-2 word ops.
            let mut cur = start;
            let mut rem = end - start + 1;
            let mut any_new = false;
            while rem > 0 {
                let wi = cur >> 6;
                let off = cur & 63;
                let chunk = rem.min(64 - off);
                let mask = if chunk == 64 {
                    !0u64
                } else {
                    ((1u64 << chunk) - 1) << off
                };
                let prev = inflated_bits[wi];
                if (prev & mask) != mask {
                    inflated_bits[wi] = prev | mask;
                    any_new = true;
                }
                cur += chunk;
                rem -= chunk;
            }
            if mark_dirty && any_new {
                *dirty = true;
            }
            Ok(())
        };

        let apply_span_dec = |counts: &mut [u16],
                              inflated_bits: &mut [u64],
                              dirty: &mut bool,
                              row_base: usize,
                              px_begin: i32,
                              px_end: i32| {
            let start = row_base + px_begin as usize;
            let end = row_base + px_end as usize;
            let mut any_cleared = false;
            for (off, slot) in counts[start..=end].iter_mut().enumerate() {
                let c = *slot;
                if c > 0 {
                    let next = c - 1;
                    *slot = next;
                    if next == 0 {
                        set_bit(inflated_bits, start + off, false);
                        any_cleared = true;
                    }
                }
            }
            if mark_dirty && any_cleared {
                *dirty = true;
            }
        };

        for tz in z_lo..=z_hi {
            let mut pz = tz + self.ring_z;
            if pz >= sz {
                pz -= sz;
            }
            let z_off = (pz as usize) * plane;
            for span in &self.inflation_spans {
                let ty = occupied.y + span.dy;
                if ty < y_bounds.0 || ty > y_bounds.1 {
                    continue;
                }
                let tx_lo = x_bounds.0.max(occupied.x + span.x_min);
                let tx_hi = x_bounds.1.min(occupied.x + span.x_max);
                if tx_lo > tx_hi {
                    continue;
                }
                let mut py = ty + self.ring_y;
                if py >= sy {
                    py -= sy;
                }
                let row_base = z_off + (py as usize) * sx_u;
                if delta > 0 {
                    if tx_hi < wrap_x {
                        apply_span_inc(
                            &mut self.inflation_counts,
                            &mut self.inflated_bits,
                            &mut self.collision_dirty,
                            row_base,
                            tx_lo + self.ring_x,
                            tx_hi + self.ring_x,
                        )?;
                    } else if tx_lo >= wrap_x {
                        apply_span_inc(
                            &mut self.inflation_counts,
                            &mut self.inflated_bits,
                            &mut self.collision_dirty,
                            row_base,
                            tx_lo - wrap_x,
                            tx_hi - wrap_x,
                        )?;
                    } else {
                        apply_span_inc(
                            &mut self.inflation_counts,
                            &mut self.inflated_bits,
                            &mut self.collision_dirty,
                            row_base,
                            tx_lo + self.ring_x,
                            sx - 1,
                        )?;
                        apply_span_inc(
                            &mut self.inflation_counts,
                            &mut self.inflated_bits,
                            &mut self.collision_dirty,
                            row_base,
                            0,
                            tx_hi - wrap_x,
                        )?;
                    }
                } else if tx_hi < wrap_x {
                    apply_span_dec(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        tx_hi + self.ring_x,
                    );
                } else if tx_lo >= wrap_x {
                    apply_span_dec(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo - wrap_x,
                        tx_hi - wrap_x,
                    );
                } else {
                    apply_span_dec(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        tx_lo + self.ring_x,
                        sx - 1,
                    );
                    apply_span_dec(
                        &mut self.inflation_counts,
                        &mut self.inflated_bits,
                        &mut self.collision_dirty,
                        row_base,
                        0,
                        tx_hi - wrap_x,
                    );
                }
            }
        }
        Ok(())
    }

    fn update_inflation(&mut self, occupied: CellCoord, delta: i32) -> MapResult<()> {
        self.update_inflation_in_box(
            occupied,
            delta,
            (0, self.config.size_x - 1),
            (0, self.config.size_y - 1),
            (0, self.config.size_z - 1),
            true,
        )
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
            self.hit_bounds.remove(&(physical as u32));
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
            let sx = self.config.size_x;
            let sy = self.config.size_y;
            let sz = self.config.size_z;
            let sx_u = sx as usize;
            let plane = sx_u * (sy as usize);
            let ring_x = self.ring_x;
            let ring_y = self.ring_y;
            let ring_z = self.ring_z;
            let wrap_x = sx - ring_x;
            let keep_x_lo = shift_x.max(0);
            let keep_x_hi = (sx - 1).min(sx + shift_x - 1);
            let keep_y_lo = shift_y.max(0);
            let keep_y_hi = (sy - 1).min(sy + shift_y - 1);

            let scan_span = |mut phys: usize,
                             mut count: usize,
                             obs: &[u64],
                             inf: &[u64],
                             out: &mut Vec<usize>| {
                while count > 0 {
                    let wi = phys >> 6;
                    let off = phys & 63;
                    let chunk = count.min(64 - off);
                    let mask = if chunk == 64 {
                        !0u64
                    } else {
                        (1u64 << chunk) - 1
                    };
                    let mut active = ((obs[wi] | inf[wi]) >> off) & mask;
                    while active != 0 {
                        let tz = active.trailing_zeros() as usize;
                        out.push(phys + tz);
                        active &= active - 1;
                    }
                    phys += chunk;
                    count -= chunk;
                }
            };

            let scan_box = |lx0: i32,
                            lx1: i32,
                            ly0: i32,
                            ly1: i32,
                            lz0: i32,
                            lz1: i32,
                            obs: &[u64],
                            inf: &[u64],
                            out: &mut Vec<usize>| {
                if lx0 > lx1 || ly0 > ly1 || lz0 > lz1 {
                    return;
                }
                for lz in lz0..=lz1 {
                    let mut pz = lz + ring_z;
                    if pz >= sz {
                        pz -= sz;
                    }
                    let z_off = (pz as usize) * plane;
                    for ly in ly0..=ly1 {
                        let mut py = ly + ring_y;
                        if py >= sy {
                            py -= sy;
                        }
                        let row_base = z_off + (py as usize) * sx_u;
                        if lx1 < wrap_x {
                            scan_span(
                                row_base + (lx0 + ring_x) as usize,
                                (lx1 - lx0 + 1) as usize,
                                obs,
                                inf,
                                out,
                            );
                        } else if lx0 >= wrap_x {
                            scan_span(
                                row_base + (lx0 - wrap_x) as usize,
                                (lx1 - lx0 + 1) as usize,
                                obs,
                                inf,
                                out,
                            );
                        } else {
                            scan_span(
                                row_base + (lx0 + ring_x) as usize,
                                (wrap_x - lx0) as usize,
                                obs,
                                inf,
                                out,
                            );
                            scan_span(row_base, (lx1 - wrap_x + 1) as usize, obs, inf, out);
                        }
                    }
                }
            };

            // Partition the evicted region into 3 disjoint slabs (zero overlap, zero bitmap alloc)
            // and skip words where neither `observed_bits` nor `inflated_bits` has any set bits.
            if shift_x != 0 {
                let (ex0, ex1) = if shift_x > 0 {
                    (0, shift_x - 1)
                } else {
                    (sx + shift_x, sx - 1)
                };
                scan_box(
                    ex0,
                    ex1,
                    0,
                    sy - 1,
                    0,
                    sz - 1,
                    &self.observed_bits,
                    &self.inflated_bits,
                    &mut outgoing,
                );
            }
            if shift_y != 0 {
                let (ey0, ey1) = if shift_y > 0 {
                    (0, shift_y - 1)
                } else {
                    (sy + shift_y, sy - 1)
                };
                scan_box(
                    keep_x_lo,
                    keep_x_hi,
                    ey0,
                    ey1,
                    0,
                    sz - 1,
                    &self.observed_bits,
                    &self.inflated_bits,
                    &mut outgoing,
                );
            }
            if shift_z != 0 {
                let (ez0, ez1) = if shift_z > 0 {
                    (0, shift_z - 1)
                } else {
                    (sz + shift_z, sz - 1)
                };
                scan_box(
                    keep_x_lo,
                    keep_x_hi,
                    keep_y_lo,
                    keep_y_hi,
                    ez0,
                    ez1,
                    &self.observed_bits,
                    &self.inflated_bits,
                    &mut outgoing,
                );
            }
        }

        let chunk = self.chunk_from_physical_indices(&outgoing, stamp_ns, self.generation + 1);
        let unknown = Cell::unknown(self.config.min_log_odds);

        if full_reset {
            self.cells.fill(unknown);
            if !self.last_observed_ns.is_empty() {
                self.last_observed_ns.fill(0);
            }
            self.min_observed_ns = i64::MAX;
            self.hit_bounds.clear();
            self.observed_bits.fill(0);
            self.measured_occupied_bits.fill(0);
            self.known_free_bits.fill(0);
            self.stable_free_bits.fill(0);
            self.occupied_bits.fill(0);
            self.inflation_counts.fill(0);
            self.inflated_bits.fill(0);
        } else {
            let keep_x = (shift_x.max(0), (self.config.size_x - 1).min(self.config.size_x + shift_x - 1));
            let keep_y = (shift_y.max(0), (self.config.size_y - 1).min(self.config.size_y + shift_y - 1));
            let keep_z = (shift_z.max(0), (self.config.size_z - 1).min(self.config.size_z + shift_z - 1));
            let track_decay = !self.last_observed_ns.is_empty();

            for &index in &outgoing {
                if self.cells[index].has_hit_bounds {
                    self.hit_bounds.remove(&(index as u32));
                }
                if bit_set(&self.occupied_bits, index) && !self.inflation_spans.is_empty() {
                    let occupied = self.physical_to_logical(index);
                    let _ = self.update_inflation_in_box(
                        occupied, -1, keep_x, keep_y, keep_z, false,
                    );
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
            }
        }

        let res = self.config.resolution_m;
        self.origin_x_m = ((self.origin_x_m / res).round() + (shift_x as f64)) * res;
        self.origin_y_m = ((self.origin_y_m / res).round() + (shift_y as f64)) * res;
        self.origin_z_m = ((self.origin_z_m / res).round() + (shift_z as f64)) * res;
        self.ring_x = (self.ring_x + shift_x).rem_euclid(self.config.size_x);
        self.ring_y = (self.ring_y + shift_y).rem_euclid(self.config.size_y);
        self.ring_z = (self.ring_z + shift_z).rem_euclid(self.config.size_z);
        self.stamp_ns = self.stamp_ns.max(stamp_ns);
        if commit_revision {
            self.generation += 1;
            self.collision_dirty = false;
        }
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

    fn decay_internal(&mut self, now_ns: i64) -> MapResult<usize> {
        if self.config.decay_after_ns == 0 || now_ns <= 0 || self.last_observed_ns.is_empty() {
            return Ok(0);
        }
        if self.min_observed_ns == i64::MAX
            || now_ns.saturating_sub(self.min_observed_ns) < self.config.decay_after_ns
        {
            return Ok(0);
        }
        let decay_after = self.config.decay_after_ns;
        let mut to_visit = std::mem::take(&mut self.decay_buf);
        to_visit.clear();
        let mut next_min = i64::MAX;
        let last_obs = &self.last_observed_ns;
        for_each_set_bit(&self.observed_bits, self.cells.len(), |p| {
            let last_ns = last_obs[p];
            if last_ns <= 0 {
                return;
            }
            if now_ns - last_ns >= decay_after {
                to_visit.push(p);
            } else if last_ns < next_min {
                next_min = last_ns;
            }
        });
        let mut changed = 0usize;
        let unknown = Cell::unknown(self.config.min_log_odds);
        for &physical in &to_visit {
            let last_ns = self.last_observed_ns[physical];
            if !self.cells[physical].observed
                || last_ns <= 0
                || now_ns - last_ns < decay_after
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
                if now_ns < next_min {
                    next_min = now_ns;
                }
            }
            if let Err(err) = self.refresh_membership(physical) {
                self.decay_buf = to_visit;
                return Err(err);
            }
            if self.cells[physical].log_odds != previous {
                changed += 1;
            }
        }
        self.min_observed_ns = next_min;
        self.decay_buf = to_visit;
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
    fn trace_ray_free_into<F: FnMut(usize)>(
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
        free_bits: &mut [u64],
        ep_bits: &[u64],
        ep_summary: &[u64],
        mut on_ep_hit: F,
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
        let dx_m = origin_x_m - end_x_m;
        let dy_m = origin_y_m - end_y_m;
        let dz_m = origin_z_m - end_z_m;
        let cell_x = (map_min_x + endpoint.x as i64) as f64;
        let cell_y = (map_min_y + endpoint.y as i64) as f64;
        let cell_z = (map_min_z + endpoint.z as i64) as f64;

        let step_x = if dx_m > 0.0 { 1 } else if dx_m < 0.0 { -1 } else { 0 };
        let step_y = if dy_m > 0.0 { 1 } else if dy_m < 0.0 { -1 } else { 0 };
        let step_z = if dz_m > 0.0 { 1 } else if dz_m < 0.0 { -1 } else { 0 };

        let mut rem_x = (sensor.x - endpoint.x).abs();
        let mut rem_y = (sensor.y - endpoint.y).abs();
        let mut rem_z = (sensor.z - endpoint.z).abs();

        #[inline(always)]
        fn min_f64(a: f64, b: f64) -> f64 {
            if a < b { a } else { b }
        }
        #[inline(always)]
        fn clamp01_f64(x: f64) -> f64 {
            if x < 0.0 {
                0.0
            } else if x > 1.0 {
                1.0
            } else {
                x
            }
        }

        let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
            let inv = res / dx_m;
            (inv, clamp01_f64(cell_x + 1.0 - start_x) * inv)
        } else if rem_x > 0 && step_x < 0 {
            let inv = -res / dx_m;
            (inv, clamp01_f64(start_x - cell_x) * inv)
        } else {
            (0.0, f64::INFINITY)
        };
        let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
            let inv = res / dy_m;
            (inv, clamp01_f64(cell_y + 1.0 - start_y) * inv)
        } else if rem_y > 0 && step_y < 0 {
            let inv = -res / dy_m;
            (inv, clamp01_f64(start_y - cell_y) * inv)
        } else {
            (0.0, f64::INFINITY)
        };
        let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
            let inv = res / dz_m;
            (inv, clamp01_f64(cell_z + 1.0 - start_z) * inv)
        } else if rem_z > 0 && step_z < 0 {
            let inv = -res / dz_m;
            (inv, clamp01_f64(start_z - cell_z) * inv)
        } else {
            (0.0, f64::INFINITY)
        };

        // Fast path when the entire segment stays inside physical [0, size) without wrapping:
        // branchless NaN-free `minsd` f64 DDA with word-coalesced `free_bits` writes.
        let no_wrap = (if step_x >= 0 { px + rem_x < size_x } else { px >= rem_x })
            && (if step_y >= 0 { py + rem_y < size_y } else { py >= rem_y })
            && (if step_z >= 0 { pz + rem_z < size_z } else { pz >= rem_z });

        const TIE_EPS: f64 = 4.0 * f64::EPSILON;
        let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);
        let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
        if no_wrap {
            if limit == 0 {
                return;
            }
            let dp_x = step_x as isize;
            let dp_y = (step_y as isize) * (size_x_u as isize);
            let dp_z = (step_z as isize) * (plane as isize);

            // Step 0: advance out of endpoint cell before entering the free-voxel loop.
            {
                let crossing = min_f64(min_f64(t_max_x, t_max_y), t_max_z);
                let thresh = crossing + TIE_EPS;
                let mx = t_max_x <= thresh;
                let my = t_max_y <= thresh;
                let mz = t_max_z <= thresh;
                p = p.wrapping_add_signed(
                    (if mx { dp_x } else { 0 })
                        + (if my { dp_y } else { 0 })
                        + (if mz { dp_z } else { 0 }),
                );
                rem_x -= i32::from(mx);
                rem_y -= i32::from(my);
                rem_z -= i32::from(mz);
                t_max_x = if rem_x == 0 {
                    f64::INFINITY
                } else {
                    t_max_x + if mx { t_delta_x } else { 0.0 }
                };
                t_max_y = if rem_y == 0 {
                    f64::INFINITY
                } else {
                    t_max_y + if my { t_delta_y } else { 0.0 }
                };
                t_max_z = if rem_z == 0 {
                    f64::INFINITY
                } else {
                    t_max_z + if mz { t_delta_z } else { 0.0 }
                };
            }

            let mut cur_wi = usize::MAX;
            let mut cur_acc = 0u64;
            let mut cur_ep = 0u64;
            for _ in 1..=limit {
                if p == sensor_p {
                    break;
                }
                let wi = p >> 6;
                let bit = 1u64 << (p & 63);
                if wi != cur_wi {
                    if cur_wi != usize::MAX {
                        free_bits[cur_wi] |= cur_acc;
                    }
                    cur_wi = wi;
                    cur_acc = bit;
                    cur_ep = if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) != 0 {
                        ep_bits[wi]
                    } else {
                        0
                    };
                } else {
                    cur_acc |= bit;
                }
                if (cur_ep & bit) != 0 {
                    on_ep_hit(p);
                }

                let crossing = min_f64(min_f64(t_max_x, t_max_y), t_max_z);
                let thresh = crossing + TIE_EPS;
                let mx = t_max_x <= thresh;
                let my = t_max_y <= thresh;
                let mz = t_max_z <= thresh;
                p = p.wrapping_add_signed(
                    (if mx { dp_x } else { 0 })
                        + (if my { dp_y } else { 0 })
                        + (if mz { dp_z } else { 0 }),
                );
                rem_x -= i32::from(mx);
                rem_y -= i32::from(my);
                rem_z -= i32::from(mz);
                t_max_x = if rem_x == 0 {
                    f64::INFINITY
                } else {
                    t_max_x + if mx { t_delta_x } else { 0.0 }
                };
                t_max_y = if rem_y == 0 {
                    f64::INFINITY
                } else {
                    t_max_y + if my { t_delta_y } else { 0.0 }
                };
                t_max_z = if rem_z == 0 {
                    f64::INFINITY
                } else {
                    t_max_z + if mz { t_delta_z } else { 0.0 }
                };
            }
            if cur_wi != usize::MAX {
                free_bits[cur_wi] |= cur_acc;
            }
            return;
        }

        let step_wrap = |p: &mut usize,
                         coord: &mut i32,
                         rem: &mut i32,
                         t_max: &mut f64,
                         step: i32,
                         size: i32,
                         stride: usize,
                         wrap_delta: usize,
                         t_delta: f64| {
            if step > 0 {
                if *coord + 1 == size {
                    *coord = 0;
                    *p -= wrap_delta;
                } else {
                    *coord += 1;
                    *p += stride;
                }
            } else if *coord == 0 {
                *coord = size - 1;
                *p += wrap_delta;
            } else {
                *coord -= 1;
                *p -= stride;
            }
            *rem -= 1;
            *t_max = if *rem == 0 { f64::INFINITY } else { *t_max + t_delta };
        };

        let plane_minus_sx = plane - size_x_u;
        let z_wrap = (size_z as usize - 1) * plane;
        let mut cur_wi = usize::MAX;
        let mut cur_acc = 0u64;
        let mut cur_ep = 0u64;
        for visited in 0..=limit {
            if p == sensor_p {
                break;
            }
            if visited > 0 {
                let wi = p >> 6;
                let bit = 1u64 << (p & 63);
                if wi != cur_wi {
                    if cur_wi != usize::MAX {
                        free_bits[cur_wi] |= cur_acc;
                    }
                    cur_wi = wi;
                    cur_acc = bit;
                    cur_ep = if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) != 0 {
                        ep_bits[wi]
                    } else {
                        0
                    };
                } else {
                    cur_acc |= bit;
                }
                if (cur_ep & bit) != 0 {
                    on_ep_hit(p);
                }
            }
            let crossing = t_max_x.min(t_max_y).min(t_max_z);
            let thresh = crossing + 4.0 * f64::EPSILON * crossing.max(1.0);
            if t_max_x <= thresh {
                step_wrap(&mut p, &mut px, &mut rem_x, &mut t_max_x, step_x, size_x, 1, size_x_u - 1, t_delta_x);
            }
            if t_max_y <= thresh {
                step_wrap(&mut p, &mut py, &mut rem_y, &mut t_max_y, step_y, size_y, size_x_u, plane_minus_sx, t_delta_y);
            }
            if t_max_z <= thresh {
                step_wrap(&mut p, &mut pz, &mut rem_z, &mut t_max_z, step_z, size_z, plane, z_wrap, t_delta_z);
            }
        }
        if cur_wi != usize::MAX {
            free_bits[cur_wi] |= cur_acc;
        }
    }

    /// Dual-ray lockstep batch tracer: overlaps two independent `no_wrap` f64 DDA
    /// dependency chains across superscalar FP pipes (bit-exact with `trace_ray_free_into`).
    #[allow(clippy::too_many_arguments)]
    fn trace_ray_batch_into<F: FnMut(usize)>(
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
        jobs: &[RayJob],
        free_bits: &mut [u64],
        ep_bits: &[u64],
        ep_summary: &[u64],
        mut on_ep_hit: F,
    ) {
        const TIE_EPS: f64 = 4.0 * f64::EPSILON;
        #[inline(always)]
        fn min_f64(a: f64, b: f64) -> f64 {
            if a < b { a } else { b }
        }
        #[inline(always)]
        fn clamp01_f64(x: f64) -> f64 {
            if x < 0.0 {
                0.0
            } else if x > 1.0 {
                1.0
            } else {
                x
            }
        }

        struct NoWrapRay {
            p: usize,
            dp_x: isize,
            dp_y: isize,
            dp_z: isize,
            rem_x: i32,
            rem_y: i32,
            rem_z: i32,
            t_max_x: f64,
            t_max_y: f64,
            t_max_z: f64,
            t_delta_x: f64,
            t_delta_y: f64,
            t_delta_z: f64,
            steps: usize,
            cur_wi: usize,
            cur_acc: u64,
            cur_ep: u64,
        }

        let size_x_u = size_x as usize;
        let size_y_u = size_y as usize;
        let plane = size_x_u * size_y_u;

        let try_init_no_wrap = |job: &RayJob| -> Option<NoWrapRay> {
            let endpoint = job.endpoint;
            if endpoint == sensor {
                return None;
            }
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
            let dx_m = origin_x_m - job.hit_x;
            let dy_m = origin_y_m - job.hit_y;
            let dz_m = origin_z_m - job.hit_z;
            let step_x = if dx_m > 0.0 { 1 } else if dx_m < 0.0 { -1 } else { 0 };
            let step_y = if dy_m > 0.0 { 1 } else if dy_m < 0.0 { -1 } else { 0 };
            let step_z = if dz_m > 0.0 { 1 } else if dz_m < 0.0 { -1 } else { 0 };
            let mut rem_x = (sensor.x - endpoint.x).abs();
            let mut rem_y = (sensor.y - endpoint.y).abs();
            let mut rem_z = (sensor.z - endpoint.z).abs();
            let no_wrap = (if step_x >= 0 { px + rem_x < size_x } else { px >= rem_x })
                && (if step_y >= 0 { py + rem_y < size_y } else { py >= rem_y })
                && (if step_z >= 0 { pz + rem_z < size_z } else { pz >= rem_z });
            if !no_wrap {
                return None;
            }
            let limit = ((rem_x + rem_y + rem_z) as usize).min(max_steps);
            if limit == 0 {
                return None;
            }
            let start_x = job.hit_x / res;
            let start_y = job.hit_y / res;
            let start_z = job.hit_z / res;
            let cell_x = (map_min_x + endpoint.x as i64) as f64;
            let cell_y = (map_min_y + endpoint.y as i64) as f64;
            let cell_z = (map_min_z + endpoint.z as i64) as f64;
            let (t_delta_x, mut t_max_x) = if rem_x > 0 && step_x > 0 {
                let inv = res / dx_m;
                (inv, clamp01_f64(cell_x + 1.0 - start_x) * inv)
            } else if rem_x > 0 && step_x < 0 {
                let inv = -res / dx_m;
                (inv, clamp01_f64(start_x - cell_x) * inv)
            } else {
                (0.0, f64::INFINITY)
            };
            let (t_delta_y, mut t_max_y) = if rem_y > 0 && step_y > 0 {
                let inv = res / dy_m;
                (inv, clamp01_f64(cell_y + 1.0 - start_y) * inv)
            } else if rem_y > 0 && step_y < 0 {
                let inv = -res / dy_m;
                (inv, clamp01_f64(start_y - cell_y) * inv)
            } else {
                (0.0, f64::INFINITY)
            };
            let (t_delta_z, mut t_max_z) = if rem_z > 0 && step_z > 0 {
                let inv = res / dz_m;
                (inv, clamp01_f64(cell_z + 1.0 - start_z) * inv)
            } else if rem_z > 0 && step_z < 0 {
                let inv = -res / dz_m;
                (inv, clamp01_f64(start_z - cell_z) * inv)
            } else {
                (0.0, f64::INFINITY)
            };
            let dp_x = step_x as isize;
            let dp_y = (step_y as isize) * (size_x_u as isize);
            let dp_z = (step_z as isize) * (plane as isize);
            let mut p = ((pz as usize) * size_y_u + (py as usize)) * size_x_u + (px as usize);

            // Step 0: advance out of endpoint cell.
            let crossing = min_f64(min_f64(t_max_x, t_max_y), t_max_z);
            let thresh = crossing + TIE_EPS;
            let mx = t_max_x <= thresh;
            let my = t_max_y <= thresh;
            let mz = t_max_z <= thresh;
            p = p.wrapping_add_signed(
                (if mx { dp_x } else { 0 })
                    + (if my { dp_y } else { 0 })
                    + (if mz { dp_z } else { 0 }),
            );
            rem_x -= i32::from(mx);
            rem_y -= i32::from(my);
            rem_z -= i32::from(mz);
            t_max_x = if rem_x == 0 { f64::INFINITY } else { t_max_x + if mx { t_delta_x } else { 0.0 } };
            t_max_y = if rem_y == 0 { f64::INFINITY } else { t_max_y + if my { t_delta_y } else { 0.0 } };
            t_max_z = if rem_z == 0 { f64::INFINITY } else { t_max_z + if mz { t_delta_z } else { 0.0 } };
            Some(NoWrapRay {
                p,
                dp_x,
                dp_y,
                dp_z,
                rem_x,
                rem_y,
                rem_z,
                t_max_x,
                t_max_y,
                t_max_z,
                t_delta_x,
                t_delta_y,
                t_delta_z,
                steps: limit,
                cur_wi: usize::MAX,
                cur_acc: 0,
                cur_ep: 0,
            })
        };

        #[inline(always)]
        fn visit_and_step<F: FnMut(usize)>(
            r: &mut NoWrapRay,
            free_bits: &mut [u64],
            ep_bits: &[u64],
            ep_summary: &[u64],
            on_ep_hit: &mut F,
        ) {
            let wi = r.p >> 6;
            let bit = 1u64 << (r.p & 63);
            if wi != r.cur_wi {
                if r.cur_wi != usize::MAX {
                    free_bits[r.cur_wi] |= r.cur_acc;
                }
                r.cur_wi = wi;
                r.cur_acc = bit;
                r.cur_ep = if (ep_summary[wi >> 6] & (1u64 << (wi & 63))) != 0 {
                    ep_bits[wi]
                } else {
                    0
                };
            } else {
                r.cur_acc |= bit;
            }
            if (r.cur_ep & bit) != 0 {
                on_ep_hit(r.p);
            }
            let crossing = min_f64(min_f64(r.t_max_x, r.t_max_y), r.t_max_z);
            let thresh = crossing + TIE_EPS;
            let mx = r.t_max_x <= thresh;
            let my = r.t_max_y <= thresh;
            let mz = r.t_max_z <= thresh;
            r.p = r.p.wrapping_add_signed(
                (if mx { r.dp_x } else { 0 })
                    + (if my { r.dp_y } else { 0 })
                    + (if mz { r.dp_z } else { 0 }),
            );
            r.rem_x -= i32::from(mx);
            r.rem_y -= i32::from(my);
            r.rem_z -= i32::from(mz);
            r.t_max_x = if r.rem_x == 0 {
                f64::INFINITY
            } else {
                r.t_max_x + if mx { r.t_delta_x } else { 0.0 }
            };
            r.t_max_y = if r.rem_y == 0 {
                f64::INFINITY
            } else {
                r.t_max_y + if my { r.t_delta_y } else { 0.0 }
            };
            r.t_max_z = if r.rem_z == 0 {
                f64::INFINITY
            } else {
                r.t_max_z + if mz { r.t_delta_z } else { 0.0 }
            };
            r.steps -= 1;
        }

        #[inline(always)]
        fn finish_ray<F: FnMut(usize)>(
            mut r: NoWrapRay,
            sensor_p: usize,
            free_bits: &mut [u64],
            ep_bits: &[u64],
            ep_summary: &[u64],
            on_ep_hit: &mut F,
        ) {
            while r.steps > 0 && r.p != sensor_p {
                visit_and_step(&mut r, free_bits, ep_bits, ep_summary, on_ep_hit);
            }
            if r.cur_wi != usize::MAX {
                free_bits[r.cur_wi] |= r.cur_acc;
            }
        }

        let mut pending: Option<NoWrapRay> = None;
        for job in jobs {
            if let Some(mut rb) = try_init_no_wrap(job) {
                if let Some(mut ra) = pending.take() {
                    while ra.steps > 0 && rb.steps > 0 && ra.p != sensor_p && rb.p != sensor_p {
                        visit_and_step(&mut ra, free_bits, ep_bits, ep_summary, &mut on_ep_hit);
                        visit_and_step(&mut rb, free_bits, ep_bits, ep_summary, &mut on_ep_hit);
                    }
                    if ra.steps > 0 && ra.p != sensor_p {
                        if rb.cur_wi != usize::MAX {
                            free_bits[rb.cur_wi] |= rb.cur_acc;
                        }
                        pending = Some(ra);
                    } else if rb.steps > 0 && rb.p != sensor_p {
                        if ra.cur_wi != usize::MAX {
                            free_bits[ra.cur_wi] |= ra.cur_acc;
                        }
                        pending = Some(rb);
                    } else {
                        if ra.cur_wi != usize::MAX {
                            free_bits[ra.cur_wi] |= ra.cur_acc;
                        }
                        if rb.cur_wi != usize::MAX {
                            free_bits[rb.cur_wi] |= rb.cur_acc;
                        }
                    }
                } else {
                    pending = Some(rb);
                }
            } else {
                Self::trace_ray_free_into(
                    size_x, size_y, size_z, ring_x, ring_y, ring_z, map_min_x, map_min_y,
                    map_min_z, res, max_steps, origin_x_m, origin_y_m, origin_z_m, sensor,
                    sensor_p, job.hit_x, job.hit_y, job.hit_z, job.endpoint, free_bits, ep_bits,
                    ep_summary, &mut on_ep_hit,
                );
            }
        }
        if let Some(ra) = pending {
            finish_ray(ra, sensor_p, free_bits, ep_bits, ep_summary, &mut on_ep_hit);
        }
    }

    fn cleanup_touched(&mut self) {
        for e in &self.ep_table.entries {
            let ep_wi = (e.physical as usize) >> 6;
            self.ray_ep_bits[ep_wi] = 0;
            self.ray_ep_summary[ep_wi >> 6] = 0;
        }
        self.ep_table.entries.clear();
        self.ep_table.entry_bounds.clear();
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

        self.ep_table.prepare(cloud.point_count);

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
            let cx = fast_floor_i64(x_m / res) - map_min_x;
            let cy = fast_floor_i64(y_m / res) - map_min_y;
            let cz = fast_floor_i64(z_m / res) - map_min_z;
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

        let max_r = self.config.max_ray_range_m;
        let max_r_sq = max_r * max_r;
        let fast_f32_interleaved = cloud.layout == LT_MAP_CLOUD_XYZ_F32_INTERLEAVED
            && cloud.precise_xyz.is_none()
            && cloud.interleaved.len() >= cloud.point_count.saturating_mul(3);
        let fast_f32_soa = cloud.layout == LT_MAP_CLOUD_XYZ_F32_SOA
            && cloud.precise_xyz.is_none()
            && cloud.x.len() >= cloud.point_count
            && cloud.y.len() >= cloud.point_count
            && cloud.z.len() >= cloud.point_count;

        // Pass 1: ingest endpoints, accumulate per-cell hit bounds in L2-resident
        // `ep_table`, mark `ray_endpoint_bits`, and queue ray jobs.
        for point in 0..cloud.point_count {
            let (mut hit_x, mut hit_y, mut hit_z) = if fast_f32_interleaved {
                let b = point * 3;
                (
                    cloud.interleaved[b] as f64,
                    cloud.interleaved[b + 1] as f64,
                    cloud.interleaved[b + 2] as f64,
                )
            } else if fast_f32_soa {
                (
                    cloud.x[point] as f64,
                    cloud.y[point] as f64,
                    cloud.z[point] as f64,
                )
            } else {
                match cloud.read_f64_checked(point) {
                    Ok(p) => p,
                    Err(err) => {
                        self.cleanup_touched();
                        return Err(err);
                    }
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
            self.ep_table
                .record_hit(endpoint, reached_hit, hit_x, hit_y, hit_z);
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
        // across up to half the host cores via work-stealing into private free bitsets.
        let mut traced_free_rays = false;
        if let Some(sc) = sensor_coord {
            if !self.ray_jobs.is_empty() {
                traced_free_rays = true;
                let sensor_p = self.physical_index(sc);
                let jobs = &self.ray_jobs;
                let ep_bits = self.ray_ep_bits.as_slice();
                let n_words = self.ray_free_bits.len();
                let n_threads = if jobs.len() >= 2048 {
                    let cap = occ_max_threads();
                    cap.min(jobs.len() / 1024).max(1)
                } else {
                    1
                };
                if n_threads <= 1 {
                    let free_bits = self.ray_free_bits.as_mut_slice();
                    let ep_table = &mut self.ep_table;
                    let ep_summary = self.ray_ep_summary.as_slice();
                    Self::trace_ray_batch_into(
                        size_x, size_y, size_z, ring_x, ring_y, ring_z, map_min_x, map_min_y,
                        map_min_z, res, max_steps, sensor_x, sensor_y, sensor_z, sc, sensor_p,
                        jobs, free_bits, ep_bits, ep_summary,
                        |physical| ep_table.add_ray(physical),
                    );
                } else {
                    let extra = n_threads - 1;
                    let pool = self.ray_pool.get_or_insert_with(|| {
                        let max_extra = occ_max_threads().saturating_sub(1).max(1);
                        OccRayPool::new(max_extra)
                    });
                    let active_extra = extra.min(pool.num_workers);
                    let taken_jobs = std::mem::take(&mut self.ray_jobs);
                    let taken_ep = std::mem::take(&mut self.ray_ep_bits);
                    let taken_ep_sum = std::mem::take(&mut self.ray_ep_summary);
                    let batch = OccRayBatch {
                        jobs: taken_jobs,
                        ep_bits: taken_ep,
                        ep_summary: taken_ep_sum,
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
                        &mut self.ep_table,
                    );
                    self.ray_jobs = jobs_back;
                    self.ray_ep_bits = ep_back;
                    self.ray_ep_summary = ep_sum_back;
                }
            }
        }
        self.ray_jobs.clear();

        let global_cell = |val: f64| -> i64 { fast_floor_i64(val / res) };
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
        if track_decay && decay_stamp_ns > 0 && decay_stamp_ns < self.min_observed_ns {
            self.min_observed_ns = decay_stamp_ns;
        }
        let min_lo = self.config.min_log_odds;
        let max_lo = self.config.max_log_odds;
        let hit_lo = self.config.hit_log_odds;
        let miss_lo = self.config.miss_log_odds;

        // Pass 3a: resolve all endpoints in ascending physical order (exact majority vote)
        // and merge deduplicated per-cell hit bounds once per unique hit voxel.
        self.ep_table.last_unique = self.ep_table.entries.len();
        self.ep_table.sort_by_physical();
        let touched = std::mem::take(&mut self.ep_table.entries);
        let entry_bounds = std::mem::take(&mut self.ep_table.entry_bounds);
        if self.hit_bounds.capacity() < entry_bounds.len() {
            let need = entry_bounds.len().saturating_sub(self.hit_bounds.len());
            self.hit_bounds.reserve(need);
        }
        let pass3a_res: MapResult<()> = (|| {
            for &entry in &touched {
                let physical = entry.physical as usize;
                let total = entry.total;
                let hits = entry.hits;
                if entry.bounds_idx != u32::MAX {
                    use std::collections::hash_map::Entry;
                    let nb = entry_bounds[entry.bounds_idx as usize];
                    match self.hit_bounds.entry(entry.physical) {
                        Entry::Vacant(v) => {
                            v.insert(nb);
                            self.cells[physical].has_hit_bounds = true;
                            set_bit(&mut self.stable_free_bits, physical, false);
                            self.collision_dirty = true;
                        }
                        Entry::Occupied(mut o) => {
                            let b = o.get_mut();
                            if nb[0] < b[0]
                                || nb[1] < b[1]
                                || nb[2] < b[2]
                                || nb[3] > b[3]
                                || nb[4] > b[4]
                                || nb[5] > b[5]
                            {
                                for k in 0..3 {
                                    b[k] = b[k].min(nb[k]);
                                    b[k + 3] = b[k + 3].max(nb[k + 3]);
                                }
                                self.collision_dirty = true;
                            }
                        }
                    }
                }
                let hit = hits >= total - hits;
                let (was_stable_occ, was_stable_free, was_unresolved_occ, cur_lo) = {
                    let cell = &mut self.cells[physical];
                    let stable_occ = cell.observed
                        && cell.unresolved_hit
                        && !cell.ray_free
                        && cell.log_odds == max_lo;
                    let unresolved_occ = cell.observed && cell.unresolved_hit && !cell.ray_free;
                    let stable_free = cell.observed
                        && !cell.unresolved_hit
                        && cell.ray_free
                        && !cell.has_hit_bounds
                        && cell.log_odds == min_lo;
                    cell.unresolved_hit = hits > 0;
                    cell.ray_free = hits == 0;
                    cell.observed = true;
                    (stable_occ, stable_free, unresolved_occ, cell.log_odds)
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
                        self.refresh_membership(physical)?;
                    }
                } else if update <= 0.0 && cur_lo <= min_lo {
                    self.cells[physical].log_odds = min_lo;
                    if track_decay {
                        self.last_observed_ns[physical] = decay_stamp_ns;
                    }
                    let unchanged_occ = hits > 0
                        && was_unresolved_occ
                        && bit_set(&self.occupied_bits, physical)
                        && bit_set(&self.measured_occupied_bits, physical)
                        && !bit_set(&self.known_free_bits, physical)
                        && !bit_set(&self.stable_free_bits, physical);
                    let unchanged_free = hits == 0
                        && was_stable_free
                        && bit_set(&self.known_free_bits, physical)
                        && !bit_set(&self.occupied_bits, physical);
                    if !(unchanged_occ || unchanged_free) {
                        self.refresh_membership(physical)?;
                    }
                    stats.free_updates += 1;
                } else {
                    if !full_window_local {
                        let logical = self.physical_to_logical(physical);
                        let gx = map_min_x + logical.x as i64;
                        let gy = map_min_y + logical.y as i64;
                        let gz = map_min_z + logical.z as i64;
                        if gx < local_min_x
                            || gx > local_max_x
                            || gy < local_min_y
                            || gy > local_max_y
                            || gz < local_min_z
                            || gz > local_max_z
                        {
                            self.cells[physical].log_odds = min_lo;
                            self.refresh_membership(physical)?;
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
                    self.refresh_membership(physical)?;
                }
                let ep_wi = physical >> 6;
                if traced_free_rays {
                    self.ray_free_bits[ep_wi] &= !self.ray_ep_bits[ep_wi];
                }
                self.ray_ep_bits[ep_wi] = 0;
                self.ray_ep_summary[ep_wi >> 6] = 0;
            }
            Ok(())
        })();
        self.ep_table.entries = touched;
        self.ep_table.entry_bounds = entry_bounds;
        if let Err(err) = pass3a_res {
            self.cleanup_touched();
            if traced_free_rays {
                self.ray_free_bits.fill(0);
            }
            return Err(err);
        }
        self.ep_table.entries.clear();
        self.ep_table.entry_bounds.clear();

        // Pass 3b: strictly ascending sequential sweep over pure ray-free cells (`hits == 0`).
        // Skip already-stable-free cells 64 voxels at a time via `stable_free_bits`, and batch
        // non-occupied bitmap writes into 3 register masks per 64-voxel word.
        if traced_free_rays {
            let n_words = self.ray_free_bits.len();
            let occ_thresh = self.occupied_log_odds_threshold;
            for wi in 0..n_words {
                let mut w = self.ray_free_bits[wi];
                if w == 0 {
                    continue;
                }
                self.ray_free_bits[wi] = 0;
                let base = wi << 6;
                let stable_hits = w & self.stable_free_bits[wi];
                if stable_hits != 0 {
                    stats.free_updates += stable_hits.count_ones() as usize;
                    if track_decay {
                        let mut sh = stable_hits;
                        while sh != 0 {
                            let tz = sh.trailing_zeros() as usize;
                            sh &= sh - 1;
                            self.last_observed_ns[base + tz] = decay_stamp_ns;
                        }
                    }
                    w &= !stable_hits;
                    if w == 0 {
                        continue;
                    }
                }
                let occ_word = self.occupied_bits[wi] | self.measured_occupied_bits[wi];
                let kf_word = self.known_free_bits[wi];
                let mut obs_or = 0u64;
                let mut kf_or = 0u64;
                let mut sf_or = 0u64;
                let mut slow_mask = w & occ_word;
                let mut fast_mask = w & !occ_word;

                while fast_mask != 0 {
                    let tz = fast_mask.trailing_zeros() as usize;
                    let bit = 1u64 << tz;
                    fast_mask &= fast_mask - 1;
                    let physical = base + tz;
                    let cell = &mut self.cells[physical];
                    if cell.has_hit_bounds {
                        slow_mask |= bit;
                        continue;
                    }
                    let cur_lo = cell.log_odds;
                    cell.unresolved_hit = false;
                    cell.ray_free = true;
                    cell.observed = true;
                    let new_lo = if cur_lo <= min_lo {
                        cell.log_odds = min_lo;
                        min_lo
                    } else {
                        if !full_window_local {
                            let logical = self.physical_to_logical(physical);
                            let gx = map_min_x + logical.x as i64;
                            let gy = map_min_y + logical.y as i64;
                            let gz = map_min_z + logical.z as i64;
                            if gx < local_min_x
                                || gx > local_max_x
                                || gy < local_min_y
                                || gy > local_max_y
                                || gz < local_min_z
                                || gz > local_max_z
                            {
                                self.cells[physical].log_odds = min_lo;
                            }
                        }
                        let c = &mut self.cells[physical];
                        let nl = (c.log_odds - miss_lo).clamp(min_lo, max_lo);
                        c.log_odds = nl;
                        c.misses = c.misses.saturating_add(1);
                        nl
                    };
                    if track_decay {
                        self.last_observed_ns[physical] = decay_stamp_ns;
                    }
                    stats.free_updates += 1;
                    if new_lo > occ_thresh {
                        slow_mask |= bit;
                        continue;
                    }
                    obs_or |= bit;
                    kf_or |= bit;
                    if new_lo == min_lo {
                        sf_or |= bit;
                    }
                }
                if obs_or != 0 {
                    self.observed_bits[wi] |= obs_or;
                    if (kf_word & kf_or) != kf_or {
                        self.collision_dirty = true;
                    }
                    self.known_free_bits[wi] |= kf_or;
                    self.stable_free_bits[wi] |= sf_or;
                }

                while slow_mask != 0 {
                    let tz = slow_mask.trailing_zeros() as usize;
                    slow_mask &= slow_mask - 1;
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

    /// Returns `true` if logical voxel `(lx, ly, lz)` is inside the rolling grid
    /// and has been observed (either occupied or known-free).
    #[inline]
    pub fn is_logical_observed(&self, lx: i32, ly: i32, lz: i32) -> bool {
        let Some(physical) = self.logical_to_physical(lx, ly, lz) else {
            return false;
        };
        let word = physical / BITS_PER_WORD;
        let mask = 1u64 << (physical % BITS_PER_WORD);
        ((self.measured_occupied_bits[word] | self.known_free_bits[word]) & mask) != 0
    }

    /// Returns `true` if logical voxel `(lx, ly, lz)` is inside the rolling grid and occupied.
    #[inline]
    pub fn is_logical_occupied(&self, lx: i32, ly: i32, lz: i32) -> bool {
        let Some(physical) = self.logical_to_physical(lx, ly, lz) else {
            return false;
        };
        bit_set(&self.measured_occupied_bits, physical)
    }

    /// Returns measured `(min_z, max_z)` in world metres for an occupied logical voxel.
    #[inline]
    pub fn logical_hit_z_bounds(&self, lx: i32, ly: i32, lz: i32) -> Option<(f64, f64)> {
        let physical = self.logical_to_physical(lx, ly, lz)?;
        self.hit_bounds.get(&(physical as u32)).map(|b| (b[2], b[5]))
    }

    /// Extracts logical `(lx, ly, lz)` coordinates of occupied and known-free voxels
    /// directly from the packed bitmaps, plus world origin `[origin_x, origin_y, origin_z]`.
    pub fn extract_observed_voxels(&self) -> (Vec<[i32; 3]>, Vec<[i32; 3]>, [f64; 3]) {
        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let plane = sx * sy;
        let ring_x = self.ring_x as usize;
        let first_len = sx - ring_x;
        let mut occupied = Vec::new();
        let mut known_free = Vec::new();

        let scan_span = |mut phys_bit: usize,
                         mut lx: usize,
                         mut count: usize,
                         ly: i32,
                         lz: i32,
                         occ_out: &mut Vec<[i32; 3]>,
                         free_out: &mut Vec<[i32; 3]>| {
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
                while occ != 0 {
                    let b = occ.trailing_zeros() as usize;
                    occ_out.push([(lx + b) as i32, ly, lz]);
                    occ &= occ - 1;
                }
                while free != 0 {
                    let b = free.trailing_zeros() as usize;
                    free_out.push([(lx + b) as i32, ly, lz]);
                    free &= free - 1;
                }
                phys_bit += chunk;
                lx += chunk;
                count -= chunk;
            }
        };

        for lz in 0..self.config.size_z {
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
                scan_span(phys_row + ring_x, 0, first_len, ly, lz, &mut occupied, &mut known_free);
                if ring_x > 0 {
                    scan_span(phys_row, first_len, ring_x, ly, lz, &mut occupied, &mut known_free);
                }
            }
        }
        (occupied, known_free, [self.origin_x_m, self.origin_y_m, self.origin_z_m])
    }

    /// Direct 3D packed-bitmap -> 2D exploration grid projection with circular inflation,
    /// avoiding a multi-megabyte full 3D `snapshot()` allocation every frame.
    pub fn project_exploration_2d_into(
        &self,
        config: &LtMapExplorationProjectionConfig,
        grid_data_out: &mut [f32],
        observed_out: &mut [u8],
    ) -> MapResult<LtMapExplorationGridSummary> {
        if !config.robot_z_m.is_finite()
            || !config.obstacle_min_z_m.is_finite()
            || !config.obstacle_max_z_m.is_finite()
            || !config.inflation_radius_m.is_finite()
            || config.obstacle_min_z_m > config.obstacle_max_z_m
            || config.inflation_radius_m < 0.0
        {
            return Err(MapError::invalid_arg(
                "exploration projection configuration is invalid",
            ));
        }

        let sx = self.config.size_x as usize;
        let sy = self.config.size_y as usize;
        let sz = self.config.size_z as usize;
        let plane = sx
            .checked_mul(sy)
            .ok_or_else(|| MapError::overflow("exploration grid cell count overflow"))?;
        if grid_data_out.len() < plane || observed_out.len() < plane {
            return Err(MapError::capacity(
                "exploration grid output buffer is smaller than size_x * size_y",
            ));
        }

        let data = &mut grid_data_out[..plane];
        let observed = &mut observed_out[..plane];
        data.fill(0.0);
        observed.fill(0);
        let mut occupied = vec![0u8; plane];

        let ring_x = self.ring_x as usize;
        let first_len = sx - ring_x;
        let project_span = |mut phys_bit: usize,
                            mut logical_x: usize,
                            mut count: usize,
                            dst_data: &mut [f32],
                            dst_obs: &mut [u8],
                            dst_occ: &mut [u8]| {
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
                        let col = logical_x + bit;
                        dst_occ[col] = 1;
                        dst_data[col] = 100.0;
                        dst_obs[col] = 1;
                        occ &= occ - 1;
                    }
                    while free != 0 {
                        let bit = free.trailing_zeros() as usize;
                        dst_obs[logical_x + bit] = 1;
                        free &= free - 1;
                    }
                }
                phys_bit += chunk;
                logical_x += chunk;
                count -= chunk;
            }
        };

        for lz in 0..sz {
            let center_z =
                (self.origin_z_m + ((lz as f32 + 0.5_f32) as f64) * self.config.resolution_m) as f32;
            let relative_z = center_z - config.robot_z_m;
            if relative_z < config.obstacle_min_z_m || relative_z > config.obstacle_max_z_m {
                continue;
            }
            let mut pz = (lz as i32) + self.ring_z;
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
                let dst_end = dst_start + sx;
                project_span(
                    phys_row + ring_x,
                    0,
                    first_len,
                    &mut data[dst_start..dst_end],
                    &mut observed[dst_start..dst_end],
                    &mut occupied[dst_start..dst_end],
                );
                if ring_x > 0 {
                    project_span(
                        phys_row,
                        first_len,
                        ring_x,
                        &mut data[dst_start..dst_end],
                        &mut observed[dst_start..dst_end],
                        &mut occupied[dst_start..dst_end],
                    );
                }
            }
        }

        finalize_exploration_projection(
            &occupied,
            self.config.size_x,
            self.config.size_y,
            self.config.resolution_m,
            self.origin_x_m,
            self.origin_y_m,
            config.inflation_radius_m,
            data,
            observed,
        )
    }

    pub fn inflated_snapshot_within_xy(
        &self,
        center_x: f64,
        center_y: f64,
        radius_m: f64,
    ) -> RollingInflatedSnapshot {
        let r2 = radius_m * radius_m;
        let packed_len = packed_byte_count(self.cells.len());
        let mut occupied_bits = vec![0u8; packed_len];
        let mut measured_occupied_bits = vec![0u8; packed_len];
        let mut known_free_bits = vec![0u8; packed_len];

        let pack = |physical_bits: &[u64], logical_bits: &mut [u8]| {
            if self.ring_x == 0 && self.ring_y == 0 && self.ring_z == 0 {
                let mut byte = 0usize;
                for &word in physical_bits {
                    let rem = logical_bits.len() - byte;
                    if rem == 0 {
                        break;
                    }
                    let le = word.to_le_bytes();
                    let take = rem.min(8);
                    logical_bits[byte..byte + take].copy_from_slice(&le[..take]);
                    byte += take;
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
        for (&physical_u32, &stored) in &self.hit_bounds {
            let physical = physical_u32 as usize;
            if !bit_set(&self.measured_occupied_bits, physical) {
                continue;
            }
            let dx = 0.5 * (stored[0] + stored[3]) - center_x;
            let dy = 0.5 * (stored[1] + stored[4]) - center_y;
            if dx * dx + dy * dy > r2 {
                continue;
            }
            let logical = self.physical_to_logical(physical);
            hit_bounds.push(LtMapCollisionHitBounds {
                cell_index: (((logical.z as usize) * sy + (logical.y as usize)) * sx
                    + (logical.x as usize)) as u32,
                _pad: 0,
                min_x: stored[0],
                min_y: stored[1],
                min_z: stored[2],
                max_x: stored[3],
                max_y: stored[4],
                max_z: stored[5],
            });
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

#[cfg(test)]
mod tests {
    use super::*;

    // Repeated 1-voxel rolls with non-dyadic resolution (0.2 m) must accumulate zero float drift.
    #[test]
    fn roll_origin_no_drift() {
        let log_odds = |p: f64| (p / (1.0 - p)).ln();
        let cfg = LtMapRollingOccConfig {
            size_x: 16,
            size_y: 16,
            size_z: 16,
            roll_margin_x: 4,
            roll_margin_y: 4,
            roll_margin_z: 4,
            resolution_m: 0.2,
            max_ray_range_m: 8.0,
            hit_log_odds: log_odds(0.70),
            miss_log_odds: -log_odds(0.46),
            min_log_odds: log_odds(0.12),
            max_log_odds: log_odds(0.97),
            occupied_probability: 0.65,
            inflation_radius_m: 0.0,
            inflation_z_up_m: 0.0,
            inflation_z_down_m: 0.0,
            ground_height_m: 0.0,
            local_update_range_x_m: 1.6,
            local_update_range_y_m: 1.6,
            local_update_range_z_m: 1.6,
            decay_after_ns: 0,
            decay_factor: 1.0,
            auto_roll: 1,
            reject_out_of_order: 0,
            _pad: [0; 6],
        };
        let mut grid = RollingOccupancyGrid::new(cfg).unwrap();
        let init_origin = grid.extract_observed_voxels().2;
        let init_idx = [
            (init_origin[0] / 0.2).round() as i64,
            (init_origin[1] / 0.2).round() as i64,
            (init_origin[2] / 0.2).round() as i64,
        ];
        const ROLLS: i32 = 3000;
        for step in 1..=ROLLS {
            let _ = grid.roll_by(1, -1, 1, step as i64 * 1_000, true);
        }
        let after = grid.extract_observed_voxels().2;
        assert_eq!(after[0], ((init_idx[0] + ROLLS as i64) as f64) * 0.2);
        assert_eq!(after[1], ((init_idx[1] - ROLLS as i64) as f64) * 0.2);
        assert_eq!(after[2], ((init_idx[2] + ROLLS as i64) as f64) * 0.2);
        for step in 1..=ROLLS {
            let _ = grid.roll_by(-1, 1, -1, (ROLLS + step) as i64 * 1_000, true);
        }
        let returned = grid.extract_observed_voxels().2;
        assert_eq!(returned, init_origin);
    }
}
