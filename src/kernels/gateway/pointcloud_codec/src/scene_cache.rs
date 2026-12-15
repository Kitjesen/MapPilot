#![forbid(unsafe_code)]
//! Pure-Rust stateful voxel scene cache and O(N) stateless voxel key / downsampling helpers.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

pub const VOXEL_KEY_BIAS: i64 = 1 << 20;
const VOXEL_MIN_F32: f32 = -(VOXEL_KEY_BIAS as f32);
const VOXEL_MAX_F32: f32 = (VOXEL_KEY_BIAS - 1) as f32;
const VOXEL_MIN_F64: f64 = -(VOXEL_KEY_BIAS as f64);
const VOXEL_MAX_F64: f64 = (VOXEL_KEY_BIAS - 1) as f64;
const HIT_MAP_GC_LIMIT: usize = 200_000;
const HIT_MAP_HARD_LIMIT: usize = 400_000;

pub const LT_SCENE_INGEST_REPLACE: u32 = 0;
pub const LT_SCENE_INGEST_MERGE: u32 = 1;
pub const LT_SCENE_INGEST_MERGE_REPLACE_XY: u32 = 2;
pub const LT_SCENE_INGEST_UPDATE_CLEAN: u32 = 3;
pub const LT_SCENE_INGEST_RECORD_HITS: u32 = 4;
pub const LT_SCENE_INGEST_PROMOTE_HITS: u32 = 5;
pub const LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY: u32 = 6;

/// Configuration snapshot for `LtCloudSceneCache` size/offset ABI probes.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSceneCacheConfig {
    pub voxel_size: f64,
    pub max_points: u32,
    pub min_hits: i32,
    pub stale_grace: i32,
    pub max_stale_drops: u32,
}

#[inline]
fn fib_hash_u64(k: u64, shift: u32) -> usize {
    (k.wrapping_mul(0x517cc1b727220a95) >> shift) as usize
}

#[inline]
fn fib_hash_u128(k: u128, shift: u32) -> usize {
    let lo = k as u64;
    let hi = (k >> 64) as u64;
    let mixed = lo.wrapping_mul(0x517cc1b727220a95) ^ hi.wrapping_mul(0x9e3779b97f4a7c15);
    (mixed.wrapping_mul(0x517cc1b727220a95) >> shift) as usize
}

#[inline]
pub fn quantize_axis_f32(coord: f32, inv_voxel: f32) -> i64 {
    let s = coord * inv_voxel;
    if s > VOXEL_MIN_F32 && s < VOXEL_MAX_F32 {
        (s as i64) + VOXEL_KEY_BIAS
    } else if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F32 {
        0
    } else {
        2 * VOXEL_KEY_BIAS - 1
    }
}

#[inline]
pub fn quantize_axis_f64(coord: f64, inv_voxel: f64) -> i64 {
    let s = coord * inv_voxel;
    if s > VOXEL_MIN_F64 && s < VOXEL_MAX_F64 {
        (s as i64) + VOXEL_KEY_BIAS
    } else if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F64 {
        0
    } else {
        2 * VOXEL_KEY_BIAS - 1
    }
}

#[inline]
pub fn pack_voxel_key_f32(pt: [f32; 3], inv_voxel_f32: f32) -> i64 {
    let kx = quantize_axis_f32(pt[0], inv_voxel_f32);
    let ky = quantize_axis_f32(pt[1], inv_voxel_f32);
    let kz = quantize_axis_f32(pt[2], inv_voxel_f32);
    (kx << 42) | (ky << 21) | kz
}

#[inline]
pub fn pack_voxel_key_f64(pt: [f64; 3], inv_voxel_f64: f64) -> i64 {
    let kx = quantize_axis_f64(pt[0], inv_voxel_f64);
    let ky = quantize_axis_f64(pt[1], inv_voxel_f64);
    let kz = quantize_axis_f64(pt[2], inv_voxel_f64);
    (kx << 42) | (ky << 21) | kz
}

/// Persistent open-addressed set for non-negative `i64` voxel keys (`EMPTY = -1`).
struct FlatKeySet {
    slots: Vec<i64>,
    len: usize,
    mask: usize,
    shift: u32,
}

impl FlatKeySet {
    fn new() -> Self {
        Self::with_capacity(0)
    }

    fn with_capacity(min_items: usize) -> Self {
        if min_items == 0 {
            return Self {
                slots: Vec::new(),
                len: 0,
                mask: 0,
                shift: 63,
            };
        }
        let cap = (min_items.saturating_mul(2))
            .next_power_of_two()
            .max(64);
        let shift = 64 - cap.trailing_zeros();
        Self {
            slots: vec![-1i64; cap],
            len: 0,
            mask: cap - 1,
            shift,
        }
    }

    fn clear(&mut self) {
        self.slots.fill(-1i64);
        self.len = 0;
    }

    fn reset_for_len(&mut self, max_items: usize) {
        let needed_cap = if max_items == 0 {
            0
        } else {
            (max_items.saturating_mul(2)).next_power_of_two().max(64)
        };
        if needed_cap == 0 {
            self.len = 0;
            if !self.slots.is_empty() {
                self.slots.fill(-1i64);
            }
            return;
        }
        if self.slots.len() < needed_cap {
            self.slots.clear();
            self.slots.resize(needed_cap, -1i64);
            self.mask = needed_cap - 1;
            self.shift = 64 - needed_cap.trailing_zeros();
        } else {
            self.slots.fill(-1i64);
        }
        self.len = 0;
    }

    fn rebuild(&mut self, keys: &[i64]) {
        self.reset_for_len(keys.len());
        for &k in keys {
            self.insert_no_grow(k);
        }
    }

    #[inline]
    fn insert(&mut self, key: i64) -> bool {
        if self.slots.is_empty() || (self.len + 1) * 2 > self.slots.len() {
            self.grow();
        }
        self.insert_no_grow(key)
    }

    #[inline]
    fn insert_no_grow(&mut self, key: i64) -> bool {
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = self.slots[idx];
            if s == key {
                return false;
            }
            if s < 0 {
                self.slots[idx] = key;
                self.len += 1;
                return true;
            }
            idx = (idx + 1) & self.mask;
        }
    }

    fn grow(&mut self) {
        let new_cap = (self.slots.len().saturating_mul(2)).max(64);
        let shift = 64 - new_cap.trailing_zeros();
        let mask = new_cap - 1;
        let mut new_slots = vec![-1i64; new_cap];
        for &k in &self.slots {
            if k >= 0 {
                let mut idx = fib_hash_u64(k as u64, shift) & mask;
                while new_slots[idx] >= 0 {
                    idx = (idx + 1) & mask;
                }
                new_slots[idx] = k;
            }
        }
        self.slots = new_slots;
        self.mask = mask;
        self.shift = shift;
    }
}

/// Persistent open-addressed map `key: i64 -> count: i32` (`EMPTY = -1`).
#[derive(Clone, Copy)]
struct HitSlot {
    key: i64,
    count: i32,
}

struct FlatHitMap {
    slots: Vec<HitSlot>,
    len: usize,
    mask: usize,
    shift: u32,
    next_gc_len: usize,
}

impl FlatHitMap {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            len: 0,
            mask: 0,
            shift: 63,
            next_gc_len: HIT_MAP_GC_LIMIT,
        }
    }

    fn clear(&mut self) {
        for s in &mut self.slots {
            s.key = -1;
            s.count = 0;
        }
        self.len = 0;
        self.next_gc_len = HIT_MAP_GC_LIMIT;
    }

    fn ensure_additional(&mut self, add: usize) {
        let target = self.len.saturating_add(add);
        if target == 0 {
            return;
        }
        let needed = (target.saturating_mul(2)).next_power_of_two().max(128);
        if self.slots.len() < needed {
            self.rehash(needed);
        }
    }

    fn rehash(&mut self, new_cap: usize) {
        let cap = new_cap.next_power_of_two().max(128);
        let shift = 64 - cap.trailing_zeros();
        let mask = cap - 1;
        let mut new_slots = vec![HitSlot { key: -1, count: 0 }; cap];
        let mut new_len = 0usize;
        for s in &self.slots {
            if s.key >= 0 {
                let mut idx = fib_hash_u64(s.key as u64, shift) & mask;
                while new_slots[idx].key >= 0 {
                    idx = (idx + 1) & mask;
                }
                new_slots[idx] = *s;
                new_len += 1;
            }
        }
        self.slots = new_slots;
        self.len = new_len;
        self.mask = mask;
        self.shift = shift;
    }

    #[inline]
    fn increment(&mut self, key: i64) -> i32 {
        if self.slots.is_empty() || (self.len + 1) * 2 > self.slots.len() {
            let next = (self.slots.len().saturating_mul(2)).max(128);
            self.rehash(next);
        }
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = &mut self.slots[idx];
            if s.key == key {
                s.count = s.count.saturating_add(1);
                return s.count;
            }
            if s.key < 0 {
                s.key = key;
                s.count = 1;
                self.len += 1;
                return 1;
            }
            idx = (idx + 1) & self.mask;
        }
    }

    fn gc_drop_single_hits(&mut self) {
        if self.len <= self.next_gc_len {
            return;
        }
        // Decay once if persistent voxels exceed the hard cap so long sessions stay bounded
        // and never thrash on every frame above 200k voxels.
        let min_keep = if self.len > HIT_MAP_HARD_LIMIT { 3 } else { 2 };
        let cap = self.slots.len().max(128);
        let shift = 64 - cap.trailing_zeros();
        let mask = cap - 1;
        let mut new_slots = vec![HitSlot { key: -1, count: 0 }; cap];
        let mut new_len = 0usize;
        for s in &self.slots {
            if s.key >= 0 && s.count >= min_keep {
                let mut slot = *s;
                if min_keep > 2 {
                    slot.count = (slot.count / 2).max(2);
                }
                let mut idx = fib_hash_u64(slot.key as u64, shift) & mask;
                while new_slots[idx].key >= 0 {
                    idx = (idx + 1) & mask;
                }
                new_slots[idx] = slot;
                new_len += 1;
                if new_len >= HIT_MAP_HARD_LIMIT {
                    break;
                }
            }
        }
        self.slots = new_slots;
        self.len = new_len;
        self.mask = mask;
        self.shift = shift;
        self.next_gc_len = new_len
            .saturating_add(HIT_MAP_GC_LIMIT / 2)
            .min(HIT_MAP_HARD_LIMIT)
            .max(HIT_MAP_GC_LIMIT);
    }

    fn snapshot_sorted(&self) -> (Vec<i64>, Vec<i32>) {
        let mut pairs: Vec<(i64, i32)> = Vec::with_capacity(self.len);
        for s in &self.slots {
            if s.key >= 0 {
                pairs.push((s.key, s.count));
            }
        }
        pairs.sort_unstable_by_key(|p| p.0);
        let mut keys = Vec::with_capacity(pairs.len());
        let mut counts = Vec::with_capacity(pairs.len());
        for (k, c) in pairs {
            keys.push(k);
            counts.push(c);
        }
        (keys, counts)
    }
}

/// Generation-stamped reusable scratch map `key: i64 -> first_idx: u32` (`O(1)` per-frame clear).
#[derive(Clone, Copy)]
struct GenMapSlot {
    gen: u32,
    val: u32,
    key: i64,
}

struct ScratchVoxelMap {
    slots: Vec<GenMapSlot>,
    gen: u32,
    mask: usize,
    shift: u32,
}

impl ScratchVoxelMap {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            gen: 1,
            mask: 0,
            shift: 63,
        }
    }

    fn begin_frame(&mut self, incoming_points: usize) {
        if incoming_points == 0 {
            return;
        }
        let needed = (incoming_points.saturating_mul(2))
            .next_power_of_two()
            .max(256);
        if self.slots.len() < needed {
            self.slots.clear();
            self.slots.resize(
                needed,
                GenMapSlot {
                    gen: 0,
                    val: 0,
                    key: 0,
                },
            );
            self.gen = 1;
            self.mask = needed - 1;
            self.shift = 64 - needed.trailing_zeros();
        } else {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                for s in &mut self.slots {
                    s.gen = 0;
                }
                self.gen = 1;
            }
        }
    }

    #[inline]
    fn insert_first(&mut self, key: i64, first_idx: u32) -> bool {
        let g = self.gen;
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = &mut self.slots[idx];
            if s.gen != g {
                s.gen = g;
                s.val = first_idx;
                s.key = key;
                return true;
            }
            if s.key == key {
                return false;
            }
            idx = (idx + 1) & self.mask;
        }
    }

    #[inline]
    fn get(&self, key: i64) -> Option<u32> {
        if self.slots.is_empty() {
            return None;
        }
        let g = self.gen;
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = &self.slots[idx];
            if s.gen != g {
                return None;
            }
            if s.key == key {
                return Some(s.val);
            }
            idx = (idx + 1) & self.mask;
        }
    }
}

/// Generation-stamped reusable scratch set for 42-bit XY column keys (`O(1)` per-frame clear).
/// Packs `(gen: u22 << 42) | xy_key` into a single 8-byte slot to halve cache footprint.
const XY_KEY_MASK: u64 = (1u64 << 42) - 1;
const XY_GEN_MAX: u32 = (1u32 << 22) - 1;

struct ScratchKeySet {
    slots: Vec<u64>,
    gen: u32,
    mask: usize,
    shift: u32,
}

impl ScratchKeySet {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            gen: 1,
            mask: 0,
            shift: 63,
        }
    }

    fn begin_frame(&mut self, max_items: usize) {
        if max_items == 0 {
            return;
        }
        let needed = (max_items.saturating_mul(2)).next_power_of_two().max(256);
        if self.slots.len() < needed {
            self.slots.clear();
            self.slots.resize(needed, 0u64);
            self.gen = 1;
            self.mask = needed - 1;
            self.shift = 64 - needed.trailing_zeros();
        } else {
            self.gen += 1;
            if self.gen > XY_GEN_MAX {
                self.slots.fill(0u64);
                self.gen = 1;
            }
        }
    }

    #[inline]
    fn insert(&mut self, key: i64) {
        let gen_tag = (self.gen as u64) << 42;
        let entry = gen_tag | ((key as u64) & XY_KEY_MASK);
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = self.slots[idx];
            if (s & !XY_KEY_MASK) != gen_tag {
                self.slots[idx] = entry;
                return;
            }
            if s == entry {
                return;
            }
            idx = (idx + 1) & self.mask;
        }
    }

    #[inline]
    fn contains(&self, key: i64) -> bool {
        if self.slots.is_empty() {
            return false;
        }
        let gen_tag = (self.gen as u64) << 42;
        let entry = gen_tag | ((key as u64) & XY_KEY_MASK);
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = self.slots[idx];
            if (s & !XY_KEY_MASK) != gen_tag {
                return false;
            }
            if s == entry {
                return true;
            }
            idx = (idx + 1) & self.mask;
        }
    }
}

fn voxel_downsample_u128_f32_into(pts: &[[f32; 3]], v_f32: f32, max_keep: usize, out: &mut Vec<usize>) -> bool {
    out.clear();
    let cap = (pts.len().saturating_mul(2)).next_power_of_two().max(64);
    let shift = 64 - cap.trailing_zeros();
    let mask = cap - 1;
    let mut table = vec![u128::MAX; cap];

    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32 as u32 as u128;
        let ky = (pt[1] / v_f32) as i32 as u32 as u128;
        let kz = (pt[2] / v_f32) as i32 as u32 as u128;
        let key = (kx << 64) | (ky << 32) | kz;
        let mut slot = fib_hash_u128(key, shift) & mask;
        loop {
            let cur = table[slot];
            if cur == u128::MAX {
                if out.len() >= max_keep {
                    return false;
                }
                table[slot] = key;
                out.push(i);
                break;
            }
            if cur == key {
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    true
}

const BITSET_VOXEL_LIMIT: u64 = 8_388_608; // 1 MiB dense 3D bitset cap
const XY_BITMAP_LIMIT: u64 = 262_144; // 32 KiB L1-hot dense 2D XY bitmap cap
const VOX_BITMAP_LIMIT: u64 = 2_097_152; // 256 KiB L2-hot dense 3D frame bitmap cap

struct ReusableBitset {
    words: Vec<u64>,
}

impl ReusableBitset {
    fn new() -> Self {
        Self { words: Vec::new() }
    }

    #[inline]
    fn clear_for_bits(&mut self, num_bits: usize) {
        let need = num_bits.div_ceil(64);
        if self.words.len() < need {
            self.words.resize(need, 0);
        }
        self.words[..need].fill(0);
    }

    #[inline(always)]
    fn test_and_set(&mut self, bit: usize) -> bool {
        let wi = bit >> 6;
        let m = 1u64 << (bit & 63);
        let w = self.words[wi];
        if (w & m) != 0 {
            false
        } else {
            self.words[wi] = w | m;
            true
        }
    }

    #[inline(always)]
    fn test(&self, bit: usize) -> bool {
        (self.words[bit >> 6] & (1u64 << (bit & 63))) != 0
    }

    #[inline(always)]
    fn set(&mut self, bit: usize) {
        self.words[bit >> 6] |= 1u64 << (bit & 63);
    }
}

fn scan_bounds_f32(pts: &[[f32; 3]]) -> Option<[f32; 6]> {
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    let mut min_z = f32::INFINITY;
    let mut max_z = f32::NEG_INFINITY;
    for pt in pts {
        let x = pt[0];
        let y = pt[1];
        let z = pt[2];
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return None;
        }
        if x < min_x { min_x = x; }
        if x > max_x { max_x = x; }
        if y < min_y { min_y = y; }
        if y > max_y { max_y = y; }
        if z < min_z { min_z = z; }
        if z > max_z { max_z = z; }
    }
    if min_x.is_finite()
        && max_x.is_finite()
        && min_y.is_finite()
        && max_y.is_finite()
        && min_z.is_finite()
        && max_z.is_finite()
    {
        Some([min_x, max_x, min_y, max_y, min_z, max_z])
    } else {
        None
    }
}

fn voxel_downsample_capped_f32_with_bounds(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    bounds: Option<[f32; 6]>,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
) -> bool {
    out.clear();
    if pts.is_empty() {
        return true;
    }
    let v_f32 = voxel as f32;
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;

    if v_f32 > 0.0 && v_f32.is_finite() {
        if let Some([min_x, max_x, min_y, max_y, min_z, max_z]) = bounds {
            let kx_lo = (min_x / v_f32) as i64;
            let kx_hi = (max_x / v_f32) as i64;
            let ky_lo = (min_y / v_f32) as i64;
            let ky_hi = (max_y / v_f32) as i64;
            let kz_lo = (min_z / v_f32) as i64;
            let kz_hi = (max_z / v_f32) as i64;
            if kx_lo >= MIN_C as i64
                && kx_hi <= MAX_C as i64
                && ky_lo >= MIN_C as i64
                && ky_hi <= MAX_C as i64
                && kz_lo >= MIN_C as i64
                && kz_hi <= MAX_C as i64
            {
                let dx = (kx_hi - kx_lo + 1) as u64;
                let dy = (ky_hi - ky_lo + 1) as u64;
                let dz = (kz_hi - kz_lo + 1) as u64;
                let total = dx.saturating_mul(dy).saturating_mul(dz);
                if total > 0 && total <= BITSET_VOXEL_LIMIT {
                    bits.clear_for_bits(total as usize);
                    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
                    let ox = kx_lo as i32;
                    let oy = ky_lo as i32;
                    let oz = kz_lo as i32;
                    let dx_u = dx as usize;
                    let dz_u = dz as usize;
                    // 64-point tiled bit-index calculation decouples SIMD float quantization from
                    // bitset probes, maximizing out-of-order L3 memory-level parallelism; Z-minor
                    // packing keeps vertical walls/pillars in a single cache line.
                    const TILE: usize = 64;
                    let mut bit_buf = [0usize; TILE];
                    let mut base = 0usize;
                    while base < pts.len() {
                        let end = (base + TILE).min(pts.len());
                        let n = end - base;
                        for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                            let lx = ((pt[0] / v_f32) as i32 - ox) as usize;
                            let ly = ((pt[1] / v_f32) as i32 - oy) as usize;
                            let lz = ((pt[2] / v_f32) as i32 - oz) as usize;
                            *dst = (ly * dx_u + lx) * dz_u + lz;
                        }
                        for (k, &bit) in bit_buf[..n].iter().enumerate() {
                            if bits.test_and_set(bit) {
                                if out.len() >= max_keep {
                                    return false;
                                }
                                out.push(base + k);
                            }
                        }
                        base = end;
                    }
                    return true;
                }
            }
        }
    }

    set.reset_for_len(pts.len());
    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32;
        let ky = (pt[1] / v_f32) as i32;
        let kz = (pt[2] / v_f32) as i32;
        if !(MIN_C..=MAX_C).contains(&kx)
            || !(MIN_C..=MAX_C).contains(&ky)
            || !(MIN_C..=MAX_C).contains(&kz)
        {
            return voxel_downsample_u128_f32_into(pts, v_f32, max_keep, out);
        }
        let key = ((kx as i64 + VOXEL_KEY_BIAS) << 42)
            | ((ky as i64 + VOXEL_KEY_BIAS) << 21)
            | (kz as i64 + VOXEL_KEY_BIAS);
        if set.insert_no_grow(key) {
            if out.len() >= max_keep {
                return false;
            }
            out.push(i);
        }
    }
    true
}

fn voxel_downsample_capped_f32(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
) -> bool {
    let bounds = if pts.is_empty() {
        None
    } else {
        scan_bounds_f32(pts)
    };
    voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out)
}

fn voxel_downsample_u128_f64(pts: &[[f64; 3]], voxel: f64) -> Vec<usize> {
    let cap = (pts.len().saturating_mul(2)).next_power_of_two().max(64);
    let shift = 64 - cap.trailing_zeros();
    let mask = cap - 1;
    let mut table = vec![u128::MAX; cap];
    let mut indices = Vec::with_capacity(pts.len().min(cap));

    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / voxel) as i32 as u32 as u128;
        let ky = (pt[1] / voxel) as i32 as u32 as u128;
        let kz = (pt[2] / voxel) as i32 as u32 as u128;
        let key = (kx << 64) | (ky << 32) | kz;
        let mut slot = fib_hash_u128(key, shift) & mask;
        loop {
            let cur = table[slot];
            if cur == u128::MAX {
                table[slot] = key;
                indices.push(i);
                break;
            }
            if cur == key {
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    indices
}

fn voxel_downsample_with_set_f64(
    pts: &[[f64; 3]],
    voxel: f64,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    let mut all_finite = voxel > 0.0 && voxel.is_finite();
    if all_finite {
        for pt in pts {
            let x = pt[0];
            let y = pt[1];
            let z = pt[2];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                all_finite = false;
                break;
            }
            if x < min_x { min_x = x; }
            if x > max_x { max_x = x; }
            if y < min_y { min_y = y; }
            if y > max_y { max_y = y; }
            if z < min_z { min_z = z; }
            if z > max_z { max_z = z; }
        }
    }
    let bounds_ok = all_finite
        && min_x.is_finite()
        && max_x.is_finite()
        && min_y.is_finite()
        && max_y.is_finite()
        && min_z.is_finite()
        && max_z.is_finite();
    if bounds_ok {
        let kx_lo = (min_x / voxel) as i64;
        let kx_hi = (max_x / voxel) as i64;
        let ky_lo = (min_y / voxel) as i64;
        let ky_hi = (max_y / voxel) as i64;
        let kz_lo = (min_z / voxel) as i64;
        let kz_hi = (max_z / voxel) as i64;
        if kx_lo >= MIN_C as i64
            && kx_hi <= MAX_C as i64
            && ky_lo >= MIN_C as i64
            && ky_hi <= MAX_C as i64
            && kz_lo >= MIN_C as i64
            && kz_hi <= MAX_C as i64
        {
            let dx = (kx_hi - kx_lo + 1) as u64;
            let dy = (ky_hi - ky_lo + 1) as u64;
            let dz = (kz_hi - kz_lo + 1) as u64;
            let total = dx.saturating_mul(dy).saturating_mul(dz);
            if total > 0 && total <= BITSET_VOXEL_LIMIT {
                bits.clear_for_bits(total as usize);
                let mut indices = Vec::with_capacity(pts.len());
                let ox = kx_lo as i32;
                let oy = ky_lo as i32;
                let oz = kz_lo as i32;
                let dx_u = dx as usize;
                let dz_u = dz as usize;
                const TILE: usize = 64;
                let mut bit_buf = [0usize; TILE];
                let mut base = 0usize;
                while base < pts.len() {
                    let end = (base + TILE).min(pts.len());
                    let n = end - base;
                    for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                        let lx = ((pt[0] / voxel) as i32 - ox) as usize;
                        let ly = ((pt[1] / voxel) as i32 - oy) as usize;
                        let lz = ((pt[2] / voxel) as i32 - oz) as usize;
                        *dst = (ly * dx_u + lx) * dz_u + lz;
                    }
                    for (k, &bit) in bit_buf[..n].iter().enumerate() {
                        if bits.test_and_set(bit) {
                            indices.push(base + k);
                        }
                    }
                    base = end;
                }
                return indices;
            }
        }
    }

    set.reset_for_len(pts.len());
    let mut indices = Vec::with_capacity(pts.len());
    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / voxel) as i32;
        let ky = (pt[1] / voxel) as i32;
        let kz = (pt[2] / voxel) as i32;
        if !(MIN_C..=MAX_C).contains(&kx)
            || !(MIN_C..=MAX_C).contains(&ky)
            || !(MIN_C..=MAX_C).contains(&kz)
        {
            return voxel_downsample_u128_f64(pts, voxel);
        }
        let key = ((kx as i64 + VOXEL_KEY_BIAS) << 42)
            | ((ky as i64 + VOXEL_KEY_BIAS) << 21)
            | (kz as i64 + VOXEL_KEY_BIAS);
        if set.insert_no_grow(key) {
            indices.push(i);
        }
    }
    indices
}

std::thread_local! {
    static TLS_DOWNSAMPLE_SCRATCH: std::cell::RefCell<(FlatKeySet, ReusableBitset)> =
        std::cell::RefCell::new((FlatKeySet::new(), ReusableBitset::new()));
}

pub fn voxel_downsample_f32(pts: &[[f32; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(pts.len());
    TLS_DOWNSAMPLE_SCRATCH.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            let (set, bits) = &mut *guard;
            voxel_downsample_capped_f32(pts, voxel, usize::MAX, set, bits, &mut out);
        } else {
            let mut tmp_set = FlatKeySet::new();
            let mut tmp_bits = ReusableBitset::new();
            voxel_downsample_capped_f32(pts, voxel, usize::MAX, &mut tmp_set, &mut tmp_bits, &mut out);
        }
    });
    out
}

pub fn voxel_downsample_f64(pts: &[[f64; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    TLS_DOWNSAMPLE_SCRATCH.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            let (set, bits) = &mut *guard;
            voxel_downsample_with_set_f64(pts, voxel, set, bits)
        } else {
            let mut tmp_set = FlatKeySet::new();
            let mut tmp_bits = ReusableBitset::new();
            voxel_downsample_with_set_f64(pts, voxel, &mut tmp_set, &mut tmp_bits)
        }
    })
}

#[cfg(test)]
fn limit_indices_into(
    pts: &[[f32; 3]],
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
) {
    limit_indices_with_pool(pts, voxel_size, max_points, set, bits, out_idx, None);
}

struct SpecBatch {
    pts: Vec<[f32; 3]>,
    bounds: Option<[f32; 6]>,
    voxels: [f64; 4],
    base_attempt: usize,
    n_attempts: usize,
    max_points: usize,
    best_pass: AtomicUsize,
}

struct SpecWorkerOut {
    passed: bool,
    attempt: usize,
    out: Vec<usize>,
}

struct SpecPoolState {
    gen: u64,
    shutdown: bool,
    active_workers: usize,
    remaining: usize,
    batch: Option<Arc<SpecBatch>>,
}

struct SpecPoolShared {
    state: Mutex<SpecPoolState>,
    cv_work: Condvar,
    cv_done: Condvar,
    outputs: Vec<Mutex<SpecWorkerOut>>,
}

/// Persistent `Drop`-joined worker pool evaluating speculative `limit_indices_into`
/// voxel-scale attempts in parallel and returning the lowest passing attempt (bit-exact).
struct SpecDownsamplePool {
    num_workers: usize,
    shared: Arc<SpecPoolShared>,
    handles: Vec<JoinHandle<()>>,
}

impl SpecDownsamplePool {
    fn new(num_workers: usize) -> Self {
        let mut outputs = Vec::with_capacity(num_workers);
        for _ in 0..num_workers {
            outputs.push(Mutex::new(SpecWorkerOut {
                passed: false,
                attempt: usize::MAX,
                out: Vec::new(),
            }));
        }
        let shared = Arc::new(SpecPoolShared {
            state: Mutex::new(SpecPoolState {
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
                let mut local_set = FlatKeySet::new();
                let mut local_bits = ReusableBitset::new();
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
                        let slot = id + 1;
                        let attempt = b.base_attempt + slot;
                        let mut out = s.outputs[id].lock().unwrap();
                        out.passed = false;
                        out.attempt = attempt;
                        if slot < b.n_attempts
                            && attempt < b.best_pass.load(Ordering::Relaxed)
                        {
                            let cap = if attempt < 6 { b.max_points } else { usize::MAX };
                            let ok = voxel_downsample_capped_f32_with_bounds_cancel(
                                &b.pts,
                                b.voxels[slot],
                                cap,
                                b.bounds,
                                &mut local_set,
                                &mut local_bits,
                                &mut out.out,
                                Some((&b.best_pass, attempt)),
                            );
                            if ok && (attempt == 6 || out.out.len() <= b.max_points) {
                                out.passed = true;
                                b.best_pass.fetch_min(attempt, Ordering::Release);
                            }
                        }
                        drop(out);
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

    #[allow(clippy::too_many_arguments)]
    fn run_wave(
        &self,
        pts_vec: Vec<[f32; 3]>,
        bounds: Option<[f32; 6]>,
        voxels: [f64; 4],
        base_attempt: usize,
        n_attempts: usize,
        max_points: usize,
        set: &mut FlatKeySet,
        bits: &mut ReusableBitset,
        out_idx: &mut Vec<usize>,
    ) -> (bool, Vec<[f32; 3]>) {
        let active = (n_attempts.saturating_sub(1)).min(self.num_workers);
        let batch = Arc::new(SpecBatch {
            pts: pts_vec,
            bounds,
            voxels,
            base_attempt,
            n_attempts,
            max_points,
            best_pass: AtomicUsize::new(usize::MAX),
        });
        {
            let mut st = self.shared.state.lock().unwrap();
            st.batch = Some(Arc::clone(&batch));
            st.active_workers = active;
            st.remaining = active;
            st.gen = st.gen.wrapping_add(1);
            self.shared.cv_work.notify_all();
        }
        let cap0 = if base_attempt < 6 {
            max_points
        } else {
            usize::MAX
        };
        let ok0 = voxel_downsample_capped_f32_with_bounds_cancel(
            &batch.pts,
            voxels[0],
            cap0,
            bounds,
            set,
            bits,
            out_idx,
            None,
        ) && (base_attempt == 6 || out_idx.len() <= max_points);
        if ok0 {
            batch.best_pass.fetch_min(base_attempt, Ordering::Release);
        }
        {
            let mut st = self.shared.state.lock().unwrap();
            while st.remaining > 0 {
                st = self.shared.cv_done.wait(st).unwrap();
            }
        }
        let mut passed = ok0;
        if !passed {
            for id in 0..active {
                let mut wout = self.shared.outputs[id].lock().unwrap();
                if wout.passed {
                    std::mem::swap(out_idx, &mut wout.out);
                    passed = true;
                    break;
                }
            }
        }
        let owned = Arc::try_unwrap(batch)
            .ok()
            .expect("all spec downsample workers drop batch Arc before completion");
        (passed, owned.pts)
    }
}

impl Drop for SpecDownsamplePool {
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

#[allow(clippy::too_many_arguments)]
fn voxel_downsample_capped_f32_with_bounds_cancel(
    pts: &[[f32; 3]],
    voxel: f64,
    max_keep: usize,
    bounds: Option<[f32; 6]>,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out: &mut Vec<usize>,
    cancel: Option<(&AtomicUsize, usize)>,
) -> bool {
    let Some((best_pass, my_attempt)) = cancel else {
        return voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out);
    };
    out.clear();
    if pts.is_empty() {
        return true;
    }
    let v_f32 = voxel as f32;
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;
    if v_f32 > 0.0 && v_f32.is_finite() {
        if let Some([min_x, max_x, min_y, max_y, min_z, max_z]) = bounds {
            let kx_lo = (min_x / v_f32) as i64;
            let kx_hi = (max_x / v_f32) as i64;
            let ky_lo = (min_y / v_f32) as i64;
            let ky_hi = (max_y / v_f32) as i64;
            let kz_lo = (min_z / v_f32) as i64;
            let kz_hi = (max_z / v_f32) as i64;
            if kx_lo >= MIN_C as i64
                && kx_hi <= MAX_C as i64
                && ky_lo >= MIN_C as i64
                && ky_hi <= MAX_C as i64
                && kz_lo >= MIN_C as i64
                && kz_hi <= MAX_C as i64
            {
                let dx = (kx_hi - kx_lo + 1) as u64;
                let dy = (ky_hi - ky_lo + 1) as u64;
                let dz = (kz_hi - kz_lo + 1) as u64;
                let total = dx.saturating_mul(dy).saturating_mul(dz);
                if total > 0 && total <= BITSET_VOXEL_LIMIT {
                    bits.clear_for_bits(total as usize);
                    out.reserve(pts.len().min(max_keep).saturating_sub(out.capacity()));
                    let ox = kx_lo as i32;
                    let oy = ky_lo as i32;
                    let oz = kz_lo as i32;
                    let dx_u = dx as usize;
                    let dz_u = dz as usize;
                    const TILE: usize = 64;
                    let mut bit_buf = [0usize; TILE];
                    let mut base = 0usize;
                    let mut tile_idx = 0usize;
                    while base < pts.len() {
                        if (tile_idx & 7) == 0 && best_pass.load(Ordering::Relaxed) < my_attempt {
                            return false;
                        }
                        tile_idx += 1;
                        let end = (base + TILE).min(pts.len());
                        let n = end - base;
                        for (dst, pt) in bit_buf[..n].iter_mut().zip(&pts[base..end]) {
                            let lx = ((pt[0] / v_f32) as i32 - ox) as usize;
                            let ly = ((pt[1] / v_f32) as i32 - oy) as usize;
                            let lz = ((pt[2] / v_f32) as i32 - oz) as usize;
                            *dst = (ly * dx_u + lx) * dz_u + lz;
                        }
                        for (k, &bit) in bit_buf[..n].iter().enumerate() {
                            if bits.test_and_set(bit) {
                                if out.len() >= max_keep {
                                    return false;
                                }
                                out.push(base + k);
                            }
                        }
                        base = end;
                    }
                    return true;
                }
            }
        }
    }
    voxel_downsample_capped_f32_with_bounds(pts, voxel, max_keep, bounds, set, bits, out)
}

fn spec_extra_workers() -> usize {
    let cores = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1);
    // Cap gateway speculative downsample helpers so it never crowds real-time
    // SLAM/navigation daemons on 6-8 core ARM64 boards.
    let total_threads = std::env::var("LINGTU_GATEWAY_THREADS")
        .ok()
        .and_then(|s| s.trim().parse::<usize>().ok())
        .map(|n| n.clamp(1, 4))
        .unwrap_or_else(|| {
            if cores <= 4 {
                1
            } else if cores <= 8 {
                2
            } else {
                4
            }
        });
    total_threads.saturating_sub(1)
}

fn limit_indices_owned_with_pool(
    pts: &mut Vec<[f32; 3]>,
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
    pool_slot: &mut Option<SpecDownsamplePool>,
) {
    let scale = ((pts.len() as f64) / (max_points as f64))
        .powf(1.0 / 3.0)
        .max(1.0);
    let voxel = voxel_size * scale;
    let bounds = scan_bounds_f32(pts);

    if pts.len() >= 16_384 {
        let extra_workers = spec_extra_workers();
        if extra_workers >= 1 {
            let pool = pool_slot.get_or_insert_with(|| SpecDownsamplePool::new(extra_workers));
            let mut v = voxel;
            let mut v_all = [0.0f64; 7];
            for item in &mut v_all {
                *item = v;
                v *= 1.25;
            }
            let stride = (pool.num_workers + 1).min(4);
            let mut taken = std::mem::take(pts);
            let mut base = 0usize;
            while base < 7 {
                let n_att = (7 - base).min(stride);
                let mut wave_v = [v_all[6]; 4];
                wave_v[..n_att].copy_from_slice(&v_all[base..base + n_att]);
                let (ok, returned) = pool.run_wave(
                    taken,
                    bounds,
                    wave_v,
                    base,
                    n_att,
                    max_points,
                    set,
                    bits,
                    out_idx,
                );
                taken = returned;
                if ok {
                    *pts = taken;
                    if base + n_att >= 7 && out_idx.len() > max_points {
                        let len = out_idx.len();
                        if max_points == 1 {
                            out_idx.truncate(1);
                            return;
                        }
                        let step = ((len - 1) as f64) / ((max_points - 1) as f64);
                        for i in 0..(max_points - 1) {
                            let src = ((i as f64) * step) as usize;
                            out_idx[i] = out_idx[src];
                        }
                        out_idx[max_points - 1] = out_idx[len - 1];
                        out_idx.truncate(max_points);
                    }
                    return;
                }
                base += n_att;
            }
            *pts = taken;
        }
    }
    limit_indices_with_pool(pts, voxel_size, max_points, set, bits, out_idx, None);
}

fn limit_indices_with_pool(
    pts: &[[f32; 3]],
    voxel_size: f64,
    max_points: usize,
    set: &mut FlatKeySet,
    bits: &mut ReusableBitset,
    out_idx: &mut Vec<usize>,
    pool_slot: Option<&mut Option<SpecDownsamplePool>>,
) {
    if pts.len() >= 16_384 {
        if let Some(slot) = pool_slot {
            if spec_extra_workers() >= 1 {
                let mut owned = pts.to_vec();
                limit_indices_owned_with_pool(
                    &mut owned,
                    voxel_size,
                    max_points,
                    set,
                    bits,
                    out_idx,
                    slot,
                );
                return;
            }
        }
    }
    let scale = ((pts.len() as f64) / (max_points as f64))
        .powf(1.0 / 3.0)
        .max(1.0);
    let mut voxel = voxel_size * scale;
    let bounds = scan_bounds_f32(pts);

    // Early-abort attempts 0..6 once unique count exceeds max_points; attempt 6 collects all for linspace.
    for attempt in 0..7 {
        let cap = if attempt < 6 { max_points } else { usize::MAX };
        if voxel_downsample_capped_f32_with_bounds(pts, voxel, cap, bounds, set, bits, out_idx)
            && out_idx.len() <= max_points
        {
            return;
        }
        if attempt < 6 {
            voxel *= 1.25;
        }
    }
    if out_idx.len() > max_points {
        let len = out_idx.len();
        if max_points == 1 {
            out_idx.truncate(1);
            return;
        }
        let step = ((len - 1) as f64) / ((max_points - 1) as f64);
        for i in 0..(max_points - 1) {
            let src = ((i as f64) * step) as usize;
            out_idx[i] = out_idx[src];
        }
        out_idx[max_points - 1] = out_idx[len - 1];
        out_idx.truncate(max_points);
    }
}

/// Stateful voxel scene cache matching `gateway.services.cloud_scene_cache.CloudSceneCache`.
pub struct LtCloudSceneCache {
    voxel_size: f64,
    inv_voxel_f32: f32,
    max_points: usize,
    min_hits: i32,
    stale_grace: i32,
    max_stale_drops: usize,

    points: Vec<[f32; 3]>,
    keys: Vec<i64>,
    stale: Vec<i32>,
    key_set: FlatKeySet,
    // Compact 3D dense bitset backing `key_set` when scene bounds fit in <= 1 MiB:
    // supports O(1) stale bit-clear without rebuilding the 2 MiB hash table.
    key_bits: ReusableBitset,
    key_bits_active: bool,
    key_bits_bounds: (i64, i64, i64, i64, i64, i64),
    key_bits_dims: (usize, usize),
    hit_map: FlatHitMap,

    scratch_voxels: ScratchVoxelMap,
    scratch_xy: ScratchKeySet,
    scratch_bits: ReusableBitset,
    frame_xy_bits: ReusableBitset,
    frame_vox_bits: ReusableBitset,
    frame_xy_use_bits: bool,
    frame_vox_use_bits: bool,
    frame_z_bounds: (i64, i64),
    scratch_unique: Vec<(u32, i64)>,
    scratch_idx: Vec<usize>,
    frame_xy_bounds: (i64, i64, i64, i64),
    spec_pool: Option<SpecDownsamplePool>,
}

impl LtCloudSceneCache {
    pub fn new(
        voxel_size: f64,
        max_points: usize,
        min_hits: i32,
        stale_grace: i32,
        max_stale_drops: usize,
    ) -> Self {
        let vs = if voxel_size.is_finite() {
            voxel_size.max(0.02)
        } else {
            0.15
        };
        Self {
            voxel_size: vs,
            inv_voxel_f32: (1.0 / vs) as f32,
            max_points: max_points.max(1),
            min_hits,
            stale_grace: stale_grace.max(1),
            max_stale_drops: max_stale_drops.max(1),
            points: Vec::new(),
            keys: Vec::new(),
            stale: Vec::new(),
            key_set: FlatKeySet::new(),
            key_bits: ReusableBitset::new(),
            key_bits_active: false,
            key_bits_bounds: (0, -1, 0, -1, 0, -1),
            key_bits_dims: (0, 0),
            hit_map: FlatHitMap::new(),
            scratch_voxels: ScratchVoxelMap::new(),
            scratch_xy: ScratchKeySet::new(),
            scratch_bits: ReusableBitset::new(),
            frame_xy_bits: ReusableBitset::new(),
            frame_vox_bits: ReusableBitset::new(),
            frame_xy_use_bits: false,
            frame_vox_use_bits: false,
            frame_z_bounds: (i64::MAX, i64::MIN),
            scratch_unique: Vec::new(),
            scratch_idx: Vec::new(),
            frame_xy_bounds: (i64::MAX, i64::MIN, i64::MAX, i64::MIN),
            spec_pool: None,
        }
    }

    pub fn configure(
        &mut self,
        voxel_size: f64,
        max_points: usize,
        min_hits: i32,
        stale_grace: i32,
        max_stale_drops: usize,
    ) {
        let new_vs = if voxel_size.is_finite() {
            voxel_size.max(0.02)
        } else {
            self.voxel_size
        };
        let voxel_changed = (new_vs - self.voxel_size).abs() > 0.0;
        self.voxel_size = new_vs;
        self.inv_voxel_f32 = (1.0 / new_vs) as f32;
        self.max_points = max_points.max(1);
        self.min_hits = min_hits;
        self.stale_grace = stale_grace.max(1);
        self.max_stale_drops = max_stale_drops.max(1);

        if voxel_changed && !self.points.is_empty() {
            let inv = self.inv_voxel_f32;
            for (pt, k) in self.points.iter().zip(self.keys.iter_mut()) {
                *k = pack_voxel_key_f32(*pt, inv);
            }
            self.rebuild_key_index();
        }
    }

    fn rebuild_key_index(&mut self) {
        if self.keys.is_empty() {
            self.key_bits_active = false;
            self.key_set.clear();
            return;
        }
        const AXIS_MASK: i64 = (1i64 << 21) - 1;
        let mut min_kx = i64::MAX;
        let mut max_kx = i64::MIN;
        let mut min_ky = i64::MAX;
        let mut max_ky = i64::MIN;
        let mut min_kz = i64::MAX;
        let mut max_kz = i64::MIN;
        for &k in &self.keys {
            let kx = k >> 42;
            let ky = (k >> 21) & AXIS_MASK;
            let kz = k & AXIS_MASK;
            if kx < min_kx { min_kx = kx; }
            if kx > max_kx { max_kx = kx; }
            if ky < min_ky { min_ky = ky; }
            if ky > max_ky { max_ky = ky; }
            if kz < min_kz { min_kz = kz; }
            if kz > max_kz { max_kz = kz; }
        }
        let dx = (max_kx - min_kx + 1) as u64;
        let dy = (max_ky - min_ky + 1) as u64;
        let dz = (max_kz - min_kz + 1) as u64;
        let total = dx.saturating_mul(dy).saturating_mul(dz);
        if total > 0 && total <= BITSET_VOXEL_LIMIT {
            self.key_bits.clear_for_bits(total as usize);
            let dx_u = dx as usize;
            let plane = (dx * dy) as usize;
            for &k in &self.keys {
                let lx = (k >> 42) - min_kx;
                let ly = ((k >> 21) & AXIS_MASK) - min_ky;
                let lz = (k & AXIS_MASK) - min_kz;
                self.key_bits
                    .set((lz as usize) * plane + (ly as usize) * dx_u + (lx as usize));
            }
            self.key_bits_bounds = (min_kx, max_kx, min_ky, max_ky, min_kz, max_kz);
            self.key_bits_dims = (dx_u, plane);
            self.key_bits_active = true;
        } else {
            self.key_bits_active = false;
            self.key_set.rebuild(&self.keys);
        }
    }

    #[inline]
    fn key_index_insert(&mut self, key: i64) -> bool {
        if self.key_bits_active {
            const AXIS_MASK: i64 = (1i64 << 21) - 1;
            let (min_kx, max_kx, min_ky, max_ky, min_kz, max_kz) = self.key_bits_bounds;
            let kx = key >> 42;
            let ky = (key >> 21) & AXIS_MASK;
            let kz = key & AXIS_MASK;
            if kx >= min_kx
                && kx <= max_kx
                && ky >= min_ky
                && ky <= max_ky
                && kz >= min_kz
                && kz <= max_kz
            {
                let (dx_u, plane) = self.key_bits_dims;
                let bit = ((kz - min_kz) as usize) * plane
                    + ((ky - min_ky) as usize) * dx_u
                    + ((kx - min_kx) as usize);
                return self.key_bits.test_and_set(bit);
            }
            // Key expanded outside the compact bitset bounding box: promote to `FlatKeySet`.
            self.key_bits_active = false;
            self.key_set.rebuild(&self.keys);
        }
        self.key_set.insert(key)
    }

    pub fn clear(&mut self) {
        self.points.clear();
        self.keys.clear();
        self.stale.clear();
        self.key_bits_active = false;
        self.key_set.clear();
        self.hit_map.clear();
    }

    pub fn point_count(&self) -> usize {
        self.points.len()
    }

    pub fn points_slice(&self) -> &[[f32; 3]] {
        &self.points
    }

    pub fn keys_slice(&self) -> &[i64] {
        &self.keys
    }

    pub fn stale_slice(&self) -> &[i32] {
        &self.stale
    }

    pub fn hit_count(&self) -> usize {
        self.hit_map.len
    }

    pub fn hits_snapshot_sorted(&self) -> (Vec<i64>, Vec<i32>) {
        self.hit_map.snapshot_sorted()
    }

    fn enforce_max_points(&mut self) {
        if self.points.len() <= self.max_points {
            return;
        }
        limit_indices_owned_with_pool(
            &mut self.points,
            self.voxel_size,
            self.max_points,
            &mut self.key_set,
            &mut self.scratch_bits,
            &mut self.scratch_idx,
            &mut self.spec_pool,
        );
        // Indices are strictly increasing, so compact points and precomputed keys in-place.
        let keep_len = self.scratch_idx.len();
        for w in 0..keep_len {
            let r = self.scratch_idx[w];
            self.points[w] = self.points[r];
            self.keys[w] = self.keys[r];
        }
        self.points.truncate(keep_len);
        self.keys.truncate(keep_len);
        self.stale.truncate(keep_len);
        self.stale.fill(0);
        self.rebuild_key_index();
    }

    pub fn replace_points(&mut self, pts: &[[f32; 3]]) {
        if pts.is_empty() {
            self.points.clear();
            self.keys.clear();
            self.stale.clear();
            self.key_bits_active = false;
            self.key_set.clear();
            return;
        }
        self.points.clear();
        if pts.len() <= self.max_points {
            self.points.extend_from_slice(pts);
        } else if pts.len() >= 16_384 && spec_extra_workers() >= 1 {
            // Copy into reusable self.points buffer once so SpecDownsamplePool runs zero-extra-alloc.
            self.points.extend_from_slice(pts);
            limit_indices_owned_with_pool(
                &mut self.points,
                self.voxel_size,
                self.max_points,
                &mut self.key_set,
                &mut self.scratch_bits,
                &mut self.scratch_idx,
                &mut self.spec_pool,
            );
            let keep_len = self.scratch_idx.len();
            for w in 0..keep_len {
                self.points[w] = self.points[self.scratch_idx[w]];
            }
            self.points.truncate(keep_len);
        } else {
            limit_indices_with_pool(
                pts,
                self.voxel_size,
                self.max_points,
                &mut self.key_set,
                &mut self.scratch_bits,
                &mut self.scratch_idx,
                None,
            );
            self.points.reserve(self.scratch_idx.len());
            for &idx in &self.scratch_idx {
                self.points.push(pts[idx]);
            }
        }
        let inv = self.inv_voxel_f32;
        self.keys.clear();
        self.keys.reserve(self.points.len());
        for &pt in &self.points {
            self.keys.push(pack_voxel_key_f32(pt, inv));
        }
        self.stale.clear();
        self.stale.resize(self.points.len(), 0);
        self.rebuild_key_index();
    }

    fn prepare_unique_frame(&mut self, pts: &[[f32; 3]], build_xy: bool) {
        self.scratch_unique.clear();
        self.frame_xy_bounds = (i64::MAX, i64::MIN, i64::MAX, i64::MIN);
        self.frame_z_bounds = (i64::MAX, i64::MIN);
        self.frame_xy_use_bits = false;
        self.frame_vox_use_bits = false;
        if pts.is_empty() {
            return;
        }
        let inv = self.inv_voxel_f32;
        self.scratch_voxels.begin_frame(pts.len());
        const AXIS_MASK: i64 = (1i64 << 21) - 1;
        let mut min_kx = i64::MAX;
        let mut max_kx = i64::MIN;
        let mut min_ky = i64::MAX;
        let mut max_ky = i64::MIN;
        let mut min_kz = i64::MAX;
        let mut max_kz = i64::MIN;
        if build_xy {
            for (i, &pt) in pts.iter().enumerate() {
                let kx = quantize_axis_f32(pt[0], inv);
                let ky = quantize_axis_f32(pt[1], inv);
                let kz = quantize_axis_f32(pt[2], inv);
                let key = (kx << 42) | (ky << 21) | kz;
                if self.scratch_voxels.insert_first(key, i as u32) {
                    self.scratch_unique.push((i as u32, key));
                    if kx < min_kx { min_kx = kx; }
                    if kx > max_kx { max_kx = kx; }
                    if ky < min_ky { min_ky = ky; }
                    if ky > max_ky { max_ky = ky; }
                    if kz < min_kz { min_kz = kz; }
                    if kz > max_kz { max_kz = kz; }
                }
            }
        } else {
            for (i, &pt) in pts.iter().enumerate() {
                let key = pack_voxel_key_f32(pt, inv);
                if self.scratch_voxels.insert_first(key, i as u32) {
                    self.scratch_unique.push((i as u32, key));
                }
            }
        }
        if build_xy && !self.scratch_unique.is_empty() {
            self.frame_xy_bounds = (min_kx, max_kx, min_ky, max_ky);
            self.frame_z_bounds = (min_kz, max_kz);
            let dx = (max_kx - min_kx + 1) as u64;
            let dy = (max_ky - min_ky + 1) as u64;
            let dz = (max_kz - min_kz + 1) as u64;
            let xy_cells = dx.saturating_mul(dy);
            let vox_cells = xy_cells.saturating_mul(dz);
            if xy_cells > 0 && xy_cells <= XY_BITMAP_LIMIT {
                self.frame_xy_use_bits = true;
                self.frame_xy_bits.clear_for_bits(xy_cells as usize);
                let dx_u = dx as usize;
                if vox_cells > 0 && vox_cells <= VOX_BITMAP_LIMIT {
                    self.frame_vox_use_bits = true;
                    self.frame_vox_bits.clear_for_bits(vox_cells as usize);
                    let plane = xy_cells as usize;
                    for &(_, key) in &self.scratch_unique {
                        let lx = (key >> 42) - min_kx;
                        let ly = ((key >> 21) & AXIS_MASK) - min_ky;
                        let lz = (key & AXIS_MASK) - min_kz;
                        let xy_bit = (ly as usize) * dx_u + (lx as usize);
                        self.frame_xy_bits.set(xy_bit);
                        self.frame_vox_bits.set((lz as usize) * plane + xy_bit);
                    }
                } else {
                    for &(_, key) in &self.scratch_unique {
                        let lx = (key >> 42) - min_kx;
                        let ly = ((key >> 21) & AXIS_MASK) - min_ky;
                        self.frame_xy_bits.set((ly as usize) * dx_u + (lx as usize));
                    }
                }
            } else {
                self.scratch_xy.begin_frame(self.scratch_unique.len());
                for &(_, key) in &self.scratch_unique {
                    self.scratch_xy.insert(key >> 21);
                }
            }
        }
    }

    /// Returns `true` if the key index needs a deferred rebuild (whenever points were dropped
    /// and `defer_index_rebuild` is true; rebuilding from surviving keys preserves duplicates).
    fn apply_update_clean(&mut self, pts: &[[f32; 3]], defer_index_rebuild: bool) -> bool {
        if self.points.is_empty() || self.scratch_unique.is_empty() {
            return false;
        }
        let grace = self.stale_grace;
        let max_drops = self.max_stale_drops;
        const AXIS_MASK: i64 = (1i64 << 21) - 1;
        let (min_kx, max_kx, min_ky, max_ky) = self.frame_xy_bounds;
        let (min_kz, max_kz) = self.frame_z_bounds;
        let use_xy_bits = self.frame_xy_use_bits;
        let use_vox_bits = self.frame_vox_use_bits;
        let dx_u = if use_xy_bits {
            (max_kx - min_kx + 1) as usize
        } else {
            0
        };
        let plane = if use_vox_bits {
            dx_u * ((max_ky - min_ky + 1) as usize)
        } else {
            0
        };
        let mut dropped = 0usize;
        let mut write = 0usize;

        for read in 0..self.points.len() {
            let old_key = self.keys[read];
            let old_xy = old_key >> 21;
            let old_kx = old_xy >> 21;
            let old_ky = old_xy & AXIS_MASK;
            if old_kx < min_kx || old_kx > max_kx || old_ky < min_ky || old_ky > max_ky {
                if write != read {
                    self.points[write] = self.points[read];
                    self.keys[write] = old_key;
                    self.stale[write] = self.stale[read];
                }
                write += 1;
                continue;
            }
            if use_xy_bits {
                let xy_bit = ((old_ky - min_ky) as usize) * dx_u + ((old_kx - min_kx) as usize);
                if !self.frame_xy_bits.test(xy_bit) {
                    if write != read {
                        self.points[write] = self.points[read];
                        self.keys[write] = old_key;
                        self.stale[write] = self.stale[read];
                    }
                    write += 1;
                    continue;
                }
                // Column IS present in the incoming frame: check L2-hot 3D bitmap before probing
                // `scratch_voxels` so column-stale points never miss in the 4 MB hash table.
                let old_kz = old_key & AXIS_MASK;
                let maybe_hit = !use_vox_bits
                    || (old_kz >= min_kz
                        && old_kz <= max_kz
                        && self.frame_vox_bits.test(((old_kz - min_kz) as usize) * plane + xy_bit));
                if maybe_hit {
                    if let Some(src_idx) = self.scratch_voxels.get(old_key) {
                        self.points[write] = pts[src_idx as usize];
                        self.keys[write] = old_key;
                        self.stale[write] = 0;
                        write += 1;
                        continue;
                    }
                }
                let next_stale = self.stale[read] + 1;
                if next_stale >= grace && dropped < max_drops {
                    dropped += 1;
                } else {
                    self.points[write] = self.points[read];
                    self.keys[write] = old_key;
                    self.stale[write] = next_stale;
                    write += 1;
                }
                continue;
            }
            if let Some(src_idx) = self.scratch_voxels.get(old_key) {
                let updated_pt = pts[src_idx as usize];
                self.points[write] = updated_pt;
                self.keys[write] = old_key;
                self.stale[write] = 0;
                write += 1;
            } else if self.scratch_xy.contains(old_xy) {
                let next_stale = self.stale[read] + 1;
                if next_stale >= grace && dropped < max_drops {
                    dropped += 1;
                } else {
                    self.points[write] = self.points[read];
                    self.keys[write] = old_key;
                    self.stale[write] = next_stale;
                    write += 1;
                }
            } else {
                if write != read {
                    self.points[write] = self.points[read];
                    self.keys[write] = old_key;
                    self.stale[write] = self.stale[read];
                }
                write += 1;
            }
        }

        if dropped > 0 {
            self.points.truncate(write);
            self.keys.truncate(write);
            self.stale.truncate(write);
            if defer_index_rebuild {
                return true;
            }
            self.rebuild_key_index();
        }
        false
    }

    pub fn update_clean_points(&mut self, pts: &[[f32; 3]]) {
        if self.points.is_empty() || pts.is_empty() {
            return;
        }
        self.prepare_unique_frame(pts, true);
        self.apply_update_clean(pts, false);
    }

    pub fn merge_points(&mut self, pts: &[[f32; 3]], replace_xy_columns: bool) {
        if pts.is_empty() {
            return;
        }
        if self.points.is_empty() {
            self.replace_points(pts);
            return;
        }
        self.prepare_unique_frame(pts, replace_xy_columns);
        let mut needs_hash_rebuild = false;
        if replace_xy_columns {
            // Dropped keys are never in `scratch_unique`, so hash rebuild can be deferred
            // until after `enforce_max_points` (avoiding rebuilding `key_set` twice).
            needs_hash_rebuild = self.apply_update_clean(pts, true);
        }

        let mut added_any = false;
        for idx in 0..self.scratch_unique.len() {
            let (first_idx, key) = self.scratch_unique[idx];
            if self.key_index_insert(key) {
                self.points.push(pts[first_idx as usize]);
                self.keys.push(key);
                self.stale.push(0);
                added_any = true;
            }
        }

        if added_any && self.points.len() > self.max_points {
            self.enforce_max_points();
        } else if needs_hash_rebuild {
            self.rebuild_key_index();
        }
    }

    pub fn record_hits(&mut self, pts: &[[f32; 3]]) {
        if pts.is_empty() {
            return;
        }
        self.prepare_unique_frame(pts, false);
        self.hit_map.ensure_additional(self.scratch_unique.len());
        for idx in 0..self.scratch_unique.len() {
            let (_, key) = self.scratch_unique[idx];
            self.hit_map.increment(key);
        }
        self.hit_map.gc_drop_single_hits();
    }

    pub fn promote_hits(&mut self, pts: &[[f32; 3]], replace_xy_columns: bool) {
        if pts.is_empty() {
            return;
        }
        self.prepare_unique_frame(pts, replace_xy_columns && !self.points.is_empty());
        let mut needs_hash_rebuild = false;
        if replace_xy_columns && !self.points.is_empty() {
            needs_hash_rebuild = self.apply_update_clean(pts, true);
        }

        let req_hits = self.min_hits.max(1);
        self.hit_map.ensure_additional(self.scratch_unique.len());
        let mut added_any = false;
        for idx in 0..self.scratch_unique.len() {
            let (first_idx, key) = self.scratch_unique[idx];
            let hits = self.hit_map.increment(key);
            if hits >= req_hits && self.key_index_insert(key) {
                self.points.push(pts[first_idx as usize]);
                self.keys.push(key);
                self.stale.push(0);
                added_any = true;
            }
        }
        self.hit_map.gc_drop_single_hits();

        if added_any && self.points.len() > self.max_points {
            self.enforce_max_points();
        } else if needs_hash_rebuild {
            self.rebuild_key_index();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Codex witness: duplicate survivor after max_stale_drops=1 must stay indexed.
    #[test]
    fn duplicate_survivor_membership() {
        let mut cache = LtCloudSceneCache::new(1.0, 10, 1, 1, 1);
        let a = [0.0f32, 0.0, 0.0];
        let b = [0.0f32, 0.0, 1.0];
        cache.replace_points(&[a, a]);
        assert_eq!(cache.point_count(), 2);
        cache.update_clean_points(&[b]);
        assert_eq!(cache.point_count(), 1);
        cache.merge_points(&[a], false);
        assert_eq!(cache.point_count(), 1);
    }

    // Codex witness: compact and wide paths must agree on / voxel quantization.
    #[test]
    fn downsample_div_parity() {
        let base64 = [[0.29f64, 0.0, 0.0], [0.30, 0.0, 0.0]];
        let wide64 = [[0.29f64, 0.0, 0.0], [0.30, 0.0, 0.0], [110_000.0, 0.0, 0.0]];
        assert_eq!(voxel_downsample_f64(&base64, 0.1), vec![0]);
        assert_eq!(voxel_downsample_f64(&wide64, 0.1), vec![0, 2]);

        let base32 = [[1.29f32, 0.0, 0.0], [1.30, 0.0, 0.0]];
        let wide32 = [[1.29f32, 0.0, 0.0], [1.30, 0.0, 0.0], [110_000.0, 0.0, 0.0]];
        assert_eq!(voxel_downsample_f32(&base32, 0.1), vec![0]);
        assert_eq!(voxel_downsample_f32(&wide32, 0.1), vec![0, 2]);
    }

    // Codex witness: mixed finite/NaN cloud must not panic in compact bitmap path.
    #[test]
    fn mixed_nan_no_panic() {
        let pts64 = [[1.0f64, 0.0, 0.0], [f64::NAN, 0.0, 0.0]];
        assert_eq!(voxel_downsample_f64(&pts64, 1.0), vec![0, 1]);

        let pts32 = [[1.0f32, 0.0, 0.0], [f32::NAN, 0.0, 0.0]];
        assert_eq!(voxel_downsample_f32(&pts32, 1.0), vec![0, 1]);
    }

    // Prove localized XY-column index AND parallel speculative `limit_indices_with_pool`
    // match sequential reference bit-for-bit across stale drops, duplicates, and max_points caps.
    #[test]
    fn localized_xy_index_and_spec_limit_match_reference() {
        let mut rng = 0xCAFE_BABE_1122_3344u64;
        let mut next_f = || -> f32 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 40) as f32) / ((1u32 << 24) as f32)
        };
        let mut scene = Vec::with_capacity(20_000);
        for _ in 0..20_000 {
            scene.push([next_f() * 30.0 - 15.0, next_f() * 30.0 - 15.0, next_f() * 3.0]);
        }
        // Inject explicit duplicate resident points inside the localized update box.
        scene.push([0.05, 0.05, 0.05]);
        scene.push([0.05, 0.05, 0.05]);

        // 1. Speculative parallel `limit_indices_with_pool` vs sequential `limit_indices_into`.
        let mut seq_set = FlatKeySet::new();
        let mut seq_bits = ReusableBitset::new();
        let mut seq_idx = Vec::new();
        limit_indices_into(&scene, 0.10, 12_000, &mut seq_set, &mut seq_bits, &mut seq_idx);

        let mut par_set = FlatKeySet::new();
        let mut par_bits = ReusableBitset::new();
        let mut par_idx = Vec::new();
        let mut pool = None;
        let mut scene_owned = scene.clone();
        limit_indices_owned_with_pool(
            &mut scene_owned,
            0.10,
            12_000,
            &mut par_set,
            &mut par_bits,
            &mut par_idx,
            &mut pool,
        );
        assert_eq!(scene_owned, scene, "zero-copy pool must restore owned Vec intact");
        assert_eq!(par_idx, seq_idx, "parallel speculative limit_indices must be bit-exact");

        // 2. Multi-frame localized XY column updates with stale grace=2 and max_stale_drops=50.
        let mut cache = LtCloudSceneCache::new(0.10, 30_000, 1, 2, 50);
        cache.replace_points(&scene);
        // Reference simulation on identical Vecs.
        let mut ref_pts = cache.points_slice().to_vec();
        let mut ref_keys = cache.keys_slice().to_vec();
        let mut ref_stale = cache.stale_slice().to_vec();
        for frame in 0..5 {
            let mut scan = Vec::with_capacity(600);
            for k in 0..600 {
                scan.push([
                    (k % 25) as f32 * 0.10 + 0.05,
                    (k / 25) as f32 * 0.10 + 0.05,
                    0.50 + frame as f32 * 0.20,
                ]);
            }
            cache.merge_points(&scan, true);

            // Reference exact sequential update_clean + merge.
            let inv = (1.0 / 0.10f64) as f32;
            let mut frame_vox = std::collections::HashMap::<i64, usize>::new();
            let mut frame_xy = std::collections::HashSet::<i64>::new();
            let mut uniq = Vec::new();
            for (i, &p) in scan.iter().enumerate() {
                let k = pack_voxel_key_f32(p, inv);
                if let std::collections::hash_map::Entry::Vacant(v) = frame_vox.entry(k) {
                    v.insert(i);
                    frame_xy.insert(k >> 21);
                    uniq.push((i, k));
                }
            }
            let mut n_pts = Vec::new();
            let mut n_keys = Vec::new();
            let mut n_stale = Vec::new();
            let mut dropped = 0usize;
            for i in 0..ref_pts.len() {
                let k = ref_keys[i];
                if let Some(&src) = frame_vox.get(&k) {
                    n_pts.push(scan[src]);
                    n_keys.push(k);
                    n_stale.push(0);
                } else if frame_xy.contains(&(k >> 21)) {
                    let ns = ref_stale[i] + 1;
                    if ns >= 2 && dropped < 50 {
                        dropped += 1;
                    } else {
                        n_pts.push(ref_pts[i]);
                        n_keys.push(k);
                        n_stale.push(ns);
                    }
                } else {
                    n_pts.push(ref_pts[i]);
                    n_keys.push(k);
                    n_stale.push(ref_stale[i]);
                }
            }
            let mut present: std::collections::HashSet<i64> = n_keys.iter().copied().collect();
            for (fi, k) in uniq {
                if present.insert(k) {
                    n_pts.push(scan[fi]);
                    n_keys.push(k);
                    n_stale.push(0);
                }
            }
            ref_pts = n_pts;
            ref_keys = n_keys;
            ref_stale = n_stale;

            assert_eq!(cache.points_slice(), ref_pts.as_slice(), "frame {frame}: points mismatch");
            assert_eq!(cache.keys_slice(), ref_keys.as_slice(), "frame {frame}: keys mismatch");
            assert_eq!(cache.stale_slice(), ref_stale.as_slice(), "frame {frame}: stale mismatch");
        }
    }
}
