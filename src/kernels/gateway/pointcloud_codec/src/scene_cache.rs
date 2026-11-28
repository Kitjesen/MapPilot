#![forbid(unsafe_code)]
//! Pure-Rust stateful voxel scene cache and O(N) stateless voxel key / downsampling helpers.

pub const VOXEL_KEY_BIAS: i64 = 1 << 20;
const VOXEL_MIN_F32: f32 = -(VOXEL_KEY_BIAS as f32);
const VOXEL_MAX_F32: f32 = (VOXEL_KEY_BIAS - 1) as f32;
const VOXEL_MIN_F64: f64 = -(VOXEL_KEY_BIAS as f64);
const VOXEL_MAX_F64: f64 = (VOXEL_KEY_BIAS - 1) as f64;
const HIT_MAP_GC_LIMIT: usize = 200_000;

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
    if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F32 {
        0
    } else if s >= VOXEL_MAX_F32 {
        2 * VOXEL_KEY_BIAS - 1
    } else {
        (s as i64) + VOXEL_KEY_BIAS
    }
}

#[inline]
pub fn quantize_axis_f64(coord: f64, inv_voxel: f64) -> i64 {
    let s = coord * inv_voxel;
    if s.is_nan() {
        VOXEL_KEY_BIAS
    } else if s <= VOXEL_MIN_F64 {
        0
    } else if s >= VOXEL_MAX_F64 {
        2 * VOXEL_KEY_BIAS - 1
    } else {
        (s as i64) + VOXEL_KEY_BIAS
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

    fn rebuild(&mut self, keys: &[i64]) {
        let needed_cap = if keys.is_empty() {
            0
        } else {
            (keys.len().saturating_mul(2)).next_power_of_two().max(64)
        };
        if needed_cap == 0 {
            self.len = 0;
            if !self.slots.is_empty() {
                self.slots.fill(-1i64);
            }
            return;
        }
        if self.slots.len() < needed_cap {
            self.slots.resize(needed_cap, -1i64);
            self.mask = needed_cap - 1;
            self.shift = 64 - needed_cap.trailing_zeros();
        }
        self.slots.fill(-1i64);
        self.len = 0;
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
}

impl FlatHitMap {
    fn new() -> Self {
        Self {
            slots: Vec::new(),
            len: 0,
            mask: 0,
            shift: 63,
        }
    }

    fn clear(&mut self) {
        for s in &mut self.slots {
            s.key = -1;
            s.count = 0;
        }
        self.len = 0;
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
        if self.len <= HIT_MAP_GC_LIMIT {
            return;
        }
        let cap = self.slots.len().max(128);
        let shift = 64 - cap.trailing_zeros();
        let mask = cap - 1;
        let mut new_slots = vec![HitSlot { key: -1, count: 0 }; cap];
        let mut new_len = 0usize;
        for s in &self.slots {
            if s.key >= 0 && s.count >= 2 {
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

/// Generation-stamped reusable scratch set for XY column keys (`O(1)` per-frame clear).
#[derive(Clone, Copy)]
struct GenSetSlot {
    gen: u32,
    _pad: u32,
    key: i64,
}

struct ScratchKeySet {
    slots: Vec<GenSetSlot>,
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
            self.slots.resize(
                needed,
                GenSetSlot {
                    gen: 0,
                    _pad: 0,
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
    fn insert(&mut self, key: i64) {
        let g = self.gen;
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = &mut self.slots[idx];
            if s.gen != g {
                s.gen = g;
                s.key = key;
                return;
            }
            if s.key == key {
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
        let g = self.gen;
        let mut idx = fib_hash_u64(key as u64, self.shift) & self.mask;
        loop {
            let s = &self.slots[idx];
            if s.gen != g {
                return false;
            }
            if s.key == key {
                return true;
            }
            idx = (idx + 1) & self.mask;
        }
    }
}

fn voxel_downsample_u128_f32(pts: &[[f32; 3]], v_f32: f32) -> Vec<usize> {
    let cap = (pts.len().saturating_mul(2)).next_power_of_two().max(64);
    let shift = 64 - cap.trailing_zeros();
    let mask = cap - 1;
    let mut table = vec![u128::MAX; cap];
    let mut indices = Vec::with_capacity(pts.len().min(cap));

    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32 as u32 as u128;
        let ky = (pt[1] / v_f32) as i32 as u32 as u128;
        let kz = (pt[2] / v_f32) as i32 as u32 as u128;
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

fn voxel_downsample_with_scratch_f32(
    pts: &[[f32; 3]],
    voxel: f64,
    scratch: &mut ScratchVoxelMap,
) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    let v_f32 = voxel as f32;
    const MIN_C: i32 = -(VOXEL_KEY_BIAS as i32);
    const MAX_C: i32 = (VOXEL_KEY_BIAS as i32) - 1;

    scratch.begin_frame(pts.len());
    let mut indices = Vec::with_capacity(pts.len());
    for (i, pt) in pts.iter().enumerate() {
        let kx = (pt[0] / v_f32) as i32;
        let ky = (pt[1] / v_f32) as i32;
        let kz = (pt[2] / v_f32) as i32;
        if kx < MIN_C || kx > MAX_C || ky < MIN_C || ky > MAX_C || kz < MIN_C || kz > MAX_C {
            return voxel_downsample_u128_f32(pts, v_f32);
        }
        let key = ((kx as i64 + VOXEL_KEY_BIAS) << 42)
            | ((ky as i64 + VOXEL_KEY_BIAS) << 21)
            | (kz as i64 + VOXEL_KEY_BIAS);
        if scratch.insert_first(key, i as u32) {
            indices.push(i);
        }
    }
    indices
}

std::thread_local! {
    static TLS_DOWNSAMPLE_SCRATCH: std::cell::RefCell<ScratchVoxelMap> =
        std::cell::RefCell::new(ScratchVoxelMap::new());
}

pub fn voxel_downsample_f32(pts: &[[f32; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
    TLS_DOWNSAMPLE_SCRATCH.with(|cell| {
        if let Ok(mut scratch) = cell.try_borrow_mut() {
            voxel_downsample_with_scratch_f32(pts, voxel, &mut scratch)
        } else {
            let mut tmp = ScratchVoxelMap::new();
            voxel_downsample_with_scratch_f32(pts, voxel, &mut tmp)
        }
    })
}

pub fn voxel_downsample_f64(pts: &[[f64; 3]], voxel: f64) -> Vec<usize> {
    if pts.is_empty() {
        return Vec::new();
    }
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

fn linspace_indices(len: usize, target: usize) -> Vec<usize> {
    if target == 0 || len == 0 {
        return Vec::new();
    }
    if target == 1 {
        return vec![0];
    }
    let mut out = Vec::with_capacity(target);
    let step = ((len - 1) as f64) / ((target - 1) as f64);
    for i in 0..(target - 1) {
        out.push(((i as f64) * step) as usize);
    }
    out.push(len - 1);
    out
}

/// Stateful voxel scene cache matching `gateway.services.cloud_scene_cache.CloudSceneCache`.
pub struct LtCloudSceneCache {
    voxel_size: f64,
    inv_voxel_f32: f32,
    max_points: usize,
    min_hits: i32,
    stale_grace: i32,
    max_stale_drops: usize,
    last_error: i32,

    points: Vec<[f32; 3]>,
    keys: Vec<i64>,
    stale: Vec<i32>,
    key_set: FlatKeySet,
    hit_map: FlatHitMap,

    scratch_voxels: ScratchVoxelMap,
    scratch_xy: ScratchKeySet,
    scratch_unique: Vec<(u32, i64)>,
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
            last_error: 0,
            points: Vec::new(),
            keys: Vec::new(),
            stale: Vec::new(),
            key_set: FlatKeySet::new(),
            hit_map: FlatHitMap::new(),
            scratch_voxels: ScratchVoxelMap::new(),
            scratch_xy: ScratchKeySet::new(),
            scratch_unique: Vec::new(),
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
            self.key_set.rebuild(&self.keys);
        }
    }

    pub fn clear(&mut self) {
        self.points.clear();
        self.keys.clear();
        self.stale.clear();
        self.key_set.clear();
        self.hit_map.clear();
        self.last_error = 0;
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

    pub fn last_error(&self) -> i32 {
        self.last_error
    }

    pub fn set_last_error(&mut self, err: i32) {
        self.last_error = err;
    }

    fn limit_points_vec(&mut self, pts: &[[f32; 3]]) -> Vec<[f32; 3]> {
        if pts.len() <= self.max_points {
            return pts.to_vec();
        }
        let scale = ((pts.len() as f64) / (self.max_points as f64))
            .powf(1.0 / 3.0)
            .max(1.0);
        let mut voxel = self.voxel_size * scale;
        let mut idx = voxel_downsample_with_scratch_f32(pts, voxel, &mut self.scratch_voxels);
        for _ in 0..6 {
            if idx.len() <= self.max_points {
                return idx.into_iter().map(|i| pts[i]).collect();
            }
            voxel *= 1.25;
            idx = voxel_downsample_with_scratch_f32(pts, voxel, &mut self.scratch_voxels);
        }
        let limited: Vec<[f32; 3]> = idx.into_iter().map(|i| pts[i]).collect();
        let lin = linspace_indices(limited.len(), self.max_points);
        lin.into_iter().map(|i| limited[i]).collect()
    }

    fn enforce_max_points(&mut self) {
        if self.points.len() <= self.max_points {
            return;
        }
        let prev = core::mem::take(&mut self.points);
        let limited = self.limit_points_vec(&prev);
        let inv = self.inv_voxel_f32;
        self.keys.clear();
        self.keys.reserve(limited.len());
        for &pt in &limited {
            self.keys.push(pack_voxel_key_f32(pt, inv));
        }
        self.stale.clear();
        self.stale.resize(limited.len(), 0);
        self.points = limited;
        self.key_set.rebuild(&self.keys);
    }

    pub fn replace_points(&mut self, pts: &[[f32; 3]]) {
        if pts.is_empty() {
            self.points.clear();
            self.keys.clear();
            self.stale.clear();
            self.key_set.clear();
            return;
        }
        let limited = self.limit_points_vec(pts);
        let inv = self.inv_voxel_f32;
        self.keys.clear();
        self.keys.reserve(limited.len());
        for &pt in &limited {
            self.keys.push(pack_voxel_key_f32(pt, inv));
        }
        self.stale.clear();
        self.stale.resize(limited.len(), 0);
        self.points = limited;
        self.key_set.rebuild(&self.keys);
    }

    fn prepare_unique_frame(&mut self, pts: &[[f32; 3]], build_xy: bool) {
        self.scratch_unique.clear();
        if pts.is_empty() {
            return;
        }
        let inv = self.inv_voxel_f32;
        self.scratch_voxels.begin_frame(pts.len());
        for (i, &pt) in pts.iter().enumerate() {
            let key = pack_voxel_key_f32(pt, inv);
            if self.scratch_voxels.insert_first(key, i as u32) {
                self.scratch_unique.push((i as u32, key));
            }
        }
        if build_xy {
            self.scratch_xy.begin_frame(self.scratch_unique.len());
            for &(_, key) in &self.scratch_unique {
                self.scratch_xy.insert(key >> 21);
            }
        }
    }

    fn apply_update_clean(&mut self, pts: &[[f32; 3]]) {
        if self.points.is_empty() || self.scratch_unique.is_empty() {
            return;
        }
        let grace = self.stale_grace;
        let max_drops = self.max_stale_drops;
        let mut dropped = 0usize;
        let mut write = 0usize;

        for read in 0..self.points.len() {
            let old_key = self.keys[read];
            if let Some(src_idx) = self.scratch_voxels.get(old_key) {
                let updated_pt = pts[src_idx as usize];
                self.points[write] = updated_pt;
                self.keys[write] = old_key;
                self.stale[write] = 0;
                write += 1;
            } else if self.scratch_xy.contains(old_key >> 21) {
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
            self.key_set.rebuild(&self.keys);
        }
    }

    pub fn update_clean_points(&mut self, pts: &[[f32; 3]]) {
        if self.points.is_empty() || pts.is_empty() {
            return;
        }
        self.prepare_unique_frame(pts, true);
        self.apply_update_clean(pts);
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
        if replace_xy_columns {
            self.apply_update_clean(pts);
        }

        let mut added_any = false;
        for idx in 0..self.scratch_unique.len() {
            let (first_idx, key) = self.scratch_unique[idx];
            if self.key_set.insert(key) {
                self.points.push(pts[first_idx as usize]);
                self.keys.push(key);
                self.stale.push(0);
                added_any = true;
            }
        }

        if added_any && self.points.len() > self.max_points {
            self.enforce_max_points();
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
        if replace_xy_columns && !self.points.is_empty() {
            self.apply_update_clean(pts);
        }

        let req_hits = self.min_hits.max(1);
        self.hit_map.ensure_additional(self.scratch_unique.len());
        let mut added_any = false;
        for idx in 0..self.scratch_unique.len() {
            let (first_idx, key) = self.scratch_unique[idx];
            let hits = self.hit_map.increment(key);
            if hits >= req_hits && self.key_set.insert(key) {
                self.points.push(pts[first_idx as usize]);
                self.keys.push(key);
                self.stale.push(0);
                added_any = true;
            }
        }
        self.hit_map.gc_drop_single_hits();

        if added_any && self.points.len() > self.max_points {
            self.enforce_max_points();
        }
    }
}
