//! Packed 3x21-bit sparse voxel maps, free-space cache, and 3D local bit-grid.

use std::collections::{HashMap, HashSet};

use super::same_frame;

pub(super) const PACKED_MIN: i32 = -(1 << 20);
pub(super) const PACKED_MAX: i32 = (1 << 20) - 1;
pub(super) const PACKED_BIAS: i64 = 1 << 20;
pub(super) const PACKED_MASK21: u64 = (1u64 << 21) - 1;


#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub(super) struct VoxelKey {
    pub(super) x: i32,
    pub(super) y: i32,
    pub(super) z: i32,
}

#[inline]
pub(super) fn can_pack_key(key: VoxelKey) -> bool {
    key.x >= PACKED_MIN
        && key.x <= PACKED_MAX
        && key.y >= PACKED_MIN
        && key.y <= PACKED_MAX
        && key.z >= PACKED_MIN
        && key.z <= PACKED_MAX
}

#[inline]
pub(super) fn pack_key(key: VoxelKey) -> u64 {
    let ux = (key.x as i64 + PACKED_BIAS) as u64;
    let uy = (key.y as i64 + PACKED_BIAS) as u64;
    let uz = (key.z as i64 + PACKED_BIAS) as u64;
    (ux << 42) | (uy << 21) | uz
}

#[inline]
pub(super) fn unpack_key(packed: u64) -> VoxelKey {
    let x = (((packed >> 42) & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    let y = (((packed >> 21) & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    let z = ((packed & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    VoxelKey { x, y, z }
}

#[inline(always)]
pub(super) fn hash_packed_key_u64(key: u64) -> u64 {
    // Single-multiply avalanche mixing all three 21-bit coords into high tag and low bucket bits.
    let h = (key ^ (key >> 27)).wrapping_mul(0x9e3779b97f4a7c15);
    h ^ (h >> 32)
}

#[inline(always)]
pub(super) fn hash_packed_key(key: u64) -> usize {
    hash_packed_key_u64(key) as usize
}

// Compact 8-byte slot halves hash table footprint (512 KB vs 1 MB at 65k slots):
// [63..48] 16-bit gen (0 = empty) | [47..26] 22-bit hash tag | [25..0] 26-bit entry index.
const SLOT_INDEX_BITS: u32 = 26;
const SLOT_INDEX_MASK: u64 = (1u64 << SLOT_INDEX_BITS) - 1;
const SLOT_GEN_SHIFT: u32 = 48;
const SLOT_TAG_GEN_MASK: u64 = !SLOT_INDEX_MASK;

#[inline(always)]
fn slot_tag_gen(gen: u16, hash: u64) -> u64 {
    ((gen as u64) << SLOT_GEN_SHIFT) | ((hash >> 42) << SLOT_INDEX_BITS)
}

#[derive(Clone)]
pub(super) struct FlatEntry<V: Clone> {
    pub(super) packed: u64,
    pub(super) value: V,
}

#[derive(Clone)]
pub(super) struct FlatVoxelMap<V: Clone> {
    pub(super) entries: Vec<FlatEntry<V>>,
    pub(super) slots: Vec<u64>,
    pub(super) gen: u16,
    pub(super) overflow: HashMap<VoxelKey, V>,
}

impl<V: Clone> Default for FlatVoxelMap<V> {
    fn default() -> Self {
        Self {
            entries: Vec::new(),
            slots: Vec::new(),
            gen: 1,
            overflow: HashMap::new(),
        }
    }
}

impl<V: Clone> FlatVoxelMap<V> {
    pub(super) fn required_capacity(count: usize) -> usize {
        let mut cap = 64usize;
        let min_cap = count.saturating_mul(10) / 6 + 2;
        let max_shiftable = usize::MAX >> 1;
        while cap < min_cap && cap <= max_shiftable {
            cap <<= 1;
        }
        cap
    }

    pub(super) fn clear(&mut self) {
        self.entries.clear();
        self.overflow.clear();
        if !self.slots.is_empty() {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                self.slots.fill(0);
                self.gen = 1;
            }
        }
    }

    pub(super) fn reserve(&mut self, count: usize) {
        if count > self.entries.len() {
            self.entries.reserve(count - self.entries.len());
        }
        let needed = Self::required_capacity(count);
        if needed > self.slots.len() {
            self.rehash(needed);
        }
    }

    #[inline]
    pub(super) fn is_empty(&self) -> bool {
        self.entries.is_empty() && self.overflow.is_empty()
    }

    #[inline]
    pub(super) fn size(&self) -> usize {
        self.entries.len() + self.overflow.len()
    }

    #[inline]
    pub(super) fn find(&self, key: VoxelKey) -> Option<&V> {
        if !can_pack_key(key) {
            return self.overflow.get(&key);
        }
        self.find_packed(pack_key(key))
    }

    #[inline]
    pub(super) fn find_mut(&mut self, key: VoxelKey) -> Option<&mut V> {
        if !can_pack_key(key) {
            return self.overflow.get_mut(&key);
        }
        self.find_packed_mut(pack_key(key))
    }

    #[inline]
    pub(super) fn find_packed(&self, packed: u64) -> Option<&V> {
        if self.slots.is_empty() {
            return None;
        }
        let h = hash_packed_key_u64(packed);
        let gen = self.gen as u64;
        let tag_gen = slot_tag_gen(self.gen, h);
        let mask = self.slots.len() - 1;
        let mut idx = (h as usize) & mask;
        loop {
            let slot = self.slots[idx];
            if (slot >> SLOT_GEN_SHIFT) != gen {
                return None;
            }
            if (slot & SLOT_TAG_GEN_MASK) == tag_gen {
                let ei = (slot & SLOT_INDEX_MASK) as usize;
                if self.entries[ei].packed == packed {
                    return Some(&self.entries[ei].value);
                }
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline]
    pub(super) fn find_packed_mut(&mut self, packed: u64) -> Option<&mut V> {
        if self.slots.is_empty() {
            return None;
        }
        let h = hash_packed_key_u64(packed);
        let gen = self.gen as u64;
        let tag_gen = slot_tag_gen(self.gen, h);
        let mask = self.slots.len() - 1;
        let mut idx = (h as usize) & mask;
        loop {
            let slot = self.slots[idx];
            if (slot >> SLOT_GEN_SHIFT) != gen {
                return None;
            }
            if (slot & SLOT_TAG_GEN_MASK) == tag_gen {
                let ei = (slot & SLOT_INDEX_MASK) as usize;
                if self.entries[ei].packed == packed {
                    return Some(&mut self.entries[ei].value);
                }
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline]
    pub(super) fn emplace(&mut self, key: VoxelKey, value: V) -> (&mut V, bool) {
        if !can_pack_key(key) {
            use std::collections::hash_map::Entry;
            return match self.overflow.entry(key) {
                Entry::Occupied(e) => (e.into_mut(), false),
                Entry::Vacant(e) => (e.insert(value), true),
            };
        }
        self.emplace_packed(pack_key(key), value)
    }

    #[inline]
    pub(super) fn emplace_packed_index_with<F: FnOnce() -> V>(
        &mut self,
        packed: u64,
        make_val: F,
    ) -> (usize, bool) {
        if self.slots.is_empty() {
            self.rehash(64);
        } else if (self.entries.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
        let h = hash_packed_key_u64(packed);
        let gen = self.gen as u64;
        let tag_gen = slot_tag_gen(self.gen, h);
        let mask = self.slots.len() - 1;
        let mut idx = (h as usize) & mask;
        loop {
            let slot = self.slots[idx];
            if (slot >> SLOT_GEN_SHIFT) != gen {
                let entry_idx = self.entries.len();
                debug_assert!(entry_idx <= SLOT_INDEX_MASK as usize);
                self.entries.push(FlatEntry {
                    packed,
                    value: make_val(),
                });
                self.slots[idx] = tag_gen | (entry_idx as u64);
                return (entry_idx, true);
            }
            if (slot & SLOT_TAG_GEN_MASK) == tag_gen {
                let ei = (slot & SLOT_INDEX_MASK) as usize;
                if self.entries[ei].packed == packed {
                    return (ei, false);
                }
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline]
    pub(super) fn emplace_packed(&mut self, packed: u64, value: V) -> (&mut V, bool) {
        let (entry_idx, inserted) = self.emplace_packed_index_with(packed, || value);
        (&mut self.entries[entry_idx].value, inserted)
    }

    // Incremental backshift-delete + swap-remove avoids full-table rehash on steady-state
    // prunes (<33% expired), and visits every surviving entry once so stats fuse cleanly.
    pub(super) fn erase_if_and_visit<F: FnMut(&V) -> bool, K: FnMut(&V)>(
        &mut self,
        mut pred: F,
        mut on_keep: K,
    ) {
        if !self.slots.is_empty() && self.entries.len() > 64 {
            let mask = self.slots.len() - 1;
            let gen_u64 = self.gen as u64;
            let limit = (self.entries.len() / 3).max(16);
            let mut erased = 0usize;
            let mut i = 0usize;
            let mut fallback = false;
            while i < self.entries.len() {
                if !pred(&self.entries[i].value) {
                    on_keep(&self.entries[i].value);
                    i += 1;
                    continue;
                }
                if erased >= limit {
                    fallback = true;
                    break;
                }
                let pk = self.entries[i].packed;
                let mut idx = (hash_packed_key_u64(pk) as usize) & mask;
                loop {
                    let s = self.slots[idx];
                    if (s >> SLOT_GEN_SHIFT) != gen_u64 {
                        break;
                    }
                    if (s & SLOT_INDEX_MASK) as usize == i {
                        let mut hole = idx;
                        let mut cur = (hole + 1) & mask;
                        loop {
                            let cs = self.slots[cur];
                            if (cs >> SLOT_GEN_SHIFT) != gen_u64 {
                                break;
                            }
                            let cei = (cs & SLOT_INDEX_MASK) as usize;
                            let home =
                                (hash_packed_key_u64(self.entries[cei].packed) as usize) & mask;
                            if (hole.wrapping_sub(home) & mask) < (cur.wrapping_sub(home) & mask) {
                                self.slots[hole] = cs;
                                hole = cur;
                            }
                            cur = (cur + 1) & mask;
                        }
                        self.slots[hole] = 0;
                        break;
                    }
                    idx = (idx + 1) & mask;
                }
                let last = self.entries.len() - 1;
                self.entries.swap_remove(i);
                if i < last {
                    let moved_pk = self.entries[i].packed;
                    let mut midx = (hash_packed_key_u64(moved_pk) as usize) & mask;
                    loop {
                        let s = self.slots[midx];
                        if (s >> SLOT_GEN_SHIFT) != gen_u64 {
                            break;
                        }
                        if (s & SLOT_INDEX_MASK) as usize == last {
                            self.slots[midx] = (s & SLOT_TAG_GEN_MASK) | (i as u64);
                            break;
                        }
                        midx = (midx + 1) & mask;
                    }
                }
                erased += 1;
            }
            if !fallback {
                if self.slots.len() > 4096 && self.entries.len() * 10 < self.slots.len() {
                    let target = Self::required_capacity(self.entries.len()).max(64);
                    self.rehash(target);
                }
            } else {
                let mut write = i;
                for read in i..self.entries.len() {
                    if !pred(&self.entries[read].value) {
                        if write != read {
                            self.entries.swap(write, read);
                        }
                        on_keep(&self.entries[write].value);
                        write += 1;
                    }
                }
                self.entries.truncate(write);
                let target = if self.slots.len() > 4096 && self.entries.len() * 10 < self.slots.len()
                {
                    Self::required_capacity(self.entries.len()).max(64)
                } else {
                    self.slots.len()
                };
                self.rehash(target);
            }
            if !self.overflow.is_empty() {
                self.overflow.retain(|_, v| {
                    if pred(v) {
                        false
                    } else {
                        on_keep(v);
                        true
                    }
                });
            }
            return;
        }

        let old_len = self.entries.len();
        self.entries.retain(|e| {
            if pred(&e.value) {
                false
            } else {
                on_keep(&e.value);
                true
            }
        });
        if self.entries.len() != old_len && !self.slots.is_empty() {
            let target = if self.slots.len() > 4096 && self.entries.len() * 10 < self.slots.len() {
                Self::required_capacity(self.entries.len()).max(64)
            } else {
                self.slots.len()
            };
            self.rehash(target);
        }
        if !self.overflow.is_empty() {
            self.overflow.retain(|_, v| {
                if pred(v) {
                    false
                } else {
                    on_keep(v);
                    true
                }
            });
        }
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
        if new_cap == self.slots.len() {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                self.slots.fill(0);
                self.gen = 1;
            }
        } else {
            self.slots.clear();
            self.slots.resize(new_cap, 0);
            self.gen = 1;
        }
        let mask = self.slots.len() - 1;
        let gen = self.gen;
        let gen_u64 = gen as u64;
        for (i, entry) in self.entries.iter().enumerate() {
            let h = hash_packed_key_u64(entry.packed);
            let mut idx = (h as usize) & mask;
            while (self.slots[idx] >> SLOT_GEN_SHIFT) == gen_u64 {
                idx = (idx + 1) & mask;
            }
            self.slots[idx] = slot_tag_gen(gen, h) | (i as u64);
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct SetSlot {
    key: u64,
    gen: u32,
}

#[derive(Clone)]
pub(super) struct FlatVoxelSet {
    pub(super) keys: Vec<u64>,
    pub(super) slots: Vec<SetSlot>,
    pub(super) gen: u32,
    pub(super) overflow: HashSet<VoxelKey>,
}

impl Default for FlatVoxelSet {
    fn default() -> Self {
        Self {
            keys: Vec::new(),
            slots: Vec::new(),
            gen: 1,
            overflow: HashSet::new(),
        }
    }
}

impl FlatVoxelSet {
    pub(super) fn clear(&mut self) {
        self.keys.clear();
        self.overflow.clear();
        if !self.slots.is_empty() {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                for slot in &mut self.slots {
                    slot.gen = 0;
                }
                self.gen = 1;
            }
        }
    }

    #[inline]
    pub(super) fn is_empty(&self) -> bool {
        self.keys.is_empty() && self.overflow.is_empty()
    }

    #[inline]
    pub(super) fn size(&self) -> usize {
        self.keys.len() + self.overflow.len()
    }

    #[inline]
    pub(super) fn insert(&mut self, key: VoxelKey) -> bool {
        if !can_pack_key(key) {
            return self.overflow.insert(key);
        }
        self.insert_packed(pack_key(key))
    }

    #[inline]
    pub(super) fn insert_packed(&mut self, packed: u64) -> bool {
        if self.slots.is_empty() {
            self.rehash(64);
        } else if (self.keys.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = self.slots[idx];
            if slot.gen != self.gen {
                self.slots[idx] = SetSlot {
                    key: packed,
                    gen: self.gen,
                };
                self.keys.push(packed);
                return true;
            }
            if slot.key == packed {
                return false;
            }
            idx = (idx + 1) & mask;
        }
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
        self.slots.clear();
        self.slots.resize(new_cap, SetSlot::default());
        self.gen = 1;
        let mask = new_cap - 1;
        for &packed in &self.keys {
            let mut idx = hash_packed_key(packed) & mask;
            while self.slots[idx].gen == 1 {
                idx = (idx + 1) & mask;
            }
            self.slots[idx] = SetSlot {
                key: packed,
                gen: 1,
            };
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct FreeCell {
    pub(super) last_free_s: f64,
    pub(super) free_frames: u32,
}

impl Default for FreeCell {
    fn default() -> Self {
        Self {
            last_free_s: -1.0,
            free_frames: 0,
        }
    }
}

const FREE_RING_MAX_FRAMES: u32 = 65_534;
const FREE_STAMP_COMPACT_AT: usize = 4096;
const EMPTY_OV_BBOX: [i32; 6] = [i32::MAX, i32::MIN, i32::MAX, i32::MIN, i32::MAX, i32::MIN];

/// Direct-indexed 3D rolling ring for local free-space tracking with O(1) timestamp-table
/// pruning, backed by an exact `HashMap` overflow for out-of-window or >65k-frame cells.
#[derive(Clone)]
pub(super) struct FreeVoxelMap {
    origin: [i32; 3],
    ring_off: [usize; 3],
    sx: usize,
    sy: usize,
    sz: usize,
    plane_xy: usize,
    initialized: bool,
    // Each u32 packs (free_frames: u16 << 16) | (stamp_id: u16), with stamp_id == 0 empty.
    cells: Vec<u32>,
    stamps: Vec<f64>,
    stamp_alive: Vec<bool>,
    stamp_counts: Vec<usize>,
    oldest_alive: usize,
    next_compact_at: usize,
    max_stamp_s: f64,
    ring_live_size: usize,
    overflow: HashMap<VoxelKey, FreeCell>,
    // Bounding box [min_x, max_x, min_y, max_y, min_z, max_z] of keys in `overflow`
    // so moving-robot evictions behind the ring never disable the zero-hash ring fast path.
    overflow_bbox: [i32; 6],
}

impl Default for FreeVoxelMap {
    fn default() -> Self {
        Self {
            origin: [0, 0, 0],
            ring_off: [0, 0, 0],
            sx: 0,
            sy: 0,
            sz: 0,
            plane_xy: 0,
            initialized: false,
            cells: Vec::new(),
            stamps: vec![-1.0],
            stamp_alive: vec![false],
            stamp_counts: vec![0],
            oldest_alive: 1,
            next_compact_at: FREE_STAMP_COMPACT_AT,
            max_stamp_s: f64::NEG_INFINITY,
            ring_live_size: 0,
            overflow: HashMap::new(),
            overflow_bbox: EMPTY_OV_BBOX,
        }
    }
}

#[inline(always)]
fn ring_wrap_add(a: usize, b: usize, n: usize) -> usize {
    let s = a + b;
    if s >= n {
        s - n
    } else {
        s
    }
}

#[inline(always)]
fn expand_bbox(b: &mut [i32; 6], key: VoxelKey) {
    if key.x < b[0] { b[0] = key.x; }
    if key.x > b[1] { b[1] = key.x; }
    if key.y < b[2] { b[2] = key.y; }
    if key.y > b[3] { b[3] = key.y; }
    if key.z < b[4] { b[4] = key.z; }
    if key.z > b[5] { b[5] = key.z; }
}

impl FreeVoxelMap {
    #[inline(always)]
    fn insert_overflow(&mut self, key: VoxelKey, cell: FreeCell) {
        self.overflow.insert(key, cell);
        expand_bbox(&mut self.overflow_bbox, key);
    }

    #[inline(always)]
    fn overflow_may_contain(&self, key: VoxelKey) -> bool {
        if self.overflow.is_empty() {
            return false;
        }
        let b = self.overflow_bbox;
        key.x >= b[0] && key.x <= b[1] && key.y >= b[2] && key.y <= b[3] && key.z >= b[4] && key.z <= b[5]
    }

    #[inline(always)]
    fn overflow_may_hit_row(&self, gx0: i32, gx1: i32, gy: i32, gz: i32) -> bool {
        if self.overflow.is_empty() {
            return false;
        }
        let b = self.overflow_bbox;
        gy >= b[2] && gy <= b[3] && gz >= b[4] && gz <= b[5] && gx1 >= b[0] && gx0 <= b[1]
    }

    pub(super) fn clear(&mut self) {
        self.cells.fill(0);
        self.origin = [0, 0, 0];
        self.ring_off = [0, 0, 0];
        self.initialized = false;
        self.stamps.clear();
        self.stamps.push(-1.0);
        self.stamp_alive.clear();
        self.stamp_alive.push(false);
        self.stamp_counts.clear();
        self.stamp_counts.push(0);
        self.oldest_alive = 1;
        self.next_compact_at = FREE_STAMP_COMPACT_AT;
        self.max_stamp_s = f64::NEG_INFINITY;
        self.ring_live_size = 0;
        self.overflow.clear();
        self.overflow_bbox = EMPTY_OV_BBOX;
    }

    #[cfg(test)]
    pub(super) fn overflow_len(&self) -> usize {
        self.overflow.len()
    }

    #[cfg(test)]
    pub(super) fn oldest_alive_id(&self) -> usize {
        self.oldest_alive
    }

    #[inline]
    fn advance_oldest_alive(&mut self) {
        let len = self.stamp_alive.len();
        while self.oldest_alive < len && !self.stamp_alive[self.oldest_alive] {
            self.oldest_alive += 1;
        }
    }

    #[inline]
    fn note_stamp_freed(&mut self) {
        if self.next_compact_at == usize::MAX {
            self.next_compact_at = u16::MAX as usize;
        }
    }

    #[inline]
    pub(super) fn size(&self) -> usize {
        self.ring_live_size + self.overflow.len()
    }

    #[inline(always)]
    fn ring_index(&self, x: i32, y: i32, z: i32) -> Option<usize> {
        if !self.initialized {
            return None;
        }
        let lx = (x as i64) - (self.origin[0] as i64);
        let ly = (y as i64) - (self.origin[1] as i64);
        let lz = (z as i64) - (self.origin[2] as i64);
        if (lx as u64) >= (self.sx as u64)
            || (ly as u64) >= (self.sy as u64)
            || (lz as u64) >= (self.sz as u64)
        {
            return None;
        }
        let px = ring_wrap_add(self.ring_off[0], lx as usize, self.sx);
        let py = ring_wrap_add(self.ring_off[1], ly as usize, self.sy);
        let pz = ring_wrap_add(self.ring_off[2], lz as usize, self.sz);
        Some(pz * self.plane_xy + py * self.sx + px)
    }

    fn alloc_stamp_id(&mut self, stamp_s: f64) -> Option<u16> {
        // Fast path: match the most recent alive frame stamp or skip scan on strictly increasing stamps.
        let start = self.oldest_alive.max(1);
        if self.stamps.len() > start {
            let last = self.stamps.len() - 1;
            if self.stamp_alive[last] && same_frame(self.stamps[last], stamp_s) {
                return Some(last as u16);
            }
            if stamp_s <= self.max_stamp_s + 1e-9 {
                for id in (start..last).rev() {
                    if self.stamp_alive[id] && same_frame(self.stamps[id], stamp_s) {
                        return Some(id as u16);
                    }
                }
            }
        }
        if self.stamps.len() >= self.next_compact_at {
            self.compact_stamps();
            if self.stamps.len() >= u16::MAX as usize {
                self.next_compact_at = usize::MAX;
                return None;
            }
            self.next_compact_at = if self.stamps.len() <= FREE_STAMP_COMPACT_AT / 2 {
                FREE_STAMP_COMPACT_AT
            } else {
                (self.stamps.len() + FREE_STAMP_COMPACT_AT).min(u16::MAX as usize)
            };
        }
        if self.stamps.len() >= u16::MAX as usize {
            return None;
        }
        let id = self.stamps.len() as u16;
        self.stamps.push(stamp_s);
        self.stamp_alive.push(true);
        self.stamp_counts.push(0);
        if stamp_s > self.max_stamp_s {
            self.max_stamp_s = stamp_s;
        }
        Some(id)
    }

    fn compact_stamps(&mut self) {
        let mut remap = vec![0u16; self.stamps.len()];
        let mut new_stamps = vec![-1.0];
        let mut new_alive = vec![false];
        let mut new_counts = vec![0usize];
        let mut max_s = f64::NEG_INFINITY;
        for id in self.oldest_alive.max(1)..self.stamps.len() {
            if self.stamp_alive[id] && self.stamp_counts[id] > 0 {
                let nid = new_stamps.len() as u16;
                remap[id] = nid;
                let s = self.stamps[id];
                if s > max_s {
                    max_s = s;
                }
                new_stamps.push(s);
                new_alive.push(true);
                new_counts.push(self.stamp_counts[id]);
            }
        }
        for cell in &mut self.cells {
            let raw = *cell;
            if raw == 0 {
                continue;
            }
            let nid = remap[(raw & 0xFFFF) as usize];
            *cell = if nid == 0 {
                0
            } else {
                (raw & 0xFFFF_0000) | (nid as u32)
            };
        }
        self.stamps = new_stamps;
        self.stamp_alive = new_alive;
        self.stamp_counts = new_counts;
        self.oldest_alive = 1;
        self.max_stamp_s = max_s;
    }

    fn evict_cell_to_overflow(&mut self, p: usize, key: VoxelKey) {
        let raw = self.cells[p];
        if raw == 0 {
            return;
        }
        self.cells[p] = 0;
        let id = (raw & 0xFFFF) as usize;
        if self.stamp_alive[id] {
            self.stamp_counts[id] -= 1;
            if self.stamp_counts[id] == 0 {
                self.note_stamp_freed();
            }
            self.ring_live_size -= 1;
            self.insert_overflow(
                key,
                FreeCell {
                    last_free_s: self.stamps[id],
                    free_frames: raw >> 16,
                },
            );
        }
    }

    fn evict_box_to_overflow(
        &mut self,
        lx0: usize,
        lx1: usize,
        ly0: usize,
        ly1: usize,
        lz0: usize,
        lz1: usize,
    ) {
        for lz in lz0..lz1 {
            let pz = ring_wrap_add(self.ring_off[2], lz, self.sz);
            let z_base = pz * self.plane_xy;
            let gz = self.origin[2] + lz as i32;
            for ly in ly0..ly1 {
                let py = ring_wrap_add(self.ring_off[1], ly, self.sy);
                let row = z_base + py * self.sx;
                let gy = self.origin[1] + ly as i32;
                for lx in lx0..lx1 {
                    let px = ring_wrap_add(self.ring_off[0], lx, self.sx);
                    let p = row + px;
                    if self.cells[p] != 0 {
                        self.evict_cell_to_overflow(
                            p,
                            VoxelKey {
                                x: self.origin[0] + lx as i32,
                                y: gy,
                                z: gz,
                            },
                        );
                    }
                }
            }
        }
    }

    fn evict_all_to_overflow(&mut self) {
        if !self.initialized {
            return;
        }
        if self.ring_live_size > 0 {
            self.evict_box_to_overflow(0, self.sx, 0, self.sy, 0, self.sz);
        } else {
            self.cells.fill(0);
        }
    }

    /// Ensure the 3D free ring covers the active ray-clearing window around `center`.
    pub(super) fn prepare_ring(&mut self, center: VoxelKey, cap_xy: i32, cap_z: i32) {
        let want_xy = ((cap_xy * 2 + 16) as usize).clamp(32, 176);
        let want_z = ((cap_z * 2 + 8) as usize).clamp(16, 64);
        // Asymmetric Z bias: [-16, +47] at want_z=64 ([-1.28 m, +3.76 m] at 8 cm)
        // matches Mid-360 -7/+52 deg upward FoV without increasing ring memory.
        let z_below = (want_z as i32 / 4).min(16);
        let target_origin = [
            center.x - (want_xy as i32) / 2,
            center.y - (want_xy as i32) / 2,
            center.z - z_below,
        ];
        if !self.initialized || self.sx != want_xy || self.sy != want_xy || self.sz != want_z {
            self.evict_all_to_overflow();
            self.sx = want_xy;
            self.sy = want_xy;
            self.sz = want_z;
            self.plane_xy = want_xy * want_xy;
            let total = self.plane_xy * want_z;
            self.cells.clear();
            self.cells.resize(total, 0);
            self.origin = target_origin;
            self.ring_off = [0, 0, 0];
            self.initialized = true;
            return;
        }
        let dx = target_origin[0] - self.origin[0];
        let dy = target_origin[1] - self.origin[1];
        let dz = target_origin[2] - self.origin[2];
        if dx.abs() < 6 && dy.abs() < 6 && dz.abs() < 4 {
            return;
        }
        if (dx.unsigned_abs() as usize) >= self.sx
            || (dy.unsigned_abs() as usize) >= self.sy
            || (dz.unsigned_abs() as usize) >= self.sz
        {
            self.evict_all_to_overflow();
            self.origin = target_origin;
            self.ring_off = [0, 0, 0];
            return;
        }
        if dx != 0 {
            let count = dx.unsigned_abs() as usize;
            let (e0, e1) = if dx > 0 { (0, count) } else { (self.sx - count, self.sx) };
            self.evict_box_to_overflow(e0, e1, 0, self.sy, 0, self.sz);
            self.origin[0] += dx;
            self.ring_off[0] =
                ((self.ring_off[0] as isize + dx as isize).rem_euclid(self.sx as isize)) as usize;
        }
        if dy != 0 {
            let count = dy.unsigned_abs() as usize;
            let (e0, e1) = if dy > 0 { (0, count) } else { (self.sy - count, self.sy) };
            self.evict_box_to_overflow(0, self.sx, e0, e1, 0, self.sz);
            self.origin[1] += dy;
            self.ring_off[1] =
                ((self.ring_off[1] as isize + dy as isize).rem_euclid(self.sy as isize)) as usize;
        }
        if dz != 0 {
            let count = dz.unsigned_abs() as usize;
            let (e0, e1) = if dz > 0 { (0, count) } else { (self.sz - count, self.sz) };
            self.evict_box_to_overflow(0, self.sx, 0, self.sy, e0, e1);
            self.origin[2] += dz;
            self.ring_off[2] =
                ((self.ring_off[2] as isize + dz as isize).rem_euclid(self.sz as isize)) as usize;
        }
    }

    #[inline(always)]
    pub(super) fn begin_frame_stamp(&mut self, stamp_s: f64) -> Option<u16> {
        self.alloc_stamp_id(stamp_s)
    }

    /// Fast bulk row marking for all set bits in a 64-bit word `w_pure` guaranteed absent
    /// from `hit_cells`, writing sequentially into the 3D ring with zero hashing.
    #[inline(always)]
    pub(super) fn mark_free_row_word(
        &mut self,
        gx_base: i32,
        gy: i32,
        gz: i32,
        mut w_pure: u64,
        stamp_id: Option<u16>,
        stamp_s: f64,
    ) {
        let Some(stamp_id) = stamp_id else {
            while w_pure != 0 {
                let tz = w_pure.trailing_zeros() as usize;
                w_pure &= w_pure - 1;
                let key = VoxelKey {
                    x: gx_base + tz as i32,
                    y: gy,
                    z: gz,
                };
                if let Some(p) = self.ring_index(key.x, key.y, key.z) {
                    self.evict_cell_to_overflow(p, key);
                }
                self.mark_overflow(key, stamp_s);
            }
            return;
        };
        if self.initialized {
            let ly = (gy as i64) - (self.origin[1] as i64);
            let lz = (gz as i64) - (self.origin[2] as i64);
            if (ly as u64) < (self.sy as u64) && (lz as u64) < (self.sz as u64) {
                let lx_min = (gx_base as i64) - (self.origin[0] as i64);
                let sx = self.sx;
                let rx = self.ring_off[0];
                let py = ring_wrap_add(self.ring_off[1], ly as usize, self.sy);
                let pz = ring_wrap_add(self.ring_off[2], lz as usize, self.sz);
                let row_base = pz * self.plane_xy + py * sx;
                let sid_u32 = stamp_id as u32;
                let sid_usize = stamp_id as usize;
                let has_overflow = self.overflow_may_hit_row(gx_base, gx_base + 63, gy, gz);
                let mut added_count = 0usize;
                let mut new_live = 0usize;
                let mut any_zero = false;

                if lx_min >= 0 && (lx_min as usize) + 64 <= sx && !has_overflow {
                    let lx0 = lx_min as usize;
                    let no_wrap = rx + lx0 + 64 <= sx;
                    let flat_base = row_base + rx + lx0;
                    let mut spilled: Option<(usize, u32)> = None;
                    {
                        let cells = self.cells.as_mut_slice();
                        let alive = self.stamp_alive.as_slice();
                        let counts = self.stamp_counts.as_mut_slice();
                        while w_pure != 0 {
                            let tz = w_pure.trailing_zeros() as usize;
                            w_pure &= w_pure - 1;
                            let p = if no_wrap {
                                flat_base + tz
                            } else {
                                row_base + ring_wrap_add(rx, lx0 + tz, sx)
                            };
                            let raw = cells[p];
                            let old_id = (raw & 0xFFFF) as usize;
                            if old_id == sid_usize {
                                continue;
                            }
                            if old_id == 0 || !alive[old_id] {
                                cells[p] = (1u32 << 16) | sid_u32;
                                added_count += 1;
                                new_live += 1;
                            } else {
                                let frames = raw >> 16;
                                counts[old_id] -= 1;
                                if counts[old_id] == 0 {
                                    any_zero = true;
                                }
                                if frames < FREE_RING_MAX_FRAMES {
                                    cells[p] = ((frames + 1) << 16) | sid_u32;
                                    added_count += 1;
                                } else {
                                    cells[p] = 0;
                                    spilled = Some((tz, frames + 1));
                                    break;
                                }
                            }
                        }
                    }
                    self.stamp_counts[sid_usize] += added_count;
                    self.ring_live_size += new_live;
                    if any_zero {
                        self.note_stamp_freed();
                    }
                    if let Some((tz, next_frames)) = spilled {
                        self.ring_live_size -= 1;
                        self.insert_overflow(
                            VoxelKey {
                                x: gx_base + tz as i32,
                                y: gy,
                                z: gz,
                            },
                            FreeCell {
                                last_free_s: stamp_s,
                                free_frames: next_frames.min(1_000_000),
                            },
                        );
                        if w_pure != 0 {
                            self.mark_free_row_word(
                                gx_base,
                                gy,
                                gz,
                                w_pure,
                                Some(stamp_id),
                                stamp_s,
                            );
                        }
                    }
                    return;
                }

                // General word path (straddling ring X edge or overlapping overflow bbox).
                while w_pure != 0 {
                    let tz = w_pure.trailing_zeros() as usize;
                    w_pure &= w_pure - 1;
                    let gx = gx_base + tz as i32;
                    let lx = lx_min + tz as i64;
                    if (lx as u64) < (sx as u64) {
                        let p = row_base + ring_wrap_add(rx, lx as usize, sx);
                        self.mark_ring_cell(p, VoxelKey { x: gx, y: gy, z: gz }, stamp_id, stamp_s);
                    } else {
                        self.mark_overflow(VoxelKey { x: gx, y: gy, z: gz }, stamp_s);
                    }
                }
                return;
            }
        }
        while w_pure != 0 {
            let tz = w_pure.trailing_zeros() as usize;
            w_pure &= w_pure - 1;
            self.mark_overflow(
                VoxelKey {
                    x: gx_base + tz as i32,
                    y: gy,
                    z: gz,
                },
                stamp_s,
            );
        }
    }

    #[inline(always)]
    fn mark_ring_cell(&mut self, p: usize, key: VoxelKey, stamp_id: u16, stamp_s: f64) {
        let sid_u32 = stamp_id as u32;
        let sid_usize = stamp_id as usize;
        let raw = self.cells[p];
        let old_id = (raw & 0xFFFF) as usize;
        if old_id == sid_usize {
            return;
        }
        if old_id == 0 || !self.stamp_alive[old_id] {
            if self.overflow_may_contain(key) {
                if let Some(prev) = self.overflow.remove(&key) {
                    if self.overflow.is_empty() {
                        self.overflow_bbox = EMPTY_OV_BBOX;
                    }
                    let next_frames = if same_frame(prev.last_free_s, stamp_s) {
                        prev.free_frames
                    } else {
                        (prev.free_frames + 1).min(1_000_000)
                    };
                    if next_frames <= FREE_RING_MAX_FRAMES {
                        self.cells[p] = (next_frames << 16) | sid_u32;
                        self.stamp_counts[sid_usize] += 1;
                        self.ring_live_size += 1;
                    } else {
                        self.insert_overflow(
                            key,
                            FreeCell {
                                last_free_s: stamp_s,
                                free_frames: next_frames,
                            },
                        );
                    }
                    return;
                }
            }
            self.cells[p] = (1u32 << 16) | sid_u32;
            self.stamp_counts[sid_usize] += 1;
            self.ring_live_size += 1;
        } else {
            let frames = raw >> 16;
            self.stamp_counts[old_id] -= 1;
            if self.stamp_counts[old_id] == 0 {
                self.note_stamp_freed();
            }
            if frames < FREE_RING_MAX_FRAMES {
                self.cells[p] = ((frames + 1) << 16) | sid_u32;
                self.stamp_counts[sid_usize] += 1;
            } else {
                self.cells[p] = 0;
                self.ring_live_size -= 1;
                self.insert_overflow(
                    key,
                    FreeCell {
                        last_free_s: stamp_s,
                        free_frames: (frames + 1).min(1_000_000),
                    },
                );
            }
        }
    }

    #[inline]
    fn mark_overflow(&mut self, key: VoxelKey, stamp_s: f64) {
        use std::collections::hash_map::Entry;
        match self.overflow.entry(key) {
            Entry::Occupied(mut e) => {
                let c = e.get_mut();
                if !same_frame(c.last_free_s, stamp_s) {
                    c.free_frames = (c.free_frames + 1).min(1_000_000);
                }
                c.last_free_s = stamp_s;
            }
            Entry::Vacant(e) => {
                e.insert(FreeCell {
                    last_free_s: stamp_s,
                    free_frames: 1,
                });
                expand_bbox(&mut self.overflow_bbox, key);
            }
        }
    }

    #[inline]
    pub(super) fn find(&self, key: VoxelKey) -> Option<FreeCell> {
        if let Some(p) = self.ring_index(key.x, key.y, key.z) {
            let raw = self.cells[p];
            if raw != 0 {
                let id = (raw & 0xFFFF) as usize;
                if self.stamp_alive[id] {
                    return Some(FreeCell {
                        last_free_s: self.stamps[id],
                        free_frames: raw >> 16,
                    });
                }
            }
        }
        if self.overflow_may_contain(key) {
            return self.overflow.get(&key).copied();
        }
        None
    }

    pub(super) fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        if let Some(p) = self.ring_index(key.x, key.y, key.z) {
            if let Some(sid) = self.alloc_stamp_id(stamp_s) {
                self.mark_ring_cell(p, key, sid, stamp_s);
                return;
            }
            self.evict_cell_to_overflow(p, key);
        }
        self.mark_overflow(key, stamp_s);
    }

    #[inline]
    pub(super) fn take_if_present(&mut self, key: VoxelKey) -> Option<FreeCell> {
        if let Some(p) = self.ring_index(key.x, key.y, key.z) {
            let raw = self.cells[p];
            if raw != 0 {
                self.cells[p] = 0;
                let id = (raw & 0xFFFF) as usize;
                if self.stamp_alive[id] {
                    self.stamp_counts[id] -= 1;
                    if self.stamp_counts[id] == 0 {
                        self.note_stamp_freed();
                    }
                    self.ring_live_size -= 1;
                    return Some(FreeCell {
                        last_free_s: self.stamps[id],
                        free_frames: raw >> 16,
                    });
                }
            }
        }
        if self.overflow_may_contain(key) {
            let res = self.overflow.remove(&key);
            if self.overflow.is_empty() {
                self.overflow_bbox = EMPTY_OV_BBOX;
            }
            return res;
        }
        None
    }

    pub(super) fn prune(&mut self, now_s: f64, decay_s: f64) {
        if decay_s <= 0.0 {
            return;
        }
        let mut any_expired = false;
        for id in self.oldest_alive.max(1)..self.stamps.len() {
            if self.stamp_alive[id]
                && self.stamps[id] >= 0.0
                && now_s - self.stamps[id] > decay_s
            {
                self.stamp_alive[id] = false;
                self.ring_live_size -= self.stamp_counts[id];
                self.stamp_counts[id] = 0;
                any_expired = true;
            }
        }
        if any_expired {
            self.note_stamp_freed();
            self.advance_oldest_alive();
        }
        if !self.overflow.is_empty() {
            let mut b = EMPTY_OV_BBOX;
            self.overflow.retain(|k, c| {
                if c.last_free_s >= 0.0 && now_s - c.last_free_s > decay_s {
                    false
                } else {
                    expand_bbox(&mut b, *k);
                    true
                }
            });
            self.overflow_bbox = b;
        }
    }
}

#[derive(Clone, Default)]
pub(super) struct LocalBitGrid3D {
    pub(super) x0: i32,
    pub(super) y0: i32,
    pub(super) z0: i32,
    pub(super) sx: i32,
    pub(super) sy: i32,
    pub(super) sz: i32,
    pub(super) row_words: usize,
    pub(super) stride_y: usize,
    pub(super) stride_z: usize,
    pub(super) words: Vec<u64>,
}

impl LocalBitGrid3D {
    pub(super) fn clear(&mut self) {
        self.sx = 0;
        self.sy = 0;
        self.sz = 0;
        self.row_words = 0;
        self.stride_y = 0;
        self.stride_z = 0;
        self.words.clear();
    }

    pub(super) fn reset(
        &mut self,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
        min_z: i32,
        max_z: i32,
    ) {
        self.x0 = min_x;
        self.y0 = min_y;
        self.z0 = min_z;
        self.sx = if max_x >= min_x { max_x - min_x + 1 } else { 0 };
        self.sy = if max_y >= min_y { max_y - min_y + 1 } else { 0 };
        self.sz = if max_z >= min_z { max_z - min_z + 1 } else { 0 };
        // Pad each X row to a 64-bit word boundary so row/plane iteration has zero divisions
        // and +/-1 X stamps never bleed into adjacent Y rows.
        self.row_words = ((self.sx as usize) + 63) >> 6;
        self.stride_y = self.row_words << 6;
        self.stride_z = self.stride_y * (self.sy as usize);
        let needed_words = self.row_words * (self.sy as usize) * (self.sz as usize);
        self.words.clear();
        self.words.resize(needed_words + 1, 0);
    }

    #[inline(always)]
    pub(super) fn contains(&self, x: i32, y: i32, z: i32) -> bool {
        ((x as i64 - self.x0 as i64) as u64) < (self.sx as u64)
            && ((y as i64 - self.y0 as i64) as u64) < (self.sy as u64)
            && ((z as i64 - self.z0 as i64) as u64) < (self.sz as u64)
    }

    #[inline(always)]
    pub(super) fn bit_index(&self, x: i32, y: i32, z: i32) -> usize {
        ((z - self.z0) as usize) * self.stride_z
            + ((y - self.y0) as usize) * self.stride_y
            + ((x - self.x0) as usize)
    }

    #[inline(always)]
    pub(super) fn set(&mut self, idx: usize) {
        self.words[idx >> 6] |= 1u64 << (idx & 63);
    }

    #[inline(always)]
    pub(super) fn clear_bit(&mut self, idx: usize) {
        self.words[idx >> 6] &= !(1u64 << (idx & 63));
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct DenseSlot {
    pub(super) gen: u32,
    pub(super) idx: u32,
    pub(super) height: f32,
}

/// Generation-stamped flat 3D index grid: O(1) zero-memset clear and direct
/// array indexing for bounded local inflation/coarsening without hash probes.
#[derive(Clone, Default)]
pub(super) struct DenseIndexGrid3D {
    pub(super) slots: Vec<DenseSlot>,
    pub(super) gen: u32,
}

impl DenseIndexGrid3D {
    pub(super) fn prepare(&mut self, total_cells: usize) -> u32 {
        if self.slots.len() < total_cells {
            self.slots.resize(total_cells, DenseSlot::default());
        }
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.slots {
                s.gen = 0;
            }
            self.gen = 1;
        }
        self.gen
    }

    pub(super) fn clear(&mut self) {
        self.slots.clear();
        self.gen = 0;
    }
}

