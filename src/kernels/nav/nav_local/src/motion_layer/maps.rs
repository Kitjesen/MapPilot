//! Packed 3x21-bit sparse voxel maps, free-space cache, and 3D local bit-grid.

use std::collections::{HashMap, HashSet};

use super::same_frame;

pub(super) const PACKED_MIN: i32 = -(1 << 20);
pub(super) const PACKED_MAX: i32 = (1 << 20) - 1;
pub(super) const PACKED_BIAS: i64 = 1 << 20;
pub(super) const PACKED_MASK21: u64 = (1u64 << 21) - 1;
pub(super) const EMPTY_PACKED_KEY: u64 = !0u64;
pub(super) const TOMBSTONE_PACKED_KEY: u64 = !1u64;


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

#[inline]
pub(super) fn hash_packed_key(mut key: u64) -> usize {
    key ^= key >> 30;
    key = key.wrapping_mul(0xbf58476d1ce4e5b9);
    key ^= key >> 27;
    key = key.wrapping_mul(0x94d049bb133111eb);
    key ^= key >> 31;
    key as usize
}


#[derive(Clone, Copy, Default)]
pub(super) struct MapSlot {
    key: u64,
    index: u32,
    gen: u32,
}

#[derive(Clone)]
pub(super) struct FlatEntry<V: Clone> {
    pub(super) packed: u64,
    pub(super) value: V,
}

#[derive(Clone)]
pub(super) struct FlatVoxelMap<V: Clone> {
    pub(super) entries: Vec<FlatEntry<V>>,
    pub(super) slots: Vec<MapSlot>,
    pub(super) gen: u32,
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
                for slot in &mut self.slots {
                    slot.gen = 0;
                }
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
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = self.slots[idx];
            if slot.gen != self.gen {
                return None;
            }
            if slot.key == packed {
                return Some(&self.entries[slot.index as usize].value);
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline]
    pub(super) fn find_packed_mut(&mut self, packed: u64) -> Option<&mut V> {
        if self.slots.is_empty() {
            return None;
        }
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = self.slots[idx];
            if slot.gen != self.gen {
                return None;
            }
            if slot.key == packed {
                return Some(&mut self.entries[slot.index as usize].value);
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
    pub(super) fn emplace_packed(&mut self, packed: u64, value: V) -> (&mut V, bool) {
        let (idx, inserted) = self.emplace_packed_index(packed, value);
        (&mut self.entries[idx as usize].value, inserted)
    }

    #[inline]
    pub(super) fn emplace_packed_index(&mut self, packed: u64, value: V) -> (u32, bool) {
        if self.slots.is_empty() {
            self.rehash(64);
        } else if (self.entries.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = self.slots[idx];
            if slot.gen != self.gen {
                let entry_idx = self.entries.len() as u32;
                self.entries.push(FlatEntry { packed, value });
                self.slots[idx] = MapSlot {
                    key: packed,
                    index: entry_idx,
                    gen: self.gen,
                };
                return (entry_idx, true);
            }
            if slot.key == packed {
                return (slot.index, false);
            }
            idx = (idx + 1) & mask;
        }
    }

    pub(super) fn erase_if<F: FnMut(&V) -> bool>(&mut self, mut pred: F) -> bool {
        let old_len = self.entries.len();
        self.entries.retain(|e| !pred(&e.value));
        let compacted = self.entries.len() != old_len;
        if compacted && !self.slots.is_empty() {
            let target = if self.slots.len() > 1024 && self.entries.len() * 8 < self.slots.len() {
                Self::required_capacity(self.entries.len()).max(64)
            } else {
                self.slots.len()
            };
            self.rehash(target);
        }
        if !self.overflow.is_empty() {
            self.overflow.retain(|_, v| !pred(v));
        }
        compacted
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
        if new_cap == self.slots.len() {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                for slot in &mut self.slots {
                    slot.gen = 0;
                }
                self.gen = 1;
            }
        } else {
            self.slots.clear();
            self.slots.resize(new_cap, MapSlot::default());
            self.gen = 1;
        }
        let mask = self.slots.len() - 1;
        let gen = self.gen;
        for (i, entry) in self.entries.iter().enumerate() {
            let mut idx = hash_packed_key(entry.packed) & mask;
            while self.slots[idx].gen == gen {
                idx = (idx + 1) & mask;
            }
            self.slots[idx] = MapSlot {
                key: entry.packed,
                index: i as u32,
                gen,
            };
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

#[derive(Clone, Copy)]
pub(super) struct FreeSlot {
    key: u64,
    cell: FreeCell,
}

impl Default for FreeSlot {
    fn default() -> Self {
        Self {
            key: EMPTY_PACKED_KEY,
            cell: FreeCell::default(),
        }
    }
}

#[derive(Clone, Default)]
pub(super) struct FreeVoxelMap {
    pub(super) slots: Vec<FreeSlot>,
    pub(super) size: usize,
    pub(super) tombstones: usize,
    pub(super) overflow: HashMap<VoxelKey, FreeCell>,
}

impl FreeVoxelMap {
    pub(super) fn clear(&mut self) {
        self.slots.clear();
        self.size = 0;
        self.tombstones = 0;
        self.overflow.clear();
    }

    #[inline]
    pub(super) fn size(&self) -> usize {
        self.size + self.overflow.len()
    }

    #[inline]
    pub(super) fn find(&self, key: VoxelKey) -> Option<&FreeCell> {
        if !can_pack_key(key) {
            return self.overflow.get(&key);
        }
        if self.slots.is_empty() || self.size == 0 {
            return None;
        }
        let packed = pack_key(key);
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = &self.slots[idx];
            if slot.key == EMPTY_PACKED_KEY {
                return None;
            }
            if slot.key == packed {
                return Some(&slot.cell);
            }
            idx = (idx + 1) & mask;
        }
    }

    pub(super) fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        if !can_pack_key(key) {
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
                }
            }
            return;
        }
        self.mark_free_packed(pack_key(key), stamp_s);
    }

    #[inline]
    pub(super) fn mark_free_packed(&mut self, packed: u64, stamp_s: f64) {
        if self.slots.is_empty() {
            self.rehash(256);
        } else if (self.size + self.tombstones + 1) * 10 >= self.slots.len() * 6 {
            let next_cap = if (self.size + 1) * 10 >= self.slots.len() * 5 {
                self.slots.len() * 2
            } else {
                self.slots.len()
            };
            self.rehash(next_cap);
        }
        let len = self.slots.len();
        let mask = len - 1;
        let mut idx = hash_packed_key(packed) & mask;
        let mut first_tombstone = len;
        loop {
            let sk = self.slots[idx].key;
            if sk == EMPTY_PACKED_KEY {
                let dst = if first_tombstone < len {
                    self.tombstones -= 1;
                    first_tombstone
                } else {
                    idx
                };
                self.slots[dst] = FreeSlot {
                    key: packed,
                    cell: FreeCell {
                        last_free_s: stamp_s,
                        free_frames: 1,
                    },
                };
                self.size += 1;
                return;
            }
            if sk == packed {
                let cell = &mut self.slots[idx].cell;
                if !same_frame(cell.last_free_s, stamp_s) {
                    cell.free_frames = (cell.free_frames + 1).min(1_000_000);
                }
                cell.last_free_s = stamp_s;
                return;
            }
            if sk == TOMBSTONE_PACKED_KEY && first_tombstone == len {
                first_tombstone = idx;
            }
            idx = (idx + 1) & mask;
        }
    }

    pub(super) fn take_if_present(&mut self, key: VoxelKey) -> Option<FreeCell> {
        if !can_pack_key(key) {
            return self.overflow.remove(&key);
        }
        self.take_if_present_packed(pack_key(key))
    }

    #[inline]
    pub(super) fn take_if_present_packed(&mut self, packed: u64) -> Option<FreeCell> {
        if self.slots.is_empty() || self.size == 0 {
            return None;
        }
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let sk = self.slots[idx].key;
            if sk == EMPTY_PACKED_KEY {
                return None;
            }
            if sk == packed {
                let out = self.slots[idx].cell;
                self.slots[idx].key = TOMBSTONE_PACKED_KEY;
                self.size -= 1;
                self.tombstones += 1;
                return Some(out);
            }
            idx = (idx + 1) & mask;
        }
    }

    pub(super) fn prune(&mut self, now_s: f64, decay_s: f64) {
        if decay_s <= 0.0 {
            return;
        }
        for slot in &mut self.slots {
            if slot.key < TOMBSTONE_PACKED_KEY
                && slot.cell.last_free_s >= 0.0
                && now_s - slot.cell.last_free_s > decay_s
            {
                slot.key = TOMBSTONE_PACKED_KEY;
                self.size -= 1;
                self.tombstones += 1;
            }
        }
        if !self.slots.is_empty() {
            if self.size == 0 && self.slots.len() > 1024 {
                self.slots.clear();
                self.tombstones = 0;
            } else if self.tombstones * 3 > self.slots.len()
                || (self.slots.len() > 2048 && self.size * 8 < self.slots.len())
            {
                let mut target = 256usize;
                let min_cap = self.size.saturating_mul(10) / 5 + 2;
                let max_shiftable = usize::MAX >> 1;
                while target < min_cap && target <= max_shiftable {
                    target <<= 1;
                }
                self.rehash(target);
            }
        }
        if !self.overflow.is_empty() {
            self.overflow
                .retain(|_, c| !(c.last_free_s >= 0.0 && now_s - c.last_free_s > decay_s));
        }
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
        let mut next = vec![FreeSlot::default(); new_cap];
        let mask = new_cap - 1;
        for slot in &self.slots {
            if slot.key >= TOMBSTONE_PACKED_KEY {
                continue;
            }
            let mut idx = hash_packed_key(slot.key) & mask;
            while next[idx].key != EMPTY_PACKED_KEY {
                idx = (idx + 1) & mask;
            }
            next[idx] = *slot;
        }
        self.slots = next;
        self.tombstones = 0;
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
    pub(super) stride_y: usize,
    pub(super) stride_z: usize,
    pub(super) words: Vec<u64>,
}

impl LocalBitGrid3D {
    pub(super) fn clear(&mut self) {
        self.sx = 0;
        self.sy = 0;
        self.sz = 0;
        self.stride_y = 0;
        self.stride_z = 0;
        self.words.clear();
    }

    pub(super) fn reset(&mut self, min_x: i32, max_x: i32, min_y: i32, max_y: i32, min_z: i32, max_z: i32) {
        self.x0 = min_x;
        self.y0 = min_y;
        self.z0 = min_z;
        self.sx = if max_x >= min_x { max_x - min_x + 1 } else { 0 };
        self.sy = if max_y >= min_y { max_y - min_y + 1 } else { 0 };
        self.sz = if max_z >= min_z { max_z - min_z + 1 } else { 0 };
        self.stride_y = self.sx as usize;
        self.stride_z = self.stride_y * (self.sy as usize);
        let total_bits = self.stride_z * (self.sz as usize);
        let needed_words = total_bits.div_ceil(64);
        self.words.clear();
        self.words.resize(needed_words, 0);
    }

    #[inline]
    pub(super) fn contains(&self, x: i32, y: i32, z: i32) -> bool {
        ((x as i64 - self.x0 as i64) as u64) < (self.sx as u64)
            && ((y as i64 - self.y0 as i64) as u64) < (self.sy as u64)
            && ((z as i64 - self.z0 as i64) as u64) < (self.sz as u64)
    }

    #[inline]
    pub(super) fn bit_index(&self, x: i32, y: i32, z: i32) -> usize {
        ((z - self.z0) as usize) * self.stride_z
            + ((y - self.y0) as usize) * self.stride_y
            + ((x - self.x0) as usize)
    }

    #[inline]
    pub(super) fn set(&mut self, idx: usize) {
        self.words[idx >> 6] |= 1u64 << (idx & 63);
    }

    #[inline]
    pub(super) fn clear_bit(&mut self, idx: usize) {
        self.words[idx >> 6] &= !(1u64 << (idx & 63));
    }

    #[inline]
    pub(super) fn set_range(&mut self, begin: usize, end: usize) {
        let w0 = begin >> 6;
        let w1 = (end - 1) >> 6;
        let head = (!0u64) << (begin & 63);
        let rem = (end & 63) as u32;
        let tail = if rem == 0 {
            !0u64
        } else {
            (1u64 << rem) - 1
        };
        if w0 == w1 {
            self.words[w0] |= head & tail;
            return;
        }
        self.words[w0] |= head;
        for w in (w0 + 1)..w1 {
            self.words[w] = !0u64;
        }
        self.words[w1] |= tail;
    }

    #[inline]
    pub(super) fn extract_small(&self, bit_idx: usize, count: u32) -> u32 {
        let w = bit_idx >> 6;
        let shift = (bit_idx & 63) as u32;
        let mut val = self.words[w] >> shift;
        if shift + count > 64 && w + 1 < self.words.len() {
            val |= self.words[w + 1] << (64 - shift);
        }
        (val & ((1u64 << count) - 1)) as u32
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

