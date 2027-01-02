//! Packed 3x21-bit sparse voxel maps, free-space ring, and 3D local bit-grid.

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
    (PACKED_MIN..=PACKED_MAX).contains(&key.x)
        && (PACKED_MIN..=PACKED_MAX).contains(&key.y)
        && (PACKED_MIN..=PACKED_MAX).contains(&key.z)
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
    let h = (key ^ (key >> 27)).wrapping_mul(0x9e3779b97f4a7c15);
    h ^ (h >> 32)
}

// 8-byte slot: [63..48] 16-bit gen (0 = empty) | [47..26] 22-bit hash tag | [25..0] 26-bit index.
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
}

impl<V: Clone> Default for FlatVoxelMap<V> {
    fn default() -> Self {
        Self {
            entries: Vec::new(),
            slots: Vec::new(),
            gen: 1,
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
        if !self.slots.is_empty() {
            self.gen = self.gen.wrapping_add(1);
            if self.gen == 0 {
                self.slots.fill(0);
                self.gen = 1;
            }
        }
    }

    #[inline(always)]
    fn find_entry_index_hashed(&self, packed: u64, h: u64) -> Option<usize> {
        if self.slots.is_empty() {
            return None;
        }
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
                    return Some(ei);
                }
            }
            idx = (idx + 1) & mask;
        }
    }

    #[inline(always)]
    pub(super) fn find_packed_hashed(&self, packed: u64, h: u64) -> Option<&V> {
        self.find_entry_index_hashed(packed, h).map(|ei| &self.entries[ei].value)
    }

    #[inline(always)]
    pub(super) fn find_packed_mut_hashed(&mut self, packed: u64, h: u64) -> Option<&mut V> {
        self.find_entry_index_hashed(packed, h).map(|ei| &mut self.entries[ei].value)
    }

    #[inline(always)]
    pub(super) fn emplace_packed_index_hashed<F: FnOnce() -> V>(
        &mut self,
        packed: u64,
        h: u64,
        make_val: F,
    ) -> (usize, bool) {
        if self.slots.is_empty() {
            self.rehash(64);
        } else if (self.entries.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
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

    pub(super) fn erase_if<F: FnMut(&V) -> bool>(&mut self, mut pred: F) {
        if self.entries.is_empty() {
            return;
        }
        if self.slots.is_empty() {
            self.entries.retain(|e| !pred(&e.value));
            return;
        }
        let mask = self.slots.len() - 1;
        let gen = self.gen;
        let gen_u64 = gen as u64;
        let max_inline = (self.entries.len() >> 3).max(8);
        let mut removed = 0usize;
        let mut i = 0usize;
        while i < self.entries.len() {
            if !pred(&self.entries[i].value) {
                i += 1;
                continue;
            }
            removed += 1;
            if removed > max_inline {
                self.entries.swap_remove(i);
                let mut j = i;
                while j < self.entries.len() {
                    if pred(&self.entries[j].value) {
                        self.entries.swap_remove(j);
                    } else {
                        j += 1;
                    }
                }
                let target = if self.slots.len() > 4096 && self.entries.len() * 10 < self.slots.len() {
                    Self::required_capacity(self.entries.len()).max(64)
                } else {
                    self.slots.len()
                };
                self.rehash(target);
                return;
            }
            // In-place O(1) linear-probing backshift deletion avoids full-shard rehashes.
            let packed = self.entries[i].packed;
            let h = hash_packed_key_u64(packed);
            let target_slot = slot_tag_gen(gen, h) | (i as u64);
            let mut s = (h as usize) & mask;
            while self.slots[s] != target_slot {
                debug_assert!((self.slots[s] >> SLOT_GEN_SHIFT) == gen_u64);
                s = (s + 1) & mask;
            }
            let mut hole = s;
            let mut cur = (hole + 1) & mask;
            loop {
                let cs = self.slots[cur];
                if (cs >> SLOT_GEN_SHIFT) != gen_u64 {
                    break;
                }
                let c_idx = (cs & SLOT_INDEX_MASK) as usize;
                let home = (hash_packed_key_u64(self.entries[c_idx].packed) as usize) & mask;
                if (hole.wrapping_sub(home) & mask) < (cur.wrapping_sub(home) & mask) {
                    self.slots[hole] = cs;
                    hole = cur;
                }
                cur = (cur + 1) & mask;
            }
            self.slots[hole] = 0;

            let last = self.entries.len() - 1;
            self.entries.swap_remove(i);
            if i < last {
                let mh = hash_packed_key_u64(self.entries[i].packed);
                let mtag = slot_tag_gen(gen, mh);
                let old_val = mtag | (last as u64);
                let new_val = mtag | (i as u64);
                let mut ms = (mh as usize) & mask;
                while self.slots[ms] != old_val {
                    debug_assert!((self.slots[ms] >> SLOT_GEN_SHIFT) == gen_u64);
                    ms = (ms + 1) & mask;
                }
                self.slots[ms] = new_val;
            }
        }
        if removed > 0 && self.slots.len() > 4096 && self.entries.len() * 10 < self.slots.len() {
            let target = Self::required_capacity(self.entries.len()).max(64);
            self.rehash(target);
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

pub(super) const HIT_SHARDS: usize = 16;

#[inline(always)]
pub(super) fn shard_from_hash(h: u64) -> usize {
    // Middle hash bits [35..32], independent of low bucket bits and high 22-bit slot tags.
    ((h >> 32) as usize) & (HIT_SHARDS - 1)
}

#[derive(Clone)]
pub(super) struct ShardedVoxelMap<V: Clone> {
    pub(super) shards: [FlatVoxelMap<V>; HIT_SHARDS],
}

impl<V: Clone> Default for ShardedVoxelMap<V> {
    fn default() -> Self {
        Self {
            shards: std::array::from_fn(|_| FlatVoxelMap::default()),
        }
    }
}

impl<V: Clone> ShardedVoxelMap<V> {
    pub(super) fn clear(&mut self) {
        for s in &mut self.shards {
            s.clear();
        }
    }

    #[cfg(test)]
    #[inline]
    pub(super) fn packed_len(&self) -> usize {
        self.shards.iter().map(|s| s.entries.len()).sum()
    }

    #[inline(always)]
    pub(super) fn find_packed(&self, packed: u64) -> Option<&V> {
        let h = hash_packed_key_u64(packed);
        self.shards[shard_from_hash(h)].find_packed_hashed(packed, h)
    }

    #[inline]
    pub(super) fn find(&self, key: VoxelKey) -> Option<&V> {
        can_pack_key(key).then(|| self.find_packed(pack_key(key))).flatten()
    }

    #[inline]
    pub(super) fn find_mut(&mut self, key: VoxelKey) -> Option<&mut V> {
        if !can_pack_key(key) {
            return None;
        }
        let packed = pack_key(key);
        let h = hash_packed_key_u64(packed);
        self.shards[shard_from_hash(h)].find_packed_mut_hashed(packed, h)
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct FreeCell {
    pub(super) last_free_s: f64,
    pub(super) free_frames: u32,
}

const FREE_STAMP_COMPACT_AT: usize = 4096;

/// Direct-indexed 3D rolling ring for local free-space tracking with O(1) timestamp pruning.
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
        }
    }
}

#[inline(always)]
fn ring_wrap_add(a: usize, b: usize, n: usize) -> usize {
    let s = a + b;
    if s >= n { s - n } else { s }
}

impl FreeVoxelMap {
    fn reset_stamps(&mut self) {
        self.stamps.clear();
        self.stamps.push(-1.0);
        self.stamp_alive.clear();
        self.stamp_alive.push(false);
        self.stamp_counts.clear();
        self.stamp_counts.push(0);
        self.oldest_alive = 1;
        self.next_compact_at = FREE_STAMP_COMPACT_AT;
        self.max_stamp_s = f64::NEG_INFINITY;
    }

    pub(super) fn clear(&mut self) {
        self.cells.fill(0);
        self.origin = [0, 0, 0];
        self.ring_off = [0, 0, 0];
        self.initialized = false;
        self.reset_stamps();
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
        let start = self.oldest_alive.max(1);
        if self.stamps.len() > start {
            let last = self.stamps.len() - 1;
            if self.stamp_alive[last] && super::same_frame(self.stamps[last], stamp_s) {
                return Some(last as u16);
            }
            if stamp_s <= self.max_stamp_s + 1e-9 {
                for id in (start..last).rev() {
                    if self.stamp_alive[id] && super::same_frame(self.stamps[id], stamp_s) {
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
            *cell = if nid == 0 { 0 } else { (raw & 0xFFFF_0000) | (nid as u32) };
        }
        self.stamps = new_stamps;
        self.stamp_alive = new_alive;
        self.stamp_counts = new_counts;
        self.oldest_alive = 1;
        self.max_stamp_s = max_s;
    }

    fn discard_box(
        &mut self,
        lx0: usize,
        lx1: usize,
        ly0: usize,
        ly1: usize,
        lz0: usize,
        lz1: usize,
    ) {
        let mut any_zero = false;
        for lz in lz0..lz1 {
            let pz = ring_wrap_add(self.ring_off[2], lz, self.sz);
            let z_base = pz * self.plane_xy;
            for ly in ly0..ly1 {
                let py = ring_wrap_add(self.ring_off[1], ly, self.sy);
                let row = z_base + py * self.sx;
                for lx in lx0..lx1 {
                    let p = row + ring_wrap_add(self.ring_off[0], lx, self.sx);
                    let raw = self.cells[p];
                    if raw != 0 {
                        self.cells[p] = 0;
                        let id = (raw & 0xFFFF) as usize;
                        if self.stamp_alive[id] {
                            self.stamp_counts[id] -= 1;
                            if self.stamp_counts[id] == 0 {
                                any_zero = true;
                            }
                        }
                    }
                }
            }
        }
        if any_zero {
            self.note_stamp_freed();
        }
    }

    /// Ensure the 3D free ring covers the active ray-clearing window around `center`.
    pub(super) fn prepare_ring(&mut self, center: VoxelKey, cap_xy: i32, cap_z: i32) {
        let want_xy = ((cap_xy * 2 + 16) as usize).clamp(32, 400);
        let wide_range = cap_xy > 88;
        let max_z = if wide_range { 80 } else { 64 };
        let want_z = ((cap_z * 2 + 8) as usize).clamp(16, max_z);
        let z_below = (want_z as i32 / 4).min(if wide_range { 24 } else { 16 });
        let target_origin = [
            center.x - (want_xy as i32) / 2,
            center.y - (want_xy as i32) / 2,
            center.z - z_below,
        ];
        if !self.initialized || self.sx != want_xy || self.sy != want_xy || self.sz != want_z {
            self.sx = want_xy;
            self.sy = want_xy;
            self.sz = want_z;
            self.plane_xy = want_xy * want_xy;
            self.cells.clear();
            self.cells.resize(self.plane_xy * want_z, 0);
            self.reset_stamps();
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
            self.cells.fill(0);
            self.reset_stamps();
            self.origin = target_origin;
            self.ring_off = [0, 0, 0];
            return;
        }
        let dims = [self.sx, self.sy, self.sz];
        for (axis, delta) in [dx, dy, dz].into_iter().enumerate() {
            if delta == 0 {
                continue;
            }
            let dim = dims[axis];
            let count = delta.unsigned_abs() as usize;
            let (e0, e1) = if delta > 0 { (0, count) } else { (dim - count, dim) };
            let (mut lo, mut hi) = ([0, 0, 0], dims);
            (lo[axis], hi[axis]) = (e0, e1);
            self.discard_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]);
            self.origin[axis] += delta;
            self.ring_off[axis] =
                ((self.ring_off[axis] as isize + delta as isize).rem_euclid(dim as isize)) as usize;
        }
    }

    #[inline(always)]
    pub(super) fn begin_frame_stamp(&mut self, stamp_s: f64) -> Option<u16> {
        self.alloc_stamp_id(stamp_s)
    }

    #[inline(always)]
    fn mark_ring_cell(&mut self, p: usize, stamp_id: u16) {
        let sid_u32 = stamp_id as u32;
        let sid_usize = stamp_id as usize;
        let raw = self.cells[p];
        let old_id = (raw & 0xFFFF) as usize;
        if old_id == sid_usize {
            return;
        }
        if old_id == 0 || !self.stamp_alive[old_id] {
            self.cells[p] = (1u32 << 16) | sid_u32;
            self.stamp_counts[sid_usize] += 1;
        } else {
            let frames = ((raw >> 16) + 1).min(u16::MAX as u32);
            self.stamp_counts[old_id] -= 1;
            if self.stamp_counts[old_id] == 0 {
                self.note_stamp_freed();
            }
            self.cells[p] = (frames << 16) | sid_u32;
            self.stamp_counts[sid_usize] += 1;
        }
    }

    #[inline(always)]
    pub(super) fn mark_free_row_word(
        &mut self,
        gx_base: i32,
        gy: i32,
        gz: i32,
        mut w_pure: u64,
        stamp_id: Option<u16>,
    ) {
        let Some(sid) = stamp_id else {
            return;
        };
        if !self.initialized {
            return;
        }
        let ly = (gy as i64) - (self.origin[1] as i64);
        let lz = (gz as i64) - (self.origin[2] as i64);
        if (ly as u64) >= (self.sy as u64) || (lz as u64) >= (self.sz as u64) {
            return;
        }
        let sx = self.sx;
        let lx_min = (gx_base as i64) - (self.origin[0] as i64);
        if lx_min + 64 <= 0 || lx_min >= sx as i64 {
            return;
        }
        if lx_min < 0 {
            w_pure &= u64::MAX << ((-lx_min) as u32);
        }
        if lx_min + 64 > sx as i64 {
            w_pure &= (1u64 << ((sx as i64 - lx_min) as u32)) - 1;
        }
        if w_pure == 0 {
            return;
        }
        let rx = self.ring_off[0];
        let py = ring_wrap_add(self.ring_off[1], ly as usize, self.sy);
        let pz = ring_wrap_add(self.ring_off[2], lz as usize, self.sz);
        let row_base = pz * self.plane_xy + py * sx;
        let row = &mut self.cells[row_base..row_base + sx];
        let stamp_alive = &self.stamp_alive;
        let stamp_counts = &mut self.stamp_counts;
        let sid_u32 = sid as u32;
        let sid_usize = sid as usize;
        let fresh_val = (1u32 << 16) | sid_u32;
        let px_base = rx as isize + lx_min as isize;
        let mut sid_added = 0usize;
        let mut any_zero = false;
        while w_pure != 0 {
            let tz = w_pure.trailing_zeros() as usize;
            w_pure &= w_pure - 1;
            let s = (px_base + tz as isize) as usize;
            let px = if s >= sx { s - sx } else { s };
            let raw = row[px];
            let old_id = (raw & 0xFFFF) as usize;
            if old_id == sid_usize {
                continue;
            }
            if old_id == 0 || !stamp_alive[old_id] {
                row[px] = fresh_val;
            } else {
                let frames = ((raw >> 16) + 1).min(u16::MAX as u32);
                stamp_counts[old_id] -= 1;
                if stamp_counts[old_id] == 0 {
                    any_zero = true;
                }
                row[px] = (frames << 16) | sid_u32;
            }
            sid_added += 1;
        }
        if sid_added > 0 {
            stamp_counts[sid_usize] += sid_added;
        }
        if any_zero {
            self.note_stamp_freed();
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn mark_free_grid_parallel(
        &mut self,
        seen_words: &[u64],
        dilated_words: &[u64],
        x0: i32,
        y0: i32,
        z0: i32,
        sy_u: usize,
        sz_u: usize,
        row_words: usize,
        free_z_dirty: [u64; 2],
        stamp_id: Option<u16>,
    ) {
        let Some(sid) = stamp_id else {
            return;
        };
        if !self.initialized || self.sz == 0 || sy_u == 0 || sz_u == 0 {
            return;
        }
        let n_threads = crate::worker_pool::worker_threads();
        if n_threads <= 1 || self.sz < 8 {
            let plane_w = sy_u * row_words;
            let mut wi = 0usize;
            for kz in 0..sz_u {
                if (free_z_dirty[kz >> 6] & (1u64 << (kz & 63))) == 0 {
                    wi += plane_w;
                    continue;
                }
                let gz = z0 + kz as i32;
                for ky in 0..sy_u {
                    let gy = y0 + ky as i32;
                    for wx in 0..row_words {
                        let w_seen = seen_words[wi];
                        if w_seen != 0 {
                            let w_pure = w_seen & !dilated_words[wi];
                            if w_pure != 0 {
                                self.mark_free_row_word(
                                    x0 + ((wx << 6) as i32), gy, gz, w_pure, Some(sid),
                                );
                            }
                        }
                        wi += 1;
                    }
                }
            }
            return;
        }

        let (sx, sy, sz, plane_xy) = (self.sx, self.sy, self.sz, self.plane_xy);
        let (rx, ry, rz) = (self.ring_off[0], self.ring_off[1], self.ring_off[2]);
        let (orig_x, orig_y, orig_z) = (self.origin[0], self.origin[1], self.origin[2]);
        let stamp_alive = &self.stamp_alive;
        let n_stamps = self.stamp_counts.len();
        let sid_u32 = sid as u32;
        let sid_usize = sid as usize;
        let fresh_val = (1u32 << 16) | sid_u32;
        let plane_w = sy_u * row_words;

        let n_lanes = n_threads.min(sz / 2).max(1);
        let z_chunk = sz.div_ceil(n_lanes);
        let mut lanes: Vec<(usize, &mut [u32], Vec<u32>, usize)> = Vec::with_capacity(n_lanes);
        for (li, chunk) in self.cells.chunks_mut(z_chunk * plane_xy).enumerate() {
            lanes.push((li * z_chunk, chunk, vec![0u32; n_stamps], 0usize));
        }

        crate::worker_pool::parallel_for_lanes(
            &mut lanes,
            |_, _, (pz_start, cells_chunk, local_decs, local_added)| {
                let pz0 = *pz_start;
                let n_pz = cells_chunk.len() / plane_xy;
                let mut added = 0usize;
                for rel_pz in 0..n_pz {
                    let pz = pz0 + rel_pz;
                    let lz = if pz >= rz { pz - rz } else { pz + sz - rz };
                    let gz = orig_z + lz as i32;
                    let kz_i = (gz as i64) - (z0 as i64);
                    if (kz_i as u64) >= (sz_u as u64) {
                        continue;
                    }
                    let kz = kz_i as usize;
                    if (free_z_dirty[kz >> 6] & (1u64 << (kz & 63))) == 0 {
                        continue;
                    }
                    let slice_cells = &mut cells_chunk[rel_pz * plane_xy..(rel_pz + 1) * plane_xy];
                    let z_wi_base = kz * plane_w;
                    for ky in 0..sy_u {
                        let gy = y0 + ky as i32;
                        let ly = (gy as i64) - (orig_y as i64);
                        if (ly as u64) >= (sy as u64) {
                            continue;
                        }
                        let py = ring_wrap_add(ry, ly as usize, sy);
                        let row = &mut slice_cells[py * sx..(py + 1) * sx];
                        let row_wi_base = z_wi_base + ky * row_words;
                        for wx in 0..row_words {
                            let wi = row_wi_base + wx;
                            let w_seen = seen_words[wi];
                            if w_seen == 0 {
                                continue;
                            }
                            let mut w_pure = w_seen & !dilated_words[wi];
                            if w_pure == 0 {
                                continue;
                            }
                            let gx_base = x0 + ((wx << 6) as i32);
                            let lx_min = (gx_base as i64) - (orig_x as i64);
                            if lx_min + 64 <= 0 || lx_min >= sx as i64 {
                                continue;
                            }
                            if lx_min < 0 {
                                w_pure &= u64::MAX << ((-lx_min) as u32);
                            }
                            if lx_min + 64 > sx as i64 {
                                w_pure &= (1u64 << ((sx as i64 - lx_min) as u32)) - 1;
                            }
                            if w_pure == 0 {
                                continue;
                            }
                            let px_base = rx as isize + lx_min as isize;
                            while w_pure != 0 {
                                let tz = w_pure.trailing_zeros() as usize;
                                w_pure &= w_pure - 1;
                                let s = (px_base + tz as isize) as usize;
                                let px = if s >= sx { s - sx } else { s };
                                let raw = row[px];
                                let old_id = (raw & 0xFFFF) as usize;
                                if old_id == sid_usize {
                                    continue;
                                }
                                if old_id == 0 || !stamp_alive[old_id] {
                                    row[px] = fresh_val;
                                } else {
                                    let frames = ((raw >> 16) + 1).min(u16::MAX as u32);
                                    local_decs[old_id] += 1;
                                    row[px] = (frames << 16) | sid_u32;
                                }
                                added += 1;
                            }
                        }
                    }
                }
                *local_added = added;
            },
        );

        let mut total_added = 0usize;
        let mut any_zero = false;
        for (_, _, local_decs, local_added) in &lanes {
            total_added += *local_added;
            for (id, &dec) in local_decs.iter().enumerate() {
                if dec > 0 {
                    self.stamp_counts[id] -= dec as usize;
                    if self.stamp_counts[id] == 0 {
                        any_zero = true;
                    }
                }
            }
        }
        if total_added > 0 {
            self.stamp_counts[sid_usize] += total_added;
        }
        if any_zero {
            self.note_stamp_freed();
        }
    }

    #[inline]
    pub(super) fn find(&self, key: VoxelKey) -> Option<FreeCell> {
        let p = self.ring_index(key.x, key.y, key.z)?;
        let raw = self.cells[p];
        if raw == 0 {
            return None;
        }
        let id = (raw & 0xFFFF) as usize;
        self.stamp_alive[id].then(|| FreeCell {
            last_free_s: self.stamps[id],
            free_frames: raw >> 16,
        })
    }

    pub(super) fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        if let Some(p) = self.ring_index(key.x, key.y, key.z) {
            if let Some(sid) = self.alloc_stamp_id(stamp_s) {
                self.mark_ring_cell(p, sid);
            }
        }
    }

    #[inline]
    pub(super) fn take_if_present(&mut self, key: VoxelKey) -> Option<FreeCell> {
        let p = self.ring_index(key.x, key.y, key.z)?;
        let raw = self.cells[p];
        if raw == 0 {
            return None;
        }
        self.cells[p] = 0;
        let id = (raw & 0xFFFF) as usize;
        if !self.stamp_alive[id] {
            return None;
        }
        self.stamp_counts[id] -= 1;
        if self.stamp_counts[id] == 0 {
            self.note_stamp_freed();
        }
        Some(FreeCell {
            last_free_s: self.stamps[id],
            free_frames: raw >> 16,
        })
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
                self.stamp_counts[id] = 0;
                any_expired = true;
            }
        }
        if any_expired {
            self.note_stamp_freed();
            self.advance_oldest_alive();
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
        self.row_words = ((self.sx as usize) + 63) >> 6;
        self.stride_y = self.row_words << 6;
        self.stride_z = self.stride_y * (self.sy as usize);
        let target_len = self.row_words * (self.sy as usize) * (self.sz as usize) + 1;
        if self.words.len() < target_len {
            self.words.resize(target_len, 0);
        } else {
            self.words.truncate(target_len);
        }
        self.words.fill(0);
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
}
