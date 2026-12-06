use super::{fib_hash_u64, HIT_MAP_GC_LIMIT};

/// Persistent open-addressed set for non-negative `i64` voxel keys (`EMPTY = -1`).
pub(super) struct FlatKeySet {
    pub(super) slots: Vec<i64>,
    pub(super) len: usize,
    pub(super) mask: usize,
    pub(super) shift: u32,
}

impl FlatKeySet {
    pub(super) fn new() -> Self {
        Self::with_capacity(0)
    }

    pub(super) fn with_capacity(min_items: usize) -> Self {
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

    pub(super) fn clear(&mut self) {
        self.slots.fill(-1i64);
        self.len = 0;
    }

    pub(super) fn reset_for_len(&mut self, max_items: usize) {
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

    pub(super) fn rebuild(&mut self, keys: &[i64]) {
        self.reset_for_len(keys.len());
        for &k in keys {
            self.insert_no_grow(k);
        }
    }

    #[inline]
    pub(super) fn insert(&mut self, key: i64) -> bool {
        if self.slots.is_empty() || (self.len + 1) * 2 > self.slots.len() {
            self.grow();
        }
        self.insert_no_grow(key)
    }

    #[inline]
    pub(super) fn insert_no_grow(&mut self, key: i64) -> bool {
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

    pub(super) fn grow(&mut self) {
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
pub(super) struct HitSlot {
    pub(super) key: i64,
    pub(super) count: i32,
}

pub(super) struct FlatHitMap {
    pub(super) slots: Vec<HitSlot>,
    pub(super) len: usize,
    pub(super) mask: usize,
    pub(super) shift: u32,
}

impl FlatHitMap {
    pub(super) fn new() -> Self {
        Self {
            slots: Vec::new(),
            len: 0,
            mask: 0,
            shift: 63,
        }
    }

    pub(super) fn clear(&mut self) {
        for s in &mut self.slots {
            s.key = -1;
            s.count = 0;
        }
        self.len = 0;
    }

    pub(super) fn ensure_additional(&mut self, add: usize) {
        let target = self.len.saturating_add(add);
        if target == 0 {
            return;
        }
        let needed = (target.saturating_mul(2)).next_power_of_two().max(128);
        if self.slots.len() < needed {
            self.rehash(needed);
        }
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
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
    pub(super) fn increment(&mut self, key: i64) -> i32 {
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

    pub(super) fn gc_drop_single_hits(&mut self) {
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

    pub(super) fn snapshot_sorted(&self) -> (Vec<i64>, Vec<i32>) {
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
pub(super) struct GenMapSlot {
    pub(super) gen: u32,
    pub(super) val: u32,
    pub(super) key: i64,
}

pub(super) struct ScratchVoxelMap {
    pub(super) slots: Vec<GenMapSlot>,
    pub(super) gen: u32,
    pub(super) mask: usize,
    pub(super) shift: u32,
}

impl ScratchVoxelMap {
    pub(super) fn new() -> Self {
        Self {
            slots: Vec::new(),
            gen: 1,
            mask: 0,
            shift: 63,
        }
    }

    pub(super) fn begin_frame(&mut self, incoming_points: usize) {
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
    pub(super) fn insert_first(&mut self, key: i64, first_idx: u32) -> bool {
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
    pub(super) fn get(&self, key: i64) -> Option<u32> {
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
pub(super) const XY_KEY_MASK: u64 = (1u64 << 42) - 1;
pub(super) const XY_GEN_MAX: u32 = (1u32 << 22) - 1;

pub(super) struct ScratchKeySet {
    pub(super) slots: Vec<u64>,
    pub(super) gen: u32,
    pub(super) mask: usize,
    pub(super) shift: u32,
}

impl ScratchKeySet {
    pub(super) fn new() -> Self {
        Self {
            slots: Vec::new(),
            gen: 1,
            mask: 0,
            shift: 63,
        }
    }

    pub(super) fn begin_frame(&mut self, max_items: usize) {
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
    pub(super) fn insert(&mut self, key: i64) {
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
    pub(super) fn contains(&self, key: i64) -> bool {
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

