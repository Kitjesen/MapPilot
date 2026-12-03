//! Real-time 3D LiDAR dynamic obstacle engine (`MotionLayer`).
//!
//! Preserves 100% behavioral and numerical parity with C++
//! `lingtu::nav::endpoint::MotionLayer`:
//! - Sparse 3x21-bit packed open-addressed voxel maps (`FlatVoxelMap`, `FlatVoxelSet`,
//!   `FreeVoxelMap`) with O(1) generation clear and out-of-21-bit coordinate overflow
//! - Bounded 3D `LocalBitGrid3D` window for O(1) +/-1 hit dilation and ray-free dedup
//! - Multi-frame `Free` / `Occupied` / `Static` / `Cleared` voxel state machine
//! - 5x5x5 bitset-accelerated BFS connected-component clustering
//! - 16-direction support profile rigid-shift verification, track matching, EMA
//!   velocity filtering, direction cosine gating, height-anomaly TTL preservation,
//!   and 2D disk-inflated / coarse-reduced / nearest-hazard ranked snapshots.

use std::collections::{HashMap, HashSet, VecDeque};

pub const DYNAMIC_PREDICTION_HORIZON_S: f64 = 1.0;
pub const MAX_DYNAMIC_PREDICTION_POINTS: usize = 800;

const PREDICTION_STEP_S: f64 = 0.25;
const MAX_PREDICTED_CLUSTERS: usize = 32;
const PI: f64 = 3.14159265358979323846;
const MAX_RAY_WINDOW_HALF_XY: i32 = 80;
const MAX_RAY_WINDOW_HALF_Z: i32 = 40;
const MAX_CAND_GRID_XY: i32 = 160;
const MAX_CAND_GRID_Z: i32 = 80;
const SAFE_WINDOW_COORD_LIMIT: i32 = 1_000_000;
const PRUNE_INTERVAL_S: f64 = 0.05;

const PACKED_MIN: i32 = -(1 << 20);
const PACKED_MAX: i32 = (1 << 20) - 1;
const PACKED_BIAS: i64 = 1 << 20;
const PACKED_MASK21: u64 = (1u64 << 21) - 1;
const EMPTY_PACKED_KEY: u64 = !0u64;
const TOMBSTONE_PACKED_KEY: u64 = !1u64;

const SUPPORT_DIRECTIONS: [[f64; 2]; 16] = [
    [1.0, 0.0],
    [0.9238795325112867, 0.3826834323650898],
    [0.7071067811865476, 0.7071067811865475],
    [0.38268343236508984, 0.9238795325112867],
    [0.00000000000000006123233995736766, 1.0],
    [-0.3826834323650897, 0.9238795325112868],
    [-0.7071067811865475, 0.7071067811865476],
    [-0.9238795325112867, 0.3826834323650899],
    [-1.0, 0.00000000000000012246467991473532],
    [-0.9238795325112868, -0.38268343236508967],
    [-0.7071067811865477, -0.7071067811865475],
    [-0.38268343236509034, -0.9238795325112865],
    [-0.00000000000000018369701987210297, -1.0],
    [0.38268343236509, -0.9238795325112866],
    [0.7071067811865474, -0.7071067811865477],
    [0.9238795325112865, -0.3826834323650904],
];

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionLayerConfig {
    pub voxel_size_m: f64,
    pub decay_s: f64,
    pub inflation_radius_m: f64,
    pub ray_clear_max_range_m: f64,
    pub ray_clearing_interval_s: f64,
    pub max_clearing_rays: usize,
    pub min_hits: i32,
    pub static_min_frames: u32,
    pub free_min_frames: u32,
    pub static_free_min_frames: u32,
    pub dynamic_min_cells: usize,
    pub dynamic_free_min_frames: u32,
    pub dynamic_min_speed_mps: f64,
    pub dynamic_max_speed_mps: f64,
    pub dynamic_max_z_speed_mps: f64,
    pub dynamic_min_dir_cos: f64,
    pub dynamic_min_height_m: f64,
    pub dynamic_max_height_m: f64,
    pub dynamic_confirm_frames: u32,
    pub dynamic_track_ttl_s: f64,
    pub dynamic_match_distance_m: f64,
    pub ray_clearing_enabled: u8,
}

impl Default for LtMotionLayerConfig {
    fn default() -> Self {
        Self {
            voxel_size_m: 0.08,
            decay_s: 0.45,
            inflation_radius_m: 0.12,
            ray_clear_max_range_m: 3.5,
            ray_clearing_interval_s: 0.0,
            max_clearing_rays: 512,
            min_hits: 1,
            static_min_frames: 3,
            free_min_frames: 2,
            static_free_min_frames: 4,
            dynamic_min_cells: 8,
            dynamic_free_min_frames: 3,
            dynamic_min_speed_mps: 0.25,
            dynamic_max_speed_mps: 2.50,
            dynamic_max_z_speed_mps: 0.75,
            dynamic_min_dir_cos: 0.30,
            dynamic_min_height_m: 0.10,
            dynamic_max_height_m: 2.20,
            dynamic_confirm_frames: 4,
            dynamic_track_ttl_s: 0.60,
            dynamic_match_distance_m: 0.50,
            ray_clearing_enabled: 1,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtMotionLayerStats {
    pub cells: usize,
    pub unknown_cells: usize,
    pub free_cells: usize,
    pub occupied_cells: usize,
    pub static_cells: usize,
    pub dynamic_cells: usize,
    pub cleared_cells: usize,
    pub obstacle_cells: usize,
    pub raycast_rays: usize,
    pub raycast_voxels: usize,
    pub ray_cleared_cells: usize,
    pub prune_passes: usize,
    pub predicted_points: usize,
    pub prediction_clusters: usize,
    pub prediction_horizon_s: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSensorOrigin {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub valid: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMotionCellQuery {
    /// 0 = Unknown, 1 = Free, 2 = Occupied, 3 = Static, 4 = Cleared
    pub state: i32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub height: f32,
    pub hits: i32,
    pub hit_frames: u32,
    pub free_frames: u32,
    pub last_hit_s: f64,
    pub last_free_s: f64,
}

impl Default for LtMotionCellQuery {
    fn default() -> Self {
        Self {
            state: 0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            height: 0.0,
            hits: 0,
            hit_frames: 0,
            free_frames: 0,
            last_hit_s: -1.0,
            last_free_s: -1.0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtDynamicCluster {
    pub id: u32,
    pub cells: usize,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub age_s: f64,
    pub confidence: f64,
    pub radius_xy: f64,
    pub min_z: f64,
    pub max_z: f64,
    pub height: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtPredictedVolume {
    pub start: [f64; 3],
    pub end: [f64; 3],
    pub radius: f64,
    pub min_z: f64,
    pub max_z: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
enum CellState {
    #[allow(dead_code)]
    Unknown = 0,
    Free = 1,
    Occupied = 2,
    Static = 3,
    Cleared = 4,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
struct VoxelKey {
    x: i32,
    y: i32,
    z: i32,
}

#[inline]
fn can_pack_key(key: VoxelKey) -> bool {
    key.x >= PACKED_MIN
        && key.x <= PACKED_MAX
        && key.y >= PACKED_MIN
        && key.y <= PACKED_MAX
        && key.z >= PACKED_MIN
        && key.z <= PACKED_MAX
}

#[inline]
fn pack_key(key: VoxelKey) -> u64 {
    let ux = (key.x as i64 + PACKED_BIAS) as u64;
    let uy = (key.y as i64 + PACKED_BIAS) as u64;
    let uz = (key.z as i64 + PACKED_BIAS) as u64;
    (ux << 42) | (uy << 21) | uz
}

#[inline]
fn unpack_key(packed: u64) -> VoxelKey {
    let x = (((packed >> 42) & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    let y = (((packed >> 21) & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    let z = ((packed & PACKED_MASK21) as i64 - PACKED_BIAS) as i32;
    VoxelKey { x, y, z }
}

#[inline]
fn hash_packed_key(mut key: u64) -> usize {
    key ^= key >> 30;
    key = key.wrapping_mul(0xbf58476d1ce4e5b9);
    key ^= key >> 27;
    key = key.wrapping_mul(0x94d049bb133111eb);
    key ^= key >> 31;
    key as usize
}

#[inline]
fn positive_or(value: f64, fallback: f64) -> f64 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        fallback
    }
}

#[inline]
fn same_frame(a: f64, b: f64) -> bool {
    a.is_finite() && b.is_finite() && (a - b).abs() <= 1e-9
}

#[inline]
fn is_obstacle(state: CellState) -> bool {
    matches!(state, CellState::Occupied | CellState::Static)
}

#[inline]
fn make_key_for_size(x: f32, y: f32, z: f32, voxel_size_m: f64) -> VoxelKey {
    VoxelKey {
        x: ((x as f64) / voxel_size_m).floor() as i32,
        y: ((y as f64) / voxel_size_m).floor() as i32,
        z: ((z as f64) / voxel_size_m).floor() as i32,
    }
}

#[derive(Clone, Copy, Default)]
struct MapSlot {
    key: u64,
    index: u32,
    gen: u32,
}

#[derive(Clone)]
struct FlatEntry<V: Clone> {
    packed: u64,
    value: V,
}

#[derive(Clone)]
struct FlatVoxelMap<V: Clone> {
    entries: Vec<FlatEntry<V>>,
    slots: Vec<MapSlot>,
    gen: u32,
    overflow: HashMap<VoxelKey, V>,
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
    fn required_capacity(count: usize) -> usize {
        let mut cap = 64usize;
        let min_cap = count.saturating_mul(10) / 6 + 2;
        let max_shiftable = usize::MAX >> 1;
        while cap < min_cap && cap <= max_shiftable {
            cap <<= 1;
        }
        cap
    }

    fn clear(&mut self) {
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

    fn reserve(&mut self, count: usize) {
        if count > self.entries.len() {
            self.entries.reserve(count - self.entries.len());
        }
        let needed = Self::required_capacity(count);
        if needed > self.slots.len() {
            self.rehash(needed);
        }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.entries.is_empty() && self.overflow.is_empty()
    }

    #[inline]
    fn size(&self) -> usize {
        self.entries.len() + self.overflow.len()
    }

    #[inline]
    fn find(&self, key: VoxelKey) -> Option<&V> {
        if !can_pack_key(key) {
            return self.overflow.get(&key);
        }
        self.find_packed(pack_key(key))
    }

    #[inline]
    fn find_mut(&mut self, key: VoxelKey) -> Option<&mut V> {
        if !can_pack_key(key) {
            return self.overflow.get_mut(&key);
        }
        self.find_packed_mut(pack_key(key))
    }

    #[inline]
    fn find_packed(&self, packed: u64) -> Option<&V> {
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
    fn find_packed_mut(&mut self, packed: u64) -> Option<&mut V> {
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
    fn emplace(&mut self, key: VoxelKey, value: V) -> (&mut V, bool) {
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
    fn emplace_packed(&mut self, packed: u64, value: V) -> (&mut V, bool) {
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
                return (&mut self.entries[entry_idx as usize].value, true);
            }
            if slot.key == packed {
                return (&mut self.entries[slot.index as usize].value, false);
            }
            idx = (idx + 1) & mask;
        }
    }

    fn erase_if<F: FnMut(&V) -> bool>(&mut self, mut pred: F) {
        let old_len = self.entries.len();
        self.entries.retain(|e| !pred(&e.value));
        if self.entries.len() != old_len && !self.slots.is_empty() {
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
    }

    fn rehash(&mut self, new_cap: usize) {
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
struct SetSlot {
    key: u64,
    gen: u32,
}

#[derive(Clone)]
struct FlatVoxelSet {
    keys: Vec<u64>,
    slots: Vec<SetSlot>,
    gen: u32,
    overflow: HashSet<VoxelKey>,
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
    fn required_capacity(count: usize) -> usize {
        let mut cap = 64usize;
        let min_cap = count.saturating_mul(10) / 6 + 2;
        let max_shiftable = usize::MAX >> 1;
        while cap < min_cap && cap <= max_shiftable {
            cap <<= 1;
        }
        cap
    }

    fn clear(&mut self) {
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

    fn reserve(&mut self, count: usize) {
        if count > self.keys.len() {
            self.keys.reserve(count - self.keys.len());
        }
        let needed = Self::required_capacity(count);
        if needed > self.slots.len() {
            self.rehash(needed);
        }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.keys.is_empty() && self.overflow.is_empty()
    }

    #[inline]
    fn size(&self) -> usize {
        self.keys.len() + self.overflow.len()
    }

    #[inline]
    fn insert(&mut self, key: VoxelKey) -> bool {
        if !can_pack_key(key) {
            return self.overflow.insert(key);
        }
        self.insert_packed(pack_key(key))
    }

    #[inline]
    fn insert_packed(&mut self, packed: u64) -> bool {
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

    #[inline]
    fn contains(&self, key: VoxelKey) -> bool {
        if !can_pack_key(key) {
            return self.overflow.contains(&key);
        }
        if self.slots.is_empty() {
            return false;
        }
        let packed = pack_key(key);
        let mask = self.slots.len() - 1;
        let mut idx = hash_packed_key(packed) & mask;
        loop {
            let slot = self.slots[idx];
            if slot.gen != self.gen {
                return false;
            }
            if slot.key == packed {
                return true;
            }
            idx = (idx + 1) & mask;
        }
    }

    fn rehash(&mut self, new_cap: usize) {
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
struct FreeCell {
    last_free_s: f64,
    free_frames: u32,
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
struct FreeSlot {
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
struct FreeVoxelMap {
    slots: Vec<FreeSlot>,
    size: usize,
    tombstones: usize,
    overflow: HashMap<VoxelKey, FreeCell>,
}

impl FreeVoxelMap {
    fn clear(&mut self) {
        self.slots.clear();
        self.size = 0;
        self.tombstones = 0;
        self.overflow.clear();
    }

    #[inline]
    fn size(&self) -> usize {
        self.size + self.overflow.len()
    }

    #[inline]
    fn find(&self, key: VoxelKey) -> Option<&FreeCell> {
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

    fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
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
        let packed = pack_key(key);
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

    fn take_if_present(&mut self, key: VoxelKey) -> Option<FreeCell> {
        if !can_pack_key(key) {
            return self.overflow.remove(&key);
        }
        if self.slots.is_empty() || self.size == 0 {
            return None;
        }
        let packed = pack_key(key);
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

    fn prune(&mut self, now_s: f64, decay_s: f64) {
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

    fn rehash(&mut self, new_cap: usize) {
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
struct LocalBitGrid3D {
    x0: i32,
    y0: i32,
    z0: i32,
    sx: i32,
    sy: i32,
    sz: i32,
    stride_y: usize,
    stride_z: usize,
    words: Vec<u64>,
}

impl LocalBitGrid3D {
    fn clear(&mut self) {
        self.sx = 0;
        self.sy = 0;
        self.sz = 0;
        self.stride_y = 0;
        self.stride_z = 0;
        self.words.clear();
    }

    fn reset(&mut self, min_x: i32, max_x: i32, min_y: i32, max_y: i32, min_z: i32, max_z: i32) {
        self.x0 = min_x;
        self.y0 = min_y;
        self.z0 = min_z;
        self.sx = if max_x >= min_x { max_x - min_x + 1 } else { 0 };
        self.sy = if max_y >= min_y { max_y - min_y + 1 } else { 0 };
        self.sz = if max_z >= min_z { max_z - min_z + 1 } else { 0 };
        self.stride_y = self.sx as usize;
        self.stride_z = self.stride_y * (self.sy as usize);
        let total_bits = self.stride_z * (self.sz as usize);
        let needed_words = (total_bits + 63) / 64;
        self.words.clear();
        self.words.resize(needed_words, 0);
    }

    #[inline]
    fn contains(&self, x: i32, y: i32, z: i32) -> bool {
        let dx = (x as i64) - (self.x0 as i64);
        let dy = (y as i64) - (self.y0 as i64);
        let dz = (z as i64) - (self.z0 as i64);
        dx >= 0
            && dx < (self.sx as i64)
            && dy >= 0
            && dy < (self.sy as i64)
            && dz >= 0
            && dz < (self.sz as i64)
    }

    #[inline]
    fn bit_index(&self, x: i32, y: i32, z: i32) -> usize {
        ((z - self.z0) as usize) * self.stride_z
            + ((y - self.y0) as usize) * self.stride_y
            + ((x - self.x0) as usize)
    }

    #[inline]
    fn test(&self, idx: usize) -> bool {
        (self.words[idx >> 6] & (1u64 << (idx & 63))) != 0
    }

    #[inline]
    fn set(&mut self, idx: usize) {
        self.words[idx >> 6] |= 1u64 << (idx & 63);
    }

    #[inline]
    fn clear_bit(&mut self, idx: usize) {
        self.words[idx >> 6] &= !(1u64 << (idx & 63));
    }

    #[inline]
    fn test_and_set(&mut self, idx: usize) -> bool {
        let mask = 1u64 << (idx & 63);
        let word = &mut self.words[idx >> 6];
        let was_set = (*word & mask) != 0;
        *word |= mask;
        was_set
    }

    #[inline]
    fn set_range(&mut self, begin: usize, end: usize) {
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
    fn extract_small(&self, bit_idx: usize, count: u32) -> u32 {
        let w = bit_idx >> 6;
        let shift = (bit_idx & 63) as u32;
        let mut val = self.words[w] >> shift;
        if shift + count > 64 && w + 1 < self.words.len() {
            val |= self.words[w + 1] << (64 - shift);
        }
        (val & ((1u64 << count) - 1)) as u32
    }
}

#[derive(Clone, Copy)]
struct Cell {
    x: f32,
    y: f32,
    z: f32,
    height: f32,
    last_hit_s: f64,
    last_free_s: f64,
    last_update_s: f64,
    hits: i32,
    hit_frames: u32,
    free_frames: u32,
    state: CellState,
    free_observations: u32,
    entered_free_space_s: f64,
    dynamic_height: f32,
}

impl Default for Cell {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            height: 0.0,
            last_hit_s: -1.0,
            last_free_s: -1.0,
            last_update_s: 0.0,
            hits: 0,
            hit_frames: 0,
            free_frames: 0,
            state: CellState::Free,
            free_observations: 0,
            entered_free_space_s: -1.0,
            dynamic_height: 0.0,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct OutputPoint {
    x: f32,
    y: f32,
    z: f32,
    height: f32,
}

#[derive(Clone, Copy, Default)]
struct InflationOffset {
    ix: i32,
    iy: i32,
    dx_m: f64,
    dy_m: f64,
}

#[derive(Clone, Copy)]
struct SupportProfile {
    max_proj: [f64; 16],
    cx: f64,
    cy: f64,
}

impl Default for SupportProfile {
    fn default() -> Self {
        Self {
            max_proj: [f64::NEG_INFINITY; 16],
            cx: 0.0,
            cy: 0.0,
        }
    }
}

#[derive(Clone, Default)]
struct ClusterTrack {
    id: u32,
    x: f64,
    y: f64,
    z: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    last_seen_s: f64,
    age_s: f64,
    observations: u32,
    moving_frames: u32,
    free_evidence_frames: u32,
    confirmed: bool,
    confidence: f64,
    cells: usize,
    radius_xy: f64,
    height: f32,
    min_z: f64,
    max_z: f64,
    support_history: VecDeque<SupportProfile>,
}

#[derive(Clone, Copy)]
struct RankedPoint {
    pt: OutputPoint,
    distance_squared: f64,
}

#[derive(Clone, Copy)]
struct CandidateNode {
    key: VoxelKey,
    x: f32,
    y: f32,
    z: f32,
    dynamic_height: f32,
    entered_free_this_frame: bool,
    visited: bool,
    in_grid: bool,
}

fn has_rigid_shift(start: &SupportProfile, end: &SupportProfile, voxel_size_m: f64) -> bool {
    let dx = end.cx - start.cx;
    let dy = end.cy - start.cy;
    let disp = dx.hypot(dy);
    if !disp.is_finite() || disp <= 1e-6 {
        return false;
    }
    let raw = (dy.atan2(dx) / (PI / 8.0)).round() as i32;
    let dir = (((raw % 16) + 16) % 16) as usize;
    let opp = (dir + 8) % 16;
    let ek_disp = dx * SUPPORT_DIRECTIONS[dir][0] + dy * SUPPORT_DIRECTIONS[dir][1];
    if !ek_disp.is_finite() || ek_disp <= 1e-6 {
        return false;
    }
    let dmax = end.max_proj[dir] - start.max_proj[dir];
    let dmin = start.max_proj[opp] - end.max_proj[opp];
    let span_delta = (dmax - dmin).abs();
    const MIN_BOUNDARY_ADVANCE_RATIO: f64 = 0.45;
    const MAX_SPAN_CHANGE_RATIO: f64 = 0.75;
    dmin.min(dmax) >= MIN_BOUNDARY_ADVANCE_RATIO * ek_disp
        && span_delta <= MAX_SPAN_CHANGE_RATIO * ek_disp + voxel_size_m
}

pub fn filter_predicted_cloud(
    predicted_xyzh: &[f32],
    max_prediction_points: usize,
    out: &mut [f32],
) -> usize {
    let prediction_points = max_prediction_points
        .min(predicted_xyzh.len() / 4)
        .min(out.len() / 4);
    let mut appended = 0usize;
    for index in 0..prediction_points {
        let base = index * 4;
        let x = predicted_xyzh[base];
        let y = predicted_xyzh[base + 1];
        let z = predicted_xyzh[base + 2];
        let h = predicted_xyzh[base + 3];
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !h.is_finite() {
            continue;
        }
        let dst = appended * 4;
        out[dst] = x;
        out[dst + 1] = y;
        out[dst + 2] = z;
        out[dst + 3] = h;
        appended += 1;
    }
    appended
}

#[derive(Clone)]
pub struct MotionLayer {
    config: LtMotionLayerConfig,
    inflation_steps: i32,
    inflation_offsets: Vec<InflationOffset>,
    hit_cells: FlatVoxelMap<Cell>,
    free_cells: FreeVoxelMap,
    output_cells_scratch: FlatVoxelMap<OutputPoint>,
    reduced_cells_scratch: FlatVoxelMap<OutputPoint>,
    ranked_scratch: Vec<RankedPoint>,
    stats: LtMotionLayerStats,
    last_ray_clearing_s: f64,
    last_prune_s: f64,
    current_stamp_s: f64,
    current_hit_keys: FlatVoxelSet,
    hit_dilated_grid: LocalBitGrid3D,
    free_seen_grid: LocalBitGrid3D,
    free_keys_scratch: Vec<VoxelKey>,
    current_dynamic_keys: FlatVoxelSet,
    candidate_nodes_scratch: Vec<CandidateNode>,
    candidate_index_scratch: FlatVoxelMap<u32>,
    candidate_grid: LocalBitGrid3D,
    cluster_queue_scratch: Vec<u32>,
    cluster_tracks: Vec<ClusterTrack>,
    last_dynamic_clusters: Vec<LtDynamicCluster>,
    last_cluster_update_s: f64,
    next_cluster_id: u32,
    last_sensor_origin: LtSensorOrigin,
    pub(crate) last_points_scratch: Vec<f32>,
    pub(crate) last_clusters_scratch: Vec<LtDynamicCluster>,
    pub(crate) last_volumes_scratch: Vec<LtPredictedVolume>,
}

impl MotionLayer {
    pub fn new(config: LtMotionLayerConfig) -> Self {
        let mut layer = Self {
            config: LtMotionLayerConfig::default(),
            inflation_steps: 0,
            inflation_offsets: Vec::new(),
            hit_cells: FlatVoxelMap::default(),
            free_cells: FreeVoxelMap::default(),
            output_cells_scratch: FlatVoxelMap::default(),
            reduced_cells_scratch: FlatVoxelMap::default(),
            ranked_scratch: Vec::new(),
            stats: LtMotionLayerStats::default(),
            last_ray_clearing_s: -1.0,
            last_prune_s: -1.0,
            current_stamp_s: -1.0,
            current_hit_keys: FlatVoxelSet::default(),
            hit_dilated_grid: LocalBitGrid3D::default(),
            free_seen_grid: LocalBitGrid3D::default(),
            free_keys_scratch: Vec::new(),
            current_dynamic_keys: FlatVoxelSet::default(),
            candidate_nodes_scratch: Vec::new(),
            candidate_index_scratch: FlatVoxelMap::default(),
            candidate_grid: LocalBitGrid3D::default(),
            cluster_queue_scratch: Vec::new(),
            cluster_tracks: Vec::new(),
            last_dynamic_clusters: Vec::new(),
            last_cluster_update_s: -1.0,
            next_cluster_id: 1,
            last_sensor_origin: LtSensorOrigin::default(),
            last_points_scratch: Vec::new(),
            last_clusters_scratch: Vec::new(),
            last_volumes_scratch: Vec::new(),
        };
        layer.configure(config);
        layer
    }

    pub fn configure(&mut self, mut config: LtMotionLayerConfig) {
        config.voxel_size_m = positive_or(config.voxel_size_m, 0.08);
        config.decay_s = config.decay_s.max(0.0);
        config.inflation_radius_m = config.inflation_radius_m.max(0.0);
        config.ray_clear_max_range_m = config.ray_clear_max_range_m.max(0.0);
        config.ray_clearing_interval_s = config.ray_clearing_interval_s.max(0.0);
        config.max_clearing_rays = config.max_clearing_rays.max(1);
        config.min_hits = config.min_hits.max(1);
        config.static_min_frames = config.static_min_frames.max(1);
        config.free_min_frames = config.free_min_frames.max(1);
        config.static_free_min_frames = config.static_free_min_frames.max(config.free_min_frames);
        config.dynamic_min_cells = config.dynamic_min_cells.max(1);
        config.dynamic_free_min_frames = config.dynamic_free_min_frames.max(1);
        config.dynamic_min_speed_mps = config.dynamic_min_speed_mps.max(0.0);
        config.dynamic_max_speed_mps = config
            .dynamic_max_speed_mps
            .max(config.dynamic_min_speed_mps);
        config.dynamic_max_z_speed_mps = config.dynamic_max_z_speed_mps.max(0.0);
        config.dynamic_min_dir_cos = config.dynamic_min_dir_cos.clamp(-1.0, 1.0);
        config.dynamic_min_height_m = config.dynamic_min_height_m.max(0.0);
        config.dynamic_max_height_m = config.dynamic_max_height_m.max(config.dynamic_min_height_m);
        config.dynamic_confirm_frames = config.dynamic_confirm_frames.max(2);
        config.dynamic_track_ttl_s = config.dynamic_track_ttl_s.max(0.0);
        config.dynamic_match_distance_m = positive_or(config.dynamic_match_distance_m, 0.75);
        self.config = config;

        self.inflation_offsets.clear();
        self.inflation_steps =
            (self.config.inflation_radius_m / self.config.voxel_size_m).ceil() as i32;
        if self.inflation_steps > 0 {
            for ix in -self.inflation_steps..=self.inflation_steps {
                for iy in -self.inflation_steps..=self.inflation_steps {
                    let dx_m = (ix as f64) * self.config.voxel_size_m;
                    let dy_m = (iy as f64) * self.config.voxel_size_m;
                    if dx_m.hypot(dy_m) <= self.config.inflation_radius_m + 1e-9 {
                        self.inflation_offsets
                            .push(InflationOffset { ix, iy, dx_m, dy_m });
                    }
                }
            }
        }
        self.refresh_stats();
    }

    #[inline]
    fn make_key(&self, x: f32, y: f32, z: f32) -> VoxelKey {
        make_key_for_size(x, y, z, self.config.voxel_size_m)
    }

    #[inline]
    fn is_stale(&self, cell: &Cell, now_s: f64) -> bool {
        if self.config.decay_s <= 0.0 {
            return false;
        }
        let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
            cell.last_free_s
        } else {
            cell.last_hit_s
        };
        age_source >= 0.0 && now_s - age_source > self.config.decay_s
    }

    fn mark_hit(&mut self, key: VoxelKey, sample: Cell, stamp_s: f64) {
        if self.hit_cells.find(key).is_none() {
            let mut fresh = Cell::default();
            if let Some(prior) = self.free_cells.take_if_present(key) {
                fresh.last_free_s = prior.last_free_s;
                fresh.free_frames = prior.free_frames;
                fresh.free_observations = prior.free_frames;
                fresh.state = CellState::Free;
            }
            self.hit_cells.emplace(key, fresh);
        }
        let cell = self.hit_cells.find_mut(key).unwrap();
        let new_hit_frame = !same_frame(cell.last_hit_s, stamp_s);
        if new_hit_frame && cell.free_observations > 0 && !is_obstacle(cell.state) {
            cell.entered_free_space_s = stamp_s;
        }
        if cell.hits <= 0
            || sample.height > cell.height
            || cell.state == CellState::Free
            || cell.state == CellState::Cleared
        {
            cell.x = sample.x;
            cell.y = sample.y;
            cell.z = sample.z;
            cell.height = sample.height;
        }
        cell.last_hit_s = stamp_s;
        cell.dynamic_height = sample.dynamic_height;
        cell.last_update_s = stamp_s;
        cell.hits = (cell.hits + 1).min(1_000_000);
        if new_hit_frame {
            cell.hit_frames = (cell.hit_frames + 1).min(1_000_000);
        }
        cell.free_frames = 0;
        cell.state = if cell.hit_frames >= self.config.static_min_frames {
            CellState::Static
        } else {
            CellState::Occupied
        };
    }

    fn mark_free(&mut self, key: VoxelKey, stamp_s: f64) {
        let Some(cell) = self.hit_cells.find_mut(key) else {
            self.free_cells.mark_free(key, stamp_s);
            return;
        };
        let had_obstacle = is_obstacle(cell.state);
        if !same_frame(cell.last_free_s, stamp_s) {
            cell.free_frames = (cell.free_frames + 1).min(1_000_000);
            cell.free_observations = (cell.free_observations + 1).min(1_000_000);
        }
        cell.last_free_s = stamp_s;
        cell.last_update_s = stamp_s;
        if cell.hits <= 0 {
            cell.state = CellState::Free;
            return;
        }
        if same_frame(cell.last_hit_s, stamp_s) {
            return;
        }
        let required_free = if cell.state == CellState::Static {
            self.config.static_free_min_frames
        } else {
            self.config.free_min_frames
        };
        if cell.free_frames >= required_free && cell.last_free_s >= cell.last_hit_s {
            cell.state = CellState::Cleared;
            if had_obstacle {
                self.stats.ray_cleared_cells += 1;
            }
        }
    }

    fn has_neighbor_hit(&self, key: VoxelKey) -> bool {
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if self.current_hit_keys.contains(VoxelKey {
                        x: key.x + dx,
                        y: key.y + dy,
                        z: key.z + dz,
                    }) {
                        return true;
                    }
                }
            }
        }
        false
    }

    pub fn update(&mut self, xyzh: &[f32], stamp_s: f64) {
        let count = xyzh.len() / 4;
        self.current_hit_keys.clear();
        self.current_hit_keys.reserve(count);
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        self.hit_cells.reserve(self.hit_cells.size() + count);
        for i in 0..count {
            let base = i * 4;
            let x = xyzh[base];
            let y = xyzh[base + 1];
            let z = xyzh[base + 2];
            let height = xyzh[base + 3];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = self.make_key(x, y, z);
            self.current_hit_keys.insert(key);
            let sample = Cell {
                x,
                y,
                z,
                height,
                last_hit_s: stamp_s,
                last_free_s: -1.0,
                last_update_s: stamp_s,
                hits: 1,
                hit_frames: 1,
                free_frames: 0,
                state: CellState::Occupied,
                free_observations: 0,
                entered_free_space_s: -1.0,
                dynamic_height: height,
            };
            self.mark_hit(key, sample, stamp_s);
        }
        self.prune(stamp_s);
    }

    pub fn update_from_scan(
        &mut self,
        origin: LtSensorOrigin,
        xyzh: &[f32],
        stamp_s: f64,
        dynamic_heights: Option<&[f32]>,
    ) {
        if origin.valid != 0 && origin.x.is_finite() && origin.y.is_finite() && origin.z.is_finite()
        {
            self.last_sensor_origin = origin;
        }
        let count = xyzh.len() / 4;
        self.current_hit_keys.clear();
        self.current_hit_keys.reserve(count);
        self.current_dynamic_keys.clear();
        self.current_stamp_s = stamp_s;
        if count == 0 {
            self.prune(stamp_s);
            return;
        }

        self.hit_cells.reserve(self.hit_cells.size() + count);
        for i in 0..count {
            let base = i * 4;
            let x = xyzh[base];
            let y = xyzh[base + 1];
            let z = xyzh[base + 2];
            let height = xyzh[base + 3];
            if !x.is_finite() || !y.is_finite() || !z.is_finite() || !height.is_finite() {
                continue;
            }
            let key = self.make_key(x, y, z);
            self.current_hit_keys.insert(key);
            let dyn_h = dynamic_heights
                .and_then(|dh| dh.get(i).copied())
                .unwrap_or(height);
            let sample = Cell {
                x,
                y,
                z,
                height,
                last_hit_s: stamp_s,
                last_free_s: -1.0,
                last_update_s: stamp_s,
                hits: 1,
                hit_frames: 1,
                free_frames: 0,
                state: CellState::Occupied,
                free_observations: 0,
                entered_free_space_s: -1.0,
                dynamic_height: dyn_h,
            };
            self.mark_hit(key, sample, stamp_s);
        }

        let ray_stride = if count > self.config.max_clearing_rays {
            ((count as f64) / (self.config.max_clearing_rays as f64)).ceil() as usize
        } else {
            1
        };
        let run_clearing = self.config.ray_clearing_enabled != 0
            && origin.valid != 0
            && (self.last_ray_clearing_s < 0.0
                || stamp_s - self.last_ray_clearing_s + 1e-6 >= self.config.ray_clearing_interval_s);

        if run_clearing {
            self.free_keys_scratch.clear();
            let voxel_size = self.config.voxel_size_m;
            let max_range = self.config.ray_clear_max_range_m;
            let step = (voxel_size * 0.75).max(0.04);

            let mut use_window = max_range > 0.0
                && origin.x.is_finite()
                && origin.y.is_finite()
                && origin.z.is_finite();
            let mut origin_key = VoxelKey::default();
            if use_window {
                origin_key = self.make_key(origin.x as f32, origin.y as f32, origin.z as f32);
                if origin_key.x.abs() > SAFE_WINDOW_COORD_LIMIT
                    || origin_key.y.abs() > SAFE_WINDOW_COORD_LIMIT
                    || origin_key.z.abs() > SAFE_WINDOW_COORD_LIMIT
                {
                    use_window = false;
                }
            }
            if use_window {
                let cap_xy = ((max_range / voxel_size).ceil() + 2.0)
                    .min(MAX_RAY_WINDOW_HALF_XY as f64) as i32;
                let cap_z = cap_xy.min(MAX_RAY_WINDOW_HALF_Z);
                let min_allowed_x = origin_key.x - cap_xy;
                let max_allowed_x = origin_key.x + cap_xy;
                let min_allowed_y = origin_key.y - cap_xy;
                let max_allowed_y = origin_key.y + cap_xy;
                let min_allowed_z = origin_key.z - cap_z;
                let max_allowed_z = origin_key.z + cap_z;
                let mut min_rx = origin_key.x;
                let mut max_rx = origin_key.x;
                let mut min_ry = origin_key.y;
                let mut max_ry = origin_key.y;
                let mut min_rz = origin_key.z;
                let mut max_rz = origin_key.z;

                let mut i = 0usize;
                while i < count {
                    let base = i * 4;
                    let ex = xyzh[base];
                    let ey = xyzh[base + 1];
                    let ez = xyzh[base + 2];
                    let eh = xyzh[base + 3];
                    i += ray_stride;
                    if !ex.is_finite() || !ey.is_finite() || !ez.is_finite() || !eh.is_finite() {
                        continue;
                    }
                    let dx = (ex as f64) - origin.x;
                    let dy = (ey as f64) - origin.y;
                    let dz = (ez as f64) - origin.z;
                    let range = (dx * dx + dy * dy + dz * dz).sqrt();
                    if !range.is_finite() || range <= voxel_size {
                        continue;
                    }
                    let clear_range = max_range.min(range - voxel_size);
                    if clear_range <= 0.0 {
                        continue;
                    }
                    let scale = clear_range / range;
                    let far_key = self.make_key(
                        (origin.x + dx * scale) as f32,
                        (origin.y + dy * scale) as f32,
                        (origin.z + dz * scale) as f32,
                    );
                    min_rx = min_rx.min(far_key.x.clamp(min_allowed_x, max_allowed_x));
                    max_rx = max_rx.max(far_key.x.clamp(min_allowed_x, max_allowed_x));
                    min_ry = min_ry.min(far_key.y.clamp(min_allowed_y, max_allowed_y));
                    max_ry = max_ry.max(far_key.y.clamp(min_allowed_y, max_allowed_y));
                    min_rz = min_rz.min(far_key.z.clamp(min_allowed_z, max_allowed_z));
                    max_rz = max_rz.max(far_key.z.clamp(min_allowed_z, max_allowed_z));
                }

                let win_x0 = (min_rx - 1).max(min_allowed_x);
                let win_x1 = (max_rx + 1).min(max_allowed_x);
                let win_y0 = (min_ry - 1).max(min_allowed_y);
                let win_y1 = (max_ry + 1).min(max_allowed_y);
                let win_z0 = (min_rz - 1).max(min_allowed_z);
                let win_z1 = (max_rz + 1).min(max_allowed_z);

                self.hit_dilated_grid
                    .reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);
                self.free_seen_grid
                    .reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);

                let stamp_hit = |grid: &mut LocalBitGrid3D, hk: VoxelKey| {
                    let dx0 = (win_x0 as i64).max((hk.x as i64) - 1);
                    let dx1 = (win_x1 as i64).min((hk.x as i64) + 1);
                    if dx0 > dx1 {
                        return;
                    }
                    let dy0 = (win_y0 as i64).max((hk.y as i64) - 1);
                    let dy1 = (win_y1 as i64).min((hk.y as i64) + 1);
                    if dy0 > dy1 {
                        return;
                    }
                    let dz0 = (win_z0 as i64).max((hk.z as i64) - 1);
                    let dz1 = (win_z1 as i64).min((hk.z as i64) + 1);
                    if dz0 > dz1 {
                        return;
                    }
                    let bx0 = (dx0 - (win_x0 as i64)) as usize;
                    let bx1_end = ((dx1 - (win_x0 as i64)) as usize) + 1;
                    for z in (dz0 as i32)..=(dz1 as i32) {
                        let z_off = ((z - win_z0) as usize) * grid.stride_z;
                        for y in (dy0 as i32)..=(dy1 as i32) {
                            let row = z_off + ((y - win_y0) as usize) * grid.stride_y;
                            grid.set_range(row + bx0, row + bx1_end);
                        }
                    }
                };

                for &packed in &self.current_hit_keys.keys {
                    stamp_hit(&mut self.hit_dilated_grid, unpack_key(packed));
                }
                for &overflow_key in &self.current_hit_keys.overflow {
                    stamp_hit(&mut self.hit_dilated_grid, overflow_key);
                }
            }

            let mut i = 0usize;
            while i < count {
                let base = i * 4;
                let ex = xyzh[base];
                let ey = xyzh[base + 1];
                let ez = xyzh[base + 2];
                let eh = xyzh[base + 3];
                i += ray_stride;
                if !ex.is_finite() || !ey.is_finite() || !ez.is_finite() || !eh.is_finite() {
                    continue;
                }
                self.stats.raycast_rays += 1;
                if max_range <= 0.0 {
                    continue;
                }
                let dx = (ex as f64) - origin.x;
                let dy = (ey as f64) - origin.y;
                let dz = (ez as f64) - origin.z;
                let range = (dx * dx + dy * dy + dz * dz).sqrt();
                if !range.is_finite() || range <= voxel_size {
                    continue;
                }
                let clear_range = max_range.min(range - voxel_size);
                if clear_range <= 0.0 {
                    continue;
                }
                let inv_range = 1.0 / range;
                let ux = dx * inv_range;
                let uy = dy * inv_range;
                let uz = dz * inv_range;
                let mut r = voxel_size;
                while r < clear_range {
                    let x = (origin.x + ux * r) as f32;
                    let y = (origin.y + uy * r) as f32;
                    let z = (origin.z + uz * r) as f32;
                    let key = make_key_for_size(x, y, z, voxel_size);
                    if use_window && self.free_seen_grid.contains(key.x, key.y, key.z) {
                        let bit = self.free_seen_grid.bit_index(key.x, key.y, key.z);
                        if !self.free_seen_grid.test_and_set(bit) {
                            self.stats.raycast_voxels += 1;
                            if !self.hit_dilated_grid.test(bit) {
                                self.mark_free(key, stamp_s);
                            }
                        }
                    } else {
                        self.free_keys_scratch.push(key);
                    }
                    r += step;
                }
            }

            if !self.free_keys_scratch.is_empty() {
                self.free_keys_scratch.sort_unstable_by(|a, b| {
                    a.x.cmp(&b.x).then_with(|| a.y.cmp(&b.y)).then_with(|| a.z.cmp(&b.z))
                });
                self.free_keys_scratch.dedup();
                let n_free = self.free_keys_scratch.len();
                self.stats.raycast_voxels += n_free;
                for idx in 0..n_free {
                    let key = self.free_keys_scratch[idx];
                    if !self.has_neighbor_hit(key) {
                        self.mark_free(key, stamp_s);
                    }
                }
            }
            self.last_ray_clearing_s = stamp_s;
        }

        self.prune(stamp_s);
    }

    pub fn prune(&mut self, now_s: f64) {
        if self.last_prune_s >= 0.0
            && now_s >= self.last_prune_s
            && now_s - self.last_prune_s < PRUNE_INTERVAL_S
        {
            return;
        }
        self.last_prune_s = now_s;
        self.stats.prune_passes += 1;
        if self.config.decay_s <= 0.0 {
            self.refresh_stats();
            return;
        }
        let decay_s = self.config.decay_s;
        self.hit_cells.erase_if(|cell| {
            let age_source = if matches!(cell.state, CellState::Free | CellState::Cleared) {
                cell.last_free_s
            } else {
                cell.last_hit_s
            };
            age_source >= 0.0 && now_s - age_source > decay_s
        });
        self.free_cells.prune(now_s, decay_s);
        self.refresh_stats();
    }

    pub fn prepare_snapshot(&mut self, max_points: usize, now_s: f64) -> usize {
        self.prune(now_s);
        self.last_points_scratch.clear();
        if self.hit_cells.is_empty() {
            return 0;
        }
        let (origin_x, origin_y, origin_z) = if self.last_sensor_origin.valid != 0 {
            (
                self.last_sensor_origin.x,
                self.last_sensor_origin.y,
                self.last_sensor_origin.z,
            )
        } else {
            (0.0, 0.0, 0.0)
        };
        let point_distance_sq = |px: f32, py: f32, pz: f32| -> f64 {
            let dx = (px as f64) - origin_x;
            let dy = (py as f64) - origin_y;
            let dz = (pz as f64) - origin_z;
            dx * dx + dy * dy + dz * dz
        };
        let min_hits = self.config.min_hits;

        if self.inflation_steps == 0 {
            self.ranked_scratch.clear();
            self.ranked_scratch.reserve(self.stats.obstacle_cells);
            for entry in &self.hit_cells.entries {
                let cell = &entry.value;
                if is_obstacle(cell.state) && cell.hits >= min_hits {
                    self.ranked_scratch.push(RankedPoint {
                        pt: OutputPoint {
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            height: cell.height,
                        },
                        distance_squared: 0.0,
                    });
                }
            }
            for cell in self.hit_cells.overflow.values() {
                if is_obstacle(cell.state) && cell.hits >= min_hits {
                    self.ranked_scratch.push(RankedPoint {
                        pt: OutputPoint {
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            height: cell.height,
                        },
                        distance_squared: 0.0,
                    });
                }
            }
            if self.ranked_scratch.is_empty() {
                return 0;
            }
            if max_points == 0 || self.ranked_scratch.len() <= max_points {
                let n = self.ranked_scratch.len();
                self.last_points_scratch.reserve(n * 4);
                for item in &self.ranked_scratch {
                    self.last_points_scratch.push(item.pt.x);
                    self.last_points_scratch.push(item.pt.y);
                    self.last_points_scratch.push(item.pt.z);
                    self.last_points_scratch.push(item.pt.height);
                }
                return n;
            }
            for item in &mut self.ranked_scratch {
                item.distance_squared = point_distance_sq(item.pt.x, item.pt.y, item.pt.z);
            }
            self.ranked_scratch
                .select_nth_unstable_by(max_points - 1, |a, b| {
                    a.distance_squared.total_cmp(&b.distance_squared)
                });
            self.ranked_scratch[..max_points]
                .sort_by(|a, b| a.distance_squared.total_cmp(&b.distance_squared));
            self.last_points_scratch.reserve(max_points * 4);
            for item in &self.ranked_scratch[..max_points] {
                self.last_points_scratch.push(item.pt.x);
                self.last_points_scratch.push(item.pt.y);
                self.last_points_scratch.push(item.pt.z);
                self.last_points_scratch.push(item.pt.height);
            }
            return max_points;
        }

        let voxel_size_m = self.config.voxel_size_m;
        self.output_cells_scratch.clear();
        self.output_cells_scratch.reserve(self.hit_cells.size());
        let inflate_cell = |out_map: &mut FlatVoxelMap<OutputPoint>,
                            offsets: &[InflationOffset],
                            cell: &Cell| {
            if !is_obstacle(cell.state) || cell.hits < min_hits {
                return;
            }
            let base_key = make_key_for_size(cell.x, cell.y, cell.z, voxel_size_m);
            let base_x = cell.x as f64;
            let base_y = cell.y as f64;
            for off in offsets {
                let key = VoxelKey {
                    x: base_key.x + off.ix,
                    y: base_key.y + off.iy,
                    z: base_key.z,
                };
                let inflated = OutputPoint {
                    x: (base_x + off.dx_m) as f32,
                    y: (base_y + off.dy_m) as f32,
                    z: cell.z,
                    height: cell.height,
                };
                let (slot, inserted) = out_map.emplace(key, inflated);
                if !inserted && inflated.height > slot.height {
                    *slot = inflated;
                }
            }
        };

        for entry in &self.hit_cells.entries {
            inflate_cell(
                &mut self.output_cells_scratch,
                &self.inflation_offsets,
                &entry.value,
            );
        }
        for cell in self.hit_cells.overflow.values() {
            inflate_cell(
                &mut self.output_cells_scratch,
                &self.inflation_offsets,
                cell,
            );
        }
        if self.output_cells_scratch.is_empty() {
            return 0;
        }

        if max_points > 0 && self.output_cells_scratch.size() > max_points {
            self.reduced_cells_scratch.clear();
            let initial_ratio =
                ((self.output_cells_scratch.size() as f64) / (max_points as f64)).cbrt();
            let mut coarse_size = voxel_size_m * initial_ratio.max(1.0);
            for _attempt in 0..8 {
                self.reduced_cells_scratch.clear();
                self.reduced_cells_scratch
                    .reserve(self.output_cells_scratch.size().min(max_points * 2));
                let insert_reduced =
                    |red: &mut FlatVoxelMap<OutputPoint>, pt: OutputPoint, csize: f64| {
                        let key = make_key_for_size(pt.x, pt.y, pt.z, csize);
                        let (slot, inserted) = red.emplace(key, pt);
                        if !inserted {
                            let cand_dist = point_distance_sq(pt.x, pt.y, pt.z);
                            let ret_dist = point_distance_sq(slot.x, slot.y, slot.z);
                            if cand_dist < ret_dist
                                || (cand_dist == ret_dist && pt.height > slot.height)
                            {
                                *slot = pt;
                            }
                        }
                    };
                for entry in &self.output_cells_scratch.entries {
                    insert_reduced(&mut self.reduced_cells_scratch, entry.value, coarse_size);
                }
                for &pt in self.output_cells_scratch.overflow.values() {
                    insert_reduced(&mut self.reduced_cells_scratch, pt, coarse_size);
                }
                if self.reduced_cells_scratch.size() <= max_points {
                    std::mem::swap(
                        &mut self.output_cells_scratch,
                        &mut self.reduced_cells_scratch,
                    );
                    break;
                }
                coarse_size *= 1.25;
            }
        }

        let total_out = self.output_cells_scratch.size();
        let keep = if max_points == 0 {
            total_out
        } else {
            max_points.min(total_out)
        };
        if max_points > 0 && total_out > max_points {
            self.ranked_scratch.clear();
            self.ranked_scratch.reserve(total_out);
            for entry in &self.output_cells_scratch.entries {
                let pt = entry.value;
                self.ranked_scratch.push(RankedPoint {
                    pt,
                    distance_squared: point_distance_sq(pt.x, pt.y, pt.z),
                });
            }
            for &pt in self.output_cells_scratch.overflow.values() {
                self.ranked_scratch.push(RankedPoint {
                    pt,
                    distance_squared: point_distance_sq(pt.x, pt.y, pt.z),
                });
            }
            self.ranked_scratch.select_nth_unstable_by(keep - 1, |a, b| {
                a.distance_squared.total_cmp(&b.distance_squared)
            });
            self.ranked_scratch[..keep]
                .sort_by(|a, b| a.distance_squared.total_cmp(&b.distance_squared));
            self.last_points_scratch.reserve(keep * 4);
            for item in &self.ranked_scratch[..keep] {
                self.last_points_scratch.push(item.pt.x);
                self.last_points_scratch.push(item.pt.y);
                self.last_points_scratch.push(item.pt.z);
                self.last_points_scratch.push(item.pt.height);
            }
            return keep;
        }

        self.last_points_scratch.reserve(keep * 4);
        let mut added = 0usize;
        for entry in &self.output_cells_scratch.entries {
            if max_points > 0 && added >= keep {
                return added;
            }
            let pt = entry.value;
            self.last_points_scratch.push(pt.x);
            self.last_points_scratch.push(pt.y);
            self.last_points_scratch.push(pt.z);
            self.last_points_scratch.push(pt.height);
            added += 1;
        }
        for &pt in self.output_cells_scratch.overflow.values() {
            if max_points > 0 && added >= keep {
                return added;
            }
            self.last_points_scratch.push(pt.x);
            self.last_points_scratch.push(pt.y);
            self.last_points_scratch.push(pt.z);
            self.last_points_scratch.push(pt.height);
            added += 1;
        }
        added
    }

    pub fn prepare_snapshot_dynamic(&mut self, max_points: usize, now_s: f64) -> usize {
        self.prune(now_s);
        let _ = self.prepare_dynamic_clusters(0, now_s);
        self.last_points_scratch.clear();
        if self.current_dynamic_keys.is_empty() {
            return 0;
        }
        let dyn_total = self.current_dynamic_keys.size();
        let keep = if max_points == 0 {
            dyn_total
        } else {
            max_points.min(dyn_total)
        };
        self.last_points_scratch.reserve(keep * 4);
        let mut added = 0usize;
        for &packed in &self.current_dynamic_keys.keys {
            if max_points > 0 && added >= keep {
                return added;
            }
            if let Some(cell) = self.hit_cells.find_packed(packed) {
                self.last_points_scratch.push(cell.x);
                self.last_points_scratch.push(cell.y);
                self.last_points_scratch.push(cell.z);
                self.last_points_scratch.push(cell.height);
                added += 1;
            }
        }
        for &key in &self.current_dynamic_keys.overflow {
            if max_points > 0 && added >= keep {
                return added;
            }
            if let Some(cell) = self.hit_cells.find(key) {
                self.last_points_scratch.push(cell.x);
                self.last_points_scratch.push(cell.y);
                self.last_points_scratch.push(cell.z);
                self.last_points_scratch.push(cell.height);
                added += 1;
            }
        }
        added
    }

    pub fn prepare_snapshot_predicted_dynamic(&mut self, max_points: usize, now_s: f64) -> usize {
        self.last_points_scratch.clear();
        let prediction_budget = if max_points == 0 {
            MAX_DYNAMIC_PREDICTION_POINTS
        } else {
            MAX_DYNAMIC_PREDICTION_POINTS.min(max_points)
        };
        if prediction_budget == 0 {
            self.stats.predicted_points = 0;
            self.stats.prediction_clusters = 0;
            self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
            return 0;
        }

        let cluster_count = self.prepare_dynamic_clusters(MAX_PREDICTED_CLUSTERS, now_s);
        self.last_points_scratch
            .reserve(prediction_budget.min(cluster_count * 20) * 4);
        let mut added = 0usize;
        let mut predicted_clusters = 0usize;
        let mut budget_full = false;
        let min_speed = self.config.dynamic_min_speed_mps;
        let min_h = self.config.dynamic_min_height_m;
        let max_h = self.config.dynamic_max_height_m;

        for ci in 0..cluster_count {
            let cluster = self.last_clusters_scratch[ci];
            let speed = cluster.vx.hypot(cluster.vy);
            let h_f64 = cluster.height as f64;
            if !speed.is_finite()
                || speed < min_speed
                || !cluster.radius_xy.is_finite()
                || cluster.radius_xy < 0.0
                || !cluster.height.is_finite()
                || h_f64 < min_h
                || h_f64 > max_h
            {
                continue;
            }
            let mut dt = PREDICTION_STEP_S;
            while dt <= DYNAMIC_PREDICTION_HORIZON_S + 1e-9 {
                let x = (cluster.x + cluster.vx * dt) as f32;
                let y = (cluster.y + cluster.vy * dt) as f32;
                let z = (cluster.z + cluster.vz * dt) as f32;
                let extent = cluster.radius_xy as f32;
                let points: [[f32; 2]; 5] = [
                    [x, y],
                    [x + extent, y],
                    [x - extent, y],
                    [x, y + extent],
                    [x, y - extent],
                ];
                let mut cluster_added = false;
                for pt in &points {
                    if added >= prediction_budget {
                        budget_full = true;
                        break;
                    }
                    self.last_points_scratch.push(pt[0]);
                    self.last_points_scratch.push(pt[1]);
                    self.last_points_scratch.push(z);
                    self.last_points_scratch.push(cluster.height);
                    added += 1;
                    cluster_added = true;
                }
                if cluster_added && dt == PREDICTION_STEP_S {
                    predicted_clusters += 1;
                }
                if budget_full {
                    break;
                }
                dt += PREDICTION_STEP_S;
            }
            if budget_full {
                break;
            }
        }
        self.stats.predicted_points = added;
        self.stats.prediction_clusters = predicted_clusters;
        self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
        added
    }

    pub fn prepare_predicted_volumes(&mut self, now_s: f64) -> usize {
        let cluster_count = self.prepare_dynamic_clusters(MAX_PREDICTED_CLUSTERS, now_s);
        self.last_volumes_scratch.clear();
        let min_speed = self.config.dynamic_min_speed_mps;
        let max_speed = self.config.dynamic_max_speed_mps;
        let half_voxel = self.config.voxel_size_m * 0.5;
        for ci in 0..cluster_count {
            let cluster = self.last_clusters_scratch[ci];
            let speed = cluster.vx.hypot(cluster.vy);
            if !speed.is_finite() || speed < min_speed || speed > max_speed {
                continue;
            }
            let dz = cluster.vz * DYNAMIC_PREDICTION_HORIZON_S;
            self.last_volumes_scratch.push(LtPredictedVolume {
                start: [cluster.x, cluster.y, cluster.z],
                end: [
                    cluster.x + cluster.vx * DYNAMIC_PREDICTION_HORIZON_S,
                    cluster.y + cluster.vy * DYNAMIC_PREDICTION_HORIZON_S,
                    cluster.z + dz,
                ],
                radius: cluster.radius_xy + half_voxel,
                min_z: cluster.min_z + dz.min(0.0) - half_voxel,
                max_z: cluster.max_z + dz.max(0.0) + half_voxel,
            });
        }
        self.stats.prediction_clusters = self.last_volumes_scratch.len();
        self.stats.prediction_horizon_s = DYNAMIC_PREDICTION_HORIZON_S;
        self.last_volumes_scratch.len()
    }

    pub fn query(&self, x: f32, y: f32, z: f32, now_s: f64) -> LtMotionCellQuery {
        let key = self.make_key(x, y, z);
        if let Some(cell) = self.hit_cells.find(key) {
            if self.is_stale(cell, now_s) {
                return LtMotionCellQuery::default();
            }
            return LtMotionCellQuery {
                state: cell.state as i32,
                x: cell.x,
                y: cell.y,
                z: cell.z,
                height: cell.height,
                hits: cell.hits,
                hit_frames: cell.hit_frames,
                free_frames: cell.free_frames,
                last_hit_s: cell.last_hit_s,
                last_free_s: cell.last_free_s,
            };
        }
        if let Some(free_cell) = self.free_cells.find(key) {
            if self.config.decay_s > 0.0
                && free_cell.last_free_s >= 0.0
                && now_s - free_cell.last_free_s > self.config.decay_s
            {
                return LtMotionCellQuery::default();
            }
            let voxel = self.config.voxel_size_m as f32;
            return LtMotionCellQuery {
                state: CellState::Free as i32,
                x: ((key.x as f32) + 0.5) * voxel,
                y: ((key.y as f32) + 0.5) * voxel,
                z: ((key.z as f32) + 0.5) * voxel,
                height: 0.0,
                hits: 0,
                hit_frames: 0,
                free_frames: free_cell.free_frames,
                last_hit_s: -1.0,
                last_free_s: free_cell.last_free_s,
            };
        }
        LtMotionCellQuery::default()
    }

    pub fn prepare_dynamic_clusters(&mut self, max_clusters: usize, now_s: f64) -> usize {
        self.prune(now_s);
        self.last_clusters_scratch.clear();
        if self.current_stamp_s >= 0.0
            && now_s >= self.current_stamp_s
            && now_s - self.current_stamp_s > self.config.dynamic_track_ttl_s
        {
            self.current_dynamic_keys.clear();
            self.cluster_tracks.clear();
            self.last_dynamic_clusters.clear();
            self.stats.dynamic_cells = 0;
            return 0;
        }
        if same_frame(self.last_cluster_update_s, self.current_stamp_s) {
            let keep = if max_clusters == 0 {
                self.last_dynamic_clusters.len()
            } else {
                max_clusters.min(self.last_dynamic_clusters.len())
            };
            self.last_clusters_scratch
                .extend_from_slice(&self.last_dynamic_clusters[..keep]);
            return keep;
        }

        self.last_cluster_update_s = self.current_stamp_s;
        self.current_dynamic_keys.clear();
        self.last_dynamic_clusters.clear();

        self.candidate_nodes_scratch.clear();
        self.candidate_nodes_scratch
            .reserve(self.current_hit_keys.size());
        self.candidate_index_scratch.clear();
        self.candidate_index_scratch
            .reserve(self.current_hit_keys.size());

        let cur_stamp = self.current_stamp_s;
        let dyn_min_h = self.config.dynamic_min_height_m;
        let dyn_max_h = self.config.dynamic_max_height_m;

        for &packed in &self.current_hit_keys.keys {
            if let Some(cell) = self.hit_cells.find_packed(packed) {
                let dh = cell.dynamic_height as f64;
                if is_obstacle(cell.state)
                    && same_frame(cell.last_hit_s, cur_stamp)
                    && dh >= dyn_min_h
                    && dh <= dyn_max_h
                {
                    let key = unpack_key(packed);
                    let node_idx = self.candidate_nodes_scratch.len() as u32;
                    if self.candidate_index_scratch.emplace(key, node_idx).1 {
                        self.candidate_nodes_scratch.push(CandidateNode {
                            key,
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            dynamic_height: cell.dynamic_height,
                            entered_free_this_frame: same_frame(
                                cell.entered_free_space_s,
                                cur_stamp,
                            ),
                            visited: false,
                            in_grid: false,
                        });
                    }
                }
            }
        }
        for &key in &self.current_hit_keys.overflow {
            if let Some(cell) = self.hit_cells.find(key) {
                let dh = cell.dynamic_height as f64;
                if is_obstacle(cell.state)
                    && same_frame(cell.last_hit_s, cur_stamp)
                    && dh >= dyn_min_h
                    && dh <= dyn_max_h
                {
                    let node_idx = self.candidate_nodes_scratch.len() as u32;
                    if self.candidate_index_scratch.emplace(key, node_idx).1 {
                        self.candidate_nodes_scratch.push(CandidateNode {
                            key,
                            x: cell.x,
                            y: cell.y,
                            z: cell.z,
                            dynamic_height: cell.dynamic_height,
                            entered_free_this_frame: same_frame(
                                cell.entered_free_space_s,
                                cur_stamp,
                            ),
                            visited: false,
                            in_grid: false,
                        });
                    }
                }
            }
        }

        struct Candidate {
            cluster: LtDynamicCluster,
            members: Vec<u32>,
            prior_free_cells: usize,
            support: SupportProfile,
        }
        let mut candidates: Vec<Candidate> = Vec::new();

        if !self.candidate_nodes_scratch.is_empty() {
            let first_key = self.candidate_nodes_scratch[0].key;
            let mut min_x = first_key.x;
            let mut max_x = first_key.x;
            let mut min_y = first_key.y;
            let mut max_y = first_key.y;
            let mut min_z = first_key.z;
            let mut max_z = first_key.z;
            for node in &self.candidate_nodes_scratch {
                min_x = min_x.min(node.key.x);
                max_x = max_x.max(node.key.x);
                min_y = min_y.min(node.key.y);
                max_y = max_y.max(node.key.y);
                min_z = min_z.min(node.key.z);
                max_z = max_z.max(node.key.z);
            }
            let span_x = (max_x as i64) - (min_x as i64) + 1;
            let span_y = (max_y as i64) - (min_y as i64) + 1;
            let span_z = (max_z as i64) - (min_z as i64) + 1;
            let mut gx0 = min_x;
            let mut gx1 = max_x;
            let mut gy0 = min_y;
            let mut gy1 = max_y;
            let mut gz0 = min_z;
            let mut gz1 = max_z;
            let mut use_grid = true;
            let mut all_in_grid = true;
            if min_x.abs() > SAFE_WINDOW_COORD_LIMIT
                || max_x.abs() > SAFE_WINDOW_COORD_LIMIT
                || min_y.abs() > SAFE_WINDOW_COORD_LIMIT
                || max_y.abs() > SAFE_WINDOW_COORD_LIMIT
                || min_z.abs() > SAFE_WINDOW_COORD_LIMIT
                || max_z.abs() > SAFE_WINDOW_COORD_LIMIT
            {
                use_grid = false;
                all_in_grid = false;
            } else if span_x > (MAX_CAND_GRID_XY as i64)
                || span_y > (MAX_CAND_GRID_XY as i64)
                || span_z > (MAX_CAND_GRID_Z as i64)
            {
                all_in_grid = false;
                let anchor = if self.last_sensor_origin.valid != 0 {
                    self.make_key(
                        self.last_sensor_origin.x as f32,
                        self.last_sensor_origin.y as f32,
                        self.last_sensor_origin.z as f32,
                    )
                } else {
                    first_key
                };
                let cx = anchor.x.clamp(min_x, max_x);
                let cy = anchor.y.clamp(min_y, max_y);
                let cz = anchor.z.clamp(min_z, max_z);
                gx0 = min_x.max(cx - MAX_CAND_GRID_XY / 2);
                gx1 = max_x.min(gx0 + MAX_CAND_GRID_XY - 1);
                gy0 = min_y.max(cy - MAX_CAND_GRID_XY / 2);
                gy1 = max_y.min(gy0 + MAX_CAND_GRID_XY - 1);
                gz0 = min_z.max(cz - MAX_CAND_GRID_Z / 2);
                gz1 = max_z.min(gz0 + MAX_CAND_GRID_Z - 1);
            }
            if use_grid {
                self.candidate_grid.reset(gx0, gx1, gy0, gy1, gz0, gz1);
                for node in &mut self.candidate_nodes_scratch {
                    if self.candidate_grid.contains(node.key.x, node.key.y, node.key.z) {
                        let bit = self
                            .candidate_grid
                            .bit_index(node.key.x, node.key.y, node.key.z);
                        self.candidate_grid.set(bit);
                        node.in_grid = true;
                    }
                }
            }

            let node_count = self.candidate_nodes_scratch.len();
            for start_i in 0..node_count {
                if self.candidate_nodes_scratch[start_i].visited {
                    continue;
                }
                self.candidate_nodes_scratch[start_i].visited = true;
                if self.candidate_nodes_scratch[start_i].in_grid {
                    let sk = self.candidate_nodes_scratch[start_i].key;
                    let bit = self.candidate_grid.bit_index(sk.x, sk.y, sk.z);
                    self.candidate_grid.clear_bit(bit);
                }
                self.cluster_queue_scratch.clear();
                self.cluster_queue_scratch.push(start_i as u32);
                let mut q_head = 0usize;
                let mut sx = 0.0f64;
                let mut sy = 0.0f64;
                let mut sz = 0.0f64;
                let mut members = Vec::new();
                let mut prior_free_cells = 0usize;

                while q_head < self.cluster_queue_scratch.len() {
                    let u = self.cluster_queue_scratch[q_head] as usize;
                    q_head += 1;
                    let unode = self.candidate_nodes_scratch[u];
                    let key = unode.key;
                    sx += unode.x as f64;
                    sy += unode.y as f64;
                    sz += unode.z as f64;
                    members.push(u as u32);
                    if unode.entered_free_this_frame {
                        prior_free_cells += 1;
                    }
                    if use_grid {
                        let nx0_i = (gx0 as i64).max((key.x as i64) - 2);
                        let nx1_i = (gx1 as i64).min((key.x as i64) + 2);
                        let ny0_i = (gy0 as i64).max((key.y as i64) - 2);
                        let ny1_i = (gy1 as i64).min((key.y as i64) + 2);
                        let nz0_i = (gz0 as i64).max((key.z as i64) - 2);
                        let nz1_i = (gz1 as i64).min((key.z as i64) + 2);
                        if nx0_i <= nx1_i && ny0_i <= ny1_i && nz0_i <= nz1_i {
                            let nx0 = nx0_i as i32;
                            let x_count = (nx1_i - nx0_i + 1) as u32;
                            let rel_x0 = (nx0 - gx0) as usize;
                            for nz in (nz0_i as i32)..=(nz1_i as i32) {
                                let z_off = ((nz - gz0) as usize) * self.candidate_grid.stride_z;
                                for ny in (ny0_i as i32)..=(ny1_i as i32) {
                                    let base_bit = z_off
                                        + ((ny - gy0) as usize) * self.candidate_grid.stride_y
                                        + rel_x0;
                                    let mut mask =
                                        self.candidate_grid.extract_small(base_bit, x_count);
                                    while mask != 0 {
                                        let bit = mask.trailing_zeros();
                                        mask &= mask - 1;
                                        self.candidate_grid.clear_bit(base_bit + (bit as usize));
                                        let next = VoxelKey {
                                            x: nx0 + (bit as i32),
                                            y: ny,
                                            z: nz,
                                        };
                                        if let Some(&v_u32) = self.candidate_index_scratch.find(next)
                                        {
                                            let v = v_u32 as usize;
                                            if !self.candidate_nodes_scratch[v].visited {
                                                self.candidate_nodes_scratch[v].visited = true;
                                                self.cluster_queue_scratch.push(v_u32);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if !all_in_grid {
                        for dx in -2..=2 {
                            for dy in -2..=2 {
                                for dz in -2..=2 {
                                    if dx == 0 && dy == 0 && dz == 0 {
                                        continue;
                                    }
                                    let next = VoxelKey {
                                        x: key.x + dx,
                                        y: key.y + dy,
                                        z: key.z + dz,
                                    };
                                    if use_grid
                                        && self.candidate_grid.contains(next.x, next.y, next.z)
                                    {
                                        continue;
                                    }
                                    if let Some(&v_u32) = self.candidate_index_scratch.find(next) {
                                        let v = v_u32 as usize;
                                        if !self.candidate_nodes_scratch[v].visited {
                                            self.candidate_nodes_scratch[v].visited = true;
                                            self.cluster_queue_scratch.push(v_u32);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                if members.len() < self.config.dynamic_min_cells {
                    continue;
                }
                let inv_m = 1.0 / (members.len() as f64);
                let cx = sx * inv_m;
                let cy = sy * inv_m;
                let cz = sz * inv_m;
                let mut support = SupportProfile {
                    max_proj: [f64::NEG_INFINITY; 16],
                    cx,
                    cy,
                };
                let mut radius_xy = 0.0f64;
                let mut height = 0.0f32;
                let mut c_min_z = f64::INFINITY;
                let mut c_max_z = f64::NEG_INFINITY;
                for &m_idx in &members {
                    let mnode = self.candidate_nodes_scratch[m_idx as usize];
                    let mx = mnode.x as f64;
                    let my = mnode.y as f64;
                    let mz = mnode.z as f64;
                    for d in 0..16 {
                        let proj = mx * SUPPORT_DIRECTIONS[d][0] + my * SUPPORT_DIRECTIONS[d][1];
                        support.max_proj[d] = support.max_proj[d].max(proj);
                    }
                    radius_xy = radius_xy.max((mx - cx).hypot(my - cy));
                    height = height.max(mnode.dynamic_height);
                    c_min_z = c_min_z.min(mz);
                    c_max_z = c_max_z.max(mz);
                }
                candidates.push(Candidate {
                    cluster: LtDynamicCluster {
                        id: 0,
                        cells: members.len(),
                        x: cx,
                        y: cy,
                        z: cz,
                        vx: 0.0,
                        vy: 0.0,
                        vz: 0.0,
                        age_s: 0.0,
                        confidence: 0.0,
                        radius_xy,
                        min_z: c_min_z,
                        max_z: c_max_z,
                        height,
                    },
                    members,
                    prior_free_cells,
                    support,
                });
            }
        }

        candidates.sort_by(|a, b| b.cluster.cells.cmp(&a.cluster.cells));

        let mut matched = vec![false; self.cluster_tracks.len()];
        let mut next_tracks = Vec::with_capacity(candidates.len() + self.cluster_tracks.len());

        for mut candidate in candidates {
            let cluster = &mut candidate.cluster;
            let min_free_req = ((0.05 * (cluster.cells as f64)).ceil() as usize).max(2);
            let has_free_evidence = candidate.prior_free_cells >= min_free_req;

            let mut best_distance = f64::INFINITY;
            let mut best_index = self.cluster_tracks.len();
            for (i, trk) in self.cluster_tracks.iter().enumerate() {
                if matched[i] {
                    continue;
                }
                let predict_dt = (cur_stamp - trk.last_seen_s).max(0.0);
                let dx = cluster.x - (trk.x + trk.vx * predict_dt);
                let dy = cluster.y - (trk.y + trk.vy * predict_dt);
                let dz = cluster.z - (trk.z + trk.vz * predict_dt);
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                if dist < best_distance {
                    best_distance = dist;
                    best_index = i;
                }
            }

            let mut track = ClusterTrack::default();
            if best_index < self.cluster_tracks.len()
                && best_distance <= self.config.dynamic_match_distance_m
            {
                let previous = &self.cluster_tracks[best_index];
                matched[best_index] = true;
                let dt = (cur_stamp - previous.last_seen_s).max(1e-3);
                let raw_vx = (cluster.x - previous.x) / dt;
                let raw_vy = (cluster.y - previous.y) / dt;
                let raw_vz = (cluster.z - previous.z) / dt;
                let raw_speed = raw_vx.hypot(raw_vy);
                let previous_speed = previous.vx.hypot(previous.vy);
                cluster.vx = if previous.observations > 1 {
                    0.5 * previous.vx + 0.5 * raw_vx
                } else {
                    raw_vx
                };
                cluster.vy = if previous.observations > 1 {
                    0.5 * previous.vy + 0.5 * raw_vy
                } else {
                    raw_vy
                };
                cluster.vz = if previous.observations > 1 {
                    0.5 * previous.vz + 0.5 * raw_vz
                } else {
                    raw_vz
                };
                let direction_cos = if previous_speed > 1e-6 && raw_speed > 1e-6 {
                    (previous.vx * raw_vx + previous.vy * raw_vy) / (previous_speed * raw_speed)
                } else {
                    1.0
                };
                // An already-confirmed actor making a sharp turn (>~72 deg juke) should keep its
                // track and snap velocity to the new heading instead of dropping out for 4 frames.
                let confirmed_turn = previous.confirmed
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_speed <= self.config.dynamic_max_speed_mps
                    && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps
                    && direction_cos < self.config.dynamic_min_dir_cos;
                if confirmed_turn {
                    cluster.vx = raw_vx;
                    cluster.vy = raw_vy;
                    cluster.vz = raw_vz;
                }
                let plausible_xy = confirmed_turn
                    || (cluster.vx.hypot(cluster.vy) >= self.config.dynamic_min_speed_mps
                        && raw_speed <= self.config.dynamic_max_speed_mps
                        && (previous.moving_frames == 0
                            || direction_cos >= self.config.dynamic_min_dir_cos));
                if previous.confirmed
                    && plausible_xy
                    && raw_speed >= self.config.dynamic_min_speed_mps
                    && raw_vz.abs() > self.config.dynamic_max_z_speed_mps
                {
                    matched[best_index] = false;
                    continue;
                }
                let plausible_motion =
                    plausible_xy && raw_vz.abs() <= self.config.dynamic_max_z_speed_mps;
                cluster.id = previous.id;
                cluster.age_s = previous.age_s + dt;
                track.id = previous.id;
                track.age_s = cluster.age_s;
                track.observations = previous.observations + 1;
                track.moving_frames = if plausible_motion {
                    previous.moving_frames + 1
                } else {
                    0
                };
                track.free_evidence_frames = (if plausible_motion {
                    previous.free_evidence_frames
                } else {
                    0
                }) + u32::from(has_free_evidence);
                if confirmed_turn {
                    if let Some(&prev_sup) = previous.support_history.back() {
                        track.support_history.push_back(prev_sup);
                    }
                    track.support_history.push_back(candidate.support);
                } else if plausible_motion {
                    track.support_history = previous.support_history.clone();
                    track.support_history.push_back(candidate.support);
                    while track.support_history.len() > (self.config.dynamic_confirm_frames as usize)
                    {
                        track.support_history.pop_front();
                    }
                } else {
                    track.support_history.push_back(candidate.support);
                }
                let required_motion_frames = self.config.dynamic_confirm_frames - 1;
                let support_translated = if previous.confirmed
                    && plausible_motion
                    && track.support_history.len() < (self.config.dynamic_confirm_frames as usize)
                {
                    // Preserve continuity for 1-2 frames while support history refills after a turn.
                    true
                } else {
                    track.support_history.len() >= (self.config.dynamic_confirm_frames as usize)
                        && has_rigid_shift(
                            track.support_history.front().unwrap(),
                            track.support_history.back().unwrap(),
                            self.config.voxel_size_m,
                        )
                };
                track.confirmed = track.observations >= self.config.dynamic_confirm_frames
                    && track.moving_frames >= required_motion_frames
                    && track.free_evidence_frames >= self.config.dynamic_free_min_frames
                    && support_translated;
            } else {
                cluster.id = self.next_cluster_id;
                self.next_cluster_id = self.next_cluster_id.wrapping_add(1);
                cluster.age_s = 0.0;
                track.id = cluster.id;
                track.age_s = 0.0;
                track.observations = 1;
                track.moving_frames = 0;
                track.free_evidence_frames = u32::from(has_free_evidence);
                track.confirmed = false;
                track.support_history.push_back(candidate.support);
            }
            track.x = cluster.x;
            track.y = cluster.y;
            track.z = cluster.z;
            track.vx = cluster.vx;
            track.vy = cluster.vy;
            track.vz = cluster.vz;
            track.last_seen_s = cur_stamp;
            if track.confirmed {
                cluster.confidence = (0.5 * (cluster.cells as f64)
                    / (self.config.dynamic_min_cells as f64)
                    + 0.5 * (track.observations as f64)
                        / (self.config.dynamic_confirm_frames as f64))
                    .min(1.0);
                track.confidence = cluster.confidence;
                self.last_dynamic_clusters.push(*cluster);
                for &m_idx in &candidate.members {
                    self.current_dynamic_keys
                        .insert(self.candidate_nodes_scratch[m_idx as usize].key);
                }
            }
            track.cells = cluster.cells;
            track.radius_xy = cluster.radius_xy;
            track.height = cluster.height;
            track.min_z = cluster.min_z;
            track.max_z = cluster.max_z;
            next_tracks.push(track);
        }

        for (i, trk) in self.cluster_tracks.iter().enumerate() {
            if i < matched.len() && matched[i] {
                continue;
            }
            let unseen_s = (cur_stamp - trk.last_seen_s).max(0.0);
            if unseen_s <= self.config.dynamic_track_ttl_s + 1e-9 {
                next_tracks.push(trk.clone());
                if trk.confirmed {
                    let ttl = self.config.dynamic_track_ttl_s.max(1e-6);
                    let confidence_scale = (1.0 - unseen_s / ttl).clamp(0.0, 1.0);
                    self.last_dynamic_clusters.push(LtDynamicCluster {
                        id: trk.id,
                        cells: trk.cells,
                        x: trk.x + trk.vx * unseen_s,
                        y: trk.y + trk.vy * unseen_s,
                        z: trk.z + trk.vz * unseen_s,
                        vx: trk.vx,
                        vy: trk.vy,
                        vz: trk.vz,
                        age_s: trk.age_s + unseen_s,
                        confidence: trk.confidence * confidence_scale,
                        radius_xy: trk.radius_xy,
                        min_z: trk.min_z + trk.vz * unseen_s,
                        max_z: trk.max_z + trk.vz * unseen_s,
                        height: trk.height,
                    });
                }
            }
        }

        self.cluster_tracks = next_tracks;
        self.last_dynamic_clusters
            .sort_by(|a, b| b.cells.cmp(&a.cells));
        self.stats.dynamic_cells = self.current_dynamic_keys.size();

        let keep = if max_clusters == 0 {
            self.last_dynamic_clusters.len()
        } else {
            max_clusters.min(self.last_dynamic_clusters.len())
        };
        self.last_clusters_scratch
            .extend_from_slice(&self.last_dynamic_clusters[..keep]);
        keep
    }

    pub fn clear(&mut self) {
        self.hit_cells.clear();
        self.free_cells.clear();
        self.output_cells_scratch.clear();
        self.reduced_cells_scratch.clear();
        self.ranked_scratch.clear();
        self.current_hit_keys.clear();
        self.hit_dilated_grid.clear();
        self.free_seen_grid.clear();
        self.free_keys_scratch.clear();
        self.current_dynamic_keys.clear();
        self.candidate_nodes_scratch.clear();
        self.candidate_index_scratch.clear();
        self.candidate_grid.clear();
        self.cluster_queue_scratch.clear();
        self.cluster_tracks.clear();
        self.last_dynamic_clusters.clear();
        self.last_points_scratch.clear();
        self.last_clusters_scratch.clear();
        self.last_volumes_scratch.clear();
        self.last_ray_clearing_s = -1.0;
        self.last_prune_s = -1.0;
        self.current_stamp_s = -1.0;
        self.last_cluster_update_s = -1.0;
        self.next_cluster_id = 1;
        self.last_sensor_origin = LtSensorOrigin::default();
        self.stats = LtMotionLayerStats::default();
    }

    #[inline]
    pub fn size(&self) -> usize {
        self.stats.obstacle_cells
    }

    #[inline]
    pub fn stats(&self) -> LtMotionLayerStats {
        self.stats
    }

    #[inline]
    pub fn dynamic_clusters(&self) -> &[LtDynamicCluster] {
        &self.last_clusters_scratch
    }

    #[inline]
    pub fn predicted_volumes(&self) -> &[LtPredictedVolume] {
        &self.last_volumes_scratch
    }

    fn refresh_stats(&mut self) {
        let raycast_rays = self.stats.raycast_rays;
        let raycast_voxels = self.stats.raycast_voxels;
        let ray_cleared_cells = self.stats.ray_cleared_cells;
        let prune_passes = self.stats.prune_passes;
        let mut s = LtMotionLayerStats {
            raycast_rays,
            raycast_voxels,
            ray_cleared_cells,
            prune_passes,
            free_cells: self.free_cells.size(),
            cells: self.hit_cells.size() + self.free_cells.size(),
            dynamic_cells: self.current_dynamic_keys.size(),
            ..LtMotionLayerStats::default()
        };
        let mut tally = |cell: &Cell| match cell.state {
            CellState::Free => s.free_cells += 1,
            CellState::Occupied => {
                s.occupied_cells += 1;
                s.obstacle_cells += 1;
            }
            CellState::Static => {
                s.static_cells += 1;
                s.obstacle_cells += 1;
            }
            CellState::Cleared => s.cleared_cells += 1,
            CellState::Unknown => s.unknown_cells += 1,
        };
        for entry in &self.hit_cells.entries {
            tally(&entry.value);
        }
        for cell in self.hit_cells.overflow.values() {
            tally(cell);
        }
        self.stats = s;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn dynamic_cluster_confirmation_and_prediction_roundtrip() {
        let mut cfg = LtMotionLayerConfig::default();
        cfg.voxel_size_m = 0.10;
        cfg.decay_s = 10.0;
        cfg.inflation_radius_m = 0.0;
        cfg.ray_clear_max_range_m = 4.0;
        cfg.ray_clearing_interval_s = 0.0;
        cfg.max_clearing_rays = 100;
        cfg.min_hits = 1;
        cfg.static_min_frames = 10;
        cfg.free_min_frames = 1;
        cfg.static_free_min_frames = 3;
        cfg.dynamic_min_cells = 3;
        cfg.dynamic_free_min_frames = 2;
        cfg.dynamic_confirm_frames = 3;
        cfg.dynamic_min_speed_mps = 0.2;
        cfg.dynamic_max_speed_mps = 2.0;

        let mut layer = MotionLayer::new(cfg);
        let origin = LtSensorOrigin {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            valid: 1,
        };
        let mut free_rays = Vec::new();
        for &tx in &[1.0_f32, 1.1, 1.2, 1.3] {
            for i in 0..4 {
                let ty = 0.10 * (i as f32);
                free_rays.extend_from_slice(&[3.0, ty * 3.0 / tx, 0.0, 0.4]);
            }
        }
        for s in [0.1, 0.2, 0.3] {
            layer.update_from_scan(origin, &free_rays, s, None);
        }
        let make_cluster = |x: f32| -> [f32; 16] {
            [
                x, 0.00, 0.0, 0.4, x, 0.10, 0.0, 0.4, x, 0.20, 0.0, 0.4, x, 0.30, 0.0, 0.4,
            ]
        };
        layer.update_from_scan(origin, &make_cluster(1.0), 1.0, None);
        assert_eq!(layer.prepare_dynamic_clusters(8, 1.0), 0);
        layer.update_from_scan(origin, &make_cluster(1.1), 1.1, None);
        assert_eq!(layer.prepare_dynamic_clusters(8, 1.1), 0);
        layer.update_from_scan(origin, &make_cluster(1.2), 1.2, None);
        assert_eq!(layer.prepare_dynamic_clusters(8, 1.2), 1);
        assert!(layer.last_clusters_scratch[0].vx > 0.5);
        assert_eq!(layer.prepare_predicted_volumes(1.2), 1);
        assert_eq!(layer.prepare_snapshot_predicted_dynamic(7, 1.2), 7);
    }

    // Confirmed dynamic actor making a sudden 90 deg juke stays tracked and snaps velocity immediately.
    #[test]
    fn sharp_juke_keeps_track_confirmed() {
        let mut cfg = LtMotionLayerConfig::default();
        cfg.voxel_size_m = 0.08;
        cfg.decay_s = 10.0;
        cfg.ray_clear_max_range_m = 4.0;
        cfg.max_clearing_rays = 256;
        cfg.dynamic_min_cells = 4;
        cfg.dynamic_free_min_frames = 2;
        cfg.dynamic_confirm_frames = 3;
        cfg.dynamic_min_speed_mps = 0.25;
        cfg.dynamic_max_speed_mps = 2.5;

        let mut layer = MotionLayer::new(cfg);
        let origin = LtSensorOrigin { x: 0.0, y: 0.0, z: 0.4, valid: 1 };
        let mut free_rays = Vec::new();
        for iy in -12..=12 {
            let y = iy as f32 * 0.08;
            for iz in 2..=6 {
                free_rays.extend_from_slice(&[3.5, y, iz as f32 * 0.08, iz as f32 * 0.08]);
            }
        }
        for s in [0.1, 0.2, 0.3] {
            layer.update_from_scan(origin, &free_rays, s, None);
        }
        let make_box = |cx: f32, cy: f32| -> Vec<f32> {
            let mut pts = Vec::new();
            for dx in [-0.08_f32, 0.0, 0.08] {
                for dy in [-0.08_f32, 0.0, 0.08] {
                    pts.extend_from_slice(&[cx + dx, cy + dy, 0.32, 0.32]);
                }
            }
            pts
        };
        // Move -X for 3 frames to confirm track.
        for (k, x) in [2.4_f32, 2.3, 2.2].iter().enumerate() {
            let t = 1.0 + k as f64 * 0.1;
            layer.update_from_scan(origin, &make_box(*x, 0.0), t, None);
            let _ = layer.prepare_dynamic_clusters(8, t);
        }
        assert_eq!(layer.dynamic_clusters().len(), 1, "should confirm before juke");

        // Sudden 90 deg juke along -Y: must NOT drop track for 0.4 s and must snap vy < -0.5.
        for (k, y) in [-0.10_f32, -0.20, -0.30, -0.40].iter().enumerate() {
            let t = 1.3 + k as f64 * 0.1;
            layer.update_from_scan(origin, &make_box(2.2, *y), t, None);
            let n = layer.prepare_dynamic_clusters(8, t);
            assert_eq!(n, 1, "90 deg juke dropped confirmed track at step {k}");
            let c = layer.dynamic_clusters()[0];
            assert!(
                c.vy < -0.5 && c.vx.abs() < 0.25,
                "velocity should snap to -Y at step {k}: vx={:.2} vy={:.2}",
                c.vx,
                c.vy
            );
            assert_eq!(layer.prepare_predicted_volumes(t), 1);
        }
    }

    #[test]
    fn bench_20k_lidar_scan_pipeline() {
        let mut cfg = LtMotionLayerConfig::default();
        cfg.inflation_radius_m = 0.12;
        let mut layer = MotionLayer::new(cfg);
        let origin = LtSensorOrigin {
            x: 0.0,
            y: 0.0,
            z: 0.5,
            valid: 1,
        };
        let count = 20_000usize;
        let mut points = Vec::with_capacity(count * 4);
        for i in 0..count {
            let x = ((i % 160) as f32) * 0.08 - 6.4;
            let y = (((i / 160) % 160) as f32) * 0.08 - 6.4;
            let z = ((i / 25600) as f32) * 0.12 + 0.2;
            points.extend_from_slice(&[x, y, z, z]);
        }
        // Warmup 2 frames
        for f in 0..2 {
            let s = 1.0 + (f as f64) * 0.1;
            layer.update_from_scan(origin, &points, s, None);
            let _ = layer.prepare_dynamic_clusters(32, s);
            let _ = layer.prepare_snapshot(20_000, s);
            let _ = layer.prepare_snapshot_predicted_dynamic(MAX_DYNAMIC_PREDICTION_POINTS, s);
            let _ = layer.prepare_predicted_volumes(s);
        }
        let frames = 20usize;
        let t0 = Instant::now();
        for f in 0..frames {
            let s = 10.0 + (f as f64) * 0.1;
            layer.update_from_scan(origin, &points, s, None);
            let _ = layer.prepare_dynamic_clusters(32, s);
            let _ = layer.prepare_snapshot(20_000, s);
            let _ = layer.prepare_snapshot_predicted_dynamic(MAX_DYNAMIC_PREDICTION_POINTS, s);
            let _ = layer.prepare_predicted_volumes(s);
        }
        let ms_per_frame = t0.elapsed().as_secs_f64() * 1e3 / (frames as f64);
        println!(
            "[motion_layer bench] 20k LiDAR frame full pipeline: {ms_per_frame:.3} ms/frame \
             (cells={}, obstacles={}, rays={})",
            layer.stats().cells,
            layer.stats().obstacle_cells,
            layer.stats().raycast_rays
        );
        assert!(layer.size() > 0);
    }
}
