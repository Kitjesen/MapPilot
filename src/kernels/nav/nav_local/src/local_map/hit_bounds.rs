//! Sharded sub-voxel hit AABB bounds table for precise overhang and stair heights.

use super::RayTarget;

pub(super) const HIT_SCAN_MASK: u32 = (1u32 << 26) - 1;
pub(super) const HIT_FREE_SHIFT: u32 = 26;
pub(super) const HIT_SCAN_REBASE_AT: u64 = 60_000_000;
pub(super) const HIT_SCAN_REBASE_STEP: u64 = 30_000_000;

#[inline(always)]
pub(super) fn hit_hash(phys: u32) -> u32 {
    let h = phys.wrapping_mul(0x9e37_79b1);
    h ^ (h >> 16)
}

#[inline(always)]
pub(super) fn hit_meta_pack(phys: u32, scan_and_mask: u32) -> u64 {
    ((phys as u64) << 32) | (scan_and_mask as u64)
}

#[inline(always)]
pub(super) fn hit_meta_phys(meta: u64) -> u32 {
    (meta >> 32) as u32
}

#[inline(always)]
pub(super) fn hit_meta_scan_off(meta: u64) -> u32 {
    (meta as u32) & HIT_SCAN_MASK
}

#[inline(always)]
pub(super) fn merge_aabb(b: &mut [f32; 6], nb: [f32; 6]) -> bool {
    let mut changed = false;
    if nb[0] < b[0] { b[0] = nb[0]; changed = true; }
    if nb[1] < b[1] { b[1] = nb[1]; changed = true; }
    if nb[2] < b[2] { b[2] = nb[2]; changed = true; }
    if nb[3] > b[3] { b[3] = nb[3]; changed = true; }
    if nb[4] > b[4] { b[4] = nb[4]; changed = true; }
    if nb[5] > b[5] { b[5] = nb[5]; changed = true; }
    changed
}

#[inline(always)]
pub(super) fn merge_point_bounds(b: &mut [f32; 6], fx: f32, fy: f32, fz: f32) -> bool {
    merge_aabb(b, [fx, fy, fz, fx, fy, fz])
}

#[inline(always)]
pub(super) fn hit_meta_free_mask(meta: u64) -> u8 {
    ((meta as u32) >> HIT_FREE_SHIFT) as u8
}

// Compact SoA open-addressed map keyed by physical voxel index `u32`.
// Separates 8-byte `meta` (`(phys << 32) | scan_and_mask`) from 24-byte `bounds`
// so ghost/prune passes scan 4x less memory, while 4-byte tagged slots stay L2-hot.
pub(super) struct HitBoundsMap {
    pub(super) meta: Vec<u64>,
    pub(super) bounds: Vec<[f32; 6]>,
    // 0 = empty; else (hash_tag8 << 24) | (entry_idx + 1).
    slots: Vec<u32>,
}

impl HitBoundsMap {
    pub(super) fn with_capacity(min_entries: usize) -> Self {
        let cap = (min_entries.saturating_mul(10) / 6 + 2)
            .next_power_of_two()
            .max(2048);
        Self {
            meta: Vec::with_capacity(min_entries),
            bounds: Vec::with_capacity(min_entries),
            slots: vec![0; cap],
        }
    }

    #[inline(always)]
    pub(super) fn len(&self) -> usize {
        self.meta.len()
    }

    #[inline(always)]
    pub(super) fn is_empty(&self) -> bool {
        self.meta.is_empty()
    }

    pub(super) fn clear(&mut self) {
        self.meta.clear();
        self.bounds.clear();
        self.slots.fill(0);
    }

    pub(super) fn rehash(&mut self, new_cap: usize) {
        self.slots.clear();
        self.slots.resize(new_cap, 0);
        let mask = new_cap - 1;
        for (idx, &m) in self.meta.iter().enumerate() {
            let phys = hit_meta_phys(m);
            let h = hit_hash(phys);
            let val = (h & 0xFF00_0000) | ((idx as u32) + 1);
            let mut s = (h as usize) & mask;
            while self.slots[s] != 0 {
                s = (s + 1) & mask;
            }
            self.slots[s] = val;
        }
    }

    #[inline(always)]
    pub(super) fn upsert_bounds(
        &mut self,
        phys: u32,
        nb: [f32; 6],
        scan_off: u32,
    ) -> (usize, bool, bool) {
        if (self.meta.len() + 1) * 10 >= self.slots.len() * 6 {
            self.rehash(self.slots.len() * 2);
        }
        let scan_masked = scan_off & HIT_SCAN_MASK;
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                let idx = self.meta.len();
                if idx >= 0x00FF_FFFF {
                    return (usize::MAX, false, false);
                }
                self.meta.push(hit_meta_pack(phys, scan_masked));
                self.bounds.push(nb);
                self.slots[s] = tag | ((idx as u32) + 1);
                return (idx, true, false);
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                let mv = self.meta[idx];
                if hit_meta_phys(mv) == phys {
                    let first_this_scan = hit_meta_scan_off(mv) != scan_masked;
                    if first_this_scan {
                        self.meta[idx] = hit_meta_pack(phys, scan_masked);
                    }
                    let expanded = merge_aabb(&mut self.bounds[idx], nb);
                    return (idx, first_this_scan, expanded);
                }
            }
            s = (s + 1) & mask;
        }
    }

    #[inline(always)]
    pub(super) fn upsert_point(&mut self, phys: u32, fx: f32, fy: f32, fz: f32, scan_off: u32) -> (usize, bool, bool) {
        self.upsert_bounds(phys, [fx, fy, fz, fx, fy, fz], scan_off)
    }

    #[inline(always)]
    pub(super) fn get_z_bounds(&self, phys: u32) -> Option<(f32, f32)> {
        if self.meta.is_empty() {
            return None;
        }
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                return None;
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                if hit_meta_phys(self.meta[idx]) == phys {
                    let b = self.bounds[idx];
                    return Some((b[2], b[5]));
                }
            }
            s = (s + 1) & mask;
        }
    }

    #[inline(always)]
    pub(super) fn remove(&mut self, phys: u32) {
        if self.meta.is_empty() {
            return;
        }
        let h = hit_hash(phys);
        let tag = h & 0xFF00_0000;
        let mask = self.slots.len() - 1;
        let mut s = (h as usize) & mask;
        loop {
            let sv = self.slots[s];
            if sv == 0 {
                return;
            }
            if (sv & 0xFF00_0000) == tag {
                let idx = ((sv & 0x00FF_FFFF) - 1) as usize;
                if hit_meta_phys(self.meta[idx]) == phys {
                    // Linear-probing backshift deletion (zero tombstones).
                    let mut hole = s;
                    let mut cur = (hole + 1) & mask;
                    loop {
                        let cs = self.slots[cur];
                        if cs == 0 {
                            break;
                        }
                        let c_idx = ((cs & 0x00FF_FFFF) - 1) as usize;
                        let c_phys = hit_meta_phys(self.meta[c_idx]);
                        let home = (hit_hash(c_phys) as usize) & mask;
                        if (hole.wrapping_sub(home) & mask) < (cur.wrapping_sub(home) & mask) {
                            self.slots[hole] = cs;
                            hole = cur;
                        }
                        cur = (cur + 1) & mask;
                    }
                    self.slots[hole] = 0;

                    let last = self.meta.len() - 1;
                    self.meta.swap_remove(idx);
                    self.bounds.swap_remove(idx);
                    if idx < last {
                        let moved_phys = hit_meta_phys(self.meta[idx]);
                        let mh = hit_hash(moved_phys);
                        let mtag = mh & 0xFF00_0000;
                        let old_val = mtag | ((last as u32) + 1);
                        let new_val = mtag | ((idx as u32) + 1);
                        let mut ms = (mh as usize) & mask;
                        loop {
                            let msv = self.slots[ms];
                            if msv == old_val {
                                self.slots[ms] = new_val;
                                break;
                            }
                            debug_assert!(msv != 0);
                            ms = (ms + 1) & mask;
                        }
                    }
                    return;
                }
            }
            s = (s + 1) & mask;
        }
    }
}

pub(super) const HIT_BOUNDS_SHARDS: usize = 8;

#[inline(always)]
pub(super) fn hit_bounds_shard(phys: u32) -> usize {
    // Bits [18..16] are disjoint from both low slot indices and high 8-bit tags [31..24].
    ((hit_hash(phys) >> 16) as usize) & (HIT_BOUNDS_SHARDS - 1)
}

pub(super) struct HitBoundsShard {
    pub(super) map: HitBoundsMap,
    pub(super) out_hit_cells: Vec<u32>,
    pub(super) out_ray_targets: Vec<RayTarget>,
    pub(super) out_bounds_changed: bool,
}

/// 8-shard L2-resident hit-bounds table enabling lock-free parallel ingest and
/// neighbor-mask scans without per-scan single-threaded hash contention.
pub(super) struct HitBoundsSharded {
    pub(super) shards: [HitBoundsShard; HIT_BOUNDS_SHARDS],
}

impl HitBoundsSharded {
    pub(super) fn with_capacity(min_entries: usize) -> Self {
        let per = (min_entries / HIT_BOUNDS_SHARDS).max(256);
        Self {
            shards: std::array::from_fn(|_| HitBoundsShard {
                map: HitBoundsMap::with_capacity(per),
                out_hit_cells: Vec::new(),
                out_ray_targets: Vec::new(),
                out_bounds_changed: false,
            }),
        }
    }

    #[inline]
    pub(super) fn len(&self) -> usize {
        self.shards.iter().map(|s| s.map.len()).sum()
    }

    #[inline]
    pub(super) fn is_empty(&self) -> bool {
        self.shards.iter().all(|s| s.map.is_empty())
    }

    pub(super) fn clear(&mut self) {
        for s in &mut self.shards {
            s.map.clear();
            s.out_hit_cells.clear();
            s.out_ray_targets.clear();
        }
    }

    #[inline(always)]
    pub(super) fn upsert_point(
        &mut self,
        phys: u32,
        fx: f32,
        fy: f32,
        fz: f32,
        scan_off: u32,
    ) -> (usize, usize, bool, bool) {
        let sh = hit_bounds_shard(phys);
        let (idx, first, expanded) = self.shards[sh].map.upsert_point(phys, fx, fy, fz, scan_off);
        (sh, idx, first, expanded)
    }

    #[inline(always)]
    pub(super) fn get_z_bounds(&self, phys: u32) -> Option<(f32, f32)> {
        self.shards[hit_bounds_shard(phys)].map.get_z_bounds(phys)
    }

    #[inline(always)]
    pub(super) fn remove(&mut self, phys: u32) {
        self.shards[hit_bounds_shard(phys)].map.remove(phys);
    }
}

