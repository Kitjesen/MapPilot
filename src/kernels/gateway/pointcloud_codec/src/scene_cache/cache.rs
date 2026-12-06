use super::downsample::{
    limit_indices_owned_with_pool, limit_indices_with_pool, ReusableBitset, SpecDownsamplePool,
    BITSET_VOXEL_LIMIT, XY_BITMAP_LIMIT, VOX_BITMAP_LIMIT,
};
use super::hash_tables::{FlatHitMap, FlatKeySet, ScratchKeySet, ScratchVoxelMap};
use super::pack_voxel_key_f32;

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
        } else {
            limit_indices_with_pool(
                pts,
                self.voxel_size,
                self.max_points,
                &mut self.key_set,
                &mut self.scratch_bits,
                &mut self.scratch_idx,
                Some(&mut self.spec_pool),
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
        for (i, &pt) in pts.iter().enumerate() {
            let key = pack_voxel_key_f32(pt, inv);
            if self.scratch_voxels.insert_first(key, i as u32) {
                self.scratch_unique.push((i as u32, key));
            }
        }
        if build_xy {
            const AXIS_MASK: i64 = (1i64 << 21) - 1;
            let mut min_kx = i64::MAX;
            let mut max_kx = i64::MIN;
            let mut min_ky = i64::MAX;
            let mut max_ky = i64::MIN;
            let mut min_kz = i64::MAX;
            let mut max_kz = i64::MIN;
            for &(_, key) in &self.scratch_unique {
                let kx = key >> 42;
                let ky = (key >> 21) & AXIS_MASK;
                let kz = key & AXIS_MASK;
                if kx < min_kx { min_kx = kx; }
                if kx > max_kx { max_kx = kx; }
                if ky < min_ky { min_ky = ky; }
                if ky > max_ky { max_ky = ky; }
                if kz < min_kz { min_kz = kz; }
                if kz > max_kz { max_kz = kz; }
            }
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

